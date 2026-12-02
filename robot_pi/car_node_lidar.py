"""Robot Pi: existing newline TCP commands + fresh distance over UDP.
Run: python3 car_node_lidar.py --stop-cm YOUR_MEASURED_DISTANCE
"""
import argparse
import json
import math
import selectors
import socket
import time

WHEELS = [(17, 27, 1), (24, 25, 1), (22, 23, -1), (5, 6, -1)]
# Original direction patterns preserved; verify physical rotation separately.
MOVES = {
    '1': (1, 1, 1, 1), '2': (-1, -1, -1, -1),
    '3': (-1, 1, 1, -1), '4': (1, -1, -1, 1),
    '5': (-1, -1, 1, 1), '6': (1, 1, -1, -1),
    '7': (0, 1, 1, 0), '8': (1, 0, 0, 1),
    '9': (-1, 0, 0, -1), '10': (0, -1, -1, 0),
}

class Gate:
    def __init__(self, stop_cm, timeout=0.5):
        self.stop_cm = stop_cm
        self.timeout = timeout
        self.distance = None
        self.received = None
        self.latched = False

    def update(self, value, now):
        valid = (type(value) in (int, float)
                 and math.isfinite(value) and value > 0)
        self.distance = float(value) if valid else None
        self.received = now if valid else None

    def reason(self, now):
        if self.received is None:
            return 'No valid distance'
        if now - self.received >= self.timeout:
            return 'Distance data timeout'
        if self.distance <= self.stop_cm:
            return 'Stop distance reached'
        return None

    def allowed(self, now):
        return not self.latched and self.reason(now) is None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--stop-cm', type=float, default=45.0)
    parser.add_argument('--speed', type=int, default=20)
    parser.add_argument('--sensor-ip', help='Optional LLM Pi source IP filter')
    args = parser.parse_args()
    if not math.isfinite(args.stop_cm) or args.stop_cm <= 0:
        parser.error('--stop-cm must be finite and greater than zero')
    if not 1 <= args.speed <= 20:
        parser.error('--speed must be 1 to 20 for this low-speed version')

    import RPi.GPIO as GPIO
    sel = selectors.DefaultSelector()
    pwm = {}
    client = None
    buffer = b''
    active = None
    speed = args.speed
    gate = Gate(args.stop_cm)
    sockets = []

    def stop(reason=None, latch=False):
        nonlocal active
        for channel in pwm.values():
            channel.ChangeDutyCycle(0)
        active = None
        if latch:
            gate.latched = True
        if reason:
            print('[STOP]', reason, flush=True)

    def drive(directions):
        for (p1, p2, sign), direction in zip(WHEELS, directions):
            direction *= sign
            if direction == 1:
                pwm[p2].ChangeDutyCycle(0)
                pwm[p1].ChangeDutyCycle(speed)
            elif direction == -1:
                pwm[p1].ChangeDutyCycle(0)
                pwm[p2].ChangeDutyCycle(speed)
            else:
                pwm[p1].ChangeDutyCycle(0)
                pwm[p2].ChangeDutyCycle(0)

    try:
        # Bind before GPIO setup: a port conflict must not disturb a running server.
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sockets.append(server)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(('0.0.0.0', 5001))
        server.listen(2)
        server.setblocking(False)
        distance_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sockets.append(distance_socket)
        distance_socket.bind(('0.0.0.0', 5001))
        distance_socket.setblocking(False)
        sel.register(server, selectors.EVENT_READ, 'accept')
        sel.register(distance_socket, selectors.EVENT_READ, 'distance')

        GPIO.setmode(GPIO.BCM)
        for p1, p2, _ in WHEELS:
            for pin in (p1, p2):
                GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)
                pwm[pin] = GPIO.PWM(pin, 500)
                pwm[pin].start(0)
        print(f'TCP 5000 / UDP 5001 / speed {speed}% / stop {args.stop_cm} cm', flush=True)
        print('Commands 0-10 unchanged; s 15 sets output. Newline required.', flush=True)
        print('After automatic stop: send 0, then a NEW movement command.', flush=True)
        last_print = 0.0
        while True:
            events = sel.select(0.02)
            # Process sensor data before movement commands from this batch.
            events.sort(key=lambda e: e[0].data != 'distance')
            for key, _ in events:
                if key.data == 'distance':
                    for _ in range(64):
                        try:
                            data, addr = distance_socket.recvfrom(2048)
                        except BlockingIOError:
                            break
                        if args.sensor_ip and addr[0] != args.sensor_ip:
                            continue
                        try:
                            payload = json.loads(data)
                            value = payload.get('distance_cm')
                        except (ValueError, AttributeError, UnicodeError):
                            value = None
                        gate.update(value, time.monotonic())
                        # Latch even if the next packet in this batch is clear.
                        if active is not None and gate.reason(time.monotonic()):
                            stop(gate.reason(time.monotonic()), latch=True)
                    now = time.monotonic()
                    if now - last_print >= 1:
                        print('[DISTANCE]', gate.distance, 'cm', flush=True)
                        last_print = now
                elif key.data == 'accept':
                    new, addr = server.accept()
                    if client is not None:
                        new.close()
                        continue
                    client = new
                    client.setblocking(False)
                    buffer = b''
                    sel.register(client, selectors.EVENT_READ, 'command')
                    print('[Node-RED connected]', addr, flush=True)
                else:
                    try:
                        data = client.recv(1024)
                    except (ConnectionError, OSError):
                        data = b''
                    if not data:
                        stop('Node-RED disconnected', latch=True)
                        sel.unregister(client)
                        client.close()
                        client = None
                        buffer = b''
                        continue
                    buffer += data
                    if len(buffer) > 4096:
                        stop('Command buffer overflow', latch=True)
                        buffer = b''
                        continue
                    while b'\n' in buffer:
                        line, buffer = buffer.split(b'\n', 1)
                        command = line.decode('utf-8', errors='replace').strip().lower()
                        if command == '0':
                            stop('User stop / reset')
                            gate.latched = False
                        elif command in MOVES:
                            if gate.allowed(time.monotonic()):
                                active = MOVES[command]
                                drive(active)
                                print('[MOVE]', command, flush=True)
                            else:
                                stop(gate.reason(time.monotonic()) or 'Send 0 to reset', latch=True)
                        elif command.startswith('s '):
                            try:
                                value = int(command[2:])
                                if not 0 <= value <= 20:
                                    raise ValueError
                            except ValueError:
                                stop('Invalid speed: use 0-20', latch=True)
                                continue
                            if value == 0:
                                stop('Speed zero', latch=True)
                            else:
                                speed = value
                                if active is not None:
                                    if gate.allowed(time.monotonic()):
                                        drive(active)
                                    else:
                                        stop('Distance not safe', latch=True)
                            print('[SPEED]', value, flush=True)
                        else:
                            stop('Invalid command', latch=True)
            if active is not None:
                reason = gate.reason(time.monotonic())
                if reason:
                    stop(reason, latch=True)
    except KeyboardInterrupt:
        print('Server stopped')
    finally:
        stop()
        if client is not None:
            client.close()
        for sock in sockets:
            sock.close()
        sel.close()
        for channel in pwm.values():
            channel.stop()
        if pwm:
            GPIO.cleanup(list(pwm))

if __name__ == '__main__':
    main()
