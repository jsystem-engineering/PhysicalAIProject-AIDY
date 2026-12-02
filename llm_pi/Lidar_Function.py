import math
import time
import board
import busio
import adafruit_vl53l1x

lidar = None


ranging = False


def init_lidar(start=True):
    """Connect to the sensor. start=False leaves ranging off (use lidar_on())."""
    global lidar, ranging

    if lidar is None:
        i2c = busio.I2C(board.SCL, board.SDA)
        lidar = adafruit_vl53l1x.VL53L1X(i2c)
        print("[LiDAR] 연결 완료")

    if start:
        lidar_on()


def lidar_on():
    global ranging
    if lidar and not ranging:
        lidar.start_ranging()
        ranging = True
        print("[LiDAR] ON")


def lidar_off():
    global ranging
    if lidar and ranging:
        lidar.stop_ranging()
        ranging = False
        print("[LiDAR] OFF")


def stop_lidar():
    global lidar

    lidar_off()
    print("[LiDAR] 종료")


def get_distance():
    """거리(cm) 반환"""

    global lidar

    ready = lidar.data_ready
    print("[LiDAR DEBUG] ready =", ready, flush=True)
    if ready:
        distance = lidar.distance
        print("[LiDAR DEBUG] distance =", distance, flush=True)
        lidar.clear_interrupt()
        return distance

    return None


def get_xy(center_x, img_width):

    distance = get_distance()

    if distance is None:
        return None, None

    FOV = 62

    offset = center_x - img_width / 2

    angle = (offset / (img_width / 2)) * (FOV / 2)

    x = distance * math.tan(math.radians(angle))
    y = distance

    return x, y

