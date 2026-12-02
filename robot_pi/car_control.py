import RPi.GPIO as GPIO
import time

# ------------------------------
# 1. GPIO 핀 설정 (car_node_test.py 기준 그대로)
# ------------------------------
# FL: Left driver IN1, IN2
FL_IN1 = 17
FL_IN2 = 27
# RL: Left driver IN3, IN4
RL_IN1 = 22
RL_IN2 = 23
# FR: Right driver IN1, IN2
FR_IN1 = 24
FR_IN2 = 25
# RR: Right driver IN3, IN4
RR_IN1 = 5
RR_IN2 = 6

SPEED = 40

GPIO.setmode(GPIO.BCM)

motor_pins = [FL_IN1, FL_IN2, RL_IN1, RL_IN2, FR_IN1, FR_IN2, RR_IN1, RR_IN2]
pwm = {}

for pin in motor_pins:
    GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)
    pwm[pin] = GPIO.PWM(pin, 500)
    pwm[pin].start(0)


def motor(in1, in2, direction):
    if direction == 1:
        pwm[in1].ChangeDutyCycle(SPEED)
        pwm[in2].ChangeDutyCycle(0)
    elif direction == -1:
        pwm[in1].ChangeDutyCycle(0)
        pwm[in2].ChangeDutyCycle(SPEED)
    else:
        pwm[in1].ChangeDutyCycle(0)
        pwm[in2].ChangeDutyCycle(0)


def set_wheels(fl, fr, rl, rr):
    motor(FL_IN1, FL_IN2, fl)
    motor(FR_IN1, FR_IN2, fr)
    motor(RL_IN1, RL_IN2, -rl)
    motor(RR_IN1, RR_IN2, -rr)


def stop():
    set_wheels(0, 0, 0, 0)


def forward():
    set_wheels(1, 1, 1, 1)


def backward():
    set_wheels(-1, -1, -1, -1)


def strafe_left():
    set_wheels(-1, 1, 1, -1)


def strafe_right():
    set_wheels(1, -1, -1, 1)


def rotate_left():
    set_wheels(-1, -1, 1, 1)


def rotate_right():
    set_wheels(1, 1, -1, -1)


def cleanup():
    stop()
    for pin in motor_pins:
        pwm[pin].stop()
    GPIO.cleanup()
    print("[car_control] GPIO cleanup complete")


# ------------------------------
# 2. 펄스 이동 (짧게 이동 후 정지 - 폭주 방지)
# ------------------------------
def pulse(action_func, duration: float):
    action_func()
    time.sleep(duration)
    stop()


# ------------------------------
# 3. 좌표 기반 이동 로직
#    (카메라 좌표추출 함수는 get_target_pose로 대체 - 실제 구현부와 연결)
# ------------------------------
def move_to_target(get_target_pose,
                    arm_reach: float = 0.30,
                    safety_margin: float = 0.13,
                    align_thresh: float = 0.03,
                    step_time: float = 0.15,
                    max_steps: int = 40):
    """
    get_target_pose: () -> (x_offset[m], distance[m])
        x_offset > 0 이면 물체가 로봇 기준 오른쪽에 있음
    """
    stop_distance = arm_reach * 0.75  # 팔 리치의 70~80% 지점

    # 1단계: 좌우 정렬 (strafe)
O
    for _ in range(max_steps):
        x_offset, _ = get_target_pose()
        if abs(x_offset) <= align_thresh:
            print("[ALIGN] 정렬 완료")
            break
        if x_offset > 0:
            pulse(strafe_right, step_time)
        else:
            pulse(strafe_left, step_time)
    else:
        print("[ALIGN] 정렬 실패 - 최대 스텝 초과")
        stop()
        return False

    # 2단계: 전진하여 정지 지점까지 접근
    target_distance = stop_distance + safety_margin
    for _ in range(max_steps):
        _, distance = get_target_pose()
        if distance <= target_distance:
            print("[APPROACH] 목표 정지 지점 도달")
            break
        pulse(forward, step_time)
    else:
        print("[APPROACH] 접근 실패 - 최대 스텝 초과")
        stop()
        return False

    # 3단계: 오차 보정 (정렬 재확인)
    x_offset, distance = get_target_pose()
    if abs(x_offset) > align_thresh:
        print("[CORRECTION] 미세 보정 수행")
        if x_offset > 0:
            pulse(strafe_right, step_time * 0.5)
        else:
            pulse(strafe_left, step_time * 0.5)

    stop()
    print(f"[DONE] 최종 위치: x_offset={x_offset:.3f}, distance={distance:.3f}")
    return True


# ------------------------------
# 4. 단독 실행 테스트 (GPIO/이동만 확인용)
# ------------------------------
if __name__ == "__main__":
    try:
        print("[TEST] forward 1s")
        pulse(forward, 1)
        time.sleep(0.5)

        print("[TEST] strafe_left 1s")
        pulse(strafe_left, 1)
        time.sleep(0.5)

        print("[TEST] strafe_right 1s")
        pulse(strafe_right, 1)
        time.sleep(0.5)

        print("[TEST] backward 1s")
        pulse(backward, 1)

    except KeyboardInterrupt:
        print("[TEST] interrupted")
    finally:
        cleanup()
