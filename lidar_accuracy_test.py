
import time
import csv
from datetime import datetime

from Lidar_Function import init_lidar, get_distance, stop_lidar

# 측정 설정
TEST_DISTANCES_CM = [20, 30, 40, 50, 60]
SAMPLES_PER_DISTANCE = 20
SAMPLE_INTERVAL = 0.1

CSV_FILE = f"lidar_test_{datetime.now():%Y%m%d_%H%M%S}.csv"


def wait_for_distance(timeout=3.0):
    """측정값이 준비될 때까지 기다린 후 mm 단위 거리 반환."""
    start = time.time()

    while time.time() - start < timeout:
        distance = get_distance()

        if distance is not None:
            return distance

        time.sleep(0.01)

    return None


def main():
    results = []

    try:
        init_lidar()
        time.sleep(0.5)

        with open(CSV_FILE, "w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow([
                "reference_cm",
                "sample_number",
                "measured_mm",
                "measured_cm",
                "error_cm"
            ])

            for reference_cm in TEST_DISTANCES_CM:
                input(
                    f"\n물체를 센서에서 정확히 {reference_cm}cm에 놓고 "
                    "Enter를 누르세요..."
                )

                measurements = []

                for sample_number in range(1, SAMPLES_PER_DISTANCE + 1):
                    distance_mm = wait_for_distance()

                    if distance_mm is None:
                        print(f"  {sample_number}: 측정값 없음")
                        continue

                    measured_cm = float(distance_mm)
                    error_cm = measured_cm - reference_cm

                    measurements.append(measured_cm)
                    results.append({
                        "reference_cm": reference_cm,
                        "sample_number": sample_number,
                        "measured_mm": distance_mm,
                        "measured_cm": measured_cm,
                        "error_cm": error_cm,
                    })

                    writer.writerow([
                        reference_cm,
                        sample_number,
                        distance_mm,
                        round(measured_cm, 2),
                        round(error_cm, 2)
                    ])
                    file.flush()

                    print(
                        f"  {sample_number:02d}: "
                        f"{measured_cm:.1f}cm "
                        f"(오차 {error_cm:+.1f}cm)"
                    )

                    time.sleep(SAMPLE_INTERVAL)

                if measurements:
                    mean_cm = sum(measurements) / len(measurements)
                    errors = [
                        value - reference_cm
                        for value in measurements
                    ]
                    mae_cm = sum(abs(e) for e in errors) / len(errors)
                    bias_cm = sum(errors) / len(errors)

                    print(f"\n[{reference_cm}cm 결과]")
                    print(f"측정 성공: {len(measurements)}/{SAMPLES_PER_DISTANCE}")
                    print(f"평균 측정값: {mean_cm:.2f}cm")
                    print(f"평균 오차(Bias): {bias_cm:+.2f}cm")
                    print(f"평균 절대 오차(MAE): {mae_cm:.2f}cm")
                else:
                    print(f"\n[{reference_cm}cm] 측정값이 없습니다.")

        print(f"\n전체 측정 데이터 저장 완료: {CSV_FILE}")

    finally:
        stop_lidar()


if __name__ == "__main__":
    main()
