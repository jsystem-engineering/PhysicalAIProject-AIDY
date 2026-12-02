import numpy as np

A = np.array([
    [0.0, 0.0],  # du/dX, du/dY
    [0.0, 0.0],  # dv/dX, dv/dY
])

def pixel_error_to_robot_mm(
    cx, cy,
    target_u=320.0,
    target_v=240.0,
    gain=0.3,
    max_step_mm=5.0,
):
    error = np.array([
        cx - target_u,
        cy - target_v
    ])
    if np.allclose(A, 0):
        raise ValueError("먼저 실제 보정 행렬 A를 입력하세요.")

    if abs(np.linalg.det(A)) < 1e-8:
        raise ValueError("보정 행렬을 역변환할 수 없습니다.")

    delta_mm = -np.linalg.solve(A, error)

    delta_mm *= gain


    delta_mm = np.clip(
        delta_mm,
        -max_step_mm,
        max_step_mm
    )

    return float(delta_mm[0]), float(delta_mm[1])
