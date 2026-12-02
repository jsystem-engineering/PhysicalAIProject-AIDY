from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares


@dataclass
class IKResult:
    success: bool
    model_angles_deg: list[float]
    servo_angles_deg: list[float]
    calculated_xyz_mm: list[float]
    error_mm: float
    message: str


def standard_dh(
    theta: float,
    d: float,
    a: float,
    alpha: float,
) -> np.ndarray:
    """
    표준 DH 변환행렬.

    theta, alpha: rad
    d, a: mm
    """
    ct = math.cos(theta)
    st = math.sin(theta)
    ca = math.cos(alpha)
    sa = math.sin(alpha)

    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


# 섀시 상단에서 바닥까지의 높이 (mm). 측정 후 반드시 입력하세요.
# 목표 좌표가 바닥 기준이므로 이 값만큼 빼서 로봇 기준으로 변환합니다.
CHASSIS_TOP_ABOVE_FLOOR_MM = 0.0


def _trans_x(d: float) -> np.ndarray:
    m = np.eye(4, dtype=float)
    m[0, 3] = d
    return m


def _trans_z(d: float) -> np.ndarray:
    m = np.eye(4, dtype=float)
    m[2, 3] = d
    return m


def _rot_z(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array(
        [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        dtype=float,
    )


def _rot_y(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array(
        [[c, 0.0, s, 0.0], [0.0, 1.0, 0.0, 0.0], [-s, 0.0, c, 0.0], [0.0, 0.0, 0.0, 1.0]],
        dtype=float,
    )


class RobotArmKinematics:
    def __init__(self) -> None:
        # 실측 기구학 (mm). 모든 관절 0도 = 수직 직립 자세.
        # 높이는 섀시 상단 기준 (바닥 기준 높이는 CHASSIS_TOP_ABOVE_FLOOR_MM).
        # 각 관절 축은 해당 관절 몸체의 중심에 둡니다.
        self.chassis_top_above_floor_mm = CHASSIS_TOP_ABOVE_FLOOR_MM
        self.joint1_z_mm = 98.5    # 7.6 + 4.5/2
        self.joint2_z_mm = 131.0   # joint1 top 12.1 + 2/2
        self.joint3_z_mm = 296.5   # joint2 top 14.1 + 13.3 + 4.5/2
        self.joint4_z_mm = 484.5   # joint3 top 31.9 + 14.3 + 4.5/2
        # 관절 4 위의 전완: 4.7 cm 앞으로 오프셋, 5 cm 상승 후 관절 5 (롤 축)
        self.forearm_offset_x_mm = 47.0
        self.forearm_rise_mm = 72.5  # 22.5 (관절 4 중심→상단) + 50 (높이 5 cm)

        # DH 모델의 0도일 때 각 서보의 실제 각도.
        # 실제 로봇 영점에 맞춰 반드시 수정해야 합니다.
        self.servo_zero_deg = np.array(
            [90.0, 90.0, 90.0, 90.0, 90.0],
            dtype=float,
        )

        # 서보 회전 방향.
        # 반대로 움직이는 관절은 1을 -1로 변경합니다.
        self.servo_direction = np.array(
            [1.0, 1.0, 1.0, 1.0, 1.0],
            dtype=float,
        )

        # 실제 기구가 충돌하지 않는 안전 범위로 수정해야 합니다.
        self.servo_limits_deg = np.array(
            [
                [0.0, 180.0],
                [0.0, 180.0],
                [0.0, 180.0],
                [0.0, 180.0],
                [0.0, 180.0],
            ],
            dtype=float,
        )

        # 5번 관절에서 집게 중심까지의 거리 (측정값 10 cm, 5번 축 방향으로 직선).
        self.tool_offset_mm = np.array(
            [0.0, 0.0, 100.0],
            dtype=float,
        )

    def servo_to_model(
        self,
        servo_angles_deg: np.ndarray | list[float],
    ) -> np.ndarray:
        """실제 서보 각도 → DH 모델 관절각(rad)"""
        servo = np.asarray(servo_angles_deg, dtype=float)

        if servo.shape != (5,):
            raise ValueError("서보 각도는 joint1~joint5 총 5개여야 합니다.")

        model_deg = (
            servo - self.servo_zero_deg
        ) * self.servo_direction

        return np.radians(model_deg)

    def model_to_servo(
        self,
        model_angles_rad: np.ndarray | list[float],
    ) -> np.ndarray:
        """DH 모델 관절각(rad) → 실제 서보 각도"""
        model = np.asarray(model_angles_rad, dtype=float)

        if model.shape != (5,):
            raise ValueError("모델 관절각은 총 5개여야 합니다.")

        model_deg = np.degrees(model)

        return (
            model_deg * self.servo_direction
            + self.servo_zero_deg
        )

    def model_limits_rad(self) -> tuple[np.ndarray, np.ndarray]:
        """서보 안전 범위를 DH 모델 각도 범위로 변환"""
        servo_lower = self.servo_limits_deg[:, 0]
        servo_upper = self.servo_limits_deg[:, 1]

        model_a = self.servo_to_model(servo_lower)
        model_b = self.servo_to_model(servo_upper)

        lower = np.minimum(model_a, model_b)
        upper = np.maximum(model_a, model_b)

        return lower, upper

    def tool_transform(self) -> np.ndarray:
        """5번 관절 좌표계 → 집게 중심 좌표계"""
        transform = np.eye(4, dtype=float)
        transform[:3, 3] = self.tool_offset_mm
        return transform

    def forward_model(
        self,
        model_angles_rad: np.ndarray | list[float],
    ) -> np.ndarray:
        """DH 모델 관절각으로 FK 계산"""
        angles = np.asarray(model_angles_rad, dtype=float)

        if angles.shape != (5,):
            raise ValueError("관절각은 총 5개여야 합니다.")

        t1, t2, t3, t4, t5 = angles

        transform = np.eye(4, dtype=float)
        transform = transform @ _trans_z(self.joint1_z_mm) @ _rot_z(t1)
        transform = transform @ _trans_z(self.joint2_z_mm - self.joint1_z_mm) @ _rot_y(t2)
        transform = transform @ _trans_z(self.joint3_z_mm - self.joint2_z_mm) @ _rot_y(t3)
        transform = transform @ _trans_z(self.joint4_z_mm - self.joint3_z_mm) @ _rot_y(t4)
        transform = transform @ _trans_x(self.forearm_offset_x_mm) @ _trans_z(self.forearm_rise_mm)
        # 관절 5: 전완 축(z) 기준 롤. 집게 끝은 이 축을 따라 뻗으므로 위치에는 영향 없음.
        transform = transform @ _rot_z(t5)

        # 실제 집게 중심까지 변환
        transform = transform @ self.tool_transform()

        return transform

    def forward_kinematics(
        self,
        servo_angles_deg: list[float],
    ) -> dict:
        """실제 서보 각도 → 집게 중심 위치 및 자세"""
        model_angles = self.servo_to_model(servo_angles_deg)
        transform = self.forward_model(model_angles)

        position = transform[:3, 3]
        rotation = transform[:3, :3]

        return {
            "x_mm": float(position[0]),
            "y_mm": float(position[1]),
            "z_mm": float(position[2]),
            "position_mm": np.round(position, 3).tolist(),
            "rotation": np.round(rotation, 6).tolist(),
            "transform": np.round(transform, 6).tolist(),
        }

    def inverse_kinematics(
        self,
        target_xyz_mm: list[float],
        current_servo_angles_deg: list[float],
        maximum_error_mm: float = 5.0,
    ) -> IKResult:
        """
        목표 집게 위치 [x, y, z]에 대한 위치 IK.

        5축 로봇이지만 현재는 위치 3개만 맞춥니다.
        남는 자유도는 현재 자세와 가까운 해를 선택합니다.
        """
        target = np.asarray(target_xyz_mm, dtype=float)

        if target.shape != (3,):
            raise ValueError(
                "목표 좌표는 [x, y, z] 세 값이어야 합니다."
            )

        current_model = self.servo_to_model(
            current_servo_angles_deg
        )

        lower, upper = self.model_limits_rad()

        # 현재 각도가 범위를 살짝 벗어난 경우 보정
        initial = np.clip(
            current_model,
            lower + 1e-6,
            upper - 1e-6,
        )

        def residual(model_angles: np.ndarray) -> np.ndarray:
            transform = self.forward_model(model_angles)
            current_xyz = transform[:3, 3]

            # 위치 오차
            position_error = current_xyz - target

            # 같은 위치를 만드는 여러 해 중
            # 현재 관절 자세와 가까운 해를 선택하기 위한 항
            pose_regularization = (
                model_angles - current_model
            ) * 2.0

            return np.concatenate(
                [position_error, pose_regularization]
            )

        result = least_squares(
            residual,
            x0=initial,
            bounds=(lower, upper),
            method="trf",
            max_nfev=1000,
            xtol=1e-10,
            ftol=1e-10,
            gtol=1e-10,
        )

        solved_model = result.x
        solved_transform = self.forward_model(solved_model)
        solved_xyz = solved_transform[:3, 3]

        error_mm = float(
            np.linalg.norm(solved_xyz - target)
        )

        servo_angles = self.model_to_servo(solved_model)

        servo_angles = np.clip(
            servo_angles,
            self.servo_limits_deg[:, 0],
            self.servo_limits_deg[:, 1],
        )

        return IKResult(
            success=bool(
                result.success
                and error_mm <= maximum_error_mm
            ),
            model_angles_deg=np.round(
                np.degrees(solved_model), 2
            ).tolist(),
            servo_angles_deg=np.round(
                servo_angles, 2
            ).tolist(),
            calculated_xyz_mm=np.round(
                solved_xyz, 2
            ).tolist(),
            error_mm=round(error_mm, 3),
            message=str(result.message),
        )


if __name__ == "__main__":
    robot = RobotArmKinematics()

    # 실제 현재 서보 각도
    current_joints = [90, 90, 90, 90, 90]

    print("=== FK 테스트 ===")

    fk = robot.forward_kinematics(current_joints)

    print("현재 서보:", current_joints)
    print("계산 위치:", fk["position_mm"])

    print("\n=== IK 테스트 ===")

    # 처음에는 현재 FK 위치에서 5mm 정도만 이동시켜 테스트
    current_xyz = np.array(fk["position_mm"], dtype=float)

    target_xyz = [
        current_xyz[0] + 5.0,
        current_xyz[1],
        current_xyz[2],
    ]

    ik = robot.inverse_kinematics(
        target_xyz_mm=target_xyz,
        current_servo_angles_deg=current_joints,
    )

    print("목표 위치:", target_xyz)
    print("IK 성공:", ik.success)
    print("계산 서보 각도:", ik.servo_angles_deg)
    print("도달 계산 위치:", ik.calculated_xyz_mm)
    print("위치 오차:", ik.error_mm, "mm")
    print("메시지:", ik.message)
