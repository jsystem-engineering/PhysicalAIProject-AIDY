
import math
import numpy as np
import ikpy.chain

URDF_PATH = "/home/pi/robotarm/my_6dof_robot.urdf"
target_position = np.array([0.124, 0.0, 0.15])

robot_chain = ikpy.chain.Chain.from_urdf_file(URDF_PATH)

# Enable joint1 through joint5; keep the base and joint6 inactive
active_mask = [False] * len(robot_chain.links)

for i in range(1, min(6, len(active_mask))):
    active_mask[i] = True

robot_chain.active_links_mask = active_mask

print("\n========== Chain Configuration ==========")
print("Number of links:", len(robot_chain.links))

for i, link in enumerate(robot_chain.links):
    print(
        f"Index {i}: {link.name}, "
        f"type={link.joint_type}, "
        f"active={robot_chain.active_links_mask[i]}"
    )

# Each seed has one value per chain link, in radians.
# These are simulation-only starting guesses, not motor commands.
seeds = {
    "A_all_zero": [0.0] * len(robot_chain.links),
    "B_joint3_negative": [0.0, 0.0, 0.0, -0.5, 0.5, 0.0, 0.0],
    "C_joint3_positive": [0.0, 0.0, 0.0, 0.5, -0.5, 0.0, 0.0],
    "D_alternate_bend": [0.0, 0.0, 0.3, -0.7, 0.7, 0.0, 0.0],
}

# Make sure each seed matches the chain length
for name, seed in seeds.items():
    if len(seed) != len(robot_chain.links):
        print(f"Skipping {name}: seed length does not match chain length.")
        continue

    try:
        ik_angles = robot_chain.inverse_kinematics(
            target_position=target_position,
            initial_position=seed
        )

       
        # Calculate the full forward-kinematics transform
        fk_transform = robot_chain.forward_kinematics(ik_angles)

        computed_position = fk_transform[:3, 3]
        rotation_matrix = fk_transform[:3, :3]

        position_error = np.linalg.norm(
            computed_position - np.array(target_position)
        )

        print("FK Position (m):", np.round(computed_position, 4))
        print(f"Position Error: {position_error:.4f} m")

        print("\nFK Rotation Matrix:")
        print(np.round(rotation_matrix, 4))

        print("\nEnd-Effector Local Axes in Robot Coordinates:")
        print("Local X axis:", np.round(rotation_matrix[:, 0], 4))
        print("Local Y axis:", np.round(rotation_matrix[:, 1], 4))
        print("Local Z axis:", np.round(rotation_matrix[:, 2], 4))

        print("\nDIAGNOSTIC ONLY: No motor commands were sent.")


    except Exception as exc:
        print(f"\n{name} failed: {exc}")

print("\nDIAGNOSTIC COMPLETE: No motor commands were sent.")
