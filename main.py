import time
import numpy as np
import mujoco
import mujoco.viewer
import glfw

MODEL_PATH = "drone.xml"

# Tune these to change how responsive the drone feels.
HORIZONTAL_ACCEL = 5.0       # m/s^2 at full input
VERTICAL_ACCEL = 5.0         # m/s^2 at full input
YAW_ACCEL = 3.0              # approximate yaw torque scaling
LINEAR_DRAG = 1.4
YAW_DAMPING = 0.35
MAX_HORIZONTAL_SPEED = 5.0
MAX_VERTICAL_SPEED = 3.0

keys_down = set()
KEYS = {
    glfw.KEY_W, glfw.KEY_A, glfw.KEY_S, glfw.KEY_D,
    glfw.KEY_SPACE, glfw.KEY_LEFT_CONTROL,
    glfw.KEY_Q, glfw.KEY_E, glfw.KEY_ESCAPE,
}

def key_callback(keycode):
    """MuJoCo viewer callback: track key presses and releases."""
    if keycode in KEYS:
        keys_down.add(keycode)

def main():
    model = mujoco.MjModel.from_xml_path(MODEL_PATH)
    data = mujoco.MjData(model)
    drone_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "drone")
    mass = model.body_mass[drone_id]

    print("WASD: move | Space/Ctrl: up/down | Q/E: yaw | Esc: quit")

    with mujoco.viewer.launch_passive(
        model, data, key_callback=key_callback
    ) as viewer:
        while viewer.is_running():
            if glfw.KEY_ESCAPE in keys_down:
                break

            # Local drone axes: local +X is forward, local +Y is left.
            rotation = data.xmat[drone_id].reshape(3, 3)
            forward = rotation[:, 0].copy()
            left = rotation[:, 1].copy()

            forward_input = (
                (glfw.KEY_W in keys_down) - (glfw.KEY_S in keys_down)
            )
            left_input = (
                (glfw.KEY_A in keys_down) - (glfw.KEY_D in keys_down)
            )
            vertical_input = (
                (glfw.KEY_SPACE in keys_down)
                - (glfw.KEY_LEFT_CONTROL in keys_down)
            )
            yaw_input = (
                (glfw.KEY_Q in keys_down) - (glfw.KEY_E in keys_down)
            )

            # MuJoCo free-joint translational velocity is qvel[3:6].
            velocity = data.qvel[3:6].copy()
            horizontal_force = mass * HORIZONTAL_ACCEL * (
                forward * forward_input + left * left_input
            )
            horizontal_force[2] = 0.0

            # Compensate gravity to hover; vertical input adds/subtracts lift.
            vertical_force = mass * (
                9.81 + VERTICAL_ACCEL * vertical_input
            )

            force = horizontal_force - LINEAR_DRAG * velocity
            force[2] = vertical_force - LINEAR_DRAG * velocity[2]

            # Apply force and yaw torque to the drone body in world coordinates.
            data.xfrc_applied[drone_id, :3] = force
            angular_velocity = data.qvel[:3].copy()
            data.xfrc_applied[drone_id, 3:] = np.array([
                0.0,
                0.0,
                YAW_ACCEL * yaw_input - YAW_DAMPING * angular_velocity[2]
            ])

            # Limit speed so the first demo stays easy to control.
            horizontal_speed = np.linalg.norm(velocity[:2])
            if horizontal_speed > MAX_HORIZONTAL_SPEED:
                data.qvel[3:5] *= MAX_HORIZONTAL_SPEED / horizontal_speed
            data.qvel[5] = np.clip(
                data.qvel[5], -MAX_VERTICAL_SPEED, MAX_VERTICAL_SPEED
            )

            step_start = time.time()
            mujoco.mj_step(model, data)
            viewer.sync()

            # Keep the simulation close to real time.
            remaining = model.opt.timestep - (time.time() - step_start)
            if remaining > 0:
                time.sleep(remaining)

if __name__ == "__main__":
    main()
