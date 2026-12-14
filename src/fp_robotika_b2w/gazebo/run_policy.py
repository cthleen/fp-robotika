"""Run the IsaacLab ONNX actor against Gazebo state with CPU inference."""

import argparse
import ctypes as ct
import math
import os
import re
import signal
import subprocess
import tempfile
import time
import traceback
from pathlib import Path

import numpy as np
import onnxruntime as ort
import yaml

from model import write_world


ROOT = Path(__file__).resolve().parents[1]
N_JOINTS = 16
N_LEGS = 12
FLAT_DEFAULT_SPEED = 0.8
FLAT_SPAWN_HEIGHT = 0.63
FLAT_SETTLE_SECONDS = 0.25
FLAT_BLEND_SECONDS = 0.7
WHEEL_TREAD_RADIUS = 0.113
SCAN_RAYS = 121
SCAN_RANGE = 8.0
FRONT_SIGN = np.array([1, 1, -1, -1])
RIGHT_SIGN = np.array([1, -1, 1, -1])


class IsaacConfigLoader(yaml.SafeLoader):
    pass


for tag in ("python/tuple", "python/object/apply:builtins.slice"):
    IsaacConfigLoader.add_constructor(f"tag:yaml.org,2002:{tag}",
                                     IsaacConfigLoader.construct_sequence)


class Actuator(ct.Structure):
    _fields_ = [("name", ct.c_char_p), ("rest", ct.c_double), ("scale", ct.c_double),
                ("stiffness", ct.c_double), ("damping", ct.c_double), ("effort_limit", ct.c_double),
                ("lower", ct.c_double), ("upper", ct.c_double)]


class State(ct.Structure):
    _fields_ = [("time", ct.c_double), ("position", ct.c_double * 3), ("yaw", ct.c_double),
                ("angular_velocity", ct.c_double * 3), ("gravity", ct.c_double * 3),
                ("forward_velocity", ct.c_double), ("joint_position", ct.c_double * N_JOINTS),
                ("joint_velocity", ct.c_double * N_JOINTS), ("ranges", ct.c_double * SCAN_RAYS),
                ("scan_ready", ct.c_bool), ("obstacle_contact", ct.c_bool)]


Infer = ct.CFUNCTYPE(ct.c_int, ct.POINTER(State), ct.POINTER(ct.c_double))


def policy_joints(env):
    leg = env["actions"]["joint_leg"]
    wheel = env["actions"]["joint_wheel"]
    names = leg["joint_names"] + wheel["joint_names"]
    policy = env["observations"]["policy"]
    assert names == policy["joint_vel"]["params"]["asset_cfg"]["joint_names"]
    assert leg["joint_names"] == policy["joint_pos"]["params"]["asset_cfg"]["joint_names"]
    robot = env["scene"]["robot"]
    motors = {}
    for name in names:
        motor, = (motor for motor in robot["actuators"].values()
                  if any(re.fullmatch(expr, name) for expr in np.atleast_1d(motor["joint_names_expr"])))
        rest = next((value for expr, value in robot["init_state"]["joint_pos"].items()
                     if re.fullmatch(expr, name)), 0.0)
        scale = leg["scale"] if name in leg["joint_names"] else wheel["scale"]
        motors[name] = {**motor, "rest": rest, "scale": scale}
    return motors


class FlatGroundLidar:
    def __init__(self, sensor, params):
        pattern = sensor["pattern_cfg"]
        h_min, h_max = pattern["horizontal_fov_range"]
        count = math.ceil((h_max - h_min) / pattern["horizontal_res"])
        horizontal = np.linspace(h_min, h_max, count, endpoint=False)[params["horizontal_ids"]]
        vertical = np.linspace(*pattern["vertical_fov_range"], pattern["channels"])[params["channel_ids"]]
        v, h = np.meshgrid(np.radians(vertical), np.radians(horizontal), indexing="ij")
        self.rays = np.array([np.cos(v) * np.cos(h), np.cos(v) * np.sin(h), np.sin(v)]).reshape(3, -1).T
        self.range = sensor["max_distance"]
        self.clip = params["clip"]
        self.period = sensor["update_period"]
        self.next_update = 0

    def observe(self, state):
        if state.time + 1e-9 >= self.next_update:
            # Measure the range change relative to a level sensor at the same height.
            down = self.rays @ np.asarray(state.gravity)
            height = max(state.position[2], 0.0)
            distances = np.minimum(height / np.maximum(down, 1e-9), self.range)
            reference = np.minimum(height / -self.rays[:, 2], self.range)
            self.features = np.clip(distances - reference, *self.clip)
            self.next_update = (math.floor((state.time + 1e-9) / self.period) + 1) * self.period
        return self.features


def stabilize_on_flat_ground(state, prediction, speed, wheel_scale):
    action = prediction.copy()
    # Keep the learned leg corrections around the standing pose. Adjust calf
    # extension at each corner to bring the body back toward level.
    action[:N_LEGS] *= 0.35
    gx, gy, _ = state.gravity
    action[2:N_LEGS:3] += 1.4 * FRONT_SIGN * gx - 0.9 * RIGHT_SIGN * gy

    # Use measured forward speed for the common wheel target and retain the
    # actor's wheel-to-wheel corrections. A steering correction holds world +X.
    wheel_units = WHEEL_TREAD_RADIUS * wheel_scale
    wheels = action[N_LEGS:]
    forward = np.clip(speed + 0.6 * (speed - state.forward_velocity), 0, max(0.25, 1.2 * speed))
    yaw_rate = -1.5 * state.yaw - 0.3 * state.angular_velocity[2]
    wheel_residual = np.clip(0.2 * (wheels - wheels.mean()), -0.25, 0.25)
    wheels[:] = (forward + RIGHT_SIGN * (0.2 * yaw_rate)) / wheel_units + wheel_residual

    # Let the suspension settle, then blend in the controller over 0.7 seconds.
    action *= np.clip((state.time - FLAT_SETTLE_SECONDS) / FLAT_BLEND_SECONDS, 0.0, 1.0)
    return action


class Policy:
    def __init__(self, env, motors, speed, raw_policy, policy_path=ROOT / "policy.onnx"):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.actor = ort.InferenceSession(policy_path, sess_options=options,
                                          providers=["CPUExecutionProvider"])
        policy = env["observations"]["policy"]
        self.angular_scale = policy["base_ang_vel"]["scale"]
        self.velocity_scale = policy["joint_vel"]["scale"]
        self.rest = np.array([motor["rest"] for motor in motors.values()])
        lidar = policy["lidar"]["params"]
        self.lidar = FlatGroundLidar(env["scene"]["lidar_sensor"], lidar) if raw_policy else None
        # The level scan has zero range change on this plane. The policy still
        # receives the measured gravity vector and angular velocity separately.
        self.level_scan = np.zeros(len(lidar["channel_ids"]) * len(lidar["horizontal_ids"]),
                                   dtype=np.float32)
        self.speed = speed
        self.acceleration = env["commands"]["speed"]["max_accel"]
        self.raw_policy = raw_policy
        self.wheel_scale = env["actions"]["joint_wheel"]["scale"]
        self.last_action = np.zeros(N_JOINTS, dtype=np.float32)
        self.input = self.actor.get_inputs()[0]
        self.calls = 0
        self.next_report = 1.0
        self.last_state = None
        self.latency = 0.0
        self.max_tilt = 0.0

    def observe(self, state, *, speed_target=None):
        if self.last_state is not None and state.time < self.last_state.time:
            self.last_action.fill(0)
            if self.lidar is not None:
                self.lidar.next_update = 0
            self.next_report = 1.0
        scan = self.lidar.observe(state) if self.lidar is not None else self.level_scan
        speed = self.speed if speed_target is None else speed_target
        if not self.raw_policy:
            time_after_blend = max(0.0, state.time - (FLAT_SETTLE_SECONDS + FLAT_BLEND_SECONDS))
            speed = min(speed, FLAT_DEFAULT_SPEED + self.acceleration * time_after_blend)
        obs = np.concatenate((
            np.asarray(state.angular_velocity) * self.angular_scale,
            state.gravity,
            [-state.yaw, speed, 0.0],
            np.asarray(state.joint_position)[:N_LEGS] - self.rest[:N_LEGS],
            np.asarray(state.joint_velocity) * self.velocity_scale,
            self.last_action,
            scan,
        ), dtype=np.float32).reshape(1, -1)
        if list(obs.shape) != self.input.shape or not np.isfinite(obs).all():
            raise ValueError(f"Expected finite ONNX observations shaped {self.input.shape}, got {obs.shape}")
        tick = time.perf_counter()
        prediction, = self.actor.run(None, {self.input.name: obs})
        self.latency += time.perf_counter() - tick
        if prediction.shape != (1, N_JOINTS) or not np.isfinite(prediction).all():
            raise ValueError("ONNX returned invalid B2W actions")
        action = prediction[0]
        if not self.raw_policy:
            action = stabilize_on_flat_ground(state, action, speed, self.wheel_scale)
        self.last_action = action
        self.calls += 1
        self.last_state = state
        tilt = math.acos(min(1.0, max(-1.0, -state.gravity[2])))
        self.max_tilt = max(self.max_tilt, tilt)
        if state.time + 1e-9 >= self.next_report:
            x, y, z = state.position
            print(f"{state.time:5.2f}s  x={x:6.2f} m  y={y:5.2f} m  "
                  f"height={z:.2f} m  forward={state.forward_velocity:5.2f} m/s  "
                  f"yaw={math.degrees(state.yaw):.1f}°  tilt={math.degrees(tilt):.1f}°",
                  flush=True)
            self.next_report += 1
        return self.last_action


def load_environment(config_path, raw_policy=False):
    with config_path.open() as config:
        env = yaml.load(config, Loader=IsaacConfigLoader)
    if not raw_policy:
        env["scene"]["robot"]["init_state"]["pos"][2] = FLAT_SPAWN_HEIGHT
    return env


def run_simulation(env, motors, observe, native_path, usd_path, seconds, gui_enabled,
                   world_file=None):
    dt = env["sim"]["dt"]
    decimation = env["decimation"]
    os.environ["GZ_PARTITION"] = f"b2w-policy-{os.getpid()}"
    native = ct.CDLL(str(native_path))
    native.run_b2w.argtypes = [ct.c_char_p, ct.POINTER(Actuator), ct.c_uint, ct.c_uint64,
                               ct.c_bool, ct.c_bool, Infer]
    native.run_b2w.restype = ct.c_int

    with tempfile.TemporaryDirectory(prefix="b2w-gazebo-") as directory:
        world, limits = write_world(Path(directory), usd_path, env, motors, gui_enabled, world_file)
        actuators = (Actuator * N_JOINTS)(*(
            Actuator(name.encode(), motor["rest"], motor["scale"], motor["stiffness"],
                     motor["damping"], motor["effort_limit_sim"], *limits[name])
            for name, motor in motors.items()
        ))
        gui = None
        if gui_enabled:
            gui = subprocess.Popen(["gz", "sim", "-g", "-v", "1", "--render-engine-gui", "ogre"],
                                   start_new_session=True)
            print(f"Gazebo GUI PID {gui.pid}", flush=True)

        @Infer
        def infer(state, output):
            try:
                if gui is not None and gui.poll() is not None:
                    return 1 if gui.returncode == 0 else -1
                action = observe(State.from_buffer_copy(state.contents))
                np.ctypeslib.as_array(output, shape=(N_JOINTS,))[:] = action
                return 0
            except KeyboardInterrupt:
                return 1
            except Exception:
                traceback.print_exc()
                return -1

        try:
            return native.run_b2w(os.fsencode(world), actuators, decimation,
                                  math.ceil(seconds / dt) + 1, gui_enabled,
                                  world_file is not None, infer)
        finally:
            if gui is not None and gui.poll() is None:
                os.killpg(gui.pid, signal.SIGTERM)
                try:
                    gui.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(gui.pid, signal.SIGKILL)
                    gui.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", action="store_true", help="open the Gazebo GUI")
    parser.add_argument("--seconds", type=float, default=10,
                        help="simulated seconds to run (default 10)")
    parser.add_argument("--speed", type=float,
                        help=f"forward speed target in m/s (default {FLAT_DEFAULT_SPEED:g})")
    parser.add_argument("--raw-policy", action="store_true",
                        help="apply the original policy targets directly (default speed command 3 m/s)")
    args = parser.parse_args()
    if args.speed is None:
        args.speed = 3.0 if args.raw_policy else FLAT_DEFAULT_SPEED
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be positive")
    if not math.isfinite(args.speed) or not 0 <= args.speed <= 12:
        parser.error("--speed must be between 0 and 12 m/s")

    env = load_environment(ROOT / "env.yaml", args.raw_policy)
    motors = policy_joints(env)
    policy = Policy(env, motors, args.speed, args.raw_policy)
    dt = env["sim"]["dt"]
    decimation = env["decimation"]
    mode = "raw policy" if args.raw_policy else "flat-ground stabilization"
    print(f"Gazebo Harmonic | ONNX Runtime CPU | policy {1 / (dt * decimation):g} Hz | "
          f"{mode} | speed {args.speed:g} m/s", flush=True)
    start = time.perf_counter()
    result = run_simulation(env, motors, policy.observe, ROOT / ".gazebo-build/libb2w_gazebo.so",
                            ROOT / "robot/b2w/b2w_piper.usda", args.seconds, args.gui)
    if result != 0 or not policy.calls:
        raise SystemExit("Gazebo policy rollout failed")
    x, y, z = policy.last_state.position
    wall = time.perf_counter() - start
    print(f"{policy.calls} inferences in {wall:.2f}s wall time | "
          f"mean ONNX {1000 * policy.latency / policy.calls:.2f} ms | "
          f"final position x={x:.2f} m, y={y:.2f} m, z={z:.2f} m | "
          f"max tilt {math.degrees(policy.max_tilt):.1f}°", flush=True)


if __name__ == "__main__":
    main()
