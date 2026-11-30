"""Sim2sim test of HomieDeploy/deploy.onnx in MuJoCo.

Mirrors the real-robot pipeline (HomieDeploy/g1_gym_deploy + unitree_sdk2/g1_control.cpp):
same observation layout and scales, same 6-step history, same action scale,
same PD gains as g1_control.cpp, arms and waist held at zero, height fixed at 0.74.

Install:  pip install mujoco==3.2.3 onnxruntime numpy
Run:      python mujoco_deploy_onnx.py                      # viewer, keyboard control
          python mujoco_deploy_onnx.py --cmd 0.5 0 0         # viewer, fixed command
          python mujoco_deploy_onnx.py --headless --cmd 0.5 0 0 --duration 10
          python mujoco_deploy_onnx.py --push vel --push-vel 0.5          # training-style pushes
          python mujoco_deploy_onnx.py --push force --push-force 150      # out-of-distribution pushes

Push types:
  vel    Like training (legged_gym _push_robots): every --push-interval seconds the pelvis
         horizontal velocity is set to a random value in [-push_vel, +push_vel] for x and y.
         Training used 0.5 m/s every 4 s.
  force  Not seen in training: a real external force on the upper torso (torso_link, ~0.3 m
         above the pelvis, so it also tips the body), random horizontal direction, magnitude
         uniform in [0.5, 1] * --push-force newtons, held for --push-duration seconds, at
         random times (interval jittered 0.5x to 1.5x). Robot mass is ~34 kg, so
         150 N for 0.15 s is an impulse of ~22 N*s, roughly a 0.65 m/s kick.

Keyboard (click the viewer window first):
  Up / Down      forward / backward speed  (+-0.1 m/s, max 0.6)
  , / .          strafe left / right       (+-0.1 m/s, max 0.5)
  Left / Right   turn left / right         (+-0.1 rad/s, max 0.8)
  /              stop (all commands to zero)
  Enter          push the robot now (current push type; velocity type if none chosen)
  Backspace      reset the simulation (MuJoCo viewer default)
"""
import os

# On GNOME Wayland with display scaling, the native-Wayland GLFW backend renders the
# viewer into only part of the window. Use the X11 backend (via Xwayland) instead.
# Override by setting PYGLFW_LIBRARY_VARIANT yourself.
os.environ.setdefault("PYGLFW_LIBRARY_VARIANT", "x11")

import argparse
import collections
import pathlib
import threading
import time

import mujoco
import mujoco.viewer
import numpy as np
import onnxruntime as ort

ROOT = pathlib.Path(__file__).resolve().parents[1]
POLICY = ROOT / "HomieDeploy" / "deploy.onnx"
XML = ROOT / "HomieRL" / "legged_gym" / "resources" / "robots" / "g1_description" / "g1.xml"

# 27 joints in the MuJoCo model = robot's 29 motors minus waist roll/pitch,
# the same order as StateEstimator.joint_idxs in the deploy code.
N_JOINTS = 27
N_ACT = 12
DEFAULT = np.array([-0.1, 0.0, 0.0, 0.3, -0.2, 0.0,
                    -0.1, 0.0, 0.0, 0.3, -0.2, 0.0] + [0.0] * 15)

# Kp/Kd from unitree_sdk2/g1_control.cpp, waist roll/pitch (indices 13, 14) removed.
KP_29 = [150, 150, 150, 300, 40, 40, 150, 150, 150, 300, 40, 40, 300, 300, 300,
         150, 150, 150, 100, 10, 10, 5, 150, 150, 150, 100, 10, 10, 5]
KD_29 = [2, 2, 2, 4, 2, 2, 2, 2, 2, 4, 2, 2, 5, 5, 5,
         4, 4, 4, 1, 0.5, 0.5, 0.5, 4, 4, 4, 1, 0.5, 0.5, 0.5]
KEEP = [i for i in range(29) if i not in (13, 14)]
KP = np.array(KP_29, dtype=np.float64)[KEEP]
KD = np.array(KD_29, dtype=np.float64)[KEEP]

# Observation scales from HomieDeploy/g1_gym_deploy/envs/lcm_agent.py
CMD_SCALE = np.array([2.0, 2.0, 0.25, 1.0])
ANG_VEL_SCALE = 0.5
DOF_VEL_SCALE = 0.05
ACTION_SCALE = 0.25
HEIGHT_CMD = 0.74
HISTORY = 6

SIM_DT = 0.002
DECIMATION = 10  # 50 Hz policy, same as the robot

LIMITS = np.array([0.6, 0.5, 0.8])


def gravity_in_body(quat_wxyz):
    w, x, y, z = quat_wxyz
    # R^T @ [0, 0, -1]
    return np.array([-2 * (x * z - w * y),
                     -2 * (y * z + w * x),
                     -(1 - 2 * (x * x + y * y))])


def make_obs(d, cmd, action):
    q = d.qpos[7:7 + N_JOINTS]
    dq = d.qvel[6:6 + N_JOINTS]
    omega = d.qvel[3:6]  # free-joint angular velocity is in the body frame
    commands = np.array([cmd[0], cmd[1], cmd[2], HEIGHT_CMD])
    return np.concatenate([
        commands * CMD_SCALE,
        omega * ANG_VEL_SCALE,
        gravity_in_body(d.qpos[3:7]),
        q - DEFAULT,
        dq * DOF_VEL_SCALE,
        action,
    ]).astype(np.float32)


def setup_camera(cam, m):
    """Follow the pelvis from 3 m away so the whole robot stays in view while walking."""
    cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    cam.trackbodyid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "pelvis")
    cam.distance = 3.0
    cam.elevation = -15.0
    cam.azimuth = 135.0
    cam.lookat[:] = [0.0, 0.0, 0.65]  # tracking shifts this with the pelvis, so it sets the framing


def reset(m, d):
    mujoco.mj_resetData(m, d)
    d.qpos[2] = 0.8
    d.qpos[7:7 + N_JOINTS] = DEFAULT
    mujoco.mj_forward(m, d)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--policy", default=str(POLICY))
    p.add_argument("--cmd", type=float, nargs=3, default=[0.0, 0.0, 0.0],
                   metavar=("VX", "VY", "YAW"))
    p.add_argument("--headless", action="store_true")
    p.add_argument("--duration", type=float, default=600.0)
    p.add_argument("--push", choices=["none", "vel", "force"], default="none",
                   help="automatic push type (see top of file)")
    p.add_argument("--push-vel", type=float, default=0.5, help="vel pushes: max velocity in m/s")
    p.add_argument("--push-force", type=float, default=150.0, help="force pushes: max force in N")
    p.add_argument("--push-duration", type=float, default=0.15, help="force pushes: seconds held")
    p.add_argument("--push-interval", type=float, default=4.0, help="seconds between automatic pushes")
    p.add_argument("--seed", type=int, default=0)
    args = p.parse_args()

    m = mujoco.MjModel.from_xml_path(str(XML))
    m.opt.timestep = SIM_DT
    d = mujoco.MjData(m)
    assert m.nu == N_JOINTS, f"expected {N_JOINTS} actuators, got {m.nu}"

    sess = ort.InferenceSession(args.policy, providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name

    cmd = np.clip(np.array(args.cmd, dtype=np.float64), -LIMITS, LIMITS)
    lock = threading.Lock()
    rng = np.random.default_rng(args.seed)
    push_request = [False]
    torso = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "torso_link")

    def on_key(key):
        step = {265: (0, 0.1), 264: (0, -0.1),       # up / down
                44: (1, 0.1), 46: (1, -0.1),         # , / .
                263: (2, 0.1), 262: (2, -0.1)}       # left / right
        with lock:
            if key in step:
                i, dv = step[key]
                cmd[i] = np.clip(round(cmd[i] + dv, 2), -LIMITS[i], LIMITS[i])
            elif key == 47:                          # /
                cmd[:] = 0.0
            elif key == 257:                         # Enter
                push_request[0] = True
                return
            else:
                return
            print(f"cmd  vx={cmd[0]:+.1f}  vy={cmd[1]:+.1f}  yaw={cmd[2]:+.1f}")

    state = {}

    def restart():
        reset(m, d)
        state["action"] = np.zeros(N_ACT, dtype=np.float32)
        state["target"] = DEFAULT[:N_ACT].copy()
        state["hist"] = collections.deque([np.zeros(76, dtype=np.float32)] * HISTORY, maxlen=HISTORY)
        state["counter"] = 0
        state["next_push"] = args.push_interval
        state["pushes"] = 0
        state["force_until"] = -1.0
        d.xfrc_applied[:] = 0.0

    def push():
        state["pushes"] += 1
        if args.push == "force":
            ang = rng.uniform(0, 2 * np.pi)
            f = rng.uniform(0.5, 1.0) * args.push_force
            d.xfrc_applied[torso, 0:2] = f * np.array([np.cos(ang), np.sin(ang)])
            state["force_until"] = d.time + args.push_duration
            print(f"t={d.time:6.2f}s  push #{state['pushes']}: {f:.0f} N on torso for "
                  f"{args.push_duration:.2f}s, direction {np.degrees(ang):.0f} deg, "
                  f"impulse {f * args.push_duration:.1f} N*s")
        else:
            v = rng.uniform(-args.push_vel, args.push_vel, 2)
            d.qvel[0:2] = v
            print(f"t={d.time:6.2f}s  push #{state['pushes']}: pelvis velocity set to "
                  f"({v[0]:+.2f}, {v[1]:+.2f}) m/s, |v|={np.linalg.norm(v):.2f}")

    restart()
    full_target = DEFAULT.copy()

    def step():
        if args.push != "none" and d.time >= state["next_push"]:
            jitter = rng.uniform(0.5, 1.5) if args.push == "force" else 1.0
            state["next_push"] += args.push_interval * jitter
            push()
        if state["force_until"] >= 0 and d.time >= state["force_until"]:
            d.xfrc_applied[torso, :] = 0.0
            state["force_until"] = -1.0
        if push_request[0]:
            push_request[0] = False
            push()
        full_target[:N_ACT] = state["target"]
        d.ctrl[:] = KP * (full_target - d.qpos[7:7 + N_JOINTS]) - KD * d.qvel[6:6 + N_JOINTS]
        mujoco.mj_step(m, d)
        state["counter"] += 1
        if state["counter"] % DECIMATION == 0:
            with lock:
                c = cmd.copy()
            state["hist"].append(make_obs(d, c, state["action"]))
            obs = np.concatenate(state["hist"])[None, :]
            act = sess.run(None, {in_name: obs})[0][0]
            state["action"] = np.clip(act, -100, 100).astype(np.float32)
            state["target"] = state["action"] * ACTION_SCALE + DEFAULT[:N_ACT]

    if args.headless:
        n = int(args.duration / SIM_DT)
        start_xy = d.qpos[:2].copy()
        min_h = 10.0
        for i in range(n):
            step()
            min_h = min(min_h, d.qpos[2])
            if d.qpos[2] < 0.5:
                print(f"FELL at t={d.time:.2f}s after {state['pushes']} pushes")
                break
            if (i + 1) % int(1.0 / SIM_DT) == 0:
                t = (i + 1) * SIM_DT
                print(f"t={t:5.1f}s  pelvis z={d.qpos[2]:.3f}  xy=({d.qpos[0]:+.2f},{d.qpos[1]:+.2f})  "
                      f"body vel=({d.qvel[0]:+.2f},{d.qvel[1]:+.2f})  yaw rate={d.qvel[5]:+.2f}")
        dist = d.qpos[:2] - start_xy
        print(f"done: min pelvis z={min_h:.3f} ({'FELL' if min_h < 0.5 else 'stayed up'}), "
              f"pushes={state['pushes']}, moved ({dist[0]:+.2f}, {dist[1]:+.2f}) m")
        return

    print(__doc__.split("Keyboard")[1])
    threads_before = set(threading.enumerate())
    with mujoco.viewer.launch_passive(m, d, key_callback=on_key) as viewer:
        setup_camera(viewer.cam, m)
        t0 = time.time()
        while viewer.is_running() and time.time() - t0 < args.duration:
            tic = time.time()
            if d.time < 1e-9:  # viewer Backspace reset
                restart()
            step()
            viewer.sync()
            dt = SIM_DT - (time.time() - tic)
            if dt > 0:
                time.sleep(dt)

    # Let the viewer's render thread finish tearing down its window before Python's exit
    # handlers call glfw.terminate(); otherwise the two can deadlock and the script hangs.
    for t in set(threading.enumerate()) - threads_before:
        t.join(timeout=5.0)


if __name__ == "__main__":
    main()
