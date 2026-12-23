# HOMIE Locomotion on the G1 (Joystick Only)

Runs the HOMIE locomotion policy (`HomieDeploy/deploy.onnx`) on a Unitree G1, driven by the
standard Unitree remote. Walking and standing only: no exoskeleton cockpit, pedals, hands or camera.

The robot must hang **fully on the gantry** whenever the controller starts or stops.
Open two terminals and SSH into the robot in each: `ssh g1-wifi` (Wi-Fi) or `ssh g1` (cable).

At login the robot asks `ros:foxy(1) noetic(2) ?`. Press **Ctrl+C** to skip it: this deployment
doesn't use ROS.

## 1. Dry run

Do this first. It checks the remote, sensors and messaging without sending any motor commands,
and without switching off Unitree's built-in controller.

**Terminal 1:**

```bash
sudo ip route add 224.0.0.0/4 dev lo        # once per robot boot ("File exists" = already set)
cd ~/OpenHomie/HomieDeploy/unitree_sdk2/build/bin && ./g1_control eth0 --dry-run
```

**Terminal 2:**

```bash
cd ~/OpenHomie/HomieDeploy/g1_gym_deploy && source ../../.venv/bin/activate && python scripts/deploy_policy.py
```

1. Terminal 2 prints `[Press R2 to calibrate]`. The policy script only reads the robot until R2,
   so terminal 1 prints nothing yet.
2. Press R2 twice. After the first R2, terminal 1 prints `First command received` and terminal 2
   prints `Starting pose calibrated`. After the second, terminal 2 streams observations.
3. Move the sticks and watch the `commands:` line in terminal 2 change.
4. Press Select. Terminal 1 prints `*** E-STOP ...`.
5. Ctrl+C in both terminals.

## 2. Run

### Terminal 1: motor controller

```bash
sudo ip route add 224.0.0.0/4 dev lo        # once per robot boot ("File exists" = already set)
cd ~/OpenHomie/HomieDeploy/unitree_sdk2/build/bin && ./g1_control eth0
```

1. If Unitree's built-in controller is on (always the case after a reboot), it asks:
   `Type y and press Enter to switch it off`. Type `y`. The robot goes limp, then prints
   `Built-in controller switched off (debug mode). OK.`
2. All joints glide to the zero pose over 3 s: legs straight, forearms forward. **No shaking.**
   If anything shakes, press L2+B.

Leave it running.

### Terminal 2: policy

```bash
cd ~/OpenHomie/HomieDeploy/g1_gym_deploy && source ../../.venv/bin/activate && python scripts/deploy_policy.py
```

1. Wait for `[Press R2 to calibrate]`. Until R2 the policy script only reads the robot, and
   `g1_control` keeps holding the zero pose by itself.
2. **R2**: the legs bend into the standing crouch, and terminal 1 prints `First command received`.
3. Lower the gantry until both feet are flat. Keep the harness ready.
4. **R2**: the policy takes over. Let it stand, then use the sticks gently.

### Controls

| Input | Action |
|---|---|
| Left stick up / down | Forward / back, up to 0.6 m/s |
| Left stick left / right | Sideways, up to 0.5 m/s |
| Right stick left / right | Turn, up to 0.8 rad/s |
| R2 while walking | Return to stand pose and hold; R2 again to resume |
| **L2+B** or **Select** | **Emergency stop** |

### Stop

1. **R2**: the robot returns to the stand pose.
2. Raise the gantry until it carries the robot.
3. **Ctrl+C in terminal 1**, then **Ctrl+C in terminal 2**.
4. To power off: `sudo poweroff` on the robot, wait 30 s, then switch off the battery.

## Emergency stops

Each of these puts all motors into damping and the robot goes **limp**. The stop is latched:
restart `g1_control` to recover.

- L2+B or Select on the remote
- Ctrl+C in terminal 1, or its SSH session dropping
- Pelvis tilt past 1.0 rad (about 57 degrees)
- 0.3 s without commands from the policy script

## Troubleshooting

| Symptom | Fix |
|---|---|
| Motors shake as soon as `g1_control` starts | Unitree's built-in controller is still on. Press L2+B, restart `g1_control`, answer `y`. Don't use `--skip-mode-check`. |
| `FAILED to switch off the built-in controller` | Use the remote: L1+A, L2+R2, L2+A, L2+B. Or reboot the robot. |
| No `First command received` in terminal 1 after the first R2 | Run the `ip route` line, then restart both programs. |
| `ModuleNotFoundError: No module named 'utils'` | Run the policy from `~/OpenHomie/HomieDeploy/g1_gym_deploy` with `.venv` activated. |
| `ssh g1-wifi` fails | See [G1_WIRELESS_SSH.md](G1_WIRELESS_SSH.md), or use the cable and `ssh g1`. |

## Known issues

- **Weak turning.** The deploy code scales the turn command by 0.25; training used 0.5.

## Poses and joint control

Every joint is under PD position control from the moment `g1_control` takes over:
torque = Kp × (target − angle) − Kd × velocity, with the same Kp/Kd in every phase. The targets
are **absolute joint angles**, not deltas. Only the targets change between phases:

| Phase | Legs | Waist and arms |
|---|---|---|
| `g1_control` start, first 3 s | glide from the current angles to the zero pose | same |
| Before the first R2 | hold the zero pose (`g1_control` alone; the policy script only reads) | hold 0 |
| First R2 (`calibrate()`) | step to the stand pose, at most 0.05 rad every 0.05 s, then hold it | hold 0 |
| Second R2 | policy at 50 Hz: target = stand pose + α × action × 0.25, α ramping 1/6 … 5/6 over the first 5 steps (0.1 s), then 1. Same after every R2 resume. | hold 0 |

The policy controls only the 12 leg joints. Nothing sends arm targets in this setup, so the
waist and arms stay at 0 the whole time.

**Zero pose (Unitree's reference, set by `g1_control`):** every joint at 0 rad. Legs straight,
knees locked. Note that elbow = 0 rad is *not* a straight arm: the elbow is bent about 90°, so
the forearms point forward and the arms look raised.

**Stand pose (HOMIE's default pose, set by the first R2):** the slight crouch the policy was
trained from. Only three joints per leg differ from the zero pose:

| Joint (each leg) | Zero pose | Stand pose |
|---|---|---|
| Hip pitch | 0 | −0.1 rad (≈ −6°) |
| Knee | 0 (straight) | 0.3 rad (≈ 17°) |
| Ankle pitch | 0 | −0.2 rad (≈ −11°) |
| Hip roll, hip yaw, ankle roll, waist, arms | 0 | 0 |

## Setup reference

| Item | Value |
|---|---|
| Robot | G1 EDU, 29 DoF, no hands |
| Login | `unitree` / `123` |
| Wired address | `192.168.123.164` (`ssh g1`) |
| Wi-Fi address | `10.42.0.2` via the laptop hotspot (`ssh g1-wifi`), see [G1_WIRELESS_SSH.md](G1_WIRELESS_SSH.md) |
| Code | `~/OpenHomie` |
| Python environment | `~/OpenHomie/.venv` |
| Policy | `HomieDeploy/deploy.onnx`, or set `HOMIE_POLICY=/path/to/policy.onnx` |

`g1_control` (C++) drives the motors and owns the safety stops. `deploy_policy.py` (Python)
runs the policy at 50 Hz. They talk over LCM, which stays on the robot.

### Changes from upstream HOMIE

- Joystick sticks drive the robot; height fixed at 0.74 m (`cheetah_state_estimator.py`).
- `g1_control.cpp`: reads the remote in debug mode, latched e-stop, switches off Unitree's
  built-in controller at start-up, `--dry-run`.
- `deployment_runner.py`: stand-up step reaches the intended pose (upstream added the default
  leg angles twice); holds the stand pose while waiting for R2; fall check no longer crashes;
  blends the policy in over 0.1 s after each policy start (softer handoff, see Poses).
- NumPy 1.24+ support, default policy path, LCM kept local (`ttl=0`).
- Added `unitree_sdk2/example/wireless_controller/advanced_gamepad.hpp`, which upstream
  includes but never shipped.

## Updating the code

Edit and commit on the laptop, then sync the robot. The robot's `.venv` and `build/` are not in Git.

```bash
# laptop (one-time: git remote add g1 g1-wifi:OpenHomie)
git push g1 main:laptop-main
# robot
cd ~/OpenHomie && git merge --ff-only laptop-main
cd HomieDeploy/unitree_sdk2/build && cmake .. && make g1_control    # if g1_control.cpp changed
```

## Simulator test

Runs `deploy.onnx` in MuJoCo with the same inputs, scales and gains as the robot:

```bash
pip install mujoco==3.2.3 onnxruntime numpy
cd MujocoDeploy && python mujoco_deploy_onnx.py
```

Arrow keys: forward/back and turn. `,` `.`: strafe. `/`: stop. Enter: push the robot.
Add `--push force --push-force 250` for random shoves.
