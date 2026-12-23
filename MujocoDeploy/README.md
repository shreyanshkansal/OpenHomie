
### Sim2Sim (Mujoco)

Run Sim2Sim in the Mujoco simulator:

## Installation

First install MuJoCo:
```bash
pip install mujoco==3.2.3
```

#### Quick Start: test `deploy.onnx` (HOMIE deploy policy)

`mujoco_deploy_onnx.py` runs `HomieDeploy/deploy.onnx` with the same observations, scales and
PD gains as the real G1 deployment. It needs the `homie` conda env (Python 3.8, `mujoco==3.2.3`,
`onnxruntime`, `numpy`).

```bash
conda activate homie
cd ~/Programs/OpenHomie/MujocoDeploy
python mujoco_deploy_onnx.py                               # viewer, keyboard control
python mujoco_deploy_onnx.py --cmd 0.5 0 0                 # fixed forward command
python mujoco_deploy_onnx.py --push force --push-force 150 # random shoves
python mujoco_deploy_onnx.py --headless --cmd 0.5 0 0 --duration 10
```

Keyboard (click the viewer window first): Up/Down forward/back, Left/Right turn, `,` `.` strafe,
`/` stop, Enter push, Backspace reset. Use `--policy /path/to/policy.onnx` to test another policy.

#### Parameter Description
- `config_name`: Configuration file; default search path is `MujocoDeploy/g1.yaml`.

#### Example: Running G1


```bash
cd ~/OpenHomie/MujocoDeploy
python mujoco_deploy_g1.py 
```

#### Replace Network Model

Once you run play.py from the HomieRL, the exported model is located at `{LEGGED_GYM_ROOT_DIR}/logs/exported/policies/policy.pt`. Update the `policy_path` in the YAML configuration file accordingly.

#### Simulation Results

| G1 - Linear x | G1 - Height low | G1 - Angular Yaw |
|--------------|----------------|------------------|
| ![Linear Motion](./gifs/linx.gif) | ![Height Adjustment](./gifs/height.gif) | ![Yaw Rotation](./gifs/rot.gif) |

## Acknowledgments

This repository is built upon the support and contributions of the following open-source projects:

- [mujoco](https://github.com/google-deepmind/mujoco.git): Providing powerful simulation functionalities.
- [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym)
---
