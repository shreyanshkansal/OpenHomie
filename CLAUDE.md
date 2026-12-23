# CLAUDE.md

This file exists only on the `dev` branch. Do not merge it into `main`.
English first, then Traditional Chinese (Taiwan).

---

## English

### Goal of this repo for us

HOMIE is an older project. We do **not** retrain it. We use this repo for two things only:

1. **Deploying the HOMIE locomotion policy on our real Unitree G1** (joystick only, no exoskeleton
   cockpit, pedals, hands or camera).
2. **Testing the policy in MuJoCo** on the laptop before running it on the robot.

So ignore Isaac Gym, `HomieRL` training (`train.py`, `play.py`), wandb and GPU training setup.
Don't try to install Isaac Gym. `HomieRL` is kept only for the robot model files
(`HomieRL/legged_gym/resources/robots/g1_description/`) that MuJoCo loads.

### Key documents

| File | What it covers |
|---|---|
| `HomieDeploy/G1_WIRELESS_SSH.md` | How to set up SSH from the laptop to the real G1 (wired, then Wi-Fi through a laptop hotspot). |
| `HomieDeploy/README_ONLY_LOCO_MARMOT.md` | How this repo is set up and run on the real G1: dry run, run, controls, e-stops, troubleshooting, and our changes from upstream. |
| `MujocoDeploy/README.md` | How to run the MuJoCo sim test. |

### Environments

- **Laptop:** conda env `homie` (Miniforge at `~/miniforge3`, Python 3.8). It's the default
  interpreter for this repo in VS Code (`.vscode/settings.json`).
- **Robot (Jetson Orin):** `~/OpenHomie/.venv`, separate from the laptop env.

### MuJoCo test

```bash
conda activate homie
cd ~/Programs/OpenHomie/MujocoDeploy
python mujoco_deploy_onnx.py                               # viewer, keyboard control
python mujoco_deploy_onnx.py --headless --cmd 0.5 0 0 --duration 10
```

`mujoco_deploy_onnx.py` runs `HomieDeploy/deploy.onnx` with the same observations, scales and PD
gains as the robot. `mujoco_deploy_g1.py` is the old upstream script (needs a training `.pt`); don't use it.

### Real G1

- Robot: G1 EDU, 29 DoF, no hands. Login `unitree`. Wired `192.168.123.164` (`ssh g1`),
  Wi-Fi `10.42.0.2` (`ssh g1-wifi`).
- `g1_control` (C++, `HomieDeploy/unitree_sdk2`) drives the motors and owns the safety stops.
  `deploy_policy.py` (Python, `HomieDeploy/g1_gym_deploy`) runs the policy at 50 Hz. They talk
  over LCM, which stays on the robot.
- Safety first: the robot must hang on the gantry when the controller starts or stops. Always
  do the `--dry-run` first after code changes. Never send motor commands to the robot without
  the user's explicit go-ahead.
- This laptop has an Intel Wi-Fi card (`iwlwifi`); the wireless guide was written for a
  MediaTek card, so the hotspot part may need changes here.

---

## 繁體中文（台灣）

### 這個 repo 對我們的用途

HOMIE 是比較舊的專案，我們**不重新訓練**。這個 repo 只用來做兩件事：

1. **在實體 Unitree G1 上部署 HOMIE 的行走 policy**（只用搖桿控制，不用外骨骼駕駛艙、
   踏板、靈巧手或相機）。
2. **在筆電上用 MuJoCo 測試 policy**，確認沒問題再上實機。

所以 Isaac Gym、`HomieRL` 的訓練（`train.py`、`play.py`）、wandb 和 GPU 訓練環境都不用管，
也不要嘗試安裝 Isaac Gym。保留 `HomieRL` 只是為了 MuJoCo 要載入的機器人模型檔
（`HomieRL/legged_gym/resources/robots/g1_description/`）。

### 重要文件

| 檔案 | 內容 |
|---|---|
| `HomieDeploy/G1_WIRELESS_SSH.md` | 筆電 SSH 連線到實體 G1 的設定方式（先有線，再透過筆電熱點走 Wi-Fi）。 |
| `HomieDeploy/README_ONLY_LOCO_MARMOT.md` | 這個 repo 在實體 G1 上的設定與執行方式：dry run、正式執行、操控方式、緊急停止、疑難排解，以及我們對原版的修改。 |
| `MujocoDeploy/README.md` | MuJoCo 模擬測試的執行方式。 |

### 執行環境

- **筆電：** conda 環境 `homie`（Miniforge 安裝在 `~/miniforge3`，Python 3.8）。在 VS Code 中是
  這個 repo 的預設 interpreter（`.vscode/settings.json`）。
- **機器人（Jetson Orin）：** `~/OpenHomie/.venv`，和筆電的環境是分開的。

### MuJoCo 測試

```bash
conda activate homie
cd ~/Programs/OpenHomie/MujocoDeploy
python mujoco_deploy_onnx.py                               # 開視窗，用鍵盤控制
python mujoco_deploy_onnx.py --headless --cmd 0.5 0 0 --duration 10
```

`mujoco_deploy_onnx.py` 跑的是 `HomieDeploy/deploy.onnx`，observation、scale 和 PD 增益都和實機
一致。`mujoco_deploy_g1.py` 是原版的舊腳本（需要訓練產生的 `.pt`），不要用。

### 實體 G1

- 機器人：G1 EDU，29 自由度，沒有手。帳號 `unitree`。有線 `192.168.123.164`（`ssh g1`），
  Wi-Fi `10.42.0.2`（`ssh g1-wifi`）。
- `g1_control`（C++，`HomieDeploy/unitree_sdk2`）負責驅動馬達和所有安全停止機制。
  `deploy_policy.py`（Python，`HomieDeploy/g1_gym_deploy`）以 50 Hz 執行 policy。兩者透過
  LCM 溝通，LCM 封包只留在機器人本機。
- 安全第一：控制程式啟動或停止時，機器人必須吊在龍門架上。改過程式後一律先跑 `--dry-run`。
  沒有使用者明確同意，絕不對機器人送出馬達指令。
- 這台筆電的 Wi-Fi 網卡是 Intel（`iwlwifi`），無線設定文件是照 MediaTek 網卡寫的，
  熱點的部分在這台可能需要調整。
