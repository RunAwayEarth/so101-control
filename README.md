# SO101 阶段 1：关节读写实验

对应 `/mnt/d/KnowledgeBase/SO101-session.md` 第 3 节。本项目使用 `../lerobot` 的本地源码，而不是按笔记中的版本号猜接口。

## 接口对照

- `robots/so_follower/so_follower.py` 的 `get_observation()` 同步读 `Present_Position`，再把关节键命名为 `elbow_flex.pos` 等。
- `send_action()` 去掉 `.pos` 后缀，把关节目标写到 `Goal_Position`。本实验直接用底层电机总线，只选中 `elbow_flex`，不调用会配置整机的 follower `connect()`。
- `read_joints.py` 从 `follower_arm.json` 载入 `MotorCalibration`，核对关节与电机 ID、校准上下限及电机内的校准。前五个关节用角度（校准范围中点为 0°），夹爪用 0–100 的归一化位置。

## 六关节只读对照

```sh
mkdir -p experiments
.venv/bin/python joint_experiment.py record experiments/off-new.csv
.venv/bin/python joint_experiment.py record experiments/on-new.csv --cameras
```

默认每组 10 秒、目标 30 Hz。相机组预热后用 `/dev/camera-top` 和 `/dev/camera-wrist` 采集 320×240、30 FPS、MJPG，每轮取各自最近一帧，不存图像且不等待新帧。`t_s` 是本轮开始相对于采样开始的单调时间；`bus_ms` 是六关节读取耗时；`work_ms` 另含取相机帧的时间，不含 CSV 写入和休眠。`period_ms` 是实际相邻循环起点间隔，由程序打印。已有实测在 `experiments/cameras-off.csv` / `experiments/cameras-on.csv`；如需确认差异，交替顺序重复，不要从单组样本推断相机提高了速度。

## 单肘关节实验（现场操作）

先运行 `.venv/bin/python joint_experiment.py hold-elbow`（只读），检查位置模式、扭矩和当前位置。仅在现场确认机械臂受到支撑、工作台净空、没有其他程序控制串口且能随时切断舵机电源时，才加 `--confirm-clear`。此时程序只给肘关节写入当前位置作为保持目标，核对读回值，再按需上扭矩；关节离校准上下限不足 2° 或位置不稳定时不写入。如果要在扭矩关闭时调整姿态，应先断开舵机电源并支撑机械臂。退出不会自动卸扭矩。

确认肘关节保持稳定后，第一次选择确认有空余行程的方向，从 2° 开始：

```sh
.venv/bin/python joint_experiment.py move-elbow experiments/elbow.csv --delta-deg 2 --confirm-clear
.venv/bin/python plot_elbow.py experiments/elbow.csv experiments/elbow.svg
```

只向肘关节发目标，单次实验位移最多 5°，目标每 100 ms 最多变 0.2°；这是**目标变化率**，不是舵机的实际速度上限。达到目标 ±0.5° 并连续读到 3 次才报告到位；读数越界、跟踪误差超过 2°、或 6 秒超时均停止发新目标。退出不改变扭矩，**不保证机械臂停止追赶最后下发的目标**，也不会自动回原位。CSV 分别记录实测与指令提交时刻；SVG 用阶梯线显示目标、折线显示反馈。使用新文件名，避免覆盖既有实验记录。

离线测试：`.venv/bin/python -m unittest discover -s tests -v`。
