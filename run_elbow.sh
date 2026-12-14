#!/bin/sh
set -eu
cd -- "$(dirname -- "$0")"

confirm() {
  printf '%s 输入 yes 继续：' "$1" >&2
  IFS= read -r answer && [ "$answer" = yes ] || {
    printf '已取消。\n' >&2
    exit 1
  }
}

confirm '将删除 experiments/elbow* 旧文件。请确认数据已备份、机械臂有支撑、运动范围净空且可随时切断舵机电源。'
mkdir -p experiments
rm -f -- experiments/elbow*
uv run python read_joints.py
uv run python joint_experiment.py hold-elbow
confirm '请核对上方只读结果，确认可以给肘关节上扭矩。'
uv run python joint_experiment.py hold-elbow --confirm-clear
confirm '确认关节保持稳定、正方向有 2° 空间。退出脚本不会卸扭矩。'
uv run python joint_experiment.py move-elbow experiments/elbow.csv --delta-deg 2 --confirm-clear
uv run python plot_elbow.py experiments/elbow.csv experiments/elbow.svg
