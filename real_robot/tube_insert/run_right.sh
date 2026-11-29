#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd -- "$repo_root"

instruction='把桌上的试管放进试管架从左数第2个孔，管口朝上。用当前标定顶视和复用网格做几何定位。抓起后、接近目标孔且下探前、松爪撤离后，分别执行 display(robo.artifact("r_wrist.png"))，结合腕部实拍和顶视判断是否夹牢、对孔、放好。右腕照片只用于视觉复核，几何定位与路径继续使用标定顶视。'

exec python -m real_robot.insert_tube "$@" \
  --config real_robot/data/configs/lab.right.tube.repeat.local.json \
  --reuse-world --hole 2 \
  --model gpt-6.2-sol --reasoning medium \
  --instruction "$instruction"
