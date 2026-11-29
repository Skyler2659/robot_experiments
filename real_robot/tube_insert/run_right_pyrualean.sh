#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd -- "$repo_root"

instruction='把桌上的试管放进试管架从左数第2个孔，管口朝上。本轮只有一次放置机会。松爪前可以对准和复核；一旦为放置而松爪，即用完本轮机会。松爪后只撤离、观察结果并安全回到初始位姿。若试管掉落或未留在目标孔内，报告失败并结束，不得重新抓取、扶正或再次放置。根据本轮标定顶视定位试管和目标孔。抓起后、接近目标孔且下探前、松爪撤离后，分别执行 display(robo.artifact("r_wrist.png"))，结合腕部实拍和顶视判断是否夹牢、对孔、放好。'

exec python -m real_robot.insert_tube "$@" \
  --config real_robot/data/configs/lab.right.tube.repeat.local.json \
  --policy pyrualean --hole 2 \
  --model gpt-6.2-sol --reasoning medium \
  --instruction "$instruction"
