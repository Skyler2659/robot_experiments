#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd -- "$repo_root"

instruction='把桌上的试管管口朝上放进试管架任一空孔。用顶视初定位，抓取前用 display(robo.artifact("l_wrist.png")) 查看左腕画面，辅助校正夹爪对中和抓取角度，确认两指跨住管身后再闭爪。短抬后用左腕画面确认试管随夹爪移动，松爪撤离后确认试管放稳。'

exec python -m real_robot.insert_tube "$@" \
  --config real_robot/data/configs/lab.left.tube.repeat.local.json \
  --reuse-world --model gpt-6.2-sol --reasoning medium \
  --instruction "$instruction"
