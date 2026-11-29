#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd -- "$repo_root"

exec python -m real_robot.insert_tube "$@" \
  --config real_robot/data/configs/lab.right.tube.repeat.local.json \
  --policy pyrualean --hole 2 \
  --model gpt-6.2-sol --reasoning medium
