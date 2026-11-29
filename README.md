# Embodied2Code 真机实验

在连接 PiPER 双臂和三路相机的 Linux 工作站上运行。一次 `run` 会采集顶视和左右腕图像，重建 CodeWorld，然后自动启动策略控制机械臂。

## 首次配置工作站

激活实验室已能运行双臂 PiPER 的 LeRobot 环境（Python 3.10–3.12），在仓库根目录执行：

```bash
python -m pip install -e .
cp real_robot/data/configs/lab.example.json real_robot/data/configs/lab.local.json
python -m codeworld.cli setup-runtime "$PWD/runtime"
```

如已有重建运行时，可直接在 `lab.local.json` 的 `reconstruction.runtime` 填其绝对路径，跳过最后一条命令。现场需要填入双臂电机映射、基座及工具标定、三路相机内外参，并接好时间戳、运动规划和停止接口。具体字段见[双臂工作站接入说明](docs/lab.md)。

## 接入模型

初始重建会调用工作站上的 Codex CLI。若尚未安装，可运行 `npm install -g @openai/codex`。用以下任一种方式登录，重建程序会从 Codex 的 `auth.json` 读取凭据。

**用 ChatGPT 账号登录**

```bash
codex -c 'cli_auth_credentials_store="file"' login
```

**用 OpenAI API Key 登录**（在 Bash 里输入，密钥不会回显）

```bash
read -rsp 'OpenAI API Key: ' OPENAI_API_KEY
echo
export OPENAI_API_KEY
printenv OPENAI_API_KEY | codex -c 'cli_auth_credentials_store="file"' login --with-api-key
```

## 输入指令并启动策略

首次联调先采一组图像和双臂状态，核对相机视角和姿态：

```bash
CFG=real_robot/data/configs/lab.local.json
python -m real_robot capture --config "$CFG"
```

在同一终端执行下面的命令。把 `--instruction` 引号里的文字换成本轮目标。重建成功后，策略会直接向现场驱动发送动作。

```bash
python -m real_robot run --config "$CFG" --task pack \
  --instruction '把桌上的红色方块放进盒子里' --output runs/pack-001
```

`--task` 可选 `insert`（插管）、`pack`（装箱）或 `tower`（搭塔）。省略 `--instruction` 会使用该任务的预设指令。动作决策默认通过 Codex CLI 使用 `gpt-6-astra`，换模型时加 `--model 模型名`。

**让动作策略直接调用兼容 API** 时，在同一条 `run` 命令末尾追加以下参数。先将服务密钥设为环境变量 `POLICY_API_KEY`，并将地址和模型名换成服务实际提供的值。初始重建继续使用上一步登录的 Codex CLI，重建模型在 `lab.local.json` 的 `reconstruction.model` 设置。

```text
--runtime openai --base-url https://你的服务地址/v1 --api-key-env POLICY_API_KEY --model 模型名
```

## 真机右臂插管

在已完成标定的右臂单臂 PiPER 工作站上，传入含 RealSense 顶视和墙体排除项的现场配置：

```bash
python -m real_robot.insert_tube \
  --config real_robot/data/configs/lab.right.tube.repeat.local.json
```

脚本先让右臂回零，再通过 `real_robot run --task insert` 复用固定工位场景并执行。默认目标是从左数第二个空孔，对准后直接松爪。可用 `--instruction` 指定试管和孔位。启用人工审核的配置仍需审核本轮 `approvals/` 内的请求。

真机 Codex 任务默认自动批准本轮机器人工具调用，审批记录保存在 `approvals/`。机械臂动作仍经过现场规划、配置的碰撞检查和控制器保护。需要人工审核时，在现场配置中设置 `"manual_motion_review": true`。

策略确认放置成功并撤回起始位姿后，脚本确认六个关节回零并写入 `joint-zero.json`。策略失败时应先核对现场状态。加 `--dry-run` 可离线检查配置和启动命令。

### 固定工位复用场景，由 Codex 规划

保留相机、桌面和固定支架的位置，把一支试管平放在桌面上，留出目标孔。本站右臂配置复用 `runtime/right-tube-prior` 中的固定工位场景。该场景与 `right-seat-001` 放置成功并回零时使用的几何一致，每轮用当前顶视刷新试管和管架的位姿。

从 `lerobot` 环境运行以下脚本，使用 `gpt-6.2-sol` 和 `medium` 推理强度完成第二孔实验。顶视负责几何定位，右腕照片用于复核夹持、对孔和放置。可加 `--dry-run` 检查启动参数，或用 `--output` 指定实验目录。

```bash
./real_robot/tube_insert/run_right.sh
```

```bash
python -m real_robot.insert_tube \
  --config real_robot/data/configs/lab.right.tube.repeat.local.json \
  --hole 2 --output runs/tube-insert/right-reuse-001
```

这一入口调用 `real_robot run --task insert`。CodeWorld 导入已建好的几何，Codex 根据本轮顶视更新可移动物体位姿后自行规划。结果写入 `result.json`，`integration.json` 记录场景来源。省略 `--output` 时，本轮自动创建 `runs/tube-insert/right-*` 子目录。

### Pyrualean 真机基线

在 `lerobot` 环境下运行 `./real_robot/tube_insert/run_right_pyrualean.sh`。基线使用同一右臂、顶视和右腕相机，模型为 `gpt-6.2-sol`，推理强度为 `medium`。策略通过原始图像、相机标定和关节反馈决策。底层保留机械臂和固定工位碰撞检查，试管、管架和夹持物的净空由策略根据当轮画面判断。记录写入 `runs/tube-insert/right-pyrualean-*`。可加 `--dry-run` 核对启动参数。

每轮只允许一次放置。试管掉落或未留在目标孔内时，撤离、观察并报告失败。控制器确认夹持接触后，首次有开度变化的开爪会锁住后续闭爪。动作记录中的 `placement_release_used` 标明这一状态。

插管入口默认使用 `/dev/r_wrist` 同步记录右腕图像。各观测包保存 `r_wrist.png`，对应 `capture.json` 的 `metadata.recording_views` 记录两路时间戳和偏差。录像保存在 `videos/top.mp4` 和 `videos/r_wrist.mp4`，按同一采样时序写入。右腕图像用于记录，试管定位使用顶视。

### 真机叠碗

将碗和倒扣的杯子分开放在顶视可见的桌面上。两组任务都是把碗叠到杯子上，碗口朝上。每轮只允许一次放置松爪。

```bash
# CodeWorld
./real_robot/bowl_stack/run_right.sh
# PyRUA-Lean
./real_robot/bowl_stack/run_right_pyrualean.sh
```

CodeWorld 首次从本轮标定顶视重建，验证碗和倒扣杯分别建模后，将初始场景保存到 `runtime/right-bowl-stack-prior`。后续每轮导入该场景，并在首次动作前用本轮顶视更新这两个物体的位姿。PyRUA-Lean 使用本轮相机画面和机器人状态判断，底层沿用固定工位碰撞检查。两组记录写入 `runs/bowl-stack/`。用 `--dry-run` 可以检查命令和场景模式。

### 工位专用插管脚本

在复用命令上显式加 `--scripted` 可运行工位专用流程。该流程用顶视定位管口、管底和孔列，执行工位设定的搬运和下探步骤。运行状态写入 `reuse-result.json`，右腕关键照片在本轮的 `r_wrist/` 内。

如需逐步观察，在专用脚本命令末尾加 `--manual-review`，按下表在本轮目录写入确认文件。像素坐标以原图左上角为原点，先横向后纵向。

| 照片 | 确认后写入的文件 | JSON 内容 |
|---|---|---|
| `initial-top.png` | `layout-review.json` | `{"target_empty":true}` |
| `lifted.png` | `grasp-review.json` | `{"held":true}` |
| `carry-2.png` 和 `carry-3.png` | `tube-endpoints.json` | `{"pixels":[[[u2口,v2口],[u2底,v2底]],[[u3口,v3口],[u3底,v3底]]]}`，用实际数字替换坐标 |
| `aligned.png` | `release-review.json` | `{"aligned":true}` |
| `seated.png` | `seat-review.json` | `{"seated":true}` |
| `released.png` | `placed-review.json` | `{"placed":true}` |

若管底需要轻微对准修正，可在 `release-review.json` 中写入 `{"correction_W_m":[dx,dy,dz]}`。脚本先抬高再修正，检查 `corrected.png` 后将 `{"aligned":true}` 写入 `corrected-review.json`。若下探后仍有净空，可在 `seat-review.json` 中用 `{"further_mm":3}` 再下探，额外距离不能超过 5 毫米。检查 `seated-final.png` 后将 `{"seated":true}` 写入 `seat-final-review.json`。可在本轮目录创建 `abort` 文件，阻止专用脚本的下一段动作。

## 看进度和结果

运行期间，在工作站的第二个终端进入仓库根目录，执行 `watch -n 2 cat runs/pack-001/reconstruction/reconstruction.json` 查看重建状态。每轮使用新的输出目录，也可省略 `--output` 让程序自动命名。

| 每轮目录中的文件 | 内容 |
|---|---|
| `world/` | 重建的 CodeWorld 资产、观测与状态更新 |
| `videos/top.mp4`、`videos/l_wrist.mp4`、`videos/r_wrist.mp4` | 从采集首帧到回合结束的三路录像 |
| `result.json` | 策略结束报告及录像状态 |

没有机械臂时，可在独立的 Python 3.10–3.12 环境安装本包后运行 `python -m real_robot demo`。它用随包的单臂录制回放装箱流程，无需登录模型。
