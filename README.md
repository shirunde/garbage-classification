# 循分智能机械臂垃圾分拣系统

本项目用四种彩色木块模拟垃圾。Atlas 200I DK A2 主板从机载相机取图，用 YOLOv8n 检测方块，用垫面标定参数计算抓取位置，再控制机械臂抓取、低位投放并返回观察位。网页和主板语音都能启动单次任意位置分拣。

**验收建议**　没有开发板时，先运行第 1 节。使用已有课程设备时先做第 2 节的只读检查。全新主板需先按第 5 节部署。第 3、4 节涉及真实运动。

## 1. 电脑离线运行

解压提交包并进入含本文件的 `garbage-classification` 目录。随包提供完整提交历史，直接在此目录运行即可。原项目位于 [GitHub](https://github.com/shirunde/garbage-classification)，验收以提交包内的 Git 版本为准。用 `git log -3 --oneline` 核对最近提交。

建议使用 Python 3.10 或更高版本。Windows 在 PowerShell 中执行以下命令。若 `python` 不可用，先安装 Python 并确认已加入 PATH。

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m unittest discover -s tests
.\.venv\Scripts\python.exe scripts/run_qst_sort.py --grid
.\.venv\Scripts\python.exe scripts/run_mock.py --web --port 8766
```

Linux 或 macOS 可用以下命令。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m unittest discover -s tests
python scripts/run_qst_sort.py --grid
python scripts/run_mock.py --web --port 8766
```

| 检查 | 预期现象 |
|---|---|
| 自动测试 | 末尾显示 `OK`。测试使用模拟设备，无需主板、相机或模型。 |
| 九点规划 | 输出 4 个角、4 个边中点和中心的坐标、内收量、抓取与接近关节角。只计算计划。 |
| 模拟看板 | 打开 [http://127.0.0.1:8766/](http://127.0.0.1:8766/)，观察事件逐条出现，进入事件流水筛选失败原因。按 Ctrl+C 退出。 |

只想快速查看网页时，进入仓库根目录直接运行 `python scripts/run_mock.py --web --port 8766`。该入口使用标准库，生成模拟检测和动作记录，写入本地 `events.jsonl`。离线页面没有真机按钮和实时相机。端口被占用时将命令和网址中的端口一起改为 8768。

## 2. 现有主板的只读检查

电脑通过网线连接主板。本组电脑以太网为 `192.168.137.1/24`，主板为 `192.168.137.100/24`。两端地址必须不同。首次 SSH 登录时核对主机指纹。网页控制要求电脑已经配置本机到主板的 SSH 密钥登录，仓库不附带密钥。

```bash
ssh root@192.168.137.100
```

以下命令在主板终端运行。若语音监听已经开启，先暂停新口令并等当前任务结束。暂停不会中断正在执行的动作。

```bash
touch /run/qst-voice.pause
cd /root/garbage-classification/qst_sort
~/qst status
bash scripts/run_qst_sort.sh --grid
```

`status` 读取六轴角度，观察位目标为 (90, 125, 3, 3, 90, 60)°。确认机械臂已在观察位且垫面固定，再放入一块木块，执行下列相机预检。此命令不下发运动。

```bash
bash scripts/run_qst_sort.sh
```

检查输出中的 `category`、`center_mm`、`pickup_joints_deg`。若只有停止原因，先按第 6 节排查。自动测试与只读预检均不能证明木块实际离地或放对。

## 3. 真机单次分拣与实时看板

**运动前**　确认空爪、目标格空、手和线缆离开机械臂活动范围。把一个 30 mm 木块完整放在黑框内，纯色面朝上，边与框线平行。相机使用 640 × 480 画面。当前位置分拣一次处理一块，多块同时出现可能停止。

| 木块 | 类别标识 | 目标格（从底座看向十字） |
|---|---|---|
| 蓝 | recyclable 可回收物 | 右近蓝格 |
| 绿 | kitchen 厨余垃圾 | 左近绿格 |
| 红 | hazardous 有害垃圾 | 右远红格 |
| 黄 | other 其他垃圾 | 左远灰格 |

**终端方式**　在主板执行 `~/qst sort`，执行一次识别、抓取、回抬、转向、低放和回位。完成后人工核对木块落点。不要同时从多个入口发起任务。

**网页方式**　在电脑打开两个终端，保持两者运行。第一个终端负责相机转发和固定点事件回传。

```bash
ssh -T -o ExitOnForwardFailure=yes -L 127.0.0.1:18767:127.0.0.1:8767 -R 127.0.0.1:18765:127.0.0.1:8765 root@192.168.137.100 "cd /root/garbage-classification/position_trial && exec /root/miniconda3/envs/ros-arm-env/bin/python -u scripts/run_live_camera.py"
```

第二个终端进入电脑仓库根目录，运行以下命令。

```bash
python scripts/run_dashboard.py --host 127.0.0.1 --port 8765 --event-log records/board-live.jsonl --camera-url http://127.0.0.1:18767/frame.jpg --enable-sort
```

打开 [循分看板](http://127.0.0.1:8765/)，确认直播画面正在更新。点击“一键任意位置分拣”执行一轮。“开始固定点分拣”使用既定中心姿态，只用于中心摆块。运行看板和相机转发本身不会启动抓取。

- 总览显示任务状态和实时画面。事件流水支持筛选和 CSV 导出，类别分布及系统状态显示事件统计。
- 固定点任务通过 `POST /api/events` 上报。任意位置任务以板端 `qst_sort/records/qst-*.json` 为准，语音任务另有监听状态。历史列表不一定包含每次任意位置任务。
- `stages` 与 `elapsed_s` 按索引对应，后者为累计秒数。`completed=true` 表示程序执行完成，实际落格需另核验。

## 4. 主板语音分拣

使用主板独立 USB 麦克风和 WeNet 离线模型。主板本地录音并识别，电脑不采集声音。以下命令在主板运行。若此前已暂停监听，**先清空活动范围**，再恢复。

```bash
systemctl start qst-voice.service
rm -f /run/qst-voice.pause
cat /run/qst-voice.json
```

等待状态为 `listening`，短暂停顿后单独说一次“分类”。识别通过后调用 `/root/qst sort`。分拣期间停止收音，命令结束后等待 3 秒再监听。系统不区分说话人，其他人或音箱发出的口令也可能触发。

**关闭网页不会停止监听。** 更换木块或调整设备前，先点“暂停主板监听”或执行 `touch /run/qst-voice.pause`，确认状态为 `paused` 且机械臂停稳。恢复可用看板按钮。服务未设为开机自启，重启后需重新开启。服务停止时，旧状态文件可能仍存在，以 `systemctl is-active qst-voice.service` 为准。

## 5. 全新主板部署

本组使用 Ubuntu 22.04 aarch64、昇腾 CANN、课程提供的 Arm_Lib 和 `ros-arm-env`。电脑端 requirements.txt 只覆盖离线测试与规划。板端需使用匹配硬件的课程镜像，确认以下依赖可用。

| 用途 | 依赖或文件 |
|---|---|
| 推理与控制 | `/usr/local/Ascend/ascend-toolkit/set_env.sh`、`/root/miniconda3/envs/ros-arm-env/bin/python`、NumPy、OpenCV、ais_bench、aclruntime、Arm_Lib、smbus、flock |
| 视觉权重 | `models/blocks4_v3/blocks4_yolov8n.om`，见[模型来源与类别顺序](vision/MODEL_SOURCE.md) |
| 语音 | 课程 wenet.zip 内的 `offline_encoder.om`、`vocab.txt` 和 `sample.wav`，另需 torch、torchaudio、ALSA arecord、systemd |
| 驱动路径 | `/root/robot_arm_dependency/0.py_install`，需能从该目录导入 Arm_Lib |

模型权重、课程音频、系统驱动、数据集和密钥未打包。视觉权重和语音模型不可互换。要换主板 IP，需同步修改电脑端 `scripts/run_dashboard.py`、`dashboard/voice.py` 和 SSH 命令。

**仅在新设备安装**。在电脑进入解压后的仓库根目录，使用 Git 生成 Linux 源码包，再传至主板。以下第一组命令在电脑运行。

```bash
git archive --format=tar -o ../sorting-source.tar HEAD
scp ../sorting-source.tar root@192.168.137.100:/tmp/sorting-source.tar
```

在主板 root 终端执行下列代码块。主目录、快捷命令或服务已存在时脚本会退出，以免覆盖现场标定和已有记录。已部署的课程设备请直接从第 2 节开始。

```bash
(
  set -e
  base=/root/garbage-classification
  test ! -e "$base" && test ! -e /root/qst && test ! -e /etc/systemd/system/qst-voice.service || { echo '已有部署，请先备份并核对'; exit 1; }
  mkdir -p "$base"/{qst_sort,position_trial,speech_recognition,models/blocks4_v3}
  for dir in qst_sort position_trial; do
    tar -xf /tmp/sorting-source.tar -C "$base/$dir"
  done
  cd "$base/qst_sort"
  install -m 755 scripts/qst /root/qst
  install -m 644 scripts/{wenet_voice,qst_voice}.py "$base/speech_recognition/"
  install -m 644 scripts/qst-voice.service /etc/systemd/system/
  systemctl daemon-reload
)
```

使用 Bash 运行上面的安装命令。将视觉模型放入主目录下的 `models/blocks4_v3/`，语音三个文件放入 `speech_recognition/`。在主板执行下列检查，最后一条只转写课程样音。

```bash
cd /root/garbage-classification
source /usr/local/Ascend/ascend-toolkit/set_env.sh
export PYTHONPATH="/root/robot_arm_dependency/0.py_install:${PYTHONPATH:-}"
py=/root/miniconda3/envs/ros-arm-env/bin/python
"$py" -c "import cv2, numpy, ais_bench, Arm_Lib, torch, torchaudio"
test -s models/blocks4_v3/blocks4_yolov8n.om && echo '视觉模型已放置'
arecord -l
"$py" speech_recognition/wenet_voice.py speech_recognition/sample.wav </dev/null
```

确认 USB 麦克风设备名为 `Device`，否则按 `arecord -l` 结果调整 `speech_recognition/qst_voice.py` 中的 `MIC`。语音部分可选，不影响离线演示。新机械臂需重新核对标定、舵机方向及投放位置，不能直接套用本组动作参数。

## 6. 故障处理

| 现象 | 处理 |
|---|---|
| 无法连接主板 | 核对网线、两端 IP 和 SSH。电脑执行 `ssh -o BatchMode=yes root@192.168.137.100 hostname` 验证免交互登录。 |
| 看板能开，相机没有画面 | 检查第一个终端是否在运行，访问 [转发的单帧](http://127.0.0.1:18767/frame.jpg)。避免多个进程同时占用设备。 |
| 无目标、颜色不清或双候选 | 单块摆放，检查反光、遮挡及黑框可见性。先运行只读预检。 |
| I2C、None、关节偏差或夹持不明 | 停止发送新动作，检查供电和六轴反馈。故障原因未确认前不要强制回位。 |
| 已知张爪起始姿态 | 空爪且活动范围清空后可用 `~/qst home` 回观察位。 |
| 低位夹空或带载回抬中断 | 先查最近日志及现场状态。仅在姿态与上轮一致、期间未断电或手动移动时，按[恢复条件](docs/qst-mat-preview.md)选择 `~/qst empty` 或 `~/qst resume`。两者都会运动。 |

## 7. 代码与分工

| 成员 | 主要工作 | 入口 |
|---|---|---|
| 石润德 | 识别联调、抓取控制和现场标定 | `control/`、`scripts/run_qst_sort.py` |
| 杨翼、张浩 | 图像与标注数据整理、清洗 | `vision/`、模型类别映射 |
| 王梓铭 | 分拣看板、任务状态和事件展示 | `dashboard/` |

本组黑框为 160 × 160 mm，轴心至十字 260 mm。以底座向右为 X 正向，向前为 Y 正向。方块与框线平行时，中心范围为 X ±65 mm、Y 195 至 325 mm。远角的规划抓点可能沿半径内收，九点规划通过不能替代边角实抓测试。

- [标定与实机记录](docs/qst-mat-preview.md)介绍半径插值、回抬和低位投放，配置在 `config/`。
- [视觉与位置分拣说明](VISION_SORTING.md)保留早期示教方案。当前青软垫主入口为 `scripts/run_qst_sort.py`。
- [看板说明](dashboard/README.md)介绍事件和页面。公共字段见 `shared/schemas.py`，自动测试在 `tests/`。
- [开发说明](开发说明.md)记录分阶段协作过程。部署和验收以本 README 的命令为准。
