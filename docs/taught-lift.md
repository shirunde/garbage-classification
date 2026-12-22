# 任意位置抓取复测记录（2026-12-17）

本轮使用独立目录 `/root/garbage-classification/lift_trial_a9jd22`。五点文件来自 12 月 11 日的 `taught_trial_IKsNet/calibration.taught.json`。固定分拣的点位和启动脚本保持原样。

## 只读预检

在主板终端运行以下命令。先检查空爪观察姿态，六轴应在 [90,125,3,3,90,60] 各自 ±1° 内。再检查画面是否与采样时一致。移动相机、底座或更换机械臂后需要重新验证标定。

```bash
cd /root/garbage-classification/lift_trial_a9jd22
bash scripts/run_position_sort.sh --read-pose
bash scripts/run_position_sort.sh --taught-calibration calibration.taught.json \
  --model ../models/blocks4_v3/blocks4_yolov8n.om --target-category recyclable
```

预检不会运动。确认目标、姿态和轨迹可用，人员和线缆已离开活动范围后，才可在第二条脚本命令末尾加 `--pick-only`。执行结束会保持夹紧。需要现场核验是否离地。若中途停止，先检查现场和角度，避免直接重跑或松爪。

## 一键试分拣到蓝格

将一个蓝方块放在五点标定范围内，例如黑十字正中。在空爪观察姿态运行以下命令。

```bash
cd /root/garbage-classification/lift_trial_a9jd22
bash scripts/run_position_sort.sh --taught-calibration calibration.taught.json \
  --model ../models/blocks4_v3/blocks4_yolov8n.om \
  --execute --drop-poses config/position-drop-qst.json
```

配置只包含新图纸的可回收蓝格。夹住后从高位转向蓝格，沿实测路径分段下放，在低位确认六轴到位后松爪，随后退回观察位。暂未配置的类别会在开始运动前停止。

## 本轮验证

- 3 号舵机在紧邻查询时多次返回空值。逐轴间隔 80 ms 后三轮读数均为 40°。保留空值和越界保护。
- 用蓝方块五张原图回放，中心、右远通过。左远、左近、右近的检测中心分别偏离示教角点 1、0.5、约 0.71 像素。只对区域外且距唯一角点不超过 1 像素的相机检测沿用该点关节角。手工像素与其余越界位置仍严格拒绝。修改后五张照片均能算出姿态，未测得全区域成功率。
- 夹紧后检查前五轴是否仍在抓取姿态，排除明显张开或近乎空夹的读数。两次历史夹住读数为 127°、128°，夹爪角度只是辅助判断。
- 回抬中若只有肩轴落后超过 3° 且不超过 5°，其他关节正常且肩轴未低于起始读数，仅重发一次该段肩轴原目标。每段校验六轴，末段要求肩轴相对夹紧时至少增加 3°。失败即停止，不自动转向投放区。
