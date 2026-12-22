# D405 单码采集与前端验证

## 单终端采集

先退出旧相机、RViz 跟踪和其他相机占用程序。相机和机械臂保持停稳，手持一张 DICT_ARUCO_ORIGINAL、黑框外边长 60 mm 的 ID 300。采集不启动机械臂、控制器或 Guard。12 月 16 日 17:40 的 MIT 跟随误差锁定需要单独排查。

```bash
cd /home/lzc/ROS2_Workspace/PiperL_Robot
PIPERL_ROS_DOMAIN_ID=43 bash scripts/task/visual_servo/run_local.sh record-pnp
```

1. 自动打开 D405 和实时彩色窗口。按当前 USB 枚举的 RGB8 分辨率由高到低选取，同分辨率选最高帧率。核对底部尺寸、曝光、ID。预览缩放只用于显示，绿色表示预览解码到 ID 300，不能证明位姿有效。
2. 让黑框和白边完整入画。在窗口内点击「开始采集」或按空格。预览期间不保存图像，不计入 20 秒。
3. 按中文倒计时每 4 秒换动作，依次正视静止、固定倾斜、左右平移、靠近远离、复现丢码。完成后自动关闭本次相机，Esc 可提前结束。1280×720、30 Hz 按 600 帧约占 1.55 GiB，另留至少 2 GiB。彩色原图会记录工作环境，请注意画面中的个人信息。
4. 终端打印 `PNP_CAPTURE`。若已用 `camera-pnp` 启动了相机，改用 `capture-pnp` 接入现有流；不需要重复启动。已有相机由原终端负责关闭。

短曝光对照可用于采集或实机跟踪。保持光照、距离和动作尽量相同，查看实际读数，亮度不足时补充均匀照明，避免反光。默认相机仍使用自动曝光。跟踪时通过 [camera-pnp --short-exposure](../../../docs/MoveJ实机验收.md#8-ms-曝光对照) 启动相机。单独采集用下面的命令请求 8000 µs、增益 64。

```bash
PIPERL_ROS_DOMAIN_ID=43 bash scripts/task/visual_servo/run_local.sh record-pnp --short-exposure
```

## 逐帧回放

```bash
bash scripts/task/visual_servo/run_local.sh replay-pnp outputs/tasks/visual_servo/pnp_capture/20261216_180042_315435 --id 300
```

采集目录内每个 NPY 对应一张未叠字 RGB8 原图。`frames.jsonl` 保存原始头时间、校正曝光时间、同帧内参、畸变、完整元数据和操作阶段。写队列有上限。用设备帧号检查采集缺口。没有同步完成的帧不会进入回放。每次回放新建 `outputs/tasks/visual_servo/pnp_replay/<时间>/`，包含来源、逐帧诊断和汇总。阶段编号 0–4 表示计时提示，不能证明人按提示移动。手持运动段不以静态离散度评定精度。

| 阶段 | 实现与使用边界 |
|---|---|
| P0 | 只读采集保留失败帧。实机运行目录新增 `pnp_frames.jsonl`，记录送入处理的同步帧、ID、拒绝原因、曝光、增益和耗时。实机默认不存彩图。 |
| P1 | 全分辨率优先，漏检时再尝试多尺度。原生多候选初筛使用周长 144 px。启用边框拟合且候选含已锁 ID 时，按最短边 36 px 初筛。锁定 ID 重复时拒绝。仅实机 MoveJ 跟踪允许对额外达标候选复核边框，须通过[多码消歧和跨帧检查](../../../docs/MoveJ实机验收.md#1107-后的-movej-候选历史版本)。 |
| P2 | 曝光以 metadata 的 actual_exposure 为准。图像配对延迟与曝光时长分别统计。 |
| P3 | 先拟合去畸变边线。宽模糊边缘用局部半亮度交点和斜线一致性；首次角点变化达到 2 px 时仅在宽边且对比足够的情况下允许重新居中拟合，二次结果必须收敛到 1 px 以内。边框支持稍弱时才尝试亚像素候选，仍要求新鲜同镜头同 ID、残差与连续性。 |
| P4 | 双解接近时用最近两帧实测法向辅助投票。缺少可信历史、方向冲突或仍难区分时拒绝。 |
| P5 | LK 光流只给搜索区域，前后向误差检查后用当前图像重新解码。不会用预测位置替代本帧实测。 |
| P6 | RViz 图像叠加 no_id、multiple_ids、border_geometry、border_support、border_fit、ambiguous、pnp_failed、subpixel_continuity 或 ok。预览 ID 与跟踪锁定不一致显示 wrong_id。 |
| P7 | 同一批原图比较 legacy、native、subpixel、temporal、full。最后一组同时包含自适应边框和重搜，不能把全部差异归给光流。 |

## 实机跟踪计时

MoveJ 已锁定且实际曝光不超过半个 30 Hz 帧周期时，可根据最近两次角点预测搜索区域。以当前原图测量，平滑全图独立复核，不一致时重走原有全图和多码检查。未锁定、长曝光、缺少曝光值或历史失效时直接走全图。可在 `config/movej_real.yaml` 关闭 `pnp_roi`。参见[实拍回放与局限](../../../docs/视觉感知延迟优化_20261222.md)。

- `pnp_frames.jsonl` 的 `age_ms` 是曝光至处理开始的间隔，`exposure_to_result_ms` 截止结果发布返回，`processing_ms` 包含提交预览。实机跟踪的预览绘制及磁盘写入已独立。旧日志的处理时间包含同步预览。
- `stages_ms` 记录转换、检测总计、原生全图、局部搜索、平滑全图复核、边框、PnP、重试、发布和提交预览。仅记录实际执行的项。`parallel` 是从检测开始到局部试算和全图复核完成的墙钟时间，`trial_*` 为未采用的试算。
- `pnp_preview.jsonl` 以相同 `stamp_ns` 记录排队、绘制、编码、发布和累计覆盖数。无订阅不绘制，过载只保留最新待绘帧。
- `pnp_timing.jsonl` 对两路分别每 150 条汇总样本数、P50、P95 和峰值。正常退出时保存尾段。预览组的 `hz` 取首末发布返回的单调时间计算，无法反映 RViz 实际渲染帧率。

## 2026-12-16 实拍结果

实际设备枚举和 CameraInfo 确认最高 RGB8 档位为 1280×720、30 Hz。两组共 1,197 张，全部曝光 31.979 ms。ID 300 在相机固定时采集。按操作者说明，第二组最后 4 秒为超出作业速度的压力段，独立保留，不计入正常工况。没有采集短曝光对照，不调整默认曝光。旧版与新版都在同一批高清原图上重算，不能从中分离分辨率升级本身的收益。

| 实拍组 | 旧版有效 | 新版有效 | 说明 |
|---|---:|---:|---|
| [固定码板](../../../outputs/tasks/visual_servo/pnp_replay/20261216_180655_321430/summary.json) | 595/596 | 595/596 | 全段静止，工作点三维离散 RMS 由 0.0682 变为 0.0678 mm。设备帧号缺 5 帧，最长间隔 100.013 ms。 |
| [正常段，0–16 秒](../../../outputs/tasks/visual_servo/pnp_replay/20261216_180620_849813/normal_0_16s.json) | 479/481 | 481/481 | 正视 121、倾斜 120、左右平移 120、靠近远离 120。最长有效观测间隔 100.000 → 33.881 ms。 |
| [额外快速移动，16–20 秒](../../../outputs/tasks/visual_servo/pnp_replay/20261216_180620_849813/summary.json) | 81/120 | 86/120 | 新版拒绝 24 帧边框、9 帧未读到 ID、1 帧 PnP 解算失败。仅作压力记录。 |

[帧状态时间线](../../../outputs/generated_images/pnp_180042_timeline.png)中第一行是旧版，第二行是新版。初版直接改全分辨率曾因额外小候选令静态有效帧降至 [562/596](../../../outputs/tasks/visual_servo/pnp_replay/20261216_175731_892253/summary.json)。按几何可用尺寸筛选后恢复 33 帧。正常段重投影 RMS 的 P95 从 0.383 降为 0.303 px。五种算法轮流回放时，正常段检测 P95 从 6.74 增至 17.85 ms，超过 12 ms 的目标。耗时不含相机传输和 ROS 控制链。静止重复性、重投影残差和位姿可用率均不能作为实机 TCP 的绝对精度。两组都没有同步机械臂运动，不代表眼在手上运动时也能达到相同检出率。

## 仿真复现

```bash
bash scripts/piperl/run.sh env OPENBLAS_NUM_THREADS=1 python -m tests.visual_pnp_frontend
PIPERL_ROS_DOMAIN_ID=92 bash scripts/task/visual_servo/run_local.sh check-pnp \
  --sources rgb --cases still combined translate --speed-scale 0.10 --target-rate 0.15 --seed 1217 --hd
```

`--hd` 用 12 月 6 日手眼会话的 1280×720 彩色内参渲染，不改变控制器。省略该选项复现 640×480。两者仍使用原实测扰动与时延模型，未注入本轮快速手持产生的全部拖影与连续丢帧。独立模糊实验在曝光中点按 0.2 m/s 横向匀速积分，单独衡量视觉定位误差。

## 复核记录

- [单独回放新版](../../../outputs/tasks/visual_servo/pnp_frontend/normal_replay.json)在仿真退出后执行。固定码板检测耗时 P50 / P95 为 10.98 / 12.29 ms，正常运动为 11.59 / 13.18 ms。正常段仍有 481/481 帧有效。耗时目标 12 ms 尚未完全达到，实际应用还应计入采集与传输时间。
- [旧实拍 120 帧](../../../outputs/tasks/visual_servo/pnp_frontend/20261216_180555_975512/static/summary.json)来自 12 月 5 日的 ID 400，不计入本次 ID 300 的统计。[高清合成模糊对照](../../../outputs/tasks/visual_servo/pnp_frontend/20261216_180555_975512/hd/summary.json)共 192 帧，曝光模型为 1、4、12、24 ms。有效帧从 177 增至 192，新版工作点真值误差 P95 为 0.132 mm，峰值 0.233 mm。这是调试用合成数据，不能外推到实拍的 31.979 ms。
- [新版高清闭环](../../../outputs/tasks/visual_servo/pnp/20261216_180635_651014/summary.json)在控制倍率 10%、目标原速 15%、种子 1217 下完成。独立关节反馈复算的 TCP 峰值为静止 0.173、组合 0.337、折线平移 0.712 mm，三项均通过 1 mm 判据。没有更改控制器增益、预测、关节限制或零空间设置。此处为三项慢速仿真，未做实机跟踪精度验收。
