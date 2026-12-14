# D405 与 PnP 的 ArUco 角点精度验证

对比 ArUco 黑框四个角点（`TL` / `TR` / `BR` / `BL`）的三组坐标：**测针基座系参考**、**D405 深度估计**、**纯 RGB PnP 估计**，并同时输出**相机系 D405 vs PnP** 独立误差（剥离手眼标定与测针误差）。工具只读图像、深度和位姿，机械臂移动由手柄会话负责。

## 快速开始

以下命令均从仓库根目录运行，所有终端保持同一 ROS Domain（手柄示例 `64`）：

1. **检查配置与手眼外参**

   ```bash
   bash scripts/tools/d405_depth_accuracy/run.sh \
     --handeye-dir <手眼结果目录> --check
   ```

2. **启动实机手柄与 D405**（若 D405 已在同域运行且开启同步可跳过）

   ```bash
   PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh camera \
     --camera-options scripts/tools/d405_depth_accuracy/config/camera_options.yaml
   ```

3. **启动验证工具**（可用 `--config <YAML>` / `--reference <YAML>` 指定替代配置，无图形界面加 `--no-preview`）

   ```bash
   PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/d405_depth_accuracy/run.sh \
     --handeye-dir <手眼结果目录>
   ```

4. **实机采集**：用手柄移到目标板完整入镜的姿态（推荐正视 <10° 与 ~20° 斜视、150–400 mm 多距离），停稳后按 **`s`** 采集 60 帧（约 2 秒），按 **`q`** 或 `Ctrl+C` 退出。无图形环境自动退回终端（也可加 `--no-preview`）。

## 输入配置

| 文件 | 填写内容 |
| --- | --- |
| [config/experiment.yaml](config/experiment.yaml) | `marker_id`、`dictionary`、游标卡尺实测黑框边长 `marker_size_mm`、深度算法 `depth.method`、`temporal_frames`、`local_max_iqr_mm`、`block_max_mad_mm`、`min_mm`/`max_mm`、同步容差 `max_rgb_depth_skew_ms`（12 ms）与 `max_pose_gap_ms`（50 ms） |
| [config/reference_points.yaml](config/reference_points.yaml) | 测针触测黑框外沿四角得到的 `base_link` 坐标（mm），顺序对应 `0 TL / 1 TR / 2 BR / 3 BL`（可用首次生成的 `corners.png` 核对） |
| [config/probe_samples.csv](config/probe_samples.csv) | 可选：每个角重复触测 5 次的原始记录，用于自动统计测针重复性 |
| [config/camera_options.yaml](config/camera_options.yaml) | D405 启动参数（开启 `enable_sync: true`，1280×720×30） |
| `--handeye-dir` | 本次装夹下的手眼目录（需含 `session.json` 与 `T_end_camera.json`，对应 `tcp_link` 与彩色光学系） |

## 深度算法与离线回放

| `depth.method` | 原理与特点 |
| --- | --- |
| **`local_plane`**（默认） | 静止多帧逐像素中值融合（最多 5 帧）+ 角点局部 IRLS 稳健平面外推；用于估计斜视角点深度，效果可用同帧数据复核 |
| `local` | 静止多帧融合 + 码框内 7×7 / 11×11 邻域中值（去 1.5×IQR 离群点） |
| `disparity_spatial` | 视差域边缘保持空间滤波 + 局部中值 |
| `blocks` / `legacy` | 整板 5×5 分块 / 稀疏 RANSAC 平面拟合（平板对照） |

每组采集默认在后台异步归档原始 RGB-D 帧（`raw/group_NNN/*.npz`）。无需连相机即可对同一会话做全算法离线对照：

```bash
bash scripts/tools/d405_depth_accuracy/run.sh --replay outputs/d405_depth_accuracy/<会话目录>
```

## 输出文件

保存在 `outputs/d405_depth_accuracy/<时间>_id<ID>/`：

- `corners.csv`：逐帧逐角坐标、基座偏差、`depth_vs_pnp_z_mm` / `depth_vs_pnp_3d_mm`、`depth_source_frames`、`depth_single_status` 与质量指标。
- `summary.csv`：按组、角点、方法及 `all`/`paired` 群体汇总有效率、基座 RMSE/P95、抖动 RMS 以及相机系 `vs_pnp` 偏置与 RMSE。
- `run.yaml`：配置快照、手眼与内参、外参 `color_T_depth`、帧率与触测重复性。
- `corners.png`：首次识别的角点编号核对图；`replay_comparison.csv`：离线回放全算法对比表（含 `optical_z_bias_mm`、`optical_z_rmse_mm`、`vs_pnp_*`）。

## 常见状态排查

| 状态 | 排查方向 |
| --- | --- |
| `tag_missing` / `duplicate_tag` | 检查 `marker_id`、字典、黑框是否完整、画面内有无重复码 |
| `color_info` / `color_frame_mismatch` | 核对 RGB `CameraInfo`、分辨率与手眼记录的彩色光学系 |
| `depth_missing` / `depth_info` / `depth_color_tf` | 确认深度流与 `enable_sync` 已开、RGB-D 时间差 ≤ 12 ms、光学 TF 正常 |
| `depth_few_blocks` / `depth_few_inliers` / `depth_coverage` | 码框内有效深度不足或离群过多，可调整姿态或补光重试 |
| `pose_source_missing` / `pose_gap` | 检查 ROS Domain、`/piper_servo/feedback/tcp_pose` 是否唯一且持续发布 |
| `pnp_reprojection` | 核对 `marker_size_mm`、对焦清晰度与相机内参 |

## 参考点与重复触测检查

`--check` 会输出四边长度、两条对角线、四个内角、离面最大值与 RMS，以及重复触测统计。检查依据如下。

- 仅用测针坐标拟合平面，在平面投影上检查 TL → TR → BR → BL。四角重复、自交、凹陷或退化会拒绝启动。整体循环移位和整体镜像仍可能满足几何约束，请按原码方向核对编号图。
- 边长偏离实测值超过 2%、两对角线之差超过实测边长的 2%、内角偏离 90° 超过 2° 或最大离面偏差超过 1 mm 时提示复核。提示保留原值，不能据此判定错误来源。此处的尺寸校验不会参与 D405 深度或法向估计。
- 若参考文件同目录下有 `probe_samples.csv`，按角点统计均值、相对参考的偏差、各轴标准差与三维抖动 RMS。至少 4 个样本才标记可疑行。先计算到三轴中位点的距离，以距离中位数加 3 倍经 1.4826 换算的 MAD 为阈值。`suspect_rows` 是包含表头在内的 CSV 行号，计算统计量时仍保留这些行。只有表头表示未提供重复触测数据。

## 判读采集结果

`group_status=complete` 仅表示收满设定帧数，需同时查看 `summary.csv` 的 `group_quality` 或 `run.yaml` 的 `groups[].quality`。

| 值 | 含义 |
| --- | --- |
| `no_measurements` | 基座系两种方法均无任何有效角点。检查位姿、图像与标记状态 |
| `no_depth` | 基座系只有 PnP 存在有效角点 |
| `partial` | 有基座深度，但未取得四角同帧配对 |
| `paired` | 至少一帧的四角在两种方法下均有效。仍需检查数量与误差 |

`all` 按单个角点和方法分别统计，`paired` 选取该角点在两种方法下都有效的帧。`depth_all`、`pnp_all` 是各方法的基座四角有效帧数。`paired_all` 按同一帧取四个角点和两种方法的交集，无法从逐角总数直接推断。组结束时窗口和终端显示四角配对数与主要拒绝原因。`run.yaml` 中的 `counts` 还记录识别、位姿、相机系至少一角有效的帧数，`rejected` 按方法和原因统计未取得四角的帧。若相对组内首个有效反馈的位姿偏移超过 0.5 mm 或 0.12°，记录 `motion_warning`，请复核是否满足静态测量条件。

`error_*` 为基座系相对测针的三维误差统计。`camera_*` 使用手眼外参与反馈把同一个测针参考变换到相机系，便于查看光轴等方向上的偏差。刚体旋转保留三维误差长度。`vs_pnp_*` 直接比较相机系 D405 与 PnP 的估计，两者一致也不能证明绝对误差很小。位姿缺失时 `all` 仍可保留这项相对比较，基座参考误差留空。

## 离线重算历史统计

在仓库根目录执行以下命令，参数为含 `corners.csv` 的会话目录。

```bash
bash scripts/tools/d405_depth_accuracy/run.sh --reanalyze outputs/d405_depth_accuracy/<会话目录>
```

`--reanalyze` 读取保存的各轴偏差，按组、样本号和角点复算有效率与误差统计，写入 `outputs/d405_depth_accuracy/analysis/<会话名>_<时间戳>.csv`。原始文件保持不变。发现重复角点或缺行时报告输入错误。仅凭这张表不能恢复原始图像或重新估计深度。需要重跑算法时使用 `--replay`，该选项会更新会话中的 `replay_comparison.csv`。

## 画面和存储异常

窗口分别显示最新接收帧和最近成功显示画面的帧龄。显示失败、画面重复或未及时收到新帧时会提示暂停。超过 0.5 秒的旧画面不可用来判断实时位置。

原始图像队列最多 8 帧，待写图像有效载荷上限 64 MiB，额外预留磁盘空间 64 MiB。窗口和终端在采集时显示队列与可用空间。积压、余量不足或原始帧写入失败会提前结束该组并标为 `storage_error`。请对照 `run.yaml` 中的 `raw_saved`、`write_errors` 和实际 NPZ 文件数，检查存储后重新采集。写入配置与 CSV 也需要可用空间，若磁盘完全不可写，程序可能无法保存错误记录。

[quality.py](quality.py) 负责参考几何、有效帧统计和历史复算。[report.py](report.py) 负责采集、归档及摘要。[observer.py](observer.py) 与 [geometry.py](geometry.py) 处理配对、坐标变换和估计。[window.py](window.py) 提供采集反馈。[run.py](run.py) 分发输入检查、采集及回放操作。
