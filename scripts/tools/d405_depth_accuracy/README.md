# D405 与 PnP 的 ArUco 角点精度验证

`d405_depth_accuracy` 比较 所选 ArUco 标记 黑框四个角的三组 XYZ。测针给出机械臂基座系的参考坐标，D405 和纯 RGB PnP 各自估计四角位置。工具读取相机和机械臂反馈，机械臂移动由现有手柄会话负责。

## 启动和采集

以下命令从项目根目录运行。手柄实机示例使用 ROS Domain 64，所有相关终端要与实际控制会话的 Domain 一致。

1. 填好配置并换装 D405。用 [手眼工具](../handeye_calibration/README.md) 完成当前安装下的眼在手上标定。先用下列命令检查输入和手眼矩阵。

   ```bash
   bash scripts/tools/d405_depth_accuracy/run.sh \
     --handeye-dir /实际的手眼结果目录 --check
   ```

2. 通过 [实机手柄入口](../gamepad_control/REAL_MACHINE.md) 启动控制。若尚无运行中的 D405，另开终端启动相机。

   ```bash
   PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh camera \
     --camera-options scripts/tools/d405_depth_accuracy/config/camera_options.yaml
   ```

3. 新开一个交互终端启动工具。`--config` 和 `--reference` 可以单独指定替代 YAML。

   ```bash
   PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/d405_depth_accuracy/run.sh \
     --handeye-dir /实际的手眼结果目录
   ```

4. 原命令默认打开实时识别窗口。画面与状态栏分别占用固定布局，文字按终端刷新率（默认 4 Hz）更新。尚未看到码时仍显示相机画面，检测到目标后绘制角名；默认局部滤波模式用绿色标出有深度的角点，灰色表示缺失。分块平面模式另行显示各块状态；窗口下方显示失败原因、中心区域光轴深度（有值时）、采集进度和两路有效帧数。窗口或终端均可按 `s` 采集、`q` 退出。无显示服务时自动退回终端，也可加 `--no-preview`。用手柄移动到目标板完整入镜的姿态。终端默认以 4 Hz 刷新，每角一行，依次显示测针参考、D405 XYZ、PnP XYZ、两路三维误差。停稳后按 `s`，记录按键后收到的 60 个 RGB 帧，约 2 秒。首轮可采约 20 cm 正视、约 20 cm 斜视 20°、返回首次位置三组。距离按相机光轴方向记录。
5. 每组保存后可移动到下一姿态。输入 `q` 或 `Ctrl+C` 退出。正在采集的组会保存已有帧，标为 `interrupted`。8 秒内不足 60 帧的组标为 `timeout`，供检查或补采。

## 准备输入

使用项目的 Ubuntu、ROS 2 Jazzy 和 Python 环境，需要 OpenCV 的 ArUco 模块、NumPy、SciPy、PyYAML、`sensor_msgs`、`geometry_msgs` 和 `tf2_ros`。D405 的驱动准备见 [手眼标定环境](../handeye_calibration/README.md)。

| 文件 | 作用与填写方式 |
| --- | --- |
| [`config/reference_points.yaml`](config/reference_points.yaml) | `marker_id` 与实验配置一致。保存针尖 TCP 在机械臂基座系下的四个 XYZ，单位 mm。把四组 `null` 替换为实测值。`frame_id` 填实际基座系，项目惯用 `base_link`。 |
| [`config/probe_samples.csv`](config/probe_samples.csv) | 可选的原始触测记录。每行依次填写角点、重复采样序号和 XYZ（mm）。有数据时，`run.yaml` 会记录每个角的均值、触测散布及与所填参考点的差。 |
| [`config/experiment.yaml`](config/experiment.yaml) | 填写目标板的 `marker_id`、生成该板时的 OpenCV 字典 `dictionary`，以及用量具独立测出的黑框外沿边长 `marker_size_mm`。可按需要修改相机话题前缀、手柄反馈话题和采集参数。 |
| [`config/camera_options.yaml`](config/camera_options.yaml) | 启动 D405 时交给现有手眼工具，开启 RGB 和深度帧的同步。已经在同一 ROS 域发布两路原始流和内参时，可直接复用相机进程。 |
| 手眼结果目录中的 `session.json` 和 `T_end_camera.json` | 用 `--handeye-dir` 指定本次相机安装后的标定结果目录。前者记录 `eye_in_hand`、基座、末端、彩色光学系与矩阵方向，后者为米制 4×4 矩阵。 |

先固定机械臂底座和 目标板，再用[标定好的测针](../tcp_calibration/README.md)触测**黑框外沿**四个交点。`TL`、`TR`、`BR`、`BL` 是码原始朝向的左上、右上、右下、左下，对应 OpenCV 解码后的索引 `0`、`1`、`2`、`3`。相机转动时按角点身份对应，首张编号图可供核对。换装相机和标定期间保持底座与码板的相对位置。每个角建议重新对准并轻触 5 次，参考文件填写三轴均值。

### 手眼矩阵和实时末端位姿

`T_end_camera.json` 将彩色光学系的点变换到**手眼采样时使用的 `tcp_link`**。默认从 `/piper_servo/feedback/tcp_pose` 读取该末端在基座系的位姿。手柄反馈与手眼标定应使用同一个实际末端坐标系。程序将两者直接相乘。

```text
base_T_camera = base_T_end(采图时刻) × end_T_camera
p_base = base_T_camera × p_camera
```

换装测针时取得的针尖 XYZ 已经表达在基座系。工具直接读取这四个参考值。

## 坐标和数据质量

两路使用同一帧 RGB 的四个亚像素角点和当前相机内参。PnP 依据独立测量的黑框边长，用 `SOLVEPNP_IPPE_SQUARE` 求姿态，从正深度候选中选重投影均方根最小的一解，再算四角坐标。D405 默认使用 **`depth.method: disparity_spatial` 视差域保边空间滤波 + 码内邻域中值**。输入为原始深度。工具在完整深度图上以 1/32 像素为单位计算视差，使用本项目实现的水平、垂直双向递归平滑，再转回米制深度。默认使用 D405 标称基线 18 mm、深度相机焦距、alpha 0.6、delta 8、迭代 2 次。无效点保持无效。首次运行会用系统 C++ 编译器构建本地滤波模块。切换 `depth.method: local` 可在相同取点逻辑下关闭视差预处理。先剔除无效值和量程外深度，按深度内参反投影，通过相机自身 TF 变换到彩色光学系，再投影到 RGB 像素。每个角点仅使用落在黑框内、距边界至少半像素的邻域样本。先取 7×7 邻域，支撑不足时扩大到 11×11。至少需要 5 个样本，并检查深度四分位距（`local_max_iqr_mm` 默认 10 mm）；剔除 1.5 倍 IQR 围栏外的值，以剩余样本的中位 Z 乘目标像素的单位 Z 射线得到三维点。每个角独立判定，失败角留空，其他有效角仍参加该角的统计。局部模式不使用板面或历史深度。对斜面或曲面，邻域中位数近似目标像素的深度，边缘处可能有偏差。当前验证工具使用 ArUco 四边形约束采样；迁移到花苞时需提供花苞内部的像素或掩码。

**平板对照模式**可通过配置选择。`depth.method: blocks` 将板内区域密集采样并划为 5×5 块。每块至少 5 点，剔除深度中位绝对偏差超过 `block_max_mad_mm` 的区域，再选最接近块内中位深度的实测点。对代表点做 RANSAC 和正交拟合。内点容差按块内噪声调整，默认在 1.5～3 mm 之间。至少 9 个内点块、占可用块至少 65%，且四个象限和两个方向都须有足够支撑。中心块有效时单独报告其中位 Z，四角无效时此值仍可供定位问题。单帧四角有效时直接使用该帧；若拟合失败，静止视角可用最近至多 5 帧（160 ms 内）的板内深度逐像素取中位数并重新拟合。要求当前帧仍提供足够且有二维分布的真实深度，与历史重叠区域及最终平面一致。相机位移超过 0.5 mm、旋转超过 0.12°、任一角移动超过 1 像素时，超出范围的旧帧退出融合。丢码、缺帧、缺位姿或重新采组会清空历史。可将 `depth.temporal_frames` 设置为 1 单独测量单帧性能。成功融合时窗口显示帧数，CSV 的 `depth_source_frames` 与 `depth_single_status` 分别记录参与帧数和原单帧失败原因。切换 `depth.method: legacy` 可启用原来的稀疏点拟合。四条 RGB 角点射线与拟合平面相交得到四角。测针坐标只用于计算误差。

默认读取 `<camera_namespace>/color/image_raw`、`color/camera_info`、`depth/image_rect_raw` 和 `depth/camera_info`。深度图的 `16UC1` 默认按毫米、`32FC1` 按米解释。ROS 驱动发布的整数毫米图会把深度量化带进实验。若更换为非标准单位的发布者，按实际约定填写 `depth.scale_m_per_unit`。工具使用测到的有效深度点，板面覆盖过小或离群点过多时标记该帧的深度结果无效。

RGB 和深度默认允许 12 ms 的采图时间差。机器人位姿通过包围 RGB 时间戳的反馈插值得到，默认最大间隔 50 ms。实际测量组请保持静止，便于减少相机移动、RGB 与深度时间差对结果的影响。文件中的时间戳保留整数纳秒，在 Excel 中建议以文本导入时间戳列。

| 常见终端状态 | 可以检查的输入 |
| --- | --- |
| `tag_missing`、`duplicate_tag` | 目标 ID、字典、黑框完整性，以及画面内是否有同 ID 的第二块板。 |
| `color_info`、`color_frame_mismatch` | RGB `CameraInfo`、分辨率与手眼记录的同一彩色光学系。若会话中切换了相机配置，重启测量。 |
| `depth_missing`、`depth_info`、`depth_color_tf` | 原始深度是否启用、RGB-D 时间差、对应内参和相机自身的光学 TF。PnP 在这些情况下仍可输出。 |
| `depth_few_blocks`、`depth_few_points`、`depth_few_inliers`、`depth_coverage` | 码框内是否存在足够的同一平面深度采样。可从约 20 cm 正视重试。 |
| `pose_source_missing`、`pose_source_conflict`、`pose_missing`、`pose_gap` | ROS Domain、官方反馈话题、发布者数量和位姿的采样时间。 |
| `pnp_no_solution`、`pnp_reprojection` | 黑框尺寸、模糊、角点识别和重投影误差。 |

## 输出文件

每次运行创建 `outputs/d405_depth_accuracy/<日期_时间>_id<目标ID>/`，终端显示绝对路径。

| 文件 | 内容 |
| --- | --- |
| `corners.csv` | 每个接收到的采样帧写四行。包含组号、帧序号、RGB 与深度时间戳、时间差、位姿插值间隔、角点像素、三组基座系 XYZ、两路状态、各轴有符号偏差及三维误差。记录深度拟合点数、内点比例、板面覆盖和残差，以及 PnP 候选的重投影误差。无效坐标留空，失败帧仍计入分母。 |
| `summary.csv` | 按组、角点和方法汇总。`all` 使用本方法所有有效帧，可看各自有效率。`paired` 使用同一帧中两路均有效的样本，可公平比较精度。记录有效帧数、各轴平均偏差、三维误差 RMSE 和 P95、相对该组估计均值的三维 RMS 抖动。 |
| `run.yaml` | 本次配置与参考点快照、手眼矩阵与文件 SHA256、相机内参和分辨率、深度单位、深度到彩色光学系的外参 `color_T_depth`、ROS Domain、各组状态、退出时全程深度状态计数（含未按 s 的预览）与融合帧数，以及由收到的 RGB 源时间戳计算的帧率。填写了 `probe_samples.csv` 时还含触测重复性。 |
| `raw/group_NNN/NNNN.npz` | 每个采集帧的原始 RGB、已匹配的原始深度字节、图像布局和编码、时间戳、RGB 角点及同步的 `base_T_end`。缺深度时省略该流，缺位姿时保存空矩阵。640×480 的 RGB8 + 16UC1 每组 60 帧约 90 MiB。 |
| `replay_comparison.csv` | 回放生成，每组每算法每角的有效率、RMSE、相同有效帧的 RMSE、抖动与算法处理耗时中位数。 |
| `corners.png` | 首次成功识别时保存的编号图，核对 `0 TL`、`1 TR`、`2 BR`、`3 BL` 与实测记录。 |

有符号偏差统一为 `估计坐标 − 测针参考`。测针触点重复性、TCP 标定和机器人正运动学会影响基座系参考值。解读时把测针散布与视觉相对测针的误差放在一起看。平面拟合残差和 PnP 重投影误差分别衡量两路内部拟合，三维偏差用测针参考计算。

## 使用 RealSense SDK 原生空间滤波

原始帧模式可直接使用原来的两个启动命令并做同帧回放。如果需要实际调用 librealsense 的处理块，请将原相机进程退出，在两个终端分别运行：

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/handeye_calibration/run.sh camera \
  --camera-options scripts/tools/d405_depth_accuracy/config/camera_options_sdk.yaml
```

```bash
PIPERL_ROS_DOMAIN_ID=64 bash scripts/tools/d405_depth_accuracy/run.sh \
  --handeye-dir scripts/tools/handeye_calibration/results/20261204_223907_456133 \
  --sdk-filtered-input
```

驱动依次执行深度转视差、SDK 空间滤波、视差转深度，保持原分辨率并关闭时序与填洞。第二条命令声明输入已经滤波，工具只做角点提取。驱动动态参数以本项目所用 wrapper 的参数名为准，可用 `ros2 param dump /handeye/handeye_d405` 在同一 ROS 域核对。此模式归档的是驱动输出的滤后图，回放只汇总 SDK 输入结果；原始帧模式的回放用于公平比较算法。两种路径的量化顺序和基线来源可能不同。

## 深度算法回放对照

固定板和底座，分别在约 200、300、425 mm 停稳，各按一次 `s`。用下面的命令对同一会话比较单像素（对齐 RGB 后同像素取最近可见深度）、局部中值、视差空间滤波加局部中值，以及两种平面算法，无需连接相机或机械臂。

```bash
bash scripts/tools/d405_depth_accuracy/run.sh --replay outputs/d405_depth_accuracy/<本次会话目录>
```

回放 CSV 中 `optical_z_rmse_mm` 和 `optical_z_bias_mm` 以测针坐标经同步位姿和手眼矩阵变换到彩色光学系后的 Z 为参考，单位 mm；正偏差表示估计偏远。三维 RMSE 使用基座系 XYZ。配对的 Z 平均偏差、Z RMSE 与三维抖动见 `paired_z_bias_mm`、`paired_z_rmse_mm`、`paired_jitter_mm`；配对对照方法见 `paired_method`，有效帧数按角点统计。

回放复用每帧检测出的 RGB 四角、同一幅深度图和同步位姿，用会话内保存的内外参、深度参数和测针参考计算。有效率的分母包括缺深度、丢码和缺位姿的采集帧。共同有效帧为零时，同帧 RMSE 留空。处理耗时仅统计实际运行深度估计的帧，不含 ROS 通信、解码、存盘和绘图。旧版本会话没有原始深度，无法回放。
