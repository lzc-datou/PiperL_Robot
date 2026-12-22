# 静止花苞多点访问 S0–S2

用腕部 D405 和 GPU YOLO26s 在停稳时观测成熟花苞。以当前实测关节位置为观察位 O，在 base_link 下锁定表面点，按融合图像从左到右编号，逐颗选择筒口姿态。第 i 颗访问顺序为 O → Pi → Oi，Pi 为筒口到可见表面 10 mm 的对准点，停稳后保持 2 秒，Oi 为返回本轮起点的关节点。预览只调用 MoveIt 规划。运动仍通过原 MultiPointTask 与 MoveIt ExecuteTrajectory 执行。没有跟随、连续伺服、100 mm 推进、套入或自动回零。

**在手摆观察位 O 一次定位，整批只按一次 Y。** 第一批合格目标锁定后停止推理。后续运动按已记录的基座坐标和实测关节反馈进行，花苞离开视野不会触发重新识别。实机不检测锁定后花苞是否移动。花枝、花盆、基座或安装位置发生变化时，停止本轮，重新定位。10 mm 是沿筒口轴线到初始表面采样点的目标距离，花尖可能更近。尚未实机验证绝对间隙。

## 离线与隔离验证

在仓库根目录使用以下命令。check 只核对配置、标定与安装模型。仿真固定使用共享内存域 95 和 mock_components/GenericSystem，不加载实体驱动，不需要 CAN 和实体相机。默认无图形窗口。S1 和 S2 复用本机已准备的 outputs/jasmine/venv、YOLO 权重和 outputs/tasks/jasmine_multi_point/assets/ 下的 meshes.npz、raster.so，需可用的 NVIDIA GPU。

```bash
bash scripts/task/jasmine_multi_point/run.sh check
bash scripts/task/jasmine_multi_point/run.sh sim --baseline
bash scripts/task/jasmine_multi_point/run.sh sim --count 5 --preview
bash scripts/task/jasmine_multi_point/run.sh sim --count 1
bash scripts/task/jasmine_multi_point/run.sh sim --count 2 --wide --empty-first --preview
bash scripts/task/jasmine_multi_point/run.sh sim --count 2 --wide --empty-first
bash scripts/task/jasmine_multi_point/run.sh sim --count 2 --empty-first
bash scripts/task/jasmine_multi_point/run.sh sim --count 4
bash scripts/task/jasmine_multi_point/run.sh sim --dense --count 4 --soft-buds
```

### 重建仿真资源

[视觉工具包](../../tools/jasmine_edge_kit/README.md)提供 YOLO26s 权重和 BoT-SORT。GPU 子进程使用独立的 `outputs/jasmine/venv`，与 ROS Python 环境分开。重建环境时安装适配本机 CUDA 的 PyTorch、torchvision、NumPy、SciPy、OpenCV、PyYAML 和[推理依赖](../../tools/jasmine_edge_kit/runtime/requirements.txt)。网格提取还需 usd-core 与 g++。当前识别链路无需 SAM2。

以下命令读取 `~/Jasmine_models` 里的花苞和农田 USD，重新生成 `outputs/tasks/jasmine_multi_point/assets/` 下的 `meshes.npz`、`assets.json` 和 `raster.so`。仅在资源缺失或更新后运行，运行时关闭仿真。

```bash
bash scripts/piperl/run.sh --python-only python -IB scripts/tools/jasmine_edge_kit/verify.py --require-model
bash scripts/piperl/run.sh --python-only outputs/jasmine/venv/bin/python -B -m scripts.task.jasmine_multi_point.simulation.prepare --root "$HOME/Jasmine_models"
```

### 回放实机预览

在图形桌面运行以下命令，回车关闭。仅使用原会话保留的观察位、手眼配置和融合坐标，以及仿真默认桌面场景。无需相机或 CAN，不重跑识别。去掉 `--rviz` 可在无窗口环境下运行。

```bash
bash scripts/task/jasmine_multi_point/run.sh sim --preview --soft-buds --replay outputs/tasks/jasmine_multi_point/20261220_164924_486886 --rviz
```

## 实机验证

[当前进度与实测结果](../../../docs/茉莉花多点任务进度.md)

限时自检可用 `bash scripts/task/jasmine_multi_point/run.sh view --seconds 30`，加 `--headless` 关闭图形显示。长时间验证使用 `view --seconds 360 --headless`。统计写入本轮 rgbd.json。检查 pairs、sync_errors、max_age_ms、max_gap_ms 和 stable_windows。header_leads 和 max_header_lead_ms 统计 ROS 标头超前情况。设备曝光时刻由硬件元数据和主机内核时间换算，仍校验帧龄和时序。

**预览和执行共用表面定位、目标姿态和碰撞包络。** 每次启动都在 O 重新采集，沿选定姿态的筒口 +Z 在实测表面点前 10 mm 停下。无需完整白色轮廓或花轴，O.json 的 axis、apex 均为 null。执行只接受本轮多帧融合的点，禁止直接用旧预览、单帧或回放坐标启动运动。

只看相机可运行 `bash scripts/task/jasmine_multi_point/run.sh view`，按 Q 关闭，不启动机械臂。左侧为实时彩色图，右侧为最近一次推理。橙框表示成熟花苞，蓝框为其他类别，绿色十字表示三维测量点。青色十字标记筒口前 150 mm 处的轴线投影。图中 O ref 150 mm 只用于摆放观察位，目标停距为 10 mm。Z 为相机光轴深度，W 为筒口系三维坐标，单位 mm。2D only 表示缺少同步彩深，不能用于运动。real 同样显示窗口，右侧在采集时更新，观察位融合编号以 P 开头。关闭显示窗口不会停止运动。

1. 开始前排查既往急停和停止后位移，确认物理急停可用、控制权独占、关节反馈正常、机械臂模式与使能正确。沿用项目 CAN 控制面板，不自动使能。关闭原来的跟随、手柄、其他运动控制与仅彩色相机进程。使用本机桌面终端，默认使用多点任务域 43。检查有无其他域占用硬件。
2. 核实 [config/scene.yaml](config/scene.yaml)。默认只有桌面，运行时为每颗已融合花苞加入圆柱碰撞体。两种模式均按观察位 +Z 建模，圆柱半径 24 mm，从表面向筒口延伸 6 mm、向后延伸 24 mm。密集目标可能互相遮挡路径。须按现场补齐花盆、支架、枝叶及其他障碍物，确认整臂、套筒和相机全程净空，人员撤离。可用 --scene 指定其他同格式文件，保留 tabletop 并避免使用 bud_ 前缀。未建模空间没有自动避障保证。
3. 默认预览、执行和 check 使用手眼会话 [20261214_182620_929847](../../tools/handeye_calibration/results/20261214_182620_929847/analysis/报告.md)。session.json 未填相机序列号和 TCP 偏移，需现场核对相机。标定时按零偏移解释，与该次驱动日志一致。10 姿态板心 RMS 为 5.504 mm，尚未验证 3 mm 实机精度。仿真固定使用原有相机快照。默认工作筒口采用 link6 下 (0, −60, 82) mm 的 CAD 孔口，需实测核对。可传 --handeye-dir、--tcp-file、--serial。官方栈使用默认零偏移 tcp_link，程序将工作筒口目标换算到该连杆。运行模型与默认安装不符时拒绝启动。
4. 选择能清楚看到静止花苞的观察位。取消初始轴向距离和横向半径限制，保留原生深度 70–500 mm、跟踪、融合及碰撞检查。实机没有固定数量上限。没有合格视觉候选时保持观察位分批重试，Ctrl+C 退出。若有候选但全部规划失败，预览停留在结果页供排查。设备故障、时钟异常、反馈过期或观察位漂移会终止本轮。
5. 用 `clock` 单独检查时钟，检查通过再做不发送运动轨迹的实机预览。该检查不打开相机、机械臂或 CAN。real 会启动或复用相机，自动打开识别窗口并单独启动官方驱动，启动参数为 auto_enable:=false 和 control_enabled:=false。检测到已有驱动、控制器、MoveIt 或控制输出时拒绝接管。等待健康反馈并先保存实测六轴角到 observation.yaml，随后以该姿态初始化 MoveIt。预览模式不启动轨迹控制器。预览也需要有效的实测关节反馈、诊断及使能。预览完成后回车退出。

```bash
cd /home/lzc/ROS2_Workspace/PiperL_Robot
bash scripts/task/jasmine_multi_point/run.sh clock
bash scripts/task/jasmine_multi_point/run.sh real
```

本任务新开的 RViz 默认收起左侧手动规划和显示设置栏，点击三维视图左边缘中间的小箭头即可展开。已有的 RViz 窗口沿用原布局。轨迹由脚本规划，执行在终端确认。

在 RViz 中核对青色 O 和筒口 +Z。P 编号对应融合图像从左至右的目标。黄色表示待规划，绿色表示去程和回程都成功，红色带 x 表示跳过。大点为表面，小点为预定筒口，红绿蓝短轴为目标 X/Y/Z。细箭头表示 10 mm 对准方向，实际规划轨迹看循环播放的半透明机械臂。只有完整往返才进入动画。若复用其他 RViz，需同时订阅 `/multi_point/targets` 和 `/multi_point/display_planned_path`，建议关闭旧窗口让任务自动创建。

6. 关闭旧预览再启动执行模式。任务在控制转发关闭时读取反馈，重新定位，先在 O 规划所有候选的往返轨迹。终端列出通过、初筛排除和规划跳过的编号，RViz 循环播放全部通过的轨迹。若某颗去程或回程无法规划，整对跳过。无可执行轨迹时不提示授权、不出发。
7. 核实手眼、筒口、急停、现场净空和全部轨迹，**在终端只按一次 Y**，无需回车。该按键同时确认现场条件并授权列表中的全部往返。按其他键取消整批。不要点击 RViz 的 Execute。确认后不会在每颗或每段前再次询问，也不会临时追加目标或重规划。
8. 每颗到位停稳后保持 2 秒，核对反馈、场景和模型，按审核过的回程返回 O，停稳再访问下一颗，最后一颗也返回。实际停留还包括停稳和校验耗时。若目标或现场发生变化，停止本轮并重新定位。设备异常、反馈偏差、场景或模型改变会中止本批次。

```bash
bash scripts/task/jasmine_multi_point/run.sh real --execute
```

等待授权时直接回车放弃整批。执行中 Ctrl+C 请求取消并由多点任务处理停止。软件取消和控制门不等同于物理制动。出现异常请现场确认停稳，必要时使用物理急停。任务异常结束不自动撤离或恢复旧轨迹，可能停在当前访问位。

## 密集花苞实验

默认保留全部碰撞检查。现场允许末端连接件碰到柔性花苞时，在预览和执行时分别显式指定 `--soft-buds`。以下两步分开运行，每次启动都重新定位和规划。

先检查 RViz 中每条去程和回程。

```bash
bash scripts/task/jasmine_multi_point/run.sh real --soft-buds
```

关闭预览，检查现场，重新核对本轮轨迹后在终端确认一次。

```bash
bash scripts/task/jasmine_multi_point/run.sh real --execute --soft-buds
```

实验选项只在本任务的 MoveIt 场景里允许 `terminal_connector_link` 与本轮全部 `jasmine_multi_point/bud_N` 圆柱相交，覆盖整条往返轨迹和邻花。整件连接件都适用，无法限定接触部位、力或位移。其他连杆、相机外壳、桌面和自碰撞规则保持原样。任务在观察位且控制门关闭时写入并回读核对，退出时若场景服务仍可用且矩阵未被外部改动则恢复。锁定后花枝若被带动，应停止本轮并重新定位。

## 判定与记录

每次启动都将当前实测姿态作为新 O。若上轮在访问位中止，先确认停稳并安全恢复到合适的观察位，再启动新一轮。不要在近花位置直接重启或重放旧轨迹。

场景检查根据同一份关节快照验证腕部 D405 的五个坐标系是否随 link6 刚性运动，核对通过后按安装变换比较。异常 TF、场景障碍物和碰撞设置变化仍会中止。排查回程失败时可对照 execution 子目录中的 001_scene.json、002_scene.json 以及本轮 camera_tf.json。

**相机帧龄按目标是否锁定处理。** 采集和锁定时仍要求彩色与深度曝光都在最近 230 ms 内，过期帧不能用于定位。锁定后，规划、等待确认、去程、到位、保持和回程均使用已记录的目标坐标。只有帧龄超限时继续运行，不等待新帧。每次连续超限在终端和 `events.jsonl` 记录一次 `rgbd_age_warning`，新鲜帧恢复时记录 `rgbd_age_recovered`。相机画面可能滞后，恢复后也不重新定位。

彩深不同步单独处理。仅在观察位 O、转发关闭且整批未授权时，允许短暂配对偏差等待最多 1 秒，记录 `rgbd_wait_at_origin` 和 `rgbd_recovered`。已授权后配对偏差仍会中止。设备发布源消失或变化、标定改变、曝光时间超前、时钟和关节反馈异常等保护保留。

在 O 取六次独立曝光，每帧按曝光时刻插值关节反馈。检测框中心椭圆内取筒口方向靠前的一片深度点，选靠近该片中位位置的实测样本。按彩色内参和深度估算框长边，超过 24 mm 时按疑似大片背景剔除。同一跟踪号至少三帧有效，三维点与选中样本偏差均不超过 2 mm。两稳定点间距不超过 12 mm 时，代表点间距须至少 4 mm，且至少 3 帧同时看到两者，每帧要求三维间距至少 4 mm、框交并比不超过 0.15、按两框平均宽高归一化后的中心距离至少 0.65，才保留两颗。证据不足时按有效帧数、置信度中位数、深度支持点数中位数依次择优保留一颗。这些阈值仍需密集实物样品验证。

每颗尝试 19 种姿态，包括观察位朝向、沿 8 个方位各倾斜 6° 和 12°、原轴滚转 ±25°。筒口中心等于锁定表面点减去 10 mm 乘以候选筒口 +Z 单位向量。逐个检查 MoveIt 逆解、限位及正解一致性，按相对 O 的关节变化量、倾角、滚转和邻花接近程度综合排序。逆解用于估算，最终轨迹由 MoveIt 规划。依序选择第一组去程和回程均通过的姿态，规划不可达时尝试下一候选，设备、反馈和场景异常仍中止。RViz 箭头和坐标轴显示最终选择。

锁定后不再拍摄复核目标，仍监测相机流、设备来源、时间、关节反馈和控制器输出。下发前检查场景和模型。控制器输出与实测或轨迹起点与实测关节偏差超过 0.003 rad 时禁止下发。

返回前用实测关节正解与锁定坐标核对横向误差、轴向停距误差各不超过 3 mm，同时要求筒口至锁定表面前方 6 mm 的包络前端轴向距离大于 3 mm。该检查无法独立证明物理间隙。仿真另用起点采样射线与无噪声网格的交点计算真值停距。检索 summary.json 中的 localization、endpoint_mm、hold_seconds、results、skipped 以及 execution 子目录的 DWELL 事件。

输出在 outputs/tasks/jasmine_multi_point/会话/，包括 targets.yaml、origin.json、events.jsonl、preview/、execution/ 和 summary.json 或 failure.json。相机原图、深度和识别画面均不归档。推理缓冲使用 /dev/shm，显示使用内存套接字。surfaces.json 记录末帧、各帧有效数、拒绝计数和 close_pairs 判别依据。policy.json 记录实验选项。approaches.json 记录各候选的逆解码、可行姿态评分、规划失败原因与最终下标 selected_index（从 0 起）。O.json 记录融合目标及曝光序号，selection.json 记录视觉初筛。预览查看 preview_selection.json 的最终名单、preview_plans.json 的分段与错误、markers.json 和 preview_trajectory.json（有成功往返时）。mount_tf.json 和 camera_tf.json 记录相机挂接和坐标链查询。执行模式下 batch.json 保存待审核目标、初筛排除和规划跳过的编号，batch_trajectory.json 保存整批显示轨迹，events.jsonl 的 batch_confirmed 记录本批授权。targets.yaml 仅供检查，不得用通用多点命令直接执行。

## 代码位置

- [run.sh](run.sh) 和 [run.py](run.py) 提供 `clock`、`check`、`view`、`sim`、`real` 五个入口。
- [camera/](camera/) 管理 D405 订阅、原生彩深配对、曝光时刻、设备预检、手眼与 TCP。阈值见 [limits.yaml](config/limits.yaml)。[live.py](live.py) 将曝光配对到实测关节并负责实机授权。
- [perception/](perception/) 负责 GPU 推理子进程、深度取样、静态多帧融合与近邻判别。[simulation/](simulation/) 负责 USD 资源提取、隔离场景渲染和模拟真值。
- [visit.py](visit.py) 组织访问并逐颗验收。[targets.py](targets.py) 定义停距、保持和包络。[approach.py](approach.py) 筛选姿态。[contacts.py](contacts.py) 管理接触选项。[motion.py](motion.py) 复用多点任务和官方 MoveIt 执行链。
- [frames.py](frames.py) 核对腕部坐标链。[preview.py](preview.py) 管理往返预览与 RViz 标记。[viewer.py](viewer.py) 显示双画面。
