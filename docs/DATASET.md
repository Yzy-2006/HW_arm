# 采集数据约定 v2

本文件只定义原始数据、时序、质量规则和 LeRobot 映射。真机正式录制的操作顺序见[真机数据采集流程](DATA_COLLECTION_WORKFLOW.md)，当天预检和验收总清单见[真机实验流程](REAL_ROBOT_EXPERIMENT.md)，三相机和夹爪的专项准备分别见[相机序列号配置](CAMERA_CONFIGURATION.md)和[双夹爪标定](GRIPPER_CALIBRATION.md)。

## 原始片段

```text
<dataset_root>/episode_<time>_<id>/
├── episode.json             任务、相机、配置内容和校验值、状态、帧数
├── frames.jsonl             每行一个采样记录
└── images/{head,left_wrist,right_wrist}/000000.jpg
```

未完成片段目录以 `.partial` 结尾。丢弃操作只删除当前未提交片段。
采集和保存使用同一 ROS 单线程执行器，没有后台编码线程争抢下一段缓冲区。
图像先落盘、JSONL 后追加；写入失败的片段不会被提交为 complete。

## 原始帧字段

| 字段 | 顺序/单位 | 来源 |
|---|---|---|
| `q` | 左 7 + 右 7；rad | `/dexbotCtl/midMonitor_msg_send` |
| `dq` | 左 7 + 右 7；rad/s | 同上 |
| `joint_target` | 左 7 + 右 7；rad | `/dexbotCtl/ctl_data_pub` 的 `l_position/r_position` |
| `tcp` | 左 XYZ/RPY + 右 XYZ/RPY；m/rad | `/dexbotCtl/DescPub/Fk_ret_data_pub` |
| `tcp_target` | 左 XYZ/RPY + 右 XYZ/RPY；m/rad | `/dexbotCtl/upperMonitor_msg_send` |
| `gripper_state` | [左反馈、右反馈、左目标、右目标]；0=开，1=闭 | `/towel/gripper_state` |
| `timestamp_s` | 自片段开始的单调时钟秒数 | 采样端 |
| `stream_timestamps` | 各话题到达时间、存在时的 ROS 消息时间 | 回调端 |
| `camera_timestamps` | 相机帧号、设备时间戳和时钟域、到达时间 | RealSense 接收线程 |

`tcp_target` 是上层名义位置目标；`joint_target` 是中层发布的关节目标，
已经过逆解/当前中层位置控制逻辑，随后仍由伺服层插补。二者不能混为同一个动作标签。
`tcp` 和 `q` 是观测，不能拿它们冒充已下发动作。

## 时间对齐

ROS 各话题和三台 USB 相机没有共享硬件触发。本采集器进行最新样本对齐并检查接收时间，
**不是严格硬件同步**。没有 header 的 FK/夹爪消息只能记录到达时间。
采样目标 30 Hz。重复相机帧不会作为新帧写入。启用关节停顿过滤后，当前采样与上一条已保存帧
比较，任一参与判断的实测关节达到自己的位移阈值，或夹爪的反馈或目标状态发生变化，就保留该帧。
跳过的采样不会更新比较基准。

`recording.yaml` 中 `min_joint_delta_rad` 是默认阈值，
`min_joint_delta_rad_by_joint` 可以按关节名覆盖，单位均为 rad。例如：

```yaml
min_joint_delta_rad: 0.01
min_joint_delta_rad_by_joint:
  left_joint_1: 0.02
  right_joint_7: 0.005
```

关节名为 `left_joint_1` 至 `left_joint_7` 和 `right_joint_1` 至 `right_joint_7`。
阈值为 0 的关节不参与判断。所有有效阈值都为 0 时关闭停顿过滤。
真正的采集间隙超限仍会中止片段并保留原始证据。

录制过程中每 2 秒输出一次 `Capture diagnostics`，保存或中止时额外输出一次。
`callback_interval_ms(avg/max)` 是采样回调起始时间的平均/最大间隔；
`sample_body_ms` 是本次采样主体执行耗时（截至打印诊断之前）；
`callback_exec_ms(last/avg/max)` 是已经结束的回调的完整执行耗时，包含日志输出；
`callback_thread_cpu_ms(last/avg/max)` 是对应回调线程实际消耗的 CPU 时间。
因此当前回调的完整耗时会在后续日志和资源记录中体现；墙钟耗时明显高于线程 CPU 时间
说明存在等待或调度延迟，不能仅凭差值判断是 CPU 争抢还是锁/GIL/I/O 等待。
`frame_gap_ms(current/max)` 是采样时距上一帧已保存采样时间的当前/最大间隔；
`write_ms(last/avg/max)` 是整帧保存耗时（含三路 JPEG 质量 90 编码写入与 JSONL 追加/flush），
`jpeg_write_ms` 是最近一次保存中各路 JPEG 的耗时。这些耗时不代表磁盘 fsync 持久化时间。
相机诊断中的 `frame` 是采样检查时的帧号，`previous_saved` 是此前已保存的相机帧号，
`step` 是二者之差，`age_ms` 是采样检查时该相机帧到达采集进程后经过的时间，
不含随后写盘的耗时；中止日志改为使用中止检查时的相机信息。
`duplicate_skips` 记录因任一路相机帧号未更新而跳过的采样次数。
`motion_skips` 记录所有参与判断的关节变化均低于各自阈值且夹爪状态未变而跳过的采样次数。
采样 FPS、平均值、最大值和跳过次数从当前 episode 开始累计；中止时尽可能读取相机线程的最新帧号。
相机的 `arrival_ms(last/max)` 是接收线程连续收到图像的主机时间间隔，
`device_interval_ms` 是连续收到图像的设备时间戳间隔，`receiver_frame_gaps` 是接收时帧号跳过的累计数量。
这些相机接收统计从相机启动开始累计，和相对于已保存帧的 `step` 不同。
主机接收间隔变大而设备时间戳间隔正常时，应排查接收线程调度或传输延迟；
帧号和设备时间戳同时跳变说明接收到了间隔更大的曝光帧，但不能仅凭这些字段断言 USB 故障。
写盘耗时应与 `writer_queue` 的积压一起看，后台单次写入较慢不等于采样被同步阻塞。
诊断不改变采集阈值。

录制配置快照中至少有一个有效关节阈值大于 0 的片段，导出时将已保存帧逐帧写入，
不重复补帧，也不再次过滤夹爪变化帧。训练时间轴为 `frame_index / fps`，
因此停顿以及阈值过滤造成的时间空档都会被压缩，播放速度可能快于真实操作。
校验仍要求原始时间有限且严格递增，但不再对这种片段的保存帧间隔应用 `max_frame_gap_s`。
未启用停顿过滤的旧片段保留间隔校验和基于真实时间的上一帧保持重采样；两种模式须分开导出。
启用 `auxiliary.capture_time_s` 可保留所选原始帧的实际采样时间，它不等于压缩后的训练时间。
完整的原始消息和相机时钟信息仍保存在 JSONL 中，便于以后重新对齐/导出。

## 已导出数据的离线筛选

`collection/filter_lerobot.py` 可以对已采集并导出的 LeRobot v3 数据集再次执行关节停顿过滤。
它直接读取已有 Parquet 和视频，不需要连接机器人，也不要求保留原始 JPEG。
离线处理默认读取 `config/filter_lerobot.yaml`。修改该文件可设置默认阈值和单个关节的覆盖值。
例如，以下配置将左臂第 1 关节设为 0.03 rad、右臂第 7 关节设为 0.005 rad，
其他关节使用 0.02 rad。

```yaml
min_joint_delta_rad: 0.02
min_joint_delta_rad_by_joint:
  left_joint_1: 0.03
  right_joint_7: 0.005
```

在安装了 LeRobot、PyArrow 和 PyAV 的训练环境执行（本机已有 `lerobot` Conda 环境；
其他机器可使用已配置的 `towel-pi05` 环境）。先只统计，不读取视频、不写文件：

```bash
conda activate lerobot
cd /home/yanziyu/projects/HW_arm/towel_task
make filter-data DATASET=/home/yanziyu/datasets/fold-flat-towel \
  ARGS="--dry-run"
```

确认保留比例后输出到新目录：

```bash
make filter-data DATASET=/home/yanziyu/datasets/fold-flat-towel \
  OUTPUT=/home/yanziyu/datasets/fold-flat-towel-filtered-002
```

可用 `FILTER_CONFIG=/absolute/path/to/filter.yaml` 选择另一份 YAML。
临时传入 `MIN_JOINT_DELTA_RAD` 或重复传入 `--joint-threshold NAME=RAD` 会覆盖 YAML 中对应的值。
直接运行脚本时，用 `--config` 指定 YAML，用 `--episodes 0 1` 先处理部分轨迹。

```bash
python collection/filter_lerobot.py \
  --dataset /home/yanziyu/datasets/fold-flat-towel \
  --output /home/yanziyu/datasets/fold-flat-towel-filtered-test \
  --config config/filter_lerobot.yaml --episodes 0 1
```

筛选比较当前帧和上一条保留帧的 14 个实测关节角（`observation.state`，不是动作目标）；
任一参与判断的关节达到各自阈值时保留该帧。左右夹爪的反馈或目标状态变化、任务变化，
以及每段首尾帧始终保留。默认阈值必须为正的有限数，单个关节可设为 0 以排除该关节。
至少要保留一个参与判断的关节。已在采集时删除的帧无法恢复。

工具由 LeRobot 写入接口重新编码所有视频并生成帧索引、时间戳、episode 元数据和统计信息。
原始数据不修改，输出目录必须不存在，且不能与源目录互相包含。输出中的 episode 从 0 连续编号；
`meta/offline_filter.json` 记录阈值、源 episode 编号、保留的原始帧号和原始数据集时间戳。
其他数值特征随同一组帧保留；原数据集的缓存、原始 JSONL 旁路文件不复制。
转换失败或中断时输出目录带有 `FILTER_INCOMPLETE` 标记，不应当作完整数据集使用；重试时使用新目录。

**筛选后仍使用原数据集 FPS，删除帧对应的时间被压缩，因此轨迹时长变短。**
视频会重新编码，处理时间和临时磁盘占用取决于保留帧数。重新回放时改用新目录，并先用 RViz 预览：

```bash
make replay ARGS="--dataset /home/yanziyu/datasets/fold-flat-towel-filtered-002 --episode 0 --max-frames 90 --rviz"
```

## 人工可视化裁剪

可直接打开录制目录（原始 JSONL/JPEG）或本项目的 LeRobot v3 数据集，在浏览器中逐帧预览。
在已有的 `lerobot` 环境运行：

```bash
conda activate lerobot
cd /home/yanziyu/projects/HW_arm/towel_task
make edit-data DATASET=data/raw/fold_towel
```

打开终端打印的地址，默认是 `http://127.0.0.1:8766`。
端口占用时自动寻找后续端口；也可通过 `ARGS="--port 8800"` 指定起始端口。
服务只监听本机，无需 ROS、机器人或外部网页服务。
不指定 `DATASET` 时，在网页顶部输入数据集目录后点击“打开数据集”。
原始录制模式每两秒发现已完整保存的新 Episode。目录可以先建为空目录，
采集期间可编辑之前保存的条目。正在录制、写入失败和丢弃的条目不会进入列表。

使用同一对起止帧输入框设置“停顿筛选阈值（rad）”，点击“添加筛选区间”。
每个区间可设不同的阈值，区间不能重叠，未设置阈值的帧会全部保留。
筛选比较实测关节角与区间内上一保留帧的差值，并保留区间首尾、夹爪状态变化和任务变化帧。
仅使用停顿筛选时，一条输入 Episode 仍输出为一条，保留帧按原顺序排列，训练时间按原 FPS 连续编号。
侧栏显示预计保留帧数，蓝色时间轴标记代表筛选区间。

1. 选择 Episode，播放或拖动时间轴，通过左右箭头逐帧定位，也可直接输入帧号。
2. 在需要删除的位置点击“标记起点”和“标记终点”，然后点击“添加删除区间”。
   起止帧均包含在删除范围内，帧号从 0 开始。允许多个区间，重叠或相邻区间自动合并。
3. 在右侧查看区间和保留帧数；点击区间可跳转，点击叉号移除标记。
   可撤销修改、清空本条标记或删除整条 Episode。勾选“只播放保留帧”可预览导出时的播放节奏。
4. 使用“保存方案”下载 JSON 文件，“载入方案”可以继续修改。
   同一浏览器会自动保存标记；浏览器缓存可能被清理，长期保留请保存 JSON 方案。
5. 填写负责人，每条检查完后点击“标记本条已完成”，无须删除的条目也需要标记完成。
   修改删除或筛选区间会使该条重新变为待检查。原始录制模式可随时点击“导出已完成的 Episode”，
   将当前已审核的条目导出为一个 LeRobot v3 数据集。原始帧按保存顺序导出，期间新增录制可在下一次导出纳入。
   LeRobot 输入模式要求全部 Episode 审核完成。每次导出指定一个尚不存在的目录。
   导出按点击时的标记快照执行，期间继续修改的标记须另行导出才会生效。

三路预览按同一源帧同步切换，播放速度受到解码和本机性能限制；定位和删除始终按帧精确执行。
**中间删除后，前后保留的连续片段分别输出为独立 Episode**，不会将断开的动作拼接。
未标记的 Episode 完整保留；整条删除的 Episode 不写入输出。禁止删除整个数据集的所有帧。

导出复用 LeRobot 写入接口，同步重建所有视频、数值特征、时间戳、连续编号和统计信息。
每条新 Episode 的训练时间从 0 开始，FPS 不变；辅助采集时间等数值字段保留原值。
输出目录不得与源目录互相包含，已有目录不会被覆盖。源文件保持不变。
`meta/manual_trim.json` 记录删除区间、筛选区间和每条输出轨迹对应的源 Episode、帧号和时间戳。
原始 JSONL 旁路文件不复制。导出失败会留下 `FILTER_INCOMPLETE` 标记，重试须使用新目录。
导出较大的数据集会重新编码视频，需要留出磁盘空间；结束服务前请等待导出完成。

### 多人分工与合并

每台电脑复制同一份完整的原始 LeRobot 数据集，不要重新编号或重新导出。
本机路径可以不同。打开后，后台对 `meta/`、`data/`、`videos/` 下文件的路径和完整内容计算
SHA-256 身份校验；校验期间可以预览和编辑，完成后才能保存、载入、合并方案或导出。
大数据集的首次校验需要读取全部视频，耗时取决于磁盘速度。

1. 每人填写负责人，输入分工起止 Episode 编号（均包含），点击“添加分工范围”。
   例如 A 负责 0–19，B 负责 20–39。可多次添加不连续的范围，勾选“只看分工范围”筛选。
2. 每条轨迹检查后点击“标记本条已完成”。即使保留整条也要完成标记；
   删除整条后同样需要完成标记。编辑分工外的轨迹会自动将它加入本人的分工。
   空白且未完成的条目可“移出本条分工”，有标记的条目须先清空、已完成的须先重新检查。
3. 点击“保存方案”，将 JSON 文件交给主机；个人不需要导出视频。
4. 主机先打开本机数据集，再点击“合并方案”，可以一次选择多个 JSON。
   方案以数据内容身份匹配，忽略文件里记录的原机器目录。
   “载入方案”会替换当前工作方案，“合并方案”会保留其他分工；两者均可撤销。
5. 重复分工会弹出 Episode、负责人、完成状态及删除区间，逐条选择保留当前或导入记录。
   即使两份记录相同，也要求明确选择；不会自动叠加删除区间。
   取消、文件无效或数据身份不匹配时，整个本次导入不会应用。
6. 检查页面上的未完成 Episode 列表，全部完成后统一导出。
   输出 `meta/manual_trim.json` 内含合并后的负责人、完成状态和数据身份记录。

协作方案格式为版本 2。版本 1 没有数据身份和完成状态，无法可靠用于跨电脑合并，因此不接受直接导入；
原浏览器中的旧草稿仍可继续编辑并保存成新格式，但所有条目都需要重新确认完成。
浏览器草稿按本机目录保存，重新打开同一路径时会检查数据身份；内容变化会停止应用旧草稿。
导出前会重新校验源内容。处理期间不要修改或重新生成原始数据集。

## LeRobot 默认表示

- `observation.state`：16 维，左 7 关节角 + 左夹爪反馈状态 + 右 7 关节角 + 右夹爪反馈状态。
- `action`：16 维，左 7 关节目标角 + 左夹爪目标状态 + 右 7 关节目标角 + 右夹爪目标状态。
- `observation.images.head/left_wrist/right_wrist`：三路 RGB 图像；由 JPEG 转成 LeRobot 视频流。
- `task`：每段的自然语言任务描述。
- 关节速度、实测 TCP、名义 TCP 目标、原始采样时间可通过导出 YAML 选择；没有原始夹爪角度/力矩数组。

关节量单位 rad；第 7、15 维夹爪量为二值 0/1，不是连续开度。
反馈状态按标定后的行程比例判断，使用 0.4/0.6 阈值滞回；初次反馈使用 0.5 阈值。
所以“反馈闭合”表示行程分类结果，并不证明已夹紧毛巾；动作状态表示操作者的开/闭意图。
控制中仍使用角度反馈和 PD 力矩，但这些数值不进入逐帧采集数据。
标定端点保存在独立配置和片段配置快照里，便于复现状态判定。

未标定、未收到反馈或反馈超时时，VR 发布 -1，采集器拒绝开始/中止当前片段。
已经切换闭合目标但夹爪尚未移动完成时，观测可以为 0，动作是 1，不能用同一个按键位替代两者。

此版 schema_version=2，仅包含位置、夹爪与图像数据。导出器拒绝 v1；旧数据不能只改维度名当作开合状态。
旧片段如需迁移，必须有对应的端点标定与真实开合目标来源，当前没有自动迁移。

## 数据质量与拆分

每段只包含一次完整示教，任务文本描述实际操作。失败/误操作片段用丢弃服务剔除。
训练/验证按整段示教划分，避免同一段相邻帧同时进入训练和验证。
相机序列号、分辨率或机器人配置变化时分数据集保存，并保留原始文件和配置。

## 校验与导出入口

当前默认 `dataset_root` 是 `data/raw/fold_towel`，对应以下命令：

```bash
make validate-data
make export-data OUTPUT=/home/yanziyu/projects/HW_arm/towel_task/data/final
```

导出字段由 [`config/export_lerobot.yaml`](../config/export_lerobot.yaml) 控制。默认配置
只导出 π0.5 训练需要的 `observation.state`、`action`、图像和 `task`；在 `fields` 中打开
辅助字段或 `raw.q`、`raw.joint_target`、原始时间字段即可额外保留对应逐帧数值，在 `images` 中可以关闭某一路相机。`raw_sidecars` 可将
字典型的 `stream_timestamps`、`camera_timestamps` 写入导出目录的 `meta/*.jsonl`，它们
不会被强行转换成固定形状的 LeRobot feature。命令行可以替换配置：

```bash
make export-data OUTPUT=/absolute/path/to/lerobot_data \
  EXPORT_CONFIG=/absolute/path/to/export.yaml
```

导出目录中的 `meta/towel_schema.json` 会记录实际选中的字段和配置文件路径。原始目录
不会被删除；未选择的内容仍可从原始 episode 重新导出。

如果修改了 `config/recording.yaml` 的 `dataset_root`，两个命令均增加 `DATASET_ROOT=/absolute/path/to/raw_data`。导出需要在安装 LeRobot 的训练环境执行；训练侧的后续步骤见[π0.5 训练说明](../training/README_PI05.md)。
