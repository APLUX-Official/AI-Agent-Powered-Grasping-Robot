# IQ8 桌面抓取机器人｜QIR SDK 接入前后对比与实测收益

在 IQ8 上执行“帮我抓取桌上的面包”时，**视觉节点直接调用 QIR SDK 找出面包并分割轮廓，机械臂部分参考 QIR 官方示例组织规划与执行**。两项改造分别解决了视觉响应慢和运动前缺少完整路径检查的问题。

| 改造范围 | 接入前 | 接入后 | 已验证的收益 |
|---|---|---|---|
| 视觉感知，直接使用 QIR SDK | 每次请求启动推理程序，通过文件交换数据 | 视觉节点常驻三个模型上下文，通过内存交换数据 | 五组同帧测试的平均视觉请求耗时从 **5.018 秒降至 1.029 秒**，减少 **79.5%** |
| 机械臂规划，参考 QIR 官方示例 | 求解目标关节角，分段下发动作 | MoveIt 2 规划并预检四段路径，Panthera SDK 执行 | 运动前可发现不可达、越限及碰撞问题，夹爪闭合前再检查抬升和归位路径 |

测试平台为 IQ8 原生 Ubuntu 24.04 ARM64、ROS 2 Jazzy。下文数据来自 2026 年 12 月的项目验收记录。

## 1. 直接使用 QIR SDK 的视觉感知

### 一次视觉请求如何完成

接入前后都使用同一套 GroundingDINO 和 SAM ViT-B 模型，也都通过 Qualcomm HTP 进行硬件加速。主要变化发生在**模型何时加载、怎样调用，以及中间结果如何传递**。

| 环节 | 接入前使用 QNN 命令行工具 | 接入后使用 QIR 推理管理器 |
|---|---|---|
| 初始化 | 每次请求由 Python 脚本启动 `qnn-net-run`，分别加载三个计算图 | 视觉节点启动时创建三个 `QrbInferenceManager` 实例，后续请求复用 |
| GroundingDINO 目标检测 | 保存 RGB 图像和输入文件，运行检测脚本，再读取 JSON 结果 | 将图像和目标词 `bread` 处理成六路输入，按模型顺序拼接，直接读取检测框和置信度 |
| SAM Encoder 特征提取 | 将图像特征写入中间文件，供解码器读取 | 在内存中取得图像特征，并按模型量化参数转换 |
| SAM Decoder 实例分割 | 从文件读取特征和提示框，运行解码程序并读取结果 | 将图像特征与检测框作为两路输入，直接得到面包的像素级掩码 |
| 抓取位姿计算 | 项目代码结合掩码、深度图和标定结果计算位姿 | 沿用同一处理流程，通过 `/vision/grasp_target` 发布 `base_link` 坐标系下的位姿 |

例如，检测框内通常还包含一部分桌面。SAM 提供的掩码标出哪些像素属于面包，项目的点云模块据此筛选深度数据，再计算机械臂的抓取位置。**QIR 负责三个计算图的推理，点云重建和位姿计算由项目代码完成。**

### QIR 接口与模型适配

[视觉节点](../../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/src/openclaw_grasp_vision/openclaw_grasp_vision/vision_node.py)启动时创建 [QnnSegmentation](../../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/src/openclaw_grasp_vision/openclaw_grasp_vision/qnn_segmentation.py)。项目通过 [C++ 绑定](../../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/src/openclaw_grasp_qnn/src/qnn_binding.cpp) 将 QIR 的 `QrbInferenceManager` 封装为 Python 可调用的 `Model`，使用 `libQnnHtp.so` 后端执行推理。

| 适配位置 | 具体改动 | 解决的问题 |
|---|---|---|
| QIR 源码 | 应用 [BOOL_8 补丁](../../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/third_party/iq8_qnn/qir-bool8.patch)，补齐单字节布尔类型映射 | GroundingDINO 的文本自注意力掩码可正常输入，避免模型加载成功后首次推理失败 |
| 项目视觉代码 | 按模型规定顺序打包六路输入，为 SAM 编码器实现 UINT16 量化和反量化，为解码器准备 FP16 特征和检测框 | 原有模型可在常驻模式下串联运行 |
| 原生部署环境 | 固定 [QIR Jazzy 源码版本](https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference/tree/000e8976779e4e1672885f0649c1792a36ed2037)并配合 QAIRT 2.49，纳入离线安装包 | 复用原有 QNN 2.48 导出的模型，解决验收时遇到的计算图加载和运行库兼容问题 |

中间数据在视觉进程内传递，Python 与 C++ 之间仍有内存复制，未使用 DMA-BUF 零拷贝。检测图和分割图继续保存到 `/tmp/grab_debug`，供调试和教学查看。

## 2. 视觉请求平均节省约 4 秒

为单独衡量视觉改造的收益，测试固定了机械臂方案、相机内参和现场标定。两个版本分别在 IQ8 上处理相同的五组 Aurora RGB-D 采集数据，目标均为面包。

| 同帧样本 | 接入前请求耗时 | 接入后请求耗时 | 掩码重合度 IoU | 两版抓取位置差 |
|---|---:|---:|---:|---:|
| 1 | 4.824 秒 | 1.025 秒 | 0.9982 | 0.100 mm |
| 2 | 4.881 秒 | 1.028 秒 | 0.9982 | 0.157 mm |
| 3 | 5.577 秒 | 1.046 秒 | 0.9988 | 0.174 mm |
| 4 | 5.279 秒 | 1.044 秒 | 1.0000 | 0.000 mm |
| 5 | 4.529 秒 | 1.001 秒 | 0.9994 | 0.010 mm |
| **平均耗时** | **5.018 秒** | **1.029 秒** | — | — |

**响应时间。** 视觉请求覆盖前后处理、模型推理、点云和位姿计算。接入前平均耗时约为接入后的 **4.88 倍**。新版将约 2.069 秒的视觉节点初始化开销移到启动阶段，表中首次请求从模型加载完成后计时。旧版首次请求包含测试数据归档开销。

**模型计算。** 两版记录的模型推理时间都在约 0.9 秒量级。旧版使用 QNN 性能分析数据，新版记录含张量复制的 C++ 调用时间。计时方式不同，数据支持的结论是常驻模型和减少文件交接缩短了视觉请求时间，不能据此推算 NPU 算力或整机抓取速度提升了 4.88 倍。

**输出一致性。** 五组检测框和抓取姿态均一致，掩码重合度最低为 0.9982，抓取位置最大差异为 0.174 mm。另用同一画面查找不存在的斑马，两版均未检出，耗时从 2.809 秒降至 0.660 秒。位置差反映两版算法结果的一致性，不能用作机械臂的绝对定位精度。

详细数据见[常驻视觉验证记录](../../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/docs/vision-resident-validation.md)。

## 3. 参考 QIR 官方示例的机械臂运动规划

项目参考 [QIR Jazzy 抓放示例](https://github.com/qualcomm-qrb-ros/qrb_ros_samples/tree/5c149df94d142ad7c6428a95a72aebb6b984c6d0/robotics/simulation_sample_pick_and_place)中规划与执行的分工。实际规划由 [MoveIt 2 规划节点](../../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/src/openclaw_grasp_motion/src/trajectory_planner.cpp)完成，[机械臂节点](../../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/src/openclaw_grasp_arm/openclaw_grasp_arm/arm_node.py)通过 Panthera SDK 控制硬件。此路径没有调用 QIR 推理管理器或 QIR 机械臂驱动。

| 环节 | 改造前 | 改造后及实际收益 |
|---|---|---|
| 预抓取与归位 | 通过 Pinocchio 和 SciPy 求解目标关节角，分段控制 | MoveIt 2 与 OMPL 规划关节路径，检查沿途关节限位、自碰撞和桌面碰撞 |
| 下降与抬升 | 以目标点为主控制运动 | 使用笛卡尔插值生成直线路径，规划和执行阶段均检查末端偏差 |
| 闭爪前检查 | 分阶段处理后续动作 | 抓取前预检预抓取、下降、抬升、归位四段路径，闭爪前再根据实测位置检查能否抬升和归位 |
| 轨迹执行 | Panthera SDK 执行运动指令 | 对轨迹进行时间参数化，由 Panthera SDK 执行，并依据六轴反馈检查跟踪误差和停稳状态 |

例如，机械臂即使能到达面包上方，也可能在抬升或归位时遇到关节限位。新版可以在闭爪前发现这类问题。碰撞检查覆盖已建模的臂体、固定夹爪和桌面，活动夹指、夹持物及其他现场障碍物尚未单独建模。验证范围见[机械臂轨迹验证记录](../../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/docs/arm-trajectory-validation.md)。

## 4. 联合真机验收

2026 年 12 月 4 日，IQ8 使用真实 Aurora930 相机和 Panthera 机械臂完成了一次面包抓取、抬升、归位与释放。

| 观测阶段 | 实测结果 |
|---|---|
| 相机与视觉 | 连续获得三组新鲜 RGB-D 帧，面包请求在 **1.04 秒**内发布抓取位姿 |
| 轨迹执行 | 下降、抬升时末端相对目标直线的最大偏差分别为 4.15 mm、4.64 mm |
| 完整任务 | 从 `REQUEST_ACCEPTED` 到 `DONE` 共 **37.23 秒**，现场画面确认面包抬离桌面并释放 |

这次验收验证了从相机到机械臂的完整流程。完整任务时间还包含机械臂运动、夹持和释放，缺少同条件下的旧版整机耗时对照。OpenClaw 任务调度、GenieX/Qwen 语言推理、相机采集和 Panthera 电机控制均由各自组件负责。

**版本追溯**　原始基线为 `8dc1292`，机械臂改造验收版本为 `9fbb46e`，视觉改造版本为 `f088bc3`，联合验收记录为 `ff36b81`。第 2 节对比的是 `9fbb46e` 与 `f088bc3`，两者使用相同的机械臂方案。
