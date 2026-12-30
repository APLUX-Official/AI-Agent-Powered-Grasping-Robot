# IQ8 方案 B 视觉 QNN 常驻

## 已验收的开发基线

方案 B 从方案 A 提交 `9fbb46e0e8e3ea09909e2992521a34883280c87d` 快进开始。对比使用同一提交的视觉链路。原始发布基线为 `iq8-baseline-2026-12-03`，对应 `8dc129208dcca25e26d3ae0e40c046cafb15720c`。

视觉节点启动时加载 GroundingDINO、SAM ViT-B encoder 和 decoder。收到请求后，在同一进程中传递 RGB、DINO 六路输入、SAM 图像和 embedding。沿用检测阈值、框坐标和分数取整、SAM 插值与掩码阈值。原有 JPEG 诊断图继续输出到 `/tmp/grab_debug`。A 的点云、抓取规划、机械臂执行与夹爪流程沿用原实现。

## QIR 兼容性和原生构建

| IQ8 实测组合 | GroundingDINO | SAM encoder | SAM decoder |
| --- | --- | --- | --- |
| PPA 发布包 `ros-jazzy-qrb-inference-manager 1.1.1`，项目 QNN 2.48 或 QAIRT 2.49 | context 加载，`inference_execute` 报 `Input data type of model is not suppport!` | context 加载，`inference_execute` 同样拒绝原生类型 | `graphRetrieve` 收到带额外字符的图名，`Unable to retrieve graph handle for the graph` |
| Jazzy 源码 `000e897`，编译头文件 QAIRT 2.49，运行库 QNN 2.48 | `Unable to find a valid interface!` | 同左 | 同左 |
| Jazzy 源码 `000e897`，QAIRT 2.49 | context 加载，`Input tensor 5 data type is not supported!` | context 加载，输入须用模型原生 `UFIXED_POINT_16` | context 加载，两个输入须用模型原生 `FLOAT_16` |
| Jazzy 源码 `000e897` 应用 `qir-bool8.patch`，QAIRT 2.49，使用原生张量 | 六输入成功 | 成功 | 两输入成功 |

`qir-bool8.patch` 为 `text_self_attention_masks` 的 `BOOL_8` 增加字节类型映射。QIR 已能计算该类型的长度。SAM encoder 的图像与 embedding 使用该 context 的 scale 和 offset，decoder 按 `FLOAT_16` 接收 embedding 和框。DINO 输出和 SAM mask logits 先回到 float32，再走原后处理。B 使用 QAIRT `2.49.0-0ubuntu1~bpo24.04.2` 的 HTP 和 System 运行库。三个模型是原有 QNN 2.48 导出的 context。三个图各跑了三次独立探针，生产节点同时保留三个图。使用的 [Qualcomm Jazzy 源码版本](https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference/tree/000e8976779e4e1672885f0649c1792a36ed2037)。

在 IQ8 Ubuntu 24.04 ARM64 和 ROS 2 Jazzy 上，先恢复原发布包的模型、词表、相机 SDK 和当前设备对应的标定，并备齐工程现有 ROS、MoveIt 与 Python 依赖。QIR 依赖取自 Ubuntu on Qualcomm `qcom-ppa` 和 Ubuntu Noble。以下命令用于安装在独立验证机或已有维护窗口的设备上。本次测试在板端独立目录解包依赖和构建 QIR。

```bash
sudo apt install qairt-headers=2.49.0-0ubuntu1~bpo24.04.2 \
  qairt-libs=2.49.0-0ubuntu1~bpo24.04.2 \
  qairt-dsp-binaries=2.49.0-0ubuntu1~bpo24.04.2 \
  libtensorflow-lite-c-qcom1 libtensorflow-lite-qcom-dev \
  python3-dev pybind11-dev
```

从 B 工程根目录构建指定的 QIR 源码，再构建工程。QIR 安装前缀的 `lib` 应排在 PPA 发布包之前。让 HTP 使用同版本的 DSP 库。本次设备使用 QAIRT 包内的 QCS8300 CDSP 目录。

```bash
project_root="$PWD"
qir_workspace="$project_root/.qir-jazzy"
git clone https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference.git "$qir_workspace"
git -C "$qir_workspace" checkout 000e8976779e4e1672885f0649c1792a36ed2037
git -C "$qir_workspace" apply "$project_root/third_party/iq8_qnn/qir-bool8.patch"
source /opt/ros/jazzy/setup.bash
colcon --log-base "$qir_workspace/log" build \
  --base-paths "$qir_workspace/qrb_inference_manager" \
  --build-base "$qir_workspace/build" --install-base "$qir_workspace/install" \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source "$qir_workspace/install/setup.bash"
export ADSP_LIBRARY_PATH="/usr/share/qcom/qcs8300/Qualcomm/QCS8300-RIDE/dsp/cdsp;/usr/lib/rfsa/adsp;/dsp"
bash tools/build_workspace.sh
bash tools/start_grasp.sh start_arm:=false
```

## 同帧软件对比

在 IQ8 上采集五帧 Aurora RGB-D，保存服务响应原始 CDR。A 与 B 使用同一像素、深度、内参和现场 `active.yaml`，调用各自的视觉节点请求处理路径。下表时间为软件重放请求耗时，包含前后处理、点云和位姿计算。B 首次请求时间从模型已加载后起算，首次启动的视觉构造耗时为 2.069 s。A 的逐图推理时间取 QNN profiling 的 NetRun，B 按 C++ 推理调用计时，含张量拷贝。

| 次序 | 样本与请求 | 置信度 A / B | 掩码像素 A / B | 掩码 IoU | 预抓取 / 抓取位置差 mm | 推理 A / B ms | 请求 A / B s |
| --- | --- | --- | --- | ---: | --- | --- | --- |
| 1 首次 | Aurora 1 · bread | 0.7800 / 0.7823 | 3273 / 3279 | 0.9982 | 0.100 / 0.100 | 871 / 904 | 4.824 / 1.025 |
| 2 常驻 | Aurora 2 · bread | 0.7754 / 0.7756 | 3274 / 3280 | 0.9982 | 0.155 / 0.157 | 870 / 903 | 4.881 / 1.028 |
| 3 常驻 | Aurora 3 · bread | 0.7873 / 0.7856 | 3278 / 3282 | 0.9988 | 0.174 / 0.174 | 854 / 913 | 5.577 / 1.046 |
| 4 常驻 | Aurora 4 · bread | 0.7905 / 0.7883 | 3264 / 3264 | 1.0000 | 0 / 0 | 862 / 905 | 5.279 / 1.044 |
| 5 常驻 | Aurora 5 · bread | 0.7792 / 0.7763 | 3278 / 3276 | 0.9994 | 0.010 / 0.010 | 849 / 895 | 4.529 / 1.001 |
| 6 常驻 | Aurora 1 · zebra | 均未检出 | — | — | — | 609 / 634 | 2.809 / 0.660 |

五次成功的检测框逐次一致，预抓取和抓取姿态的四元数均一致。每次的完整框坐标、分数、掩码、位姿、耗时与失败状态保存在验证证据的 `baseline-a/` 和 `resident-b/`。首次 A 请求含探针输入输出的归档开销，模型图耗时按 QNN profiling 单独记录。

## 真机相机与 ROS 集成

独立工作区 `/home/arduino/openclaw-grap-jazzy-vision-resident` 在 IQ8 原生构建通过 10 个包。启动 `start_arm:=false start_camera_driver:=false`。A 的 Aurora930 驱动继续独占相机，验证脚本仅订阅并实时转发 A 域 175 的 Aurora 原始图像和内参到 B 域 176。B 的原生 `camera_node` 在自己的域中处理实时帧并提供 `/camera/capture_rgbd`，B 的视觉节点在该域运行。域中没有 `arm_node`，`/vision/grasp_target` 唯一订阅者为验收探针。

最终一轮收到 74 帧彩色图和 74 帧深度图，时间戳各自连续更新，观察到约 8.5 fps。五次 `/camera/capture_rgbd` 均成功，彩色与深度时间戳逐对相等。分辨率为 640×400，深度编码为 `16UC1`，非零深度中位数为 556–557 mm。

通过原 `tools/request_grasp.py` 发出请求。三次面包请求分别在 1.15、1.13、1.12 秒达到 `TARGET_READY`，每次在 `/vision/grasp_target` 发布一条 `base_link` 位姿。斑马请求产生未检出状态，发布位姿数为零。A 的相机与机械臂控制进程在检验后继续持有原设备。B 的三个 ROS 节点已正常退出，验证域已清空。

## A+B 机械臂实机抓取

2026-12-04 15:05（北京时间），按授权在 IQ8 上使用方案 B 代码提交 `f088bc36bb0a214118cec1b57fdf16a3d5eb8221` 完成一次面包抓取与释放。此提交包含 A 的运控修改。A 先通过 `/arm/return_home` 确认 HOME 停稳并退出，B 随后在隔离 ROS 域 176 使用原启动入口直接持有 Aurora USB 和 `/dev/ttyACM1`。原生 MoveIt 离线检查输出 44 项通过。

| 实机阶段 | 观测结果 |
| --- | --- |
| 真实 RGB-D 与常驻视觉 | 启动后连续返回三组 640×400 `16UC1` 帧。面包请求 1.04 s 发布 `base_link` 位姿，置信度 0.7781，掩码 3274 px |
| 预抓取 | 实测最大关节跟踪误差 0.056 rad |
| 下降 | 实测 TCP 最大直线偏差 4.15 mm |
| 夹持 | 三组开度均为 0.0239 rad，空夹判定上限 0.0020 rad |
| 抬升 | 实测 TCP 最大直线偏差 4.64 mm，RGB 画面确认面包离开台面 |
| 归位与释放 | 归位实测最大关节跟踪误差 0.030 rad。台面画面确认释放，`REQUEST_ACCEPTED` 到 `DONE` 为 37.23 s |
| 退场 | 再次调用 `/arm/return_home`，三组新鲜六轴反馈确认 HOME 停稳。六个进程正常退出，域 176 清空，USB 与串口均释放 |

释放时首个达到开度容差的夹爪日志为 0.751 rad、0.894 rad/s。退场停稳结果对应机械臂六轴反馈。

本次真机证据另存为 `hardware-ab-20261204-evidence.tar.gz`，包括抬升及释放画面、原始 ROS 消息、逐阶段日志、关节反馈和退场记录。

原始证据在本地发布目录 `iq8-grasp-releases/iq8-vision-resident-2026-12-04`，板端证据目录为 `/home/arduino/openclaw-grap-jazzy-vision-resident/validation-plan-b`。归档含 QIR 探针、逐次软件对比、原始 RGB-D 和掩码、最终 ROS 消息、原生构建与相机日志，以及早期失败和重试日志。
