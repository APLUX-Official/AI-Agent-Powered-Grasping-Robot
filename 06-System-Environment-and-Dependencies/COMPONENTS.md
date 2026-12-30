# 固定版本与来源

| 组件 | 固定版本或标识 | 来源 |
| --- | --- | --- |
| 厂商基础镜像 | Arduino VENTUNO Q Ubuntu Desktop 24.04 ARM64 | Canonical / Arduino |
| 工程源码 | `iq8/qir-sdk` · `ff36b81acbe8a2f54d2d8b8ac23c8b0a22e1cc33` | GitLab，远端和板端独立部署已核对 |
| ROS 2 Jazzy | `ros-jazzy-ros-base` `0.11.0-1noble.20261106.065144`；`ros-dev-tools` `1.0.3` | 板端 APT 索引，完整版本及架构见 `apt-lock.tsv` |
| MoveIt | `2.12.4` 系列，ROS 消息与各组件各自固定构建版本 | `apt-lock.tsv` |
| CPython | `3.12.3-1ubuntu0.18` 和 CPython 3.12 ARM64 wheels | `apt-lock.tsv`、`wheels.tsv` 和运控与视觉归档内的 `requirements.txt` |
| Python 主要版本 | NumPy `1.26.4`、SciPy `1.11.4`、Open3D `0.20.0`、Pillow `10.2.0` | 原生 ARM64 wheels |
| Aurora930 SDK | `1.1.19`，AArch64 动态库和开发头文件，USB `3251:1930` | 实板验收使用的厂商原生 SDK |
| Panthera-HT SDK | `hightorque_robot 1.0.0`，运行时报告 SDK `4.6.0`，共享库文件为 `libhightorque_robot.so.4.4.7`，含 LCM `1.5.1`、Serial/SerialPort 库 | 原厂 ARM64 wheel 与厂商 SDK 的 C++、Python 源码、头文件和许可证 |
| QIR | `000e8976779e4e1672885f0649c1792a36ed2037` + `qir-bool8.patch`，库 `1.1.1` | [Qualcomm QIR 源码](https://github.com/qualcomm-qrb-ros/qrb_ros_nn_inference/tree/000e8976779e4e1672885f0649c1792a36ed2037)，板端实测前缀 |
| ROS 视觉 QAIRT | `qairt-{headers,libs,dsp-binaries}` `2.49.0-0ubuntu1~bpo24.04.2`；TF Lite `2.16.1+deps4-0ubuntu2` | Ubuntu on Qualcomm QCOM PPA |
| GroundingDINO | QCS8550 FP16 QNN 2.48 context，640 输入及 BERT 词表 | 旧发布模型，和新部署模型逐文件核对 |
| SAM | ViT-B 640 encoder + decoder QNN context | 同上 |
| Node.js | `26.13.1` Linux ARM64 | OpenClaw 离线包包含原发行 tar.xz 和私有运行库 `libatomic1:arm64=14.2.0-4ubuntu2~24.04.1` |
| OpenClaw | `2026.11.3` 与 ARM64 npm 依赖 | `npm-versions.tsv` 列出锁定版本。安装时配置 IQ8 网口 IPv4 的 HTTP 入口，端口为 `18789`，并在板端生成登录令牌 |
| GenieX | `v0.11.0`、自带 QAIRT `2.50`、LlamaCPP `93cf736` | 归档随附 Ubuntu ARM64 的 `libatomic1=14.2.0-4ubuntu2~24.04.1` 和 `ocl-icd-libopencl1=2.3.2-1build1`，由 GenieX 单独加载 |
| Qwen | `qualcomm/Qwen3-4B-Instruct-2507`，QCS8275 `w4a16` 四片 context，模型元数据 QAIRT `2.50.0.260828221209` | 板端实测模型和 [Qualcomm v0.66.0 模型归档](https://qaihub-public-assets.s3.us-west-2.amazonaws.com/qai-hub-models/models/qwen3_4b_instruct_2507/releases/v0.66.0/qwen3_4b_instruct_2507-geniex_qairt-w4a16-qualcomm_qcs8275.zip) |
| OpenClaw 项目插件 | `iq8-vision` `1.0.13` | 从 OpenClaw 离线包安装，调用视觉脚本前加载 Jazzy 和项目工作区 |
| 课程 Skill | `grasp-object` | 源文件在 `iq8-media/grasp-object/SKILL.md`，用 `openclaw skills install` 安装 |

`apt-lock.tsv` 列出运控和视觉归档内的 796 个本地 `.deb`，逐个记录包名、完整版本、架构和来源。运行内核、固件、OpenSSH、核心系统工具和证书由厂商镜像提供。C/C++ 工具链使用的 `linux-libc-dev` 是用户态开发头文件。

安装器复用板上已安装的同版包和满足依赖的较新版 Ubuntu 库。部分开发包与运行库要求版本一致，例如 `libc6-dev` 与 `libc6`、`python3.12-dev` 与 Python 运行时，所以归档仍包含这些必需的配套版本。ROS、QAIRT 和 Qualcomm TF Lite 按归档版本使用。新镜像的预装库若与固定依赖冲突，APT 会报出具体包和版本。


Panthera 源码资料来自厂商 Panthera-HT_SDK.zip。交付包收录编译和运行所需的源码、头文件与 CPython 3.12 ARM64 wheel。Aurora 和 GenieX 的完整厂商实现源码尚未取得。Aurora 提供原生驱动编译所需的 SDK 头文件和动态库，GenieX 提供板端实测的原生发行运行树。

`stock-1078` 的源码以 `ff36b81` 为基线，包含 `ros-shutdown.patch` 中相机节点和流程汇总节点的 Jazzy 退出处理。运控与视觉包也包含 Panthera 串口配置更新，机械臂节点和只读反馈工具共用 `robot.serial_port`。标定网页的操作口令首次启动时生成，之后从当前 IQ8 账号的状态目录读取。

运控与视觉包包含 2026-12-09 的夹爪与六轴 HOME 归位修复，以及 2026-12-11 的启动归位修复：归位规划按各轴到初始位姿的距离选择路径，启动时的归位失败不再让机械臂节点停在“上一次轨迹执行中止”。

GenieX 完整包和运行时包的 `geniex.sh` 与 OpenClaw 包的 `iq8-vision` `1.0.12` 包含 2026-12-11 的首条相机请求修复：启动脚本让模型常驻并在启动后预热，插件的意图判断等待上限由 15 秒改为 60 秒。

OpenClaw 包的 `iq8-vision` `1.0.13` 和 `iq8-media/grasp-object/SKILL.md` 包含同日的直接取物请求修复：只点名一个目标的请求（如“给我取面包”）不再经过意图判断，直接提交视觉检测，Skill 中补充了同类说法的示例。

2026-12-24 的 J2 预抓取修复已纳入运控与视觉包。轨迹执行器按沿途重力方向调整补偿，新增电机滞后回归测试。预抓取跟踪误差上限仍为 0.08 rad，本版与参考工位一致，实测关节限位余量为 0.01 rad。近 HOME 恢复起点、轨迹补偿及夹爪近闭和开度变化判定共用这一数值。规划目标和轨迹仍须满足原有关节限位。包名保留原基线标识，版本核对请使用 `stock-1078/iq8-media-SHA256SUMS.txt`。
