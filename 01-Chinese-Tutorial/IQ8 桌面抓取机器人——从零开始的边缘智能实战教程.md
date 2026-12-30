# IQ8 桌面抓取机器人实战教程

本教程以“请帮我取面包”为例，介绍如何在 IQ8 上运行本地模型，用相机找到面包，再让机械臂把它夹起来。读者需要熟悉 Linux 命令行和 Python。

首次搭建工位时，读到 4.4.3 后先按第五部分完成手眼标定，再回到 4.4.4 验证抓取位姿。如果软件已装好、标定仍有效，可以从 4.4.4 开始，接着做第六部分的抓取实验。

重启 IQ8 后，可直接复制当前小节的命令加载环境。常用服务的启动命令见附录 A。

# 第一部分　设备与安全

## 1.1　系统组成

收到网页上的取物请求后，OpenClaw 调用 Qwen 判断意图。插件把目标词 `bread` 发给视觉节点。视觉节点从彩色图中找出面包，再用配对的深度图算出夹爪要到达的位置和朝向，合称“抓取位姿”。这一对图像就是 RGB-D 图像。机械臂节点收到目标后，先请求规划路径，规划成功才开始运动。

![图 1-1　IQ8 桌面抓取系统的组成与数据流](assets/figures/fig-1-1-system-dataflow.png)

本教程使用的开发板是 Arduino VENTUNO Q（Dragonwing IQ-8275，QCS8275-AA），下文简称 IQ8。板上运行 Ubuntu 24.04 ARM64 和 ROS 2 Jazzy。刷机前请核对板名，避免误用 UNO Q 的镜像。

## 1.2　工位与接线

固定 Panthera-HT 六轴机械臂的底座和 Aurora 相机，让相机能拍到整个抓取区。装好夹爪，备好标定探针、Livelybot 通信板和独立电源。

电机反馈中，前 6 个角度对应机械臂关节，第 7 个对应夹爪。夹爪最大开度为 82 mm。机械臂标称的 3.5 kg 是最大静态负载，运动时的允许负载需另行评估。

> **接线前断电。** 机械臂的 CAN 线接 Livelybot 通信板的 CAN1，勿接 IQ8 板载 CAN-FD 端子。机械臂的 24 V/15 A 动力电源只能接机械臂。

相机和通信板各接 IQ8 的一个 USB 口，相机要用 USB 3.0。把电脑和 IQ8 接入同一局域网，另备一根 USB-C 数据线。图 1-2 标出了各设备的接线位置，图 1-3 是装好后的工位。

![图 1-2　IQ8、相机与 Panthera-HT 的供电和数据连接](assets/figures/fig-1-2-hardware-topology.png)

![图 1-3　课程使用的 Panthera-HT 机械臂、夹爪、Aurora 相机与桌面工位](assets/images/ph-01-workstation.jpeg)

## 1.3　终端分工

除非注明在电脑上操作，文中的命令都以 `arduino` 用户在 IQ8 上执行。网页在电脑浏览器中打开。

A、B、C、D 是登录同一块 IQ8 的 Bash 窗口。A 运行 GenieX，D 运行 Gateway，B 运行相机、标定或抓取服务（三选一）。服务运行期间保留相应窗口。

用终端 C 查看状态和发送请求。需要同时监听和发送时，开 C1、C2 等多个窗口，各自加载环境。

## 1.4　实机安全

上电、安装探针、托住机械臂采点、启动带臂模式和归位都须由授权人员操作或在场指导。先检查底座是否牢固、急停是否可用，移开可能挡住机械臂的线缆和杂物，让人员退出运动范围。

启动带臂模式时，夹爪会先打开，机械臂随即回到初始姿态（HOME）。抓取前一定要取下标定探针。

机械臂运动时，不要把手伸进工作区。发现异常立即停止发送请求，通知现场人员，按 6.8 处理。直接退出程序或断电可能使机械臂下坠。调整夹爪或取出卡住的物品前，先确认机械臂和夹爪不会意外动作。

# 第二部分　连接 IQ8 与部署 Qwen

首次连接前，请在电脑上装好 `adb`、`ssh` 和 `scp`。如果 IQ8 已经装好 GenieX，重启后可以跳到 2.3，直接启动服务。

## 2.1　上电与登录

先断电，再按图 2-1 接线。IQ8 可用 USB-C PD（9～20 V）或 VIN（7～24 V）供电。只能输出 5 V 的 USB-C 电源无法启动板卡。重负载时建议用 60 W 及以上的电源。

![图 2-1　IQ8 宿主机的供电、网络与 USB 接口位置](assets/images/ph-02-iq8-ports.jpg)

接好 USB-C 数据线和网线，给 IQ8 上电。在电脑上运行以下三条命令，依次查看设备状态、IP 地址和账号密码状态。

```text
adb devices -l
adb shell ip -br -4 addr
adb shell passwd -S arduino
```

第一条命令应显示 `device`。若显示 `unauthorized`，在 IQ8 上确认授权。若列表为空，检查数据线、驱动和 USB 模式。

记下第二条命令显示的局域网 IPv4 地址，用它替换下文的示例地址 `192.168.128.203`。

第三条命令中，`P` 表示已设置密码，`NP` 表示尚未设置。在电脑运行 `adb shell` 进入 IQ8。若刚才显示 `NP`，先运行 `passwd` 设置密码。

接着生成缺失的 SSH 主机密钥，检查 SSH 服务是否在监听。

```bash
sudo ssh-keygen -A
systemctl is-active ssh.socket
```

仅当 `ssh.socket` 返回 `failed` 时，清除失败状态并启动服务。

```bash
sudo systemctl reset-failed ssh.service ssh.socket
sudo systemctl start ssh.socket
sudo systemctl daemon-reload
```

在 IQ8 上读取 ED25519 指纹，记下以 `SHA256:` 开头的内容。执行 `exit` 回到电脑终端后，再用 SSH 登录。

```bash
ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub
exit
```

```text
ssh arduino@192.168.128.203
```

首次登录时，先核对 SSH 显示的指纹和通过 USB 读到的指纹。一致后再输入 `yes` 和密码。

如果看到 `REMOTE HOST IDENTIFICATION HAS CHANGED`，先在电脑上用 `adb shell ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub` 复核。只有确认换过板卡或刷过系统，且两处指纹一致，才用以下命令删除旧记录并重新连接。

```text
ssh-keygen -R 192.168.128.203
ssh arduino@192.168.128.203
```

连接超时先查网线和 IP。连接被拒时用 `adb shell systemctl status ssh.socket` 查监听状态，用 `adb shell journalctl -b -u ssh.service -n 20 --no-pager` 查日志。

### 可选的登录方式

如果想用公钥登录，先在电脑上找到 `~/.ssh/id_ed25519.pub`。没有密钥时，可用 `ssh-keygen -t ed25519` 生成。私钥只留在电脑上。

用密码登录 IQ8，执行下面的命令打开公钥文件。把电脑上的公钥整行粘贴进去，保存后重新连接。

```bash
mkdir -p ~/.ssh
chmod 700 ~/.ssh
nano ~/.ssh/authorized_keys
```

也可以把 HDMI 显示器和 USB 键鼠接到 IQ8，直接使用本地桌面。若要通过 VNC 访问桌面，需要先让 IQ8 联网，安装以下软件并设置 8 个字符的密码。

```bash
sudo apt install --no-install-recommends x11vnc xvfb xfce4 xfce4-terminal
x11vnc -storepasswd
```

用下面的命令在 IQ8 上启动独立桌面，再用电脑上的 VNC 客户端连接 IQ8 的 `5901` 端口。用完后，在 IQ8 上执行 `sudo systemctl stop iq8-vnc`。

```bash
sudo systemd-run --unit=iq8-vnc --collect --uid=arduino --setenv=HOME=/home/arduino \
  xvfb-run -a -s '-screen 0 1440x900x24' dbus-run-session -- bash -c '
    startxfce4 &
    exec x11vnc -rfbport 5901 -rfbauth "$HOME/.vnc/passwd" -forever -shared -no6
  '
```

## 2.2　传输离线包

在 IQ8 终端 C 检查系统和用户组。

```bash
grep '^VERSION_ID=' /etc/os-release
dpkg --print-architecture
id -nG
```

系统版本应为 `24.04`，架构应为 `arm64`。检查用户组列表中是否有 `video`、`dialout` 和 `fastrpc`。如果缺少其中任何一组，执行下面的命令，再退出并重新登录。

```bash
sudo usermod -aG video,dialout,fastrpc "$USER"
```

在电脑上打开 `05-Source-Code-and-Offline-Package/stock-1078/`，将 [iq8-media.zip](../05-Source-Code-and-Offline-Package/stock-1078/iq8-media.zip) 解压到当前目录。确认安装脚本直接位于 `stock-1078/iq8-media/`，保留里面的 `.tar.gz` 压缩包。在 `stock-1078/` 下执行传输命令。下面两条命令任选一条，第一条通过 SSH 传输，第二条通过 USB 传输。

```text
scp -r iq8-media arduino@192.168.128.203:/home/arduino/
adb push iq8-media /home/arduino/
```

回到 IQ8 的终端 C，确认 `iq8-media/` 下能直接看到脚本和压缩包，没有多套一层目录。检查主目录和 `/var/tmp` 所在分区的可用空间，建议至少预留 18 GiB。

```bash
ls -lh /home/arduino/iq8-media
df -h ~ /var/tmp
```

## 2.3　安装与启动 GenieX

随附的完整包已经包含 Qwen。首次安装时，在终端 A 执行下面的命令。

```bash
cd /home/arduino/iq8-media
bash install-iq8-geniex.sh geniex-ff36b81-arm64-stock-1078.tar.gz
```

如果模型是[单独下载的 Qwen3-4B-Instruct-2507 v0.66.0（QCS8275，w4a16）][qwen-archive]，请跳过上面的完整包安装命令。解压后，把直接包含 `part1_of_4.bin` 和 `tokenizer.json` 的目录改名为 `qwen-model`，放入 `iq8-media/`，再按下面的方式安装。

[qwen-archive]: https://qaihub-public-assets.s3.us-west-2.amazonaws.com/qai-hub-models/models/qwen3_4b_instruct_2507/releases/v0.66.0/qwen3_4b_instruct_2507-geniex_qairt-w4a16-qualcomm_qcs8275.zip

```bash
cd /home/arduino/iq8-media
bash install-iq8-geniex.sh geniex-runtime-ff36b81-arm64-stock-1078.tar.gz \
  ~/iq8-geniex /home/arduino/iq8-media/qwen-model
```

看到 `Installed GenieX and Qwen` 后，在终端 A 启动服务。重启后只需执行这条命令。

```bash
bash ~/iq8-geniex/geniex.sh
```

保留终端 A，等它显示 `Model ready`。参考工位首次加载模型约需 21～40 秒。模型空闲后默认保留 86400 秒，可通过 `GENIEX_KEEPALIVE` 调整。

另开终端 C，给模型发一条请求，要求它只回复 READY。

```bash
curl -sS --fail-with-body http://127.0.0.1:18181/v1/chat/completions \
  -H 'Content-Type: application/json' \
  -d '{"model":"qualcomm/Qwen3-4B-Instruct-2507",
       "messages":[{"role":"user","content":"Reply with exactly READY"}],
       "temperature":0,"max_tokens":16}'
```

在返回的 JSON 中找到 `content`，它的值应为 `READY`。请求中的模型名不要加 `:w4a16`。保留电脑与 IQ8 的局域网连接，断开外网再测一次。

如果返回 HTTP 500，保存响应和终端 A 的日志，确认只有一个服务实例占用 `18181` 端口。若日志提示缺少运行库，检查下面两个链接是否指向同目录中的库文件。

```bash
ls -l ~/iq8-geniex/runtime/usr/lib/aarch64-linux-gnu/lib{atomic,OpenCL}.so.1
```

图 2-2 展示了刚才那条请求在 IQ8 上的处理过程。GenieX 通过 QAIRT 和 QNN 在 Hexagon NPU 上运行 Qwen。量化格式 w4a16 表示权重为 4 位、激活值为 16 位。

*第三至第五部分不需要启动 GenieX。*

![图 2-2　Qwen 本地推理服务的部署与调用路径](assets/figures/fig-2-2-qwen-inference-path.png)

# 第三部分　构建 ROS 2 工作区

## 3.1　原生安装

驱动、SDK、推理程序、ROS 2 节点和课程服务都必须直接运行在 IQ8 的 Ubuntu 24.04 ARM64 系统上，使用 ROS 2 Jazzy。禁止使用 Docker、Podman 等容器。如果厂商只提供 x86 或 Humble 的二进制包，需要取得源码并移植到本机环境，不能用跨发行版通信代替移植。

使用有 `sudo` 权限的普通账号。首次安装前确认 `~/iq8-openclaw-dev` 尚不存在。

```bash
cd /home/arduino/iq8-media
bash install-iq8-motion-vision.sh motion-vision-ff36b81-arm64-noble.tar.gz
```

安装脚本会从离线包中安装依赖、Panthera SDK 源码、打过补丁的 QIR 和相机设备规则，同时创建 Python 3.12 虚拟环境 `.venv`。

如果出现 `No downgrade will be performed`，请把冲突的软件包名、版本号和日志交给维护人员核对，不要强制降级。

## 3.2　构建与链接检查

安装完成后重新登录 IQ8，打开终端 B。下面的命令先加载 Jazzy、虚拟环境和 QIR 路径，再编译工作区。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
colcon build --symlink-install --cmake-args \
  -DPython3_EXECUTABLE="$PWD/.venv/bin/python3"
```

构建成功时，末尾会显示 `Summary: 10 packages finished`。如果构建失败，从日志中的第一条错误查起。构建成功后，用下面的命令检查 QNN 扩展实际加载了哪个推理库。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
ldd "$(find install/openclaw_grasp_qnn -name '_openclaw_qnn*.so' -print -quit)" \
  | grep libqrb_inference_manager
```

`libqrb_inference_manager.so.0` 应指向 `~/iq8-openclaw-dev/.iq8-runtime/qir-install/lib/`。否则检查 `offline/env.bash`、完整的 `ldd` 输出和 `CMakeCache.txt` 中的 QIR 路径。

图 3-1 中，`request_grasp.py` 把目标词发布到 `/grasp/request`，通过 `/vision/status` 等待受理消息 `REQUEST_ACCEPTED`。ROS 2 把这种发布和订阅消息的通道称为“话题”。

取图则用“服务”。视觉节点调用 `/camera/capture_rgbd`，等相机返回一对图像。算出位姿后，视觉节点直接把目标发布到 `/vision/grasp_target`。协调节点只汇总状态。

![图 3-1　ROS 2 抓取工作区的节点、话题与服务关系](assets/figures/fig-3-1-ros2-graph.png)

## 3.3　相机自检

工作区已经构建好的设备可以从这里开始。用 USB 3.0 连接 Aurora，取下镜头保护膜，确认没有其他程序占用相机。然后在终端 B 启动相机服务，保留这个窗口。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_rgbd.sh
```

在终端 C 检查 Python 路径和采图依赖，再查看图像话题和帧率。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source tools/ros_environment.sh
openclaw_source_ros_environment "$PWD"
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
which python3
python3 -c 'import rclpy, cv2, cv_bridge, message_filters, numpy
print("capture dependencies ok")'
ros2 topic list | grep -E '^/(aurora|camera)'
ros2 topic hz /aurora/rgb/image_raw --window 30
```

`which python3` 应指向工作区的 `.venv/bin/python3`，模块检查应输出 `capture dependencies ok`。在话题列表中找到彩色图、深度图和相机内参，等彩色帧率持续更新后，在终端 C 按 `Ctrl+C` 停止统计。

接着做 4.1 时，让终端 B 继续运行。如果到这里结束，在终端 B 按 `Ctrl+C` 关闭相机服务。

# 第四部分　视觉定位

本部分使用真实的 Aurora 相机，不启动机械臂。采图和取帧无需标定，也不用启动 GenieX 或 OpenClaw。到 4.4.4 验证抓取位姿时才需要标定文件。

新开终端 C 时，先用 `offline/env.bash` 设置虚拟环境和运行库，再加载 ROS 2 和工作区。B、C 都用域号 74，发现范围都设为本机。后文的 `source ./setup.bash` 与下面第 3、4 行作用相同。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source tools/ros_environment.sh
openclaw_source_ros_environment "$PWD"
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## 4.1　采集与验证 RGB-D

只连接一台 Aurora。如果 3.3 中的相机服务仍在运行，跳过下面的启动命令。否则，在终端 B 启动服务。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_rgbd.sh
```

把面包放在画面中央，让四周露出一圈桌面。下面的命令在终端 C 中运行，先检查 Python 是否来自 `.venv`、依赖是否齐全，再连续采集 10 秒。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source tools/ros_environment.sh
openclaw_source_ros_environment "$PWD"
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
which python3
python3 -c 'import rclpy, cv2, cv_bridge, message_filters, numpy
print("capture dependencies ok")'
python3 tools/capture_rgbd.py /tmp/iq8-course-rgbd --seconds 10
ls -lh /tmp/iq8-course-rgbd
```

打开 `capture.json`，检查配对帧数和帧率是否满足 `paired_frames ≥ 2`、`paired_fps > 0`。同一对图像的 `color_stamp_ns` 和 `depth_stamp_ns` 应相等且都不为零。再采一次，确认时间戳有更新。

`rgb.png` 是彩色图，`depth.png` 以 16 位整数保存毫米深度，直接打开可能全黑。确认深度图有非零像素，分辨率与彩色图和内参记录一致。用下面的命令生成伪彩图 `depth_view.png`，像图 4-1、图 4-2 那样对照物体轮廓。测量深度时仍要读原图。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 - <<'PY'
import cv2, numpy as np
depth = cv2.imread('/tmp/iq8-course-rgbd/depth.png', cv2.IMREAD_UNCHANGED)
valid = depth > 0
lo, hi = np.percentile(depth[valid], [2, 98])
view = np.zeros(depth.shape, dtype=np.uint8)
view[valid] = np.clip((depth[valid] - lo) / max(hi - lo, 1) * 255, 0, 255)
cv2.imwrite('/tmp/iq8-course-rgbd/depth_view.png',
            cv2.applyColorMap(view, cv2.COLORMAP_JET))
print('depth dtype:', depth.dtype, 'valid:', valid.mean(),
      'range(mm):', int(depth[valid].min()), int(depth[valid].max()))
PY
```

| 图 4-1　彩色图 | 图 4-2　深度伪彩图 |
| --- | --- |
| ![图 4-1　同一组 RGB-D 帧的彩色图](assets/images/ph-03-rgb.png) | ![图 4-2　同一组 RGB-D 帧的深度伪彩图](assets/images/ph-03-depth.png) |

驱动 `aurora_node` 使用 640×400 模式，向相机请求 12 fps，深度范围为 150～4000 mm。驱动要求同一对图像的硬件时间戳完全相同。如果超过 2 秒仍收不到完整的一对图像，驱动就会报错。

`camera_node` 收到图像后，按 50 ms 的时间窗口配对，另行缓存相机内参。调用取帧服务时，最近一对图像必须是在过去 1 秒内收到的，内参中的两个焦距 `fx` 和 `fy` 也都要大于零。

让终端 B 继续运行。在终端 C 执行下面整段命令，再把最后两行组成的取帧命令重复两次。两次调用之间稍等片刻，让相机有时间采集新帧。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 service call /camera/capture_rgbd \
  openclaw_grasp_interfaces/srv/CaptureRgbd '{}'
```

三次都应返回 `success=True`，每对图像的时间戳应相同，三次的 `captured_at` 应依次增大。如果结果不符，查看 `/camera/status` 和终端 B 的第一条报错，检查 USB 连接及相机占用情况。结束后在终端 B 按 `Ctrl+C` 释放相机。

## 4.2　从像素反投影到相机坐标

在彩色图上选中面包上的一个像素，记下它的列号 u 和行号 v。要算出这一点相对相机的位置，还需要深度和相机内参。深度为零的像素应跳过。

把 `capture.json` 中的 `camera_info.k` 按行排成 3×3 矩阵 K。焦距 `fx`、`fy` 对应 K[0,0]、K[1,1]，主点坐标 `cx`、`cy` 对应 K[0,2]、K[1,2]。代入下式即可得到以米为单位的三维坐标。

```text
Z = depth_mm / 1000
X = (u - cx) × Z / fx
Y = (v - cy) × Z / fy
```

从相机看出去，X 轴向右，Y 轴向下，Z 轴向前。假设这个像素的深度为 552 mm，沿光轴方向的坐标就是 `Z = 0.552 m`。如果要算它到相机光心的直线距离，还要把 X、Y 算进去，即 `√(X² + Y² + Z²)`。

## 4.3　检测与分割

![图 4-3　视觉节点内的检测、分割、反投影与抓取规划流程](assets/figures/fig-4-2-vision-pipeline.png)

要算出面包的位置，先得知道哪些像素属于面包。GroundingDINO 根据提示词 `bread .` 生成 900 个候选框。视觉节点筛选、排序后取第一个框，要求检测分数至少为 0.50。

框里往往还包括一部分桌面。为分出面包的轮廓，SAM ViT-B 根据图像和检测框输出一张 160×160 的分数图。程序将它放大、去掉填充，恢复到原图尺寸，再把分数大于零的像素标为目标。这些像素组成的区域称为掩码。掩码不足 100 个像素时，程序停止处理本次请求。

`qnn_segmentation.py` 会复用检测、编码和解码三个 QNN 模型。如果首次推理报 `Input tensor 5 data type is not supported!`，检查 `qir-bool8.patch`、QIR 链接和模型版本。参考工位使用 QAIRT `2.49.0-0ubuntu1~bpo24.04.2` 和打过补丁的 QIR `000e897`。

## 4.4　计算与验证抓取位姿

### 4.4.1　转换点云

将掩码内深度有效的像素逐个反投影，就得到描述面包表面的点云。点数达到 22 时，程序用 Open3D 统计滤波去除离群点（`nb_neighbors=20`、`std_ratio=2.0`）。

这些点以相机为参照。要换算到机械臂基座坐标系 `base_link`，用 `P_base = R · P_camera + t`。旋转矩阵 R 和平移向量 t 由第五部分的手眼标定确定。

标定文件 `active.yaml` 的 `camera_to_robot` 有 6 个值。前三个是平移量（米），后三个是 xyz 欧拉角（弧度）。这 6 个值不能都接近零。

转换后，程序只保留桌面以上的点，即 `z > table_height_robot`。这里的桌面高度以米为单位，必须是有限值。

### 4.4.2　确定位置和朝向

先确定夹爪在哪里合拢。程序分别取剩余点 X、Y 坐标的中位数，作为抓取中心的水平坐标。高度则只看物体中部，取 X 坐标在第 25 到第 75 百分位之间的点，至少要有 20 个。把这些点的 Z 坐标从低到高排列，取第 75 百分位作为闭爪高度。

夹爪先到物体上方的预抓取点，再下降到抓取点。预抓取点比物体最高点高 0.10 m，其中余量为 0.02 m，接近距离为 0.08 m。因此，实际下降距离还要加上物体最高点与闭爪位置之间的高度差。

两个点的水平位置和夹爪姿态相同。调整 `grasp_offset` 会同时移动这两个点。

夹爪的倾斜角度和下降方向要分开看。末端 X 轴是夹爪的接近方向，Y 轴是两指闭合的方向。接近角设为 75° 时，夹爪相对竖直方向倾斜 15°，但下降时仍沿基座 Z 轴竖直运动。俯抓时，夹爪朝向不随点云主轴转动。

### 4.4.3　读取抓取目标

视觉节点 `vision_node` 通过话题 `/vision/grasp_target` 发布 `GraspTarget` 消息。其中 `grasp_pose` 是抓取位姿，`pre_grasp_pose` 是预抓取位姿。位置以米表示，朝向用四元数 `(x, y, z, w)` 表示。消息沿用相机帧的时间戳，`confidence` 是检测分数。

收到这条消息，说明视觉节点已经算出目标。机械臂能否按这个姿态抓取，还要由规划器检查目标是否可达、关节是否超限、路径有无碰撞。

### 4.4.4　无臂视觉测试

这一步要用当前工位的标定文件 `src/openclaw_grasp_calibration/calibration_data/active.yaml`。如果还没有有效文件，先按第五部分完成标定，再回来做实验。不要创建空文件或照抄其他工位的外参。

先关闭其他占用相机的服务，再在终端 B 启动无臂模式。这次实验要同时看状态、接收目标和发送请求，请另开三个终端，分别记作 C1、C2、C3。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=false
```

在 C1 查看节点列表，然后监听视觉状态。列表中应有 `aurora_node`、`camera_node`、`vision_node` 和 `grasp_coordinator_node`。如果看到 `arm_node` 或 `trajectory_planner`，先停止测试，查明原因后再继续。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
ros2 topic echo /vision/status
```

在 C2 订阅抓取目标。视觉节点只在算出目标时发布消息，所以要先订阅，再发送请求。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /vision/grasp_target --once
```

确认两个监听窗口就绪后，在终端 C3 发一次请求。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/request_grasp.py --target bread --timeout 10
```

C3 显示请求已被受理时，视觉节点可能还在处理图像。`--timeout 10` 只限制等待节点就绪和确认受理的时间。请继续看 C1，等它显示 `TARGET_READY` 或 `ERROR` 再发下一条请求。下面是一次成功的输出。

```text
REQUEST_ACCEPTED: bread
DETECTING: bread
TARGET_READY: bread，视觉耗时 1.21 s
```

在 `/tmp/grab_debug/` 找到本次请求的 `dino_*.jpg` 和 `sam_*.jpg`。先看绿框是否选中了面包，再看红色掩码有没有把桌面或旁边的物体也圈进去。

| 图 4-4　检测框 | 图 4-5　分割掩码 |
| --- | --- |
| ![图 4-4　同一次视觉请求的检测结果](assets/images/ph-04-vision-debug-dino.jpg) | ![图 4-5　同一次视觉请求的分割掩码](assets/images/ph-04-vision-debug-sam.jpg) |

回到 C2，检查消息中的 `header.frame_id=base_link`、`target_name=bread` 和 `suggested_gripper_position=0.0`，再核对 `confidence`。两组位置坐标都以米为单位，姿态四元数应相同，预抓取点应在抓取点正上方。如果抓取点低于桌面，或水平位置明显偏离面包，先检查标定。

仅限无臂模式下，可把目标换成 `zebra`，观察画面里没有目标时的输出。命令行请求绕过插件词表，结果取决于实际画面。结束后，在终端 B 和仍在监听的窗口按 `Ctrl+C`。

# 第五部分　15 点手眼标定

标定时，要在 15 个位置分别记录探针尖端在相机和机械臂基座两个坐标系中的坐标。

按现场规程退出抓取或相机服务，确认相机和串口已释放。终端 B 运行标定程序，终端 C 检查串口和电机反馈。每次新开终端 C，都要先加载环境。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source tools/ros_environment.sh
openclaw_source_ros_environment "$PWD"
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## 5.1　接线与上电

由现场人员固定底座，检查电机零位、拨码开关、供电和急停。学员不得自行拆装或接市电。

断电后，按图 5-1a 将机械臂接到 Livelybot 通信板的 CAN1（从臂），再用 USB 把通信板接到 IQ8。机械臂使用独立的 24 V/15 A 电源。

| 图 5-1a　通信板接线 | 图 5-1b　上电状态（参考工位） |
| --- | --- |
| ![图 5-1a　Livelybot USB 通信板及与机械臂、IQ8 的单臂连接](assets/images/ph-05-livelybot-board.jpg) | ![图 5-1b　Livelybot USB 通信板上电状态（参考工位）](assets/images/ph-05-livelybot-board-power-on.jpg) |

图 5-1b 中两个按钮上电后都亮了。不同批次的通信板请按随箱资料核对。如果接口不符或无法确认电机是否已使能，先停止操作。

> **异常处置**　若出现不受控运动、异常闭爪、异响、异味、冒烟或线缆缠绕，立即按现场急停或断电流程切断机械臂动力并报告现场人员。不要伸手阻挡、先拔 USB 线或反复上电。

## 5.2　串口与电机反馈

在终端 C 列出串口设备。从输出中找到名称含 `usb-Livelybot_Livelybot_Communication_Board_`、以 `-if00` 结尾的那一项。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ls -l /dev/serial/by-id/
```

记下该设备在 `/dev/serial/by-id/` 下的完整路径，然后打开电机参数文件。

```bash
nano ~/iq8-openclaw-dev/config/6dof_Panthera_params1.yaml
```

把 `robot.serial_port` 改为刚才查到的路径。下面的序列号只是示例。保留原有缩进，其他字段不要改，包括 `Seial_baudrate: 4000000` 的拼写。

```yaml
  serial_port: "/dev/serial/by-id/usb-Livelybot_Livelybot_Communication_Board_2024051701-if00"
```

按 `Ctrl+O`、回车保存，再按 `Ctrl+X` 退出。接着在终端 C 读取电机反馈。脚本会告诉通信板要读取 7 个电机的数据，不会下发运动指令。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/read_arm_state.py
```

先看脚本输出的 CAN1 固件版本，再看 J1～J6 和夹爪的 7 个角度。7 个故障码都应为 0。脚本只在开始时打印一次全部角度，随后持续发布前六轴的状态。

检查完按 `Ctrl+C` 释放串口。如果收不到反馈、角度异常或有故障码不为零，不要启动标定。先核对设备路径，再请现场人员检查供电、使能和拨码开关。

### 串口占用（维护人员）

用 `sudo fuser -v /dev/serial/by-id/<本机设备>` 查明哪个进程占用了串口。如果是之前启动的驱动，按正常流程退出。

如果占用者是 Arduino Router，运行 `systemctl cat arduino-router.service`。只有在 `ExecStart` 误用了 Livelybot 的 `if00` 时，才需要按下面的步骤把 Router 改到 Arduino 的 `if01`。

```bash
ls -d /dev/serial/by-id/usb-Arduino_Arduino_Generic_board_*-if01
sudo mkdir -p /etc/systemd/system/arduino-router.service.d
sudo nano /etc/systemd/system/arduino-router.service.d/override.conf
```

把 `--serial-port` 后的示例路径换成刚查到的完整路径。如果文件中已有 `[Service]` 段，只替换其中的启动项。空的 `ExecStart=` 用来清除原启动命令，不能省略。

```ini
[Service]
ExecStart=
ExecStart=/usr/bin/arduino-router --unix-port /var/run/arduino-router.sock --serial-port /dev/serial/by-id/usb-Arduino_Arduino_Generic_board_<本机序列号>-if01 --serial-baudrate 115200
```

保存后重新加载并核对服务。

```bash
sudo systemctl daemon-reload
sudo systemctl restart arduino-router.service
systemctl is-active arduino-router.service
systemctl show arduino-router.service -p ExecStart --value
```

确认状态为 `active`，启动参数指向 Arduino 的 `if01`，再运行 `python3 tools/read_arm_state.py` 复查。检查、标定和抓取不能同时占用串口。

## 5.3　标定原理

相机固定在机械臂外部，这种安装方式叫“眼在手外”。标定期间，相机和机械臂底座都不能移动。

相机根据尖端像素和深度反投影，算出探针尖端的三维坐标。机械臂一侧，程序用关节角做正运动学计算，得到名义工具中心点（TCP）的位置和姿态，再沿工具 X 轴加上实测的探针长度 L，即 `p_tip = p_nominal + R_tool · [L, 0, 0]ᵀ`。

只有探针保持不动，两边测到的才是同一个点。这也是冻结画面后还要复查尖端位置的原因。

## 5.4　预演与正式启动

先确认所有计划采点的位置都能在画面中看到，移开反光物和遮挡物。备好刚性探针和量具，找准名义 TCP 的位置。正式启动时夹爪会打开，等归位停稳后再装探针。

先在终端 B 启动相机预演，练习在图上选点和读取深度。预演期间机械臂不会启动，也不能激活标定。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_calibration.sh camera_only:=true
```

在电脑浏览器中打开终端 B 打印的完整链接 `http://<IQ8 IP>:8080/#<operator_key>`。缺少操作密钥时，页面只能查看。请勿分享链接或截图。如果终端没有打印链接，先检查局域网连接，再重启服务。

在 `Camera-only check` 页面点 `Freeze`，选中图上的一点，再点 `Confirm tip`。核对点击位置、实际取深度的位置和毫米读数。若深度异常，检查曝光和深度空洞，点 `Reposition and recapture` 重采。

`Ctrl+C` 仅用于退出相机预演。用网页结束预演时，先点 `Cancel`，再点 `Close session`，等终端 B 的进程退出。

> **正式标定一启动，机械臂就会运动。** 先确认夹爪内没有探针、运动路径上没有人或障碍物、急停可用。现场人员要做好托臂准备，在关节释放前托稳机械臂。确认后，才可在终端 B 执行以下命令。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_calibration.sh
```

夹爪先打开至 1.8 rad，随后机械臂回到六个关节角都为零的 HOME 位置。等终端显示 `IDLE: 已归位，夹爪已完全打开` 且机械臂停稳，再打开这次启动时打印的完整链接。

## 5.5　装夹与采点

图 5-2 标出了探针的装夹位置和测量长度的起点。采桌面点时，让探针尖端像图 5-3 那样轻触桌面。

| 图 5-2　探针装夹 | 图 5-3　尖端触桌 |
| --- | --- |
| ![图 5-2　标定探针的安装方式](assets/images/ph-06-calibration-install.jpg) | ![图 5-3　标定探针的触桌姿态](assets/images/ph-06-calibration-probe.jpg) |

先选好 15 个位置。前 8 个点分布在桌面左、右、前、后和中部。第 9～12 点把尖端抬到桌面上方 80～120 mm，每次换一个水平位置和高度。

图 5-4 中，前 12 个点用于求解相机与基座之间的旋转和平移。最后 3 个点留作独立验证，要另选两个桌面位置和一个抬高位置。采集失败时，按图中第 05 步的提示重采当前点。

<section class="iq8-sheet" aria-label="图 5-4 15 点手眼标定">
  <div class="cap"><strong>图 5-4 &nbsp; 15 点手眼标定</strong>先做相机预演，再启动正式标定。前 12 点拟合，后 3 点独立验证。</div>
  <div class="step"><i>01</i><b>预演与归位</b><span>终端 B 用 camera_only:=true 预演选点。点 Cancel、Close session 退出。正式启动前取下探针并清空路径，等开爪、回 HOME 并停稳。</span></div>
  <div class="step"><i>02</i><b>装夹探针</b><span>点 Close gripper。沿工具轴测量名义 TCP 到尖端的距离 L，输入 0 &lt; L ≤ 1000 mm。先托稳机械臂，再确认长度并释放关节。</span></div>
  <div class="step"><i>03</i><b>安排 15 个位置</b><span>01–08　桌面分散布点　　　　09–12　抬高 80～120 mm<br>13–15　另选两个桌面点和一个抬高点，不参与拟合。</span></div>
  <div class="step"><i>04</i><b>逐点采集</b><span>手动摆位 → Freeze 锁定姿态并采集 TCP 和 RGB-D → 点选尖端 → Confirm tip 再测 TCP。尖端位移 ≤ 2 mm，看到 [ACCEPT] 后再换点。</span></div>
  <div class="step warn"><i>05</i><b>重采当前点</b><span>深度无效时重选或重新采图。出现 Capture failed、TCP moved 或 TCP check failed 时，先托稳再重采。未接受的点不计入 15 点。</span></div>
  <div class="step"><i>06</i><b>拟合与覆盖</b><span>用前 12 点求刚体变换。残差 ≤ 20 mm 的内点至少 10 个，含桌面点 ≥ 7、抬高点 ≥ 3。桌面 X / Y 跨度至少 0.15 / 0.10 m，第二奇异值 ≥ 0.05 m，两组高度中位数之差 ≥ 0.06 m。覆盖不足需重新布点。</span></div>
  <div class="step"><i>07</i><b>独立验证</b><span>第 13～15 点的平均误差 ≤ 10 mm，最大误差 ≤ 20 mm，最大高度绝对误差 ≤ 10 mm。三项均通过才可激活。</span></div>
  <div class="step ok"><i>08</i><b>选择标定结果</b><span>Activate calibration 备份旧文件并写入 active.yaml，清零 grasp_offset。选 Finish without activating 则保留旧标定。</span></div>
  <div class="step warn"><i>09</i><b>归位后结束</b><span>无论是否激活都要归位。按页面提示接住探针，清空路径。自动归位看 RETURNED_HOME。若要求人工归位，先托稳再确认释放关节，核对 MANUAL_RETURN_DONE。确认停稳且不会下坠后关闭会话。</span></div>
</section>

回到标定网页，先装夹探针并测量长度。15 个点都用这次测得的长度。

1. 看到 `Mount the calibration probe` 后，把探针放在夹爪中心，手指避开夹爪行程，再点 `Close gripper`。夹爪以 0.20 rad/s 向 0.0 rad 闭合，最大力矩为 0.50 N·m。
2. 确认探针已夹紧，沿工具轴量出从名义 TCP 到尖端的距离。在 `Extra probe length (mm)` 中填入实测值，单位为毫米，取值大于 0 且不超过 1000。下次标定时要重新核对 `probe.yaml` 中保存的长度。
3. **先托稳机械臂，再点 `Confirm length and release joints`。** 关节释放后，由操作者手动摆放探针。图 5-5 显示当前要采的点和采集进度。

![图 5-5　标定点采集界面与当前进度](assets/images/ph-07-collection-ui.png)

每个点都按下面的顺序采集。每次释放关节前都要托稳机械臂和探针。机械臂自动运动时，手要离开运动路径。

1. 进入 `TEACH_MODE` 后，把探针摆到页面指定的位置。确认尖端静止、清晰可见，再点 `Freeze`。程序会锁定姿态，读取 TCP 位置和同步图像。如果相机尚未就绪，程序每 0.2 秒重试一次，最多等 30 秒。
2. 在冻结的图像上点选探针尖端。黄圈标出你点的位置，红圈标出程序实际读取深度的位置。两个圈可能不完全重合，因为程序会在 ±4 px 范围内寻找至少含 3 个像素、深度差不超过 30 mm 的连通区域。点错时用 `Clear selection` 重选，深度无效时用 `Reposition and recapture` 重采。
3. 保持探针不动，点 `Confirm tip`。程序会再次测量尖端位置，两次测量相差不超过 2 mm 才接受这个点。**确认后关节可能释放，不要松手。** 如果看到 `TCP moved`、`TCP check failed` 或 `Capture failed`，先托稳机械臂，再重新摆放和采点。看到 `[ACCEPT]` 后再采下一点。

如果填错了探针长度，必须从第 1 点重新开始。要中途退出，先托稳机械臂，再点 `Cancel`。看到 `Session cancelled` 后，检查关节状态和探针是否还夹在夹爪里。取消后不一定会自动归位，等现场人员安全处置后再点 `Close session`。

如果页面显示 `Calibration stopped`，先查看终端报错和设备状态，不要拔线或直接断电。

采点记录位于 `~/iq8-openclaw-dev/src/openclaw_grasp_calibration/calibration_data/sessions/<时间戳>/`。按点号查看彩色图和深度图，`progress.json` 记录采点进度，`session.json` 保存验证结果。

## 5.6　验证、激活与归位

程序用前 12 对坐标拟合刚体变换。把相机测得的点换算到基座坐标系，再与机械臂测得的点比较，两点之间的距离就是残差。残差不超过 20 mm 的点称为内点，程序用这些点重新计算变换。桌面高度取 8 个桌面拟合点在基座坐标系下的 Z 坐标中位数。

点位过于集中时，即使采满 15 个点也可能无法通过检查。拟合至少需要 10 个内点，其中桌面点至少 7 个、抬高点至少 3 个。桌面内点沿 X、Y 方向的跨度分别至少为 0.15 m 和 0.10 m，平面分布的第二奇异值至少为 0.05 m。两组内点的 Z 坐标中位数至少相差 0.06 m。覆盖不足时要重新布点。

再看最后 3 个点的独立验证结果。平均误差不能超过 10 mm，最大误差不能超过 20 mm，三个点中最大的高度绝对误差不能超过 10 mm。任一项超限，页面都会显示 `Activation unavailable`。

验证通过后，点 `Activate calibration` 将新标定写入 `calibration_data/active.yaml`。若要继续用旧标定，点 `Finish without activating`。

激活新标定时，程序会把旧文件备份到 `calibration_data/backups/`，并将 `grasp_offset` 清零。之前微调过的偏移量要重新验证。更换或移动相机、移动机械臂底座后，都要重新标定。

无论验证是否通过、是否激活新标定，都要让机械臂安全归位。看到 `Prepare for automatic return` 时，按页面提示准备接住探针。确认运动路径已清空、急停可用，再点 `Release probe and return home`。

程序调用 `/arm/finish_calibration`，先检查每个关节离限位是否至少还有 0.15 rad（`calibration_return_limit_margin_rad`），再检查竖直抬升 0.08 m（`calibration_return_lift_m`）的路径规划和逆解。检查通过后，夹爪打开，机械臂抬升并回到 HOME。成功时页面显示 `RETURNED_HOME`。

如果页面显示 `Manual return required`，**先托稳机械臂和探针**，再点 `I am supporting the arm and probe`。程序会打开夹爪并解除关节使能。由现场人员持续托扶，缓慢将机械臂移回 HOME。完成后点 `Confirm manual return complete`，确认页面显示 `MANUAL_RETURN_DONE`。

核实机械臂已停稳、探针已取下且退出后不会下坠，再点 `Close session`。等终端 B 的标定进程退出后，才可启动抓取服务。

首次标定并激活后，回到 4.4.4 做无臂视觉测试。

# 第六部分　从网页请求到机械臂抓取

标定结束并取下探针后，先在无臂模式下测试网页和视觉。等这两项都通过，再由现场教师确认是否可以启动机械臂。若只想从终端 C 直接发送 ROS 请求，可以不用终端 A 和 D。

## 6.1　安装与启动 OpenClaw

首次安装前，先确认 ROS 工作区已装好，`~/iq8-openclaw` 目录尚不存在。运行 `ip -br -4 addr`，检查网口 `end0` 是否有且仅有一个全局 IPv4 地址。确认后，在终端 C 安装 Gateway、插件和抓取 Skill。

```bash
cd /home/arduino/iq8-media
bash install-iq8-openclaw.sh openclaw-ff36b81-arm64-stock-1078.tar.gz
source ~/.bashrc
openclaw skills install /home/arduino/iq8-media/grasp-object
openclaw skills info grasp-object
```

最后一条命令应显示 `grasp-object` 的状态为 `Ready`。如果缺少 `SKILL.md`，网页收到含目标词的消息时只会提示安装，不会提交抓取请求。

排查安装问题时注意区分两个目录。插件使用的 ROS 工作区是 `~/iq8-openclaw-dev`，Skill 则装在 `~/iq8-openclaw/state/workspace` 下。

安装完成或重启 IQ8 后，在终端 A 启动 GenieX，等到它显示 `Model ready`。如果服务还在运行，跳过这一步。

```bash
bash ~/iq8-geniex/geniex.sh
```

终端 D 启动 Gateway，等到 `[gateway] ready`。

```bash
openclaw gateway run
```

在终端 C 加载环境，依次检查标定文件、本地模型和 Gateway。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source tools/ros_environment.sh
openclaw_source_ros_environment "$PWD"
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ls -l ~/iq8-openclaw-dev/src/openclaw_grasp_calibration/calibration_data/active.yaml
curl -fsS http://127.0.0.1:18181/v1/models
curl -fsS http://127.0.0.1:18789/readyz
```

第一条检查命令应列出标定文件。接下来，模型列表中应有 `qualcomm/Qwen3-4B-Instruct-2507`，Gateway 应返回 `"ready":true`。首次使用时，还要按 2.3 发一条实际请求，确认模型能回复。

### 浏览器配对

在同一教学局域网内，用电脑浏览器打开 `http://<IQ8 的 end0 地址>:18789/`。首次连接需要令牌。在终端 C 运行以下命令，只把引号内的值填到网页上。HTTP 使用明文传输，请勿向公网开放此端口，也不要分享令牌或给令牌截图。

```bash
grep -o '"token": *"[^"]*"' ~/iq8-openclaw/state/openclaw.json
```

用 `openclaw devices list` 查看待配对设备。找到刚才那个浏览器发出的请求，核对无误后，把下面的 `<Request ID>` 换成对应编号。执行后刷新网页。

```bash
openclaw devices approve "<Request ID>"
```

如果 IQ8 的局域网地址变了，先在终端 D 按 `Ctrl+C` 停止 Gateway，再在终端 C 更新绑定地址和允许访问的来源。重新启动 Gateway 后仍用原来的令牌。

```bash
python3 ~/iq8-openclaw/prepare-openclaw.py --lan
```

## 6.2　网页消息何时触发抓取

> **带臂模式下，问“桌上有没有面包”也可能触发抓取。** 插件一旦提交目标，视觉和规划检查通过后机械臂就可能运动。意图判断可能出错，在聊天框里输入“取消”也无法停止已提交的动作。只想试对话或识别效果时，请用无臂模式。

插件 `iq8-vision` 能识别面包（bread）、萝卜或胡萝卜（carrot、carrots）、小龙虾（crayfish）。同一物品的不同叫法只算一个目标。一次请求只能指定一种物品。这里的实机抓取记录只验证了面包。

Qwen 负责判断用户是否想查看当前场景。它回答 YES 时，插件会从原句中查找目标词。“给我取面包”这样的短句还符合插件的 `fetchRequest` 规则。只要目标明确且只有一个，即使模型回答 NO、返回格式不对或超时，插件仍可能提交请求。

意图判断最多等 60 秒，提交请求的子进程最多等 15 秒，整个回调的时限为 77 秒。

图 6-1 中，网页在收到 `REQUEST_ACCEPTED` 后就能回复“好，已经请相机找面包了。”此时视觉节点刚接下任务，还不能据此判断有没有找到面包。

`request_grasp.py` 的 `--timeout` 默认为 5 秒。脚本先等视觉节点就绪，发送后再等受理确认，这两次等待分别计时。第一次超时，请求还没发出。第二次超时，请求已经发出。请求中只有目标名，没有编号，如果网页超时或结果不明，先查日志，不要重复发送。

<section class="iq8-sheet" aria-label="图 6-1 一次抓取请求的时序">
  <div class="cap"><strong>图 6-1 &nbsp; 一次抓取请求的时序</strong>以“给我取面包”为例。沿时间顺序向下读，箭头表示消息或调用的方向。</div>
  <div class="step"><i>01</i><b>浏览器 → Gateway</b><span>网页把消息发往 18789 端口。Gateway 在回复前调用 iq8-vision 插件。</span></div>
  <div class="step"><i>02</i><b>插件 → Qwen</b><span>GenieX 在 18181 端口接收文本请求。Qwen 只判断意图，返回 YES 或 NO，不读取图像。意图判断时限为 60 秒。</span></div>
  <div class="step"><i>03</i><b>插件 → 请求脚本</b><span>意图为 YES 或命中单目标取物规则时，插件检查目标词。只有一个明确目标时，启动 request_grasp.py --target bread。</span></div>
  <div class="step"><i>04</i><b>脚本 → vision_node</b><span>发现节点后，脚本向 /grasp/request 发布 bread。协调节点收到副本后显示 REQUESTED，此时还不能确认视觉节点已受理。</span></div>
  <div class="step ok"><i>05</i><b>视觉 → 脚本 → 网页</b><span>视觉节点在取图前发布 REQUEST_ACCEPTED。脚本收到确认后返回 0，网页可回复“好，已经请相机找面包了。”脚本不等检测或抓取结束。</span></div>
  <div class="step"><i>06</i><b>视觉 ⇄ 相机</b><span>视觉节点发布 DETECTING，调用 /camera/capture_rgbd。相机返回 640×400 的同步图像。等待服务和等待响应各限 3 秒。</span></div>
  <div class="step"><i>07</i><b>视觉 → arm_node</b><span>检测得分 ≥ 0.50，掩码 ≥ 100 像素。反投影并过滤桌面后，在 /vision/grasp_target 发布基座坐标系下的抓取和预抓取位姿。</span></div>
  <div class="step ok"><i>08</i><b>视觉 → 状态话题</b><span>TARGET_READY 表示已发布目标。机械臂直接订阅目标，独立完成规划和运动。视觉节点不会等待机械臂执行完毕。</span></div>
  <div class="step"><i>09</i><b>机械臂 ⇄ 规划器</b><span>/arm/plan_path 预检预抓取、下降、抬升和归位四段路径。预检失败时报告 ERROR，不进入下一步。</span></div>
  <div class="step"><i>10</i><b>机械臂 ⇄ CAN1</b><span>通过 SDK、USB 和 CAN1 下发指令，按 20 Hz 的目标频率执行。核对六轴反馈和夹爪读数，正常释放后显示 DONE，再回到 IDLE。</span></div>
  <div class="step note"><i>11</i><b>终端 C 并行观察</b><span>协调节点把状态转发到 /grasp/status，每 2 秒汇总一次。它不调度运动，也不重试抓取。</span></div>
</section>

## 6.3　无臂联调

确认标定和带臂服务都已安全退出。在终端 B 启动无臂服务。如果 4.4.4 的无臂服务仍在运行，可以继续使用。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=false
```

在终端 C1 查看节点和订阅列表。确认没有 `arm_node`，也没有它对抓取目标的订阅。等相机状态变为 `READY`，让这个窗口继续监听视觉状态。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
ros2 topic info /vision/grasp_target --verbose
ros2 topic echo /camera/status --once
ros2 topic echo /vision/status
```

先在终端 C2 直接发一次请求，检查不经过网页时能否找到面包。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/request_grasp.py --target bread --timeout 10
```

观察 C1，正常时会依次看到 `REQUEST_ACCEPTED`、`DETECTING` 和 `TARGET_READY: bread`。无臂模式下，`/arm/status` 没有输出。

接下来在网页发送“给我取面包”。等 C1 再次显示目标已发布，再发“帮我看看桌上有没有面包”。对照每次网页回复和 C1 的记录，检查两句话是否都触发了新的请求。

![图 6-2　OpenClaw 对话界面中的抓取请求与受理结果](assets/images/ph-09-openclaw-dialog.png)

如果视觉节点受理后报取帧错误，先看 `/camera/status`。节点等相机服务就绪和等取帧结果各有 3 秒时限。如果已经取到图像，再检查本次的检测框、掩码内深度、外参和桌面高度。测试结束后，在终端 B 按 `Ctrl+C` 停止无臂服务。

## 6.4　带臂启动与抓取

> **以下命令会开爪并驱动机械臂归位。** 仅在无臂测试通过且已停止无臂进程后使用。请现场教师确认标定有效、探针已取下、底座已固定、运动范围已清空且急停可用，再在终端 B 执行。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=true
```

等终端 B 显示 `IDLE: 已归位，夹爪已完全打开`，并确认机械臂已经停稳。在终端 C 查看汇总状态和六轴反馈。最后一条命令会持续监听。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /grasp/status --once
ros2 topic echo /arm/joint_states --once
ros2 topic echo /grasp/status
```

如果终端 C 没有输出，先核对 B、C 的 ROS 域号和发现范围。`/arm/status` 只在机械臂切换状态时发布消息。终端 C 监听的 `/grasp/status` 会转发视觉和机械臂的状态变化，每 2 秒还会发一次汇总。某项显示 `WAITING`，表示协调节点还没收到它的状态。

经现场教师确认后，在网页发送一次“请相机找面包”。`REQUESTED` 只表示协调节点收到了请求副本，抓取目标由视觉节点直接发布。不要再从命令行发一次，后到的请求可能在本轮结束后执行。

对照图 6-3 查看终端 C 的状态变化，同时留意终端 B 的夹爪日志。观察面包有没有离开桌面、途中有没有滑落、回到 HOME 后有没有松开。出现 `ERROR` 时停止发送请求，按 6.8 处理。退出前按 6.7 归位，不要直接关闭 `arm_node`，否则机械臂可能失去位置保持。

## 6.5　路径规划

收到目标后，`arm_node` 先检查位姿是否用 `base_link` 表示，抓取点是否低于预抓取点。两项都符合要求，才调用 `/arm/plan_path`。

机械臂出发前，MoveIt 先检查整个往返过程。它用 `POSE` 求逆运动学解，规划到预抓取点的路径，用 `VERTICAL` 检查竖直下降和抬升的路径，再用 `JOINT` 规划回到 HOME 的路径。

实际停下的位置和计划位置可能有偏差。到达预抓取点后，程序从实测位置重新规划下降。闭爪前，再从实际抓取位置规划抬升，并确认抬升后还能回到 HOME。任何一步检查失败，机械臂都不会进入下一阶段。

`REJOIN_VERTICAL` 表示从实测位置接回竖直路径，`CHECK_COMMAND` 用于检查名义路径与修正指令之间的碰撞风险。

规划场景中有机械臂和桌面碰撞盒 `calibrated_table`，盒顶就是标定的桌面高度。目标、夹持物和桌面杂物都没有建模，操作前须人工清理路径。

## 6.6　执行与夹持判断

抓取结束和单独退场时，终端都会显示 `RETURNING`，表示机械臂正在归位。抓取面包时，机械臂回到 HOME 后会打开夹爪，显示 `DONE`，随后回到 `IDLE`。单独调用 `/arm/return_home` 时，机械臂不会开爪，停稳后状态为 `HOME_STABLE`。

图 6-3 的第 02～06 步是一次抓取的动作顺序。机械臂先到面包上方，下降后合拢夹爪，再抬升、归位并松开面包。单独退场时看第 07 步，异常时看第 08 步。

<section class="iq8-sheet" aria-label="图 6-3 机械臂抓取与退场归位">
  <div class="cap"><strong>图 6-3 &nbsp; 机械臂抓取与退场归位</strong>按 /arm/status 的状态名对照现场动作。抓取后的归位和单独退场有不同的结束状态。</div>
  <div class="step"><i>01</i><b>启动与归位</b><span>STARTING → STARTUP_HOMING → IDLE<br>硬件就绪后，夹爪打开，六轴归位。确认停稳后才可发出请求。</span></div>
  <div class="step"><i>02</i><b>移动与下降</b><span>MOVING → DESCENDING<br>目标通过预检后，先到物体上方，再沿基座 Z 轴下降到抓取位置。</span></div>
  <div class="step"><i>03</i><b>准备与合拢</b><span>GRASPING → GRASPING<br>第一次调整到准备开度，第二次合拢。读取三组开度和力矩反馈，记录夹持判断。</span></div>
  <div class="step"><i>04</i><b>抬升</b><span>LIFTING<br>通过检查后抬回预抓取高度。即使夹持未确认，仍可能继续抬升。</span></div>
  <div class="step"><i>05</i><b>抓后归位</b><span>RETURNING → RELEASING<br>带着夹持物回到 HOME，再打开夹爪。</span></div>
  <div class="step ok"><i>06</i><b>抓取流程结束</b><span>DONE → IDLE<br>流程结束后回到空闲状态。结合夹爪日志和现场画面判断物体是否离桌、是否滑脱。</span></div>
  <div class="step note"><i>07</i><b>独立分支 · 退场</b><span>/arm/return_home → RETURNING → HOME_STABLE<br>仅在已停稳、硬件可用、现场确认路径安全后调用。此操作会引起运动，不会打开夹爪。连续三组反馈确认停稳后，不再自动转到 IDLE。</span></div>
  <div class="step warn"><i>08</i><b>异常分支 · 停止发令</b><span>ERROR　启动、规划、运动或夹爪异常时，查看错误原文。先保障现场安全，不要重发目标。遇险立即按物理急停，归位服务不能替代急停。</span></div>
</section>

图中第 03 步对应终端里的两条 `GRASPING` 消息。第一次，夹爪从全开的 1.8 rad 向准备角度 0.65 rad 收拢。第二次，夹爪从实测开度继续向 0.0 rad 合拢。

当开度与目标相差不超过 0.05 rad，或开度连续 1 秒没有减小，夹爪就会停止主动闭合。即使还没满足这两个条件，达到时间上限也会停止。时间上限为 `max(2.00, |初始开度| / 0.30 + 0.50)` 秒。

闭爪后，程序读取三组反馈。时间戳必须依次递增，每组数据从采集到读取不得超过 100 ms。反馈不全、电机报故障或位置无效时，机械臂不会抬升。

按开度选列，按力矩选行。三次开度的最小值不超过闭合目标加 0.01 rad，就算“近闭”。三次力矩的绝对值取平均，达到 0.25 N·m 就算“用力”。

| 反馈 | 近闭 | 未近闭 |
| --- | --- | --- |
| 用力 | 软质压实 | 硬物夹住 |
| 未用力 | 空夹 | 未闭拢且未用力 |

面包压实后，夹爪开度可能与空夹时一样小，要靠力矩区分。三次开度的最大值与最小值相差超过 0.01 rad 时，日志会提示“开度仍在变化”，不影响分类。

**即使显示“夹持未确认”，只要后续检查通过，机械臂仍会抬升、归位并松开夹爪。** 所以，单凭 `DONE` 无法判断是否抓起了面包，还要核对现场画面。

普通运动段的起点容差为 0.008 rad，起步时关节速度不得超过 0.05 rad/s。若整段归位路径与 HOME 的关节角偏差都在 0.03 rad 以内，程序跳过路径修正，起点容差为 0.01 rad。实测角度越过关节限位的幅度大于 0.01 rad 时，程序会报错。规划目标和轨迹仍须满足原有关节限位。

执行器按 20 Hz 的目标频率发送指令。发送前先检查上次反馈是否过期，发送后 100 ms 内六个关节的时间戳都要更新，各轴之间相差不能超过 40 ms。竖直运动时，实测 TCP 偏离目标直线不能超过 12 mm，姿态误差不能超过 5°。

判断是否到位时，关节速度不能超过 0.05 rad/s，且要连续收到 6 组稳定反馈。关节漂移超过 0.004 rad 时重新计数。指定了目标位姿的动作还要求 TCP 位置误差不超过 10 mm、姿态误差不超过 5°。闭爪后若关节速度超限，机械臂不会抬升。

## 6.7　直接请求与退场归位

在终端 C 先监听汇总状态。如果想单独看视觉或机械臂状态，可以另开一个 C 窗口，复制整段命令，把最后一行的话题改为 `/vision/status` 或 `/arm/status`。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic list | grep -E '^/(grasp|vision|arm|camera)/'
ros2 topic echo /grasp/status
```

**以下命令会绕过网页，可能直接触发抓取。** 确认运动范围内无人、路径无障碍，监听窗口已经打开，没有未处理的 `ERROR`。机械臂处于 `IDLE` 或 `HOME_STABLE` 且已停稳后，才可在另一个终端 C 执行一次。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/request_grasp.py --target bread --timeout 10
```

脚本返回 0 只表示视觉节点已受理请求。请保留终端 B，继续观察状态和机械臂的实际动作。

**退场归位会驱动机械臂，不会开爪，也不能用于急停。** 只有在机械臂已停稳、硬件可用且现场人员确认归位路径安全时，才可单独调用以下服务。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 service call /arm/return_home std_srvs/srv/Trigger '{}'
```

归位后，程序最多检查 10 轮。连续三组反馈中，六个关节的位置误差都不超过 0.006 rad、速度都不超过 0.05 rad/s，服务才返回 `success=True`，状态变为 `HOME_STABLE`。

如果提示任务仍在执行，或 HOME 尚未停稳，请保持运控程序运行。如果夹爪里还有物体，由现场人员按规程处理。退出前要确认机械臂不会下坠。

## 6.8　故障与紧急处置

> **出现险情，立即按物理急停。** 包括夹爪夹到人、线缆或非目标物，机械臂突然大幅运动、明显抖动、异响、冒烟、有异味、卡死后持续顶压，或通信中断后未正常停止。若仍有动力，经现场确认再关闭机械臂电源。不要伸手阻挡或硬拖机械臂。

关闭终端、`Ctrl+C`、终止节点、断网或调用 `/arm/return_home` 均不能替代急停。急停后由现场人员处理险情，确认安全后保存日志和画面，检查线缆、夹爪、阻挡和姿态，重新初始化后再核对服务。

出现 `ERROR` 就停止发送请求。启动归位失败时，再发一个目标可能让机械臂重新开始归位。不要用新请求试探是否恢复。即使程序已发出保持当前位置的命令，也要在现场确认机械臂确实停稳。

没有紧急危险时，先看终端 B 的第一条报错。图 6-4 给出了排查顺序。满足 6.7 的条件后，再决定是否可以归位。

<section class="iq8-sheet" aria-label="图 6-4 抓取失败时从哪里查">
  <div class="cap"><strong>图 6-4 &nbsp; 抓取失败时从哪里查</strong>从上往下核对同一次请求。找到第一个没有出现的预期结果，再检查对应的日志。</div>
  <div class="step warn"><i>01</i><b>先确认安全</b><span>停止发送新目标。出现险情立即按物理急停，禁止伸手阻挡。不要先关闭运控终端。只有停稳且符合 6.7 的条件时，才可考虑退场归位。</span></div>
  <div class="step"><i>02</i><b>有抓取请求吗？</b><span>终端 C 查看 /grasp/request。没有请求时，查 Gateway、iq8-vision 和对话原文。确认只指定一个目标，目标词为 bread、carrot 或 crayfish。</span></div>
  <div class="step"><i>03</i><b>视觉已受理吗？</b><span>有请求但没有 REQUEST_ACCEPTED 时，查 /vision/status 的错误原文。检查空目标、上一请求是否结束，以及 vision_node、ROS 环境和域号。</span></div>
  <div class="step"><i>04</i><b>拿到图像了吗？</b><span>停在 DETECTING 或出现 ERROR 时，查 /camera/status 和图像时间戳。再看 active.yaml 是否有效、目标是否可见、是否有遮挡或过曝。</span></div>
  <div class="step"><i>05</i><b>目标已发布吗？</b><span>确认 TARGET_READY 和 /vision/grasp_target 的新消息。若没有看到目标，先核对订阅时机、frame_id、置信度、掩码及点云，不要反复降低阈值。</span></div>
  <div class="step"><i>06</i><b>机械臂接收了吗？</b><span>/arm/status 一直是 IDLE 时，查 start_arm、arm_node 的实际订阅，以及是否正在执行其他任务或标定。</span></div>
  <div class="step warn"><i>07</i><b>执行中断了吗？</b><span>若转入 ERROR，读完整报错。区分规划拒绝、反馈超时、跟踪偏差、HOME 未停稳和夹爪故障。运动中断后禁止用新请求试探恢复。</span></div>
  <div class="step"><i>08</i><b>实物真的离桌了吗？</b><span>看到 DONE、IDLE 后仍要看现场画面。若空夹、滑脱或碰倒目标，对照三组开度与力矩，再查抓取点、偏置、标定、物体尺寸和摆放位置。</span></div>
  <div class="step ok"><i>09</i><b>保存本轮证据</b><span>把 /grasp/status 时间线、原始状态、完整错误、夹爪读数和现场照片放在一起。协调节点只汇总信息，不控制动作。</span></div>
</section>

# 第七部分　参数调整与复验

## 7.1　准备工作

先选定一个要解决的问题，例如抬升时 TCP 偏离竖直路径较多。保存原配置和日志，写清什么情况下要恢复原值。每轮只改一个参数，其余条件保持一致，每次实验都要记录结果。

只检查视觉参数时，确认当前工位的标定有效、相机未被占用，再在终端 B 启动无臂模式。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=false
```

如需带臂验证，先结束无臂服务。**以下命令会开爪并归位。** 由现场教师确认底座牢固、探针已取下、急停可用、路径清空后，才可在 B 启动。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=true
```

终端 C 加载环境并确认节点。无臂模式下没有 `/arm_node`。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
```

下面列出的是 `~/iq8-openclaw-dev/src/openclaw_grasp_bringup/config/` 中的课程配置值。要知道节点实际用了哪些值，按 7.5 查询。

## 7.2　六轴运动

`arm_params.yaml` 中的运动参数如下。

```text
home_position                 [0, 0, 0, 0, 0, 0] rad
motion_max_velocity_rad_s     0.40 rad/s
motion_acceleration_rad_s2    0.30 rad/s²
motion_max_torque             [21, 36, 36, 21, 10, 10] N·m
motion_tolerance_rad          0.08 rad
loaded_motion_tolerance_rad   0.10 rad
motion_timeout_sec            15 s
state_publish_hz              5.0 Hz
```

`motion_max_torque` 中的数值依次对应 J1～J6。J2、J3 主要承重，不能照搬腕部关节的力矩上限。

普通运动段的关节到位容差为 0.08 rad，带载抬升和抓后归位为 0.10 rad。启动归位和退场归位要求更严，终点容差为 0.006 rad。`state_publish_hz` 控制关节状态和 TCP 位姿的发布频率。

如果某段动作超时或 TCP 偏差超限，先看机械臂是否受阻、线缆是否被夹住，再检查反馈、负载和各段速度。不要为了消除报错而放宽安全限制。

## 7.3　夹爪

夹爪同样使用 `arm_params.yaml`。

```text
gripper_open_position         1.8 rad
gripper_prepare_position      0.65 rad
gripper_closed_position       0.0 rad
gripper_velocity              0.30 rad/s
gripper_max_torque            0.50 N·m
gripper_settle_sec            0.50 s
gripper_close_wait_sec        2.00 s
gripper_tolerance             0.05 rad
gripper_timeout_sec           5.0 s
gripper_open_range_max        2.0 rad
```

`gripper_open_range_max` 用于估算行程，实际全开目标为 1.8 rad。准备阶段可能提前结束，程序按实测开度计算剩余行程。

`gripper_timeout_sec` 规定一般开合动作多久没有进展才算超时。闭爪时另有 1 秒的判断窗口，改这个参数不会改变闭爪判据。

6.6 中“用力”的阈值取 `gripper_max_torque` 的一半。夹偏、滑脱或夹持未确认时，先查抓取点、物体表面和三组反馈，不要直接提高力矩。

## 7.4　视觉与抓取位置

检测阈值、预抓取高度和接近角的相关参数在 `vision_params.yaml` 中。相机同步参数见 `camera_params.yaml`。

```text
confidence_threshold          0.50
approach_distance             0.08 m
grasp_margin                  0.02 m
approach_angle_deg            75°
camera_service_timeout_sec    3.0 s
```

遇到误检或漏检，先用无臂模式检查光照和遮挡，再对照检测分数、检测框与掩码。

增大接近距离，预抓取点会升高，工作区边缘的目标可能因此够不到。减小接近距离，夹爪与物体之间的间隙也会变小。接近角调的是夹爪姿态。

如果夹爪在桌面各处都偏向同一侧，可从零开始，根据实测偏差将 `grasp_offset` 微调数毫米。如果不同位置的偏差方向不同，先复查外参和桌面高度。移动过相机或底座就要重新标定。

## 7.5　核对运行值与回退

终端 C 查询视觉参数。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 param get /vision_node confidence_threshold
ros2 param get /vision_node grasp_offset
```

仅在带臂服务已安全启动时，另开 C 窗口保存并查询机械臂参数。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 param dump /arm_node > /tmp/arm_node.params.yaml
ros2 param get /arm_node motion_max_velocity_rad_s
ros2 param get /arm_node gripper_open_position
```

查不到节点时，先用 `ros2 node list` 查看节点列表，再核对工作区和域号。如果读出的参数与 YAML 不一致，检查启动脚本实际加载了哪个文件。改完配置后按现场流程安全重启相关节点，必要时重新构建，然后再查一次运行值。

<section class="iq8-sheet" aria-label="图 7-1 一次只调整一个参数">
  <div class="cap"><strong>图 7-1 &nbsp; 一次只调整一个参数</strong>例：降低关节速度，观察抬升时 TCP 偏离竖直路径的距离有没有减小。</div>
  <div class="step"><i>01</i><b>记录原始表现</b><span>备份配置，记录工作区、版本和实验编号。保存同一场景的原始日志、耗时和 TCP 偏差，先写明验收与回退条件。</span></div>
  <div class="step"><i>02</i><b>提出一个问题</b><span>本轮只验证关节速度是否影响抬升偏差。先选定要比较的动作段，再确定本轮要改的参数。</span></div>
  <div class="step"><i>03</i><b>只改一个值</b><span>motion_max_velocity_rad_s　　0.40 → 0.32 rad/s<br>其他参数、相机、标定、物体、摆放位置和光照保持不变。</span></div>
  <div class="step"><i>04</i><b>核对运行值</b><span>按现场流程安全重启相关节点，必要时重新构建。用 ros2 param get 或 ros2 param dump 确认节点读到了新值。</span></div>
  <div class="step"><i>05</i><b>重复测量</b><span>先空载验证，再由现场人员指导带载复测。记录每一次动作、样本数和结果，失败时写清停止阶段和报错。</span></div>
  <div class="step"><i>06</i><b>比较同一段动作</b><span>对照修改前后的 TCP 偏差、耗时、成功和失败次数、夹持分类和实际抓取结果。记录是否满足预先设定的条件。</span></div>
  <div class="step ok"><i>07</i><b>达标 → 保留</b><span>保存新配置和适用条件，结束本轮调参。只有在本次验证范围内，才把新值作为下次比较的起点。</span></div>
  <div class="step note"><i>08</i><b>未达标 → 回退</b><span>恢复原值并复查实际运行值。若连续两种取值都没有改善，先查模型、标定、桌面和物体，再决定下一轮要验证的问题。</span></div>
  <div class="step warn"><i>09</i><b>危险或异常 → 停止</b><span>出现异响、抖动、卡顿、擦碰、异常发热、反馈超时或偏差明显增大时，按 6.8 处理。不要靠放宽安全限制完成实验。</span></div>
</section>

例如，想知道降低关节速度能否减小抬升时的偏差，可以把 `motion_max_velocity_rad_s` 从 0.40 降至 0.32，保持其他参数、标定、目标位置和光照不变。先空载验证，再由现场人员指导带载复测。如果改的是视觉参数，先用 `start_arm:=false` 验证。

记下工作区、改动原因、原值、新值和节点实际使用的值。逐次比较同一段动作的耗时、TCP 偏差、夹持分类和实际抓取结果。失败的那次也要记录，注明在哪一步停下、报了什么错。

如果没有改善或偏差反而增大，恢复原配置，再核对一次运行参数。出现异响、抖动、夹线、擦碰、夹爪打滑或压伤物体时，立即停止实验，按 6.8 处理。

# 第八部分　验收与练习

## 8.1　验收记录

每次测试单独编号，同一轮的日志、图片和参数放在一起。各项分别标明“通过”“失败”或“未执行”，写明原因。缺少的记录标为“未采集”。

1. 确认 IQ8 在 Ubuntu 24.04 ARM64 上原生运行 ROS 2 Jazzy，10 个包都已构建成功，QNN 扩展链接到工作区的 QIR。断开外网，保留局域网，检查 Qwen 能否回复 `READY`、Gateway 是否就绪、网页能否提交请求。
2. 用真实的 Aurora 连续采集 640×400 的彩色图（`bgr8`）和深度图（`16UC1`），确认每对图像的时间戳一致。间隔调用三次 `/camera/capture_rgbd`，三次都要成功，且 `captured_at` 依次增大。不能用图片回放代替相机验收。
3. 确认 7 个电机的故障码都为零。首次标定要保留 `probe.yaml`、会话记录、独立验证和激活结果，以及 `active.yaml`。沿用已有标定时注明来源。
4. 在无臂模式下，核对从 `REQUEST_ACCEPTED` 到 `TARGET_READY` 的状态记录，检查检测框、掩码和 `base_link` 下的两组位姿。再分别试用问答、翻译、取消和假设句，记录有没有误触发请求。
5. 由教师在场确认安全后再抓取。检查路径规划、关节反馈和夹持诊断，确认 `DONE` 后回到 `IDLE`。现场画面应能看清物体离开桌面、随夹爪移动和最终释放的过程。若单独执行了退场归位，保存服务响应和 `HOME_STABLE` 记录。

```text
编号 / 日期 / 操作者 / 现场教师：
工位与设备编号 / 系统、驱动、软件版本 / 离线包：
工作区 / 标定来源 / 关键参数 / 启动模式：
目标与摆放 / 光照 / 请求原文 / 意图判断：
RGB-D 原图 / capture.json / 三次取帧结果：
视觉状态 / 检测图与掩码 / 目标位姿：
规划结果 / 动作状态与耗时 / TCP 偏差：
三组开度 / 力矩绝对值均值 / 夹持分类：
离桌、移动、释放画面 / 归位反馈：
结论 / 失败阶段与错误原文 / 日志路径：
```

## 8.2　参考工位实测

三次采图测得的 RGB-D 配对帧率分别为 8.88、8.38 和 11.40 fps，每对图像的时间差均为 0 ms。

清空页缓存且未预热时，首条聊天消息耗时约 25.53 秒。另一次测试先预热了模型，首条消息耗时约 4.12 秒。网页等待回复时，视觉节点可能已经开始处理图像，两个耗时不能直接相加。

两次抓取面包的现场画面都能看到面包离桌和释放。下表中 A 从视觉节点受理请求开始计时，B 从机械臂开始移动时计时，终点都是 `DONE`。起点不同，不能直接比较两次的总用时。

| 样例 | 视觉 | 计时起点与耗时 | 下降 / 抬升最大 TCP 偏差 |
| --- | --- | --- | --- |
| A | 1.10 s | `REQUEST_ACCEPTED` 起 39.91 s | 3.70 / 3.67 mm |
| B | 1.09 s | `MOVING` 起 37.74 s | 3.99 / 8.04 mm |

样例 B 归位后的三组反馈中，最大关节误差约为 0.0038 rad，最大速度约为 0.0048 rad/s。

表中最后一列根据实际运动时的关节反馈计算。另一次预检记录的 0.02 mm 描述的是规划路径偏离直线的程度，不能据此推断机械臂的实际跟踪误差或重复定位精度。

两次抓取都沿用了同机已有的标定，记录中缺少每次的力矩均值，无法按 6.6 复核夹持分类。刷机后的完整断网安装、首次 15 点标定，以及启用新标定后的抓取仍需单独复验。

## 8.3　可选练习

可以选一轮测试整理验收报告，比较两次独立标定的结果，或用现场画面检查夹爪反馈能否反映实际抓取情况。

也可以尝试增加一个目标词。核对 `index.mjs` 中的 `targetNames`、`fetchRequest` 和回复中使用的名称，同步检查 `grasp-object/SKILL.md`。先在无臂模式下分别测试新目标和原来的 `bread`。标定和实机抓取都须由现场教师指导。

# 附录 A　重启后恢复服务

已安装并标定的工位，网页联调用 A、B、C、D，单测相机或视觉只用 B、C。

终端 A 启动 GenieX，等待 `Model ready`。

```bash
bash ~/iq8-geniex/geniex.sh
```

终端 D 启动 Gateway，等待 `[gateway] ready`。

```bash
openclaw gateway run
```

下例在终端 B 启动无臂模式。切换前先结束当前服务。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=false
```

仅测相机时将末行换成 `bash tools/start_rgbd.sh`，标定预演用 `bash tools/start_calibration.sh camera_only:=true`。

正式标定和带臂抓取启动时都会开爪并归位。先按 5.4 或 6.4 检查安全条件再启动，结束时分别按 5.6 或 6.7 归位，切勿直接关闭运控窗口。

终端 C 每个新窗口单独加载环境并检查节点。

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
```

# 附录 B　参考资料

[Dragonwing IQ8](https://www.qualcomm.com/internet-of-things/products/iq8-series) · [QCS8275 器件说明](https://docs.qualcomm.com/doc/80-73475-1/topic/device-description.html) · [VENTUNO Q 规格](https://docs.arduino.cc/hardware/ventuno-q/) · [NPU](https://docs.arduino.cc/tutorials/ventuno-q/npu-guide/) · [GenieX](https://docs.arduino.cc/tutorials/ventuno-q/geniex/) · [ROS 2 入门](https://docs.arduino.cc/tutorials/ventuno-q/getting-started-ros2/) · [RGB-D 感知](https://docs.arduino.cc/tutorials/ventuno-q/ros2-perception-rgbd-cam/)

[Panthera-HT 产品页](https://hightorque.cn/Panthera-HT_Hub/) · Panthera-HT 官方仓库 [Main](https://github.com/HighTorque-Robotics/Panthera-HT_Main)、[SDK](https://github.com/HighTorque-Robotics/Panthera-HT_SDK)、[ROS 2](https://github.com/HighTorque-Robotics/Panthera-HT_ROS2)、[Host](https://github.com/HighTorque-Robotics/Panthera-HT_Host)。查阅 ROS 2 仓库时选 `jazzy` 分支。

离线安装包和校验清单见 [stock-1078](../05-Source-Code-and-Offline-Package/stock-1078/)。可查阅[运控与视觉源码](../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/)、[常驻推理对比](../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/docs/vision-resident-validation.md)和[系统依赖](../06-System-Environment-and-Dependencies/COMPONENTS.md)。

<!-- A3 打印：启用 HTML、CSS 和背景图形，缩放 100%，关闭浏览器自带页眉页脚。 -->
<style>
.iq8-sheet{break-inside:avoid; margin:20px 0;border:2px solid #b8cadd; color:#162e47;font:22px/1.44 "Microsoft YaHei",sans-serif;}
.iq8-sheet .cap{background:#123452;color:white;padding:21px 26px;font-size:22px}
.iq8-sheet .cap strong{display:block;font-size:31px;margin-bottom:6px}
.iq8-sheet .step{display:grid;grid-template-columns:50px 224px 1fr;gap:12px;padding:16px 19px;border-top:1.5px solid #b8cadd;align-items:center}
.iq8-sheet .step:nth-child(even){background:#f0f5fa}
.iq8-sheet .step b{color:#164c7b;font-size:23px}
.iq8-sheet .step i{font:700 21px/40px Arial;text-align:center;background:#1b547c;color:white;border-radius:50%;width:40px}
.iq8-sheet .step.warn{background:#fff2ea}
.iq8-sheet .warn i{background:#ae4218}
.iq8-sheet .warn b{color:#9a3412}
.iq8-sheet .step.ok{background:#e3f6ef}
.iq8-sheet .ok i{background:#13755b}
.iq8-sheet .ok b{color:#126450}
.iq8-sheet .step.note{background:#f0edfb}
.iq8-sheet .note b{color:#57468c}
.iq8-sheet .note i{background:#57468c}
.iq8-sheet .step span{overflow-wrap:normal}
@media print {
@page {
  size: A3 portrait;
  margin: 15mm 17mm 17mm;
  @bottom-center { content: "IQ8   /   " counter(page); font: 12px Arial; color: #546778; }
}
html {font-size:19px}
body{font-family:Arial,sans-serif;margin:0;line-height:1.6;overflow-wrap:anywhere;}
h1,h2,h3{font-weight:700;line-height:1.2;margin:1em 0 .65em;break-after:avoid}
h1{font-size:2.25em}
h2{font-size:1.75em}
h3{font-size:1.5em}
p,ol,ul,pre,table,blockquote{margin:0 0 .55em}
blockquote{padding:0 1em;color:#555;border-left:4px solid #ddd;background:#eee}
img{margin:auto;max-height:1220px;object-fit:contain;max-width:100%;height:auto;display:block}
table{border-collapse:collapse;break-inside:avoid;}
td,th{padding:6px 13px;border:1px solid #ccc;word-break:break-all}
tr{break-inside:avoid}
pre,code{font-family:Consolas,monospace;font-size:85%;background:#f3f3f3;}
pre{padding:12px;white-space:pre-wrap;word-break:break-all;}
pre code{font-size:100%;padding:0}
code{padding:.18em .32em}
li>p{margin:.5em 0} ol,ul{padding-left:2em}
  body { print-color-adjust:exact; -webkit-print-color-adjust:exact; }
  pre, tr, .iq8-sheet { break-inside: avoid; }
  blockquote, p:has(+ pre) { break-after: avoid; }
}
</style>
