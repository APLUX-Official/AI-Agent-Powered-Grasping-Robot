# IQ8 桌面抓取机器人

**中文** | [English](README.md)

本项目在 Arduino VENTUNO Q 上原生运行 Ubuntu 24.04 ARM64 和 ROS 2 Jazzy。操作者在网页发出取物请求，Aurora 相机定位目标，Panthera-HT 机械臂完成抓取、归位和释放。

初次搭建请从[中文实战教程](01-Chinese-Tutorial/IQ8%20桌面抓取机器人——从零开始的边缘智能实战教程.md)开始。只看演示可直接打开[实机视频](07-Video-Demo/iq8-demo.mp4)或[英文网页](02-English-Tutorial/index.html)。请保留各目录的相对位置，网页播放器使用第 07 目录下的视频。

## 材料索引

| 目录 | 内容 |
| --- | --- |
| 01 中文正式教程 | [Markdown](01-Chinese-Tutorial/IQ8%20桌面抓取机器人——从零开始的边缘智能实战教程.md) 和 [A3 PDF](01-Chinese-Tutorial/IQ8%20桌面抓取机器人——从零开始的边缘智能实战教程.pdf)。工位布置与接线见 1.2、2.1、5.1 节，探针安装见 5.5 节。 |
| 02 英文正式教程 | [英文正文](02-English-Tutorial/tutorial.md)、[网页预览](02-English-Tutorial/index.html)和 [Project Hub 投稿信息](02-English-Tutorial/project-hub.md)。 |
| 03 BOM 清单 | [硬件清单与待确认事项](03-BOM-List/IQ8%20硬件BOM清单.xlsx)。用量按一个演示工位统计。 |
| 04 结构图与接线图 | [系统数据流](04-Diagrams-and-Wiring/fig-1-1-system-dataflow.png)、[供电及接线](04-Diagrams-and-Wiring/fig-1-2-hardware-topology.png)和[机械臂描述模型](04-Diagrams-and-Wiring/openclaw_grasp_description/)。 |
| 05 项目源码及离线安装包 | [离线安装包（GitHub Releases）](https://github.com/APLUX-Official/AI-Agent-Powered-Grasping-Robot/releases/latest)、[包内文件校验清单](05-Source-Code-and-Offline-Package/stock-1078/iq8-media-SHA256SUMS.txt)和[随包源码](05-Source-Code-and-Offline-Package/bundled-source/)。 |
| 06 系统环境及依赖 | [组件版本与来源](06-System-Environment-and-Dependencies/COMPONENTS.md)、[APT](06-System-Environment-and-Dependencies/apt-lock.tsv)、[Python](06-System-Environment-and-Dependencies/wheels.tsv) 和 [npm](06-System-Environment-and-Dependencies/npm-versions.tsv) 依赖。`technical-reference` 目录中的开发版插件不参与安装。 |
| 07 视频演示 | [操作与抓取实拍](07-Video-Demo/iq8-demo.mp4)，约 1 分 38 秒。 |
| 08 实物图片 | [工位、接口及探针特写](08-Photos/overview-and-close-ups/)和[抓取前、抬升及释放后的画面](08-Photos/on-device-grasping-process/)。 |

## 从离线包复现

安装以 `05-Source-Code-and-Offline-Package/stock-1078/iq8-media.zip` 为准。主流程使用三个分阶段安装脚本，工作区构建、标定和 Skill 安装另按教程完成。

> **获取离线安装包。** 4.07 GiB 的 `iq8-media.zip` 不直接存放在 Git 仓库中。请从 [Releases](https://github.com/APLUX-Official/AI-Agent-Powered-Grasping-Robot/releases/latest) 下载分卷（`iq8-media.zip.part-00`、`part-01`、`part-02`），放在同一目录后合并还原：
>
> ```bash
> cat iq8-media.zip.part-* > iq8-media.zip
> sha256sum iq8-media.zip   # 期望值：e407b3700056d9723680cefab3dbc3441118890c53bba9f9c6ab891dde689c5a
> ```
>
> 合并后将 `iq8-media.zip` 放到 `05-Source-Code-and-Offline-Package/stock-1078/`，再继续下面的步骤。

1. **准备工位和板卡。** 阅读教程第 1 部分，断电接线。按 2.1 节登录 IQ8，核对系统、账号和局域网地址。
2. **解压和传输。** 在电脑上将 ZIP 解压到其所在的 `stock-1078` 目录。确认能直接看到 `stock-1078/iq8-media/install-iq8-geniex.sh`，保留所有内部归档。按 2.2 节把整个 `iq8-media` 文件夹传到板端 `/home/arduino/`。板端应预留至少 18 GiB 空间。
3. **部署本地模型。** 按 2.3 节用 `install-iq8-geniex.sh` 安装 GenieX 和 Qwen。使用随附完整包时无需再下载模型。启动后检查模型回复。
4. **构建工作区。** 按第 3 部分运行 `install-iq8-motion-vision.sh`，重新登录后执行教程中的 `colcon build` 命令。检查 10 个包构建成功，再验证相机能连续采集同步 RGB-D 图像。
5. **标定与视觉验证。** 首次搭建时，读到 4.4.3 后先按第 5 部分完成本工位的 15 点标定，再回到 4.4.4 做无臂测试。不要沿用其他工位的标定结果。
6. **网页联调。** 按 6.1 节运行 `install-iq8-openclaw.sh`，另行安装 `grasp-object` Skill，完成浏览器配对。先做 6.3 节的无臂测试，确认安全后再按 6.4 节抓取。验收记录见第 8 部分。

> **正式标定和带臂启动会开爪并驱动机械臂归位。** 须由现场授权人员操作或指导。先确认探针已取下、底座牢固、路径清空且急停可用。标定结束按 5.6 节归位，抓取结束按 6.7 节归位。遇险按 6.8 节处置。

## 文件校验与源码查阅

校验清单记录 ZIP 解压后的 8 个文件。使用 Linux 时，在解压后的 `stock-1078/iq8-media/` 内运行以下命令，确认 8 项均通过。

```bash
sha256sum -c ../iq8-media-SHA256SUMS.txt
```

第 05 目录中的 `bundled-source`（随包源码）供查阅，无需另外传到 IQ8。可直接查看[运控与视觉工程](05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/)、[OpenClaw 配置与插件](05-Source-Code-and-Offline-Package/bundled-source/openclaw-course/)、[取物 Skill](05-Source-Code-and-Offline-Package/bundled-source/grasp-object/SKILL.md)和[安装脚本](05-Source-Code-and-Offline-Package/bundled-source/install-scripts/)。模型、运行库和离线依赖由 ZIP 提供。第三方组件的源码及二进制提供范围见[组件版本与来源](06-System-Environment-and-Dependencies/COMPONENTS.md)。
