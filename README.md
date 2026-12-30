# IQ8 Desktop Grasping Robot

[中文](README_zh.md) | **English**

This project runs Ubuntu 24.04 ARM64 and ROS 2 Jazzy natively on an Arduino VENTUNO Q. The operator sends a pick request from a web page, the Aurora camera locates the target, and the Panthera-HT robotic arm performs the grasp, homing, and release.

For first-time setup, start with the [Chinese tutorial](01-Chinese-Tutorial/IQ8%20桌面抓取机器人——从零开始的边缘智能实战教程.md). To just watch the demo, open the [robot video](07-Video-Demo/iq8-demo.mp4) or the [English web page](02-English-Tutorial/index.html). Please keep the relative positions of all folders; the web player uses the video in folder 07.

## Materials Index

| Folder | Contents |
| --- | --- |
| 01 Chinese Tutorial | [Markdown](01-Chinese-Tutorial/IQ8%20桌面抓取机器人——从零开始的边缘智能实战教程.md) and [A3 PDF](01-Chinese-Tutorial/IQ8%20桌面抓取机器人——从零开始的边缘智能实战教程.pdf). Workstation layout and wiring are in Sections 1.2, 2.1, and 5.1; probe installation is in Section 5.5. |
| 02 English Tutorial | [English text](02-English-Tutorial/tutorial.md), [web preview](02-English-Tutorial/index.html), and [Project Hub submission info](02-English-Tutorial/project-hub.md). |
| 03 BOM List | [Hardware list and items to confirm](03-BOM-List/IQ8%20硬件BOM清单.xlsx). Quantities are counted for one demo workstation. |
| 04 Diagrams and Wiring | [System data flow](04-Diagrams-and-Wiring/fig-1-1-system-dataflow.png), [power and wiring](04-Diagrams-and-Wiring/fig-1-2-hardware-topology.png), and [robot description model](04-Diagrams-and-Wiring/openclaw_grasp_description/). |
| 05 Source Code and Offline Package | [Offline installation package (GitHub Releases)](https://github.com/APLUX-Official/AI-Agent-Powered-Grasping-Robot/releases/latest), [package checksum list](05-Source-Code-and-Offline-Package/stock-1078/iq8-media-SHA256SUMS.txt), and [bundled source](05-Source-Code-and-Offline-Package/bundled-source/). |
| 06 System Environment and Dependencies | [Component versions and sources](06-System-Environment-and-Dependencies/COMPONENTS.md), [APT](06-System-Environment-and-Dependencies/apt-lock.tsv), [Python](06-System-Environment-and-Dependencies/wheels.tsv), and [npm](06-System-Environment-and-Dependencies/npm-versions.tsv) dependencies. The development plugin under `technical-reference` is not installed. |
| 07 Video Demo | [Operation and grasping footage](07-Video-Demo/iq8-demo.mp4), about 1 min 38 s. |
| 08 Photos | [Workstation, ports, and probe close-ups](08-Photos/overview-and-close-ups/) and [before grasp, lifted, and after release](08-Photos/on-device-grasping-process/). |

## Reproducing from the Offline Package

Installation is based on `05-Source-Code-and-Offline-Package/stock-1078/iq8-media.zip`. The main flow uses three staged installation scripts; workspace build, calibration, and Skill installation are done separately as described in the tutorial.

> **Downloading the offline package.** The 4.07 GiB `iq8-media.zip` is not stored in the Git repository. Download the split parts (`iq8-media.zip.part-00`, `part-01`, `part-02`) from [Releases](https://github.com/APLUX-Official/AI-Agent-Powered-Grasping-Robot/releases/latest), place them in the same folder, and reassemble the ZIP:
>
> ```bash
> cat iq8-media.zip.part-* > iq8-media.zip
> sha256sum iq8-media.zip   # expected: e407b3700056d9723680cefab3dbc3441118890c53bba9f9c6ab891dde689c5a
> ```
>
> Then put `iq8-media.zip` into `05-Source-Code-and-Offline-Package/stock-1078/` before following the steps below.

1. **Prepare the workstation and board.** Read Part 1 of the tutorial and wire everything with the power off. Log in to IQ8 per Section 2.1 and verify the system, account, and LAN address.
2. **Extract and transfer.** On your computer, extract the ZIP into the `stock-1078` folder where it resides. Confirm you can directly see `stock-1078/iq8-media/install-iq8-geniex.sh`, and keep all internal archives. Per Section 2.2, transfer the entire `iq8-media` folder to `/home/arduino/` on the board. Reserve at least 18 GiB of free space on the board.
3. **Deploy the local model.** Per Section 2.3, use `install-iq8-geniex.sh` to install GenieX and Qwen. No additional model download is needed when using the included full package. After startup, check the model reply.
4. **Build the workspace.** Per Part 3, run `install-iq8-motion-vision.sh`, log in again, and run the `colcon build` command from the tutorial. Verify that 10 packages build successfully, then verify the camera can continuously capture synchronized RGB-D images.
5. **Calibration and vision verification.** For first-time setup, after reading Section 4.4.3, complete the 15-point calibration for this workstation per Part 5 first, then return to Section 4.4.4 for the arm-free test. Do not reuse calibration results from other workstations.
6. **Web integration.** Per Section 6.1, run `install-iq8-openclaw.sh`, install the `grasp-object` Skill separately, and complete browser pairing. Do the arm-free test in Section 6.3 first; only proceed to grasping per Section 6.4 after confirming safety. Acceptance records are in Part 8.

> **Formal calibration and arm-enabled startup open the gripper and drive the arm to its home position.** They must be operated or supervised by authorized on-site personnel. First confirm the probe has been removed, the base is secure, the path is clear, and the emergency stop is available. After calibration, home the arm per Section 5.6; after grasping, home it per Section 6.7. In an emergency, follow Section 6.8.

## File Verification and Source Code Review

The checksum list records the 8 files after extracting the ZIP. On Linux, run the following command inside the extracted `stock-1078/iq8-media/` and confirm all 8 items pass.

```bash
sha256sum -c ../iq8-media-SHA256SUMS.txt
```

The `bundled-source` folder in Directory 05 is provided for review and does not need to be transferred to IQ8 separately. You can directly view the [motion control and vision project](05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/), [OpenClaw configuration and plugin](05-Source-Code-and-Offline-Package/bundled-source/openclaw-course/), [pick Skill](05-Source-Code-and-Offline-Package/bundled-source/grasp-object/SKILL.md), and [installation scripts](05-Source-Code-and-Offline-Package/bundled-source/install-scripts/). Models, runtimes, and offline dependencies are provided by the ZIP. For the source and binary distribution scope of third-party components, see [Component Versions and Sources](06-System-Environment-and-Dependencies/COMPONENTS.md).
