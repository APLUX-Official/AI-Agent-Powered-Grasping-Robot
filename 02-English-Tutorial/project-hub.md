# Project Hub submission fields

## Title

Build a desktop robot that picks up bread with Arduino VENTUNO Q

## Short description

Run Qwen locally on Arduino VENTUNO Q and use an RGB-D camera and ROS 2 to guide a six-axis arm from a chat request to a grasp.

## Suggested settings

- Skill level — Advanced
- Tags — Robotics, Computer Vision, Edge AI, ROS 2
- Cover — [Workstation photo](media/fig-1-3.jpg)
- Project description — [Full tutorial](tutorial.md)
- Operation video — [Local MP4](../07-Video-Demo/iq8-demo.mp4)

## Devices and components

- Arduino VENTUNO Q (Dragonwing IQ-8275)
- Aurora RGB-D camera with USB 3.0 connection
- Panthera-HT six-axis arm and gripper
- Livelybot USB-to-CAN interface and CAN1 cable
- Board power supply and separate 24 V, 15 A arm supply
- USB data cables, Ethernet cable and local network

## Hardware and tools

- Computer with a browser, ADB, SSH and SCP
- Fixed camera mount, secure arm base and emergency stop
- Rigid calibration probe and calipers
- Bread target for the grasp test

## Software and tools

- Ubuntu 24.04 ARM64, ROS 2 Jazzy and Python 3.12
- IQ8 offline course bundle (stock-1078), Aurora and Panthera SDKs
- GenieX, Qwen3-4B-Instruct-2507, QAIRT, QNN and patched QIR
- OpenClaw, iq8-vision and the grasp-object skill
- GroundingDINO, SAM ViT-B, Open3D and MoveIt 2

## Local review notes — omit from the public post

The local video is in the sibling folder 07-Video-Demo. Before posting, use an approved video host and replace the local reference with the embedded video.

Confirm attribution, redistribution rights and reader access to the source and offline bundle before submitting. Local file paths in Appendix B refer to the course distribution. Supply approved public links in the Code and Documentation fields. Use the translated chat excerpt as an illustration. The command examples retain the original tested language where it affects recognition.
