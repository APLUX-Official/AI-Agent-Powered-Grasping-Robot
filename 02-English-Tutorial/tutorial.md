# Build a desktop robot that picks up bread with Arduino VENTUNO Q

Ask the robot to pick up bread. A local language model checks the request, an RGB-D camera finds the loaf, and a six-axis arm reaches down to pick it up. You'll need a working knowledge of Python and the Linux command line, plus the IQ8 course bundle described in Section 2.2.

**First setup:** Work through Section 4.4.3, calibrate the camera in Part 5, then return to Section 4.4.4 to check the grasp pose. **Already installed and calibrated?** Start at Section 4.4.4, then try a grasp in Part 6.

Each hands-on section includes the commands to reload the environment after a reboot. Appendix A collects the service startup commands.

[Watch the robot in action](../07-Video-Demo/iq8-demo.mp4)

# 1. Hardware and safety

## 1.1 How the robot picks a target

When you send a request from the browser, OpenClaw asks Qwen whether you want the robot to fetch something. The plugin sends the target word `bread` to the vision node. It locates the loaf in a color image and uses the matching depth image to calculate a grasp pose, the position and orientation of the gripper. Together, the two images form an RGB-D frame. The arm node asks the planner for a path and moves only if planning succeeds.

![Figure 1-1. How a request reaches the arm and how status returns to the browser](media/fig-1-1.png)

We use an Arduino VENTUNO Q (Dragonwing IQ-8275, QCS8275-AA), called **IQ8** throughout this guide. It runs Ubuntu 24.04 ARM64 and ROS 2 Jazzy. Check the board name before flashing it. A UNO Q image is for a different board.

## 1.2 Set up the bench

Secure the Panthera-HT arm base and fix the Aurora camera where it can see the entire pick area. Fit the gripper and set out the calibration probe, Livelybot interface board and separate power supplies.

The first six angles in the motor feedback correspond to the arm joints. The seventh is the gripper, which opens to 82 mm. The arm's 3.5 kg rating is a static limit. Assess the allowable load for motion separately.

> **Disconnect power before wiring.** Connect the arm's CAN cable to CAN1 on the Livelybot board. Leave the IQ8 CAN-FD terminal unused. Use the 24 V, 15 A arm supply only for the arm.

Use separate IQ8 USB ports for the camera and interface board. The camera requires USB 3.0. Connect your computer and IQ8 to the same LAN and have a USB-C data cable ready.

![Figure 1-2. Power and data connections for the IQ8, camera and arm](media/fig-1-2.png)

![Figure 1-3. The Panthera-HT, gripper and Aurora camera above the work surface](media/fig-1-3.jpg)

## 1.3 Assign a terminal to each task

Unless a step says **on your computer**, run commands on IQ8 as `arduino`. Open web pages on your computer.

Open four Bash sessions on the same IQ8. Keep **A** for GenieX and **D** for the Gateway. Use **B** for one service at a time — camera, calibration or grasping. Keep each service terminal open while you need it.

Use **C** for checks and requests. To listen and send at the same time, open separate sessions such as C1 and C2 and load the environment in each one.

## 1.4 Before you move the arm

An authorized operator must perform or directly supervise power-up, probe installation, hand-guided data collection, startup with motion enabled and homing. Check the base and emergency stop, clear loose cables and obstacles, and keep everyone outside the arm's reach.

> **Expect motion at startup.** In arm mode the gripper opens first, then the arm moves to its starting pose (HOME). Remove the calibration probe before grasping.

Keep your hands out of the workspace during motion. If anything goes wrong, stop sending requests, alert the operator and follow Section 6.8. Quitting the program or cutting power can cause the arm to drop. Before adjusting the gripper or freeing a stuck object, make sure neither the arm nor the gripper can move unexpectedly.

# 2. Connect to IQ8 and run Qwen

Install `adb`, `ssh` and `scp` on your computer before the first connection. If GenieX is already installed, go to the service startup command in Section 2.3 after a reboot.

## 2.1 Power up and sign in

With power disconnected, wire the board as shown below. Use USB-C PD (9–20 V) or VIN (7–24 V). A 5 V-only USB-C supply cannot boot IQ8. For heavy workloads, use a supply rated at 60 W or more.

![Figure 2-1. Camera, arm interface and power connections on IQ8](media/fig-2-1.jpg)

Connect the USB-C data cable and Ethernet cable, then power on IQ8. On your computer, check the device, network address and password status in that order.

```text
adb devices -l
adb shell ip -br -4 addr
adb shell passwd -S arduino
```

Look for `device` in the first result. If it says `unauthorized`, approve the connection on IQ8. If the list is empty, check the cable, driver and USB mode.

Replace `192.168.128.203` throughout this guide with the LAN IPv4 address from the second command.

The third command reports `P` if a password is set or `NP` if it is missing. Run `adb shell` on your computer to enter IQ8. For `NP`, run `passwd` first.

Generate any missing SSH host keys and check whether SSH is listening.

```bash
sudo ssh-keygen -A
systemctl is-active ssh.socket
```

Only if `ssh.socket` reports `failed`, clear the failure and start the service.

```bash
sudo systemctl reset-failed ssh.service ssh.socket
sudo systemctl start ssh.socket
sudo systemctl daemon-reload
```

On IQ8, record the ED25519 fingerprint beginning with `SHA256:`. Run `exit` to return to your computer before connecting over SSH.

```bash
ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub
exit
```

```text
ssh arduino@192.168.128.203
```

On first login, compare the SSH fingerprint with the one you read over USB. Only if they match, type `yes` and enter your password.

If you see `REMOTE HOST IDENTIFICATION HAS CHANGED`, verify the fingerprint again from your computer with `adb shell ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub`. Remove the old record and reconnect only after confirming that the board was replaced or reflashed and the two new fingerprints match.

```text
ssh-keygen -R 192.168.128.203
ssh arduino@192.168.128.203
```

For a timeout, check Ethernet and the IP address. For a refused connection, check `adb shell systemctl status ssh.socket` and read the logs with `adb shell journalctl -b -u ssh.service -n 20 --no-pager`.

### Other ways to sign in

To use an SSH key, locate `~/.ssh/id_ed25519.pub` on your computer. If you have no key pair, generate one with `ssh-keygen -t ed25519`. Keep the private key on your computer.

Sign in to IQ8 with your password and open the authorized keys file as shown below. Paste the entire public key line, save and reconnect.

```bash
mkdir -p ~/.ssh
chmod 700 ~/.ssh
nano ~/.ssh/authorized_keys
```

For a local desktop, connect an HDMI display, USB keyboard and mouse to IQ8. For VNC, connect IQ8 to the network, install the following packages and set an eight-character password.

```bash
sudo apt install --no-install-recommends x11vnc xvfb xfce4 xfce4-terminal
x11vnc -storepasswd
```

Start a separate desktop on IQ8. Connect your VNC client to port `5901` on IQ8. When finished, run `sudo systemctl stop iq8-vnc` on IQ8.

```bash
sudo systemd-run --unit=iq8-vnc --collect --uid=arduino --setenv=HOME=/home/arduino \
  xvfb-run -a -s '-screen 0 1440x900x24' dbus-run-session -- bash -c '
    startxfce4 &
    exec x11vnc -rfbport 5901 -rfbauth "$HOME/.vnc/passwd" -forever -shared -no6
  '
```

## 2.2 Transfer the offline bundle

In terminal C on IQ8, check the OS, architecture and group membership.

```bash
grep '^VERSION_ID=' /etc/os-release
dpkg --print-architecture
id -nG
```

Expect `24.04` and `arm64`. If any of `video`, `dialout` or `fastrpc` is missing, run the following command, then sign out and back in.

```bash
sudo usermod -aG video,dialout,fastrpc "$USER"
```

On your computer, open `05-Source-Code-and-Offline-Package/stock-1078/` and extract [iq8-media.zip](../05-Source-Code-and-Offline-Package/stock-1078/iq8-media.zip) into that directory. Check that the installers are directly under `stock-1078/iq8-media/`. Leave the `.tar.gz` files packed. Run the transfer from `stock-1078/`. Choose **one** transfer command, the first for SSH or the second for USB.

```text
scp -r iq8-media arduino@192.168.128.203:/home/arduino/
adb push iq8-media /home/arduino/
```

Back in C, check that the scripts and archives sit directly inside `iq8-media/` without an extra directory level. Check space on the partitions containing your home directory and `/var/tmp`. Allow at least 18 GiB of free space.

```bash
ls -lh /home/arduino/iq8-media
df -h ~ /var/tmp
```

## 2.3 Install and start GenieX

The full bundle includes Qwen. For the first installation, run this in A.

```bash
cd /home/arduino/iq8-media
bash install-iq8-geniex.sh geniex-ff36b81-arm64-stock-1078.tar.gz
```

If you [downloaded Qwen3-4B-Instruct-2507 v0.66.0 for QCS8275 (w4a16) separately][qwen-archive], skip the full-bundle command above. Extract the model, rename the folder that directly contains `part1_of_4.bin` and `tokenizer.json` to `qwen-model`, and put it inside `iq8-media/`. Install with the following commands.

[qwen-archive]: https://qaihub-public-assets.s3.us-west-2.amazonaws.com/qai-hub-models/models/qwen3_4b_instruct_2507/releases/v0.66.0/qwen3_4b_instruct_2507-geniex_qairt-w4a16-qualcomm_qcs8275.zip

```bash
cd /home/arduino/iq8-media
bash install-iq8-geniex.sh geniex-runtime-ff36b81-arm64-stock-1078.tar.gz \
  ~/iq8-geniex /home/arduino/iq8-media/qwen-model
```

After `Installed GenieX and Qwen` appears, start the service in A. After a reboot, this is the only GenieX command you need.

```bash
bash ~/iq8-geniex/geniex.sh
```

Leave A open until you see `Model ready`. The first load took 21–40 seconds on our bench. By default the idle model stays loaded for 86400 seconds. Set `GENIEX_KEEPALIVE` to change this.

In C, ask the model to reply with just the word READY.

```bash
curl -sS --fail-with-body http://127.0.0.1:18181/v1/chat/completions \
  -H 'Content-Type: application/json' \
  -d '{"model":"qualcomm/Qwen3-4B-Instruct-2507",
       "messages":[{"role":"user","content":"Reply with exactly READY"}],
       "temperature":0,"max_tokens":16}'
```

Check that `content` in the JSON response reads `READY`. Omit `:w4a16` from the model name. Keep the LAN connection and repeat the test with internet access disconnected.

For HTTP 500, save the response and logs from A. Check that only one instance uses port `18181`. If a runtime library is missing, check that both links below point to libraries in the same directory.

```bash
ls -l ~/iq8-geniex/runtime/usr/lib/aarch64-linux-gnu/lib{atomic,OpenCL}.so.1
```

GenieX runs Qwen on the Hexagon NPU through QAIRT and QNN. The w4a16 model uses 4-bit weights and 16-bit activations.

You can leave GenieX off for Parts 3–5.

![Figure 2-2. How a local text request reaches Qwen](media/fig-2-2.png)

# 3. Build the ROS 2 workspace

## 3.1 Install the native dependencies

Run the drivers, SDKs, inference tools, ROS 2 nodes and course services directly on IQ8 under Ubuntu 24.04 ARM64 and ROS 2 Jazzy. Do not use Docker or Podman. If a vendor only supplies x86 or Humble binaries, obtain the source and port it to the board. Cross-distribution messaging cannot replace that port.

Use a regular account with `sudo` privileges. Before the first installation, check that `~/iq8-openclaw-dev` does not already exist.

```bash
cd /home/arduino/iq8-media
bash install-iq8-motion-vision.sh motion-vision-ff36b81-arm64-noble.tar.gz
```

The offline installer sets up dependencies, Panthera SDK source, patched QIR and camera device rules. It also creates a Python 3.12 virtual environment named `.venv`.

If you see `No downgrade will be performed`, send the conflicting package names, versions and log to the maintainer. Avoid forcing a downgrade.

## 3.2 Build and check the linked libraries

Sign back in to IQ8 after installation and open B. Load Jazzy, the virtual environment and the QIR paths, then build the workspace.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
colcon build --symlink-install --cmake-args \
  -DPython3_EXECUTABLE="$PWD/.venv/bin/python3"
```

Look for `Summary: 10 packages finished`. If the build fails, start with the first error in the log. After a successful build, check which inference library the QNN extension loads.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
ldd "$(find install/openclaw_grasp_qnn -name '_openclaw_qnn*.so' -print -quit)" \
  | grep libqrb_inference_manager
```

`libqrb_inference_manager.so.0` should resolve to `~/iq8-openclaw-dev/.iq8-runtime/qir-install/lib/`. Otherwise check `offline/env.bash`, the full `ldd` output and the QIR path in `CMakeCache.txt`.

In Figure 3-1, `request_grasp.py` publishes the target word on `/grasp/request` and listens for `REQUEST_ACCEPTED` on `/vision/status`. ROS 2 calls each publish-and-subscribe channel a topic.

To get a frame, the vision node calls a service, `/camera/capture_rgbd`, and waits for a matching image pair. It publishes the pose directly on `/vision/grasp_target`. The coordinator only aggregates status.

![Figure 3-1. ROS 2 nodes, topics and service calls](media/fig-3-1.png)

## 3.3 Test the camera

If the workspace is already built, start here. Connect Aurora over USB 3.0, remove the protective film and close any program using the camera. Start the camera service in B and keep the window open.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_rgbd.sh
```

In C, check the Python path and capture dependencies, then inspect topics and frame rate.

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

`which python3` should point to the workspace's `.venv/bin/python3`. Look for `capture dependencies ok` and topics for color, depth and camera intrinsics. Once the color frame rate updates continuously, press `Ctrl+C` in C to stop measuring.

Keep B running for Section 4.1. If you stop here, press `Ctrl+C` in B to close the camera service.

# 4. Locate the loaf in 3D

Use a live Aurora camera with arm control off. Frame capture needs neither calibration nor GenieX or OpenClaw. You'll need the calibration file for the pose check in Section 4.4.4.

In a fresh terminal C, load the virtual environment and libraries with `offline/env.bash`, followed by ROS 2 and the workspace. B and C both use domain 74 and local discovery. Later, `source ./setup.bash` replaces lines 3 and 4 below.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source tools/ros_environment.sh
openclaw_source_ros_environment "$PWD"
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## 4.1 Capture and verify RGB-D frames

Connect just one Aurora. If the camera service from Section 3.3 is still running, skip this step. Otherwise start it in B.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_rgbd.sh
```

Center the loaf in the image with some tabletop visible on every side. In C, check Python and the dependencies in `.venv`, then capture for ten seconds.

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

Open `capture.json`. Check that `paired_frames ≥ 2` and `paired_fps > 0`. In each pair, `color_stamp_ns` and `depth_stamp_ns` must match and be nonzero. Capture again to confirm the timestamps advance.

Open `rgb.png` for color. The raw `depth.png` stores millimeters as 16-bit integers and may look black. Check for nonzero depth pixels and compare the dimensions with the color image and the intrinsics record. Generate `depth_view.png` below to compare outlines. Always measure depth from the raw file.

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

![Figure 4-1. Color frame](media/fig-4-1.png)

![Figure 4-2. False-color depth from the same frame pair](media/fig-4-2.png)

`aurora_node` requests 640 × 400 at 12 fps with a depth range of 150–4000 mm. The driver requires identical hardware timestamps within a pair and reports an error if it goes over two seconds without a complete pair.

`camera_node` pairs incoming images within a 50 ms window and caches intrinsics separately. The capture service requires a pair received within the last second and positive focal lengths `fx` and `fy`.

Keep B running. Run the whole block in C, then repeat the last two lines twice. Pause briefly between calls so the camera can deliver a fresh frame.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 service call /camera/capture_rgbd \
  openclaw_grasp_interfaces/srv/CaptureRgbd '{}'
```

All three calls should report `success=True`. Within each pair the timestamps should match, and `captured_at` should increase across calls. Otherwise check `/camera/status`, the first error in B, USB and competing camera users. Press `Ctrl+C` in B to release the camera when done.

## 4.2 Convert a pixel to camera coordinates

Pick a pixel on the loaf. Record its column u and row v. To locate it in 3D, you need its depth and the camera intrinsics. Skip pixels with zero depth.

Arrange `camera_info.k` from `capture.json` row by row into a 3 × 3 matrix K. The focal lengths `fx` and `fy` are K[0,0] and K[1,1]. The principal point `cx`, `cy` is at K[0,2] and K[1,2]. The following equations give coordinates in meters.

```text
Z = depth_mm / 1000
X = (u - cx) × Z / fx
Y = (v - cy) × Z / fy
```

Looking out from the camera, X points right, Y down and Z forward. A depth of 552 mm means `Z = 0.552 m` along the optical axis. The straight-line distance to the optical center is `√(X² + Y² + Z²)`.

## 4.3 Detect the loaf and isolate its outline

![Figure 4-3. From a color image and a depth map to a grasp pose](media/fig-4-3.png)

With the prompt `bread .`, GroundingDINO produces 900 candidate boxes. The vision node filters and sorts them, then takes the first box with a score of at least 0.50.

The box usually includes some tabletop. SAM ViT-B takes the image and box and produces a 160 × 160 score map. The program enlarges the map, removes padding and restores the original dimensions. Pixels scoring above zero form the object mask. Processing stops if the mask contains fewer than 100 pixels.

`qnn_segmentation.py` reuses three QNN models for detection, encoding and decoding. If the first inference reports `Input tensor 5 data type is not supported!`, check `qir-bool8.patch`, the QIR library path and the model versions. Our bench used QAIRT `2.49.0-0ubuntu1~bpo24.04.2` and patched QIR `000e897`.

## 4.4 Calculate and verify the grasp pose

### 4.4.1 Transform the point cloud

Back-project every pixel with valid depth inside the mask to obtain a cloud of points on the loaf. With at least 22 points, the program removes statistical outliers using Open3D (`nb_neighbors=20`, `std_ratio=2.0`).

To move from the camera frame to the arm base frame `base_link`, use `P_base = R · P_camera + t`. Part 5 determines the rotation matrix R and translation vector t.

In `active.yaml`, `camera_to_robot` contains three translations in meters followed by xyz Euler angles in radians. The six values must not all be near zero.

Only points above the table survive this step, so `z > table_height_robot`. The table height must be a finite value in meters.

### 4.4.2 Choose where to close the gripper

The medians of the remaining X and Y coordinates give the horizontal center. For height, keep points between the 25th and 75th percentiles of X. This middle band must contain at least 20 points. The 75th percentile of their Z values gives the closing height.

The gripper starts its descent 0.10 m above the highest point of the object. This includes a 0.02 m margin and a 0.08 m approach. The full descent also covers the distance from the top of the loaf to the closing height.

Both poses share the same horizontal coordinates and gripper orientation. Changing `grasp_offset` shifts both poses.

Tool X points along the gripper's approach axis and tool Y along the closing direction. At a 75° approach angle the gripper tilts 15° from vertical, yet still descends vertically along base Z. In a top grasp, the gripper orientation stays fixed as the cloud's principal axis changes.

### 4.4.3 Read the target message

`vision_node` publishes a `GraspTarget` on `/vision/grasp_target`. The final pose is `grasp_pose` and the approach pose is `pre_grasp_pose`. Positions use meters and orientations use quaternions `(x, y, z, w)`. The message carries the camera timestamp and the detection score in `confidence`.

A target message means vision found a pose. The planner still needs to check reachability, joint limits and collisions.

### 4.4.4 Test vision with arm control off

**First setup:** Complete Part 5 now, then return here. You need `src/openclaw_grasp_calibration/calibration_data/active.yaml` from this bench. Never use an empty file or copy extrinsics from another setup.

Stop other camera services. Start no-arm mode in B. Open C1, C2 and C3 for status, target messages and requests respectively.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=false
```

In C1, list the nodes and listen for vision status. Expect `aurora_node`, `camera_node`, `vision_node` and `grasp_coordinator_node`. If `arm_node` or `trajectory_planner` appears, stop the test and investigate.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
ros2 topic echo /vision/status
```

In C2, subscribe before sending a request. The vision node publishes only when it has a target.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /vision/grasp_target --once
```

Once both listeners are ready, send one request from C3.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/request_grasp.py --target bread --timeout 10
```

Acceptance in C3 means processing may still be underway. The `--timeout 10` option only limits the wait for readiness and acceptance. Before sending another request, wait for `TARGET_READY` or `ERROR` in C1. A successful run looks like this.

```text
REQUEST_ACCEPTED: bread
DETECTING: bread
TARGET_READY: bread, vision time 1.21 s
```

Open the matching `dino_*.jpg` and `sam_*.jpg` in `/tmp/grab_debug/`. Does the green box enclose the loaf? Does the red mask spill onto the table or nearby objects?

![Figure 4-4. Detection box](media/fig-4-4.jpg)

![Figure 4-5. Segmentation mask for the same request](media/fig-4-5.jpg)

In C2, check `header.frame_id=base_link`, `target_name=bread`, `suggested_gripper_position=0.0` and `confidence`. Both positions use meters. Expect equal orientation quaternions and a pre-grasp point directly above the grasp point. Check calibration first if the grasp lands below the table or well off the loaf.

**In no-arm mode only**, try `zebra` to see what happens when the object is absent. Command-line requests bypass the plugin vocabulary, so the result depends on the scene. Press `Ctrl+C` in B and any remaining listeners when done.

# 5. Calibrate the camera with 15 points

At each of 15 positions, record the same probe tip in two coordinate frames, the camera and the arm base.

Follow the site shutdown procedure for any grasp or camera service. Check that the camera and serial port are free. Run calibration in B and check serial and motor feedback in C. Load the environment each time you open C.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source tools/ros_environment.sh
openclaw_source_ros_environment "$PWD"
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

## 5.1 Wire and power the arm

Have the operator secure the base and check motor zero positions, DIP switches, power and the emergency stop. Students must leave assembly and mains wiring to qualified staff.

With power off, connect the arm to CAN1 (slave arm) on the Livelybot board and connect the board to IQ8 over USB. Use the separate 24 V, 15 A supply for the arm.

![Figure 5-1a. Livelybot connections for one arm](media/fig-5-1a.jpg)

![Figure 5-1b. Both buttons lit on the reference board](media/fig-5-1b.jpg)

Both buttons in Figure 5-1b are lit. Check the instructions supplied with your board revision. Stop if the connectors differ or you cannot confirm the motor enable state.

> **Emergency procedure.** For uncontrolled motion, unexpected closing, unusual noise, odor, smoke or tangled cables, immediately follow the site's emergency stop or power isolation procedure to cut arm power. Alert the operator. Never block motion by hand, unplug USB first or repeatedly cycle power.

## 5.2 Check serial and motor feedback

List serial devices in C. Find the name containing `usb-Livelybot_Livelybot_Communication_Board_` and ending in `-if00`.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ls -l /dev/serial/by-id/
```

Record the full path under `/dev/serial/by-id/` and open the motor configuration file.

```bash
nano ~/iq8-openclaw-dev/config/6dof_Panthera_params1.yaml
```

Set `robot.serial_port` to that path. The serial number below is an example. Preserve indentation and leave every other field unchanged, including the spelling of `Seial_baudrate: 4000000`.

```yaml
  serial_port: "/dev/serial/by-id/usb-Livelybot_Livelybot_Communication_Board_2024051701-if00"
```

Press `Ctrl+O`, Enter, then `Ctrl+X`. Read motor feedback in C. The script asks the board for seven motors and sends no motion commands.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/read_arm_state.py
```

Check the CAN1 firmware version, then the seven angles for J1–J6 and the gripper. All seven fault codes must be zero. The script prints the full set of angles once and continues publishing the first six joints.

Press `Ctrl+C` to release the port. If feedback is missing, angles look wrong or a fault code is nonzero, stop before calibration. Verify the device path and have the operator check power, motor enable and DIP switches.

### If the serial port is busy (maintainers)

Identify the process with `sudo fuser -v /dev/serial/by-id/<device-name>`. Shut down any previous driver normally.

If Arduino Router owns the port, run `systemctl cat arduino-router.service`. Only if `ExecStart` incorrectly uses Livelybot `if00`, move the Router to Arduino `if01` as follows.

```bash
ls -d /dev/serial/by-id/usb-Arduino_Arduino_Generic_board_*-if01
sudo mkdir -p /etc/systemd/system/arduino-router.service.d
sudo nano /etc/systemd/system/arduino-router.service.d/override.conf
```

Replace the example path after `--serial-port` with the full path you found. If a `[Service]` section exists, replace only its startup entry. Keep the empty `ExecStart=` to clear the previous command.

```ini
[Service]
ExecStart=
ExecStart=/usr/bin/arduino-router --unix-port /var/run/arduino-router.sock --serial-port /dev/serial/by-id/usb-Arduino_Arduino_Generic_board_<local-serial-number>-if01 --serial-baudrate 115200
```

Save, reload and check the service.

```bash
sudo systemctl daemon-reload
sudo systemctl restart arduino-router.service
systemctl is-active arduino-router.service
systemctl show arduino-router.service -p ExecStart --value
```

Confirm `active` and an Arduino `if01` startup path. Run `python3 tools/read_arm_state.py` again. Feedback checks, calibration and grasping need exclusive access to the serial port.

## 5.3 How the two frames line up

This is an eye-to-hand setup. The camera sits outside the arm. Keep the camera and arm base fixed throughout calibration.

The camera uses the tip pixel and its depth to reconstruct a 3D point. On the arm side, forward kinematics gives the nominal tool center point (TCP) pose from the joint angles. Add the measured probe length L along tool X to get `p_tip = p_nominal + R_tool · [L, 0, 0]ᵀ`.

Both readings describe the same point only if the probe stays still. That's why the program checks it again after freezing the image.

## 5.4 Rehearse, then start calibration

Check that all planned points are visible. Remove reflective objects and obstructions. Prepare a rigid probe and a measuring tool, and locate the nominal TCP. The gripper opens on startup. Wait for homing to finish before fitting the probe.

In B, rehearse selecting a pixel and reading depth in camera-only mode. The arm stays off and calibration cannot be activated.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_calibration.sh camera_only:=true
```

Open the full link from B in your computer's browser, `http://<IQ8 IP>:8080/#<operator_key>`. Without the key the page is read-only. Keep the link and screenshots private. If no link appears, check the LAN and restart the service.

On `Camera-only check`, click `Freeze`, select a point and click `Confirm tip`. Compare your click with the depth sample location and the millimeter reading. For odd depths, check exposure and missing depth data, then use `Reposition and recapture`.

Use `Ctrl+C` only to exit the camera-only rehearsal. To leave via the browser, click `Cancel` and `Close session`, then wait for B to exit.

> **Full calibration starts arm motion immediately.** Remove the probe, clear the path and check the emergency stop. The operator must be ready to support the arm before the joints release. Only then run the following in B.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_calibration.sh
```

The gripper opens to 1.8 rad and all six joints return to zero (HOME). Wait for `IDLE: 已归位，夹爪已完全打开` (“Homed, gripper fully open”) and a stationary arm. Open the full link from this launch.

## 5.5 Mount the probe and collect points

Use Figure 5-2 to identify the seating point and measurement reference. For desktop samples, let the tip just touch the table as in Figure 5-3.

![Figure 5-2. Measure the probe extension](media/fig-5-2.jpg)

![Figure 5-3. Touch the tabletop with the tip](media/fig-5-3.jpg)

Plan all 15 positions first. Spread points 1–8 across the left, right, front, back and center of the table. For points 9–12, raise the tip 80–120 mm above the table. Vary both height and horizontal position.

Fit the rotation and translation with the first 12 points. Reserve two new table points and one new raised point for independent validation. If a capture fails, retry that point as shown in step 05.

![Figure 5-4. Collect, fit and validate 15 points](media/fig-5-4.png)

Mount the probe on the calibration page and use one measured length for all 15 points.

1. At `Mount the calibration probe`, center the probe, keep fingers clear and click `Close gripper`. The gripper closes toward 0.0 rad at 0.20 rad/s with a torque limit of 0.50 N·m.
2. Check that the probe is secure. Measure from the nominal TCP to the tip along the tool axis. Enter the distance in `Extra probe length (mm)`. It must be above 0 and at most 1000 mm. Recheck the length saved in `probe.yaml` at the next calibration.
3. **Support the arm before clicking `Confirm length and release joints`.** Once the joints release, guide the probe by hand.

![Figure 5-5. The probe mounting prompt in the calibration interface](media/fig-5-5.jpg)

Repeat the sequence below for each point. Support the arm and probe before every joint release. Stay clear during automatic motion.

1. In `TEACH_MODE`, move the tip to the requested position. Once it is still and clearly visible, click `Freeze`. The program holds the pose and reads the TCP and synchronized frames. If the camera is still starting, it retries every 0.2 seconds for up to 30 seconds.
2. Click the tip in the frozen image. Yellow marks your click and red marks the sampled depth. They may differ because the program searches within ±4 px for at least three connected pixels whose depths differ by at most 30 mm. Use `Clear selection` for a misplaced click or `Reposition and recapture` for invalid depth.
3. Hold still and click `Confirm tip`. The two tip readings must agree within 2 mm. **Keep supporting the arm. The joints may release after confirmation.** For `TCP moved`, `TCP check failed` or `Capture failed`, support the arm, reposition and retry. Wait for `[ACCEPT]` before moving on.

If the probe length was wrong, restart at point 1. To leave early, support the arm and click `Cancel`. At `Session cancelled`, check the joint state and whether the probe is still held. Automatic return is not guaranteed after cancellation. Wait for the operator to secure the arm before clicking `Close session`.

If `Calibration stopped` appears, check the terminal error and hardware state first. Leave cables and power connected.

Look in `~/iq8-openclaw-dev/src/openclaw_grasp_calibration/calibration_data/sessions/<timestamp>/` for color and depth images by point number. `progress.json` tracks collection and `session.json` stores validation results.

## 5.6 Validate, activate and return home

The program fits a rigid transform to the first 12 pairs. It converts each camera point to base coordinates and measures the distance to the arm reading. Points with residuals of 20 mm or less are inliers. The program refits using these inliers. Table height is the median base Z of the eight table samples used for fitting.

Even 15 samples can fail if they cluster together. You need at least ten inliers, including seven on the table and three raised. Table inliers must span at least 0.15 m in X and 0.10 m in Y, with a second singular value of at least 0.05 m for their planar distribution. Median Z must differ by at least 0.06 m between groups. If coverage fails, redistribute the points.

For the three held-out points, mean error must be at most 10 mm, maximum error at most 20 mm and maximum absolute height error at most 10 mm. Any failure gives `Activation unavailable`.

Click `Activate calibration` to write a passing result to `calibration_data/active.yaml`. Choose `Finish without activating` to keep the previous calibration.

Activation backs up the old file in `calibration_data/backups/` and resets `grasp_offset` to zero. Recheck any previous adjustments. Recalibrate after replacing or moving the camera or shifting the arm base.

Return the arm safely regardless of validation or activation. At `Prepare for automatic return`, follow the prompt to catch the probe. Clear the path and check the emergency stop before clicking `Release probe and return home`.

`/arm/finish_calibration` checks for at least 0.15 rad of clearance from each joint limit (`calibration_return_limit_margin_rad`). It then checks planning and inverse kinematics for a vertical lift of 0.08 m (`calibration_return_lift_m`). On success the gripper opens, the arm lifts and returns to HOME, and the page shows `RETURNED_HOME`.

At `Manual return required`, **support both arm and probe first**, then click `I am supporting the arm and probe`. The gripper opens and the joints disengage. The operator must support the arm continuously while slowly guiding it HOME. Click `Confirm manual return complete` and check for `MANUAL_RETURN_DONE`.

Check that motion has stopped, the probe is out and the arm cannot drop on exit. Click `Close session`. Wait for the calibration process in B to exit before starting the grasp service.

After first activation, return to Section 4.4.4 for the no-arm vision test.

# 6. Pick up bread from a browser request

After calibration, remove the probe and test the browser and vision with arm control off. When both pass, ask the instructor to clear the arm for motion. Direct ROS requests from C need neither A nor D.

## 6.1 Install and start OpenClaw

Check that the ROS workspace is installed and `~/iq8-openclaw` does not yet exist. Run `ip -br -4 addr` and verify exactly one global IPv4 address on `end0`. Install the Gateway, plugin and grasp skill in C.

```bash
cd /home/arduino/iq8-media
bash install-iq8-openclaw.sh openclaw-ff36b81-arm64-stock-1078.tar.gz
source ~/.bashrc
openclaw skills install /home/arduino/iq8-media/grasp-object
openclaw skills info grasp-object
```

The last command should show `grasp-object` as `Ready`. Without `SKILL.md`, a message naming an object prompts installation and sends no grasp request.

When troubleshooting, distinguish the plugin's ROS workspace `~/iq8-openclaw-dev` from the skill installation under `~/iq8-openclaw/state/workspace`.

After installation or a reboot, start GenieX in A and wait for `Model ready`. Skip this if it is already running.

```bash
bash ~/iq8-geniex/geniex.sh
```

Start the Gateway in D and wait for `[gateway] ready`.

```bash
openclaw gateway run
```

In C, load the environment and check the calibration file, local model and Gateway.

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

Look for the calibration file, `qualcomm/Qwen3-4B-Instruct-2507` in the model list and `"ready":true` from the Gateway. On first use, also send the test request in Section 2.3 to verify an actual reply.

### Pair the browser

On the same lab LAN, open `http://<IQ8 end0 address>:18789/` on your computer. For the first connection, run this in C and enter only the value inside the quotes. HTTP carries the token in plain text. Keep the port off the public internet and never share or screenshot the token.

```bash
grep -o '"token": *"[^"]*"' ~/iq8-openclaw/state/openclaw.json
```

Run `openclaw devices list`. Verify the pending request belongs to your browser, replace `<Request ID>` below with its ID, then refresh the page after approval.

```bash
openclaw devices approve "<Request ID>"
```

If the LAN address changes, stop the Gateway with `Ctrl+C` in D. Update the binding and allowed origins in C. Restart the Gateway and reuse the original token.

```bash
python3 ~/iq8-openclaw/prepare-openclaw.py --lan
```

## 6.2 Which messages can move the arm?

> **Even “Is there bread on the table?” can trigger a grasp in arm mode.** Once the plugin submits a target, motion can start as soon as vision and planning pass. Intent detection can be wrong. Typing “cancel” cannot stop a submitted action. Use no-arm mode for chat and recognition tests.

`iq8-vision` recognizes bread (面包), carrot or carrots (萝卜 or 胡萝卜), and crayfish (小龙虾). Aliases count as one object. Specify only one kind per request. The physical trials reported here covered bread only.

Qwen decides whether the user wants to inspect the current scene. On YES, the plugin looks for a target in the original message. Short commands such as `给我取面包` (“Get me the bread”) also match `fetchRequest`. With one clear target, the plugin can still submit a request if Qwen says NO, returns malformed text or times out.

The intent check allows 60 seconds, the submission subprocess 15 seconds and the complete callback 77 seconds.

After `REQUEST_ACCEPTED`, the browser can already reply “I've asked the camera to look for bread.” Detection may not have started yet.

`request_grasp.py` defaults to `--timeout 5`. It times readiness and acceptance separately. A readiness timeout occurs before publication. An acceptance timeout occurs after publication. Requests carry only a target name and no ID. If the browser times out or the outcome is unclear, check logs before doing anything else. Do not resend.

![Figure 6-1. One bread request, from the browser to the motors](media/fig-6-1.png)

## 6.3 Test the browser with arm control off

Verify that calibration and arm services have shut down safely. Start no-arm mode in B or reuse the service from Section 4.4.4.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=false
```

In C1, check the nodes and subscriptions. Confirm that `arm_node` and its target subscription are absent. Wait for camera status `READY`, then keep listening for vision updates.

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

First, send a single direct request from C2 to check detection independently of the browser.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/request_grasp.py --target bread --timeout 10
```

Expect `REQUEST_ACCEPTED`, `DETECTING` and `TARGET_READY: bread` in C1. In no-arm mode `/arm/status` stays silent.

Send `给我取面包` (“Get me the bread”) in the browser. Wait for a fresh target in C1 before trying `帮我看看桌上有没有面包` (“Can you check whether there's bread on the table?”). Compare each reply with C1 to see whether both messages triggered new requests.

![Figure 6-2. OpenClaw acknowledgement of a request, translated from the lab chat](media/fig-6-2.png)

For capture errors after acceptance, check `/camera/status`. Service discovery and the response each get three seconds. If an image arrived, check the box, depth inside the mask, extrinsics and table height. Press `Ctrl+C` in B to stop no-arm mode after the test.

## 6.4 Start arm control and try one grasp

> **These commands open the gripper and move the arm HOME.** Proceed only after the no-arm tests pass and the process has stopped. Have the instructor verify calibration, probe removal, base security, a clear workspace and a working emergency stop before running this in B.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=true
```

Wait for `IDLE: 已归位，夹爪已完全打开` (“Homed, gripper fully open”) in B and confirm the arm has stopped. In C, check aggregate status and six-axis feedback. The final command keeps listening.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /grasp/status --once
ros2 topic echo /arm/joint_states --once
ros2 topic echo /grasp/status
```

If C stays silent, compare ROS domains and discovery settings in B and C. `/arm/status` publishes on state changes. `/grasp/status` relays vision and arm changes and adds a summary every two seconds. `WAITING` means the coordinator has yet to hear from that source.

With instructor approval, send `请相机找面包` (“Ask the camera to find bread”) **once** in the browser. `REQUESTED` means the coordinator saw a copy. Vision publishes the actual target directly. Avoid a second command from the terminal as it may run after the first grasp.

Compare C with Figure 6-3 and watch the gripper log in B. Did the loaf leave the table, slip in transit or release at HOME? At `ERROR`, stop sending requests and follow Section 6.8. Return home under Section 6.7 before exit. Closing `arm_node` directly can remove position holding.

## 6.5 Check the path before moving

`arm_node` checks that the poses use `base_link` and the grasp lies below the pre-grasp point before calling `/arm/plan_path`.

MoveIt checks the round trip before motion. `POSE` solves inverse kinematics and plans to the pre-grasp point. `VERTICAL` checks descent and lift. `JOINT` plans the return HOME.

The arm may stop slightly off the planned point. At pre-grasp, the program replans descent from the measured position. Before closing, it plans the lift from the actual grasp position and verifies a route home after lifting. A failed check blocks the next stage.

`REJOIN_VERTICAL` connects the measured pose back to the vertical path. `CHECK_COMMAND` checks for collisions between the nominal path and a corrected command.

The scene models the arm and a collision box named `calibrated_table` whose top is the calibrated surface. Clear the path yourself. The scene omits the target, any held object and loose items.

## 6.6 Follow motion and interpret grip feedback

Both a grasp and a separate return command show `RETURNING`. After a grasp the arm reaches HOME, opens the gripper, reports `DONE` and returns to `IDLE`. A separate `/arm/return_home` leaves the gripper unchanged and ends at `HOME_STABLE`.

Follow steps 02–06 in Figure 6-3 for a grasp, step 07 for a separate return and step 08 for errors.

![Figure 6-3. Arm states during a grasp and a separate return home](media/fig-6-3.png)

Step 03 produces two `GRASPING` messages. First the gripper moves from 1.8 rad fully open toward 0.65 rad. It then closes from the measured opening toward 0.0 rad.

Active closing stops within 0.05 rad of the target, after one second without a decrease in opening, or at the time limit of `max(2.00, |initial opening| / 0.30 + 0.50)` seconds, whichever comes first.

The program reads three samples with increasing timestamps, each at most 100 ms old. Missing feedback, motor faults or invalid positions prevent lifting.

Choose the column by opening, then the row by torque. The gripper counts as nearly closed if the smallest of three openings is at most 0.01 rad above the closed target. A mean absolute torque of at least 0.25 N·m counts as loaded.

| Torque | Nearly closed | Still open |
| --- | --- | --- |
| Loaded | Soft object compressed | Hard object held |
| Low | Empty grip | Incomplete closure with little force |

Compressed bread can give the same opening as an empty grip. Torque helps distinguish them. A spread above 0.01 rad triggers an opening-change warning without changing the classification.

> **The arm can still lift, return and release with an unconfirmed grip if the remaining checks pass.** Verify the pickup visually, even after `DONE`.

Ordinary segments allow 0.008 rad of start error. Joint speeds at the start must stay at or below 0.05 rad/s. If the entire return path stays within 0.03 rad of HOME, the program skips path correction and allows 0.01 rad of start error. Measured positions more than 0.01 rad beyond a joint limit trigger an error. Planned targets and paths must still respect the original limits.

The controller targets 20 Hz. It checks feedback freshness before sending each command. All six timestamps must advance within 100 ms afterward, with at most 40 ms between axes. During vertical motion, TCP deviation from the line must stay within 12 mm and orientation error within 5°.

Arrival takes six consecutive stable samples at joint speeds up to 0.05 rad/s. Drift above 0.004 rad resets the count. Pose targets also require TCP position error within 10 mm and orientation error within 5°. Excess joint speed after closing blocks the lift.

## 6.7 Send a direct request or return home

Listen to the summary in C first. For a separate vision or arm stream, repeat the block in a new C window and change the final topic to `/vision/status` or `/arm/status`.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic list | grep -E '^/(grasp|vision|arm|camera)/'
ros2 topic echo /grasp/status
```

> **This bypasses the browser and can trigger a grasp directly.** Clear people and obstacles, start the listener and resolve any `ERROR`. Only when the arm is stationary in `IDLE` or `HOME_STABLE`, run this once in another C window.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 tools/request_grasp.py --target bread --timeout 10
```

Exit code 0 means vision accepted the request. Keep B open and watch the status and actual motion.

> **A separate return moves the arm and leaves the gripper unchanged. Never use it as an emergency stop.** Call the service only when the arm is stationary, hardware is available and the operator has cleared the return path.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 service call /arm/return_home std_srvs/srv/Trigger '{}'
```

After homing, the program checks up to ten rounds. For `success=True` and `HOME_STABLE`, all six joints must show errors at or below 0.006 rad and speeds at or below 0.05 rad/s for three consecutive samples.

If a task is active or HOME is unstable, keep motion control running. Have the operator handle any held object according to site procedures. Verify the arm cannot drop before exiting.

## 6.8 Troubleshooting and emergencies

> **Press the physical emergency stop immediately in danger.** Examples include catching a person, cable or unintended object, sudden large movements, shaking, unusual noise, smoke, odor, pushing against a jam or failure to stop after lost communication. If power remains, have the operator confirm before switching off arm power. Never block or drag the arm by hand.

Closing the terminal, pressing `Ctrl+C`, killing a node, disconnecting the network or calling `/arm/return_home` cannot replace the emergency stop. Have staff secure the scene. Once safe, save logs and images, check cables, gripper, obstacles and posture, reinitialize and verify services.

At `ERROR`, stop sending requests. After failed startup homing, another target can restart homing. Never probe recovery with a new request. Confirm that the arm really stopped even if the software issued a hold command.

If there is no immediate danger, read the first error in B. Follow Figure 6-4 and check all conditions in Section 6.7 before considering a return.

![Figure 6-4. Find the first missing event in a failed grasp](media/fig-6-4.png)

# 7. Tune and retest

## 7.1 Prepare a controlled test

Choose one problem, such as excessive TCP deviation during lift. Save the configuration and logs and define when to revert. Change one parameter per round, hold the other conditions constant and record each trial.

For vision checks, verify the bench calibration and camera availability. Start no-arm mode in B.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=false
```

For physical tests, stop the no-arm service first. **This opens the gripper and homes the arm.** Have the instructor check the base, probe removal, emergency stop and path before starting in B.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=true
```

Load the environment in C and check the nodes. No-arm mode omits `/arm_node`.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
```

The values below come from `~/iq8-openclaw-dev/src/openclaw_grasp_bringup/config/`. Use Section 7.5 to see what the nodes actually loaded.

## 7.2 Six-axis motion

These motion settings are in `arm_params.yaml`.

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

`motion_max_torque` lists limits for J1 through J6 in order. J2 and J3 carry much of the load. Do not copy wrist torque limits to those joints.

Joint arrival tolerances are 0.08 rad for ordinary segments, 0.10 rad for loaded lift and return after grasp, and 0.006 rad for startup and separate homing. `state_publish_hz` sets the publication rate of joint states and TCP poses.

For a timeout or excessive TCP deviation, check obstructions and pinched cables, then feedback, load and segment speeds. Keep the safety limits in place.

## 7.3 Gripper

The gripper also uses `arm_params.yaml`.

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

`gripper_open_range_max` estimates travel. The full-open target is 1.8 rad. Preparation can finish early, so the program calculates remaining travel from the measured opening.

`gripper_timeout_sec` limits time without progress for general gripper motion. Closing has its own one-second check, independent of this parameter.

The loaded threshold in Section 6.6 is half of `gripper_max_torque`. For a crooked, slipping or unconfirmed grip, check the grasp point, surface and three feedback samples before considering torque changes.

## 7.4 Vision and grasp position

See `vision_params.yaml` for the detection threshold, approach height and angle. See `camera_params.yaml` for synchronization.

```text
confidence_threshold          0.50
approach_distance             0.08 m
grasp_margin                  0.02 m
approach_angle_deg            75°
camera_service_timeout_sec    3.0 s
```

For false positives or missed objects, check lighting and occlusion in no-arm mode, then inspect scores, boxes and masks.

Increasing approach distance raises the pre-grasp point and can put edge targets out of reach. Reducing it leaves less clearance. Approach angle changes gripper orientation.

If grasp points consistently miss to one side, start at zero and adjust `grasp_offset` by a few millimeters based on the measured error. If direction varies across the table, recheck extrinsics and table height. Recalibrate after moving the camera or base.

## 7.5 Verify live settings and roll back

Query vision parameters in C.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 param get /vision_node confidence_threshold
ros2 param get /vision_node grasp_offset
```

Only with arm mode safely running, open another C window to save and query arm parameters.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 param dump /arm_node > /tmp/arm_node.params.yaml
ros2 param get /arm_node motion_max_velocity_rad_s
ros2 param get /arm_node gripper_open_position
```

If the node is missing, check `ros2 node list`, workspace and domain. If the values differ from YAML, check the file the launch script actually loads. After editing, restart the affected nodes safely under site procedures, rebuild if necessary and query again.

![Figure 7-1. Test one change against a recorded baseline](media/fig-7-1.png)

For example, reduce `motion_max_velocity_rad_s` from 0.40 to 0.32 to see whether the TCP follows the lift line more closely. Keep other settings, calibration, target position and lighting fixed. Test unloaded first, then repeat under supervision with a load. Test vision changes with `start_arm:=false` first.

Record workspace, reason, original value, new value and live value. Compare time, TCP deviation, grip classification and physical outcome for the same segment in every trial. Include failures with the stopping point and exact error.

If there is no improvement or deviation increases, restore and verify the original settings. Stop immediately for noise, shaking, trapped cables, contact, slipping or damage to the object. Follow Section 6.8.

# 8. Verify the setup

## 8.1 Record each trial

Give each trial an ID. Keep its logs, images and parameters together. Mark each check as pass, fail or skipped and give the reason. Mark missing evidence as “not collected.”

1. Confirm native ROS 2 Jazzy on Ubuntu 24.04 ARM64, ten built packages and a QNN extension linked to the workspace QIR. Disconnect internet access but keep the LAN. Check Qwen's `READY` response, Gateway readiness and browser requests.
2. Stream live Aurora color (`bgr8`) and depth (`16UC1`) at 640 × 400. Verify matching timestamps per pair. Space out three `/camera/capture_rgbd` calls. All must succeed with increasing `captured_at`. Image playback cannot validate the camera.
3. Check that all seven motor fault codes are zero. For first calibration, retain `probe.yaml`, session files, validation and activation results and `active.yaml`. For reused calibration, record its origin.
4. In no-arm mode, check `REQUEST_ACCEPTED` through `TARGET_READY`, boxes, masks and both `base_link` poses. Try questions, translations, cancellations and hypothetical statements. Record unintended requests.
5. Obtain instructor clearance before motion. Check planning, joint feedback, grip diagnostics and the transition from `DONE` to `IDLE`. Record clear views of pickup, transport and release. For a separate return, save the service response and `HOME_STABLE`.

```text
Trial ID / Date / Operator / Instructor
Bench and device IDs / OS, driver and software versions / Bundle
Workspace / Calibration source / Key settings / Startup mode
Target and placement / Lighting / Exact request / Intent decision
Raw RGB-D / capture.json / Three capture results
Vision states / Detection and mask / Target poses
Plan / Motion states and times / TCP deviation
Three openings / Mean absolute torque / Grip classification
Pickup, transport and release footage / Home feedback
Verdict / Failure stage and exact error / Log location
```

## 8.2 Results from the reference bench

Three captures gave paired rates of 8.88, 8.38 and 11.40 fps. Every pair had a timestamp difference of 0 ms.

With the page cache cleared and no warm-up, the first chat message took about 25.53 seconds. In a separate warmed-up run it took about 4.12 seconds. Vision may start before the browser receives a reply, so these stages can overlap.

Both recordings show the loaf leaving the table and being released. Trial A starts at vision acceptance and B at the start of arm motion. Both end at `DONE`. The different start events prevent direct comparison of total durations.

| Trial | Vision | Time to DONE by start event | Peak TCP deviation, down / up |
| --- | --- | --- | --- |
| A | 1.10 s | 39.91 s from `REQUEST_ACCEPTED` | 3.70 / 3.67 mm |
| B | 1.09 s | 37.74 s from `MOVING` | 3.99 / 8.04 mm |

Across three feedback sets after homing in trial B, peak joint error was about 0.0038 rad and peak speed about 0.0048 rad/s.

The last column uses joint readings during actual motion. A separate preflight result of 0.02 mm measured straightness of the planned path. It cannot establish tracking error or repeatability.

Both trials reused calibration from the same machine. Missing mean torque values prevent a retrospective grip classification under Section 6.6. A complete offline installation after flashing, first-time 15-point calibration and a grasp with the new calibration still need separate verification.

## 8.3 Optional exercises

Write up one trial, compare two independent calibrations or use footage to check whether gripper feedback matches the pickup.

To add a target, check `targetNames`, `fetchRequest` and reply names in `index.mjs` alongside `grasp-object/SKILL.md`. Test both the new word and `bread` with arm control off. Calibration and physical tests require instructor supervision.

# Appendix A. Restart after a reboot

On an installed and calibrated bench, use A–D for browser tests or just B and C for camera or vision tests.

Start GenieX in A and wait for `Model ready`.

```bash
bash ~/iq8-geniex/geniex.sh
```

Start the Gateway in D and wait for `[gateway] ready`.

```bash
openclaw gateway run
```

Stop the current service before switching. This example starts no-arm mode in B.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
bash tools/start_grasp.sh start_arm:=false
```

For the camera alone, replace the last line with `bash tools/start_rgbd.sh`. For rehearsal use `bash tools/start_calibration.sh camera_only:=true`.

Full calibration and arm mode both open the gripper and home the arm. Check Section 5.4 or 6.4 before starting. Finish with Section 5.6 or 6.7 respectively. Keep the motion control window open until the arm is safe.

Load the environment and check the nodes in every new C window.

```bash
cd ~/iq8-openclaw-dev
source offline/env.bash
source ./setup.bash
export ROS_DOMAIN_ID=74 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
```

# Appendix B. References

[Dragonwing IQ8](https://www.qualcomm.com/internet-of-things/products/iq8-series) · [QCS8275 device description](https://docs.qualcomm.com/doc/80-73475-1/topic/device-description.html) · [VENTUNO Q specifications](https://docs.arduino.cc/hardware/ventuno-q/) · [NPU](https://docs.arduino.cc/tutorials/ventuno-q/npu-guide/) · [GenieX](https://docs.arduino.cc/tutorials/ventuno-q/geniex/) · [Getting started with ROS 2](https://docs.arduino.cc/tutorials/ventuno-q/getting-started-ros2/) · [RGB-D perception](https://docs.arduino.cc/tutorials/ventuno-q/ros2-perception-rgbd-cam/)

[Panthera-HT product page](https://hightorque.cn/Panthera-HT_Hub/) · Panthera-HT repositories [Main](https://github.com/HighTorque-Robotics/Panthera-HT_Main) · [SDK](https://github.com/HighTorque-Robotics/Panthera-HT_SDK) · [ROS 2](https://github.com/HighTorque-Robotics/Panthera-HT_ROS2) · [Host](https://github.com/HighTorque-Robotics/Panthera-HT_Host). Select the `jazzy` branch for ROS 2.

See the [offline bundle and checksums](../05-Source-Code-and-Offline-Package/stock-1078/), [motion and vision source](../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/), [resident inference comparison](../05-Source-Code-and-Offline-Package/bundled-source/openclaw-grap-jazzy/docs/vision-resident-validation.md) and [dependency versions](../06-System-Environment-and-Dependencies/COMPONENTS.md).
