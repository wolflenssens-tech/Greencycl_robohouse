# Greencycl RoboHouse

A UR5e robot arm that picks up bluewrap, the polypropylene wrapping used in hospitals. Greencycl recycles it and loads its machine by hand. I built this proof of concept during my internship at RoboHouse.

<p align="center">
  <img src="docs/images/greencycl-robot.jpg" alt="A UR5e robot arm grasps a green sheet of bluewrap from the floor, next to a table with two crates" width="100%">
  <br>
  <sub>The test setup at RoboHouse.</sub>
</p>

## How it works

An Intel RealSense camera above the bluewrap takes a colour image and a depth image. A YOLO model looks for a fold the gripper can hold. I trained it on 143 photos that I labelled myself.

The model draws a rotated box around the fold. The centre of the box and the depth give the position. The angle of the box tells the gripper how to turn. The software converts this to robot coordinates and sends one target at a time to the robot over XML-RPC.

<img src="docs/images/greencycl-steps.jpg" alt="Four steps: a RealSense camera looks, YOLO detects a fold, the software finds position, height and angle, and a UR5e picks up the bluewrap" width="100%">

In its best minute, the robot picked up 8 bluewraps on its own.

## Dataset

[Download the dataset from Google Drive](https://drive.google.com/file/d/1EKVTEjk_muOJDRGL4QAg1TqJwDeMQpie/view?usp=sharing).

You do not need it to run the robot. The trained model is already in this repository as `best.pt`.

## Quick start

1. Install Python 3.12 and the dependencies:

   ```bash
   pip install -r requirements.txt
   ```

2. Calibrate the camera to the robot once for your setup (see [XY calibration](#xy-calibration)). The `camera_to_robot.py` in this repository only fits my camera and robot position.
3. Start the detection pipeline from the repository root:

   ```bash
   python launch.py
   ```

4. Show AprilTag ID 1 to the camera. It needs a valid depth before the software can pick a target.
5. Start the local program on the UR5e teach pendant (see [UR5e local-mode program](#ur5e-local-mode-program)).

Press Esc to stop.

These are the network settings in `communication_UR.py`:

| Setting | Value |
| --- | --- |
| PC IP | `192.168.0.20` |
| Robot IP | `192.168.0.10` |
| Port | `50000` |

The server only accepts connections from the robot IP.

## Files

| File | Description |
| --- | --- |
| `launch.py` | Starts the detection pipeline and robot communication server. |
| `calculate.py` | Handles detection, depth filtering, target selection, stability checks and grasp estimation. |
| `communication_UR.py` | Exchanges targets, feedback and completion signals with the robot over XML-RPC. |
| `camera_to_robot.py` | Contains the calibrated transformation from camera XY to robot XY. |
| `best.pt` | Trained YOLO oriented bounding box model. |
| `ur5e_scripts/UR5e_target.script` | Requests a target, solves the joint configuration, executes `movej` and reports the measured pose. |
| `ur5e_scripts/UR5e_send_bit.script` | Sends the completion signal that requests the next camera capture. |
| `calibration/UR5e_random_target.script` | Generates a reachable calibration position and moves the robot there. |
| `calibration/UR5e_send_XY.script` | Sends the measured robot XY position and waits for the PC to finish capturing. |
| `calibration/xy_calibration.py` | Calculates the XY transformation using AprilTags and robot position feedback. |
| `calibration/calibration.json` | Stores calibration measurements, transformation coefficients and fitting errors. |
| `calibration/wrist_3_calibration.py` | Displays stable object angles for checking wrist alignment without a robot connection. |
| `calibration/depth_viewer.py` | Displays depth measurements and estimated heights for inspection. |

## Requirements

- Intel RealSense depth camera.
- Universal Robots arm (UR5e) and a corresponding robot-side program.
- Python 3.12 with NumPy, OpenCV with `cv2.aruco` support (`opencv-contrib-python`), `pyrealsense2` and Ultralytics (see `requirements.txt`).
- AprilTags from the `DICT_APRILTAG_25h9` dictionary: ID 1 for the base reference and ID 2 for XY calibration.

## What the PC does

1. Capture aligned colour and depth images from the RealSense camera.
2. Locate AprilTag ID 1 as the base reference.
3. Detect objects using the YOLO oriented bounding box model.
4. Filter object centres by the working area and the exclusion zone around the base reference.
5. Select a target and wait for stable position, depth and angle measurements.
6. Calculate robot XY coordinates, grasp height and Wrist 3 angle.
7. Send the target to the robot and wait for its completion signal before capturing again.

## What the robot does

The program on the teach pendant runs these steps:

```text
Initialize gripper
MoveJ to Home
Open gripper
Loop
    Script: UR5e_target.script
    Close gripper
    MoveJ to safe point
    MoveJ to drop point
    Open gripper
    Script: UR5e_send_bit.script
    MoveJ to safe point
```

The robot only goes to Home at the start. The safe point is a taught position in the air. The arm passes it between the target and the drop point, and again before the next loop, so it stays clear of objects around it.

The robot sends the completion signal after it opens the gripper at the drop point. The camera then looks for the next target while the arm moves back to the safe point. If the new target is not ready yet, `UR5e_target.script` waits.

## Robot communication

The XML-RPC server has three methods:

- `recv_target()` returns `[x, y, z, wrist3]` in metres and radians. Each target is sent once. If no new target is available, the server returns `[10000.0, 0.0, 0.0, 0.0]` as an idle marker.
- `send_data(current_pose, actual_wrist3_degrees)` checks robot feedback against the target, with tolerances of 1 mm for position and 0.5 degrees for Wrist 3. The feedback wrist angle is supplied in degrees.
- `receive_bit(1)` signals completion of an active target cycle and starts the next capture. Sending feedback alone does not complete the cycle.

## UR5e local-mode program

The UR5e runs in Local mode, so you start its program from the teach pendant. That program combines the two scripts with your own MoveJ, Home and gripper nodes. The order is under [What the robot does](#what-the-robot-does).

The scripts are in `ur5e_scripts/`. The complete pendant program with the taught positions is not in this repository.

`UR5e_target.script` polls `recv_target()` until a target is available. It uses the active TCP and inverse kinematics to find a joint configuration matching the requested XYZ and absolute Wrist 3 angle, with TCP +Z aligned with base +Z at the endpoint. It then executes `movej(gc_q, a=0.4, v=0.4, r=0)`, checks the measured endpoint and reports it to the PC. You do not need a separate MoveJ node for the target.

`UR5e_send_bit.script` calls `receive_bit(1)`. Keep it separate from `UR5e_target.script`, so the robot program decides when the next cycle starts.

Start `launch.py` on the PC before starting the local robot program. The scripts use `http://192.168.0.20:50000`. If the PC address or port changes, update both `communication_UR.py` and the scripts.

There is one known problem. If the arm cannot reach the target, the script tries positions up to 25 mm away along one axis. Python still compares the result with the original target and only accepts 1 mm, so it can reject an adjusted move. The failure message in the script says 20 mm, but the real maximum is 25 mm.

## Calibration tools

Run these from the repository root:

```bash
python calibration/xy_calibration.py
python calibration/wrist_3_calibration.py
python calibration/depth_viewer.py
```

### XY calibration

XY calibration compares camera measurements with the real TCP positions of the robot. It fits rotation, uniform scale and translation in the XY plane. It does not calibrate Z or Wrist 3.

1. Keep AprilTag ID 1 fixed as the base reference. Arrange ID 2 so its measured XY corresponds to the robot TCP position being reported. Both tags must be visible with valid depth during capture.
2. Stop `launch.py` before you start calibration, because both programs use the camera and port `50000`.
3. Run `python calibration/xy_calibration.py` on the PC.
4. In the UR5e's local calibration program, repeat these Script nodes in order:

   ```text
   Loop
       UR5e_random_target.script
       UR5e_send_XY.script
   ```

5. Start the calibration program from the teach pendant. The first script selects a reachable position and executes MoveJ. The second reads the actual TCP XY, sends it in metres through `send_xy(x, y)`, and blocks while the PC captures the markers.
6. Let the PC collect 20 accepted positions. For each position, it waits 0.2 seconds before sampling, requires 30 consecutive valid samples with no more than 6 mm spread per XY axis and records their median. A capture that times out after 5 seconds is skipped. The robot then tries another position.
7. After 20 accepted positions, the PC saves the calibration and returns `False` to the waiting robot script, which halts the calibration program.

The random targets lie between X = -690 and -240 mm and between Y = -640 and 640 mm in the base frame, at Z = 350 mm. Change these limits for your setup in `calibration/UR5e_random_target.script`.

Camera coordinates are calculated from the difference between the ID 1 and ID 2 positions, with camera X taken from the Y difference and camera Y from the X difference. The fitted mapping is:

```text
robot_x = a * camera_x + b * camera_y + tx
robot_y = -b * camera_x + a * camera_y + ty
```

The script writes these files inside `calibration/`:

- `camera_to_robot.py`: the generated transformation function.
- `calibration.json`: paired measurements, coefficients, individual fitting errors, RMS error and maximum error, in millimetres.

To use the new calibration, copy the generated `calibration/camera_to_robot.py` to `camera_to_robot.py` in the repository root, then restart `launch.py`. If you stop before all 20 positions are collected, nothing is saved.

Repeat XY calibration when the camera, base reference, or robot-to-camera arrangement changes. Check grasp height and wrist alignment separately using the tools below.

### Wrist angle inspection

Displays the detected object's stable long-axis angle. Press Space or R to capture another target and Esc to close.

### Depth inspection

Displays the camera image and depth heatmap. Click the depth image to inspect a pixel. Use F to focus the displayed depth range, W to widen it, R to reset and Q or Esc to close.

## Main configuration

Settings are defined at the top of `calculate.py`.

| Parameter | Default |
| --- | --- |
| Accepted image region | `(65, 10, 620, 370)` pixels |
| Detection confidence | `0.15` |
| Base exclusion radius | `250 mm` |
| Stability window | At least `0.6 seconds` and `4 samples` |
| Reference depth | `1279.5 mm` |
| Minimum object height | `10 mm` |
| Grasp height | 35% of estimated object height, with a 10 mm minimum |

The calibration values and the reference depth only fit my camera and robot position.
