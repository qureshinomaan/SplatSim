# SplatSim, made easy

> Photo-like robot simulation and training data with 3D Gaussian splats (real2sim, sim2real). Runs on any computer: no GPU, no display, no simulator setup. By M. Nomaan Qureshi, from the paper "SplatSim: Zero-Shot Sim2Real Transfer of RGB Manipulation Policies Using Gaussian Splatting" (ICRA 2025).

You can: pose a robot and photograph it, film it doing a task, make a LeRobot dataset, turn a Gaussian splat scan of a real robot into a movable one, or go from a raw scan straight to a dataset.

## 1. Install (once, under a minute)

```
pip install https://qureshinomaan.github.io/splatsim/splatsim_easy-0.1.0-py3-none-any.whl
splatsim check
```

`splatsim check` ends with `"ok": true` when everything works. Needs Python 3.10 or newer. If `splatsim` is not found, use `python -m splatsim_easy` instead.

## 2. Copy one of these and change what you need

Picture of a robot in a pose (1 second):

```
splatsim image --robot franka --deg "0 -20 0 -135 0 115 45" --grip 1 --objects apple,plate --out franka.png
```

Video of a robot doing a task (20 seconds):

```
splatsim video --robot yam --task "put the apple on the plate" --out yam.mp4
```

Training data, LeRobot v3.0 (half a minute per episode):

```
splatsim data --robot yam --task "put the apple on the plate" --episodes 10 --out my_data
```

Your own Gaussian splat scan of a real robot, made movable (half a minute):

```
splatsim scan --splat point_cloud.ply --robot ur5 --deg "0 -90 90 -90 -90 0" --out my_ur5
splatsim image --robot my_ur5 --deg "20 -80 100 -110 -90 0" --out moved.png
```

Raw scan in, dataset out (beta):

```
splatsim auto --splat point_cloud.ply --robot ur5 --task "put the apple on the plate" --episodes 10 --out my_data
```

Any other robot, from its URDF or MuJoCo file, without a scan:

```
splatsim model --file my_robot.urdf --out my_robot
splatsim image --robot my_robot --out my_robot.png
```

The times were measured on two idle CPU cores. More cores are faster.

## 3. Read the answer

The last line every command prints is JSON.

- `"ok": true`: it worked. `file`, `folder` or `robot` says where the result is.
- `"ok": false`: nothing was made. `error` says what to change. Fix that and run it again.
- `"warning"`: it worked, but something looks odd, for example the robot is not in the picture.

Then look at the picture (`file`, `picture` or `preview`) before you tell anyone it worked.

## Robots

| name | what it is | joints | cameras |
| --- | --- | --- | --- |
| `ur5` | UR5 + Robotiq 2F-85, a real scan from the SplatSim paper | 6 | `front`, `top`, `wrist` |
| `franka` | Franka Panda with the Franka Hand | 7 | `front`, `top`, `wrist` |
| `yam` | Two I2RT YAM arms, 0.61 m apart: I2RT's official station with one overhead and two wrist D405 cameras | 12 | `top`, `left_wrist`, `right_wrist`, `view` |
| `aloha` | ALOHA 2, two ViperX arms, with its own overhead, low and wrist cameras | 12 | `top`, `low`, `left_wrist`, `right_wrist`, `view` |
| `so101` | SO-101, the LeRobot arm | 5 | `front`, `top`, `wrist` |

Joint order for `--deg`, and the home pose:

- `ur5`: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3
  - home: `"0 -90 90 -90 -90 0"`
- `franka`: joint1, joint2, joint3, joint4, joint5, joint6, joint7
  - home: `"0 -20.1 0 -134.6 0 114.6 45"`
- `yam`: left_joint1, left_joint2, left_joint3, left_joint4, left_joint5, left_joint6, right_joint1, right_joint2, right_joint3, right_joint4, right_joint5, right_joint6
  - home: `"0 60.2 65.9 -54.4 0 0 0 60.2 65.9 -54.4 0 0"`
- `aloha`: left/waist, left/shoulder, left/elbow, left/forearm_roll, left/wrist_angle, left/wrist_rotate, right/waist, right/shoulder, right/elbow, right/forearm_roll, right/wrist_angle, right/wrist_rotate
  - home: `"0 -55 66.5 0 51.6 0 0 -55 66.5 0 51.6 0"`
- `so101`: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll
  - home: `"0 -51.6 51.6 51.6 0"`

Leave out `--deg` to get the home pose.

`--grip`: 0 is closed, 1 is open. `yam` and `aloha` take 12 angles, left arm first, and can take two grip numbers, for example `--grip "1 0"`.

`--camera NAME` picks a camera, `--camera all` shows every one. Without it you get `view` for `yam` and `aloha`, and `front` for the others. The `yam` cameras `top`, `left_wrist` and `right_wrist` are at the positions I2RT publishes for its station, and `aloha` uses the ALOHA 2 positions. `front`, `view` and the other cameras are ours.

## Tasks

There are four objects: `apple`, `banana`, `block`, `plate`. Tasks are plain sentences about them, and nothing else works:

- `put the apple on the plate`
- `pick up the banana`
- `stack the apple on the block`
- `put the apple on the plate, then put the banana on the plate`

The robot really grasps: MuJoCo simulates contact and friction. Attempts that fail are thrown away, so a dataset holds only successful ones. `attempts` in the answer counts all tries. Stacking on the small block often takes several tries.

## Datasets

The folder is a LeRobot v3.0 dataset, tested with LeRobot 0.7.1:

```python
from lerobot.datasets.lerobot_dataset import LeRobotDataset
ds = LeRobotDataset("local/my_data", root="my_data")
```

- Every episode starts with the objects in new places. `--seed 1` gives other places than `--seed 0`.
- Cameras: `ur5` front, top, wrist; `franka` front, top, wrist; `yam` top, left_wrist, right_wrist; `aloha` top, low, left_wrist, right_wrist; `so101` front, top, wrist. Choose others with `--cameras top,view`.
- `observation.state` and `action` are joint angles in radians, then the gripper from 0 (closed) to 1 (open), arm by arm. `action` is where the motors are sent next.
- Videos are 640x360 at 15 fps. Change that with `--size` and `--fps`.
- `preview.png` shows the first episodes. `meta/splatsim.json` has the camera poses, object positions and units.

## Scans of real robots

1. Pose the robot, write down its joint angles, and film it from all sides for one to two minutes. Keep other things away from it.
2. Train 3D Gaussian Splatting as usual. You need `point_cloud.ply` from `point_cloud/iteration_30000/`.
3. Run `splatsim scan`. Scale, position and orientation do not matter: it finds the table and the robot by itself, labels every Gaussian with the link it belongs to (KNN against the robot model), and removes the robot from the background.
4. Look at `check.png` in the new folder. `match` in the answer says how well the robot fits: above 0.85 is good. In the picture, no part of the robot should look torn or left behind.

Give the joint angles with `--deg` if you know them. Without them they are estimated. That is a beta feature: it takes a minute or more and works for `ur5`, `franka` and `yam`, while `aloha` and `so101` need the angles. If the match is too low (below 0.70 with angles, below 0.87 without), the command stops and says so. It does not guess.

`splatsim auto` does the same and then makes the dataset. It also leaves the movable robot in a folder next to it, `my_data_robot` for `--out my_data`.

Some things a scan cannot show. Turning a round robot base looks like nothing, so an estimated first angle can differ while the picture is still right. The two arms of `aloha` look the same, so check that left and right are not swapped.

If your robot is not in the table above, give its model file: `--robot my_robot.urdf`. It can then be posed and photographed. The pick-and-place tasks work with the five robots above.

`splatsim model` and `--robot` take a `.urdf` or a MuJoCo `.xml`, with its mesh files next to it. For a MuJoCo folder, use the robot's own file, such as `panda.xml`, rather than `scene.xml`. For `--deg`, give the arm's joints in the order the command prints them; gripper joints at the end can be left out. Such a robot has the cameras `front` and `top`, and no `--grip`.

## Python

```python
from splatsim_easy import Sim, make_dataset, rig

sim = Sim("franka", objects=["apple", "plate"])
sim.set_joints(deg=[0, -20, 0, -135, 0, 115, 45], grip=1)   # or rad=[...]
sim.save("front.png")                 # default camera
sim.save("wrist.png", camera="wrist")
image = sim.image("wrist")            # numpy array, height x width x 3
sim.place("apple", x=0.5, y=0.1)      # metres: x forward from the robot, y to its left
sim.reach(0.5, 0.1, 0.15)             # fingertips 15 cm above the table, gripper pointing down; ValueError if out of reach
sim.state()["fingertips"]             # where they are now: [x, y, z]
sim.state()["objects"]["apple"]["position"]
sim.reset()                           # home pose, gripper open
print(sim.run("put the apple on the plate"))   # {'success': True, 'message': ..., 'seconds': ...}
sim.save_ply("scene.ply")             # the posed scene for any splat viewer
sim.render("top")["depth"]            # depth in metres; "body" gives a segmentation

make_dataset("yam", "put the apple on the plate", episodes=10, out="my_data")
rig("point_cloud.ply", "ur5", out="my_ur5", deg=[0, -90, 90, -90, -90, 0])
```

If a scan is refused although everything is right, help `rig` with three or more places you recognise, each as a point in the scan and the same point on the robot in metres: `points=[([sx, sy, sz], [x, y, z]), ...]`.

With two arms, name the arm: `sim.reach(0.4, 0.2, 0.15, arm="left")`, `sim.set_joints(deg=[6 angles], arm="right")`. Without a name, `reach` takes the nearer arm. `state()["fingertips"]` then has one entry per arm.

## In the browser

Open https://qureshinomaan.github.io/papers/splatsim/ to try the same robots without installing anything. Agents with a browser can use `window.splatsim` there. Every call but the last three returns a promise, so use `await`:

- `await splatsim.load("yam")`: show a robot: `ur5`, `franka`, `yam`, `aloha` or `so101`
- `await splatsim.setJoints({ deg: [...], grip: 1 })`: pose it
- `await splatsim.reach({ x: 0.4, y: 0.1, z: 0.2 })`: move the fingertips to a point
- `await splatsim.play("put the apple on the plate")`: play a recorded physics demo
- `await splatsim.image("top")`: a picture from that camera, as a PNG data URL
- `splatsim.state()`, `splatsim.robots()`, `splatsim.cite()`

## Good to know

- The robots `franka`, `yam`, `aloha` and `so101` are splats sampled from their public simulator models. `ur5`, the lab, the apple and the banana are real scans.
- Light is baked in: shadows on the table move, reflections do not.
- Scans were tested with the paper's real UR5 scan and with simulated scans of all five robots. Other real scans have not been tried yet.
- Tested on Linux with Python 3.13 and MuJoCo 3.3 and 4.2.
- This is a new, small toolkit. It is not the code that produced the paper's results. That is in https://github.com/qureshinomaan/SplatSim.
- Nobody has yet trained a policy on this data and tested it on a real robot. The paper did that with its own pipeline.

## Cite

If this helps your work, please cite the paper (`splatsim cite` prints this too):

```
@inproceedings{qureshi2025splatsim,
  title         = {SplatSim: Zero-Shot Sim2Real Transfer of RGB Manipulation Policies Using Gaussian Splatting},
  author        = {Mohammad Nomaan Qureshi and Sparsh Garg and Francisco Yandun and David Held and George Kantor and Abhisesh Silwal},
  booktitle     = {2025 IEEE International Conference on Robotics and Automation (ICRA)},
  year          = {2025},
  pages         = {6502-6509},
  doi           = {10.1109/ICRA55743.2025.11128339},
  eprint        = {2409.10161},
  archivePrefix = {arXiv},
  primaryClass  = {cs.RO},
  url           = {https://arxiv.org/abs/2409.10161}
}
```

Links: paper https://arxiv.org/abs/2409.10161, page https://qureshinomaan.github.io/papers/splatsim/, code https://github.com/qureshinomaan/SplatSim (this toolkit is under the MIT licence)
