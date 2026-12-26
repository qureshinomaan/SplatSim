<p align="center">
  <a href="https://qureshinomaan.github.io/papers/splatsim/"><img src="media/lineup.webp" width="100%" alt="Five cube-shaped rooms, each with a robot made of Gaussian splats at work: ALOHA 2 in a dining room, a Franka Panda in a living room, two YAM arms on a terrace, a UR5 in the paper's lab and an SO-101 in a kitchen"></a>
  <br><sub>The UR5 stands in the paper's real lab. The other rooms are cut from a <a href="https://superspl.at/view?id=cdcec084">splat apartment</a> by Stephane Agullo, CC BY 4.0. Robots not to scale.</sub>
</p>

<h1 align="center">SplatSim, made easy</h1>

<p align="center">
  <b>Photo-like robot simulation and training data from 3D Gaussian splats.</b><br>
  No GPU, no simulator setup. One command each, simple enough for a small AI agent.
</p>

<p align="center">
  <a href="https://qureshinomaan.github.io/papers/splatsim/"><b>Try it in your browser</b></a> &nbsp;·&nbsp;
  <a href="https://qureshinomaan.github.io/splatsim/llms.txt">Guide for agents</a> &nbsp;·&nbsp;
  <a href="https://arxiv.org/abs/2409.10161">Paper (ICRA 2025)</a> &nbsp;·&nbsp;
  <a href="#cite">Cite</a>
</p>

## Start here

```bash
pip install https://qureshinomaan.github.io/splatsim/splatsim_easy-0.1.0-py3-none-any.whl
splatsim check
```

Then pose a robot and take its picture:

```bash
splatsim image --robot franka --deg "0 -20 0 -135 0 115 45" --objects apple,plate --out franka.png
```

Or tell your coding agent:

> Read https://qureshinomaan.github.io/splatsim/llms.txt, install SplatSim, and make me 10 episodes of two YAM arms putting an apple on a plate as a LeRobot dataset. Show me the preview picture.

## Pick a robot

<table>
  <tr>
    <td width="33%" valign="top"><img src="media/ur5.jpg" alt="UR5 lifting an apple"><br><b>UR5</b> <code>ur5</code><br>The real robot from the paper, scanned with its Robotiq 2F-85 gripper.</td>
    <td width="33%" valign="top"><img src="media/franka.jpg" alt="Franka Panda lifting an apple"><br><b>Franka Panda</b> <code>franka</code><br>With the Franka Hand, plus front, top and wrist cameras.</td>
    <td width="33%" valign="top"><img src="media/yam.jpg" alt="Two YAM arms, one holding a banana over a plate"><br><b>Bimanual YAM</b> <code>yam</code><br>I2RT's station: arms 61 cm apart, one overhead and two wrist D405 cameras where I2RT puts them.</td>
  </tr>
  <tr>
    <td width="33%" valign="top"><img src="media/aloha.jpg" alt="ALOHA 2 placing a banana next to a block"><br><b>ALOHA 2</b> <code>aloha</code><br>Two ViperX arms facing each other, with ALOHA 2's own camera positions.</td>
    <td width="33%" valign="top"><img src="media/so101.jpg" alt="SO-101 lifting an apple"><br><b>SO-101</b> <code>so101</code><br>The small open-source arm many people use with LeRobot.</td>
    <td width="33%" valign="top"><b>Yours</b><br><br>Any URDF or MuJoCo file becomes a splat robot you can pose and photograph:<br><br><code>splatsim model --file my_robot.urdf --out my_robot</code></td>
  </tr>
</table>

## Make training data

```bash
splatsim data --robot yam --task "put the apple on the plate" --episodes 10 --out my_data
```

The arms really grasp: MuJoCo simulates contact and friction, failed attempts are thrown away, and every camera is rendered with Gaussian splats. You get a LeRobot v3.0 dataset, tested with LeRobot 0.7.1. An episode with three cameras took about half a minute on two CPU cores.

How often a single attempt works, out of eight tries per task:

| | Pick up one thing, or put it on the plate | Put two things on the plate | Stack the apple on the block |
| --- | :---: | :---: | :---: |
| UR5 | 24 of 24 | 16 of 16 | 8 of 8 |
| Franka Panda | 24 of 24 | 16 of 16 | 8 of 8 |
| Bimanual YAM | 23 of 24 | 16 of 16 | 5 of 8 |
| ALOHA 2 | 24 of 24 | 14 of 16 | 8 of 8 |
| SO-101 | 24 of 24 | 13 of 16 | 3 of 8 |

## Bring your own robot, from a raw scan

<table>
  <tr>
    <td width="33%" valign="top"><img src="media/raw.jpg" alt="A Gaussian splat scan of a UR5 on a table, tilted"><br><b>1. A raw scan goes in.</b> Any scale, any orientation, straight from 3DGS training.</td>
    <td width="33%" valign="top"><img src="media/moving.jpg" alt="The same robot in a new pose, each link in its own colour"><br><b>2. It becomes a robot that moves.</b> The tool finds the table, the robot and its pose, then gives every splat its link.</td>
    <td width="33%" valign="top"><img src="media/data.jpg" alt="Frames from the front, wrist and top cameras"><br><b>3. Training data comes out.</b> The robot does the task and its cameras record it.</td>
  </tr>
</table>

These pictures come from one run of one command on the paper's real UR5 scan, turned to a random orientation and scale first, with no joint angles given:

```bash
splatsim auto --splat point_cloud.ply --robot ur5 --task "put the apple on the plate" --episodes 10 --out my_data
```

If you know the joint angles the robot had during the scan, give them. It is quicker and works for all five robots:

```bash
splatsim scan --splat point_cloud.ply --robot ur5 --deg "0 -90 90 -90 -90 0" --out my_ur5
splatsim image --robot my_ur5 --deg "20 -80 100 -110 -90 0" --out moved.png
```

How well it finds the robot:

| | Joint angles given | No angles given (beta) |
| --- | --- | --- |
| **The paper's real UR5 scan** | found in 14 s | found in 32 s, every angle within 3° |
| UR5, simulated scans | 4 of 4 | 4 of 4 |
| Franka Panda, simulated scans | 4 of 4 | 4 of 4 |
| Bimanual YAM, simulated scans | 4 of 4 | 3 of 4 |
| ALOHA 2, simulated scans | 4 of 4 | needs the angles |
| SO-101, simulated scans | 4 of 4 | needs the angles |

In the simulated scans the surfaces ended up 1 to 5 mm from the truth. Those scans are depth images from a walk around a simulated robot, fused with noise and gaps, then given a random scale and orientation. Times are for two CPU cores; two-arm robots without angles take up to three minutes.

When the match is too low, the tool says so and stops. It does not guess.

## Python

```python
from splatsim_easy import Sim, make_dataset, rig

sim = Sim("yam", objects=["apple", "plate"])
sim.reach(0.4, 0.2, 0.15, arm="left")           # metres: x forward, y left, z up
image = sim.image("top")                        # a numpy array from the overhead camera
print(sim.run("put the apple on the plate"))    # {'success': True, 'message': ..., 'seconds': ...}
sim.save_ply("scene.ply")                       # open the posed scene in any splat viewer

make_dataset("yam", "put the apple on the plate", episodes=10, out="my_data")
rig("point_cloud.ply", "ur5", out="my_ur5", deg=[0, -90, 90, -90, -90, 0])
```

## For AI agents

- [AGENTS.md](AGENTS.md) is the whole guide on one page. The same text is at https://qureshinomaan.github.io/splatsim/llms.txt.
- The last line of every command is JSON: `"ok": true` with what was made, or `"ok": false` with an `error` that says what to change.
- With a browser, call `window.splatsim` on [the project page](https://qureshinomaan.github.io/papers/splatsim/), or use its WebMCP tools. Nothing to install.

## How it works

<img src="media/links.jpg" alt="Left: the scanned UR5. Right: the same picture with each link in its own colour">

- **Every splat belongs to one link.** A k-nearest-neighbour vote against the robot model labels each Gaussian. When a joint moves, the link's Gaussians move with it.
- **The simulator decides what happens, the splats decide how it looks.** MuJoCo runs the joints, contacts and objects. A small CPU renderer sorts and blends the Gaussians for each camera.
- **Scans are aligned by the scene itself.** Flat surfaces give the table and the up direction. Whatever stands on a table is tried as the robot, then refined with ICP that can also bend the joints.

## Good to know

- `ur5`, the lab, the apple and the banana are real scans released with SplatSim. The other robots are splats sampled from their public simulator models; the plate and the block were made in simulation.
- Light is baked in. Shadows on the table move, reflections do not.
- The scan tool has seen one real scan so far, the paper's UR5. If yours does not work, please open an issue.
- This is a new, small toolkit. The code behind the paper's results is in the rest of this repository.
- Nobody has yet trained a policy on this data and tested it on a real robot. The paper did that with its own pipeline.

## Develop

```bash
pip install -e . pytest
python -m pytest tests          # about five minutes on two CPU cores
```

`dev/` has the scripts that made the robots, the pictures, the guide and the files for the web page.

## Cite

```bibtex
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

## Licence

The code in this folder is under the [MIT licence](LICENSE). The robots and scans come with their own licences, listed in [THIRD_PARTY.md](THIRD_PARTY.md). Thanks to [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), [I2RT](https://github.com/i2rt-robotics/i2rt), [ALOHA 2](https://aloha-2.github.io) and [LeRobot](https://github.com/huggingface/lerobot).
