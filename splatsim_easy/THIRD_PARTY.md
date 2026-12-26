# Where the robots and scans come from

Each folder in `src/splatsim_easy/assets/robots` also holds the licence of the model it was made from.

| In this package | Made from | Licence |
| --- | --- | --- |
| `franka` | MuJoCo Menagerie, `franka_emika_panda` | Apache-2.0 |
| `yam` | MuJoCo Menagerie, `i2rt_yam`; station layout and camera positions from [i2rt-robotics/i2rt](https://github.com/i2rt-robotics/i2rt), `yam_station_linear_4310_d405` | MIT |
| `aloha` | MuJoCo Menagerie, `aloha` | BSD-3-Clause |
| `so101` | MuJoCo Menagerie, `robotstudio_so101` | Apache-2.0 |
| `ur5`, gripper model | MuJoCo Menagerie, `robotiq_2f85` | BSD-2-Clause |
| `ur5`, robot scan and arm kinematics | Released with SplatSim (Qureshi et al., ICRA 2025) | see the SplatSim repository |
| `lab.spz`, `apple.spz`, `banana.spz` | Gaussian splat scans released with SplatSim, reduced in size | see the SplatSim repository |
| Rooms in `media/lineup.webp` and on the web page, except the UR5's lab | ["SA3D_R&D_XP47"](https://superspl.at/view?id=cdcec084) by [Stephane Agullo](https://sa3d.fr), a splat apartment | CC BY 4.0; cut into cubes, cleaned up and relit |

Changes to the models: the visual meshes were sampled into Gaussian splats, collision shapes and motors were kept or simplified,
and names were added for arms, grippers and cameras. The plate and the block were made for this package.

MuJoCo Menagerie: https://github.com/google-deepmind/mujoco_menagerie
