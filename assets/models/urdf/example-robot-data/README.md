# example-robot-data (excerpt)

These files are unchanged copies from
[Gepetto/example-robot-data](https://github.com/Gepetto/example-robot-data)
at commit `8f5f4206ef32a3604d3c8f615e11e0c5554fc2dd`. They keep the folder
layout of that repository, so a mesh name `package://example-robot-data/<path>`
in a URDF file is the file `<path>` under this folder.

| Robot | URDF | Meshes | Upstream | License |
|:--|:--|:--|:--|:--|
| Solo12 (Open Dynamic Robot Initiative) | `robots/solo_description/robots/solo12.urdf` | `robots/solo_description/meshes/stl/` | [robot_properties_solo](https://github.com/open-dynamic-robot-initiative/robot_properties_solo) | BSD-3-Clause |
| UR5 (Universal Robots) | `robots/ur_description/urdf/ur5_robot.urdf` | `robots/ur_description/meshes/ur5/collision/` | [ros-industrial/universal_robot](https://github.com/ros-industrial/universal_robot/tree/kinetic-devel/ur_description) | BSD |

Only the files that the [Robot Lab](../../../../docs/samples/robot_lab.md)
sample loads are here: the UR5 URDF also names visual meshes in COLLADA
(`.dae`), which are not copied; the sample draws the collision meshes.

The license of example-robot-data is in [LICENSE](LICENSE) (BSD 2-Clause).
