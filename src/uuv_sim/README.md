# uuv_sim

Stonefish simulation of the UTUX UUV. Spec: `Task-Tracker/new_nodes/simulation/stonefish_simulator.md`
(and `sim_bridge.md`, still to do).

```
uuv_sim/
├── launch/stonefish.launch.py   # scenario, simulation_rate, graphics:=true|false
├── scenarios/uuv.scn            # robot: hull, 8 thrusters, IMU, pressure, DVL, ground truth
├── meshes/
│   ├── uuv_hull_visual.obj      # what you see
│   ├── uuv_hull_physics.obj     # what Stonefish uses for buoyancy + drag
│   └── propeller.obj            # from Stonefish Tests/Data (GPL-3.0)
├── patches/stonefish_ros2_humble.patch
└── docker/                      # Humble + GPU/X11 dev container
```

## Versions (must match)

| Component | Commit |
| --- | --- |
| Stonefish core (`patrykcieslak/stonefish`) | `b21eb8e194c570ff2f61e91aeffb38d73dc25f42` |
| `stonefish_ros2` | `6646e7ac25eed982f37f807abc7b545dbd2d6648` + `patches/stonefish_ros2_humble.patch` |

The patch fixes a Humble compile error in `ROS2Interface.cpp`
(`rclcpp::Time(msg.header.stamp) + rclcpp::Duration(...)`); see stonefish_ros2 PR #7 upstream.

```bash
cd <ws>/src/stonefish_ros2 && git checkout 6646e7a && git apply <ws>/src/uuv-code/src/uuv_sim/patches/stonefish_ros2_humble.patch
cd <ws> && colcon build --packages-select stonefish_ros2 uuv_sim
```

## Run

```bash
source install/setup.bash
ros2 launch uuv_sim stonefish.launch.py                 # GUI (needs OpenGL 4.3+)
ros2 launch uuv_sim stonefish.launch.py graphics:=false # headless
```

Smoke test (scenario order, see `uuv.scn`; indices 0-3 are the vertical thrusters):

```bash
ros2 topic list | grep /sim
ros2 topic pub -r 10 /sim/thrusters std_msgs/msg/Float64MultiArray "{data: [0.3,0.3,0.3,0.3,0,0,0,0]}"
```

## Meshes

Source: SolidWorks part `Outer_Hull_Hollowed_685.97x201` -> STL -> Blender OBJ.
Converted for Stonefish: **millimetres -> metres**, axes changed to Stonefish body frame
(**x forward, y starboard, z down**), origin moved to the hull's bounding-box centre.

- The hull is 0.686 x 0.686 x 0.201 m; the electronics tube (Ø160 x 480 mm) sticks out 80 mm on the +x side.
  **+x (forward) was assumed to be the side the tube sticks out.** If that's the back, set
  `rpy="0 0 3.1416"` on both mesh origins in `uuv.scn`.
- Physics mesh = visual mesh minus the tube's inner cavity surfaces, so the sealed tube counts as displaced
  volume: 30.7 L total (hull material 21.6 L + tube 9.1 L).
- Both meshes are ~49k triangles. Fine to see, slow for hydrodynamics: decimate the physics mesh to ~1-2k
  triangles in Blender (Decimate modifier) and keep it closed.

## Docker

`docker/compose.yaml` mounts `../ws` as `/workspace`, i.e. it expects the layout
`<project>/docker/` next to `<project>/ws/` (colcon workspace). Copy `docker/` there, or edit the volume path.
