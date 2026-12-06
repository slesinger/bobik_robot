# Workstation ROS 2 in containers

> Decided 2026-12-05 (Honza asked for a more isolated install than the old host install of Foxy/Humble). Set up the same day while the robot was off. How to use it: [docker/README.md](../docker/README.md).

## Decision

- ROS 2 and everything else the workstation runs for Bobik runs in **Docker containers**. The host gets no ROS packages.
- Distro: **ROS 2 Lyrical Luth** (the 2026 LTS), on Ubuntu 26.04 in the image, the same Ubuntu as the host. This fulfils "latest Ubuntu + latest ROS 2 LTS" in [plan.md](plan.md) Phase 1.
- **One image, several containers** (Docker Compose). Each long-running part (bridge, robot description, rosbridge, RViz) runs in its own container from the same image, so it can be restarted alone. Interactive work runs in throw-away `dev` containers.

## Why this works without the usual container trouble

| Concern | Solution |
|---|---|
| DDS discovery between containers | `network_mode: host` and `ipc: host` for all containers: same network and shared memory as a host install. Tested: a publisher in one container, `ros2 topic echo` in another |
| ZeroMQ UDP link to the Jetson (`192.168.1.21:7654`, local port 7655) | Host network, nothing to map |
| Keeping DDS traffic off the WiFi | `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. The Jetson has no ROS; the phone uses rosbridge (websocket), not DDS |
| RViz and other GUIs | X11 through XWayland (`/tmp/.X11-unix` + the current XAUTHORITY cookie), AMD GPU through `/dev/dri`. Tested: RViz reports OpenGL 4.6 and shows the robot model |
| File ownership in the workspace | Container user `honza` with the host UID/GID 1000 |
| Hard-coded absolute paths in old code | `~/projects/bobik` is mounted at the same path inside the containers |
| libzmq RADIO/DISH (draft API) | Ubuntu's libzmq has no draft API. The image builds libzmq 4.3.5 with drafts into `/usr/local`. Ubuntu's libzmq5 stays installed (Nav2's BehaviorTree.CPP needs it); same version and ABI, `/usr/local/lib` wins in the loader cache, and the image build checks this |
| Safety | No service starts on boot. `bridge` forwards `/cmd_vel` to the robot; starting it falls under the robot rules in [plan.md](plan.md) §0.3 |

Not chosen: distrobox/toolbox (less isolation, shares the home directory), a ROS install on the host (what Honza wanted to avoid), Gazebo in the image now (big; add `ros-lyrical-ros-gz` when plan layer 4 starts).

## State after setup (2026-12-05)

- Image `bobik-ros:lyrical`, 5.75 GB: rviz2 (+ IMU plugin), xacro, robot/joint state publishers, robot_localization, navigation2 + nav2_bringup, slam_toolbox, rosbridge_server, teleop_twist_keyboard, tf2 tools, rqt, rmw_zenoh, build tools.
- Workspace `~/projects/bobik/ros_ws` (not a git repo), packages linked from the sibling repositories: `bobik_robot`, `bobik_bridge`, `bobik_interfaces`.

| Package | Builds on Lyrical | Note |
|---|---|---|
| `bobik_interfaces` | yes | Still lacks `HumanQuery.srv` ([repositories.md](repositories.md)) |
| `bobik_robot` | yes | `package.xml` depends on a non-existent `bobik_description` (colcon ignores it). The node `bobik_robot` will fail on the missing `HumanQuery` and the old dialogflow skills; not tried. URDF mesh paths changed from `file:///home/honza/ros2_foxy/...` to `package://bobik_robot/meshes/...` (uncommitted) |
| `bobik_bridge` | yes, after porting (uncommitted) | `ament_target_dependencies` is gone in Lyrical: CMake now links targets. `protocol_types.h` is taken from `../bobik_arduino/lib/protocol` (it was missing from the repo). tf2 headers `.h` -> `.hpp`. Links the draft libzmq at run time (checked with `ldd`). **Not run yet** (needs the robot) |

- Tested without the robot: DDS between containers, `description` service (robot_state_publisher publishes `/robot_description` with 10 links and `/tf_static`), RViz with the model and no errors.
- The legacy launch file `launch/bobik_robot.launch.py` was not run: it starts everything at once, including Nav2 with Foxy-era parameters and the `bobik_robot` node. The compose services start the parts one by one instead.

## Next steps

1. With the robot on: `ros.sh up bridge`, check `/odom`, `/joint_states`, `/scan`, `/imu`, then teleop. The bridge sends one command per `Twist`, so the publisher must repeat faster than every 125 ms (teleop_twist_keyboard publishes once per key press; check it or use a repeating publisher).
2. Commit the `bobik_bridge` port and the URDF fix after that test.
3. Nav2/SLAM parameters for Lyrical (the Foxy `nav2_params.yaml` will need updating), when navigation work starts.
