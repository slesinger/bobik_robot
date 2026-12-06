# Bobik ROS 2 in containers (workstation)

ROS 2 and everything else the workstation runs for Bobik live in Docker containers; nothing ROS-related is installed on the host. Decision and reasoning: [docs-ai/workstation-ros.md](../docs-ai/workstation-ros.md).

- Image `bobik-ros:lyrical`: ROS 2 **Lyrical Luth** on Ubuntu 26.04 (the host's Ubuntu), Nav2, slam_toolbox, robot_localization, rosbridge, RViz, rqt, rmw_zenoh, and libzmq 4.3.5 **with the draft API** in `/usr/local` (Ubuntu's libzmq has no RADIO/DISH).
- All containers use the **host network and IPC**, so DDS between containers and the ZeroMQ UDP link to the Jetson work as on a host install. DDS discovery is limited to this machine (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`); the Jetson has no ROS and the phone uses rosbridge.
- The project directory `~/projects/bobik` is mounted at the **same path** inside the containers. Old absolute paths (certificates in `bobik_web/cert`, the `protocol_types.h` symlink) keep working.
- The container user has the host UID, so build output is owned by `honza`.

## Layout

```
~/projects/bobik/
├── bobik_robot/docker/   ← this directory: Dockerfile, compose.yaml, ros.sh
└── ros_ws/               ← colcon workspace (not a git repo, can be deleted and rebuilt)
    ├── src/bobik_robot -> ../../bobik_robot      (symlinks made by ros.sh)
    ├── src/bobik_bridge -> ../../bobik_bridge
    ├── src/bobik_interfaces -> ../../bobik_interfaces
    ├── build/ install/ log/
    └── log/ros/          ← ROS node logs (ROS_LOG_DIR)
```

## Use

Optional alias: `alias ros=~/projects/bobik/bobik_robot/docker/ros.sh`.

| Command | What it does |
|---|---|
| `ros.sh image` | Build or rebuild the image (about 10 min the first time) |
| `ros.sh shell` | Shell in a fresh container. ROS and the workspace are sourced; `cb` = `colcon build --symlink-install` + re-source |
| `ros.sh build [colcon args]` | Build the workspace, e.g. `ros.sh build --packages-select bobik_bridge` |
| `ros.sh run ros2 topic list` | Run one command |
| `ros.sh rviz` | RViz (X11 through XWayland, AMD GPU through `/dev/dri`) |
| `ros.sh up description` | Start long-running services in the background |
| `ros.sh ps` / `logs [svc]` / `down` | Status, logs, stop everything |

Services in [compose.yaml](compose.yaml): `dev`, `rviz` (tools); `bridge`, `description`, `rosbridge` (robot). One container per long-running part, so each can be restarted alone. None starts on boot.

> **`bridge` forwards `/cmd_vel` to the robot.** Starting it is the same as starting `bobik_bridge` on the host: the robot rules in [plan.md](../docs-ai/plan.md) §0.3 apply.

## Notes

- `ros2 topic list` in a one-shot `ros.sh run` may miss topics (the CLI daemon starts fresh in every container); add `--no-daemon`, or use a long-lived `ros.sh shell`.
- Several shells: each `ros.sh shell` is its own container; they all see each other's topics.
- Software installed in a shell with `sudo apt` disappears when the container ends. Add permanent packages to the [Dockerfile](Dockerfile) and run `ros.sh image`.
- Other ROS distro: `ROS_DISTRO=jazzy ros.sh image` (the image tag follows the distro).
- RViz does not open: run `ros.sh rviz` from a terminal of the desktop session (it needs `DISPLAY` and `XAUTHORITY`); `ros.sh logs rviz` shows the error.
- Remove everything: `ros.sh down; docker image rm bobik-ros:lyrical; rm -rf ~/projects/bobik/ros_ws`.
