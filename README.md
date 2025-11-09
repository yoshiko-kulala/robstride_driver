# RobStride Driver (Phase 1)

This package houses the incremental RobStride03 driver implementation. The first
deliverable is a standalone socketCAN test utility that sends a dummy frame and
prints everything it reads back.

## Build

```bash
cd ~/catkin_ws
catkin build robstride_driver
source devel/setup.bash
```

## Run

```bash
rosrun robstride_driver can_test [can_interface]
```

* `can_interface` defaults to `can0`.
* When it launches, the tool sends a zero-filled extended frame and then blocks,
  printing all received frames until you press `Ctrl+C`.
