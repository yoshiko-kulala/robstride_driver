# RobStride Driver (Phase 1-2)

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

## Phase 2 Minimal Interaction

```bash
rosrun robstride_driver robstride_minimal [--if can0] [--host 0xFD] [--motor 0x7F] [--clear-fault]
```

* 起動直後に Type3 Enable → 200 ms 後に Type4 Disable を1回送ります。
* その後は Type2 フィードバックを待ち受け、角度/速度/トルク/温度の生値を表示します。
* `--clear-fault` を付けると Disable の data[0]=1（エラークリア要求）になります。
