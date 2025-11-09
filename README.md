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

## Phase 3 ROS ノード

起動:

```bash
roslaunch robstride_driver single_motor.launch
# または
rosrun robstride_driver robstride_driver_node _can_iface:=can0 _motor_id:=127
```

主なパラメータ (`~` はプライベートパラメータ):

| Name | Default | 説明 |
| --- | --- | --- |
| `~can_iface` | `can0` | 使用する socketCAN 名前 |
| `~motor_id` | `127` | ターゲット motor_id (0x00-0xFF) |
| `~host_id` | `0xFD` | CAN ID 中のホスト側フィールド |
| `~joint_name` | `robstride_joint` | Publish する JointState の name |
| `~angle_scale` | `0.001` | Type2 angle raw に掛けるスケール |
| `~velocity_scale` | `0.001` | velocity raw スケール |
| `~torque_scale` | `0.001` | torque raw スケール |
| `~temperature_scale` | `0.1` | temperature raw スケール（ログ用途） |
| `~auto_disable_after_enable` | `true` | Enable呼び出し後に自動でDisableを送る（フェーズ3検証用、安全側）|
| `~auto_disable_delay_ms` | `200` | 自動Disableまでの待ち時間 |
| `~initial_handshake` | `true` | ノード起動直後に Enable→Disable を1回送ってType2受信を促す |

公開トピック:

* `/robstride/joint_state` (`sensor_msgs/JointState`)

提供サービス:

* `/robstride/enable` (`std_srvs/Trigger`)
* `/robstride/disable` (`robstride_driver/Disable`) … `clear_fault` を指定してトルクオフ/フォルトクリア
* `/robstride/set_zero` (`std_srvs/Trigger`) … Type6 Zero を送信

フェーズ3の確認:

1. `rosservice call /robstride/enable` … Enable フレームが送出される
2. `rostopic echo /robstride/joint_state` … Type2 を取得できれば position/velocity/effort が流れる
3. `rosservice call /robstride/disable '{clear_fault: false}'` … Disable フレーム送出

※ 実機ではDisable送信時にType2が返ってくる構成のため、デフォルトではEnable後に自動でDisableを送ってステータスだけ確認するモードになっています。モータを励磁したままにしたい場合は `auto_disable_after_enable:=false` や `initial_handshake:=false` にしてください。

## Phase 4 Diagnostics / Safety

追加パラメータ:

| Name | Default | 説明 |
| --- | --- | --- |
| `~diagnostics_hz` | `10.0` | `/diagnostics` Publish周期 (Hz) |
| `~timeout_ms` | `500.0` | Type2受信が途絶えてエラー扱いにするまでの閾値 |
| `~auto_disable_on_fault` | `false` | `ERROR` 検出時に自動でDisableを送る |

ノード起動中は `/diagnostics` (`diagnostic_msgs/DiagnosticArray`) に `robstride_motor_<id>` ステータスを10HzでPublishします。`WARN` はDisabled状態、`ERROR` は通信タイムアウト等を表します。`~auto_disable_on_fault:=true` の場合、`ERROR` 検出で即座にDisableを送信し、安全側に倒します。
