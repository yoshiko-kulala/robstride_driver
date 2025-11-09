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
| `~angle_min_rad` / `~angle_max_rad` | `-12.57 / 12.57` | Type2 angle raw の範囲（rad） |
| `~velocity_min_rad_s` / `~velocity_max_rad_s` | `-20.0 / 20.0` | 速度の範囲（rad/s） |
| `~torque_min_nm` / `~torque_max_nm` | `-60.0 / 60.0` | 推定トルクの範囲（Nm） |
| `~temperature_c_per_count` | `0.1` | 温度 raw を実温度へ変換する係数（RS03既定） |
| `~auto_disable_after_enable` | `false` | Enable呼び出し後に自動でDisableを送る（検証時のみ true に）|
| `~auto_disable_delay_ms` | `200` | 自動Disableまでの待ち時間 |
| `~initial_handshake` | `false` | 起動直後に Enable→Disable を差し込みたい場合のみ true |

公開トピック:

* `/robstride/<id>/feedback/joint_state` (`sensor_msgs/JointState`) … フィードバック専用

提供サービス:

* `/robstride/enable` (`std_srvs/Trigger`)
* `/robstride/disable` (`robstride_driver/Disable`) … `clear_fault` を指定してトルクオフ/フォルトクリア
* `/robstride/set_zero` (`std_srvs/Trigger`) … Type6 Zero を送信
* `/robstride/<id>/set_run_mode` (`robstride_driver/SetRunMode`) … run_mode 2/3/5 を切り替え

フェーズ3の確認:

1. `rosservice call /robstride/enable` … Enable フレームが送出される
2. `rostopic echo /robstride/<id>/feedback/joint_state` … Type2 を取得できれば position/velocity/effort が流れる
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

Type2フィードバック（角度/速度/トルク/温度）は黙っていると16bit raw値で返りますが、ノード側で `angle_*` / `velocity_*` / `torque_*` / `temperature_c_per_count` を用いた線形変換を行い、`/diagnostics` と `/feedback/joint_state` には実単位（rad, rad/s, Nm, ℃）で流れるようになっています。実機に合わせて範囲を微調整したい場合はこれらパラメータを変更してください。

### 4.1 速度制御（run_mode=2）

追加パラメータ:

| Name | Default | 説明 |
| --- | --- | --- |
| `~run_mode_default` | `2` | 起動時にWriteParamする run_mode |
| `~vel_limit_rad_s` | `20.0` | `/cmd_vel` のクランプ上限（rad/s） |
| `~vel_deadman_timeout_ms` | `300` | 指令タイムアウトでゼロ化＋Disableするまでの時間 |
| `~cmd_rate_hz` | `50` | `spd_ref` を再送する周期 |

I/O:

* Subscribe: `/robstride/<id>/cmd_vel` (`std_msgs/Float32`, rad/s)
* Publish (feedback): `/robstride/<id>/feedback/joint_state`
* Publish (command echo): `/robstride/<id>/command/target_vel`

動作概要:

1. 起動時に `run_mode_default` を Type18 WriteParam で設定し、Enable まで自動実行します。
2. `/cmd_vel` を受け取ると `[-vel_limit, vel_limit]` にサチュレートし、Type18 (`spd_ref`) を送出。
3. `cmd_rate_hz` で直近値を再送。`vel_deadman_timeout_ms` を超えるとゼロを送ってから `Disable`。
4. `/robstride/<id>/set_run_mode` サービスで run_mode を 2/3/5 に切り替え可能（安全のため必ず Disable → WriteParam → optional Enable の順）。

コマンドとフィードバックを明示的に分けているため、rqt_plot 等で「目標 vs 実測」を追いやすく、複数run_mode追加時にも構造を流用できます。
