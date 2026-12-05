# rabbits_bridge

[![CI](https://github.com/rabbits-robotics/rabbits_bridge/actions/workflows/ci.yml/badge.svg)](https://github.com/rabbits-robotics/rabbits_bridge/actions/workflows/ci.yml)

上位コントローラ（ROS 2）と機体のファームウェアをつなぐノード。

## 構成

| ノード | 役割 |
|---|---|
| `robot_bridge_node` | [rabcl](https://github.com/rabbits-robotics/rabcl) の共通プロトコルで、ファームウェアとシリアル通信する |
| `transceiver_module_bridge_node` | ATTRACTS のトランシーバーモジュールの UART を読んで配信する。受信のみ |
| `stm32_bridge_node` | 共通プロトコルより前の旧形式（固定長パケット）で通信する |

機体ごとのパラメータは `config/機体名.yaml` に置く。

## インターフェース

### robot_bridge_node

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 出力 | `joint_states` | `sensor_msgs/JointState` | モータのフィードバック |
| 出力 | `motor_status` | `rabbits_msgs/MotorStatus` | モータの温度とエラーコード。`joint_states` と同じ時刻、同じ関節の並び |
| 出力 | `motor_commands` | `sensor_msgs/JointState` | ファームウェアがモータに出している指令 |
| 出力 | `imu/data` | `sensor_msgs/Imu` | frame_id は `imu_link` |
| 出力 | `firmware_reboot` | `std_msgs/Empty` | ファームウェアの再起動を検出したときに 1 回 |
| 入力 | `reference_command` | `rabbits_msgs/ReferenceCommand` | 機体への指令 |

| パラメータ | 内容 |
|---|---|
| `device` | シリアルデバイス |
| `baud` | ボーレート |
| `joints` | 関節番号順の関節名 |
| `modes` | モード番号順のモード名 |

### transceiver_module_bridge_node

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 出力 | `game_data_input` | `rabbits_msgs/GameDataInput` | キーとマウス |
| 出力 | `game_data_robot` | `rabbits_msgs/GameDataRobot` | HP と熱量 |

| パラメータ | 既定 | 内容 |
|---|---|---|
| `device` | `/dev/ttyUSB0` | モジュールの UART |
| `baud` | 115200 | モジュールの仕様で固定 |

## 使い方

```bash
ros2 launch rabbits_bridge robot_bridge.launch.py config:=$(ros2 pkg prefix rabbits_bridge)/share/rabbits_bridge/config/gamma.yaml
ros2 launch rabbits_bridge transceiver_module_bridge.launch.py device:=/dev/ttyAMA0
```

機体を通しで動かす launch は [rabbits_bringup](https://github.com/rabbits-robotics/rabbits_bringup) にある。

## ビルド・テスト

```bash
colcon build --packages-up-to rabbits_bridge
colcon test --packages-select rabbits_bridge
colcon test-result --verbose
```

テストは実機なしで動く。シリアルを socketpair と擬似端末に置き換えている。

## 運用上の注意

- USB-UART 変換は `/dev/serial/by-id/...` の名前で指定する。ポート番号が入れ替わっても同じ機器を開ける
- `joints` と `modes` は、ファームウェアの定義と同じ並びにする。関節名は URDF と同じにする

## 設計方針

- 機体に依らない。機体による違いは、パラメータの YAML（デバイス、関節名とモード名の並び）だけにする
- シリアルが開けないとき、動作中に切れたときは、ノードを終える。つなぎ直しはノードの中で行わず、起動側（launch と systemd）に任せる
- ファームウェアの再起動を検出したら `firmware_reboot` を出す。上位コントローラ側が持つ基準（視点の目標など）を、ファームウェアの起動時の状態に合わせ直すため。bridge の起動後に初めて状態を受けたときも出す
- トランシーバーモジュールからの入力が途絶えたら、全部離した状態を 1 回出して止める。押したままの入力が残らないようにするため

## ライセンス

MIT。[LICENSE](./LICENSE) を参照。
