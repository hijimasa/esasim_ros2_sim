# esasim_ros2_sim

[EsaSim](https://esacode.com) のフローから ROS 2 のシミュレーションを動かすためのパッケージ群。
シミュレータとは [simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces)
とロボットのトピックだけでやり取りするので、バックエンドを替えても他の部分はそのまま使える。
現在のバックエンドは [mujoco_ros2_sim](https://github.com/hijimasa/mujoco_ros2_sim)。

## パッケージ

| パッケージ | 内容 |
|---|---|
| `esasim_ros2_sim` | メタパッケージ |
| `esasim_ros2_sim_bringup` | シミュレータを起動する launch |
| `esasim_ros2_sim_bridge` | EsaSim のブロックが起動するノード。ROS 2 のトピックを JSON 行として標準出力に出す |

EsaSim のブロックのコードは `blocks/<ブロック名>/backend.py` に置く。EsaSim に登録したものと同じ内容で、
ここが元。変えたら EsaSim 側のブロックも新しい版にする。

## ビルド

`mujoco_ros2_sim` とその依存を同じワークスペースに置く。simulation_interfaces は 2.1.0 が要る
（Jazzy の apt のものは 1.5.1 なので、ソースから入れる）。

```bash
cd ~/ros2_ws/src
git clone --branch 2.1.0 https://github.com/ros-simulation/simulation_interfaces
git clone https://github.com/REACT-ROBOT/simulation_ros2_utils
git clone https://github.com/hijimasa/mujoco_ros2_sim
git clone https://github.com/hijimasa/esasim_ros2_sim
cd ~/ros2_ws
colcon build --packages-up-to esasim_ros2_sim
source install/setup.bash
```

## 使い方

シミュレータを起動する。ロボットは `/spawn_entity` で出す。

```bash
ros2 launch esasim_ros2_sim_bringup sim.launch.py [backend:=mujoco] [world:=<world file>] \
    [start_paused:=true] [realtime_factor:=1.0] [gui:=true]
```

関節角を EsaSim の 3D ビュー向けの JSON 行にする。

```bash
ros2 run esasim_ros2_sim_bridge joint_states_jsonl --ros-args \
    -p topic:=/robot/joint_states [-p rate:=30.0] [-p robot:=<ビューでの名前>]
```

```json
{"channel": "joints", "data": {"joints": {"j1": 0.5, "j2": -1.0}, "units": "rad"}}
```

ブロックはこの各行を `ctx.telemetry(channel, data)` に渡す。

そのほかのコマンド。

```bash
# URDF を 3D ビューのロボットモデル（esasim.robot/1）にする
ros2 run esasim_ros2_sim_bridge urdf_to_robot_json <robot.urdf> <out.robot.json>

# URDF を /spawn_entity でスポーンする（シミュレータの起動を待つ）
ros2 run esasim_ros2_sim_bridge spawn_urdf <robot.urdf> <name> [x y z yaw]

# 標準入力の JSON 行を関節指令として出し続ける
echo '{"wheel_joint": {"velocity": 2.0}}' | \
    ros2 run esasim_ros2_sim_bridge joint_commands_stdin --ros-args -p topic:=/robot/joint_command
```

## EsaSim のブロック

| ブロック | 内容 |
|---|---|
| `blocks/urdf-to-robot-model` | URDF → ロボットモデル。3D ビューにつなぐ |
| `blocks/ros2-simulation` | シミュレータを起動して URDF をスポーンし、関節を指令して、関節角を 3D ビューに流す |

どちらもワーカーにこのワークスペースがビルドされている前提で、設定「Setup file」に `setup.bash` の場所を書く。

## ライセンス

Apache-2.0
