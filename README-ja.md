# esasim_ros2_sim
[English](README.md) | 日本語

## 概要
![目標地点へ走るローバーの、実行後の再生](doc/replay.jpg)

[EsaSim](https://esacode.com) のフローから ROS 2 のシミュレーションを動かすための、ブロックと ROS 2 パッケージです。
自分のノードを、書いておいた条件でシミュレータ上のロボットに対して走らせ、実行のたびに記録・数値・合否を残します。

目的は、できたノードを繰り返し評価することです。動かしながら調整する作業は、手元の RViz やシミュレータの画面で行ってください。
フローを 1 回実行すると、次のことをします。

1. EsaSim のワーカー上でシミュレータを起動し、URDF をスポーンする
2. 指定したコマンド（`ros2 launch` の 1 行）で、評価するノードを起動する
3. 決めたシミュレーション時間だけ動かす。1 回だけでも、シナリオの一覧でも実行できる
4. 関節状態とロボットの姿勢を記録する。指定すれば rosbag も記録する
5. シナリオごとに合否を判定し、3D の再生と動画を作る

シミュレータとのやり取りは、[simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces)
とロボット自身のトピックだけで行います。これらに対応した別のシミュレータに差し替えられます。
使って確認したシミュレータは [mujoco_ros2_sim](https://github.com/hijimasa/mujoco_ros2_sim) です。

## 必要なもの
- Ubuntu 24.04 と ROS 2 Jazzy（確認したのはこの組み合わせだけです）
- simulation_interfaces 2.1.0（Jazzy の apt のものは 1.5.1 なので、ソースからビルドします）
- [mujoco_ros2_sim](https://github.com/hijimasa/mujoco_ros2_sim) と
  [simulation_ros2_utils](https://github.com/REACT-ROBOT/simulation_ros2_utils)
- rosbag2 と mcap のストレージ（設定「Record」を使う場合）
- EsaSim のワークスペースと、ROS 2 のワークスペースがあるマシンで動く EsaSim のワーカー

## インストール
EsaSim のワーカーが動くマシンの ROS 2 ワークスペースで、パッケージをビルドします。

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

| パッケージ | 内容 |
|---|---|
| `esasim_ros2_sim` | メタパッケージ |
| `esasim_ros2_sim_bringup` | シミュレータを起動する launch |
| `esasim_ros2_sim_bridge` | ブロックが使う道具。スポーン、記録、シミュレータの開始とステップ送り |
| `esasim_ros2_sim_examples` | 評価するノードの例。`go_to_goal` はローバーを目標地点まで走らせ、`diff_drive_cmd_vel` はその `cmd_vel` を車輪の指令にする |

## EsaSim の準備
ブロックは EsaSim のライブラリには入っていません。自分のワークスペースに追加します。

1. **ブロックを追加する。** [blocks/](blocks/) のフォルダ 1 つがブロック 1 つです。`block.json` が定義（名前・ポート・設定）、
   `backend.py` がコードです（ビューは `frontend.js`）。EsaSim のブロックエディタ
   （[custom blocks](https://esacode.com/docs/custom-blocks)）でそれぞれのブロックを作ります。
   EsaSim の [MCP サーバー](https://esacode.com/docs/mcp)を通して AI アシスタントに作らせることもできます
   （`save_block` ツールが `block.json` の項目とコードを受け取ります）。
2. **ロボットを追加する。** URDF をプロジェクトのアセットに置きます（例: `robots/rover.urdf`）。
   例では mujoco_ros2_sim の `mujoco_ros2_sim_tests/test/urdf/rover.urdf` を使っています。
3. **フローを作る。** [flows/rover-drive-to-goal.json](flows/rover-drive-to-goal.json) が、下の例のグラフです。
   EsaSim のフローの形式（MCP サーバーの `create_flow` が受け取る形）で書いてあります。
   `ws-` で始まるノードの種類は手順 1 のブロックです。ワークスペースで別の id が付いた場合は書き換えます。
4. **Setup file を確かめる。** ROS 2 を使うブロックには設定「Setup file」があります。
   上でビルドしたワークスペースの `setup.bash` を指定します（既定は `~/ros2_ws/install/setup.bash`）。

| ブロック | 内容 |
|---|---|
| [ros2-simulation](blocks/ros2-simulation/) | シミュレータを起動して URDF をスポーンし、評価するノードを起動して、決めたシミュレーション時間だけ動かす。関節状態とロボットの姿勢（`.jsonl`）と rosbag を記録する |
| [evaluate-drive-to-goal](blocks/evaluate-drive-to-goal/) | 記録した移動ロボットの走行を判定する（目標に着いたか、時間内か、傾かなかったか）。`metrics.json`・`results.csv`・`path.csv` を出す |
| [urdf-to-robot-model](blocks/urdf-to-robot-model/) | URDF を、EsaSim の 3D ビューが描くロボットモデルにする |
| [robot-states-to-3d-scene](blocks/robot-states-to-3d-scene/) | ロボットモデルと記録から、3D ビューと Render ブロック向けの 3D シーンを作る |
| [stream-diagnostics](blocks/stream-diagnostics/) | ライブの値がブラウザに届く遅れを測るビュー |

## 例: ローバーを目標地点まで走らせる
例のフローは、`esasim_ros2_sim_examples` の `go_to_goal` ノードを 5 つのシナリオで走らせ、それぞれを判定します。

```
URDF ─┬─ ROS 2 simulation ─┬─ Evaluate drive to goal ─── 数値・表・グラフ
      │                    │            │
      └─ Robot model ──────┴─ Robot states to 3D scene ─┬─ 3D view
                                                        └─ Render ─── Video
```

`ros2-simulation` の設定:

| 設定 | 値 |
|---|---|
| Launch | `ros2 launch esasim_ros2_sim_examples rover_go_to_goal.launch.py goal_x:={goal_x} goal_y:={goal_y}` |
| Seconds it runs | 25 |
| Entity name | rover |
| Lockstep | `/rover/joint_command` |
| Record (rosbag) | `/clock /rover/cmd_vel /rover/ground_truth /rover/joint_states /rover/joint_command` |
| Scenarios | 下のとおり |

```
near      goal_x=1  goal_y=0
diagonal  goal_x=3  goal_y=2
behind    goal_x=-2 goal_y=1
turned    goal_x=3  goal_y=2 pose="0 0 0 3.14"
far       goal_x=9  goal_y=0
```

`evaluate-drive-to-goal` の設定は、Goal `{goal_x} {goal_y}`、Tolerance 0.1、Time limit 15、Largest tilt 10 です。
`results.csv` は 1 シナリオ 1 行になります。

| scenario | passed | final_distance_m | time_to_goal_s | max_tilt_deg |
|---|---|---|---|---|
| near | 1 | 0.049 | 2.60 | 0.79 |
| diagonal | 1 | 0.049 | 7.92 | 0.84 |
| behind | 1 | 0.049 | 6.48 | 0.57 |
| turned | 1 | 0.049 | 9.12 | 0.58 |
| far | 0 | 0.049 | 18.60 | 0.79 |

`far` は目標に着きますが、15 秒以内ではありません。そのため実行全体は不合格です
（`metrics.json` は `passed` が 0、`scenarios_passed` が 4）。

## 自分のノードを評価する
- ノードを起動するコマンドを「Launch」に書きます。ロボットのスポーン後に Setup file のワークスペースで実行され、
  実行の終了とともに止められます。
- ノードには `use_sim_time:=true` を付けます。
- 条件は「Scenarios」に 1 行 1 回で書きます。行は、名前と `key=value` の並びです。
  - `seconds` `pose` `realtime_factor` `world` `launch` `commands` は、その名前の設定を置き換えます。
  - どの key も、Launch と Commands の `{key}`、および `evaluate-drive-to-goal` の Goal の `{key}` を埋めます。
  - シミュレータはシナリオごとに起動し直します。出力は、シナリオごとの `<名前>.jsonl` と、値を書いた `scenarios.json` です。
- `evaluate-drive-to-goal` が判定するのは、目標地点への走行です。ほかのタスクでは、同じ記録を読むブロックを書きます。
  記録は 1 行に 1 つの JSON オブジェクトです: `{"t": 秒, "<関節名>": 位置, "base:x": ..., "base:y": ..., "base:z": ...,
  "base:yaw": ..., "base:pitch": ..., "base:roll": ...}`

## 実行の流れ
### 走行の始まり方
シミュレータは一時停止で起動します。ロボットのスポーン、ノードの起動、rosbag の記録の準備が済んでから動き出すので、
ノードの起動にかかる時間は結果にも記録にも入りません。

- 「準備が済んだ」とは、ROS のグラフ（ノード・トピック・発行者・購読者）が「Quiet time before the start」（既定 2 秒）の間
  変わらないことです。起動の遅いノードでは長くします。この時間 + 30 秒たっても落ち着かないときは、
  待った理由をログに書いて動かし始めます。
- 記録の時刻 `t` は、シミュレーションが動き出したときが 0 です。

### ステップ同期と、時計で進める方法
既定では、シミュレータは「Real-time factor」の速さで時計どおりに進み、ノードを待ちません。
同じシナリオでも実行ごとに結果が少し違い、速くするほど差が広がります。

「Lockstep」に、ノードが応答を出すトピック（例では `/rover/joint_command`）を書くと、シミュレータは 1 ステップ（0.02 秒）
進むたびに、各トピックに新しいメッセージが来るのを待ってから次へ進みます。同じ条件の実行は、完全に同じ結果になります。
例では、1 台のマシンでの 10 回と、EsaSim での繰り返しの実行で、記録がバイト単位で一致しました。

- 速さはノードの応答で決まります（例では実時間の 2〜7 倍）。Real-time factor は使いません。
- トピックは、1 ステップに 1 回メッセージが出るものにします。周期の長いノードでは
  「Lockstep: steps per cycle」を合わせます（0.1 秒周期なら 5）。
- 「Lockstep: timeout」の間に応答が来ないステップは、待たずに進みます。その数はログと結果（`sync_unanswered`）に出ます。
  0 でない実行は、同期が取れていません。
- 待つのは書いたトピックだけです。そこに至る途中のノードは同期に入りますが、枝分かれした先のノードは入りません。

例（目標 (3, 2)、後ろ向きスタート、14 秒）を、時計で進める方法で 10 回ずつ走らせた結果:

| Real-time factor | 到達時間の幅 | 最終誤差 |
|---|---|---|
| 1 | 0.00 秒 | 0.047〜0.049 m |
| 4 | 0.02 秒 | 0.045〜0.047 m |
| 8 | 0.10 秒 | 0.037〜0.044 m |
| 16 | 0.14 秒 | 0.033〜0.039 m |

4 までは、合否が変わらない程度の差でした。処理の重いノードや遅いマシンでは、もっと低い値で差が出ます。
記録そのものは、どの速さでも欠けませんでした。

### 記録
- **関節状態と姿勢。** 各行に、関節の位置と、床の上を動くロボットではシミュレーションの同じ時刻の姿勢が入ります。
  姿勢はシミュレータに問い合わせ（`/get_entity_state`）、関節状態の時刻に補間します。
  シミュレータの真値のトピックと比べた位置の差は、16 倍速でも最大 0.5 mm でした。
- **rosbag。** 「Record (rosbag)」に `all` またはトピック名を書きます。出力「Bags」に、シナリオごとの rosbag2 のフォルダ
  （`metadata.yaml` と `.mcap`）ができます。時刻はシミュレーション時間で、実行の最初のステップから入ります。

### 再生
`robot-states-to-3d-scene` は、記録の関節からリンクごとの位置を計算するので、車輪や腕も動きます。
シーンは実行後に EsaSim の 3D ビューで再生でき、シナリオごとに合否が付きます。Render ブロックはシナリオごとの動画にします。
「Marker」は、目標などの位置の床に円を描きます（`{goal_x} {goal_y}`）。

## コマンドラインの道具
`esasim_ros2_sim_bridge` の道具は EsaSim に依存せず、端末でも使えます。

```bash
# シミュレータを起動する
ros2 launch esasim_ros2_sim_bringup sim.launch.py [backend:=mujoco] [world:=<world file>] \
    [start_paused:=true] [realtime_factor:=1.0] [gui:=true]

# URDF を /spawn_entity でスポーンする
ros2 run esasim_ros2_sim_bridge spawn_urdf <robot.urdf> <name> [x y z yaw]

# 関節状態とエンティティの姿勢を JSON 行で出す
ros2 run esasim_ros2_sim_bridge joint_states_jsonl --ros-args \
    -p topic:=/robot/joint_states [-p entity:=<name>] [-p rate:=30.0]

# 一時停止中のシミュレータを、ROS のグラフが落ち着いたら動かす
ros2 run esasim_ros2_sim_bridge play_when_ready --expect-change --settle 2

# 一時停止中のシミュレータを、ノードと同期してステップ送りする
ros2 run esasim_ros2_sim_bridge step_sync --wait /rover/joint_command

# URDF を EsaSim の 3D ビューのロボットモデル（esasim.robot/1）にする
ros2 run esasim_ros2_sim_bridge urdf_to_robot_json <robot.urdf> <out.robot.json>

# 標準入力の JSON 行を関節指令として出す
echo '{"wheel_joint": {"velocity": 2.0}}' | \
    ros2 run esasim_ros2_sim_bridge joint_commands_stdin --ros-args -p topic:=/robot/joint_command
```

各道具のオプションは、[esasim_ros2_sim_bridge](esasim_ros2_sim_bridge/esasim_ros2_sim_bridge/)
のソースファイルの先頭に書いてあります。

## 分かっている制限
- **確認したロボットは 1 つ。** ここにあるものはすべて、mujoco_ros2_sim 上で、例のローバーとその制御で確認しました。
  メッシュのロボット、ほかのシミュレータ、1 以外の「Lockstep: steps per cycle」は確認していません。
- **ライブの表示。** 実行中の 3D ビューは、ワーカーから EsaSim への通信が遅れると、10 秒以上遅れてまとめて動くことがあります。
  実行の確認は、記録と再生で行ってください。
- **メッシュのロボットの 3D 表示。** メッシュのリンクは、モデルファイルとしてビューに送られます。
  ファイルが届くまで、ビューはリンクの外形寸法の箱を描き、届いたあとも「Reading <ファイル名>…」の表示が残ります。
  箱・円柱・球はすぐに描かれます。
- **実行は一度に 1 つ。** 同じマシンで同じ ROS ドメイン ID の実行を 2 つ動かすと、互いのトピックが見えます。

## ライセンス
Apache-2.0
