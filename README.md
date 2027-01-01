# esasim_ros2_sim

[EsaSim](https://esacode.com) のフローから ROS 2 のシミュレーションを動かし、自分のノードを決めた条件で走らせて、
記録と合否を残すためのパッケージ群。動かしながら調整する作業は手元の RViz やシミュレータの GUI で行い、
ここにあるものは、できたものを繰り返し評価するのに使う。
シミュレータとは [simulation_interfaces](https://github.com/ros-simulation/simulation_interfaces)
とロボットのトピックだけでやり取りするので、バックエンドを替えても他の部分はそのまま使える。
現在のバックエンドは [mujoco_ros2_sim](https://github.com/hijimasa/mujoco_ros2_sim)。

## パッケージ

| パッケージ | 内容 |
|---|---|
| `esasim_ros2_sim` | メタパッケージ |
| `esasim_ros2_sim_bringup` | シミュレータを起動する launch |
| `esasim_ros2_sim_bridge` | EsaSim のブロックが起動するノード。ROS 2 のトピックを JSON 行として標準出力に出す |
| `esasim_ros2_sim_examples` | 評価するノードの例。ローバーを目標地点まで走らせる `go_to_goal` と、その `cmd_vel` を車輪の指令にする `diff_drive_cmd_vel` |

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
    -p topic:=/robot/joint_states [-p rate:=30.0] [-p robot:=<ビューでの名前>] [-p entity:=<エンティティ名>]
```

```json
{"channel": "joints", "stamp": 12.34, "data": {"joints": {"j1": 0.5, "j2": -1.0}, "units": "rad"}}
```

ブロックはこの各行の `channel` と `data` を `ctx.telemetry(channel, data)` に渡す。`stamp` は関節状態の時刻
（シミュレーション時間、秒）で、ブロックは記録の時刻にこれを使う。

`rate` は上限で、関節状態のメッセージを時刻で等間隔に間引く（50 Hz の元から `rate:=30.0` なら 25 Hz）。

`entity` を付けると、関節状態が届くたびに `/get_entity_state` でそのエンティティの姿勢を取り、同じ行に
`base:x` `base:y` `base:z`（m）と `base:yaw` `base:pitch` `base:roll`（rad、連続）として入れる。
床の上を動くロボット用で、`urdf_to_robot_json` はルートリンクが `world` でない URDF のモデルの根元に、
同じ名前の 6 つの関節を足す。3D ビューはこれでロボット全体を動かす。

そのほかのコマンド。

```bash
# URDF を 3D ビューのロボットモデル（esasim.robot/1）にする
ros2 run esasim_ros2_sim_bridge urdf_to_robot_json <robot.urdf> <out.robot.json>

# URDF を /spawn_entity でスポーンする（シミュレータの起動を待つ）
ros2 run esasim_ros2_sim_bridge spawn_urdf <robot.urdf> <name> [x y z yaw]

# 一時停止中のシミュレータを、ROS のグラフが落ち着いたら動かす
ros2 run esasim_ros2_sim_bridge play_when_ready --expect-change --settle 2

# 標準入力の JSON 行を関節指令として出し続ける
echo '{"wheel_joint": {"velocity": 2.0}}' | \
    ros2 run esasim_ros2_sim_bridge joint_commands_stdin --ros-args -p topic:=/robot/joint_command
```

## EsaSim のブロック

| ブロック | 内容 |
|---|---|
| `blocks/urdf-to-robot-model` | URDF → ロボットモデル。3D ビューにつなぐ |
| `blocks/ros2-simulation` | シミュレータを起動して URDF をスポーンし、設定「Launch」のコマンドで評価するノードを起動して、シミュレーション時間で決めた秒数だけ動かす。関節角（動くロボットは姿勢も）を `joint_states.jsonl` に、設定「Record」があれば rosbag にも記録し、その一部を 3D ビューに流す |
| `blocks/evaluate-drive-to-goal` | 記録から、移動ロボットが目標に着いたか・時間内か・傾かなかったかを判定し、`metrics.json`・`results.csv`・`path.csv` を出す |
| `blocks/robot-states-to-3d-scene` | ロボットモデルと記録から、実行後に再生できる 3D シーン（`scene.json` とリンクごとの GLB）を作る。3D ビューと Render につなぐ |
| `blocks/stream-diagnostics` | ビュー。ライブの値がブラウザに届く間隔や遅れを測り、実行のログに送る |

`urdf-to-robot-model` と `ros2-simulation` はワーカーにこのワークスペースがビルドされている前提で、設定「Setup file」に `setup.bash` の場所を書く。
ビューのコードは `blocks/<ブロック名>/frontend.js`。

ライブの表示は、ワーカーから EsaSim への通信が遅れると、止まってからまとめて進む（10 秒以上遅れることがある）。
動きを確かめるときは記録のほうを見る。

### 例: ローバーを目標地点まで走らせて評価する

`ros2-simulation` の設定:

| 設定 | 値 |
|---|---|
| Launch | `ros2 launch esasim_ros2_sim_examples rover_go_to_goal.launch.py goal_x:=3.0 goal_y:=2.0` |
| Seconds it runs | 25 |
| Entity name | rover（URDF は `mujoco_ros2_sim_tests/test/urdf/rover.urdf`） |

その「Joint states」を `evaluate-drive-to-goal`（Goal `3 2`、Tolerance 0.1、Time limit 20）につなぐ。
自分のノードを評価するときは、Launch を自分の launch に替える。ノードには `use_sim_time:=true` を付ける。

条件を変えて繰り返すときは、`ros2-simulation` の設定「Scenarios」に 1 行 1 回で書く。行は名前と `key=value` の並び。

```
near      goal_x=1  goal_y=0
turned    goal_x=3  goal_y=2 pose="0 0 0 3.14"
far       goal_x=9  goal_y=0
```

- `seconds` `pose` `realtime_factor` `world` `launch` `commands` はその名前の設定を置き換える。
- どの key も、Launch と Commands の `{key}` を埋める（Launch を `... goal_x:={goal_x} goal_y:={goal_y}` と書く）。
- シナリオごとにシミュレータを起動し直して順に実行し、`<名前>.jsonl` と、各シナリオの値を書いた `scenarios.json` を出す。
- `evaluate-drive-to-goal` の Goal にも `{goal_x} {goal_y}` と書ける。結果は 1 シナリオ 1 行の `results.csv` と、全体の `metrics.json`
  （`passed` は全部合格で 1）。

知っておくこと:

- 記録の時刻 `t` はシミュレーションが動き出したときが 0。ノードはその前に立ち上がっている（下の「走行の始まり方」）ので、
  `evaluate-drive-to-goal` の `start_delay_s`（ロボットが動き始めるまでの時間）は例で 0.04 秒になる。到達時間はそこから測る。
- シミュレータはノードの応答を待たずに進むので、同じ条件でも結果は少しずつ違い、「Real-time factor」を上げるほど差が広がる。
  例のローバー（目標 (3, 2)、後ろ向きスタート、14 秒）を速度ごとに 10 回走らせた結果:

  | Real-time factor | 到達時間の幅 | 最終誤差 | 記録できた関節状態（満数 701） |
  |---|---|---|---|
  | 1 | 0.00 秒（全回 9.12 秒） | 0.047〜0.049 m | 701 |
  | 4 | 0.02 秒 | 0.045〜0.047 m | 701 |
  | 8 | 0.10 秒 | 0.037〜0.044 m | 701 |
  | 16 | 0.14 秒 | 0.033〜0.039 m | 701 |

  記録はどの速度でも欠けなかった。結果の差は 4 までは合否に影響しない大きさで、8 以上は平均もずれる。
  処理の重いノードや遅いマシンでは、もっと低い値でずれ始める。
  完全に同じ結果が要る場合は、下の「ステップ同期」を使う。
- 車体の姿勢は、シミュレータへの問い合わせ（`/get_entity_state`）の答えを、答えに付いた時刻で関節状態の時刻に補間して記録する。
  例で `ground_truth` トピックと比べた位置の差は、16 倍速でも最大 0.5 mm だった

### 走行の始まり方

シミュレータは一時停止で起動し、ロボットのスポーン、設定「Launch」のノード、記録（rosbag）の準備が済んでから動き出す。
ノードの起動にかかる時間が結果や記録に入らず、Real-time factor を変えても同じ状態から走り始める。

- 「準備が済んだ」は、ROS のグラフ（ノード・トピック・発行者・購読者）が設定「Quiet time before the start」（既定 2 秒）の間
  変わらず、記録するトピックを rosbag が購読していること。`esasim_ros2_sim_bridge` の `play_when_ready` が見張って `/set_simulation_state` を呼ぶ
- rosbag（`--use-sim-time`）は時計（`/clock`）が動き始めるまで何も購読せず、一時停止中のシミュレータは時計を出さない。
  そのままでは走り始めが bag に入らないので、`play_when_ready` は rosbag 自身が各トピックを購読するまで、
  1 ナノ秒の `/clock` を出して rosbag を起こす。`/clock` にはこのメッセージがシミュレータの時計より先に流れる
- 起動の遅いノードでは、この時間を長くする。32 秒（この時間 + 30 秒）たっても落ち着かないときは、ログに理由を書いて動かし始める

### ステップ同期

`ros2-simulation` の設定「Lockstep」に、ノードが応答を出すトピック（例: `/rover/joint_command`）を書くと、
シミュレータは 1 ステップ（0.02 秒）進むたびに、そのトピックに新しいメッセージが来るのを待ってから次へ進む。

- ノードの応答が必ず次のステップに間に合うので、同じ条件の実行は同じ結果になる。例のローバーを手元で 10 回、
  EsaSim で 5 シナリオを 2 回走らせて、記録（`.jsonl`）がバイト単位で一致した
- 速さはノードの応答で決まり、「Real-time factor」は使わない。例では実時間の約 2〜7 倍（同じマシンでも日によって変わった）
- 関節状態の記録（`joint_states_jsonl`）も待ち合わせに入るので、記録は欠けない。rosbag は待ち合わせに入らないが、
  例では全トピックが最初のステップ（0.02 秒）から全ステップ分入った
- トピックは、1 ステップごとに 1 回メッセージが出るものにする。周期の長いノードには「Lockstep: steps per cycle」を
  その周期に合わせる（0.1 秒周期なら 5）。複数書くと、全部に来るのを待つ
- 「Lockstep: timeout」（既定 1 秒）待っても来ないステップは、待たずに進む。その数はログと結果の `sync_unanswered` に出る
  （0 でなければ、その実行は同期が取れていない）。最初の 3 ステップに 1 つも来なければ、トピックの間違いとしてエラーにする
- 待つのは書いたトピックだけ。そこまでの途中のノード（例では `cmd_vel` を出すノード）は、最後のトピックが出るまでに
  処理を終えているので同期に入るが、枝分かれした先の別のノードは待たない
- 道具は `esasim_ros2_sim_bridge` の `step_sync`（`/step_simulation` を呼ぶ）。単体でも使える:
  `ros2 run esasim_ros2_sim_bridge step_sync --wait /rover/joint_command`

### rosbag の記録

`ros2-simulation` の設定「Record」にトピックを書くと、`ros2 bag record` でその実行を記録する
（`all` ですべて、または `/rover/cmd_vel /rover/ground_truth /clock` のように名前を並べる。空なら記録しない）。

- 出力「Bags」に rosbag2 のフォルダ（`metadata.yaml` と `.mcap`）ができる。1 回だけなら `rosbag/`、Scenarios を使うとシナリオごとに `<名前>/`
- 時刻はシミュレーション時間（`--use-sim-time`）。記録はシミュレーションが動き出す前から始まっているので、走行の最初から入る
- ワーカーの ROS 2 に `ros2 bag`（rosbag2）と mcap のストレージが必要

### 実行後の再生

ライブの表示は遅れることがあるので、走行の確認は実行後の再生で行う。
`robot-states-to-3d-scene` に、`urdf-to-robot-model` のモデル、`ros2-simulation` の States、（あれば）評価の Results をつなぐ。

- 記録の関節角からリンクごとの位置と向きを計算するので、車輪や腕も動く。`.jsonl` 1 つが 1 つの run になり、
  Scenarios を使った場合は 3D ビューの run の一覧でシナリオを選べる。Results をつなぐと合否（✓/✗）が付く
- 箱・円柱・球でできたリンクは、ビュー自身の図形で描く（ファイルの読み込みを待たない）。メッシュのリンクだけが GLB になる。
  GLB を使うシーンでは、3D ビューはファイルがワーカーから届くまで、そのリンクの外形寸法の箱を描く。
  読み込みのあとも「Reading <ファイル名>…」の表示が残る（3D ビュー側の動作で、シーンのデータでは消せない）
- Marker に `{goal_x} {goal_y}` と書くと、その位置の床に円を描く
- Scene を EsaSim の「3D view」につなぐとブラウザで再生できる（再生・一時停止・速度・時刻のスライダー）。
  「Render」につなぐとワーカー上で run ごとの動画（MP4）になり、「Video」ビューで見られる
  （640×360・10 fps・2 倍速で、25 秒 × 5 シナリオが約 40 秒）

## ライセンス

Apache-2.0
