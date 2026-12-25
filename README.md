# tewatashi2

開発前に [設計方針と確認項目](DESIGN.md) と [開発時の取り決め](AGENTS.md) を参照してください。

UR7e（PolyScope 5）＋ Robotiq 2F-85 ＋ RealSense D435（手先固定）で、
隠れた物体を取り出してから人に手渡す（R2H handover）実験を行うための ROS 2 Humble ワークスペース。

構成は UR 公式チュートリアル
[Universal_Robots_ROS2_Tutorials / my_robot_cell](https://github.com/UniversalRobots/Universal_Robots_ROS2_Tutorials)
の作法に合わせています（description / control / moveit_config の 3 パッケージ構成）。

模擬アームの動作と、録画からの SAM3 切り出し・GraspGenX 把持候補生成までを変更前の環境で確認しました。
グリッパとカメラの衝突形状は簡略モデルです。把持プレビューでは衝突フィルタ通過後の最高スコア 1 件を選んで計画します。候補の手動選択、把持動作の実行、手渡しは未実装です。
2F-85 単体の手動操作は下記の URCap 用コマンドで行います。実機での動作は未確認です。

## 既存の研究用 PC での更新と確認

旧ワークスペースを読み込んでいない新しい端末で実行します。初回公開後、ローカルの main が公開版の祖先なら次の手順で更新できます。
ローカルに変更がある場合は保存し、履歴が分岐している場合は差分を確認してください。公開リポジトリの取得に個人ログインは不要です。

```bash
cd ~/projects/handover2_ws/src/tewatashi2 &&
git pull --ff-only origin main &&
cd ~/projects/handover2_ws &&
source /opt/ros/humble/setup.bash &&
colcon build --symlink-install &&
source install/setup.bash
```

### Robotiq 2F-85 単体の通信確認と手動操作

Robotiq URCap が管理するグリッパー 1 台を対象に、研究用 PC から TCP 63352 番へ接続します。
URCap を使い続けるため、ツールのシリアルポートを直接占有するドライバは起動しません。
上記のビルドと環境読み込み後に使えます。bringup、External Control、アームの動作は不要です。
通常起動・FSM・録画再生からは呼びません。単独のコマンドなので、模擬起動中でも指定した実機に届き、
Web パネルの承認・停止ボタンとは連動しません。

まずペンダントで対象機の IP を照合します。次の操作は読み取り専用です。

```bash
read -rp 'UR controller IP: ' ROBOT_IP
ros2 run tewatashi_task gripper status --ip "$ROBOT_IP"
```

- `POS` は現在位置、`PRE` は要求位置のエコー（0 が開側、255 が閉側。単位は mm ではありません）。
- `STA=3` は有効化済み、`FLT=0` は異常なし。未有効なら周囲を確認した上でペンダント側で対処します。
  有効化自体で指が動きます。このコマンドは自動有効化、リセット、校正を行いません。
- `GTO=1` のとき `OBJ=0` は動作中、1 は開方向で接触、2 は閉方向で接触、3 は目標到達です。
  接触だけでは物体保持の成功は判断できません。通信エラーや不明な応答の場合は開閉に進まないでください。

**実機操作**　ロボットを静止させ、他の制御プログラムを止めます。物を持っていない状態で、
指と周囲の可動域に人や障害物がなく、現場で停止できることを確認してください。
同じ端末で必要な操作を 1 回ずつ実行し、毎回結果を確認します。初回は開く操作から始めます。

```bash
ros2 run tewatashi_task gripper open --ip "$ROBOT_IP" --execute
```

開いた位置と停止を確認後、空の状態で閉じる場合のみ実行します。

```bash
ros2 run tewatashi_task gripper close --ip "$ROBOT_IP" --execute
```

速度・力は試運転向けに最小の指令値（SPE 0、FOR 0）で固定しています。ゼロでも指は動き、力が出ます。
終了コードは 0 が正常、2 が目標前の接触、1 が異常です。途中接触時に自動で開き直すことはありません。
開閉中の Ctrl+C、異常、タイムアウトでは別接続で停止を試みます。手動停止要求は次のとおりです。

```bash
ros2 run tewatashi_task gripper stop --ip "$ROBOT_IP" --execute
```

停止要求（GTO 0）は非常停止ではありません。通信断では届かず、プロセス終了後も動く可能性があります。
エラー時は現物を確認し、動作中の再実行は避けてください。

### グリッパーのテスト（実機不要）

リポジトリ直下から実行します。接続先はテスト専用のループバック TCP サーバーで、実機 IP は使いません。
Humble を読み込むと、ランダムなテスト用 Action 名で ROS 2 の送受信・二重指令拒否・キャンセルも確認します。
`rclpy` がない環境ではこの 1 件がスキップされます。

```bash
source /opt/ros/humble/setup.bash
(cd tewatashi_task && ROS_LOCALHOST_ONLY=1 python3 -m unittest discover -s test -v)
```

### 任意起動の実機用 Action（ROS 2 Humble）

単体テスト後、ペンダントで空のグリッパーを全開、全閉にし、それぞれ停止後の `status` の
`POS` を記録します。過去の読み取り値を端点と仮定しません。
次のサーバーは起動時には動かしませんが、起動後は Action の受信だけで実機が動きます。
手動 CLI の開閉や別の制御系と併用せず、他のクライアントのない環境で起動してください。
この端末と操作端末の両方を `ROS_LOCALHOST_ONLY=1` にします。

```bash
export ROS_LOCALHOST_ONLY=1
read -rp 'UR controller IP: ' ROBOT_IP
read -rp 'Empty gripper fully open POS: ' OPEN_POS
read -rp 'Empty gripper fully closed POS: ' CLOSED_POS
ros2 run tewatashi_task gripper_action --ip "$ROBOT_IP" \
  --open-pos "$OPEN_POS" --closed-pos "$CLOSED_POS" --execute
```

別端末で同じワークスペースを読み込み、まず型とサーバー数だけ確認します。

```bash
export ROS_LOCALHOST_ONLY=1
ros2 action info /tewatashi_gripper/gripper_cmd -t
```

- 型は [control_msgs/action/GripperCommand](https://github.com/ros-controls/control_msgs/blob/master/control_msgs/action/GripperCommand.action)。
  このアダプタの `command.position` は指の間隔 **m**。0 が閉、0.085 が開です。
  全開幅は `--width` で指定でき、端点間は線形近似です。実測精度は未検証です。
  関節角 rad を指令するコントローラの設定は流用しないでください。
- `command.max_effort` は 0（試運転用設定を使用）のみ受け付けます。力の実測値は取得できないため
  `effort` は NaN です。目標前の接触は `stalled=true, reached_goal=false` で ABORTED とし、
  把持成功とは判定しません。同時に受け付ける目標は 1 件です。
- 空の状態で開く場合の明示的な指令例は
  `ros2 action send_goal /tewatashi_gripper/gripper_cmd control_msgs/action/GripperCommand '{command: {position: 0.085, max_effort: 0.0}}' --feedback`。
  `--width` を変更した場合は開く値も合わせます。中断には Action のキャンセルを使用します。
  通信断や強制終了時の停止は保証されません。Web パネルの停止では止まりません。

#### 設計の根拠

[Robotiq 公式 ROS 2 ドライバ](https://github.com/robotiq/robotiq-ros) はシリアル接続の Modbus RTU 用です。
本環境では既存の URCap とペンダント操作を維持するため、
[ur_rtde の Option 3](https://sdurobotics.gitlab.io/ur_rtde/pages/core_concepts/guides/use_with_robotiq_gripper.html)
を採用しました。[FZI の実装](https://github.com/fzi-forschungszentrum-informatik/robotiq_2f_urcap_adapter)
は起動時に自動有効化・校正し、独自 Action 型を使います。ここでは POS/SPE/FOR/GTO の一括要求と
PRE・OBJ の確認を参考にし、手動有効化、期限付き待機、キャンセル時の停止を小さな共通クライアントに実装しました。
[2F マニュアル](https://assets.robotiq.com/website-assets/support_documents/document/2F-85_2F-140_Instruction_Manual_Gen_PDF_20190619.pdf)
の状態定義を使います。GET が改行付きの ASCII 整数、SET が ack を返す単体構成を想定しています。
実機の URCap 版で応答形式を確認してください。

### 模擬動作

```bash
ros2 launch tewatashi_bringup bringup.launch.py use_fake_hardware:=true use_camera:=false use_perception:=false
```

起動時に home の承認待ちにならないことを確認します。スタート後は home へ直接移動し、画像の待機が終わったらその場で終了します。
再度スタートし、姿勢が許容範囲内なら移動を省略することを確認します。

### 録画による認識

模擬動作を Ctrl+C で終了してから、同じ端末で実行します。録画も関節角度を配信するため、模擬動作とは同時に起動しません。

```bash
ros2 launch tewatashi_bringup replay.launch.py bag:="$HOME/bagstest/miginaname" perception:=true
```

録画は一度だけ再生します。RViz の点群と把持候補、ログの `[PERCEIVE] 完了` を確認します。
既存の起動設定は `~/projects/handover_ws/venv_perception/bin/python` と `~/GraspGenX` を参照します。
旧環境のパッケージは変更しません。新規構築時は下記の専用 venv を作り、認識を使う起動コマンドに
`perception_python:="$HOME/projects/handover2_ws/venv_perception/bin/python"` を追加します。

校正原本はワークスペース直下の `calibration/` に保管します。個体校正を適用する場合は
`kinematics_params_file:="$HOME/projects/handover2_ws/calibration/lab_calibration.yaml"` を指定します。
ファイルを置くだけでは適用されません。

## パッケージ

| パッケージ | 役割 |
|---|---|
| `tewatashi_description` | セル（机・UR7e・グリッパ外形・カメラ外形）の URDF と表示用 launch |
| `tewatashi_control` | ur_robot_driver を包む起動 launch。関節範囲を狭めた `joint_limits.yaml` |
| `tewatashi_moveit_config` | MoveIt 設定（OMPL / Pilz / CHOMP）。初期位置と観察に使う名前付き姿勢 `home` |
| `tewatashi_task` | 常駐するタスクノード（YASMIN の状態機械）と操作パネル（Web） |
| `tewatashi_perception` | 認識ノード：SAM3（切り出し）、物体の点群（深度＋マスク）、GraspGenX（把持候補）。SAM3 と GraspGenX のクライアントは専用の venv の Python で動く |
| `tewatashi_interfaces` | タスクと認識ノードの間のサービス定義 |
| `tewatashi_bringup` | 全部を 1 コマンドで起動する launch |
| `third_party/isaac_ros_graspgenx_interfaces` | NVIDIA Isaac ROS Grasping（release-5.1）の把持のメッセージ・アクション定義（Apache-2.0、変更点は NOTICE.md） |

## 前提

- Ubuntu 22.04 / ROS 2 Humble（apt で導入済み）
- `ros-humble-ur`、`ros-humble-moveit`、YASMIN、pymoveit2、rosbridge（下の `rosdep install` が package.xml を見て入れます）

```bash
sudo apt update
```

## 新規環境のビルド

```bash
mkdir -p ~/projects/handover2_ws/src
cd ~/projects/handover2_ws/src
git clone https://github.com/haijindaga/tewatashi2.git
cd ~/projects/handover2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## 認識用の venv（最初に 1 回だけ）

SAM3 などの深層学習ライブラリは ROS の apt / rosdep にないので、ROS 公式ドキュメント
「Using Python Packages with ROS 2」の作法どおり、システムの Python（3.10）の上に
`--system-site-packages` 付きの venv を作って入れます（conda は使いません）。

```bash
cd ~/projects/handover2_ws
python3 -m venv --system-site-packages venv_perception
touch venv_perception/COLCON_IGNORE
source venv_perception/bin/activate
pip install "numpy<2" torch torchvision --index-url https://download.pytorch.org/whl/cu128
pip install -r src/tewatashi2/tewatashi_perception/requirements.txt
deactivate
```

- `numpy<2`：ROS Humble は NumPy 1 系前提
- `pillow>=9.1`：Ubuntu 22.04 標準の Pillow 9.0 では transformers が動かない
- SAM3 のモデル（facebook/sam3）は 利用許諾が必要です。研究用 PC では個人アカウントにログインせず、許可されたモデルキャッシュを使います
- 実測：SAM3（float32）1 枚で GPU ピーク 4.0 GB

起動時は `bringup.launch.py` が venv の Python で `sam3_server` を立ち上げます
（venv の場所が違うときは `perception_python:=<venv>/bin/python`、使わないときは `use_perception:=false`）。

## ふだんの使い方（1 コマンドで全部起動）

```bash
source ~/projects/handover2_ws/install/setup.bash
ros2 launch tewatashi_bringup bringup.launch.py          # 模擬ハードウェア
```

ドライバ・MoveIt・RViz・タスクノード・状態機械ビューア・操作パネルが立ち上がり、
ブラウザで操作パネル（http://127.0.0.1:8080）が開きます。

1. 起動時は現在の姿勢で待機します。「スタート」で観察姿勢（home）への軌道を計画します。
2. RViz で軌道を確認し「この動作を実行」を押します。静止判定後、全関節の差が各 0.001 rad 以下なら移動を省略します。
3. 画像取得 → 切り出し → 点群生成 → 把持候補生成の後は観察姿勢で待機します。カメラや候補がない場合は失敗で終了し、追加の移動はありません。
4. 「初期位置へ」でも観察姿勢に戻れます。停止は「停止」または Esc キーです。
5. 終わるときはターミナルで Ctrl+C

初期位置と観察姿勢は共通です。MoveIt の名前付き姿勢 `home`（SRDF）も同じ値に保ちます。タスク用の `pose.home` は `tewatashi_task/config/task.yaml` に **ラジアンの小数** で書きます（-90° → `-1.5708`）。
パネルの「task.yaml 形式でコピー」で今の関節角度をこの形式で写せます。

パネル右側は YASMIN の状態機械ビューア（いまどの段階か）です。
通常起動では待機中に「認識・計画を一工程ずつ確認する」をオンにすると、画像取得後から各工程で止まります。
この設定は「この動作を実行」と独立しており、実機の動作承認は省略できません。

### カメラなしで認識を試す（写真をカメラの代わりに流す）

```bash
sudo apt install ros-humble-image-publisher   # 初回のみ
ros2 run image_publisher image_publisher_node ~/写真.jpg \
  --ros-args -r image_raw:=/camera/camera/color/image_raw
```

これを別のターミナルで流しながら「スタート」すると、画像取得 → 切り出し（SAM3）まで進み、
結果はパネル右下の「切り出し結果」に表示されます（web_video_server 経由）。切り出す物は実行中でも変えられます：

```bash
ros2 param set /tewatashi_task target_object mug
```
画像やログをファイルに大量に書き出すことはしません（パネルのログは直近 30 行）。

### 実機（研究室で、下のチェックが済んでから）

```bash
ros2 launch tewatashi_bringup bringup.launch.py \
  use_fake_hardware:=false robot_ip:=<ロボットのIP> \
  kinematics_params_file:=<ur_calibrationで取り出したyaml>
```

ペンダント側で External Control プログラムを再生してから操作します。

## 個別に動作確認するとき

### 1. 見た目だけ確認（ロボットは動かさない）

```bash
ros2 launch tewatashi_description view_cell.launch.py
```

スライダで関節を動かし、机・グリッパ箱・カメラ箱の位置関係を見る。

### 2. 模擬ハードウェアで MoveIt（実機なし）

ターミナルを 3 つ使う（どれも最初に `source ~/projects/handover2_ws/install/setup.bash`）。

```bash
# 1つ目：ドライバ（模擬）。use_fake_hardware は既定で true
ros2 launch tewatashi_control start_robot.launch.py

# 2つ目：MoveIt
ros2 launch tewatashi_moveit_config move_group.launch.py

# 3つ目：RViz
ros2 launch tewatashi_moveit_config moveit_rviz.launch.py
```

RViz の MotionPlanning パネルで：

1. Planning Group が `ur_arm` になっていることを確認
2. 「Planning Pipeline」を `pilz_industrial_motion_planner`、Planner を `PTP` にする
   （毎回同じ動きになる。衝突が見つかれば動かない）
3. Goal State に `home` を選び、Plan → 軌道を目で確認 → Execute

速度・加速度は既定で 10%（`joint_limits.yaml` の scaling 0.1）。

## 把持候補（SAM3 → 物体の点群 → GraspGenX）

流れ（候補を作って表示するところまで。どれを選ぶかはまだしない）：

1. `CAPTURE`：カラー画像と、カラーに合わせた深度画像を 1 枚ずつ取る
2. `SEGMENT`：SAM3 で `target_object`（task.yaml、既定 `mug`）を切り出し、深度・カメラ情報・マスクを同じヘッダで
   `/tewatashi/snapshot/*` に流す
3. `masked_point_cloud`：深度＋マスク → 物体の点群 `/graspgenx/segmented_object_cloud`
4. `GRASPS`：アクション `/graspgenx/generate_grasps` → 候補（姿勢＋スコア）。RViz の「GraspCandidates」に上位 20 個を緑で表示（`viz_color_by_score: true` でスコア順に赤→緑）

作法：ROS 側の形は NVIDIA の Isaac ROS Grasping（GraspGenX の ROS 2 版）と同じ
（メッセージ・アクション定義、話題名、パラメータ名、点群作成とグリッパ候補の 2 ノードに分ける構成）。
Isaac ROS Grasping は ROS 2 Lyrical / Jetson 専用なので、推論部分は GraspGenX が x86 GPU 向けに用意している
公式の ZMQ サーバ（`client-server/graspgenx_server.py`）を使い、ドキュメントどおりの通信形式で呼ぶ（jikkenn1 と同じ使い方）。
候補は届くか・ぶつかるかを確認していない（Isaac ROS と同じ。腕の衝突は MoveIt が見る）。

準備（最初に 1 回）：

```bash
# GraspGenX のクライアントに必要なもの（venv に入れる）
~/projects/handover2_ws/venv_perception/bin/pip install pyzmq==27.3.0 msgpack==1.2.4 msgpack-numpy==0.4.8
cd ~/projects/handover2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

GraspGenX 本体は `~/GraspGenX`（jikkenn1 で使っていたもの。`.venv` とチェックポイント
`ext/graspgenx_checkpoints/release` がある）を使います。別の場所なら `graspgenx_root:=<場所>`。
見つからないときは把持候補だけ無効になり、ほかは動きます。

家で録画から試す（ロボット不要）：

```bash
ros2 launch tewatashi_bringup replay.launch.py bag:=<録画のフォルダ> perception:=true
```

8 秒後に認識（`/tewatashi_task/perceive`）を依頼し、20 秒後に録画を 1 回だけ再生します。パネルありの既定では画像取得後に「次へ」を待ちます
（短い録画を繰り返すと時刻が巻き戻るたびに RViz がリセットされるので、繰り返さない）。

実機では、いつもの bringup（`use_camera:=true`）で、パネルの「認識だけ（動かない）」か「スタート」。

手先の座標への変換（`grasp_pose_tool`、`tewatashi_perception/config/graspgenx.yaml`）はまだ単位変換のまま。
候補の姿勢は GraspGenX のグリッパの根元（+Z が近づく向き、+X が指の閉じる向き）。
実際に動かす前に、フランジ → グリッパの根元のずれを実測して入れる。

### 静止録画で把持の経路を調べる（任意、実行なし）

研究用 PC の新しい端末で、同じ PC 上の他の ROS プロセスと重ならない
ROS_DOMAIN_ID を使う。下の 73 は一例。GraspGenX サーバのポート 5556 も空いていること。

```bash
cd ~/projects/handover2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73 ros2 launch tewatashi_bringup replay.launch.py \
  bag:="$HOME/bagstest/miginaname" perception:=true grasp_preview:=true \
  kinematics_params_file:="$PWD/calibration/lab_calibration.yaml"
```

録画では `perception:=true` で [操作パネル](http://127.0.0.1:8082) も開く。
初回は画像取得まで自動です。録画が終わってもターミナルは閉じずに、以下を確認します。

1. Viewer で PREVIEW を選び、`WAIT_SEGMENT` が表示され続けることを確認。空白なら「再読み込み」または [別画面](http://127.0.0.1:5001) を試します。
2. 「次へ」で SAM3 → 点群 → 候補 → 衝突判定 → 最高スコア選択と進み、各回で結果を確認します。次の操作はボタンに表示されます。「停止」または Esc で中止できます。
3. さらに 3 回、接近 → 把持位置 → 持ち上げの順で計画します。RViz の PlannedPath が途中までの軌道、最後に全区間を再生します。「計画済みの軌道を再表示」は保存した軌道を再配信し、再計画しません。次の試行開始・失敗・中止で再表示用データは破棄します。
4. 録画で「この動作を実行」が出ないこと、`PREVIEW: 完了` が 3 区間すべての計画成立時にだけ出ることを確認します。

パネルありで全工程を自動にする場合は `step_mode:=false`。パネルなしの `panel:=false` は既定で自動です。
初回終了後は取得済みの RGB・深度を再利用し、
「認識だけ」で候補生成まで、「再認識＋把持経路を計画」で再推論から経路計画まで行う。
再推論で候補番号やスコアは変わりうる。録画の計画には `grasp_preview:=true` が必要。
通常起動（既定 8080）でも `use_perception:=true` で同じ二つの操作を使える。
通常起動時は毎回撮影する。スタート・初期位置への移動は従来どおり別操作。
計画ボタンは把持動作を実行しない。通常起動そのものには起動時の移動設定があるので注意。

静止した対象とアームの録画専用。認識後の直近の静止関節角を使うため、移動中の録画には使えない。
画像とロボットの時刻を同期して動く対象を追う機能はない。通常の replay では計画しない。
プレビューでは move_group の軌道実行を無効にし、タスクの開始・初期位置への移動も禁止する。
UR ドライバとグリッパー制御は起動しない。

1. [比較ツール](tools/compare_grasps.md)と同じ GraspGenX の `filter_colliding_grasps` を
   自動実行する。撮影時の対象外の点群と 2F-85 のメッシュを使い、把持姿勢での干渉を調べる
   （20 mm、環境最大 8192 点、メッシュ 2000 点）。比較ツールの同時起動は不要。
   通過した候補からスコアが最高の 1 件だけを選ぶ。同点なら受信順で先の候補を使う。
   全件除外や判定エラーでは計画しない。RViz で除外前の緑線 GraspCandidates をオフにし、
   PickPreview を見る。赤（drop）は除外、緑（keep）は通過、黄（selected）は選択。
   逆運動学に失敗しても表示は残る。赤を隠すには Namespaces で drop をオフにする。
   ログの # は元の候補番号。approach は鉛直下向きからの角度、closing は閉じる軸の
   水平面からの傾き。角度は診断用で、選択には使わない。
2. [MoveIt 2 Humble の Pilz](https://moveit.picknik.ai/humble/doc/examples/pilz_industrial_motion_planner/pilz_industrial_motion_planner.html)
   で接近軸に沿って 7 cm 手前まで PTP、把持位置まで LIN、鉛直上に 10 cm LIN。
   各終点を次の始点とする。どの区間で失敗しても別候補は試さず終了する。
3. 全区間が成立した場合、黄色の把持姿勢に加えて手前を水色、持ち上げ後を紫で表示する。
   3 区間の軌道は /display_planned_path に配信。失敗時は pre / grasp / lift と
   MoveIt のエラーコード等が端末に出る。全候補の不可能性を証明するものではない。

**計画成立は把持成功を意味しない。** grasp_pose_tool が恒等変換の場合専用。
tool0 からモデルの根元への変換 preview_tool_to_grasp は、軸が一致すると仮定し、
URDF の仮 TCP 245 mm から表示用の仮指先長 140 mm を引いた +Z 105 mm。
推論モデルの実際の指先長と表示が異なる可能性がある。机とグリッパー外形は URDF の
近似形状。点群フィルタは把持姿勢だけを調べる。MoveIt には録画点群を障害物として登録せず、
指の開閉・接触・持ち上げ後の物体もモデル化していない。
実機への転用不可。

## ハンドアイキャリブレーション（手先カメラの位置を求める）

easy_handeye2（eye-in-hand、OpenCV の Tsai 法など）と aruco_opencv の ArUco グリッドボードで、
フランジ（tool0）から D435 までの位置と向きを求め、URDF の仮の値と置き換えます。

準備（1 回だけ）：

```bash
sudo apt install ros-humble-aruco-opencv ros-humble-realsense2-camera
cd ~/projects/handover2_ws/src
git clone https://github.com/marcoesposito1988/easy_handeye2.git
git -C easy_handeye2 checkout 29bd50a   # 確認した版（2026-08-20）
cd ~/projects/handover2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
python3 tools/make_board_pdf.py -o handeye_board.pdf   # ボードの PDF（src/tewatashi2 で実行）
```

ボードは A4 横に**等倍（100 %）**で印刷し、平らな板に貼って、マーカー 1 個の黒い正方形を定規で測ります。
40 mm からずれていたら `tewatashi_bringup/config/handeye_board.yaml` の `marker_size` と `separation` を同じ比率で直します。

当日：

```bash
ros2 launch tewatashi_bringup handeye_calibrate.launch.py \
  use_fake_hardware:=false robot_ip:=<IP> kinematics_params_file:=<yaml>
```

腕はフリードライブ（手で動かす）で動かし、ボード全体が映る姿勢を 15〜20 個サンプルして計算・保存します。
結果を URDF の引数に変換：

```bash
python3 ~/projects/handover2_ws/src/tewatashi2/tools/handeye_to_urdf.py
```

## 実機のカメラ画像を録って、家でシミュレーションに使う

実機で `use_camera:=true` を付けて起動し、観察姿勢で物体を置いたシーンを録画します。
観察姿勢は先に教示して `task.yaml` に入れておきます。録画にはスクリプトを使います（3 秒、zstd 圧縮で 1 シーン約 80 MB。圧縮なしだと約 300 MB）：

```bash
~/projects/handover2_ws/src/tewatashi2/tools/record_scene.sh mug_h000     # ~/bagstest/mug_h000 に保存
```

家では、録画を再生してロボットの姿勢・カメラ画像・点群を RViz で見ます（ロボットもドライバも MoveIt も不要）。
録画のフォルダ（`metadata.yaml` と `.db3` が入っている）を指定します：

```bash
sudo apt install ros-humble-depth-image-proc   # 初回だけ（rosdep install でも入る）
ros2 launch tewatashi_bringup replay.launch.py bag:=$HOME/bagstest/desk_scene_02
```

- 録画の時刻（`--clock`）を TF と認識に使う。録画終了後も [YASMIN の配信タイマー](https://github.com/uleroboticsgroup/yasmin/blob/main/yasmin_viewer/yasmin_viewer/yasmin_viewer_pub.py) を動かすため、録画時は独立したノードに配信を任せる。[MoveIt の軌道表示](https://github.com/moveit/moveit2/blob/humble/moveit_ros/visualization/rviz_plugin_render_tools/src/trajectory_visualization.cpp) も再生時間だけ実時間を使う。
- 再生するのは `/joint_states` とカメラの話題だけ。録画に入っている `/tf` `/tf_static` は古いカメラ位置なので流さず、
  今の URDF（最新のキャリブレーション・机）から TF を計算し直す
- 点群は `depth_image_proc`（image_pipeline）で深度とカラーから作る（`pointcloud.launch.py`）。実機でも同じ部品を使う
- 遅いときは `rate:=0.5`。研究室のキャリブレーションファイルがあれば `kinematics_params_file:=<lab_calibration.yaml>` で mm 単位まで合う

実機では `use_camera:=true` で起動すると点群も作られます。RViz の「CameraPointCloud」にチェックを入れると表示されます
（重いので、ふだんは切ってある）。

## 安全のための設定（どこに何があるか）

| 対策 | 場所 | 出典・根拠 |
|---|---|---|
| 関節範囲を固定基準 ±180° に制限（基準 = [-90, -90, -90, -90, 90, -180]°。肘は UR 標準の ±180°） | `tewatashi_control/config/ur7e/joint_limits.yaml`、`tewatashi_moveit_config/config/joint_limits.yaml`、`motion.py` の `JOINT_LIMITS`（3 か所をそろえる） | UR 標準は肘以外 ±360°。固定基準から半回転以上回さない（カメラケーブルの巻き込み防止）ための本プロジェクトの選択。初期位置の変更に合わせて関節範囲は変更しない |
| 速度・加速度 10% | `tewatashi_moveit_config/config/joint_limits.yaml` | MoveIt Setup Assistant の既定値 |
| 机・グリッパ・カメラを衝突モデルに入れる | `tewatashi_description/urdf/tewatashi_cell_macro.xacro` | UR 公式チュートリアル（my_robot_cell） |
| 起動既定は模擬ハードウェア | `tewatashi_control/launch/start_robot.launch.py` | 本プロジェクトの選択 |
| 軌道は必ず MoveIt を通す | `tewatashi_task/tewatashi_task/motion.py` | ros2_control の軌道コントローラは関節範囲を検査しないため |
| 速度倍率をプログラムから必ず明示（0 < 倍率 ≤ 0.3） | `tewatashi_task/config/task.yaml`、`motion.py` | move_group は倍率 0.0 を **1.0（最高速）** として扱う（MoveIt 2 Humble の TOTG 実装）。`joint_limits.yaml` の 0.1 は RViz 等からの操作にしか効かない |
| 動作前に計画を RViz に表示して承認 | `tewatashi_task`（実機では外せない） | MoveIt チュートリアルの「次へ」で進める確認と同じ考え方 |
| Pilz PTP で計画（毎回同じ動き、衝突があれば動かない） | `motion.py` | Pilz industrial motion planner |
| 計画はロボットが静止してから、速度なしの開始姿勢で行う | `motion.py` | Pilz は開始速度が 0 でないと拒否する（実機のセンサ雑音で起きる） |
| 停止ボタン・Esc | 操作パネル → `~/stop` | ソフトウェア停止（軌道実行の取り消し）。非常時はペンダントの非常停止 |
| Web 系はすべて 127.0.0.1 のみで待ち受け | `tewatashi_bringup/launch/bringup.launch.py` | 研究室ネットワークからロボットを操作されないため |
| 最後の砦 | ペンダントの Safety 設定・非常停止 | UR マニュアル |

**注意：** 2 つの `joint_limits.yaml` は手で同期しています。片方を変えたらもう片方も。

## 研究室で測るもの（仮の値）

`tewatashi_description/urdf/tewatashi_cell_macro.xacro` の引数：

- [x] 机：土台と同じ高さに変更（2026-12-10）。カメラの深度で 0.007 m。ロボットの周り 2 m × 2 m の板として、余裕込み 0.012 m
- [ ] フランジから閉じた指先までの長さ（今は推定 0.245 m。定規で確認して `tcp_offset_z` とグリッパ外形を直す）
- [ ] フランジから指先中心までの距離（`tcp_offset_z`、2F-85 単体なら約 0.174 m＋カップリング）
- [x] カメラ取付位置・向き（`camera_mount_xyz`, `camera_mount_rpy`）→ ハンドアイ校正の結果を反映済み（フランジ→カメラ 76 mm、定規と一致）
- [x] 観察姿勢 `home` は研究室で教示済み（`tewatashi_task/config/task.yaml`）

ロボット・PC 側：

- [ ] Robotiq URCap の版、63352 番での状態取得、単体の開閉と停止を確認
- [ ] 有線 LAN と IP（PC とロボットを同じサブネットに）
- [ ] External Control URCap とホスト IP の設定
- [ ] `ros2 launch ur_calibration calibration_correction.launch.py` でキャリブレーションを取り出す
- [ ] ペンダントの Safety 設定（速度・関節範囲・停止距離）
- [ ] リアルタイムスケジューリング（UR ドライバのドキュメントに従う）
- [ ] D435 が USB 3 で認識されるか（`rs-enumerate-devices`）

## 衝突行列について

`tewatashi_cell.srdf` の `disable_collisions` は手書きで、最小限にしています。
実寸が決まったら Setup Assistant で作り直すのが作法です：

```bash
ros2 launch tewatashi_moveit_config setup_assistant.launch.py
```

## ライセンス

BSD-3-Clause（SAM3 のモデル自体は Meta の SAM License、GraspGenX は NVIDIA のライセンス）。`third_party/isaac_ros_graspgenx_interfaces` は Apache-2.0。UR 公式チュートリアル、ur_description、roslibjs 由来の部分は `third_party/` のライセンスに従います。
