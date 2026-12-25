# 静止録画で GraspGen-X の衝突フィルタを比較する

既存の tewatashi2 の録画再生を使う。比較ツールは候補を選択せず、ロボット、MoveIt、
グリッパーに指令を送らない。2F-85、恒等変換の grasp_pose_tool、静止したカメラと物体が前提。
両端末で同じ未使用の ROS_DOMAIN_ID を指定する。下記の 73 は例。
比較ツールは 1 回の認識を対象にするので、別の録画を試すときは両方を Ctrl+C で終了して再起動する。

## 端末 1

```bash
cd ~/projects/handover2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73
python3 src/tewatashi2/tools/compare_grasps.py
```

Waiting for one replay snapshot が出てから端末 2 を実行する。
録画プレビューと同じ tewatashi_perception.scene_filter を使う。更新後はワークスペースを
ビルドしてから実行する。プレビューでの自動除外だけなら、この比較ツールは起動不要。

## 端末 2

```bash
cd ~/projects/handover2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=73
ros2 launch tewatashi_bringup replay.launch.py \
  bag:="$HOME/bagstest/miginaname" perception:=true \
  kinematics_params_file:="$PWD/calibration/lab_calibration.yaml"
```

## 読み方

- 端末 1 に出る top-k は既存のスコア選別後の件数。順位は 1 始まりで保持する。
  KEEP はフィルタ通過、DROP は除外。best remaining rank は通過した最高順位。
  approach from down は鉛直下からの角度、closing tilt は指を閉じる軸の水平面からの傾き。
  角度は base_link 基準、単位は度。角度を選別には使わない。
- RViz で元の GraspCandidates をオフにして Add → By topic →
  /graspgenx/collision_comparison → MarkerArray を追加する。緑は通過、赤は除外。
  Namespaces で rest_* をオフにすると元の上位 20 件だけ、さらに top20_removed を
  オフにするとその中で残った候補だけを見られる。該当候補が 0 件の名前は表示されない。
- 同じタイムスタンプの深度・内部パラメータ・マスク・姿勢列を使い、対象外の有効な深度画素を
  復元する。録画の姿勢変換が指定時刻で得られなければ既存ノードと同様に最新 TF を使う。
  視野外や遮蔽領域、対象物自身との干渉、腕全体、接近途中、把持成功は判定しない。
- [NVIDIA のシーンデモ](https://github.com/NVlabs/GraspGenX/blob/16349a5c5d5cea1da6c3b0541d60c8312f0b0db6/scripts/demo_scene_pc.py#L384-L402)
  と同じ [filter_colliding_grasps](https://github.com/NVlabs/GraspGenX/blob/16349a5c5d5cea1da6c3b0541d60c8312f0b0db6/graspgenx/utils/collision_filter.py)
  を研究用 PC の GraspGenX 仮想環境で直接呼ぶ。環境点は最大 8192 点、メッシュ表面は
  2000 点、距離閾値は 20 mm。ROS との接続は独自。推論環境に合わせてバッチを 2 に抑え、
  点のサンプリングにはシード 0 を指定。推論自体の再現性は保証しない。
  公式関数の有無とバージョンは次のコマンドで確認できる。

```bash
cd ~/GraspGenX
git rev-parse HEAD
.venv/bin/python -c 'from graspgenx.utils.collision_filter import filter_colliding_grasps; from graspgenx.x_grippers import resolve_gripper_info; print(resolve_gripper_info("robotiq_2f_85").collision_mesh)'
```

比較ツールの単体テストはワークスペースを source 後、
リポジトリ直下で `python3 tools/test_compare_grasps.py -v`。
公式関数の呼び出し部分はテスト用の代替関数で引数と順位を確認する。
