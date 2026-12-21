# SAM 3 によるマグカップの部位指定

研究用 PC の録画を直接読み、1 視点につき同じフレームで 10 語句 × 2 条件を実行する。
ロボット、ROS ノード、GraspGen-X は起動しない。録画・既存の仮想環境は変更しない。
モデルはローカルにある facebook/sam3 のキャッシュを使用する。

## 実行

Ubuntu 22.04 / ROS 2 Humble。既存の tewatashi2 がビルド済みで、
SAM 3 が動作した研究用 PC の端末を使う。GPU メモリを確保するため自身の録画再生を終了しておく。
ZIP で渡した場合はホームディレクトリに展開し、下の最後の行のスクリプトを
`"$HOME/sam3-comparison/compare_sam3.py"` に変更する。

```bash
cd ~/projects/handover2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
PY="$HOME/projects/handover_ws/venv_perception/bin/python"
"$PY" src/tewatashi2/tools/compare_sam3.py
```

既定は ~/bagstest/miginaname と ~/bagstest/hidarinaname。任意の録画ディレクトリを
引数に指定することもできる。ファイル圧縮ありの録画は一時ディレクトリに複製してから読むため、
録画と展開後のデータを置ける空き容量が必要。

## 出力

~/sam3_comparisons/日時/録画名/ 以下。毎回新規作成する。

- comparison.png は左からプロンプト、テキスト単独、テキスト＋正例 Box。
  オレンジ枠は入力、緑は最高スコアのマスク。上部に元の画像の切り抜きと 3D 参考領域を表示する。
  画像全体は rgb.png、成功時の原寸マスクは text_01.png などに保存する。
- results.csv は各条件の検出状態、confidence、候補数、面積、テキスト mug と
  3D 参考領域に対する IoU。confidence は部位の正しさを測った値ではない。
  中央指定で iou_mug が 1 に近ければ、全体を返していないかを見る。
  iou_band は中央指定の参考値に限る。取っ手など別の部位の正誤判定には使わない。
- run.json には各画像の時刻、内部パラメータ、Box の由来と座標、モデル情報、平面推定と
  エラーを保存する。両視点の画像座標は別なので、視点間のピクセル IoU は計算しない。
- no detection は検出なし、no box anchor は枠を定義できず未実行、inference error は処理エラー。
  部分実行のときは終了コード 1 で、取得済みの結果は残す。

## 条件と制約

- [Humble の rosbag2_py](https://github.com/ros2/rosbag2/blob/humble/rosbag2_py/src/rosbag2_py/_reader.cpp)
  で最初に揃った RGB と位置合わせ済み深度（時刻差 50 ms 以下）を採用する。静止録画を想定。
- 現行の Segment サービスはテキスト専用なので、両条件とも同じ
  [Sam3Processor](https://huggingface.co/docs/transformers/model_doc/sam3) を直接利用。
  sam3_server.py の既定値に合わせて float32、検出・マスク閾値 0.5、最高 score の 1 件を採用。
  モデル出力を Box で切り取らない。別の物体を検出していないか原寸でも確認する。
- 画像上の枠はテキスト mug body マスクの外接矩形の高さ中央 1/3。
  未検出なら mug を使用し、その場合は枠の由来を明記する。全プロンプトに同じ枠を使う。
  取っ手や飲み口に対しても中央の枠がどう作用するかを見る対照条件。
- 3D 参考領域は独自の比較用。周辺の点に 5 mm 許容の RANSAC と SVD で机平面を当て、
  カメラ側を正とする高さを求める。mug と mug body の共通画素のうち、有効深度かつ
  机上 3 mm 超の高さの 5〜95 パーセンタイル区間を 3 等分し、中央を使用する。
  マグが机上に直立し、付近の支配的な平面が机であることを仮定する。
  両マスクがない場合や推定が成立しない場合には生成しない。深度欠損、机の誤推定、
  マスクの誤りを含み得るため、正解ラベルや把持指令には使わない。
- 合成データによる確認は `python3 tools/test_compare_sam3.py -v`（NumPy、Pillow が必要）。
  実際の SAM 3 推論と録画の読み込みは別途確認する。
