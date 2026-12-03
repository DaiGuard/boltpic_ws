# AGENTS.md

## 1. プロジェクト概要
### 目的・スコープ

`Dobot Magician` を使用したボルトピッキングロボットです。
オンハンドカメラ（RealSense D435）の画像から YOLO（YOLOE）を使用してボルトを検出し、3 個の ArUco マーカによる 3 点平面推定と TF2 変換でボルトの 3D 位置を求め、ロボットの 2 指ハンドでピッキングします。
実装は Gazebo シミュレータ上で行い、完成後は実機で評価・テストを行います。

### 技術スタック・動作環境

- OS: Ubuntu 22.04
- ROS: ROS 2 Humble
- 言語: Python 3.10（システム Python）
- Docker 開発・テスト環境: Ubuntu 24.04 等のホスト環境から Ubuntu 22.04 / ROS 2 Humble 環境でのビルド・単体テスト・GUI 実行を行うための構成（`docker/`, `docker-compose.yml`, `./docker/run.sh`）を用意済み

現行の Gazebo ワールド・URDF プラグイン・ブリッジ定義は Jazzy / Gazebo Harmonic 向けに作成されており、Humble / Gazebo Fortress での互換性対応および動作は未検証。対応状況は「既知の罠・注意点」を参照すること。

## 2. ディレクトリ構成
### 主要ディレクトリ・パッケージ

```bash
boltpic_ws/
    ├ AGENTS.md             # エージェント・開発者向け運用ガイド
    ├ README.md             # セットアップ・Docker テスト手順
    ├ dependencies.repos    # 外部依存リポジトリ定義（vcstool）
    ├ docker-compose.yml    # ROS 2 Humble 動作テスト用 Compose 定義
    ├ docker/               # Dockerfile・NVIDIA 設定・起動スクリプト（run.sh）
    ├ build/                # パッケージをビルドした際の一時ファイル ※操作禁止
    ├ install/              # パッケージをビルドした生成ファイル ※操作禁止
    ├ log/                  # ビルドログを格納するフォルダ ※操作禁止
    ├ outputs/              # 検証用の出力画像など
    └ src/                  # パッケージのソースコードを格納するフォルダ
        ├ bolt_picking_sim/     # Gazebo シミュレーションパッケージ（自作: オンハンドカメラ付き URDF、magician_ros2 互換制御アダプタ、ボルトケース・ランダムボルト・ArUco マーカ自動スポーン）
        ├ bolt_picking_vision/  # カメラ取得・画像認識パッケージ（自作: RealSense D435 起動、YOLOE ボルト検出、ArUco 3 点平面推定・座標変換）
        ├ bolt_picking_control/ # ピッキング制御パッケージ（自作: ボルト連続ピッキング制御・グリッパ協調・異常停止）
        └ magician_ros2/        # Dobot Magician に必要なパッケージ（外部リポジトリ、vcs import で取得）
```

### 編集対象外・自動生成ファイル

- `build/`, `install/`, `log/` フォルダ内は操作を禁止する
- `boltpic_ws/` 外のファイル・フォルダへの変更（作成・編集・削除）が必要な場合は許可を求めること（参照のみ、`source /opt/ros/humble/setup.bash` 等の環境セットアップ、および変更を伴わない確認用コマンドの実行は許可不要）
- GitHub からクローンした既存パッケージ（`src/magician_ros2/` 等）を変更する場合は許可を求めること

## 3. 開発コマンド
### 必要パッケージのインストール

> `.venv` は ROS 2 Humble の Python 環境（`cv_bridge` 等）と不一致を起こす可能性があるため使用せず、システム Python（`/usr/bin/python3`）を使用する。システムやユーザーディレクトリへのインストールは事前に許可を得ること。

#### 1. ROS 2 / Gazebo / RealSense パッケージ（APT）
```bash
sudo apt update
sudo apt install -y \
  python3-pip \
  python3-pytest \
  python3-vcstool \
  python3-wheel \
  python3-yaml \
  ros-humble-cv-bridge \
  ros-humble-realsense2-camera \
  ros-humble-realsense2-description \
  ros-humble-ros-gz \
  ros-humble-rqt-image-view \
  ros-humble-tf-transformations \
  ros-humble-vision-msgs \
  ros-humble-xacro
```

`ros-humble-ros-gz` はシミュレータと ROS の連携パッケージ群を含む。Humble 標準の Gazebo は Fortress であり、現行の Harmonic 向け設定がそのまま動作する保証はない。`ros-humble-rqt-image-view` はデバッグ画像可視化用。

#### 2. 外部リポジトリの取得（初回クローン時）
```bash
vcs import src < dependencies.repos
```

#### 3. YOLO 推論・ArUco 検出用 Python パッケージ（システム Python / `--user`）
以下は CPU 推論用の依存関係を導入する手順。`setuptools` の競合を避けるため、PyTorch と `colcon-core` の両方に対応する範囲を指定する。一環境で CLIP のインポートと Humble での YOLOE 検出画像の保存・配信を確認済み。Ubuntu 22.04 の標準 pip では `--break-system-packages` を使用しない。なお ArUco 検出（`cv2.aruco.ArucoDetector`）も `opencv-python>=4.7,<4.12` に含まれる。
```bash
/usr/bin/python3 -m pip install --user \
  --index-url https://download.pytorch.org/whl/cpu \
  --extra-index-url https://pypi.org/simple \
  "numpy==1.26.4" "opencv-python>=4.7,<4.12" \
  "setuptools>=77.0.3,<80" "packaging>=22" \
  torch torchvision ultralytics

# Open-Vocabulary YOLO（YOLOE）のテキストプロンプト処理用依存
/usr/bin/python3 -m pip install --user ftfy regex tqdm wcwidth
/usr/bin/python3 -m pip install --user --no-build-isolation --no-deps \
  "git+https://github.com/ultralytics/CLIP.git@7ffa84b3bfa40c42ecc1c77147a855e69cb2dd40"

# CLIP が実際にインポートできることを確認する
/usr/bin/python3 -c 'import clip; print(clip.__file__)'
```

### Docker を使ったビルド・テスト・実行（推奨: Ubuntu 24.04 ホスト等）

ホスト側の `src/` と `outputs/` のみをコンテナ内（`/ws/src`, `/ws/outputs`）へマウントし、`build/`・`install/`・`log/` は Docker 名前付きボリュームへ分離されるため、ホスト側のビルド成果物と干渉しない。NVIDIA Container Runtime が有効なホストでは GPU 描画設定（`docker/compose.nvidia.yml`）が自動適用される。

```bash
# イメージのビルド
./docker/run.sh build

# コンテナ起動（ホスト GUI 共有有効。NVIDIA GPU を使わない場合は --no-gpu を指定）
./docker/run.sh up

# コンテナ内でのワークスペースビルド・単体テスト
./docker/run.sh build-ws
./docker/run.sh test

# 起動中コンテナへのシェル接続・任意コマンド実行
./docker/run.sh shell
./docker/run.sh exec <cmd...>

# コンテナの停止・クリーンアップ
./docker/run.sh down          # コンテナのみ停止（ビルドキャッシュ保持）
./docker/run.sh down --clean  # ビルド用ボリュームも含めて削除
```

### 環境セットアップ（ネイティブ Humble 環境）

新しいターミナルで ROS 2 Humble を読み込む。ビルド前に同じワークスペースの overlay を読み込まないこと。

```bash
source /opt/ros/humble/setup.bash
```

### ビルド

```bash
colcon build --symlink-install
```

ビルド成功後、実行・テストするターミナルでワークスペースを読み込む。

```bash
source ./install/setup.bash
```

### テスト
```bash
colcon test --packages-select bolt_picking_sim bolt_picking_vision bolt_picking_control --python-testing pytest
colcon test-result --verbose
```

### Lint・フォーマット
`ament_flake8` および `ament_pep257` を単体テストに組み込んでいるため、上記の `colcon test`（または `./docker/run.sh test`）で同時に検証される。

### 実行・動作確認

以下は起動コマンドの例。Humble / Gazebo Fortress 対応は未完了のため、動作確認前に「既知の罠・注意点」を確認すること。シミュレータと実機カメラは同じトピックを使用するため、画像源はどちらか一方を起動する。Docker コンテナ内（`/ws`）で実行する場合は `save_image_path` を `/ws/outputs/...` に指定する。
```bash
# 1. Gazebo シミュレータ（オンハンドカメラ付き Dobot + ボルトケース・ランダムボルト・ArUco マーカ自動スポーン）
# RViz2 も同時に起動する場合は use_rviz:=true を指定する
# ピッキング開始から 30 秒間の俯瞰動画を outputs/ へ自動保存する場合は record_video:=true を指定する
ros2 launch bolt_picking_sim dobot_sim.launch.py
ros2 launch bolt_picking_sim dobot_sim.launch.py use_rviz:=true
ros2 launch bolt_picking_sim dobot_sim.launch.py \
  record_video:=true \
  video_duration_s:=30.0 \
  video_trigger_mode:=picker_start \
  video_output_path:="$PWD/outputs/gazebo_bolt_picking_30s.mp4"

# （任意）起動済み Gazebo の俯瞰カメラ映像を単独で 30 秒間録画する
ros2 launch bolt_picking_sim record_sim_video.launch.py \
  duration_s:=30.0 \
  trigger_mode:=immediate \
  output_path:="$PWD/outputs/gazebo_bolt_picking_30s.mp4"

# （任意）RViz2 単体起動（別ターミナルから Sim/実機へ接続、または URDF 単体確認）
ros2 launch bolt_picking_sim rviz.launch.py use_sim_time:=true
ros2 launch bolt_picking_sim rviz.launch.py launch_robot_description:=true use_joint_state_publisher_gui:=true

# （任意）起動済み Gazebo へボルトケース・ボルト・ArUco マーカのみスポーン / /respawn_bolts サービス待機
ros2 launch bolt_picking_sim spawn_bolts.launch.py

# 2. 実機 RealSense D435 カメラ起動（/camera/color/image_raw に統一）
ros2 launch bolt_picking_vision realsense_camera.launch.py

# 3. YOLO ボルト検出ノード起動（検出結果画像の保存オプション付き）
# 実機カメラ使用時は use_sim_time:=false にする
ros2 launch bolt_picking_vision bolt_detector.launch.py \
  use_sim_time:=true \
  save_detection_image:=true \
  save_image_path:="$PWD/outputs/bolt_detection_result.png"

# 4. ArUco 3 点平面推定・ボルト 3D 位置推定ノード起動（デバッグ画像の保存オプション付き）
# 実機カメラ使用時は use_sim_time:=false にする
ros2 launch bolt_picking_vision bolt_pose_estimator.launch.py \
  use_sim_time:=true \
  save_debug_image:=true \
  save_image_path:="$PWD/outputs/bolt_pose_estimation_result.png"

# 5. ピッキング制御ノード起動（ボルトが見つからなくなるまで連続ピッキング、異常時は停止）
# 実機使用時は use_sim_time:=false にする。手動開始したい場合は auto_start:=false にし /start_picking を呼ぶ
ros2 launch bolt_picking_control bolt_picker.launch.py \
  use_sim_time:=true \
  auto_start:=true
```

## 4. コーディング規約・設計方針
### スタイル・命名規則

> 適用範囲: 自作パッケージのみ適用（`src/magician_ros2/` 内の既存コードには不要な整形を行わない）

#### Python コーディングスタイル
- **基本規格**: PEP 8 準拠（インデントはスペース4つ、1行の最大長は99文字 / ROS 2 標準）
- **型ヒント**: 関数の引数・戻り値には Python 3.10 の記法（`list[float]`, `float | None` 等）で型ヒントを付与する
- **インポート順**: 標準ライブラリ → サードパーティ（`cv2`, `numpy`, `ultralytics` 等） → ROS 2（`rclpy`, `*_msgs`） → 自作モジュール
- **コメント・Docstring**: 日本語で簡潔に記述する

#### Python 命名規則
| 対象 | 記法 | 例 |
| :--- | :--- | :--- |
| モジュール・ファイル | `snake_case` | `bolt_detector_node.py`, `bolt_pose_estimator_node.py` |
| クラス | `PascalCase` | `BoltDetectorNode`, `BoltPoseEstimatorNode` |
| 関数・メソッド・変数 | `snake_case` | `detect_bolts`, `target_pose` |
| 定数 | `UPPER_SNAKE_CASE` | `CONFIDENCE_THRESHOLD`, `ARUCO_DICT_MAP` |
| プライベート属性・メソッド | 先頭に `_` | `self._image_sub`, `_parse_bbox` |

#### ROS 2 命名規則
| 対象 | 記法・ルール | 例 |
| :--- | :--- | :--- |
| パッケージ名 | `snake_case`（共通プレフィックスを揃える） | `bolt_picking_sim`, `bolt_picking_vision`, `bolt_picking_control` |
| ノード名 | `snake_case`（役割を表す名詞） | `dobot_sim_controller`, `bolt_spawner`, `bolt_detector`, `bolt_pose_estimator` |
| トピック名 | `snake_case`（名詞） | `/camera/color/image_raw`, `/bolt_detector/detections`, `/bolt_pose_estimator/bolt_poses` |
| サービス / アクション名 | `snake_case`（動作を表す動詞＋名詞） | `/respawn_bolts`, `/pick_bolt`, `/compute_grasp_pose` |
| パラメータ名 | `snake_case`（階層は `.` 区切り） | `yolo.confidence_threshold`, `aruco.marker_size_m`, `pick.fixed_pick_z_m` |
| カスタム msg / srv / action | 型名は `PascalCase`、フィールドは `snake_case` | `BoltDetection.msg` (`center_x_px`) |
| Launch / 設定ファイル | `<機能名>.launch.py` / `<機能名>.yaml` | `dobot_sim.launch.py`, `yolo_params.yaml`, `aruco_plane_params.yaml` |
| TF フレーム名 | `snake_case` | `magician_root_link`, `camera_optical_frame`, `magician_link_gripper_core` |

#### 単位・座標系の明示
- `magician_ros2`（mm / deg）と ROS 2 標準（m / rad）の混在によるバグを防ぐため、物理量や画像座標の変数・パラメータには単位サフィックスを付ける
  - 例: `_m`, `_mm`, `_rad`, `_deg`, `_px`（例: `pick_z_mm`, `yaw_rad`, `bbox_center_x_px`）
- 座標変換が絡む変数は基準フレームを明示する
  - 例: `bolt_pose_cam`, `bolt_pose_base`

### アーキテクチャ・設計上のルール

#### ノード・モジュールの責務分離
- 機能は以下の 4 つに分割する
  1. カメラ取得（`realsense_camera.launch.py` / Gazebo `sim_bridge`）
  2. YOLO 検出（`bolt_detector` + `bolt_detector_utils.py`）
  3. 座標変換・3D 位置推定（`bolt_pose_estimator` + `aruco_plane_utils.py`）
  4. ピッキング制御（`bolt_picker` + `bolt_picker_utils.py`）
- ROS 2 通信部（`Node` サブクラス）と純粋なロジック（YOLO 後処理・ArUco 3 点平面推定・キネマティクス・スポーン配置計算など）を分離し、単体テストしやすい構成にする

#### 通信手段（Topic / Service / Action）の使い分け
- **Topic**: 連続データ（カメラ画像、ボルト 2D 検出結果、ボルト 3D 位置推定結果など）
- **Service**: 短時間の要求・応答（グリッパ開閉 `/dobot_gripper_service`、ボルト再スポーン `/respawn_bolts` など）
- **Action**: 時間がかかり進捗通知やキャンセルが必要な動作（アーム移動 `/PTP_action`、ピッキング一連動作など）

#### 既存スタック（ハードウェア層）との境界
- 自作ノードから既存パッケージ（`magician_ros2` 等）を依存パッケージとして使用してよい
- シミュレーション側では `bolt_picking_sim` の `dobot_sim_controller` が `magician_ros2` 互換の `/PTP_action`、`/dobot_gripper_service`、`/dobot_joint_states`、`/dobot_TCP`、`/gripper_status_rviz` を提供し、上位制御ノードが実機・シミュレータ共通インターフェースで接続できる構成とする
- 既存パッケージのソースコード自体を変更する場合は、事前許可のルールに従う

#### 設定・パラメータ管理（ハードコード禁止）
- YOLO の信頼度閾値、ArUco マーカ設定、作業平面・TF・可動範囲パラメータ、ピッキング高さ、待機姿勢などの設定値はコード内に直書きせず、ROS パラメータ + YAML（`config/`）で管理する

#### 座標変換の扱い
- ワーク配置面は平面・高さ固定とする前提で、`bolt_pose_estimator` が以下の手順でカメラ座標系からロボットベース座標系へ変換する（詳細は [aruco_plane_params.yaml](src/bolt_picking_vision/config/aruco_plane_params.yaml) を参照）：
  1. ボルトケース外側の作業面（`z = 0`）に別体配置した **3 個の ArUco マーカ**（`DICT_4X4_50`, ID: `0, 1, 2`, 1 辺 `25mm`）を検出し、個別 PnP（`SOLVEPNP_IPPE_SQUARE`）と静止撮影向け移動中央値フィルタにより、カメラ光学座標系（`camera_optical_frame`）での 3 点作業平面を推定する
  2. YOLO 検出結果の 2D 中心画素の視線と、ボルト中心高さオフセット（`plane.plane_height_offset_m`）を加えた作業平面との交点を計算し、斜めカメラの視差を補正したカメラ座標系 3D 位置を求める
  3. TF2 により `camera_optical_frame` → `magician_root_link`（ロボットベース座標系）へ変換し、`/bolt_pose_estimator/bolt_poses`（`geometry_msgs/PoseArray`）として配信する
  4. ピッキング高さ Z は固定値パラメータ（`pick.use_fixed_pick_z: true`, `pick.fixed_pick_z_m`）で管理し、変換後 Z の偏差監視（`plane.max_z_deviation_m`）および Dobot 可動範囲の XY 安全チェック（`workspace.*`）を行う

#### 異常系・安全面の設計方針
- 以下の異常を検知した場合は、エラーまたは警告を出力し、異常データを破棄または安全に停止する
  - ボルト未検出時
  - ArUco マーカ未検出・3 点平面品質異常（三角形面積不足、法線角異常、変換後 Z 偏差超過、平面鮮度超過）時
  - TF 変換取得失敗時
  - 目標位置が可動範囲外の場合
  - Action / Service のタイムアウト発生時

## 5. 作業フロー・運用ルール
### 開発フェーズ（大枠作業フロー）
1. **シミュレータ環境構築**（実装済み ※Humble / Gazebo Fortress 互換対応は未検証）
   - 1.1 Dobot Magician にオンハンドカメラ（RealSense D435）を取り付け、Gazebo にスポーン・互換制御できるようにする（`dobot_magician_camera.urdf.xacro`, `dobot_sim.launch.py`, `dobot_sim_controller`）
   - 1.2 ロボット底面と同じ高さにボルトケース・ランダムボルト・ArUco マーカをスポーンできるようにする（`bolt_spawner`, `spawn_bolts.launch.py`）
2. **カメラ取得ノード作成**（実装済み ※実機・Humble での配信は要確認）
   - 2.1 Gazebo から画像を取得できるようにする（`sim_bridge.yaml`）
   - 2.2 実機 RealSense D435 カメラから画像を取得できるようにする（`realsense_camera.launch.py`, `realsense_d435.yaml`）
3. **YOLO ボルト検出ノード作成**（実装済み: `bolt_detector` / YOLOE、一環境で Humble 動作確認済み）
4. **座標変換ノード作成**（実装中: `bolt_pose_estimator` / ArUco 3 点平面推定＋TF2 変換）
5. **ピッキング制御ノード作成**（実装中: `bolt_picker` / ボルト連続ピッキング・アプローチ前グリッパ開・異常停止）

### 変更時の基本手順
1. **変更前確認**: 既存パッケージ（`src/magician_ros2/` 等）や `boltpic_ws/` 外への変更（作成・編集・削除）が必要な場合は、着手前に必ず許可を得る（参照のみ、環境セットアップ、および変更を伴わない確認用コマンドの実行は許可不要）
2. **環境セットアップ**: ネイティブ環境ではビルド前に ROS 2 Humble を読み込み、ビルド成功後にワークスペースを読み込む（`3. 開発コマンド` を参照）。Docker 環境では `./docker/run.sh` を使用する
3. **パッケージ定義の更新**: ノード・Launch・設定ファイル・依存ライブラリを追加した場合は、`setup.py`（`entry_points` / `data_files`）と `package.xml` を忘れずに更新する
4. **ビルドと再読み込み**:
   - ネイティブ環境: `colcon build --symlink-install --packages-select <pkg>` を実行し、`setup.py` / `package.xml` / カスタム `msg`・`srv`・`action` / 新規ファイルを追加・変更した場合は必ず `source ./install/setup.bash` を再実行する
   - Docker 環境: `./docker/run.sh build-ws`（必要に応じて `--packages-select <pkg>` を付与）を実行する
5. **テスト・動作確認**:
   - ネイティブ環境: `colcon test --packages-select <pkg> --python-testing pytest` および `colcon test-result --verbose` で単体テスト・Lint を確認する
   - Docker 環境: `./docker/run.sh test` で単体テスト・Lint を確認する
   - 必要に応じて Gazebo シミュレータや `ros2 topic` / `ros2 node` コマンドで疎通を確認する

### Git・コミット・PR規約
- **コミット対象外（`.gitignore` 対象）**:
  - ROS 2 生成物（`build/`, `install/`, `log/`）
  - Python キャッシュ（`__pycache__/`, `*.pyc`, `*.egg-info/`, `.pytest_cache/`）
  - 大容量ファイル（YOLO 重み・モデルファイル `*.pt` / `*.onnx` / `*.ts`、rosbag データ等）
  - ローカルエージェント・MCP 設定（`/.agents/`）
  - 外部クローンしたリポジトリ（`src/magician_ros2/` 等）は独立した Git 管理のため、無断で変更・コミットしない
- **ブランチ命名**: `main` へ直接作業せず、用途ごとにブランチを切る
  - 例: `feat/<機能名>`, `fix/<内容>`, `refactor/<内容>`, `docs/<内容>`（例: `feat/aruco-plane-pose-estimation`）
- **コミットメッセージ**: 1 コミット 1 目的を心がけ、Conventional Commits 形式 + 日本語の簡潔な要約で記述する
  - プレフィックス: `feat`, `fix`, `refactor`, `test`, `docs`, `chore`
  - 例: `feat: オンハンドカメラ付きDobotのURDFを追加`
- **PR の記載内容**: 変更内容の要約、確認したコマンド（ビルド・テスト・Gazebo 起動手順など）、関連する開発フェーズを記載する
- **操作制限**: `git commit` / `git push` / PR 作成はユーザーの明示的な指示がある場合のみ実行する

## 6. 禁止事項・注意事項
### 禁止操作・安全ルール
- **許可不要で実行してよい操作**:
  - `source /opt/ros/humble/setup.bash`（または `setup.sh`）などの環境セットアップコマンドの実行
  - `boltpic_ws/` 外のデータ・ファイルの参照（読み取りのみ）
  - ファイルやシステム状態に変更を加えない確認用コマンドの実行（例: `ls`, `find`, `grep`, `cat`, `which`, `git status` / `git diff` / `git log`, `ros2 topic` / `ros2 node` / `ros2 pkg` 等の参照系コマンド）。これらに都度許可を求めない
  - テスト実行・動作確認（テストラン）コマンドの実行（例: `colcon test`, `colcon test-result`, `pytest`, `ros2 launch`, `ros2 run`, `xacro`, Gazebo シミュレータでのテスト実行、および `./docker/run.sh build-ws` / `test` / `exec` 等のコンテナ内ビルド・テスト・動作確認コマンド）。これらに都度許可を求めない
  - Blender MCP（`blender-mcp`）ツールの使用（3D モデルの作成・編集・エクスポート、シーン確認・レンダリングなど）
- **事前に許可が必要な操作**:
  - `boltpic_ws/` 外のファイル・フォルダへの変更（作成・編集・削除）
  - GitHub からクローンした既存パッケージ（`src/magician_ros2/` 等）の変更

### 既知の罠・注意点
- **Humble / Gazebo Fortress の互換性**: 現行のワールド（`bolt_picking.sdf`）、URDF プラグイン（`gz-sim-*`）、ブリッジ（`gz.msgs.*`）、Launch（`GZ_SIM_RESOURCE_PATH`）は Gazebo Harmonic 向け。Humble 標準の Fortress ではプラグイン名、メッセージ型、リソースパス等の対応と動作確認が必要。
- **YOLOE の依存関係**: CLIP を通常のビルド分離で導入した際に `UNKNOWN-0.0.0` となり、`clip` をインポートできなかった例がある。上記の `--no-build-isolation` による導入と Humble での検出画像の保存・配信は一環境で確認済みだが、他の環境や実機での動作は別途検証が必要。
- **OpenCV ArUco API 要件**: `aruco_plane_utils.py` は OpenCV 4.7 以降で導入された `cv2.aruco.ArucoDetector` API を使用するため、`opencv-python>=4.7,<4.12` が必要（Ubuntu 22.04 APT 標準の `python3-opencv` 4.5 系では動作しない）。
- **`.venv` は使用しない**: `rclpy` / `cv_bridge` と Python・NumPy の組み合わせによって ABI 不一致やインポートエラーが発生する。NumPy 2 系への更新は避け、依存導入後に動作を確認すること。
- **`setuptools` のバージョン競合**: pip で `~/.local` に導入された `setuptools` がシステム版より優先され、`colcon test` が失敗することがある。バージョンと導入元を確認し、ユーザー環境の変更前に許可を得ること。
- **OpenCV の重複**: `opencv-python` と `opencv-python-headless` は同じ `cv2` ファイルを共有するため、両方導入済みの場合は安易に片方を削除せず、環境の変更前に影響を確認すること。
- **カメラトピックの統一**: Gazebo（`bolt_picking_sim`）と実機 RealSense D435（`bolt_picking_vision`）は、設定上どちらも `/camera/color/image_raw` および `/camera/color/camera_info`（`640x480` / `30fps` / `rgb8`）を使用する。Humble での実際の配信は要確認。
- **RealSense D435 の RGB 光学オフセット整合**: URDF（`dobot_magician_camera.urdf.xacro`）と `bolt_spawner.yaml` で、D435 筐体中心から RGB レンズ光学原点までのオフセット（`y=+0.0325m`, `z=+0.0042m`）とボルトケース中心・ArUco マーカ配置を整合させている。カメラ位置やオフセットを変更する場合は両ファイルを合わせて更新すること。
- **YOLO 重みファイルの配置と自動取得**: [yolo_params.yaml](src/bolt_picking_vision/config/yolo_params.yaml) では `package://bolt_picking_vision/models/yoloe-11s-seg.pt` 形式で参照しており、読み込み時のみ同 `models/` ディレクトリで `mobileclip_blt.ts` も含めて解決されるため、起動時の `cd` は不要。なお `*.pt` / `*.ts` は `.gitignore` 対象のため、新規環境では初回起動時に自動ダウンロードされる。

## 7. 関連ドキュメント・参照先
- プロジェクト概要・Docker 実行手順: [README.md](README.md)
- 外部依存リポジトリ定義: [dependencies.repos](dependencies.repos)
- Docker 環境定義: [docker-compose.yml](docker-compose.yml)、[docker/Dockerfile](docker/Dockerfile)、[docker/run.sh](docker/run.sh)
- シミュレーション設定: [dobot_magician_camera.urdf.xacro](src/bolt_picking_sim/urdf/dobot_magician_camera.urdf.xacro)、[bolt_spawner.yaml](src/bolt_picking_sim/config/bolt_spawner.yaml)、[dobot_sim_controller.yaml](src/bolt_picking_sim/config/dobot_sim_controller.yaml)、[sim_bridge.yaml](src/bolt_picking_sim/config/sim_bridge.yaml)、[bolt_picking.rviz](src/bolt_picking_sim/rviz/bolt_picking.rviz)
- ビジョン・座標変換設定: [realsense_d435.yaml](src/bolt_picking_vision/config/realsense_d435.yaml)、[yolo_params.yaml](src/bolt_picking_vision/config/yolo_params.yaml)、[aruco_plane_params.yaml](src/bolt_picking_vision/config/aruco_plane_params.yaml)
- ピッキング制御設定: [bolt_picker_params.yaml](src/bolt_picking_control/config/bolt_picker_params.yaml)
