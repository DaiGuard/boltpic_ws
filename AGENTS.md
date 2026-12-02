# AGENTS.md

## 1. プロジェクト概要
### 目的・スコープ

`Dobot Magician` を使用したボルトピッキングロボットです
オンハンドカメラの画像からYOLOを使用してボルトを検出し、
ロボットの２指ハンドでピッキングします
実装はGazeboシミュレータ上で実装し、完成後は実機で評価・テストを行う

### 技術スタック・動作環境

OS: Ubuntu 24.04
ROS: Jazzy
言語: Python

## 2. ディレクトリ構成
### 主要ディレクトリ・パッケージ

```bash
boltpic_ws/
    ├ build/ # パッケージをビルドした際の一時ファイル ※操作禁止
    ├ install/ # パッケージをビルドした生成ファイル ※操作禁止
    ├ log/ # ビルドログを格納するフォルダ ※操作禁止
    ├ outputs/ # 検証用の出力画像など
    └ src/ # パッケージのソースコードを格納するフォルダ
        ├ bolt_picking_sim/ # Gazebo シミュレーションパッケージ（自作）
        ├ bolt_picking_vision/ # RealSense カメラ取得・YOLO 検出パッケージ（自作）
        └ magician_ros2/ # Dobot Magician に必要なパッケージ（外部リポジトリ）
```
### 編集対象外・自動生成ファイル

- `build/`, `install/`, `log/` フォルダ内は操作を禁止する
- `dobot_ws/` 外のファイル・フォルダへの変更（作成・編集・削除）が必要な場合は許可を求めること（参照のみ、`source /opt/ros/jazzy/setup.bash` 等の環境セットアップ、および変更を伴わない確認用コマンドの実行は許可不要）
- Githubからクローンした既存パッケージを変更する場合は許可を求めること

## 3. 開発コマンド
### 必要パッケージのインストール

> `.venv` は ROS 2 Jazzy の Python 環境（`cv_bridge` 等）と不一致を起こすため使用せず、システム Python（`/usr/bin/python3`）上で統一して導入する。

#### 1. ROS 2 / Gazebo / RealSense パッケージ（APT）
```bash
sudo apt update
sudo apt install -y \
  python3-vcstool \
  ros-jazzy-cv-bridge \
  ros-jazzy-realsense2-camera \
  ros-jazzy-realsense2-description \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-ros-gz-image \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-vision-msgs \
  ros-jazzy-xacro
```

#### 2. 外部リポジトリの取得（初回クローン時）
```bash
vcs import src < dependencies.repos
```

#### 3. YOLO 推論用 Python パッケージ（システム Python / `--user`）
ROS 2 Jazzy 標準の `numpy==1.26.4` と `colcon test` 互換のシステム `setuptools`（68 系）を維持するため、以下の手順で導入する。
```bash
pip3 install --user --break-system-packages \
  --index-url https://download.pytorch.org/whl/cpu \
  --extra-index-url https://pypi.org/simple \
  "numpy==1.26.4" "opencv-python-headless<4.12" torch torchvision ultralytics

# Open-Vocabulary YOLO（YOLOE）のテキストプロンプト処理用依存
pip3 install --user --break-system-packages --no-deps \
  ftfy regex tqdm wcwidth git+https://github.com/ultralytics/CLIP.git

# torch の依存で新しい setuptools が入った場合は colcon test 互換のため削除しシステム版を使用
pip3 uninstall -y --break-system-packages setuptools
```

### 環境セットアップ

```bash
source /opt/ros/jazzy/setup.bash
source ./install/setup.bash
```

### ビルド

```bash
colcon build --symlink-install
```

### テスト
```bash
colcon test --packages-select bolt_picking_sim bolt_picking_vision
colcon test-result --verbose
```

### Lint・フォーマット
`ament_flake8` および `ament_pep257` を単体テストに組み込んでいるため、上記の `colcon test` で同時に検証される。

### 実行・動作確認
```bash
# 1. Gazebo シミュレータ（オンハンドカメラ付き Dobot + ボルト自動スポーン）
ros2 launch bolt_picking_sim dobot_sim.launch.py

# 2. 実機 RealSense D435 カメラ起動（/camera/color/image_raw に統一）
ros2 launch bolt_picking_vision realsense_camera.launch.py

# 3. YOLO ボルト検出ノード起動（検出結果画像の保存オプション付き）
ros2 launch bolt_picking_vision bolt_detector.launch.py \
  use_sim_time:=true \
  save_detection_image:=true \
  save_image_path:=/home/dai_guard/Workspaces/boltpic_ws/outputs/bolt_detection_result.png
```

## 4. コーディング規約・設計方針
### スタイル・命名規則

> 適用範囲: 自作パッケージのみ適用（`src/magician_ros2/` 内の既存コードには不要な整形を行わない）

#### Python コーディングスタイル
- **基本規格**: PEP 8 準拠（インデントはスペース4つ、1行の最大長は99文字 / ROS 2 標準）
- **型ヒント**: 関数の引数・戻り値には Python 3.12 の記法（`list[float]`, `float | None` 等）で型ヒントを付与する
- **インポート順**: 標準ライブラリ → サードパーティ（`cv2`, `numpy`, `ultralytics` 等） → ROS 2（`rclpy`, `*_msgs`） → 自作モジュール
- **コメント・Docstring**: 日本語で簡潔に記述する

#### Python 命名規則
| 対象 | 記法 | 例 |
| :--- | :--- | :--- |
| モジュール・ファイル | `snake_case` | `bolt_detector_node.py` |
| クラス | `PascalCase` | `BoltDetectorNode` |
| 関数・メソッド・変数 | `snake_case` | `detect_bolts`, `target_pose` |
| 定数 | `UPPER_SNAKE_CASE` | `CONFIDENCE_THRESHOLD` |
| プライベート属性・メソッド | 先頭に `_` | `self._image_sub`, `_parse_bbox` |

#### ROS 2 命名規則
| 対象 | 記法・ルール | 例 |
| :--- | :--- | :--- |
| パッケージ名 | `snake_case`（共通プレフィックスを揃える） | `bolt_picking_vision`, `bolt_picking_control` |
| ノード名 | `snake_case`（役割を表す名詞） | `bolt_detector`, `pick_controller` |
| トピック名 | `snake_case`（名詞） | `/camera/image_raw`, `/bolt_detector/detections` |
| サービス / アクション名 | `snake_case`（動作を表す動詞＋名詞） | `/pick_bolt`, `/compute_grasp_pose` |
| パラメータ名 | `snake_case`（階層は `.` 区切り） | `yolo.confidence_threshold`, `gripper.open_width_mm` |
| カスタム msg / srv / action | 型名は `PascalCase`、フィールドは `snake_case` | `BoltDetection.msg` (`center_x_px`) |
| Launch / 設定ファイル | `<機能名>.launch.py` / `<機能名>.yaml` | `bolt_picking.launch.py`, `yolo_params.yaml` |
| TF フレーム名 | `snake_case` | `base_link`, `camera_optical_frame`, `gripper_link` |

#### 単位・座標系の明示
- `magician_ros2`（mm / deg）と ROS 2 標準（m / rad）の混在によるバグを防ぐため、物理量や画像座標の変数・パラメータには単位サフィックスを付ける
  - 例: `_m`, `_mm`, `_rad`, `_deg`, `_px`（例: `pick_z_mm`, `yaw_rad`, `bbox_center_x_px`）
- 座標変換が絡む変数は基準フレームを明示する
  - 例: `bolt_pose_cam`, `bolt_pose_base`

### アーキテクチャ・設計上のルール

#### ノード・モジュールの責務分離
- 機能は以下の4つに分割する
  1. カメラ取得
  2. YOLO検出
  3. 座標変換
  4. ピッキング制御
- ROS 2 通信部（`Node` サブクラス）と純粋なロジック（YOLO後処理・座標計算など）を分離し、単体テストしやすい構成にする

#### 通信手段（Topic / Service / Action）の使い分け
- **Topic**: 連続データ（カメラ画像、ボルト検出結果など）
- **Service**: 短時間の要求・応答（グリッパ開閉、単発の座標計算など）
- **Action**: 時間がかかり進捗通知やキャンセルが必要な動作（アーム移動、ピッキング一連動作など）

#### 既存スタック（ハードウェア層）との境界
- 自作ノードから既存パッケージ（`magician_ros2` 等）を依存パッケージとして使用してよい
- 既存パッケージのソースコード自体を変更する場合は、事前許可のルールに従う

#### 設定・パラメータ管理（ハードコード禁止）
- YOLOの信頼度閾値、カメラキャリブレーション値、ピッキング高さ、待機姿勢などの設定値はコード内に直書きせず、ROS パラメータ + YAML（`config/`）で管理する

#### 座標変換の扱い
- ワークの高さは固定とする前提で、オンハンドカメラ（カメラ座標系）→ ロボットベース座標系への変換はカメラの XY 方向のみスケール変換を行い、Z（高さ）は固定値（パラメータ管理）を使用する

#### 異常系・安全面の設計方針
- 以下の異常を検知した場合は、エラーを出力して安全に停止する
  - ボルト未検出時
  - 目標位置が可動範囲外の場合
  - Action / Service のタイムアウト発生時

## 5. 作業フロー・運用ルール
### 開発フェーズ（大枠作業フロー）
1. **シミュレータ環境構築**
   - 1.1 Dobot Magician にオンハンドカメラを取り付け、Gazebo にスポーンできるようにする
   - 1.2 ロボット底面と同じ高さにボルトをスポーンできるようにする
2. **カメラ取得ノード作成**
   - 2.1 Gazebo から画像を取得できるようにする
   - 2.2 USB カメラから画像を取得できるようにする
3. **YOLO ボルト検出ノード作成**
4. **座標変換ノード作成**
5. **ピッキング制御ノード作成**

### 変更時の基本手順
1. **変更前確認**: 既存パッケージ（`src/magician_ros2/` 等）や `dobot_ws/` 外への変更（作成・編集・削除）が必要な場合は、着手前に必ず許可を得る（参照のみ、環境セットアップ、および変更を伴わない確認用コマンドの実行は許可不要）
2. **環境セットアップ**: コマンド実行前に ROS 2 およびワークスペースの環境を読み込む（`3. 開発コマンド` を参照）
3. **パッケージ定義の更新**: ノード・Launch・設定ファイル・依存ライブラリを追加した場合は、`setup.py`（`entry_points` / `data_files`）と `package.xml` を忘れずに更新する
4. **ビルドと再読み込み**:
   - 対象パッケージをビルドする（`colcon build --symlink-install --packages-select <pkg>`）
   - `setup.py` / `package.xml` / カスタム `msg`・`srv`・`action` / 新規ファイルを追加・変更した場合は、必ず再ビルド後に `source ./install/setup.bash` を再実行する
5. **テスト・動作確認**:
   - `colcon test --packages-select <pkg>` および `colcon test-result --verbose` で単体テスト・Lint を確認する
   - 必要に応じて Gazebo シミュレータや `ros2 topic` / `ros2 node` コマンドで疎通を確認する

### Git・コミット・PR規約
- **コミット対象外（`.gitignore` 対象）**:
  - ROS 2 生成物（`build/`, `install/`, `log/`）
  - Python キャッシュ（`__pycache__/`, `*.pyc`, `*.egg-info/`）
  - 大容量ファイル（YOLO 重みファイル `*.pt` / `*.onnx`、rosbag データ等）
  - 外部クローンしたリポジトリ（`src/magician_ros2/` 等）は独立した Git 管理のため、無断で変更・コミットしない
- **ブランチ命名**: `main` へ直接作業せず、用途ごとにブランチを切る
  - 例: `feat/<機能名>`, `fix/<内容>`, `refactor/<内容>`, `docs/<内容>`（例: `feat/gazebo-onhand-camera`）
- **コミットメッセージ**: 1コミット1目的を心がけ、Conventional Commits 形式 + 日本語の簡潔な要約で記述する
  - プレフィックス: `feat`, `fix`, `refactor`, `test`, `docs`, `chore`
  - 例: `feat: オンハンドカメラ付きDobotのURDFを追加`
- **PR の記載内容**: 変更内容の要約、確認したコマンド（ビルド・テスト・Gazebo起動手順など）、関連する開発フェーズを記載する
- **操作制限**: `git commit` / `git push` / PR 作成はユーザーの明示的な指示がある場合のみ実行する

## 6. 禁止事項・注意事項
### 禁止操作・安全ルール
- **許可不要で実行してよい操作**:
  - `source /opt/ros/jazzy/setup.bash`（または `setup.sh`）などの環境セットアップコマンドの実行
  - `dobot_ws/` 外のデータ・ファイルの参照（読み取りのみ）
  - ファイルやシステム状態に変更を加えない確認用コマンドの実行（例: `ls`, `find`, `grep`, `cat`, `which`, `git status` / `git diff` / `git log`, `ros2 topic` / `ros2 node` / `ros2 pkg` 等の参照系コマンド）。これらに都度許可を求めない
  - テスト実行・動作確認（テストラン）コマンドの実行（例: `colcon test`, `colcon test-result`, `pytest`, `ros2 launch`, `ros2 run`, `xacro`, Gazebo シミュレータでのテスト実行等）。これらに都度許可を求めない
  - Blender MCP（`blender-mcp`）ツールの使用（3Dモデルの作成・編集・エクスポート、シーン確認・レンダリングなど）
- **事前に許可が必要な操作**:
  - `dobot_ws/` 外のファイル・フォルダへの変更（作成・編集・削除）
  - GitHub からクローンした既存パッケージ（`src/magician_ros2/` 等）の変更

### 既知の罠・注意点
- **`.venv` は使用しない**: ROS 2 Jazzy の `rclpy` / `cv_bridge` はシステム Python 3.12 および `numpy==1.26.4` 向けにビルドされているため、仮想環境や `numpy>=2` を混在させると ABI 不一致やインポートエラーが発生する。
- **`setuptools` のバージョン競合**: `torch` インストール時に `~/.local` へ `setuptools>=72` が入ると、`colcon test` が `NO TESTS RAN`（exit code 5）で失敗する。`pip3 uninstall -y --break-system-packages setuptools` で Ubuntu 標準版（68 系）へ戻すこと。
- **カメラトピックの統一**: Gazebo（`bolt_picking_sim`）と実機 RealSense D435（`bolt_picking_vision`）はどちらも `/camera/color/image_raw` および `/camera/color/camera_info`（`640x480` / `30fps` / `rgb8`）に統一している。
- **YOLO 重みファイルの配置と自動取得**: [yolo_params.yaml](src/bolt_picking_vision/config/yolo_params.yaml) では `package://bolt_picking_vision/models/yoloe-11s-seg.pt` 形式で参照しており、読み込み時のみ同 `models/` ディレクトリで `mobileclip_blt.ts` も含めて解決されるため、起動時の `cd` は不要。なお `*.pt` / `*.ts` は `.gitignore` 対象のため、新規環境では初回起動時に自動ダウンロードされる。

## 7. 関連ドキュメント・参照先
