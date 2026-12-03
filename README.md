# boltpic_ws

Dobot Magician とオンハンドカメラ・YOLO を用いたボルトピッキングロボットの ROS 2 ワークスペースです。
Gazebo シミュレータ上での開発・検証を行ったのち、実機で評価・テストを行います。

## 動作環境

- OS: Ubuntu 22.04
- ROS 2: Humble
- 言語: Python 3.10

現行コードは Jazzy / Gazebo Harmonic 向けに作成されており、Humble 対応は未完了です。一環境で YOLO 検出画像の保存・配信を確認していますが、Gazebo Fortress との互換性や実機での動作は引き続き検証が必要です。詳細は [AGENTS.md](AGENTS.md) を参照してください。

## ディレクトリ構成

```text
boltpic_ws/
├── AGENTS.md
├── README.md
├── dependencies.repos      # 外部依存リポジトリ定義（vcstool）
└── src/
    ├── bolt_picking_sim/   # Gazebo シミュレーションパッケージ（自作）
    ├── bolt_picking_vision/ # カメラ取得・YOLO 検出パッケージ（自作）
    └── magician_ros2/      # Dobot Magician パッケージ（vcs import で取得）
```

## セットアップ

### 1. リポジトリのクローンと外部パッケージの取得

外部依存パッケージは [`vcstool`](https://github.com/dirk-thomas/vcstool) を用いて管理しています。

```bash
git clone https://github.com/DaiGuard/boltpic_ws.git
cd boltpic_ws
vcs import src < dependencies.repos
```

> `vcstool` が未インストールの場合は以下で導入してください。
> ```bash
> sudo apt update && sudo apt install -y python3-vcstool
> ```

### 2. 依存関係の導入

ROS 2 Humble を導入したうえで、必要な Gazebo・カメラ関連パッケージなどを導入します。詳細は [AGENTS.md](AGENTS.md) を参照してください。

```bash
sudo apt update
sudo apt install -y \
  python3-pip \
  python3-wheel \
  ros-humble-cv-bridge \
  ros-humble-realsense2-camera \
  ros-humble-realsense2-description \
  ros-humble-ros-gz \
  ros-humble-vision-msgs \
  ros-humble-xacro
```

YOLOE の Python 依存関係と CLIP の導入手順は [AGENTS.md](AGENTS.md) を参照してください。一環境で CLIP のインポートと Humble での検出画像の保存・配信を確認しています。

### 3. 環境読み込みとビルド

新しいターミナルで ROS 2 を読み込み、ビルドが成功してからワークスペースを読み込みます。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 実行例（Gazebo シミュレーション）

現在のワールドと設定は Gazebo Harmonic 向けのため、Humble 標準の Fortress では対応・検証が必要です。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch bolt_picking_sim dobot_sim.launch.py use_rviz:=true
```

RViz2 のみを別ターミナルから起動する場合（シミュレーション実行中・実機接続・URDF 単体確認）：

```bash
# シミュレーション実行中の RViz2 接続
ros2 launch bolt_picking_sim rviz.launch.py use_sim_time:=true

# 実機環境での RViz2 接続
ros2 launch bolt_picking_sim rviz.launch.py use_sim_time:=false

# Gazebo・実機なしで URDF とカメラ配置を確認
ros2 launch bolt_picking_sim rviz.launch.py \
  launch_robot_description:=true \
  use_joint_state_publisher_gui:=true
```

## Docker を使った動作テスト（Ubuntu 22.04 / ROS 2 Humble + GUI 共有）

Ubuntu 24.04 などのホスト環境から Ubuntu 22.04 / ROS 2 Humble 環境でのビルド・単体テスト・Gazebo 等の GUI 実行を行うための Docker 環境を用意しています。
ホスト側の `src/` と `outputs/` のみをコンテナ内（`/ws/src`, `/ws/outputs`）へマウントし、`build/`・`install/`・`log/` は Docker 名前付きボリュームへ分離されるため、ホスト側のビルド成果物と干渉しません。

### 1. イメージのビルド

```bash
./docker/run.sh build
```

### 2. コンテナの起動（ホスト GUI 共有）

NVIDIA Container Runtime が有効なホストでは GPU 描画設定（`docker/compose.nvidia.yml`）を自動で適用し、`xhost +local:docker` によりホスト画面への GUI 共有を有効化します。

```bash
./docker/run.sh up
```

> NVIDIA GPU を使わない場合は `./docker/run.sh --no-gpu up` を指定してください。

### 3. コンテナ内でのビルド・単体テスト

```bash
./docker/run.sh build-ws
./docker/run.sh test
```

### 4. コンテナへ接続して Gazebo / YOLO を実行

複数ターミナルから `./docker/run.sh shell` で同じコンテナへ接続できます。

```bash
# ターミナル 1: Gazebo シミュレータ
./docker/run.sh shell
source /ws/install/setup.bash
ros2 launch bolt_picking_sim dobot_sim.launch.py

# ターミナル 2: YOLO ボルト検出ノード（別ターミナルで実行）
./docker/run.sh shell
source /ws/install/setup.bash
ros2 launch bolt_picking_vision bolt_detector.launch.py \
  use_sim_time:=true \
  save_detection_image:=true \
  save_image_path:="/ws/outputs/bolt_detection_result.png"
```

### 5. コンテナの停止・クリーンアップ

```bash
./docker/run.sh down          # コンテナのみ停止（ビルドキャッシュ保持）
./docker/run.sh down --clean  # ビルド用ボリュームも含めて削除
```
