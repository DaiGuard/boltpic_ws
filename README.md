# boltpic_ws

Dobot Magician とオンハンドカメラ・YOLO を用いたボルトピッキングロボットの ROS 2 ワークスペースです。
Gazebo シミュレータ上での開発・検証を行ったのち、実機で評価・テストを行います。

## 動作環境

- OS: Ubuntu 24.04
- ROS 2: Jazzy
- 言語: Python

## ディレクトリ構成

```text
boltpic_ws/
├── AGENTS.md
├── README.md
├── dependencies.repos      # 外部依存リポジトリ定義（vcstool）
└── src/
    ├── bolt_picking_sim/   # Gazebo シミュレーションパッケージ（自作）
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

### 2. 環境読み込みとビルド

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## 実行例（Gazebo シミュレーション）

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch bolt_picking_sim dobot_sim.launch.py
```
