#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
SERVICE_NAME="boltpic_humble"

export HOST_UID="${HOST_UID:-$(id -u)}"
export HOST_GID="${HOST_GID:-$(id -g)}"

usage() {
    cat <<'EOF'
使い方: ./docker/run.sh [--no-gpu] <コマンド> [引数...]

コマンド:
  build             ROS 2 Humble 用 Docker イメージをビルドする
  up                ホスト GUI 共有を有効にしてコンテナを起動する
  shell             起動中コンテナへ対話シェルで接続する（複数ターミナル対応）
  build-ws          コンテナ内で colcon build --symlink-install を実行する
  test              コンテナ内で colcon test と結果確認を実行する
  exec <cmd...>     コンテナ内で任意のコマンドを実行する
  down [--clean]    コンテナを停止する（--clean でビルド用ボリュームも削除）

オプション:
  --no-gpu          NVIDIA ランタイムを使用せず起動する（または DOCKER_USE_NVIDIA=0）
EOF
}

USE_NVIDIA="${DOCKER_USE_NVIDIA:-auto}"
while [[ $# -gt 0 ]]; do
    case "$1" in
        --no-gpu)
            USE_NVIDIA="0"
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            break
            ;;
    esac
done

if [[ $# -lt 1 ]]; then
    usage
    exit 1
fi

COMMAND="$1"
shift

detect_compose_files() {
    local files=(-f "${WORKSPACE_DIR}/docker-compose.yml")
    if [[ "${USE_NVIDIA}" == "0" ]]; then
        printf '%s\n' "${files[@]}"
        return
    fi

    if [[ "${USE_NVIDIA}" == "1" ]] || (
        command -v nvidia-smi >/dev/null 2>&1 \
        && docker info --format '{{json .Runtimes}}' 2>/dev/null | grep -q '"nvidia"'
    ); then
        files+=(-f "${WORKSPACE_DIR}/docker/compose.nvidia.yml")
    fi
    printf '%s\n' "${files[@]}"
}

configure_x11() {
    if [[ -z "${DISPLAY:-}" ]]; then
        # ホスト側で DISPLAY 未設定の場合、XWayland/X11 ソケットから既定値を推定
        if [[ -S /tmp/.X11-unix/X0 ]]; then
            export DISPLAY=":0"
        elif [[ -S /tmp/.X11-unix/X1 ]]; then
            export DISPLAY=":1"
        else
            echo "[warn] DISPLAY が未設定で /tmp/.X11-unix にソケットが見つかりません。GUI は利用できない可能性があります。" >&2
            return
        fi
    fi

    if command -v xhost >/dev/null 2>&1; then
        xhost +local:docker >/dev/null 2>&1 || \
            echo "[warn] xhost +local:docker に失敗しました（DISPLAY=${DISPLAY}）。ホスト端末で手動実行が必要な場合があります。" >&2
    else
        echo "[warn] xhost コマンドが見つかりません。GUI 表示に失敗する場合は x11-xserver-utils を導入してください。" >&2
    fi
}

mapfile -t COMPOSE_ARGS < <(detect_compose_files)

docker_compose() {
    docker compose "${COMPOSE_ARGS[@]}" "$@"
}

docker_exec() {
    local exec_flags=()
    if [[ ! -t 0 || ! -t 1 ]]; then
        exec_flags+=(-T)
    fi
    docker_compose exec "${exec_flags[@]}" "${SERVICE_NAME}" "$@"
}

ensure_running() {
    if ! docker_compose ps --status running --services 2>/dev/null | grep -qx "${SERVICE_NAME}"; then
        echo "[info] コンテナが未起動のため起動します..."
        configure_x11
        docker_compose up -d
    fi
}

case "${COMMAND}" in
    build)
        docker_compose build "$@"
        ;;
    up)
        configure_x11
        docker_compose up -d "$@"
        echo "[info] コンテナ '${SERVICE_NAME}' を起動しました (DISPLAY=${DISPLAY:-unset})。"
        echo "[info] 接続: ./docker/run.sh shell"
        ;;
    shell)
        ensure_running
        docker_exec bash "$@"
        ;;
    build-ws)
        ensure_running
        docker_exec bash -lc \
            'source /opt/ros/humble/setup.bash && colcon build --symlink-install "$@"' -- "$@"
        ;;
    test)
        ensure_running
        docker_exec bash -lc \
            'source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && colcon test --packages-select bolt_picking_sim bolt_picking_vision bolt_picking_control --python-testing pytest && colcon test-result --verbose'
        ;;
    exec)
        if [[ $# -lt 1 ]]; then
            echo "[error] exec には実行するコマンドを指定してください。" >&2
            exit 1
        fi
        ensure_running
        docker_exec "$@"
        ;;
    down)
        if [[ "${1:-}" == "--clean" ]]; then
            docker_compose down -v
        else
            docker_compose down "$@"
        fi
        ;;
    *)
        echo "[error] 不明なコマンドです: ${COMMAND}" >&2
        usage
        exit 1
        ;;
esac
