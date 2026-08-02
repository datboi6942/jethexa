#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(dirname "$SCRIPT_DIR")"

MODE="${1:-sim}"

case "$MODE" in
    build)
        echo "[run_sim] Building Docker image..."
        (cd "$WS_DIR" && docker compose build)
        ;;
    dev)
        echo "[run_sim] Starting dev shell..."
        (cd "$WS_DIR" && docker compose run --rm dev)
        ;;
    sim)
        echo "[run_sim] Starting headless simulation..."
        (cd "$WS_DIR" && docker compose run --rm sim)
        ;;
    sim-gui)
        echo "[run_sim] Allowing X11 connections..."
        xhost +local:docker
        echo "[run_sim] Starting GUI simulation..."
        (cd "$WS_DIR" && docker compose run --rm sim-gui)
        ;;
    rviz)
        echo "[run_sim] Allowing X11 connections..."
        xhost +local:docker
        echo "[run_sim] Starting headless sim + RViz2..."
        (cd "$WS_DIR" && docker compose run --rm rviz)
        ;;
    shell)
        echo "[run_sim] Starting shell in container..."
        docker run -it --rm \
            -v "$WS_DIR:/ws" \
            -v /tmp/.X11-unix:/tmp/.X11-unix \
            -e DISPLAY="${DISPLAY:-:0}" \
            -e LIBGL_ALWAYS_SOFTWARE=1 \
            --network host \
            jethexa-ros2:humble \
            bash
        ;;
    *)
        echo "Usage: $0 {build|dev|sim|sim-gui|rviz|shell}"
        echo ""
        echo "  build      Build the Docker image"
        echo "  dev        Interactive development shell in Docker"
        echo "  sim        Run headless simulation"
        echo "  sim-gui    Run simulation with Ignition Gazebo GUI"
        echo "  rviz       Run headless sim + RViz2 visualization"
        echo "  shell      Quick shell in container"
        exit 1
        ;;
esac
