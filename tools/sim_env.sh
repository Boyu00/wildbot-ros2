#!/usr/bin/env bash
# E05／E06：用官方 ros:jazzy 容器跑課程 sensor_test，讓 Windows 上的 Unity 連得到。
# 組上的 ros2/docker/Dockerfile（E03）完成前的環境測試用。
#
# 用法（Git Bash）：
#   tools/sim_env.sh up                       建立或重啟容器，開啟 9090–9093 轉送
#   tools/sim_env.sh run camera_capture.py    在容器內執行 sensor_test 的程式（可接參數）
#   tools/sim_env.sh down                     刪除容器
#
# 測試順序：先在 Unity 按 Play，等約 5 秒車子落定，再執行 run。
# 若伺服器先開好，Unity 一按 Play 就取樣，車子還沒落定：實測相機拍到高處俯瞰畫面，
# LiDAR 180 條射線全部沒打到物體。
#
# sensor_test 只聽容器內的 127.0.0.1，Docker 的 -p 連不到，所以用 socat 把
# 容器對外位址的同一個埠轉到 127.0.0.1。埠只對本機（Windows 127.0.0.1）開放。
set -euo pipefail

export MSYS_NO_PATHCONV=1   # 避免 Git Bash 改寫容器內的路徑
name=wildbot-sim
here="$(cd "$(dirname "$0")" && pwd)"
sensor_test="${SENSOR_TEST_DIR:-$here/../../sensor_test}"

case "${1:-}" in
  up)
    if [ ! -f "$sensor_test/camera_capture.py" ]; then
      echo "找不到課程的 sensor_test：$sensor_test（用 SENSOR_TEST_DIR 指定）" >&2
      exit 1
    fi
    host_dir="$(cd "$sensor_test" && { pwd -W 2>/dev/null || pwd; })"
    if docker container inspect "$name" >/dev/null 2>&1; then
      docker restart -t 1 "$name" >/dev/null   # 重啟會清掉舊的 socat
    else
      docker run -d --init --name "$name" \
        -p 127.0.0.1:9090-9093:9090-9093 \
        -v "$host_dir:/sensor_test" \
        ros:jazzy sleep infinity >/dev/null
    fi
    docker exec "$name" bash -c \
      'command -v socat >/dev/null || { apt-get update -qq && apt-get install -y -qq socat >/dev/null; }'
    for port in 9090 9091 9092 9093; do
      docker exec -d "$name" bash -c \
        "exec socat TCP-LISTEN:$port,bind=\$(hostname -i),fork,reuseaddr TCP:127.0.0.1:$port"
    done
    docker exec "$name" bash -c 'echo "容器就緒，ROS_DISTRO=$ROS_DISTRO"'
    ;;
  run)
    shift
    tty=()
    [ -t 0 ] && tty=(-t)
    exec docker exec -i "${tty[@]}" -w /sensor_test -e PYTHONUNBUFFERED=1 "$name" python3 "$@"
    ;;
  down)
    docker rm -f "$name"
    ;;
  *)
    echo "用法：$0 up | run <sensor_test 腳本> [參數] | down" >&2
    exit 2
    ;;
esac
