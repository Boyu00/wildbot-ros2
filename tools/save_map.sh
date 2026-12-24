#!/usr/bin/env bash
# S02／N01／N03：mapping.launch.py 探索完後，存 map（pgm、yaml）與 slam_toolbox posegraph（決策 D02）。
#
# 在已 source ROS 2 的終端機（容器內）執行，mapping.launch.py 要還在跑：
#   tools/save_map.sh task1_panda
#   tools/save_map.sh task2_3_bridge_door
#   tools/save_map.sh <名稱> --no-nav   # 只有 depth_obstacles 沒開時用
# 產出：ros2/wildbot_team_ros/maps/<名稱>.pgm、.yaml、.posegraph、.data
# 預設另存 <名稱>_nav.pgm、.yaml（建圖要開 depth_obstacles:=true）：雷射地圖加上深度記住的低矮障礙，只供路徑規劃（D17）；
# _nav 存完後跑 tools/filter_isolated_obstacles.py 去掉孤立的單格深度障礙，原圖另存 <名稱>_nav_raw.pgm、.yaml；
# 定位仍用 <名稱>.yaml。
# 存完後自動跑 tools/find_landmarks.py（S19）：產出 <名稱>_landmarks.yaml（起點、橋兩端、門前點）與 <名稱>_landmarks.png（標記圖）。
# 沒認到的項目只印警告，不影響已存的地圖。建圖預設會存影格（record_keyframes）：KEYFRAME_DIR 沒設就用目前目錄 keyframes/ 下最新的資料夾
# （才認得到門前點，home 取影格資料夾的 home.json）；沒有影格資料夾時起點用 HOME_POSE（預設 "0 0 0"：slam_toolbox 的 map 原點就是起步位姿，要從起點建圖並在起點存下；否則自己改）。
set -euo pipefail

if [ $# -lt 1 ] || [ $# -gt 2 ] || [[ ! "$1" =~ ^[a-z0-9_]+$ ]] || [ "${2:---no-nav}" != "--no-nav" ]; then
  echo "用法：$0 <名稱> [--no-nav]（名稱用小寫英數與底線，例如 task2_3_bridge_door）" >&2
  exit 2
fi
command -v ros2 >/dev/null || { echo "找不到 ros2：先 source /opt/ros/jazzy/setup.bash" >&2; exit 1; }

here="$(cd "$(dirname "$0")" && pwd)"
maps_dir="$(cd "$here/../ros2/wildbot_team_ros/maps" && pwd)"
out="$maps_dir/$1"

# 先移除同名的舊 _nav：這次沒存出新的時，舊圖不能和新的雷射地圖混在一起。
rm -f "${out}_nav.pgm" "${out}_nav.yaml" "${out}_nav_raw.pgm" "${out}_nav_raw.yaml"

ros2 run nav2_map_server map_saver_cli -f "$out" --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=20.0

# slam_toolbox 在它自己的行程裡寫檔，所以要給它看得到的絕對路徑（同一個容器內）。
result="$(ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$out'}")"
echo "$result"
if ! grep -q "result=0" <<<"$result"; then
  echo "posegraph 存檔失敗（slam_toolbox 回傳非 0）" >&2
  exit 1
fi

# 不靠 topic 清單判斷要不要存：探索還沒完成時清單可能漏掉，會默默少存一張。
if [ "${2:-}" = "--no-nav" ]; then
  echo "--no-nav：不存 ${1}_nav" >&2
elif ! ros2 run nav2_map_server map_saver_cli -t /team/nav_map -f "${out}_nav" \
    --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=20.0; then
  echo "規劃用地圖存檔失敗：/team/nav_map 沒有資料（depth_obstacles 沒開、depth_memory_node 沒跑，或還沒" \
       "處理到任何深度影格；檢查 depth_image_topic、深度來源與 TF）。雷射地圖與 posegraph 已存。" >&2
  exit 1
fi

# 深度記憶只增不減：_nav 上離雷射障礙超過 0.10 m 的單格深度障礙當雜訊去掉（N01，原圖另存 _nav_raw）。
if [ "${2:-}" != "--no-nav" ]; then
  python3 "$here/filter_isolated_obstacles.py" --map "$out.yaml" --nav-map "${out}_nav.yaml" \
    || echo "警告：孤立障礙濾除失敗，_nav 維持原樣（深度記憶的單格雜訊可能還在）" >&2
fi

ls -l "$out".* $(ls "${out}"_nav.* 2>/dev/null)

if [ "${2:-}" != "--no-nav" ]; then
  kf_dir="${KEYFRAME_DIR:-$(ls -dt keyframes/*/ 2>/dev/null | head -n 1)}"
  kf_args=()
  if [ -n "$kf_dir" ] && [ -d "$kf_dir" ]; then
    kf_args=(--keyframes "$kf_dir")
  else
    echo "沒找到影格資料夾（keyframes/ 或 KEYFRAME_DIR）：門前點認不到，起點用 HOME_POSE" >&2
  fi
  # shellcheck disable=SC2086
  python3 "$here/find_landmarks.py" --map "$out.yaml" --nav-map "${out}_nav.yaml" ${kf_args[@]+"${kf_args[@]}"} \
    --home ${HOME_POSE:-0 0 0} --out "${out}_landmarks.yaml" --overlay "${out}_landmarks.png" \
    || echo "警告：有地標沒認到（見上面「缺項」）；地圖與 posegraph 已存，缺的地標要人工補。" >&2
fi
