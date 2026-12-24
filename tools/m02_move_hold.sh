#!/bin/bash
# M02（2026-12-17）實車手臂「到不了就停在當前位置」流程，組員 A／組員 B 的做法。
# 送目標 → 監看三軸角度直到停住（見下）→ 三軸都送「當前角度」當新目標。
# 舵機停在離目標 1.3–2.3° 的地方時會一直出力發熱；改成當前位置後就不再出力。
# 夾罐：gripper 給 168（比罐子更緊），夾爪被罐子擋住後自動維持在擋住的角度。
#
# 用法（在車上主機跑；要有 compose-kros_car-1 容器與容器內 /tmp/m02 的 repo 副本）：
#   tools/m02_move_hold.sh <arm_1_deg> <arm_2_deg> <gripper_deg>
# 例：夾      tools/m02_move_hold.sh 145.92 82.80 168
#     抬起    tools/m02_move_hold.sh 139.48 82.80 <夾住後的夾爪角度>
#     放下    tools/m02_move_hold.sh 146.64 82.80 <夾住後的夾爪角度>
#     張開    tools/m02_move_hold.sh 146.64 82.80 230
set -u
[ $# -eq 3 ] || { sed -n 2,12p "$0"; exit 2; }
T(){ timeout 30 docker exec compose-kros_car-1 bash -c "source /opt/ros/jazzy/setup.bash; cd /tmp/m02 && python3 tools/real_arm_teach.py $*" 2>&1; }
echo "$(date +%T) 前 $(T state | tail -1)"
T --duration 1.5 goto "$1" "$2" "$3" | grep 到達 | sed "s/^/送 $1\/$2\/$3：/"
# 「停住」＝三軸前後兩次讀值都差 ≤ 0.24°（1 tick，讀值會在相鄰兩格跳），連續 3 次（組員 A 決定）
prev=""; s=""; still=0
for _ in $(seq 1 20); do
  s=$(T state | tail -1)
  cur=$(grep -oP 'arm_1_joint=\K[0-9.]+°、arm_2_joint=[0-9.]+°、gripper_joint=[0-9.]+' <<<"$s" | tr -d '°' | sed 's/、arm_2_joint=/ /; s/、gripper_joint=/ /')
  echo "$(date +%T) $s"
  if [ -n "$cur" ] && [ -n "$prev" ] && awk -v a="$cur" -v b="$prev" 'BEGIN{split(a,x," ");split(b,y," ");for(i=1;i<=3;i++){d=x[i]-y[i];if(d<0)d=-d;if(d>0.245)exit 1}}'; then
    still=$((still+1))
  else
    still=0
  fi
  [ $still -ge 3 ] && break
  prev=$cur
done
[ $still -ge 3 ] || echo "警告：讀了 20 次三軸仍沒有停住（連續 3 次 ≤ 0.24°），手臂可能還在動；照樣送當前位置，可能定在半路"
a1=$(grep -oP 'arm_1_joint=\K[0-9.]+' <<<"$s"); a2=$(grep -oP 'arm_2_joint=\K[0-9.]+' <<<"$s"); g=$(grep -oP 'gripper_joint=\K[0-9.]+' <<<"$s")
[ -n "$a1" ] && [ -n "$a2" ] && [ -n "$g" ] || { echo "讀不到角度，沒有送維持指令"; exit 1; }
T --duration 0.5 goto "$a1" "$a2" "$g" | grep 到達 | sed "s/^/維持 $a1\/$a2\/$g：/"
docker logs --since 30s compose-kros_car-1 2>&1 | grep -iE "overheat|stall" | tail -2
