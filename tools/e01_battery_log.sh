#!/usr/bin/env bash
# E01：量實車電池續航（充飽到低電自動關機的開機時間）。
#
# 在車上主機（不是容器內）執行，只讀系統狀態，不送任何速度或手臂指令。
# 每 INTERVAL_S 秒寫一行並立刻 sync；斷電後最後一行的時間就是關機時間。
#
#   nohup bash tools/e01_battery_log.sh > /dev/null 2>&1 &
#   # 重新開機後：
#   bash tools/e01_battery_log.sh --summary
#
# 環境變數：LOG（預設 ~/e01_battery.csv）、INTERVAL_S（預設 60）。
set -euo pipefail

LOG="${LOG:-$HOME/e01_battery.csv}"
INTERVAL_S="${INTERVAL_S:-60}"

summary() {
  if [[ ! -s "$LOG" ]]; then
    echo "找不到紀錄或紀錄是空的：$LOG" >&2
    exit 1
  fi
  # 欄位：iso_time,epoch_s,boot_id,uptime_s,load1,power_supply
  awk -F, 'NR > 1 {
      if (!($3 in first)) { first[$3] = $2; order[n++] = $3; start[$3] = $1 }
      last[$3] = $2; stop[$3] = $1; rows[$3]++
    }
    END {
      for (i = 0; i < n; i++) {
        b = order[i]; d = last[b] - first[b]
        printf "boot %s：%s → %s，%d 筆，持續 %.1f min（%.2f h）\n",
               substr(b, 1, 8), start[b], stop[b], rows[b], d / 60, d / 3600
      }
    }' "$LOG"
  echo "注意：誤差最多一個取樣間隔；開機到開始記錄之間的時間要另外加上（看 uptime_s 第一筆）。"
}

if [[ "${1:-}" == "--summary" ]]; then
  summary
  exit 0
fi

# 主機若有電池介面（多數迷你電腦沒有）就一起記，否則記 none。
read_power_supply() {
  local out="" d
  for d in /sys/class/power_supply/*; do
    [[ -e "$d" ]] || continue
    local name cap volt
    name="$(basename "$d")"
    cap="$(cat "$d/capacity" 2>/dev/null || true)"
    volt="$(cat "$d/voltage_now" 2>/dev/null || true)"
    out+="${name}:cap=${cap:-na}:uV=${volt:-na};"
  done
  echo "${out:-none}"
}

boot_id="$(cat /proc/sys/kernel/random/boot_id)"
[[ -s "$LOG" ]] || echo "iso_time,epoch_s,boot_id,uptime_s,load1,power_supply" > "$LOG"
echo "開始記錄到 $LOG，每 ${INTERVAL_S} s 一筆（boot ${boot_id:0:8}）" >&2

while true; do
  printf '%s,%s,%s,%s,%s,%s\n' \
    "$(date -Iseconds)" "$(date +%s)" "$boot_id" \
    "$(cut -d' ' -f1 /proc/uptime)" "$(cut -d' ' -f1 /proc/loadavg)" \
    "$(read_power_supply | tr ',' ' ')" >> "$LOG"
  sync "$LOG"
  sleep "$INTERVAL_S"
done
