#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 3 ]]; then
  echo "usage: $0 <output-jsonl> <interval-sec> <pid>..." >&2
  exit 2
fi

output="$1"
interval="$2"
shift 2
pids=("$@")

while true; do
  now="$(date +%s.%N)"
  alive=0
  for pid in "${pids[@]}"; do
    [[ -d "/proc/$pid/task" ]] || continue
    alive=1
    for task_root in /proc/"$pid"/task/[0-9]*; do
      [[ -r "$task_root/stat" && -r "$task_root/schedstat" ]] || continue
      tid="${task_root##*/}"
      stat="$(<"$task_root/stat")"
      schedstat="$(<"$task_root/schedstat")"
      printf '{"time":%s,"pid":%s,"tid":%s,"stat":"%s","schedstat":"%s"}\n' \
        "$now" "$pid" "$tid" "${stat//\"/}" "${schedstat//\"/}" >>"$output"
    done
  done
  [[ "$alive" -eq 1 ]] || break
  sleep "$interval"
done
