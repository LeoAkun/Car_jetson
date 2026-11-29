#!/usr/bin/env bash
set -euo pipefail

# Localhost-only, sensor-input-only LIO replay.  It does not launch Nav2,
# vehicle drivers, ProcessManager, ECU conversion, or any control publisher.

if [[ $# -lt 5 || $# -gt 7 ]]; then
  echo "usage: $0 <name> <rate> <mapping-interval-sec> <max-imu-before-correction> <domain-id> [imu-ready-max-age-ms] [no-improvement-exit=true|false]" >&2
  exit 2
fi

name="$1"
rate="$2"
mapping_interval="$3"
max_imu_before_correction="$4"
domain_id="$5"
imu_ready_max_age_ms="${6:-250.0}"
no_improvement_exit="${7:-true}"
if [[ "$no_improvement_exit" != true && "$no_improvement_exit" != false ]]; then
  echo "no-improvement-exit must be true or false" >&2
  exit 2
fi
if [[ "$imu_ready_max_age_ms" != *.* ]]; then
  imu_ready_max_age_ms="${imu_ready_max_age_ms}.0"
fi
root=/home/akun/workspace/Car_jetson
profile_root="$root/navigation_monitoring/offline_runs/2026-11-26_pipeline_profile"
input_bag="$profile_root/input_second_run_256s"
run_root="$profile_root/runs/$name"
params="$root/slam/src/LIO-SAM/config/params_rslidar.yaml"
output_bag="$run_root/output_bag"

if [[ -e "$run_root" ]]; then
  echo "refusing to overwrite $run_root" >&2
  exit 3
fi
mkdir -p "$run_root/logs" "$run_root/ros_logs"

set +u
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash"
set -u
export ROS_DOMAIN_ID="$domain_id"
export ROS_LOCALHOST_ONLY=1
export LIO_SAM_INSTANCE_ID="offline-profile-$name"
export LIO_SAM_GENERATION=1
export ROS_LOG_DIR="$run_root/ros_logs"

lio_prefix="$(ros2 pkg prefix lio_sam)"
python3 "$profile_root/record_run_manifest.py" "$run_root" "$input_bag" \
  "$lio_prefix" "$rate" "$mapping_interval" "$max_imu_before_correction" \
  "$domain_id" "$imu_ready_max_age_ms" "$no_improvement_exit"
declare -a child_pgids=()
declare -a lio_pids=()

stop_group() {
  local pgid="$1"
  if kill -0 "$pgid" 2>/dev/null; then
    kill -INT -- "-$pgid" 2>/dev/null || true
  fi
}

cleanup() {
  set +e
  for ((i=${#child_pgids[@]}-1; i>=0; i--)); do
    stop_group "${child_pgids[$i]}"
  done
  sleep 2
  for ((i=${#child_pgids[@]}-1; i>=0; i--)); do
    if kill -0 "${child_pgids[$i]}" 2>/dev/null; then
      kill -TERM -- "-${child_pgids[$i]}" 2>/dev/null || true
    fi
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

start_lio() {
  local executable="$1"
  shift
  setsid "$lio_prefix/lib/lio_sam/$executable" \
    --ros-args --params-file "$params" -p use_sim_time:=true \
    -p savePCD:=false "$@" >"$run_root/logs/${executable}.log" 2>&1 &
  local pid="$!"
  child_pgids+=("$pid")
  lio_pids+=("$pid")
}

start_frontend_container() {
  setsid ros2 launch lio_sam frontend_components.launch.py \
    "params_file:=$params" \
    use_sim_time:=true \
    enable_pipeline_timing:=true \
    save_pcd:=false \
    "imu_ready_max_age_ms:=$imu_ready_max_age_ms" \
    "mapping_process_interval:=$mapping_interval" \
    loop_closure_enabled:=false \
    "no_improvement_exit:=$no_improvement_exit" \
    >"$run_root/logs/lio_sam_frontend_container.log" 2>&1 &
  local launch_pid="$!"
  child_pgids+=("$launch_pid")

  local container_pid=""
  for _ in $(seq 1 50); do
    container_pid="$(
      ps -eo pid=,pgid=,args= | awk -v pgid="$launch_pid" \
        '$2 == pgid && /component_container_mt/ {print $1; exit}'
    )"
    if [[ -n "$container_pid" ]]; then
      break
    fi
    sleep 0.1
  done
  if [[ -z "$container_pid" ]]; then
    echo "frontend component container process not found" >&2
    return 1
  fi
  lio_pids+=("$container_pid")
}

start_lio lio_sam_imuPreintegration \
  -p enablePipelineTiming:=true \
  -p "maxConsecutiveImuBeforeCorrection:=$max_imu_before_correction"
start_frontend_container

setsid ros2 run tf2_ros static_transform_publisher \
  --x 0.35 --y 0.0 --z 0.51 \
  --qx 0 --qy 0 --qz 0 --qw 1 \
  --frame-id base_link --child-frame-id rslidar \
  --ros-args -p use_sim_time:=true \
  >"$run_root/logs/static_rslidar_tf.log" 2>&1 &
static_tf_pgid="$!"
child_pgids+=("$static_tf_pgid")

sleep 4
for pid in "${lio_pids[@]}"; do
  kill -0 "$pid"
done
for node in lio_sam_imageProjection lio_sam_featureExtraction lio_sam_mapOptimization lio_sam_imu_preintegration; do
  timeout 15 ros2 param dump "/$node" > "$run_root/${node}_parameters.yaml"
done
ros2 component list > "$run_root/components.txt"

sample_processes() {
  while true; do
    local alive=0
    local now
    now="$(date +%s.%N)"
    for pid in "${lio_pids[@]}"; do
      if [[ -r "/proc/$pid/stat" ]]; then
        alive=1
        local stat status sched
        stat="$(<"/proc/$pid/stat")"
        status="$(awk '/^(voluntary_ctxt_switches|nonvoluntary_ctxt_switches|Threads|VmRSS):/{printf "%s=%s,",$1,$2}' "/proc/$pid/status")"
        sched="$(<"/proc/$pid/schedstat")"
        printf '{"time":%s,"pid":%s,"stat":"%s","status":"%s","schedstat":"%s","loadavg":"%s"}\n' \
          "$now" "$pid" "${stat//\"/}" "${status//\"/}" \
          "${sched//\"/}" "$(< /proc/loadavg)" >>"$run_root/process_samples.jsonl"
      fi
    done
    [[ "$alive" -eq 1 ]] || break
    sleep 1
  done
}
sample_processes &
sampler_pid="$!"

"$profile_root/sample_threads.sh" "$run_root/thread_samples.jsonl" 1 \
  "${lio_pids[@]}" &
thread_sampler_pid="$!"

record_topics=(
  /lio_sam/pipeline_timing
  /lio_sam/mapping/odometry
  /lio_sam/mapping/odometry_incremental
  /lio_sam/mapping/correction_event
  /lio_sam/correction_event
  /lio_sam/epoch_odometry
  /lio_sam/map_odom_correction
  /lio_sam/localization_fault
  /odom
  /odom_incremental
)
setsid ros2 bag record -o "$output_bag" "${record_topics[@]}" \
  >"$run_root/logs/record.log" 2>&1 &
recorder_pgid="$!"
child_pgids+=("$recorder_pgid")
sleep 2

set +e
setsid ros2 bag play "$input_bag" --clock 100 --rate "$rate" \
  --topics /imu /rslidar_Pointcloud2 /vehicle_status /tf_static \
  >"$run_root/logs/play.log" 2>&1 &
player_pgid="$!"
child_pgids+=("$player_pgid")
wait "$player_pgid"
player_rc="$?"
set -e
echo "$player_rc" >"$run_root/player_exit_code.txt"

# Let the worker drain, then flush rosbag cleanly.
sleep 5
stop_group "$recorder_pgid"
sleep 4

for pid in "${lio_pids[@]}"; do
  if ! kill -0 "$pid" 2>/dev/null; then
    echo "LIO process exited early: $pid" >&2
    exit 4
  fi
done

kill "$sampler_pid" 2>/dev/null || true
wait "$sampler_pid" 2>/dev/null || true
kill "$thread_sampler_pid" 2>/dev/null || true
wait "$thread_sampler_pid" 2>/dev/null || true
echo "completed $name mode=components rate=$rate mapping_interval=$mapping_interval max_imu=$max_imu_before_correction imu_ready_max_age_ms=$imu_ready_max_age_ms no_improvement_exit=$no_improvement_exit"
