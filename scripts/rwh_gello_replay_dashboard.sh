#!/usr/bin/env bash
set -u

ROBOT_IP="${ROBOT_IP:-172.29.0.2}"
USE_RVIZ="${USE_RVIZ:-true}"
REPLAY_MODE="${REPLAY_MODE:-joint}"
REPLAY_SOURCE="${REPLAY_SOURCE:-action}"
DATASET_REPO_ID="${DATASET_REPO_ID:-minje/gello_panda_test}"
DATASET_ROOT="${DATASET_ROOT:-/workspace/lerobot_MJ/datasets/RealTest1}"
DATASET_EPISODE="${DATASET_EPISODE:-0}"
DATASET_FPS="${DATASET_FPS:-}"
PLAY_SOUNDS="${PLAY_SOUNDS:-false}"
AUTO_ERROR_RECOVERY="${AUTO_ERROR_RECOVERY:-true}"
ERROR_RECOVERY_TIMEOUT_S="${ERROR_RECOVERY_TIMEOUT_S:-8}"
MAX_GRIPPER_WIDTH_M="${MAX_GRIPPER_WIDTH_M:-0.08}"
MAX_START_JOINT_DELTA="${MAX_START_JOINT_DELTA:-0.8}"
CURRENT_JOINT_TIMEOUT_S="${CURRENT_JOINT_TIMEOUT_S:-10.0}"
START_DELAY_S="${START_DELAY_S:-1.0}"
HOLD_FIRST_FRAME_S="${HOLD_FIRST_FRAME_S:-6.0}"
WAIT_START_REACHED="${WAIT_START_REACHED:-true}"
START_REACHED_TOL="${START_REACHED_TOL:-0.08}"
START_REACHED_TIMEOUT_S="${START_REACHED_TIMEOUT_S:-45.0}"
START_APPROACH_VELOCITY_RAD_S="${START_APPROACH_VELOCITY_RAD_S:-0.08}"
GELLO_JOINT_STATES_TOPIC="${GELLO_JOINT_STATES_TOPIC:-/gello/joint_states}"
CARTESIAN_POSE_TOPIC="${CARTESIAN_POSE_TOPIC:-/cartesian_impedance/pose_desired}"
CURRENT_JOINT_STATES_TOPIC="${CURRENT_JOINT_STATES_TOPIC:-/joint_states}"
GRIPPER_TARGET_TOPIC="${GRIPPER_TARGET_TOPIC:-/gripper/gripper_client/target_gripper_width_percent}"
REFRESH_SEC="${REFRESH_SEC:-1}"
LOG_ROOT="${LOG_ROOT:-/tmp/rwh_gello_replay_logs/$(date +%Y%m%d_%H%M%S)}"

mkdir -p "${LOG_ROOT}"

if [[ "${REPLAY_MODE}" != "joint" && "${REPLAY_MODE}" != "quat" ]]; then
  printf "REPLAY_MODE must be joint or quat, got: %s\n" "${REPLAY_MODE}" >&2
  exit 2
fi
if [[ "${REPLAY_SOURCE}" != "action" && "${REPLAY_SOURCE}" != "state" ]]; then
  printf "REPLAY_SOURCE must be action or state, got: %s\n" "${REPLAY_SOURCE}" >&2
  exit 2
fi

REPLAY_FPS_ARG=""
if [[ -n "${DATASET_FPS}" ]]; then
  REPLAY_FPS_ARG="--dataset.fps=${DATASET_FPS}"
fi

declare -a NAMES=(
  "Panda arm/state"
  "Gripper manager"
  "Dataset replay"
  "GELLO joint controller"
)

declare -a KEYS=(
  "panda"
  "gripper"
  "replay"
  "controller_spawner"
)

declare -a LOGS=(
  "${LOG_ROOT}/1_panda_arm_state.log"
  "${LOG_ROOT}/2_gripper_manager.log"
  "${LOG_ROOT}/3_dataset_replay.log"
  "${LOG_ROOT}/4_gello_joint_controller.log"
)

declare -a READY_REGEX=(
  "Successfully connected to robot|Configured and activated|joint_state_broadcaster"
  "Gripper client initialized"
  "Publishing replay actions|Replay complete"
  "Configured and activated|Loaded rwh_gello_joint_impedance_controller"
)

declare -a CMDS=(
  "cd /workspace/panda_ros2_ws && source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 launch franka_bringup rwh_franka.launch.py robot_ip:=${ROBOT_IP} use_rviz:=${USE_RVIZ} spawn_gello_controller:=false"
  "cd /gello/ros2 && source /opt/ros/humble/setup.bash && source install/setup.bash && ros2 launch franka_gripper_manager rwh_franka_gripper_client.launch.py"
  "source /opt/ros/humble/setup.bash && source /workspace/panda_ros2_ws/install/setup.bash && source /gello/ros2/install/setup.bash && python3 /workspace/lerobot_MJ/scripts/replay_gello_panda.py --dataset.repo_id=${DATASET_REPO_ID} --dataset.root=${DATASET_ROOT} --dataset.episode=${DATASET_EPISODE} ${REPLAY_FPS_ARG} --robot.type=gello_panda --robot.id=rwh_panda --play_sounds=${PLAY_SOUNDS} --replay-mode=${REPLAY_MODE} --replay-source=${REPLAY_SOURCE} --gello-joint-states-topic=${GELLO_JOINT_STATES_TOPIC} --cartesian-pose-topic=${CARTESIAN_POSE_TOPIC} --current-joint-states-topic=${CURRENT_JOINT_STATES_TOPIC} --gripper-target-topic=${GRIPPER_TARGET_TOPIC} --max-gripper-width-m=${MAX_GRIPPER_WIDTH_M} --max-start-joint-delta=${MAX_START_JOINT_DELTA} --current-joint-timeout-s=${CURRENT_JOINT_TIMEOUT_S} --start-delay-s=${START_DELAY_S} --hold-first-frame-s=${HOLD_FIRST_FRAME_S} --wait-start-reached=${WAIT_START_REACHED} --start-reached-tol=${START_REACHED_TOL} --start-reached-timeout-s=${START_REACHED_TIMEOUT_S} --start-approach-velocity-rad-s=${START_APPROACH_VELOCITY_RAD_S}"
  "source /opt/ros/humble/setup.bash && source /workspace/panda_ros2_ws/install/setup.bash && until timeout 2s ros2 topic echo --once ${GELLO_JOINT_STATES_TOPIC} sensor_msgs/msg/JointState >/dev/null 2>&1; do printf '[%s] Waiting for first replay joint message on %s\n' \"\$(date --iso-8601=seconds)\" '${GELLO_JOINT_STATES_TOPIC}'; sleep 0.2; done; ros2 run controller_manager spawner rwh_gello_joint_impedance_controller"
)

declare -a PIDS=()
declare -a PGIDS=()
declare -a STARTED_AT=()
declare -a EXIT_CODES=()
STOPPING=0
PANDA_RECOVERY_ATTEMPTED=0

ERROR_REGEX="\\[ERROR\\]|\\[FATAL\\]|Traceback|RuntimeError|failed|Failed|refused|not found|No such|Could not|Unrecoverable|ModuleNotFoundError|KeyboardInterrupt"
BENIGN_ERROR_REGEX="Error recovery service started|error=''|ExternalShutdownException"
PANDA_REFLEX_REGEX="Robot is in command error state|current mode \\(\"Reflex\"\\)|motion aborted by reflex|cartesian_reflex"

cleanup() {
  if [[ "${STOPPING}" == "1" ]]; then
    return
  fi
  STOPPING=1
  trap - INT TERM EXIT
  printf "\nStopping replay launch processes...\n"
  for pgid in "${PGIDS[@]:-}"; do
    if [[ -n "${pgid}" ]]; then
      kill -INT "-${pgid}" 2>/dev/null || true
    fi
  done
  sleep 3
  for pgid in "${PGIDS[@]:-}"; do
    if [[ -n "${pgid}" ]]; then
      kill -TERM "-${pgid}" 2>/dev/null || true
    fi
  done
  sleep 1
  pkill -TERM -f "rwh_franka.launch.py|franka_control2_node|controller_manager/spawner|franka_gripper_client|franka_gripper_node|replay_gello_panda.py|rviz2" 2>/dev/null || true
  sleep 1
  pkill -KILL -f "rwh_franka.launch.py|franka_control2_node|controller_manager/spawner|franka_gripper_client|franka_gripper_node|replay_gello_panda.py|rviz2" 2>/dev/null || true
  printf "Logs kept in: %s\n" "${LOG_ROOT}"
}

handle_signal() {
  cleanup
  exit 130
}

trap handle_signal INT TERM
trap cleanup EXIT

preflight_cleanup() {
  printf "[%s] Cleaning stale GELLO/replay publishers\n" "$(date --iso-8601=seconds)" > "${LOG_ROOT}/0_preflight.log"
  pkill -TERM -f "franka_gello_state_publisher|gello_publisher|rwh_gello_realtime_dashboard.sh|replay_gello_panda.py" >> "${LOG_ROOT}/0_preflight.log" 2>&1 || true
  sleep 1
  pkill -KILL -f "franka_gello_state_publisher|gello_publisher|rwh_gello_realtime_dashboard.sh|replay_gello_panda.py" >> "${LOG_ROOT}/0_preflight.log" 2>&1 || true
}

start_component() {
  local idx="$1"
  local log="${LOGS[$idx]}"
  {
    printf "[$(date --iso-8601=seconds)] Starting %s\n" "${NAMES[$idx]}"
    printf "Command: %s\n\n" "${CMDS[$idx]}"
  } > "${log}"
  setsid stdbuf -oL -eL bash -lc "${CMDS[$idx]}" >> "${log}" 2>&1 &
  PIDS[$idx]="$!"
  PGIDS[$idx]="${PIDS[$idx]}"
  STARTED_AT[$idx]="$(date +%s)"
  EXIT_CODES[$idx]=""
}

stop_component() {
  local idx="$1"
  local pgid="${PGIDS[$idx]:-}"
  if [[ -n "${pgid}" ]]; then
    kill -INT "-${pgid}" 2>/dev/null || true
    sleep 2
    kill -TERM "-${pgid}" 2>/dev/null || true
    sleep 1
    kill -KILL "-${pgid}" 2>/dev/null || true
  fi
}

call_error_recovery() {
  local log="${LOG_ROOT}/0_error_recovery.log"
  printf "[$(date --iso-8601=seconds)] Calling Franka automatic error recovery\n" >> "${log}"
  timeout "${ERROR_RECOVERY_TIMEOUT_S}"s bash -lc '
    set +u
    source /opt/ros/humble/setup.bash
    source /workspace/panda_ros2_ws/install/setup.bash
    for _ in $(seq 1 20); do
      if ros2 service list 2>/dev/null | grep -qx "/panda_error_recovery_service_server/error_recovery"; then
        ros2 service call /panda_error_recovery_service_server/error_recovery franka_msgs/srv/ErrorRecovery "{}"
        exit $?
      fi
      sleep 0.5
    done
    printf "Error recovery service did not appear.\n" >&2
    exit 1
  ' >> "${log}" 2>&1
  local rc="$?"
  if [[ "${rc}" != "0" ]]; then
    printf "[$(date --iso-8601=seconds)] Error recovery command exited rc=%s; restarting arm launch anyway.\n" "${rc}" >> "${log}"
  fi
  return "${rc}"
}

recover_panda_if_reflex() {
  if [[ "${AUTO_ERROR_RECOVERY}" != "true" || "${PANDA_RECOVERY_ATTEMPTED}" == "1" ]]; then
    return
  fi

  local panda_idx=0
  local panda_log="${LOGS[$panda_idx]}"
  for _ in $(seq 1 8); do
    if grep -Eq "${PANDA_REFLEX_REGEX}" "${panda_log}" 2>/dev/null; then
      PANDA_RECOVERY_ATTEMPTED=1
      printf "[$(date --iso-8601=seconds)] Panda reflex/error detected; running recovery and restarting arm launch.\n" >> "${LOG_ROOT}/0_error_recovery.log"
      call_error_recovery || true
      stop_component "${panda_idx}"
      start_component "${panda_idx}"
      sleep 3
      return
    fi
    sleep 0.5
  done
}

has_error() {
  local log="$1"
  grep -Ei "${ERROR_REGEX}" "${log}" 2>/dev/null | grep -Eiv "${BENIGN_ERROR_REGEX}" >/dev/null 2>&1
}

last_error() {
  local log="$1"
  grep -Ein "${ERROR_REGEX}" "${log}" 2>/dev/null | grep -Eiv "${BENIGN_ERROR_REGEX}" | tail -3 || true
}

last_lines() {
  local log="$1"
  tail -3 "${log}" 2>/dev/null || true
}

status_for() {
  local idx="$1"
  local pid="${PIDS[$idx]:-}"
  local log="${LOGS[$idx]}"
  if has_error "${log}"; then
    printf "x ERROR"
  elif [[ -z "${pid}" ]]; then
    printf "NOT STARTED"
  elif kill -0 "${pid}" 2>/dev/null; then
    if grep -Eq "${READY_REGEX[$idx]}" "${log}" 2>/dev/null; then
      printf "READY"
    else
      printf "STARTING"
    fi
  else
    local rc="${EXIT_CODES[$idx]:-}"
    if [[ -z "${rc}" ]]; then
      wait "${pid}" 2>/dev/null
      rc="$?"
      EXIT_CODES[$idx]="${rc}"
    fi
    if [[ "${rc}" == "0" && "${KEYS[$idx]}" == "controller_spawner" ]]; then
      printf "READY"
    elif [[ "${rc}" == "0" ]]; then
      printf "EXITED"
    else
      printf "x EXITED rc=%s" "${rc}"
    fi
  fi
}

print_dashboard() {
  clear 2>/dev/null || true
  printf "RWH GELLO dataset replay\n\n"
  printf "mode=%s  source=%s  dataset=%s  episode=%s\n" "${REPLAY_MODE}" "${REPLAY_SOURCE}" "${DATASET_ROOT}" "${DATASET_EPISODE}"
  printf "robot_ip=%s  rviz=%s  wait_start=%s tol=%srad timeout=%ss approach_vel=%srad/s  max_start_delta=%srad  auto_recovery=%s recovery_timeout=%ss\n\n" "${ROBOT_IP}" "${USE_RVIZ}" "${WAIT_START_REACHED}" "${START_REACHED_TOL}" "${START_REACHED_TIMEOUT_S}" "${START_APPROACH_VELOCITY_RAD_S}" "${MAX_START_JOINT_DELTA}" "${AUTO_ERROR_RECOVERY}" "${ERROR_RECOVERY_TIMEOUT_S}"

  for idx in "${!NAMES[@]}"; do
    local status
    status="$(status_for "${idx}")"
    printf "[%s] %s\n" "${status}" "${NAMES[$idx]}"
    if [[ "${status}" == x* ]]; then
      last_error "${LOGS[$idx]}" | sed 's/^/  /'
    elif [[ "${KEYS[$idx]}" == "replay" && "${status}" == "STARTING" ]]; then
      last_lines "${LOGS[$idx]}" | sed 's/^/  /'
    fi
  done

  printf "\nCtrl+C to stop\n"
  printf "Logs: %s\n" "${LOG_ROOT}"
}

preflight_cleanup

for idx in "${!NAMES[@]}"; do
  start_component "${idx}"
  if [[ "${KEYS[$idx]}" == "panda" ]]; then
    sleep 2
    recover_panda_if_reflex
  else
    sleep 0.5
  fi
done

while true; do
  print_dashboard
  sleep "${REFRESH_SEC}"
done
