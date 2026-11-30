#!/usr/bin/env bash
# Isolated runtime launcher for the three-person tracking experiment.
set -o pipefail
export LC_NUMERIC=C
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
SOFTWARE_DIR="$(cd "${PROJECT_DIR}/.." && pwd)/software"
PX4_DIR="${SOFTWARE_DIR}/PX4-Autopilot"
ROS2_WS="${SOFTWARE_DIR}/ros2_ws"
WORLD_NAME="${TRACKING_WORLD:-tracking_3_people_reentry_test}"
MODEL_NAME="${TRACKING_MODEL:-custom_x500_gimbal_down}"
LABEL_SOURCE="${TRACKING_LABEL_SOURCE:-hsv}"
STOP_SIM_TIME="${TRACKING_STOP_SIM_TIME:-236.0}"
WORLD_FILE="${PROJECT_DIR}/simulation/worlds/${WORLD_NAME}.sdf"
BRIDGE_CONFIG="${PROJECT_DIR}/config/sim/ros_gz_bridge.yaml"
CLOCK_BRIDGE_CONFIG="${PROJECT_DIR}/config/sim/clock_bridge.yaml"
PX4_BIN="${PX4_DIR}/build/px4_sitl_default/bin/px4"
MODEL_DIR="${PROJECT_DIR}/simulation/models"
PX4_MODELS="${PX4_DIR}/Tools/simulation/gz/models"
PX4_WORLDS="${PX4_DIR}/Tools/simulation/gz/worlds"
PX4_PLUGINS="${PX4_DIR}/build/px4_sitl_default/src/modules/simulation/gz_plugins"

case "${LABEL_SOURCE}" in
    hsv|segmentation|both) ;;
    *) echo "Unsupported TRACKING_LABEL_SOURCE: ${LABEL_SOURCE}" >&2; exit 2 ;;
esac
# Opt-in B7 follow mode (default off = unchanged behavior). shadow: the arbiter only
# publishes a would-be setpoint; on: altitude_control follows it (see plans/evidence/b7/design.md).
FOLLOW_MODE="${TRACKING_FOLLOW:-off}"
case "${FOLLOW_MODE}" in
    off|shadow|on) ;;
    *) echo "Unsupported TRACKING_FOLLOW: ${FOLLOW_MODE} (expected off|shadow|on)" >&2; exit 2 ;;
esac
if [[ "${FOLLOW_MODE}" != off ]]; then
    [[ "${TRACKING_GIMBAL_TRACKING:-true}" == true ]] \
        || { echo "TRACKING_FOLLOW=${FOLLOW_MODE} requires TRACKING_GIMBAL_TRACKING=true" >&2; exit 2; }
    [[ "${TRACKING_LATERAL:-false}" != true ]] \
        || { echo "TRACKING_FOLLOW=${FOLLOW_MODE} is mutually exclusive with TRACKING_LATERAL=true" >&2; exit 2; }
    export TRACKING_GIMBAL_TRACKING=true
fi
FAULT_INJECT="${TRACKING_FAULT_INJECT:-none}"
case "${FAULT_INJECT}" in
    none|off|"") FAULT_INJECT="none" ;;
    F1|F2|F3|F4) ;;
    *) echo "Unsupported TRACKING_FAULT_INJECT: ${FAULT_INJECT} (expected none|F1|F2|F3|F4)" >&2; exit 2 ;;
esac
if [[ "${FAULT_INJECT}" != "none" && "${FOLLOW_MODE}" != "on" ]]; then
    echo "TRACKING_FAULT_INJECT=${FAULT_INJECT} requires TRACKING_FOLLOW=on" >&2
    exit 2
fi
RC_DRILL="${TRACKING_RC_OVERRIDE_DRILL:-false}"
if [[ "${RC_DRILL}" == true ]]; then
    [[ "${FOLLOW_MODE}" == on && "${FAULT_INJECT}" == none ]] \
        || { echo "TRACKING_RC_OVERRIDE_DRILL=true requires TRACKING_FOLLOW=on and no TRACKING_FAULT_INJECT" >&2; exit 2; }
elif [[ "${RC_DRILL}" != false ]]; then
    echo "TRACKING_RC_OVERRIDE_DRILL must be true or false" >&2; exit 2
fi
FAULT_MIN_DISPLACEMENT_M="${TRACKING_FAULT_MIN_DISPLACEMENT_M:-2.05}"
FAULT_MIN_SIM_TIME="${TRACKING_FAULT_MIN_SIM_TIME:-0.0}"
FAULT_RTL_CLEARANCE_M="${TRACKING_FAULT_RTL_CLEARANCE_M:-3.0}"
[[ -d "${MODEL_DIR}/${MODEL_NAME}" ]] || { echo "Missing model directory: ${MODEL_DIR}/${MODEL_NAME}" >&2; exit 2; }

for required in /opt/ros/jazzy/setup.bash "${ROS2_WS}/install/setup.bash" "${PROJECT_DIR}/install/setup.bash"; do
    [[ -f "${required}" ]] || { echo "Missing ${required}" >&2; exit 2; }
done
[[ -x "${PX4_BIN}" ]] || { echo "Missing PX4 SITL: ${PX4_BIN}" >&2; exit 2; }
source /opt/ros/jazzy/setup.bash
source "${ROS2_WS}/install/setup.bash"
source "${PROJECT_DIR}/install/setup.bash"
source "${PROJECT_DIR}/config/sim/gazebo_rendering.sh"
export GZ_SIM_RESOURCE_PATH="${MODEL_DIR}:${PX4_MODELS}:${PX4_WORLDS}:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="${PX4_PLUGINS}:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}"
export SDF_PATH="${MODEL_DIR}:${PX4_MODELS}:${SDF_PATH:-}"
unset PX4_SIM_MODEL
export PX4_SYS_AUTOSTART=4001 PX4_GZ_STANDALONE=1
export PX4_GZ_WORLD="${WORLD_NAME}" PX4_GZ_MODEL_NAME=custom_x500_gimbal_down
# Enforce stock PX4 failsafes (B0/A7): strip any inherited PX4_PARAM_* overrides.
while IFS= read -r n; do unset "$n"; done < <(compgen -e | grep '^PX4_PARAM_' || true)

# B7c: follow runs execute the installed uav_follow, so a stale install silently runs old code.
if [[ "${FOLLOW_MODE}" != off ]]; then
    for f in "${PROJECT_DIR}"/src/uav_follow/uav_follow/*.py; do
        inst="$(ls "${PROJECT_DIR}"/install/uav_follow/lib/python3*/site-packages/uav_follow/"$(basename "${f}")" 2>/dev/null | head -1)"
        if [[ -z "${inst}" ]] || ! cmp -s "${f}" "${inst}"; then
            echo "ERROR: installed uav_follow differs from src ($(basename "${f}")); run: colcon build --packages-select uav_follow" >&2
            exit 3
        fi
    done
fi

RUN_ID="tracking_3_people_$(date -u +%Y%m%dT%H%M%SZ)"
OUT="${PROJECT_DIR}/evaluation/results/runs/${RUN_ID}"
mkdir -p "${OUT}"
SNAPSHOTS_PLUGIN=""
if [[ "${TRACKING_T2D:-false}" == true ]]; then
    export T2D_OUT="${OUT}"
    SNAPSHOTS_PLUGIN="${TRACKING_T2D_PLUGIN:-}"
elif [[ "${FOLLOW_MODE}" != off ]]; then
    if [[ -n "${TRACKING_SNAPSHOTS_PLUGIN:-}" ]]; then
        [[ -f "${TRACKING_SNAPSHOTS_PLUGIN}" ]] \
            || { echo "Missing TRACKING_SNAPSHOTS_PLUGIN: ${TRACKING_SNAPSHOTS_PLUGIN}" >&2; exit 2; }
        SNAPSHOTS_PLUGIN="${TRACKING_SNAPSHOTS_PLUGIN}"
    elif [[ -n "${TRACKING_T2D_PLUGIN:-}" && -f "${TRACKING_T2D_PLUGIN}" ]]; then
        SNAPSHOTS_PLUGIN="${TRACKING_T2D_PLUGIN}"
    else
        for candidate in \
            "${PROJECT_DIR}/build/t2d_plugin/libt2d_snapshots.so" \
            "${PROJECT_DIR}/evaluation/t2d_plugin/libt2d_snapshots.so" \
            "/tmp/libt2d_snapshots.so"; do
            if [[ -f "${candidate}" ]]; then
                SNAPSHOTS_PLUGIN="${candidate}"
                break
            fi
        done
        if [[ -z "${SNAPSHOTS_PLUGIN}" && -f "${PROJECT_DIR}/evaluation/t2d_plugin/snapshots.cc" ]]; then
            mkdir -p "${PROJECT_DIR}/build/t2d_plugin"
            if g++ -std=c++17 -shared -fPIC -O2 "${PROJECT_DIR}/evaluation/t2d_plugin/snapshots.cc" \
                -o "${PROJECT_DIR}/build/t2d_plugin/libt2d_snapshots.so" \
                $(pkg-config --cflags --libs gz-sim8 gz-plugin2 2>/dev/null); then
                SNAPSHOTS_PLUGIN="${PROJECT_DIR}/build/t2d_plugin/libt2d_snapshots.so"
            fi
        fi
    fi
    if [[ -n "${SNAPSHOTS_PLUGIN}" ]]; then
        export SNAPSHOTS_OUT="${OUT}"
        default_max_s="$(awk -v s="${STOP_SIM_TIME}" 'BEGIN { printf "%.1f", s + 60.0 }')"
        export T2D_CONTINUOUS_MAX_S="${T2D_CONTINUOUS_MAX_S:-${default_max_s}}"
        echo "Snapshots plugin enabled: ${SNAPSHOTS_PLUGIN} (max_s=${T2D_CONTINUOUS_MAX_S})"
    else
        echo "ERROR: snapshots plugin .so not found and could not be built; world_snapshots.jsonl is required for TRACKING_FOLLOW=${FOLLOW_MODE}." >&2
        exit 2
    fi
fi
PERCEPTION_SOURCE_DIR="${TRACKING_PERCEPTION_SOURCE_DIR:-${PROJECT_DIR}/src/uav_perception}"
cp "${PERCEPTION_SOURCE_DIR}/uav_perception/target_identity.py" "${OUT}/target_identity_snapshot.py"
PIDS=()
CONTROL_PID=""
CONTROL_NODE="altitude_control"
OBSERVER_STATUS=0
LANDED=false

start() {
    local name="$1"; shift
    setsid "$@" >"${OUT}/${name}.log" 2>&1 &
    local pid=$!
    PIDS+=("${pid}")
    printf '%s\n' "${pid}" >"${OUT}/${name}.pid"
    echo "Started ${name}; log: ${OUT}/${name}.log"
    if [[ "${TRACKING_T2D:-false}" == true ]]; then
        python3 -c 'import json,sys,time; print(json.dumps(dict(event="launch_"+sys.argv[1],wall_ns=time.time_ns(),sim=None)))' "${name}" >>"${OUT}/startup_events.jsonl"
    fi
}
local_position_sample() {
    timeout 4 ros2 topic echo --once --qos-durability volatile \
        /fmu/out/vehicle_local_position_v1 2>/dev/null || true
}
local_z() {
    local message
    message="$(local_position_sample)"
    awk '/^[[:space:]]*z:/{print $2; exit}' <<<"${message}"
}
epoch_microseconds() {
    date +%s%6N
}
source_timestamp_is_fresh_after_land() {
    local timestamp="$1" requested_at="$2" now="$3"
    [[ "${timestamp}" =~ ^[0-9]+$ && "${requested_at}" =~ ^[0-9]+$ ]] || return 1
    [[ "${now}" =~ ^[0-9]+$ ]] || return 1
    awk -v timestamp="${timestamp}" -v requested="${requested_at}" -v now="${now}" \
        'BEGIN { if (timestamp > requested && timestamp <= now + 250000 && now - timestamp <= 1500000) exit 0; exit 1 }'
}
cleanup() {
    local status=$?
    local land_command_status=not_run
    local is_landed=unknown
    local arm_state=unknown
    local z=unknown
    local land_timestamp=unknown
    local status_timestamp=unknown
    local position_timestamp=unknown
    local telemetry_checked_at_us=unknown
    local land_request_epoch_us=unknown
    local land_echo_pid status_echo_pid position_echo_pid
    local land_message_file="${OUT}/cleanup_land_detected.yaml"
    local status_message_file="${OUT}/cleanup_vehicle_status.yaml"
    local position_message_file="${OUT}/cleanup_local_position.yaml"
    local follow_land_confirmed=false
    local follow_land_cmd_sent=false
    local refuse_kill_controller=false
    local control_alive=false
    trap - EXIT INT TERM
    if [[ -n "${CONTROL_PID}" ]] && kill -0 "${CONTROL_PID}" 2>/dev/null; then
        control_alive=true
    fi
    # A startup failure may leave physics paused; resume before requesting land.
    if [[ -f "${OUT}/startup_pause.log" ]] \
        && ! grep -q 'data: true' "${OUT}/startup_resume.log" 2>/dev/null; then
        gz service -s "/world/${WORLD_NAME}/control" --reqtype gz.msgs.WorldControl \
            --reptype gz.msgs.Boolean --timeout 5000 --req 'pause: false' \
            >"${OUT}/cleanup_resume.log" 2>&1 || true
    fi
    if [[ -f "${OUT}/px4.pid" ]]; then
        local px4_pid
        px4_pid="$(cat "${OUT}/px4.pid" 2>/dev/null || true)"
        if [[ -n "${px4_pid}" ]] && kill -0 "${px4_pid}" 2>/dev/null; then
            if [[ "${FOLLOW_MODE}" == on && "${control_alive}" == true ]]; then
                # Land in place first: stopping altitude_control while displaced would
                # trigger Offboard-loss RTL through the scene (design.md section 8).
                echo "Follow mode: disabling arbiter, then landing in place before stopping the controller..."
                local arbiter_pid=""
                if [[ -f "${OUT}/motion_arbiter.pid" ]]; then
                    arbiter_pid="$(cat "${OUT}/motion_arbiter.pid" 2>/dev/null || true)"
                fi
                if [[ -n "${arbiter_pid}" ]] && kill -0 "${arbiter_pid}" 2>/dev/null; then
                    if ! timeout 5 ros2 service call /motion_arbiter/enable std_srvs/srv/SetBool '{data: false}' \
                        >"${OUT}/arbiter_disable.log" 2>&1 \
                        || ! grep -q 'success=True' "${OUT}/arbiter_disable.log"; then
                        echo "ERROR: motion_arbiter disable failed during follow cleanup; see ${OUT}/arbiter_disable.log" >&2
                        [[ "${status}" -ne 0 ]] || status=1
                    fi
                else
                    echo "Follow mode cleanup: motion_arbiter is not running (skipping disable)."
                fi
                sleep 2
                local follow_param_ok=false
                local follow_land_request_epoch_us
                follow_land_request_epoch_us="$(epoch_microseconds)"
                if timeout 8 ros2 param set "/altitude_control" target_altitude_m 0.0 \
                    >"${OUT}/follow_landing_request.log" 2>&1 \
                    && grep -q 'Set parameter successful' "${OUT}/follow_landing_request.log"; then
                    follow_param_ok=true
                else
                    echo "ERROR: Failed to set target_altitude_m=0.0 on altitude_control during follow cleanup; see ${OUT}/follow_landing_request.log" >&2
                    [[ "${status}" -ne 0 ]] || status=1
                fi
                local follow_land_file="${OUT}/cleanup_follow_land_detected.yaml"
                local follow_pos_file="${OUT}/cleanup_follow_local_position.yaml"
                local last_x="" last_y="" follow_landed="unknown" follow_z="unknown"
                local follow_checked_at_us="unknown" follow_land_ts="unknown" follow_pos_ts="unknown"
                local near_ground_streak=0
                local max_wait_iters=25
                [[ "${follow_param_ok}" == true ]] || max_wait_iters=1
                for _ in $(seq 1 "${max_wait_iters}"); do
                    timeout 4 ros2 topic echo --once --qos-durability volatile \
                        /fmu/out/vehicle_land_detected >"${follow_land_file}" 2>/dev/null &
                    land_echo_pid=$!
                    local_position_sample >"${follow_pos_file}" 2>/dev/null &
                    position_echo_pid=$!
                    wait "${land_echo_pid}" 2>/dev/null || true
                    wait "${position_echo_pid}" 2>/dev/null || true
                    telemetry="$(cat "${follow_land_file}" 2>/dev/null || true)"
                    position_msg="$(cat "${follow_pos_file}" 2>/dev/null || true)"
                    follow_landed="$(awk '/^[[:space:]]*landed:/{print $2; exit}' <<<"${telemetry}")"
                    follow_land_ts="$(awk '/^[[:space:]]*timestamp:/{print $2; exit}' <<<"${telemetry}")"
                    follow_pos_ts="$(awk '/^[[:space:]]*timestamp:/{print $2; exit}' <<<"${position_msg}")"
                    last_x="$(awk '/^[[:space:]]*x:/{print $2; exit}' <<<"${position_msg}")"
                    last_y="$(awk '/^[[:space:]]*y:/{print $2; exit}' <<<"${position_msg}")"
                    follow_z="$(awk '/^[[:space:]]*z:/{print $2; exit}' <<<"${position_msg}")"
                    follow_checked_at_us="$(epoch_microseconds)"
                    if [[ "${follow_param_ok}" == true \
                        && "${follow_z}" =~ ^[-+]?([0-9]+([.][0-9]*)?|[.][0-9]+)([eE][-+]?[0-9]+)?$ ]] \
                        && awk -v z="${follow_z}" 'BEGIN{if ((z<0?-z:z)<0.35) exit 0; exit 1}' \
                        && source_timestamp_is_fresh_after_land "${follow_pos_ts}" "${follow_land_request_epoch_us}" "${follow_checked_at_us}"; then
                        if [[ "${follow_landed}" == "true" ]] \
                            && source_timestamp_is_fresh_after_land "${follow_land_ts}" "${follow_land_request_epoch_us}" "${follow_checked_at_us}"; then
                            follow_land_confirmed=true
                            echo "Follow-mode in-place touchdown confirmed (landed=true, NED z=${follow_z} m)."
                            break
                        fi
                        near_ground_streak=$((near_ground_streak + 1))
                        if [[ ${near_ground_streak} -ge 2 ]]; then
                            echo "Follow-mode near-ground hold confirmed (NED z=${follow_z} m); commanding PX4 Land before stopping controller..."
                            timeout 8 "${PX4_DIR}/build/px4_sitl_default/bin/px4-commander" land >"${OUT}/land_command.log" 2>&1
                            land_command_status=$?
                            land_request_epoch_us="$(epoch_microseconds)"
                            follow_land_cmd_sent=true
                            if [[ "${land_command_status}" -eq 0 ]]; then
                                follow_land_confirmed=true
                                break
                            fi
                        fi
                    else
                        near_ground_streak=0
                    fi
                    [[ "${follow_param_ok}" == true ]] && sleep 2
                done
                if [[ "${follow_land_confirmed}" != true ]]; then
                    local displaced_from_home=true
                    if [[ "${last_x}" =~ ^[-+]?([0-9]+([.][0-9]*)?|[.][0-9]+)([eE][-+]?[0-9]+)?$ \
                        && "${last_y}" =~ ^[-+]?([0-9]+([.][0-9]*)?|[.][0-9]+)([eE][-+]?[0-9]+)?$ ]]; then
                        if awk -v x="${last_x}" -v y="${last_y}" 'BEGIN{if (sqrt(x*x + y*y) < 0.5) exit 0; exit 1}'; then
                            displaced_from_home=false
                        fi
                    fi
                    if [[ "${displaced_from_home}" == true ]]; then
                        refuse_kill_controller=true
                        land_command_status=aborted_unlanded_displaced
                        is_landed="${follow_landed}"
                        z="${follow_z}"
                        echo "ERROR: Follow-mode cleanup failed: UAV did not confirm touchdown (landed=${follow_landed:-unknown}, z=${follow_z:-unknown}) while displaced from home (x=${last_x:-unknown}, y=${last_y:-unknown}); refusing to kill altitude_control to prevent Offboard-loss RTL." >&2
                    else
                        echo "WARNING: Follow-mode touchdown not confirmed near home (landed=${follow_landed:-unknown}, z=${follow_z:-unknown}); continuing with PX4 Land." >&2
                    fi
                    [[ "${status}" -ne 0 ]] || status=1
                fi
            fi
            if [[ "${refuse_kill_controller}" != true ]]; then
                if [[ "${control_alive}" == true ]]; then
                    echo "Stopping this run's altitude setpoint publisher before PX4 Land..."
                    kill -INT -- "-${CONTROL_PID}" 2>/dev/null || true
                    sleep 1
                    if kill -0 -- "-${CONTROL_PID}" 2>/dev/null; then
                        kill -TERM -- "-${CONTROL_PID}" 2>/dev/null || true
                        sleep 0.5
                    fi
                    if kill -0 -- "-${CONTROL_PID}" 2>/dev/null; then
                        kill -KILL -- "-${CONTROL_PID}" 2>/dev/null || true
                    fi
                    CONTROL_PID=""
                fi
                if [[ "${FAULT_INJECT}" == "F4" && "${control_alive}" == false && -f "${OUT}/fault_injection.json" ]]; then
                    echo "Fault F4 killed altitude_control; verifying RTL touchdown and motor disarm..."
                    land_command_status=rtl_auto_land
                    land_request_epoch_us="$(epoch_microseconds)"
                elif [[ "${follow_land_cmd_sent}" != true ]]; then
                    echo "Commanding PX4 Land..."
                    timeout 8 "${PX4_DIR}/build/px4_sitl_default/bin/px4-commander" land >"${OUT}/land_command.log" 2>&1
                    land_command_status=$?
                    echo "PX4 Land command exit status: ${land_command_status}."
                    land_request_epoch_us="$(epoch_microseconds)"
                fi
                echo "Waiting for telemetry to confirm landed state and motor disarm..."
                for _ in $(seq 1 25); do
                    timeout 4 ros2 topic echo --once --qos-durability volatile \
                        /fmu/out/vehicle_land_detected >"${land_message_file}" 2>/dev/null &
                    land_echo_pid=$!
                    timeout 4 ros2 topic echo --once --qos-durability volatile \
                        /fmu/out/vehicle_status_v1 >"${status_message_file}" 2>/dev/null &
                    status_echo_pid=$!
                    local_position_sample >"${position_message_file}" 2>/dev/null &
                    position_echo_pid=$!
                    wait "${land_echo_pid}" 2>/dev/null || true
                    wait "${status_echo_pid}" 2>/dev/null || true
                    wait "${position_echo_pid}" 2>/dev/null || true
                    telemetry="$(cat "${land_message_file}" 2>/dev/null || true)"
                    status_msg="$(cat "${status_message_file}" 2>/dev/null || true)"
                    position_msg="$(cat "${position_message_file}" 2>/dev/null || true)"
                    is_landed="$(awk '/^[[:space:]]*landed:/{print $2; exit}' <<<"${telemetry}")"
                    arm_state="$(awk '/^[[:space:]]*arming_state:/{print $2; exit}' <<<"${status_msg}")"
                    land_timestamp="$(awk '/^[[:space:]]*timestamp:/{print $2; exit}' <<<"${telemetry}")"
                    status_timestamp="$(awk '/^[[:space:]]*timestamp:/{print $2; exit}' <<<"${status_msg}")"
                    position_timestamp="$(awk '/^[[:space:]]*timestamp:/{print $2; exit}' <<<"${position_msg}")"
                    z="$(awk '/^[[:space:]]*z:/{print $2; exit}' <<<"${position_msg}")"
                    telemetry_checked_at_us="$(epoch_microseconds)"
                    if [[ ( "${land_command_status}" == "0" || "${land_command_status}" == "rtl_auto_land" ) \
                        && "${is_landed}" == "true" && "${arm_state}" == "1" \
                        && "${z}" =~ ^[-+]?([0-9]+([.][0-9]*)?|[.][0-9]+)([eE][-+]?[0-9]+)?$ ]] \
                        && awk -v z="${z}" 'BEGIN{if ((z<0?-z:z)<0.25) exit 0; exit 1}' \
                        && source_timestamp_is_fresh_after_land "${land_timestamp}" "${land_request_epoch_us}" "${telemetry_checked_at_us}" \
                        && source_timestamp_is_fresh_after_land "${status_timestamp}" "${land_request_epoch_us}" "${telemetry_checked_at_us}" \
                        && source_timestamp_is_fresh_after_land "${position_timestamp}" "${land_request_epoch_us}" "${telemetry_checked_at_us}"; then
                        LANDED=true
                        echo "Landing and motor disarm confirmed by telemetry (landed=true, arming_state=1, NED z=${z} m)."
                        break
                    fi
                    sleep 2
                done
                if [[ "${LANDED}" != true ]]; then
                    echo "WARNING: Land command and touchdown/disarm telemetry were not all confirmed (command_exit=${land_command_status}, landed=${is_landed:-unknown}, arm=${arm_state:-unknown}, last z=${z:-unknown})." >&2
                    [[ "${status}" -ne 0 ]] || status=1
                fi
            fi
        else
            echo "WARNING: this run's PX4 process is no longer alive; landing cannot be confirmed." >&2
            land_command_status=px4_not_running
            [[ "${status}" -ne 0 ]] || status=1
        fi
    elif [[ "${control_alive}" == true ]]; then
        echo "Requesting best-effort descent to 0 m; PX4 landing telemetry is unavailable."
        timeout 8 ros2 param set "/${CONTROL_NODE}" target_altitude_m 0.0 >"${OUT}/landing_request.log" 2>&1 || true
        for _ in $(seq 1 18); do
            z="$(local_z || true)"
            if [[ -n "${z}" ]] && awk -v z="${z}" 'BEGIN{if ((z<0?-z:z)<0.16) exit 0; exit 1}'; then
                echo "Near-ground altitude observed (local NED z=${z} m); not sufficient to confirm PX4 landing."; break
            fi
            sleep 2
        done
        echo "WARNING: no live PX4 process was available to verify touchdown and disarm." >&2
        [[ "${status}" -ne 0 ]] || status=1
    fi
    # Stop perception while /clock and ROS-Gazebo transport are still alive.
    # This lets rclpy finish its current callback before the bridge/simulator exit.
    if [[ -f "${OUT}/perception.pid" ]]; then
        local perception_pid
        perception_pid="$(cat "${OUT}/perception.pid")"
        if kill -0 "${perception_pid}" 2>/dev/null; then
            kill -INT -- "-${perception_pid}" 2>/dev/null || true
            sleep 1
        fi
    fi
    if [[ "${refuse_kill_controller}" == true && -f "${OUT}/px4.pid" ]]; then
        local stop_px4_pid
        stop_px4_pid="$(cat "${OUT}/px4.pid" 2>/dev/null || true)"
        if [[ -n "${stop_px4_pid}" ]] && kill -0 "${stop_px4_pid}" 2>/dev/null; then
            kill -TERM -- "-${stop_px4_pid}" 2>/dev/null || true
            sleep 1
            kill -0 "${stop_px4_pid}" 2>/dev/null && kill -KILL -- "-${stop_px4_pid}" 2>/dev/null || true
        fi
    fi
    local pid
    for pid in "${PIDS[@]}"; do
        [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null && kill -TERM -- "-${pid}" 2>/dev/null || true
    done
    sleep 2
    for pid in "${PIDS[@]}"; do
        [[ -n "${pid}" ]] && kill -0 "${pid}" 2>/dev/null && kill -KILL -- "-${pid}" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    if [[ "${status}" -eq 0 && "${LANDED}" != true ]]; then status=1; fi
    printf 'landed=%s\nland_command_exit=%s\nland_request_epoch_us=%s\ntelemetry_checked_at_us=%s\ntelemetry_landed=%s\narming_state=%s\nlocal_z_m=%s\nland_timestamp_us=%s\nstatus_timestamp_us=%s\nposition_timestamp_us=%s\nobserver_exit=%s\nfollow_landed=%s\nrefuse_kill_controller=%s\nexit_status=%s\n' \
        "${LANDED}" "${land_command_status}" "${land_request_epoch_us}" "${telemetry_checked_at_us}" "${is_landed}" "${arm_state}" "${z}" \
        "${land_timestamp}" "${status_timestamp}" "${position_timestamp}" "${OBSERVER_STATUS}" "${follow_land_confirmed}" "${refuse_kill_controller}" "${status}" \
        >"${OUT}/cleanup_status.txt"
    echo "Stopped this test's Gazebo/PX4/ROS processes. Artifacts: ${OUT}"
    exit "${status}"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

commit="$(git -C "${PROJECT_DIR}" rev-parse --short HEAD 2>/dev/null || echo unknown)"
actor_label_map_json="$("${SOFTWARE_DIR}/venvs/yolo26/bin/python" -c "import json, sys; sys.path.insert(0, '${PROJECT_DIR}/src/uav_perception'); sys.path.insert(0, '${PROJECT_DIR}/evaluation'); from observe_botsort_sim import ACTOR_LABEL_MAP; print(json.dumps({str(k): v for k, v in ACTOR_LABEL_MAP.items()}))")"
cat >"${OUT}/run_manifest.json" <<EOF
{
  "experiment": "Production YOLO26 + BoT-SORT + ORB GMC + ONNX ReID runtime test",
  "run_id": "${RUN_ID}", "project_commit": "${commit}",
  "world": "${WORLD_FILE}", "tracking_model": "${MODEL_NAME}", "label_source": "${LABEL_SOURCE}",
  "actor_label_map": ${actor_label_map_json},
  "bridge_config": "${OUT}/ros_gz_bridge.yaml",
  "clock_bridge_config": "${OUT}/clock_bridge.yaml",
  "command": "./simulation/run_tracking_3_people_test.sh",
  "px4_failsafes": "stock: private runtime without 4001_gz_x500.post, PX4_PARAM_* stripped, GCS heartbeat; see px4_failsafe_params.txt",
  "tracking_follow": "${FOLLOW_MODE}",
  "fault_inject": "${FAULT_INJECT}",
  "snapshots_plugin": "${SNAPSHOTS_PLUGIN}",
  "stop_sim_time_s": ${STOP_SIM_TIME},
  "uav_spawn_enu_m": [0, -2, 0.24], "target_altitude_m": 3.0,
  "fixed_gimbal_yaw_pitch_rad": [-1.5708, 0.82],
  "test_intervals_world_sim_s": {"static_camera": [50,62], "gimbal_yaw": [62,66], "crossing": [66,82], "occlusion_crossing": [82,102], "repeated_crossing_with_vertical_translation": [102,162], "short_exit_reentry": [162,188], "long_exit_reentry": [188,236]}
}
EOF
echo "Artifact directory: ${OUT}"
sed "s|/world/gimbal_test/clock|/world/${WORLD_NAME}/clock|" \
    "${CLOCK_BRIDGE_CONFIG}" >"${OUT}/clock_bridge.yaml"
cp "${BRIDGE_CONFIG}" "${OUT}/ros_gz_bridge.yaml"
if [[ "${LABEL_SOURCE}" != "hsv" ]]; then
    cat >>"${OUT}/ros_gz_bridge.yaml" <<'EOF'

# Opt-in B6 Segmentation Label Topic (Gazebo Harmonic -> ROS 2)
- ros_topic_name: "/custom_x500/camera/segmentation/labels_map"
  gz_topic_name: "/custom_x500/camera/segmentation/labels_map"
  ros_type_name: "sensor_msgs/msg/Image"
  gz_type_name: "gz.msgs.Image"
  direction: GZ_TO_ROS
EOF
fi
BRIDGE_CONFIG="${OUT}/ros_gz_bridge.yaml"

if [[ "${MODEL_NAME}" != "custom_x500_gimbal_down" || "${LABEL_SOURCE}" != "hsv" ]]; then
    "${SOFTWARE_DIR}/venvs/yolo26/bin/python" - "${WORLD_FILE}" "${OUT}/configured_world.sdf" "${MODEL_NAME}" "${LABEL_SOURCE}" "${PROJECT_DIR}" <<'PYWORLD'
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

world_in, world_out, model_name, label_source, project_dir = sys.argv[1:6]
sys.path.insert(0, str(Path(project_dir) / "src/uav_perception"))
sys.path.insert(0, str(Path(project_dir) / "evaluation"))
from observe_botsort_sim import ACTOR_TO_LABEL

tree = ET.parse(world_in)
world_el = tree.getroot().find("world")
for inc in world_el.findall("include"):
    uri_el = inc.find("uri")
    name_el = inc.find("name")
    if uri_el is not None and (
        uri_el.text == "model://custom_x500_gimbal_down"
        or (name_el is not None and name_el.text == "custom_x500_gimbal_down")
    ):
        uri_el.text = f"model://{model_name}"

if label_source != "hsv":
    for actor_el in world_el.findall("actor"):
        actor_name = actor_el.get("name", "")
        if actor_name not in ACTOR_TO_LABEL:
            continue
        has_label = any(
            p.get("name") == "gz::sim::systems::Label" or "label-system" in (p.get("filename") or "")
            for p in actor_el.findall("plugin")
        )
        if not has_label:
            plug = ET.SubElement(
                actor_el,
                "plugin",
                filename="gz-sim-label-system",
                name="gz::sim::systems::Label",
            )
            lbl = ET.SubElement(plug, "label")
            lbl.text = str(ACTOR_TO_LABEL[actor_name])

tree.write(world_out, encoding="unicode")
PYWORLD
    WORLD_FILE="${OUT}/configured_world.sdf"
fi

start agent MicroXRCEAgent udp4 -p 8888
sleep 1
if [[ "${TRACKING_T2D:-false}" == true ]]; then
    start startup_monitor python3 "${PROJECT_DIR}/evaluation/t2d_startup_monitor.py"
fi
if [[ -n "${SNAPSHOTS_PLUGIN}" ]] && [[ "${TRACKING_T2D:-false}" == true || "${FOLLOW_MODE}" != off ]]; then
    python3 - "${WORLD_FILE}" "${OUT}/instrumented_world.sdf" "${SNAPSHOTS_PLUGIN}" <<'PYXML'
import sys
import xml.etree.ElementTree as ET
tree=ET.parse(sys.argv[1])
world_el=tree.getroot().find("world")
if not any(p.get("name") == "Snapshots" for p in world_el.findall("plugin")):
    ET.SubElement(world_el,"plugin",filename=sys.argv[3],name="Snapshots")
tree.write(sys.argv[2],encoding="unicode")
PYXML
    WORLD_FILE="${OUT}/instrumented_world.sdf"
fi
gazebo_args=(sim -r -s "${WORLD_FILE}")
[[ -n "${TRACKING_GZ_SEED:-}" ]] && gazebo_args+=(--seed "${TRACKING_GZ_SEED}")
start gazebo gz "${gazebo_args[@]}"
ready=false
for _ in $(seq 1 35); do
    pid="$(cat "${OUT}/gazebo.pid")"
    if ! kill -0 "${pid}" 2>/dev/null; then echo "Gazebo exited; see ${OUT}/gazebo.log" >&2; exit 3; fi
    if gz topic -l 2>/dev/null | grep -q "^/world/${WORLD_NAME}/clock$"; then ready=true; break; fi
    sleep 1
done
[[ "${ready}" == true ]] || { echo "Gazebo world clock not found." >&2; exit 4; }
POSE_TOPIC="/world/${WORLD_NAME}/pose/info"
[[ "${TRACKING_GZ_GUI:-false}" == true ]] && start gazebo_gui gz sim -g   # opt-in viewer; does not affect the headless server
if gz topic -l 2>/dev/null | grep -q "^${POSE_TOPIC}$"; then
    start actor_pose_trace gz topic -e -t "${POSE_TOPIC}"
fi
start clock_bridge ros2 run ros_gz_bridge parameter_bridge \
    --ros-args -r __node:=clock_bridge -p "config_file:=${OUT}/clock_bridge.yaml"
start bridge env FASTRTPS_DEFAULT_PROFILES_FILE="${FASTDDS_DEFAULT_PROFILES_FILE:-${FASTRTPS_DEFAULT_PROFILES_FILE:-${PROJECT_DIR}/src/uav_perception/config/fastdds_images.xml}}" \
    ros2 run ros_gz_bridge parameter_bridge --ros-args -p "config_file:=${BRIDGE_CONFIG}"
ready=false
for _ in $(seq 1 30); do
    topics_now="$(ros2 topic list 2>/dev/null || true)"
    if grep -q '^/clock$' <<<"${topics_now}" \
       && grep -q '^/custom_x500/camera/image_raw$' <<<"${topics_now}" \
       && { [[ "${LABEL_SOURCE}" == "hsv" ]] || grep -q '^/custom_x500/camera/segmentation/labels_map$' <<<"${topics_now}"; }; then
        ready=true; break
    fi
    sleep 1
done
[[ "${ready}" == true ]] || { echo "ROS clock/camera topics were not bridged." >&2; exit 4; }
PX4_RUNTIME="${OUT}/px4_runtime"
mkdir -p "${PX4_RUNTIME}"
cp -RL "${PX4_DIR}/build/px4_sitl_default/etc" "${PX4_RUNTIME}/etc" \
    || { echo "Failed to copy PX4 etc into ${PX4_RUNTIME}" >&2; exit 10; }
rm -f "${PX4_RUNTIME}/etc/init.d-posix/airframes/4001_gz_x500.post"
if [[ -e "${PX4_RUNTIME}/etc/init.d-posix/airframes/4001_gz_x500.post" ]]; then
    echo "Refusing to run PX4 with local failsafe overrides: ${PX4_RUNTIME}/etc/init.d-posix/airframes/4001_gz_x500.post" >&2
    exit 10
fi
start px4 bash -c "cd '${PX4_RUNTIME}' && exec '${PX4_BIN}' -d -w '${PX4_RUNTIME}'"
start gcs_heartbeat python3 "${PROJECT_DIR}/simulation/gcs_heartbeat.py"
PX4_PID="$(cat "${OUT}/px4.pid")"
ready=false
for _ in $(seq 1 45); do
    if ! kill -0 "${PX4_PID}" 2>/dev/null; then echo "PX4 exited; see ${OUT}/px4.log" >&2; exit 5; fi
    if ros2 topic list 2>/dev/null | grep -q '^/fmu/out/vehicle_local_position_v1$'; then ready=true; break; fi
    sleep 1
done
[[ "${ready}" == true ]] || { echo "PX4 local-position topic was not found." >&2; exit 6; }

PX4_TOOLS="${PX4_DIR}/build/px4_sitl_default/bin"
gcs_ready=false
listener_out=""
for _ in $(seq 1 15); do
    listener_out="$(cd "${PX4_RUNTIME}" && timeout 4 "${PX4_TOOLS}/px4-listener" vehicle_status -n 1 2>&1 || true)"
    if grep -qE '^[[:space:]]*gcs_connection_lost:[[:space:]]*False[[:space:]]*$' <<<"${listener_out}"; then
        gcs_ready=true
        break
    fi
    sleep 1
done
printf '%s\n' "${listener_out}" >"${OUT}/px4_failsafe_params.txt"
if [[ "${gcs_ready}" != true ]]; then
    echo "PX4 did not report gcs_connection_lost: False within 15 checks; see ${OUT}/px4_failsafe_params.txt" >&2
    exit 10
fi
for param_spec in "NAV_DLL_ACT:2" "COM_RCL_EXCEPT:0"; do
    param_name="${param_spec%%:*}"
    expected_val="${param_spec##*:}"
    param_rc=0
    param_out="$(cd "${PX4_RUNTIME}" && timeout 4 "${PX4_TOOLS}/px4-param" show "${param_name}" 2>&1)" || param_rc=$?
    printf '\n%s\n' "${param_out}" >>"${OUT}/px4_failsafe_params.txt"
    if [[ ${param_rc} -ne 0 ]] || ! awk -v name="${param_name}" -v expected="${expected_val}" '
        { sub(/[[:space:]]+$/, "") }
        index($0, name) > 0 && length($0) >= length(": " expected) && substr($0, length($0) - length(": " expected) + 1) == ": " expected { found = 1 }
        END { exit(found ? 0 : 1) }
    ' <<<"${param_out}"; then
        echo "PX4 ${param_name} did not have stock value ${expected_val}: ${param_out}" >&2
        exit 10
    fi
done

if [[ "${RC_DRILL}" == true ]]; then
    # Drill only: allow stick override in Offboard (bit 1). Not part of the stock-failsafe default.
    rc_out="$(cd "${PX4_RUNTIME}" && timeout 4 "${PX4_TOOLS}/px4-param" set COM_RC_OVERRIDE 3 2>&1; timeout 4 "${PX4_TOOLS}/px4-param" show COM_RC_OVERRIDE 2>&1)"
    printf '\n%s\n' "${rc_out}" >>"${OUT}/px4_failsafe_params.txt"
    grep -qE 'COM_RC_OVERRIDE.*: 3' <<<"${rc_out}" || { echo "Could not set COM_RC_OVERRIDE=3: ${rc_out}" >&2; exit 10; }
fi
timeout 8 ros2 topic pub --once /custom_x500/gimbal/yaw_cmd std_msgs/msg/Float64 '{data: -1.5708}' >"${OUT}/gimbal_yaw.log" 2>&1 || true
timeout 8 ros2 topic pub --once /custom_x500/gimbal/pitch_cmd std_msgs/msg/Float64 '{data: 0.82}' >"${OUT}/gimbal_pitch.log" 2>&1 || true
alt_ctrl_args=(--ros-args -p target_altitude_m:=3.0)
if [[ "${TRACKING_T2D:-false}" == true || "${FOLLOW_MODE}" != off ]]; then
    alt_ctrl_args+=(-p hold_reference_x_m:=0.0 -p hold_reference_y_m:=0.0 -p hold_reference_yaw_rad:=1.6733)
fi
[[ "${FOLLOW_MODE}" == on ]] && alt_ctrl_args+=(-p enable_follow_input:=true -p follow_max_speed_mps:=0.45)  # B7c C5
start altitude_control bash -c "source /opt/ros/jazzy/setup.bash && source '${ROS2_WS}/install/setup.bash' && source '${PROJECT_DIR}/install/setup.bash' && exec ros2 run uav_control altitude_control ${alt_ctrl_args[*]}"
CONTROL_PID="$(cat "${OUT}/altitude_control.pid")"

if [[ "${TRACKING_T2D:-false}" == true ]]; then
    echo "Waiting for canonical position hold contract (10 consecutive samples at canonical XY+Z+yaw+vel)..."
    ready=false
    for _ in $(seq 1 75); do
        if [[ -s "${OUT}/hover_ready.json" ]]; then ready=true; break; fi
        if [[ -s "${OUT}/contract_failure.json" ]]; then
            echo "Canonical hold contract failed: $(cat "${OUT}/contract_failure.json")" >&2
            exit 7
        fi
        sleep 0.5
    done
    if [[ "${ready}" != true ]]; then
        echo "Canonical position hold contract was NOT satisfied before deadline; see ${OUT}/altitude_control.log" >&2
        exit 7
    fi
    echo "Canonical position hold contract SATISFIED; starting lateral handoff."
else
    echo "Waiting for three consecutive telemetry samples at 2.75–3.25 m..."
    count=0
    for _ in $(seq 1 75); do
        z="$(local_z || true)"
        if [[ -n "${z}" ]] && awk -v z="${z}" 'BEGIN{if (z < -2.75 && z > -3.25) exit 0; exit 1}'; then
            count=$((count + 1)); [[ ${count} -ge 3 ]] && break
        else count=0; fi
        sleep 1
    done
    if [[ ${count} -lt 3 ]]; then
        echo "Stable hover was not observed; see ${OUT}/altitude_control.log" >&2
        exit 7
    fi
    echo "Stable hover observed (NED z=${z} m); starting production BoT-SORT perception."
fi
if [[ "${FOLLOW_MODE}" != off ]]; then
    arbiter_mode=shadow
    [[ "${FOLLOW_MODE}" == on ]] && arbiter_mode=follow
    start motion_arbiter bash -c "source /opt/ros/jazzy/setup.bash && source '${ROS2_WS}/install/setup.bash' && source '${PROJECT_DIR}/install/setup.bash' && exec ros2 run uav_follow motion_arbiter --ros-args -p use_sim_time:=true -p output_mode:=${arbiter_mode} -p geofence_center_x_m:=0.0 -p geofence_center_y_m:=0.0 -p log_csv_path:='${OUT}/motion_arbiter.csv'"
    ready=false
    for _ in $(seq 1 30); do
        if ros2 service list 2>/dev/null | grep -q '^/motion_arbiter/enable$'; then ready=true; break; fi
        sleep 1
    done
    [[ "${ready}" == true ]] || { echo "motion_arbiter service did not appear; see ${OUT}/motion_arbiter.log" >&2; exit 8; }
    timeout 10 ros2 service call /motion_arbiter/enable std_srvs/srv/SetBool '{data: true}' >"${OUT}/arbiter_enable.log" 2>&1
    grep -q 'success=True' "${OUT}/arbiter_enable.log" \
        || { echo "motion_arbiter enable failed; see ${OUT}/arbiter_enable.log" >&2; exit 8; }
    echo "motion_arbiter enabled (${arbiter_mode})."
    if [[ "${RC_DRILL}" == true ]]; then
        start rc_override_drill bash -c "source /opt/ros/jazzy/setup.bash && source '${ROS2_WS}/install/setup.bash' && source '${PROJECT_DIR}/install/setup.bash' && exec python3 '${PROJECT_DIR}/simulation/rc_override_drill.py' --out '${OUT}/rc_override_drill.json' --delay ${TRACKING_RC_DRILL_DELAY_S:-70}"
    fi
fi
export PYTHONPATH="${PERCEPTION_SOURCE_DIR}${PYTHONPATH:+:${PYTHONPATH}}"
OBSERVER="${SOFTWARE_DIR}/venvs/yolo26/bin/python"
[[ -x "${OBSERVER}" ]] || { echo "YOLO26 virtualenv Python is missing." >&2; exit 8; }
if [[ "${TRACKING_LATERAL:-false}" == true ]]; then
    # Test-only handoff after stable hover. Both streams hold the same point
    # during startup; only the scripted stream remains for the actual maneuver.
    lat_ctrl_args=(--output-dir "${OUT}" --ros-args -p use_sim_time:=true)
    if [[ "${TRACKING_T2D:-false}" == true ]]; then
        lat_ctrl_args+=(-p canonical_x_m:=0.0 -p canonical_y_m:=0.0 -p canonical_yaw_rad:=1.6733)
    fi
    start lateral_control "${OBSERVER}" "${PROJECT_DIR}/evaluation/scripted_lateral_flight.py" \
        "${lat_ctrl_args[@]}"
    ready=false
    for _ in $(seq 1 40); do
        if [[ -s "${OUT}/lateral_ready.json" ]]; then ready=true; break; fi
        sleep .1
    done
    [[ "${ready}" == true ]] || { echo "Lateral test control did not start." >&2; exit 8; }
    kill -INT -- "-${CONTROL_PID}" 2>/dev/null || true
    CONTROL_PID="$(cat "${OUT}/lateral_control.pid")"
    CONTROL_NODE="lateral_test_control"
fi
# Hold scenario time during model startup so static/yaw intervals are captured.
# PX4 and existing Offboard streams retain their normal simulation-clock policy.
gz service -s "/world/${WORLD_NAME}/control" --reqtype gz.msgs.WorldControl \
    --reptype gz.msgs.Boolean --timeout 5000 --req 'pause: true' \
    >"${OUT}/startup_pause.log" 2>&1
grep -q 'data: true' "${OUT}/startup_pause.log" \
    || { echo "Could not pause scenario during perception startup." >&2; exit 8; }
observer_args=(--output-dir "${OUT}" --world "${WORLD_NAME}" --stop-sim-time "${STOP_SIM_TIME}")
[[ "${LABEL_SOURCE}" != "hsv" ]] && observer_args+=(--label-source "${LABEL_SOURCE}")
[[ "${TRACKING_GUARD_DEBUG:-false}" == true ]] && observer_args+=(--guard-debug)
[[ "${TRACKING_LATERAL:-false}" == true ]] && observer_args+=(--lateral-motion)
# The observer's built-in yaw/altitude test script would fight follow mode; B7 runs disable it.
if [[ "${FOLLOW_MODE}" != off || "${TRACKING_SCRIPTED_MOTION:-true}" == false ]]; then
    observer_args+=(--no-scripted-motion)
fi
if [[ "${FOLLOW_MODE}" != off ]]; then
    observer_args+=(--stop-on-clock)
fi
start observer "${OBSERVER}" "${TRACKING_OBSERVER_SCRIPT:-${PROJECT_DIR}/evaluation/observe_botsort_sim.py}" "${observer_args[@]}"
OBSERVER_PID="$(cat "${OUT}/observer.pid")"
start perception bash -c "source '${PROJECT_DIR}/../software/venvs/yolo26/bin/activate' && exec '${OBSERVER}' -m ${TRACKING_PERCEPTION_MODULE:-uav_perception.yolo_detector} --ros-args -p use_sim_time:=true -p camera_provisional_mode:=${TRACKING_CAMERA_PROVISIONAL:-off} -p enable_guard_debug:=${TRACKING_GUARD_DEBUG:-false} -p enable_performance_debug:=${TRACKING_PERFORMANCE_DEBUG:-false} -p enable_cuda_graph:=${TRACKING_CUDA_GRAPH:-true} -p enable_gimbal_tracking:=${TRACKING_GIMBAL_TRACKING:-false} -p initial_yaw:=-1.5708 -p initial_pitch:=0.82"
ready=false
for _ in $(seq 1 45); do
    perception_pid="$(cat "${OUT}/perception.pid")"
    if ! kill -0 "${perception_pid}" 2>/dev/null; then
        echo "Production perception exited; see ${OUT}/perception.log" >&2; exit 8
    fi
    if ros2 topic list 2>/dev/null | grep -q '^/yolo/telemetry$'; then
        if [[ "${TRACKING_T2D:-false}" != true || ( -s "${OUT}/perception_ready.json" && -s "${OUT}/observer_ready.json" ) ]]; then
            ready=true; break
        fi
    fi
    sleep 1
done
[[ "${ready}" == true ]] || { echo "Production perception topics were not created." >&2; exit 8; }
if [[ "${FOLLOW_MODE}" == on ]]; then
    monitor_args=(
        --output-dir "${OUT}"
        --fault-inject "${FAULT_INJECT}"
        --hold-x 0.0
        --hold-y 0.0
        --min-displacement "${FAULT_MIN_DISPLACEMENT_M}"
        --min-sim-time "${FAULT_MIN_SIM_TIME}"
    )
    if [[ -n "${SNAPSHOTS_PLUGIN}" ]]; then
        monitor_args+=(--snapshots-jsonl "${OUT}/world_snapshots.jsonl")
    fi
    case "${FAULT_INJECT}" in
        F1) monitor_args+=(--target-pid-file "${OUT}/perception.pid") ;;
        F2) monitor_args+=(--target-pid-file "${OUT}/motion_arbiter.pid") ;;
        F3) monitor_args+=(--target-pid-file "${OUT}/bridge.pid") ;;
        F4) monitor_args+=(--target-pid-file "${OUT}/altitude_control.pid" --rtl-clearance "${FAULT_RTL_CLEARANCE_M}") ;;
    esac
    start follow_monitor python3 "${PROJECT_DIR}/evaluation/follow_monitor.py" "${monitor_args[@]}"
fi
gz service -s "/world/${WORLD_NAME}/control" --reqtype gz.msgs.WorldControl \
    --reptype gz.msgs.Boolean --timeout 5000 --req 'pause: false' \
    >"${OUT}/startup_resume.log" 2>&1
grep -q 'data: true' "${OUT}/startup_resume.log" \
    || { echo "Could not resume scenario after perception startup." >&2; exit 8; }
if command -v nvidia-smi >/dev/null 2>&1; then
    start gpu_metrics nvidia-smi --query-gpu=timestamp,utilization.gpu,memory.used,memory.total \
        --format=csv,noheader,nounits --loop=1
fi
echo "Recording production ROS outputs through Gazebo sim time ${STOP_SIM_TIME} s (watchdog: 15 wall minutes)."
wait "${OBSERVER_PID}" || OBSERVER_STATUS=$?
if [[ ${OBSERVER_STATUS} -ne 0 ]]; then
    echo "Production observer exited ${OBSERVER_STATUS}; see ${OUT}/observer.log" >&2
    exit 9
fi
if [[ "${FAULT_INJECT}" != "none" ]]; then
    if ! python3 -c '
import json, sys
from pathlib import Path
p = Path(sys.argv[1])
if not p.is_file():
    sys.exit(1)
data = json.loads(p.read_text(encoding="utf-8"))
sys.exit(0 if data.get("fault") == sys.argv[2] and data.get("killed") is True and isinstance(data.get("inject_sim_time"), (int, float)) else 1)
' "${OUT}/fault_injection.json" "${FAULT_INJECT}"; then
        echo "Fault injection ${FAULT_INJECT} did not trigger cleanly; see ${OUT}/follow_monitor.log" >&2
        exit 9
    fi
fi
if ! python3 -c '
import json, os, sys
with open(sys.argv[1], encoding="utf-8") as report_file:
    report = json.load(report_file)
frames = int(report.get("frames_observed", 0))
if os.environ.get("TRACKING_DRY_RUN", "false") == "true":
    sys.exit(0 if frames > 0 else 1)
selected_actor = report.get("initial_selected_actor_by_costume")
selected_frames = sum(int(value) for value in report.get("selected_actor_observation_counts", {}).values())
sys.exit(0 if frames > 0 and selected_actor and selected_frames > 0 else 1)
' "${OUT}/production_summary.json"; then
    echo "Production capture completed without observed target-tracking evidence." >&2
    exit 9
fi
echo "Capture complete: ${OUT}/production_summary.json"
perception_pid="$(cat "${OUT}/perception.pid")"
ps -p "${perception_pid}" -o %cpu=,%mem=,rss=,etime=,args= \
    >"${OUT}/perception_resource_snapshot.txt" || true
