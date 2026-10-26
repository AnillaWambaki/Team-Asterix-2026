#!/usr/bin/env bash
# Nav2 preflight for Asterix. Run on the Pi in a shell with ROS sourced.
#
#   bash nav2_preflight.sh install            # packages + saved map present?
#   bash nav2_preflight.sh robot              # robot launch healthy? (before Nav2)
#   bash nav2_preflight.sh nav                # Nav2 + AMCL healthy? (after Nav2)
#   bash nav2_preflight.sh <stage> /path/to/map.yaml
#
# Each line prints [ OK ] or [FAIL] with the fix to try. Exit code = number of FAILs.

STAGE=${1:-robot}
MAP=${2:-$HOME/maps/gamefield.yaml}
CM=/asterixbot/controller_manager
FAILS=0
export PYTHONUNBUFFERED=1

ok()   { printf '  [ OK ] %s\n' "$1"; }
bad()  { printf '  [FAIL] %s\n' "$1"; FAILS=$((FAILS + 1)); }
warn() { printf '  [WARN] %s\n' "$1"; }

if ! command -v ros2 >/dev/null 2>&1; then
    echo "ros2 not found: source /opt/ros/jazzy/setup.bash and ~/RDJ-2026/install/setup.bash first."
    exit 99
fi

# rate_of <topic> -> prints the average rate (Hz) seen in 6 s, or nothing
rate_of() {
    timeout 6 ros2 topic hz "$1" --window 5 2>/dev/null | grep -m1 "average rate" | awk '{print $3}'
}

check_rate() {   # <topic> <min Hz> <hint>
    local r
    r=$(rate_of "$1")
    if [ -z "$r" ]; then
        bad "$1: nothing received. $3"
    elif awk -v r="$r" -v m="$2" 'BEGIN{exit !(r+0 >= m+0)}'; then
        ok "$1: $r Hz"
    else
        bad "$1: only $r Hz (want >= $2). $3"
    fi
}

check_lifecycle() {   # <node>
    local s
    s=$(timeout 5 ros2 lifecycle get "$1" 2>/dev/null | head -1)
    case "$s" in
        active*) ok "$1 is active" ;;
        "")      bad "$1 not found. Is the Nav2 launch running?" ;;
        *)       bad "$1 is '$s' (want active). Wait 20 s, or check the Nav2 launch log." ;;
    esac
}

check_tf() {   # <from> <to> <hint>
    if timeout 6 ros2 run tf2_ros tf2_echo "$1" "$2" 2>/dev/null | grep -q "Translation"; then
        ok "TF $1 -> $2 available"
    else
        bad "TF $1 -> $2 missing. $3"
    fi
}

heat_check() {
    if command -v vcgencmd >/dev/null 2>&1; then
        local t
        t=$(vcgencmd measure_temp | sed -E "s/[^0-9.]//g")
        if awk -v t="$t" 'BEGIN{exit !(t+0 >= 80)}'; then
            bad "Pi is at ${t} C and will throttle. Cool it before running Nav2."
        elif awk -v t="$t" 'BEGIN{exit !(t+0 >= 70)}'; then
            warn "Pi is at ${t} C. Watch it."
        else
            ok "Pi temperature ${t} C"
        fi
    fi
}

echo "== Asterix Nav2 preflight: stage '$STAGE' =="

case "$STAGE" in
install)
    for p in nav2_bringup nav2_amcl nav2_map_server nav2_lifecycle_manager \
             nav2_regulated_pure_pursuit_controller nav2_rotation_shim_controller \
             robot_localization twist_mux twist_stamper navigation bringup; do
        if ros2 pkg prefix "$p" >/dev/null 2>&1; then ok "package $p"; else
            case "$p" in
                navigation|bringup) bad "package $p missing: cd ~/RDJ-2026 && colcon build --symlink-install, then source install/setup.bash" ;;
                *) bad "package $p missing: sudo apt install ros-jazzy-$(echo "$p" | tr _ -)" ;;
            esac
        fi
    done
    if [ -f "$MAP" ]; then
        ok "map yaml $MAP"
        img=$(grep -E '^image:' "$MAP" | awk '{print $2}' | tr -d '"')
        case "$img" in /*) ipath=$img ;; *) ipath="$(dirname "$MAP")/$img" ;; esac
        if [ -f "$ipath" ]; then ok "map image $ipath"; else bad "map image $ipath not found (the yaml's image: line)"; fi
        res=$(grep -E '^resolution:' "$MAP" | awk '{print $2}')
        [ -n "$res" ] && ok "map resolution $res m/cell"
    else
        bad "map yaml $MAP not found. Save one first (slam_toolbox save_map)."
    fi
    ;;
robot)
    heat_check
    if [ -e /dev/ttyUSB_ESP32 ]; then ok "ESP32 port present"; else bad "/dev/ttyUSB_ESP32 missing: replug the ESP32"; fi
    act=$(timeout 8 ros2 control list_controllers -c "$CM" 2>/dev/null | grep -c "active")
    if [ "${act:-0}" -ge 3 ]; then ok "controllers active ($act)"; else bad "controllers not all active ($act/3). Wait 60 s after launch; see launch log."; fi
    check_rate /asterixbot/scan 4 "Lidar not publishing: check the launch log and lidar USB."
    check_rate /asterixbot/wheel_odom 10 "diff_cont odom missing (controller not active?)."
    check_rate /asterixbot/imu 10 "IMU not publishing: imu_broad inactive or the ESP32 IMU not reading."
    check_rate /asterixbot/odom 10 "EKF not publishing: check the EKF node in the launch log."
    check_tf odom base_footprint "EKF should publish this. Check ekf_filter_node."
    ;;
nav)
    heat_check
    check_lifecycle /map_server
    check_lifecycle /amcl
    check_lifecycle /planner_server
    check_lifecycle /controller_server
    check_lifecycle /bt_navigator
    check_rate /asterixbot/scan_level 4 "scan_level_filter needs /asterixbot/imu to be publishing."
    check_tf map odom "AMCL has no pose. In RViz click '2D Pose Estimate' on the robot's real position."
    check_tf map base_footprint "Needs map -> odom (AMCL) and odom -> base_footprint (EKF)."
    ;;
*)
    echo "usage: bash nav2_preflight.sh install|robot|nav [map.yaml]"
    exit 98
    ;;
esac

echo
if [ "$FAILS" -eq 0 ]; then echo "All checks passed for stage '$STAGE'."; else echo "$FAILS check(s) failed for stage '$STAGE'. Fix the first FAIL, then re-run."; fi
exit "$FAILS"
