#!/bin/sh
# Run on the car in its normal shell. Report only to stdout.

usage() {
    printf '%s\n' "Usage: sh $0 [--ros-graph | --topic-samples]" \
        "  --ros-graph  Query node names and topic types from the running ROS 1 master." \
        "  --topic-samples  Also wait up to eight seconds per topic for two messages on /scan, /odom and /tf."
}

case "$#:$1" in
    0:) graph=no ;;
    1:--ros-graph) graph=yes ;;
    1:--topic-samples) graph=samples ;;
    1:--help|1:-h) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
esac

export LC_ALL=C
printf '%s\n' '[System]'
if [ -r /etc/os-release ]; then
    grep -E '^(PRETTY_NAME|VERSION_ID)=' /etc/os-release
fi
printf 'Architecture: %s\n' "$(uname -m)"
if grep -qi microsoft /proc/sys/kernel/osrelease 2>/dev/null; then
    printf '%s\n' 'WSL detected. This report describes the development environment.'
fi
for interpreter in python python3; do
    if command -v "$interpreter" >/dev/null 2>&1; then
        printf '%s: ' "$interpreter"
        "$interpreter" --version 2>&1
    fi
done

printf '\n%s\n' '[USB devices (vendor/product ID and label)]'
if command -v lsusb >/dev/null 2>&1; then
    lsusb 2>/dev/null | sed -n 's/^Bus [0-9]* Device [0-9]*: ID //p'
else
    printf '%s\n' 'lsusb unavailable.'
fi

printf '\n%s\n' '[ROS environment]'
printf 'ROS_VERSION=%s\nROS_DISTRO=%s\n' "${ROS_VERSION:-<unset>}" "${ROS_DISTRO:-<unset>}"
found=no
for directory in /opt/ros/*; do
    if [ -d "$directory" ]; then
        printf 'Directory in /opt/ros: %s\n' "${directory##*/}"
        found=yes
    fi
done
if [ "$found" = no ]; then
    printf '%s\n' 'No distribution directories found in /opt/ros.'
fi

printf '\n%s\n' '[Installed Debian packages; source workspaces are outside this list]'
if command -v dpkg-query >/dev/null 2>&1; then
    dpkg-query -W -f='${db:Status-Status}\t${Package}\t${Version}\n' 'ros-*' 2>/dev/null |
        awk '$1 == "installed" && $2 ~ /-(limo-|ros-base$|ros-core$|gmapping$|move-base$|robot-pose-ekf$|.*lidar|.*realsense|.*orbbec|.*astra|.*openni)/ {print $2, $3; count++}
             END {if (!count) print "No matching installed Debian packages reported."}'
else
    printf '%s\n' 'dpkg-query unavailable.'
fi

printf '\n%s\n' '[ROS 1 graph]'
if [ "$graph" = no ]; then
    printf '%s\n' 'Skipped (pass --ros-graph to query an already running master).'
    exit 0
fi
case "${ROS_VERSION:-}" in
    ''|1) ;;  # Some older ROS 1 setups leave ROS_VERSION unset.
    *) printf '%s\n' 'Skipped: selected shell does not use ROS 1.'; exit 1 ;;
esac
if command -v rospack >/dev/null 2>&1 && command -v timeout >/dev/null 2>&1; then
    printf '%s\n' 'Packages visible in the sourced ROS 1 workspace (including overlays):'
    # Query once, since the first rospack crawl can be slow on the car.
    if visible_packages=$(timeout -k 1s 8s rospack list-names 2>/dev/null); then
        for package in limo_base limo_bringup ydlidar_ros astra_camera gmapping robot_pose_ekf move_base move_base_msgs tf navfn global_planner base_local_planner message_filters; do
            if printf '%s\n' "$visible_packages" | grep -Fxq "$package"; then
                printf '  %s: available\n' "$package"
            else
                printf '  %s: not visible\n' "$package"
            fi
        done
    else
        printf '%s\n' 'Package lookup unavailable in this shell.'
    fi
fi
for program in timeout rosnode rostopic; do
    if ! command -v "$program" >/dev/null 2>&1; then
        printf 'Graph query unavailable: %s missing from PATH.\n' "$program"
        exit 1
    fi
done

printf '%s\n' 'Nodes:'
if ! timeout -k 1s 5s rosnode list 2>/dev/null; then
    printf '%s\n' 'Node query failed or timed out. Check ROS_MASTER_URI and connectivity. Topic activity is unknown.'
    exit 1
fi
printf '%s\n' 'Topics, types and publisher/subscriber counts:'
if ! timeout -k 1s 5s rostopic list -v 2>/dev/null; then
    printf '%s\n' 'Could not list topics within five seconds. Check the selected ROS master.'
    exit 1
fi

if [ "$graph" = samples ]; then
    printf '%s\n' 'Message samples (two deliveries confirm activity during this check):'
    result=0
    for topic in /scan /odom /tf; do
        status=0
        output=$(timeout -k 1s 8s rostopic echo --noarr -n 2 "$topic" 2>/dev/null) || status=$?
        count=$(printf '%s\n' "$output" | grep -c '^---$')
        case "$status:$count" in
            0:2) printf '  %s: received two messages\n' "$topic" ;;
            124:*|137:*) printf '  %s: %s/2 messages before timeout\n' "$topic" "$count"; result=1 ;;
            *) printf '  %s: incomplete query (%s/2 messages, exit %s)\n' "$topic" "$count" "$status"; result=1 ;;
        esac
    done
    exit "$result"
fi
