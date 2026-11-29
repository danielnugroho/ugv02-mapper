#!/bin/bash
# =============================================================================
# rover_health.sh - one-screen health summary for the UGV02 Pi host
# =============================================================================
# Combines the checks that used to live in separate terminals:
#   power (vcgencmd get_throttled, decoded), CPU temperature/clock, WiFi
#   signal per interface, clock sync (chrony), load, disk, ugv_brain status.
#
# Usage (on the Pi host, not inside the container):
#   watch -t -n 1 ~/ugv02-mapper/utilities/rover_health.sh
#   ./rover_health.sh            # single snapshot
#
# For a timestamped log of power-state changes use monitor_power.sh instead.
# =============================================================================

export PATH="$PATH:/usr/sbin:/sbin"   # iw lives here; absent from non-login SSH PATH

hex=$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)
val=$((hex))

flag() {  # flag <bit> <label>
    if (( val & (1 << $1) )); then printf '  !! %s\n' "$2"; fi
}

echo "UGV02 rover health   $(date '+%Y-%m-%d %H:%M:%S')   up $(uptime -p | sed 's/^up //')"
echo "------------------------------------------------------------------"

if [[ -z "$hex" ]]; then
    echo "POWER   vcgencmd not available"
elif (( val == 0 )); then
    echo "POWER   OK (throttled=$hex)"
else
    if (( val & 0xF )); then state="PROBLEM NOW"; else state="history only (stable now)"; fi
    echo "POWER   throttled=$hex  -> $state"
    flag 0  "UNDER-VOLTAGE NOW"
    flag 1  "ARM frequency capped NOW"
    flag 2  "THROTTLED NOW"
    flag 3  "soft temperature limit NOW"
    flag 16 "under-voltage has occurred since boot"
    flag 17 "frequency capping has occurred"
    flag 18 "throttling has occurred"
    flag 19 "soft temperature limit has occurred"
fi

# Pi 5 PMIC: 5V input rail. Below ~4.75 V the Pi starts flagging under-voltage.
ext5v=$(vcgencmd pmic_read_adc EXT5V_V 2>/dev/null | sed -n 's/.*=\([0-9.]*\)V.*/\1/p')
[[ -n "$ext5v" ]] && printf '        5V input %.2f V\n' "$ext5v"

temp=$(vcgencmd measure_temp 2>/dev/null | cut -d= -f2)
clk=$(vcgencmd measure_clock arm 2>/dev/null | cut -d= -f2)
[[ -n "$clk" ]] && clk="$((clk / 1000000)) MHz"
echo "CPU     temp ${temp:-?}   arm ${clk:-?}   load $(cut -d' ' -f1-3 /proc/loadavg)"

for ifc in $(ls /sys/class/net | grep -E '^wl'); do
    ip=$(ip -4 -br addr show "$ifc" 2>/dev/null | awk '{print $3}')
    link=$(iw dev "$ifc" link 2>/dev/null)
    if grep -q '^Connected' <<<"$link"; then
        sig=$(awk '/signal/ {print $2" "$3}' <<<"$link")
        rate=$(awk '/tx bitrate/ {print $3" "$4}' <<<"$link")
        echo "WIFI    $ifc ${ip:--}  signal ${sig:-?}  tx ${rate:-?}"
    else
        echo "WIFI    $ifc not connected"
    fi
done

sync=$(chronyc tracking 2>/dev/null | awk -F': ' '/System time/ {print $2}')
src=$(chronyc tracking 2>/dev/null | awk -F'[()]' '/Reference ID/ {print $2}')
echo "CLOCK   ${sync:-chrony not available}${src:+  (ref $src)}"

echo "DISK    $(df -h / | awk 'NR==2 {print $3" used / "$2"  ("$5")"}')"

if command -v docker >/dev/null; then
    st=$(docker inspect -f '{{.State.Status}}' ugv_brain 2>/dev/null || echo missing)
    running=$(docker exec ugv_brain pgrep -af 'bin/ros2 launch' 2>/dev/null | awk '{print $NF}' | paste -sd, -)
    echo "DOCKER  ugv_brain: $st   launch: ${running:-none}"
fi

for dev in /dev/rplidar /dev/gpiochip4; do
    [[ -e $dev ]] || echo "  !! $dev missing (see ugv_bot/DOCKER_README.md troubleshooting)"
done
