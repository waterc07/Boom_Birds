#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
station="$(pwd -P)"
batch=$(python3 -Bs "$station/../config/runtime.py" vision)
unit=boom-birds-station-8765
url=http://127.0.0.1:8765
ours() {
    local pid
    pid=$(systemctl --user show "$unit" -p MainPID --value)
    [[ $pid =~ ^[1-9][0-9]*$ ]] && grep -Fqxz -e "$station/server.py" -e "$(dirname "$(dirname "$station")")/tools/rmuc2027_station/server.py" "/proc/$pid/cmdline"
}
case "${1:-serve}" in
    serve)
        if ours; then echo "$url"; exit 0; fi
        test -s "$batch/station-assets/arena.bin"
        # Keep wsl.exe attached. User units alone do not keep a WSL distribution alive.
        defaults=$(python3 -Bs "$station/../config/runtime.py" profile seed)
        mapfile -t defaults <<< "$defaults"
        exec systemd-run --user --wait --setenv=DISPLAY --setenv=WAYLAND_DISPLAY \
            --setenv="BB_SENSOR_PROFILE=${BB_SENSOR_PROFILE:-${defaults[0]}}" --setenv="BB_SENSOR_SEED=${BB_SENSOR_SEED:-${defaults[1]}}" \
            --setenv="BB_FLIGHT_PATHS=${BB_FLIGHT_PATHS:-}" --setenv="BB_BUILD_ROOT=${BB_BUILD_ROOT:-}" \
            --unit="$unit" --collect --working-directory="$station" \
            /usr/bin/python3 -Bs "$station/server.py" --batch "$batch" --port 8765
        ;;
    check)
        ours && curl -fsS --max-time 3 "$url/api/runs" >/dev/null || exit 1
        echo "$url"
        ;;
    stop)
        if ! ours; then echo "Station not running"; exit 0; fi
        flock --nonblock -E 35 "$batch/station-api/active" systemctl --user stop "$unit" || {
            echo "Station still running. If a flight is active, wait for scoring and try again." >&2
            exit 1
        }
        ;;
    *) echo "Usage: $0 serve|check|stop" >&2; exit 2 ;;
esac
