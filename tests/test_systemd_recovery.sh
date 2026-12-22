#!/usr/bin/env bash
# Run in a disposable systemd container as root. The fixture uses notify
# services in place of the companion binaries and exercises the shipped graph.
set -euo pipefail

if [[ $EUID -ne 0 ]] || ! systemd-detect-virt --quiet --container ||
    [[ $(< /proc/1/comm) != systemd ]]; then
    echo "Run this test as root in a disposable container booted with systemd." >&2
    exit 2
fi

unit_source="${1:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/deploy/systemd}"
workers=(video-capture perception slam-vio-nav comms mission-planner payload-manager system-monitor)
prefix="drone-recovery-test-$$-"
target="${prefix}stack.target"
failure_template="${prefix}service-failure@.service"
fixture="$(mktemp -d /run/drone-recovery-test.XXXXXX)"
units=()
installed=()
for worker in "${workers[@]}"; do units+=("${prefix}${worker}.service"); done

# Called by the EXIT trap.
# shellcheck disable=SC2317
cleanup() {
    systemctl stop "$target" "${units[@]}" 2>/dev/null || true
    if (( ${#installed[@]} )); then rm -f -- "${installed[@]}"; fi
    rm -f -- "$fixture/worker.py" "$fixture/drone-perception.service" "$fixture/perception-crash" \
        "$fixture/failed/${prefix}perception.service"
    rmdir -- "$fixture/failed"
    rmdir -- "$fixture"
    systemctl daemon-reload
}
trap 'cleanup' EXIT

cat > "$fixture/worker.py" <<'PY'
import os
import socket
import time

crash_file = os.environ.get("TEST_CRASH_FILE")
if crash_file and os.path.exists(crash_file):
    raise SystemExit(42)

address = os.environ["NOTIFY_SOCKET"]
if address.startswith("@"):
    address = "\0" + address[1:]

with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as notify:
    notify.connect(address)
    notify.sendall(b"READY=1")
    while True:
        notify.sendall(b"WATCHDOG=1")
        time.sleep(0.25)
PY

installed+=("/run/systemd/system/$failure_template")
mkdir "$fixture/failed"
sed -e "s|/run/drone-service-failures|$fixture/failed|g" \
    -e '/^RuntimeDirectory/d' -e '/^ProtectSystem=/d' \
    "$unit_source/drone-service-failure@.service" > "/run/systemd/system/$failure_template"

for unit in "${units[@]}" "$target"; do
    original="drone-${unit#"$prefix"}"
    destination="/run/systemd/system/$unit"
    installed+=("$destination")
    sed -E \
        -e "s/(^|[ =])drone-([a-z-]+\.(service|target))/\1${prefix}\2/g" \
        -e "s|^OnFailure=drone-service-failure@|OnFailure=${prefix}service-failure@|" \
        -e "s|^ExecStart=.*|ExecStart=/usr/bin/python3 $fixture/worker.py|" \
        -e "s|^ConditionPathExists=!/etc/drone/disabled/|ConditionPathExists=!$fixture/|" \
        -e "s|/run/drone-service-failures|$fixture/failed|g" \
        -e '/^RuntimeDirectory/d' \
        -e '/^(SupplementaryGroups|ReadWritePaths|PrivateTmp|ProtectSystem|CPUQuota|MemoryMax)=/d' \
        "$unit_source/$original" > "$destination"
done

cat >> "/run/systemd/system/${prefix}perception.service" <<EOF

[Service]
Environment=TEST_CRASH_FILE=$fixture/perception-crash
EOF

systemctl daemon-reload
SYSTEMD_LOG_LEVEL=err systemd-analyze verify "$target" "${units[@]}"
systemd --version | head -n 1

snapshot() {
    local unit properties
    for unit in "${units[@]}"; do
        properties="$(systemctl show -p MainPID -p ActiveState "$unit")" || return 2
        if grep -qx 'ActiveState=active' <<< "$properties"; then
            sed -n 's/^MainPID=//p' <<< "$properties"
        else
            echo 0
        fi
    done
}

check_recovery() {
    local worker="$1" event="$2"
    shift 2
    local -a before after
    local i
    local -a changed=() inactive=()
    local deadline
    systemctl stop "$target" "${units[@]}" || return 2
    systemctl start "$target" || return 2
    systemctl reset-failed "${units[@]}" || return 2
    if ! systemctl is-active --quiet "$target"; then
        echo "Test target failed to start." >&2
        return 2
    fi
    mapfile -t before < <(snapshot)
    if (( ${#before[@]} != ${#workers[@]} )) || [[ " ${before[*]} " == *" 0 "* ]]; then
        echo "Test workers failed to start." >&2
        return 2
    fi
    if [[ $event == restart ]]; then
        systemctl restart "${prefix}$worker.service" || return 2
    else
        systemctl kill --kill-who=main --signal="$event" "${prefix}$worker.service" || return 2
    fi
    deadline=$((SECONDS + 9))
    while :; do
        mapfile -t after < <(snapshot)
        changed=()
        inactive=()
        for i in "${!workers[@]}"; do
            if [[ ${after[i]:-0} == 0 ]]; then
                inactive+=("${workers[i]}")
            elif [[ ${after[i]} != "${before[i]}" ]]; then
                changed+=("${workers[i]}")
            fi
        done
        if (( ${#inactive[@]} == 0 )) &&
            [[ "${changed[*]}" == "$*" ]] &&
            systemctl is-active --quiet "$target"; then
            echo "PASS $worker ($event) restarted [${changed[*]}]"
            return 0
        fi
        if (( SECONDS >= deadline )); then break; fi
        sleep 0.1
    done
    echo "FAIL $worker ($event) restarted [${changed[*]}] inactive [${inactive[*]}] expected [$*]"
    return 1
}

failures=0
check_recovery video-capture SIGKILL video-capture perception slam-vio-nav mission-planner || ((failures += 1))
check_recovery perception SIGKILL perception || ((failures += 1))
check_recovery slam-vio-nav SIGKILL perception slam-vio-nav mission-planner || ((failures += 1))
check_recovery comms SIGKILL comms mission-planner payload-manager || ((failures += 1))
check_recovery mission-planner SIGKILL mission-planner || ((failures += 1))
check_recovery payload-manager SIGKILL payload-manager || ((failures += 1))
check_recovery system-monitor SIGKILL system-monitor || ((failures += 1))
check_recovery system-monitor SIGTERM system-monitor || ((failures += 1))

check_recovery comms restart comms mission-planner payload-manager || ((failures += 1))

# Stopping a consumer leaves its producers running.
systemctl stop "${prefix}perception.service"
if systemctl is-active --quiet "${prefix}perception.service" ||
    ! systemctl is-active --quiet "${prefix}slam-vio-nav.service"; then
    echo "FAIL stopping perception affected its producer or perception returned."
    ((failures += 1))
else
    echo "PASS explicit perception stop"
fi

# A persistent opt-out survives a later producer restart and a stack start.
touch "$fixture/drone-perception.service"
systemctl restart "${prefix}slam-vio-nav.service"
deadline=$((SECONDS + 9))
until systemctl is-active --quiet "${prefix}mission-planner.service" ||
    (( SECONDS >= deadline )); do sleep 0.1; done
if systemctl is-active --quiet "${prefix}perception.service" ||
    ! systemctl is-active --quiet "${prefix}mission-planner.service"; then
    echo "FAIL opted-out perception returned after SLAM recovery or planner stayed down."
    ((failures += 1))
else
    systemctl restart "$target"
    if systemctl is-active --quiet "${prefix}perception.service"; then
        echo "FAIL opted-out perception returned after stack restart."
        ((failures += 1))
    else
        echo "PASS opted-out perception stayed down across SLAM and stack restart"
    fi
fi

# Stop the stack while a producer has an automatic restart scheduled.
rm -- "$fixture/drone-perception.service"
systemctl start "${prefix}perception.service"
if ! systemctl is-active --quiet "${prefix}perception.service"; then
    echo "FAIL perception did not start after clearing the opt-out."
    ((failures += 1))
fi
systemctl kill --kill-who=main --signal=SIGKILL "${prefix}comms.service"
deadline=$((SECONDS + 4))
while [[ $(systemctl show -p SubState --value "${prefix}comms.service") != auto-restart ]]; do
    if (( SECONDS >= deadline )); then
        echo "FAIL could not observe a scheduled comms restart." >&2
        exit 1
    fi
    sleep 0.05
done
systemctl stop "$target"
# The target's own stop job can complete before its dependent stop jobs.
deadline=$((SECONDS + 9))
while systemctl is-active --quiet "${units[@]}" && (( SECONDS < deadline )); do sleep 0.1; done
sleep 3
if systemctl is-active --quiet "${units[@]}"; then
    echo "FAIL stopping the target left a worker running." >&2
    ((failures += 1))
else
    echo "PASS target stop cancelled comms recovery and stopped all workers"
fi

systemctl start "${prefix}comms.service"
if systemctl is-active --quiet "${prefix}mission-planner.service" "${prefix}payload-manager.service"; then
    echo "FAIL starting comms alone launched a consumer." >&2
    ((failures += 1))
else
    echo "PASS standalone comms start"
fi

# Fail before readiness on every attempt. The terminal marker must exist
# even though this generation never starts its normal health publishing.
systemctl stop "$target" "${units[@]}"
touch "$fixture/perception-crash"
systemctl start "$target"
deadline=$((SECONDS + 18))
failure_unit="${prefix}service-failure@${prefix}perception.service.service"
failed_worker="${prefix}perception.service"
while (( SECONDS < deadline )); do
    if systemctl is-failed --quiet "$failed_worker" &&
        [[ -f "$fixture/failed/$failed_worker" ]] &&
        journalctl -u "$failed_worker" -o cat --no-pager |
            grep -F 'Start request repeated too quickly' >/dev/null &&
        journalctl -u "$failure_unit" -o cat --no-pager |
            grep -Fx "drone_service_failed unit=$failed_worker" >/dev/null; then
        break
    fi
    sleep .1
done
if (( SECONDS >= deadline )) || ! systemctl is-active --quiet "${prefix}mission-planner.service"; then
    echo "FAIL start-limit event missing or planner stopped."
    systemctl show -p ActiveState -p Result -p NRestarts "$failed_worker"
    journalctl -u "$failed_worker" -u "$failure_unit" -n 25 -o cat --no-pager
    ((failures += 1))
else
    echo "PASS terminal perception restart failure was reported while the planner stayed active"
fi

rm -- "$fixture/perception-crash"
systemctl reset-failed "$failed_worker"
systemctl start "$failed_worker"
if [[ -f "$fixture/failed/$failed_worker" ]]; then
    echo "FAIL restarting perception left its terminal failure marker."
    ((failures += 1))
else
    echo "PASS restarting perception cleared its terminal failure marker"
fi
exit "$((failures != 0))"
