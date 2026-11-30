#!/usr/bin/env bash
# Admit the current MATLAB process to a cgroup on a disposable Linux runner.
set -euo pipefail

pid=${1:?MATLAB PID required}
[[ ${GITHUB_ACTIONS:-} == true && ${RUNNER_ENVIRONMENT:-} == github-hosted && ${RUNNER_OS:-} == Linux ]]
[[ $pid =~ ^[1-9][0-9]*$ ]]
[[ $(stat -c %u "/proc/$pid") == "$(id -u)" ]]
[[ $(cat "/proc/$pid/comm") == MATLAB ]]

available=$(awk '/^MemAvailable:/ {print $2}' /proc/meminfo)
rss=$(awk '/^VmRSS:/ {print $2}' "/proc/$pid/status")
[[ $available =~ ^[0-9]+$ && $rss =~ ^[0-9]+$ ]]
if (( available < 6 * 1024 * 1024 || rss >= 4 * 1024 * 1024 )); then
    echo "Native partition admission failed: available=${available} KiB MATLAB RSS=${rss} KiB" >&2
    exit 1
fi

group=/sys/fs/cgroup/fs-ev-native-fixture
sudo -n mkdir "$group"
# Linux does not transfer existing page charges when a process moves.
budget=$(( (4 * 1024 * 1024 - rss) * 1024 ))
printf '%s\n' "$budget" | sudo -n tee "$group/memory.max" > /dev/null
printf '0\n' | sudo -n tee "$group/memory.swap.max" > /dev/null
printf '1\n' | sudo -n tee "$group/memory.oom.group" > /dev/null
printf '%s\n' "$pid" | sudo -n tee "$group/cgroup.procs" > /dev/null
grep -qx "$pid" "$group/cgroup.procs"
mkdir -p results/native-assembly
printf 'available_kib=%s\nstartup_rss_kib=%s\nnew_charge_cap_bytes=%s\n' "$available" "$rss" "$budget" |
    tee results/native-assembly/resource.log
