#!/usr/bin/env bash
set -euo pipefail
sudo apt-get update -qq
sudo apt-get install -y --no-install-recommends xvfb x11-utils
Xvfb :99 -screen 0 1440x900x24 -nolisten tcp > "$RUNNER_TEMP/xvfb.log" 2>&1 &
for attempt in {1..15}; do
    if xdpyinfo -display :99 >/dev/null 2>&1; then
        echo 'DISPLAY=:99' >> "$GITHUB_ENV"
        exit 0
    fi
    sleep 1
done
cat "$RUNNER_TEMP/xvfb.log"
exit 1
