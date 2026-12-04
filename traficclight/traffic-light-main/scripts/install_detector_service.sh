#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
service_name="traffic-light-detector.service"

install -m 0644 \
    "$project_root/deploy/$service_name" \
    "/etc/systemd/system/$service_name"
systemctl daemon-reload

echo "Installed $service_name."
echo "Validate /opt/traffic-light/current before enabling or starting it."
