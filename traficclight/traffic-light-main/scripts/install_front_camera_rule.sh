#!/usr/bin/env bash
set -e

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
install -m 0644 \
    "$project_root/deploy/99-front-traffic-camera.rules" \
    /etc/udev/rules.d/99-front-traffic-camera.rules
udevadm control --reload-rules
udevadm trigger --subsystem-match=video4linux
