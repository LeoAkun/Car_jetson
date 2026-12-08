#!/usr/bin/env bash
set -euo pipefail

restart_service=false
if [[ "${1:-}" == "--restart" ]]; then
  restart_service=true
  shift
fi
if (( $# != 0 )); then
  echo "Usage: sudo $0 [--restart]" >&2
  exit 2
fi
if (( EUID != 0 )); then
  echo "Run this installer as root (for example with sudo)." >&2
  exit 1
fi

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd -- "${script_dir}/../../../.." && pwd)"
service_source="${script_dir}/car-sensors.service"
sysctl_source="${script_dir}/99-car-sensors-network-buffers.conf"
fastdds_source="${repo_root}/nav2/fastdds.xml"

for required_file in \
  "${service_source}" \
  "${sysctl_source}" \
  "${fastdds_source}"; do
  if [[ ! -f "${required_file}" ]]; then
    echo "Missing required file: ${required_file}" >&2
    exit 1
  fi
done

install -d -m 0755 /etc/fastdds
install -m 0644 "${fastdds_source}" /etc/fastdds/car-jetson.xml
install -m 0644 \
  "${sysctl_source}" \
  /etc/sysctl.d/99-car-sensors-network-buffers.conf
install -m 0644 "${service_source}" /etc/systemd/system/car-sensors.service

# Load only this project's keys. `sysctl --system` also replays distribution
# wildcard settings, which can emit unrelated warnings on some kernels.
sysctl --load /etc/sysctl.d/99-car-sensors-network-buffers.conf >/dev/null
systemctl daemon-reload

echo "Installed Fast DDS, kernel-buffer, and car-sensors.service settings."
echo "net.core.rmem_default=$(sysctl -n net.core.rmem_default)"
echo "net.core.rmem_max=$(sysctl -n net.core.rmem_max)"
echo "net.core.wmem_max=$(sysctl -n net.core.wmem_max)"

if [[ "${restart_service}" == true ]]; then
  systemctl restart car-sensors.service
  systemctl --no-pager --full status car-sensors.service
else
  echo "The running sensor processes were not restarted."
  echo "Run this installer again with --restart during a safe maintenance window."
fi
