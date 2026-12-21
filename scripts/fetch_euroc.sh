#!/usr/bin/env bash
# Unpack a manually downloaded EuRoC MAV sequence (ASL format) into the shared datasets folder.
#
# The dataset is hosted on the ETH Research Collection, which needs a browser download:
#   https://projects.asl.ethz.ch/datasets/euroc-mav/   (DOI 10.3929/ethz-b-000690084)
#
# Usage (run on the Mac, outside the container):
#   scripts/fetch_euroc.sh ~/Downloads/MH_01_easy.zip            # name taken from the zip
#   scripts/fetch_euroc.sh ~/Downloads/MH_01_easy.zip MH_01_easy # explicit name
#
# Result: ${EKF_DATA_DIR:-$HOME/datasets}/euroc/<name>/mav0/...
# Inside the Dev Container the same folder is mounted at /data, so replay with:
#   ./build/ekf_cli --euroc /data/euroc/MH_01_easy
set -euo pipefail

if [[ $# -lt 1 || $# -gt 2 ]]; then
  sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'
  exit 1
fi

zip_path="$1"
if [[ ! -f "${zip_path}" ]]; then
  echo "[ERROR] No such file: ${zip_path}" >&2
  exit 1
fi
command -v unzip >/dev/null || { echo "[ERROR] unzip not found" >&2; exit 1; }

name="${2:-$(basename "${zip_path}" .zip)}"
dest="${EKF_DATA_DIR:-$HOME/datasets}/euroc/${name}"

if [[ -d "${dest}/mav0" ]]; then
  echo "[INFO] Already unpacked: ${dest}"
  exit 0
fi

# Unpack into a temporary folder first, then move mav0/ into place.
# (Some archives contain mav0/ at the top, others wrap it in a <name>/ folder.)
staging="$(mktemp -d)"
trap 'rm -rf "${staging}"' EXIT
echo "[INFO] Unpacking ${zip_path} ..."
unzip -q "${zip_path}" -d "${staging}"

mav0_dir="$(find "${staging}" -maxdepth 3 -type d -name mav0 -print -quit)"
if [[ -z "${mav0_dir}" ]]; then
  echo "[ERROR] No mav0/ folder found in ${zip_path}; is this an EuRoC ASL-format zip?" >&2
  exit 1
fi
for required in imu0/data.csv state_groundtruth_estimate0/data.csv; do
  if [[ ! -f "${mav0_dir}/${required}" ]]; then
    echo "[ERROR] Missing mav0/${required} in ${zip_path}" >&2
    exit 1
  fi
done

mkdir -p "${dest}"
mv "${mav0_dir}" "${dest}/mav0"
echo "[DONE] ${dest}/mav0"
echo "       IMU rows:          $(($(wc -l < "${dest}/mav0/imu0/data.csv") - 1))"
echo "       Ground-truth rows: $(($(wc -l < "${dest}/mav0/state_groundtruth_estimate0/data.csv") - 1))"
