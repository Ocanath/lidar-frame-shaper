#!/usr/bin/env bash
# Install the scanner so it starts at power-up. Run ON THE PI, from anywhere:
#     bash services/install.sh [--imu /path/to/bmi088_test] [--data /path/for/recordings]
# Build first:  make   (creates build/mobile_scan)
set -euo pipefail

DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
USER_NAME="${SUDO_USER:-$USER}"
DATA="/home/${USER_NAME}/scans"
IMU=""
while [ $# -gt 0 ]; do
  case "$1" in
    --imu)  IMU="$2"; shift 2 ;;
    --data) DATA="$2"; shift 2 ;;
    *) echo "unknown option: $1"; exit 2 ;;
  esac
done

[ -x "$DIR/build/mobile_scan" ] || { echo "build/mobile_scan not found - run 'make' in $DIR first"; exit 1; }
if [ -n "$IMU" ] && [ ! -x "$IMU" ]; then echo "IMU program not found or not executable: $IMU"; exit 1; fi

mkdir -p "$DATA"
chown "$USER_NAME" "$DATA" 2>/dev/null || true
sed -e "s|__USER__|$USER_NAME|g" -e "s|__DIR__|$DIR|g" -e "s|__DATA__|$DATA|g" \
    "$DIR/services/mobile_scan.service" | sudo tee /etc/systemd/system/mobile_scan.service >/dev/null
UNITS="mobile_scan.service"
if [ -n "$IMU" ]; then
  sed -e "s|__IMU__|$IMU|g" "$DIR/services/imu_stream.service" | sudo tee /etc/systemd/system/imu_stream.service >/dev/null
  UNITS="$UNITS imu_stream.service"
fi

sudo usermod -aG gpio "$USER_NAME" || true     # GPIO access without root (takes effect at next login / reboot)
sudo systemctl daemon-reload
sudo systemctl enable $UNITS
echo
echo "Installed: $UNITS   (recordings go to $DATA)"
echo "Start now:   sudo systemctl start $UNITS      Watch it:   journalctl -u mobile_scan -f"
echo "The LiDAR parser also has to start at boot with no login: see ../lidar-frame-shaper/services/README.md"
echo "(its section 'Auto-start at boot (without login)': sudo loginctl enable-linger $USER_NAME)"
