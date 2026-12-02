#!/usr/bin/env bash
# ==============================================================================
#  AMR-POLEBOT Core Brain v1.0.0 — Universal Installer
#  Supports:
#    1. Ubuntu 24.04 LTS (Native Mini-PC / Onboard Robot Computer)
#    2. Fedora / Other Linux (Containerized OCI image via Podman / Docker)
#
#  Usage:
#    ./packaging/install.sh [--native | --container | --udev-only]
# ==============================================================================
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MODE="${1:-auto}"

echo "============================================================"
echo "  AMR-POLEBOT Core Brain v1.0.0 Installer"
echo "  Workspace: ${REPO_ROOT}"
echo "============================================================"

install_udev_rules() {
  echo "[udev] Installing hardware udev rules (PZEM-017 /dev/pzem017 + SocketCAN can0 500kbps)..."
  sudo install -Dm644 "${REPO_ROOT}/packaging/udev/99-polebot-hardware.rules" \
    /etc/udev/rules.d/99-polebot-hardware.rules
  sudo usermod -aG dialout "${USER}" || true
  sudo udevadm control --reload-rules
  sudo udevadm trigger || true
  echo "[udev] Done."
}

apply_patches() {
  echo "[patch] Checking submodules & applying lsc_ros2_driver patch..."
  if [ -d "${REPO_ROOT}/.git" ]; then
    git -C "${REPO_ROOT}" submodule update --init --recursive || true
  fi
  mkdir -p "${REPO_ROOT}/src/polebot_description/rviz" "${REPO_ROOT}/src/polebot_navigation/maps"
  local sock="${REPO_ROOT}/src/lsc_ros2_driver/src/socket.cpp"
  if [ -f "${sock}" ] && grep -q 'temp_len\[4\]' "${sock}"; then
    patch -d "${REPO_ROOT}/src/lsc_ros2_driver" -p1 < "${REPO_ROOT}/packaging/patches/lsc_ros2_driver_temp_len_fix.patch"
    echo "[patch] Applied lsc_ros2_driver null-terminator fix."
  else
    echo "[patch] lsc_ros2_driver already patched."
  fi
}

install_native_ubuntu() {
  echo "[native] Installing ROS 2 Jazzy dependencies on Ubuntu 24.04..."
  sudo apt-get update
  sudo apt-get install -y \
    ros-jazzy-desktop-full \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox \
    ros-jazzy-rosbridge-server \
    ros-jazzy-rosapi \
    ros-jazzy-ros-gz \
    ros-jazzy-xacro \
    ros-jazzy-diagnostic-updater \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-v4l2-camera \
    ros-jazzy-rplidar-ros \
    python3-colcon-common-extensions \
    python3-rosdep \
    can-utils iproute2 patch

  apply_patches
  install_udev_rules

  echo "[native] Building all packages with colcon..."
  set +u
  source /opt/ros/jazzy/setup.bash
  set -u
  cd "${REPO_ROOT}"
  colcon build --symlink-install

  echo ""
  echo "============================================================"
  echo "  Native Ubuntu 24.04 Installation Complete!"
  echo "  Run Hardware Mode:"
  echo "    source '${REPO_ROOT}/install/setup.bash'"
  echo "    ros2 launch polebot_bringup polebot_brain.launch.py mode:=hardware"
  echo "  Run Simulation Mode:"
  echo "    ros2 launch polebot_bringup polebot_brain.launch.py mode:=sim"
  echo "============================================================"
}

install_container() {
  local ENGINE=""
  if command -v podman >/dev/null 2>&1; then
    ENGINE="podman"
  elif command -v docker >/dev/null 2>&1; then
    ENGINE="docker"
  else
    echo "[ERROR] Neither podman nor docker found. Please install podman or docker first."
    exit 1
  fi

  apply_patches
  install_udev_rules

  echo "[container] Building OCI image amr-polebot-brain:1.0.0 using ${ENGINE}..."
  cd "${REPO_ROOT}"
  "${ENGINE}" build -f packaging/Containerfile -t amr-polebot-brain:1.0.0 .

  echo ""
  echo "============================================================"
  echo "  Container Image amr-polebot-brain:1.0.0 Built Successfully!"
  echo "  Run Hardware Mode:"
  echo "    ${ENGINE} compose -f packaging/compose.yaml up polebot-hardware"
  echo "  Run Simulation Mode:"
  echo "    xhost +local: && ${ENGINE} compose -f packaging/compose.yaml up polebot-sim"
  echo "============================================================"
}

if [ "${MODE}" = "--udev-only" ]; then
  install_udev_rules
  exit 0
elif [ "${MODE}" = "--native" ]; then
  install_native_ubuntu
  exit 0
elif [ "${MODE}" = "--container" ]; then
  install_container
  exit 0
fi

# Auto-detect OS
OS_ID="unknown"
OS_VER=""
if [ -f /etc/os-release ]; then
  # shellcheck disable=SC1091
  source /etc/os-release
  OS_ID="${ID:-unknown}"
  OS_VER="${VERSION_ID:-}"
fi

if [ "${OS_ID}" = "ubuntu" ] && [ "${OS_VER}" = "24.04" ]; then
  echo "[auto] Detected Ubuntu 24.04 LTS -> choosing native ROS 2 Jazzy install."
  install_native_ubuntu
else
  echo "[auto] Detected ${OS_ID} ${OS_VER} -> choosing container image install (Podman/Docker)."
  install_container
fi
