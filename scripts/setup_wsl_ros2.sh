#!/usr/bin/env bash
# EdgeAgent-Sim environment bootstrap for WSL2 (Ubuntu 22.04 Jammy / 24.04 Noble) or native Linux.
# Installs: ROS 2 (Humble on 22.04, Jazzy on 24.04), Gazebo + TurtleBot3 packages,
# Icarus Verilog, Verilator, GTKWave, and Python dependencies.
set -euo pipefail

if [[ -f /etc/os-release ]]; then
  # shellcheck disable=SC1091
  source /etc/os-release
else
  echo "Error: /etc/os-release not found. Run this script inside Ubuntu (WSL2 or native)." >&2
  exit 1
fi

case "${VERSION_CODENAME:-}" in
  jammy)
    ROS_DISTRO="humble"
    GZ_PKGS="ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3 ros-humble-turtlebot3-simulations"
    ;;
  noble)
    ROS_DISTRO="jazzy"
    GZ_PKGS="ros-jazzy-ros-gz ros-jazzy-turtlebot3 ros-jazzy-turtlebot3-simulations"
    ;;
  *)
    echo "Unsupported Ubuntu codename: ${VERSION_CODENAME:-unknown}. Expected jammy (22.04) or noble (24.04)." >&2
    exit 1
    ;;
esac

echo "[1/5] Installing base CLI and RTL simulation tools (iverilog, verilator, gtkwave)..."
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
  build-essential curl gnupg lsb-release software-properties-common \
  python3-pip python3-venv python3-colcon-common-extensions \
  iverilog verilator gtkwave ffmpeg git

echo "[2/5] Configuring ROS 2 (${ROS_DISTRO}) apt repository..."
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu ${UBUNTU_CODENAME} main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

echo "[3/5] Installing ROS 2 ${ROS_DISTRO}, Gazebo, and TurtleBot3 packages..."
sudo apt-get update
# shellcheck disable=SC2086
sudo apt-get install -y "ros-${ROS_DISTRO}-desktop" ${GZ_PKGS}

echo "[4/5] Installing Python package dependencies..."
python3 -m pip install --upgrade pip
python3 -m pip install -e ".[dev,mcp]"

echo "[5/5] Writing shell defaults hint..."
echo "Add these lines to ~/.bashrc:"
echo "  source /opt/ros/${ROS_DISTRO}/setup.bash"
echo "  export TURTLEBOT3_MODEL=burger"
echo "  export GAZEBO_MODEL_PATH=\$GAZEBO_MODEL_PATH:/opt/ros/${ROS_DISTRO}/share/turtlebot3_gazebo/models"
echo "Done. Run 'python3 scripts/check_env.py' to verify."
