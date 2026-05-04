#!/bin/bash
# setup_dev.sh
# One-time development environment setup for g1_dev on Ubuntu 22.04 (fresh install).
# Run from the g1_dev repo root:
#   bash setup_dev.sh
#
# What this installs:
#   - ROS2 Humble
#   - unitree_ros2  (DDS message types for G1)
#   - unitree_sdk2  (low-level SDK, system-installed to /opt/unitree_robotics)
#   - MuJoCo        (physics simulator)
#   - unitree_mujoco (Unitree sim wrapper)
#   - ros2_ws       (colcon workspace with g1_controller)

set -euo pipefail

# ─── Configurable versions ────────────────────────────────────────────────────
MUJOCO_VERSION="3.2.3"
G1_DEV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# ─── Helpers ──────────────────────────────────────────────────────────────────
BOLD="\033[1m"
GREEN="\033[0;32m"
YELLOW="\033[1;33m"
RESET="\033[0m"

step()  { echo -e "\n${BOLD}${GREEN}==> $*${RESET}"; }
info()  { echo -e "    ${YELLOW}$*${RESET}"; }

require_ubuntu_2204() {
    if ! grep -q "22.04" /etc/os-release 2>/dev/null; then
        echo "This script targets Ubuntu 22.04. Detected OS:"
        cat /etc/os-release | grep PRETTY_NAME
        read -rp "Continue anyway? [y/N] " yn
        [[ "$yn" =~ ^[Yy]$ ]] || exit 1
    fi
}

already_installed() {
    dpkg -l "$1" &>/dev/null
}

# ─── 0. Preflight ─────────────────────────────────────────────────────────────
require_ubuntu_2204

echo ""
echo -e "${BOLD}G1 Development Environment Setup${RESET}"
echo "g1_dev path : $G1_DEV_DIR"
echo "MuJoCo ver  : $MUJOCO_VERSION"
echo ""
read -rp "This will install software and modify ~/.bashrc. Continue? [y/N] " yn
[[ "$yn" =~ ^[Yy]$ ]] || exit 0

# ─── 1. System packages ───────────────────────────────────────────────────────
step "Installing system dependencies"
sudo apt-get update -qq
sudo apt-get install -y \
    git curl wget gnupg2 lsb-release \
    build-essential cmake g++ \
    libyaml-cpp-dev libeigen3-dev libboost-all-dev \
    libspdlog-dev libfmt-dev libglfw3-dev \
    python3-pip python3-colcon-common-extensions \
    python3-rosdep python3-vcstool

# ─── 2. ROS2 Humble ───────────────────────────────────────────────────────────
step "Installing ROS2 Humble"
if ! dpkg -l ros-humble-ros-base &>/dev/null; then
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt-get update -qq
    sudo apt-get install -y ros-humble-ros-base ros-dev-tools
else
    info "ROS2 Humble already installed, skipping."
fi

# ─── 3. RMW CycloneDDS ────────────────────────────────────────────────────────
step "Installing CycloneDDS RMW"
sudo apt-get install -y ros-humble-rmw-cyclonedds-cpp

# ─── 4. unitree_ros2 (message types + cyclonedds workspace) ──────────────────
step "Setting up unitree_ros2"
if [[ ! -d "$HOME/unitree_ros2" ]]; then
    git clone https://github.com/unitreerobotics/unitree_ros2.git "$HOME/unitree_ros2"
else
    info "~/unitree_ros2 already exists, skipping clone."
fi

CYCLONE_WS="$HOME/unitree_ros2/cyclonedds_ws"
if [[ ! -f "$CYCLONE_WS/install/setup.bash" ]]; then
    info "Building unitree_hg/unitree_go message packages..."
    source /opt/ros/humble/setup.bash
    cd "$CYCLONE_WS"
    colcon build --symlink-install
    cd "$G1_DEV_DIR"
else
    info "cyclonedds_ws already built, skipping."
fi

# ─── 5. unitree_sdk2 ──────────────────────────────────────────────────────────
step "Installing unitree_sdk2"
if [[ ! -f /opt/unitree_robotics/lib/libunitree_sdk2.a ]] && \
   [[ ! -f /opt/unitree_robotics/lib/libunitree_sdk2.so ]]; then
    if [[ ! -d "$HOME/unitree_sdk2" ]]; then
        git clone https://github.com/unitreerobotics/unitree_sdk2.git "$HOME/unitree_sdk2"
    else
        info "~/unitree_sdk2 already exists, skipping clone."
    fi
    mkdir -p "$HOME/unitree_sdk2/build"
    cmake -S "$HOME/unitree_sdk2" \
          -B "$HOME/unitree_sdk2/build" \
          -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics
    sudo make -C "$HOME/unitree_sdk2/build" install -j"$(nproc)"
else
    info "unitree_sdk2 already installed to /opt/unitree_robotics, skipping."
fi

# ─── 6. MuJoCo ────────────────────────────────────────────────────────────────
step "Installing MuJoCo $MUJOCO_VERSION"
MUJOCO_DIR="$HOME/.mujoco/mujoco-${MUJOCO_VERSION}"
if [[ ! -d "$MUJOCO_DIR" ]]; then
    mkdir -p "$HOME/.mujoco"
    ARCH=$(uname -m)
    if [[ "$ARCH" == "x86_64" ]]; then
        MUJOCO_ARCHIVE="mujoco-${MUJOCO_VERSION}-linux-x86_64.tar.gz"
    elif [[ "$ARCH" == "aarch64" ]]; then
        MUJOCO_ARCHIVE="mujoco-${MUJOCO_VERSION}-linux-aarch64.tar.gz"
    else
        echo "Unsupported architecture: $ARCH"; exit 1
    fi
    MUJOCO_URL="https://github.com/google-deepmind/mujoco/releases/download/${MUJOCO_VERSION}/${MUJOCO_ARCHIVE}"
    info "Downloading $MUJOCO_URL"
    wget -q --show-progress -O "/tmp/${MUJOCO_ARCHIVE}" "$MUJOCO_URL"
    tar -xzf "/tmp/${MUJOCO_ARCHIVE}" -C "$HOME/.mujoco"
    rm "/tmp/${MUJOCO_ARCHIVE}"
    info "MuJoCo extracted to $MUJOCO_DIR"
else
    info "MuJoCo $MUJOCO_VERSION already at $MUJOCO_DIR, skipping."
fi

# ─── 7. unitree_mujoco ────────────────────────────────────────────────────────
step "Building unitree_mujoco"
if [[ ! -d "$HOME/unitree_mujoco" ]]; then
    git clone https://github.com/unitreerobotics/unitree_mujoco.git "$HOME/unitree_mujoco"
else
    info "~/unitree_mujoco already exists, skipping clone."
fi

SIMULATE_DIR="$HOME/unitree_mujoco/simulate"
if [[ ! -f "$SIMULATE_DIR/build/unitree_mujoco" ]]; then
    # Link MuJoCo into the simulate directory as expected by its CMakeLists
    if [[ ! -L "$SIMULATE_DIR/mujoco" ]]; then
        ln -s "$MUJOCO_DIR" "$SIMULATE_DIR/mujoco"
    fi
    mkdir -p "$SIMULATE_DIR/build"
    cmake -S "$SIMULATE_DIR" -B "$SIMULATE_DIR/build" \
        -DCMAKE_PREFIX_PATH=/opt/unitree_robotics
    make -C "$SIMULATE_DIR/build" -j"$(nproc)"
    info "unitree_mujoco binary: $SIMULATE_DIR/build/unitree_mujoco"
else
    info "unitree_mujoco already built, skipping."
fi

# ─── 8. ROS2 workspace ────────────────────────────────────────────────────────
step "Setting up ros2_ws"
mkdir -p "$HOME/ros2_ws/src"

# Symlink g1_controller package into workspace
if [[ ! -e "$HOME/ros2_ws/src/g1_controller" ]]; then
    ln -s "$G1_DEV_DIR/g1_controller" "$HOME/ros2_ws/src/g1_controller"
    info "Linked g1_controller into ros2_ws/src/"
else
    info "g1_controller already linked, skipping."
fi

step "Building g1_controller"
source /opt/ros/humble/setup.bash
source "$HOME/unitree_ros2/cyclonedds_ws/install/setup.bash"
cd "$HOME/ros2_ws"
colcon build --symlink-install --packages-select g1_controller
cd "$G1_DEV_DIR"

# ─── 9. Shell environment ─────────────────────────────────────────────────────
step "Configuring shell environment"

# Detect shell and pick the right rc file and setup extension
CURRENT_SHELL="$(basename "$SHELL")"
if [[ "$CURRENT_SHELL" == "zsh" ]]; then
    RC_FILE="$HOME/.zshrc"
    SETUP_EXT="zsh"
else
    RC_FILE="$HOME/.bashrc"
    SETUP_EXT="bash"
fi

info "Shell: $CURRENT_SHELL  →  writing to $RC_FILE"

MARKER="# >>> g1_dev setup >>>"

if ! grep -q "$MARKER" "$RC_FILE"; then
    cat >> "$RC_FILE" << EOF

# >>> g1_dev setup >>>
source /opt/ros/humble/setup.${SETUP_EXT}
source \$HOME/unitree_ros2/cyclonedds_ws/install/setup.${SETUP_EXT}
source \$HOME/ros2_ws/install/setup.${SETUP_EXT}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# >>> end g1_dev setup >>>
EOF
    info "Added ROS2 + unitree sources to $RC_FILE"
else
    info "$RC_FILE already configured, skipping."
fi

# ─── Done ─────────────────────────────────────────────────────────────────────
echo ""
echo -e "${BOLD}${GREEN}Setup complete!${RESET}"
echo ""
echo "Next steps:"
echo "  1. Reload your shell:     source ~/.bashrc"
echo "  2. Start the sim:         ~/unitree_mujoco/simulate/build/unitree_mujoco"
echo "  3. Launch your controller: ros2 launch g1_controller g1_controller.launch.py"
echo ""
echo "To rebuild after changes:"
echo "  cd ~/ros2_ws && colcon build --symlink-install --packages-select g1_controller"
echo ""
