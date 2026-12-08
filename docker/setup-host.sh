#!/usr/bin/env bash
# One-time host setup for running ros-pyorbslam3 with Docker Compose.
#
#   bash docker/setup-host.sh [--install-docker] [--data DIR] [--domain-id N]
#
#   --install-docker   install Docker and the compose plugin from Ubuntu's archive
#                      (docker.io, docker-compose-v2) and add you to the docker group
#   --data DIR         folder with your bags; mounted read-only at /data (default ./data)
#   --domain-id N      ROS_DOMAIN_ID for the containers (default 0)
#
# It installs the RealSense udev rules (so the camera works without root), creates
# results/ and writes .env next to compose.yaml with your user and group ids. Values
# already in .env are kept unless you pass them again. Safe to re-run.
set -euo pipefail
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ENV_FILE="$ROOT/.env"
UDEV_URL="https://raw.githubusercontent.com/IntelRealSense/librealsense/v2.56.5/config/99-realsense-libusb.rules"
UDEV_FILE="/etc/udev/rules.d/99-realsense-libusb.rules"
INSTALL_DOCKER=0
declare -A SET=()

while [ $# -gt 0 ]; do
    case "$1" in
        --install-docker) INSTALL_DOCKER=1; shift ;;
        --data) SET[DATA_DIR]=$(cd "$2" && pwd); shift 2 ;;
        --domain-id) SET[ROS_DOMAIN_ID]=$2; shift 2 ;;
        -h|--help) sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "unknown option: $1 (see --help)" >&2; exit 1 ;;
    esac
done

step() { printf '\n\033[1;34m==> %s\033[0m\n' "$*"; }
ok()   { printf '    \033[32mok\033[0m  %s\n' "$*"; }
warn() { printf '    \033[33m!!\033[0m  %s\n' "$*"; }
die()  { printf '\033[31merror:\033[0m %s\n' "$*" >&2; exit 1; }

[ "$(id -u)" -ne 0 ] || die "run as your normal user, not root (sudo is used where needed)"
[ "$(uname -m)" = "x86_64" ] || die "the image is x86_64 only; this is $(uname -m)"

# --- Docker ------------------------------------------------------------------------
step "Docker"
if [ "$INSTALL_DOCKER" -eq 1 ] && ! { command -v docker >/dev/null && docker compose version >/dev/null 2>&1; }; then
    sudo apt-get update
    sudo apt-get install -y docker.io docker-compose-v2
    sudo systemctl enable --now docker
    ok "installed $(docker --version)"
fi
command -v docker >/dev/null || die "Docker is not installed; re-run with --install-docker"
docker compose version >/dev/null 2>&1 || die "the docker compose plugin is missing; re-run with --install-docker"
ok "$(docker --version | cut -d, -f1), compose $(docker compose version --short)"
if ! id -nG | tr ' ' '\n' | grep -qx docker; then
    if [ "$INSTALL_DOCKER" -eq 1 ]; then
        sudo usermod -aG docker "$USER"
        warn "added you to the docker group: log out and back in (or run 'newgrp docker') before using docker"
    else
        warn "you are not in the docker group; use sudo with docker, or: sudo usermod -aG docker \$USER (then log in again)"
    fi
fi

# --- udev rules ----------------------------------------------------------------------
step "RealSense udev rules"
tmp=$(mktemp)
curl -fsSL -o "$tmp" "$UDEV_URL"
if [ -f "$UDEV_FILE" ] && cmp -s "$tmp" "$UDEV_FILE"; then
    ok "already installed"
else
    sudo install -m 0644 "$tmp" "$UDEV_FILE"
    sudo udevadm control --reload-rules
    sudo udevadm trigger
    ok "installed $UDEV_FILE (unplug and replug the camera)"
fi
rm -f "$tmp"

# --- .env ------------------------------------------------------------------------------
step ".env"
gid_of() { getent group "$1" | cut -d: -f3; }
defaults=(
    "PUID=$(id -u)"
    "PGID=$(id -g)"
    "VIDEO_GID=$(gid_of video || true)"
    "RENDER_GID=$(gid_of render || gid_of video || true)"
    "ROS_DOMAIN_ID=0"
    "DATA_DIR=./data"
    "RESULTS_DIR=./results"
)
touch "$ENV_FILE"
for kv in "${defaults[@]}"; do
    key=${kv%%=*}
    if [ -n "${SET[$key]:-}" ]; then
        val=${SET[$key]}
    elif grep -q "^$key=" "$ENV_FILE"; then
        continue
    else
        val=${kv#*=}
    fi
    if grep -q "^$key=" "$ENV_FILE"; then
        sed -i "s|^$key=.*|$key=$val|" "$ENV_FILE"
    else
        echo "$key=$val" >> "$ENV_FILE"
    fi
done
sed 's/^/    /' "$ENV_FILE"

data=$(grep '^DATA_DIR=' "$ENV_FILE" | cut -d= -f2-)
results=$(grep '^RESULTS_DIR=' "$ENV_FILE" | cut -d= -f2-)
(cd "$ROOT" && mkdir -p "$data" "$results")
ok "data: $data   results: $results"

# --- display ---------------------------------------------------------------------------
step "Display"
if [ -z "${DISPLAY:-}" ]; then
    warn "no DISPLAY (SSH session?): run with RVIZ=false, or from a terminal on the desktop"
elif [ -z "${XAUTHORITY:-}" ] && [ ! -f "$HOME/.Xauthority" ]; then
    warn "XAUTHORITY is not set; if RViz cannot open a window, run: xhost +SI:localuser:$USER"
else
    ok "DISPLAY=$DISPLAY (containers run as you, so no xhost change is needed)"
fi

# --- camera ------------------------------------------------------------------------------
step "RealSense camera"
if lsusb 2>/dev/null | grep -qi "8086:0b3a"; then
    speed=$(lsusb -t 2>/dev/null | grep -m1 -i "Class=Video" | grep -oE '[0-9]+M$' || true)
    case "$speed" in
        5000M|10000M) ok "D435i on a USB 3 link ($speed)" ;;
        480M) warn "D435i on a USB 2 link: stereo_imu works, RGB-D may drop frames; use a USB 3 port" ;;
        *) ok "D435i found" ;;
    esac
else
    warn "no D435i plugged in (only needed for 'docker compose up live')"
fi

step "Done"
cat <<EOF
    cd $ROOT
    docker compose pull shell        # or build it here: docker compose build shell
    docker compose up live           # D435i: live SLAM + RViz (SENSOR=stereo|rgbd_imu|rgbd to change)
    BAG=<folder in DATA_DIR> docker compose up bag
    docker compose exec live save_trajectory myrun    # writes results/myrun_*.tum
EOF
