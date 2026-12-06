#!/usr/bin/env bash
# Install ros-pyorbslam3 with RealSense D435i support on Ubuntu 22.04 (Humble)
# or 24.04 (Jazzy). Safe to re-run: every step checks before it changes anything.
#
#   bash install.sh [options]
#
# Options:
#   --ws DIR           colcon workspace (default: ~/ros_ws)
#   --branch NAME      ros-pyorbslam3 branch to check out (default: fix/node-continuity)
#   --repo URL         repository URL (default: https://github.com/Vulcan758/ros-pyorbslam3)
#   --vocab FILE       copy this ORBvoc.txt into the cache instead of downloading it
#   --domain-id N      also put `export ROS_DOMAIN_ID=N` in ~/.bashrc
#   --install-ros      install ROS 2 (desktop) first if it is missing
#   --no-realsense     skip the RealSense driver and udev rules
#   --no-bashrc        do not add the source lines to ~/.bashrc
#   --skip-system      skip every step that needs sudo (apt, udev, rosdep init)
#   -h, --help         show this help
#
# After it finishes, open a new terminal (or `source ~/.bashrc`) and run e.g.
#   ros2 launch pyorbslam3_ros d435i.launch.py sensor:=stereo_imu start_camera:=true rviz:=true

set -euo pipefail

WS="$HOME/ros_ws"
BRANCH="fix/node-continuity"
REPO="https://github.com/Vulcan758/ros-pyorbslam3"
VOCAB=""
DOMAIN_ID=""
INSTALL_ROS=0
REALSENSE=1
BASHRC=1
SYSTEM=1
UDEV_URL="https://raw.githubusercontent.com/IntelRealSense/librealsense/v2.56.5/config/99-realsense-libusb.rules"
UDEV_FILE="/etc/udev/rules.d/99-realsense-libusb.rules"
PYORBSLAM3_MIN="0.1.3"

usage() { sed -n '2,/^$/p' "$0" | sed 's/^# \{0,1\}//'; exit "${1:-0}"; }

while [ $# -gt 0 ]; do
    case "$1" in
        --ws) WS="$2"; shift 2 ;;
        --branch) BRANCH="$2"; shift 2 ;;
        --repo) REPO="$2"; shift 2 ;;
        --vocab) VOCAB="$2"; shift 2 ;;
        --domain-id) DOMAIN_ID="$2"; shift 2 ;;
        --install-ros) INSTALL_ROS=1; shift ;;
        --no-realsense) REALSENSE=0; shift ;;
        --no-bashrc) BASHRC=0; shift ;;
        --skip-system) SYSTEM=0; shift ;;
        -h|--help) usage 0 ;;
        *) echo "unknown option: $1" >&2; usage 1 ;;
    esac
done

step() { printf '\n\033[1;34m==> %s\033[0m\n' "$*"; }
ok()   { printf '    \033[32mok\033[0m  %s\n' "$*"; }
warn() { printf '    \033[33m!!\033[0m  %s\n' "$*"; }
die()  { printf '\033[31merror:\033[0m %s\n' "$*" >&2; exit 1; }

# --- platform --------------------------------------------------------------------
step "Checking platform"
[ "$(id -u)" -ne 0 ] || die "run as your normal user, not root (sudo is used where needed)"
[ "$(uname -m)" = "x86_64" ] || die "pyorbslam3 wheels are x86_64 only; this is $(uname -m)"
. /etc/os-release
case "${VERSION_ID:-}" in
    22.04) DISTRO=humble; PIP_EXTRA=() ;;
    24.04) DISTRO=jazzy;  PIP_EXTRA=(--break-system-packages) ;;
    *) die "Ubuntu 22.04 or 24.04 required; this is ${PRETTY_NAME:-unknown}" ;;
esac
ok "${PRETTY_NAME}, ROS 2 ${DISTRO}"
if [ "$SYSTEM" -eq 1 ]; then
    sudo -v || die "sudo is needed for apt and udev (or use --skip-system)"
fi

# --- ROS 2 -------------------------------------------------------------------------
step "ROS 2 ${DISTRO}"
if [ -f "/opt/ros/${DISTRO}/setup.bash" ]; then
    ok "found /opt/ros/${DISTRO}"
elif [ "$INSTALL_ROS" -eq 1 ] && [ "$SYSTEM" -eq 1 ]; then
    sudo apt-get update
    sudo apt-get install -y software-properties-common curl
    sudo add-apt-repository -y universe
    ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
          | grep -F '"tag_name"' | awk -F'"' '{print $4}')
    [ -n "$ver" ] || die "could not look up the ros-apt-source release"
    deb=$(mktemp --suffix=.deb)
    curl -fsSL -o "$deb" \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${VERSION_CODENAME}_all.deb"
    sudo dpkg -i "$deb"; rm -f "$deb"
    sudo apt-get update
    sudo apt-get install -y "ros-${DISTRO}-desktop"
    ok "installed ros-${DISTRO}-desktop"
else
    die "ROS 2 ${DISTRO} not found in /opt/ros. Re-run with --install-ros, or install it first."
fi
# ROS setup scripts reference unset variables
set +u; . "/opt/ros/${DISTRO}/setup.bash"; set -u

# --- apt packages --------------------------------------------------------------------
if [ "$SYSTEM" -eq 1 ]; then
    step "apt packages"
    pkgs=(git curl python3-pip python3-colcon-common-extensions python3-rosdep
          libgl1 libegl1 libopengl0 libsm6)
    [ "$REALSENSE" -eq 1 ] && pkgs+=("ros-${DISTRO}-realsense2-camera")
    missing=()
    for p in "${pkgs[@]}"; do
        dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "install ok installed" || missing+=("$p")
    done
    if [ ${#missing[@]} -gt 0 ]; then
        sudo apt-get update
        sudo apt-get install -y "${missing[@]}"
        ok "installed: ${missing[*]}"
    else
        ok "all present"
    fi
fi

# --- udev rules ----------------------------------------------------------------------
if [ "$SYSTEM" -eq 1 ] && [ "$REALSENSE" -eq 1 ]; then
    step "RealSense udev rules (IMU access without root)"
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
fi

# --- pyorbslam3 ----------------------------------------------------------------------
step "pyorbslam3 (ORB-SLAM3 wheel)"
have=$(python3 -c "import importlib.metadata as m; print(m.version('pyorbslam3'))" 2>/dev/null || true)
if [ -n "$have" ] && python3 -c "import sys
a, b = [[int(x) for x in v.split('.')[:3]] for v in sys.argv[1:]]
sys.exit(0 if a >= b else 1)" "$have" "$PYORBSLAM3_MIN"; then
    ok "pyorbslam3 ${have} already installed"
else
    python3 -m pip install --user "${PIP_EXTRA[@]}" "pyorbslam3>=${PYORBSLAM3_MIN}"
    ok "installed pyorbslam3 $(python3 -c "import importlib.metadata as m; print(m.version('pyorbslam3'))")"
fi
python3 -c "import pyorbslam3" || die "pyorbslam3 is installed but does not import"

# --- ORB vocabulary --------------------------------------------------------------------
step "ORB vocabulary"
if [ -n "$VOCAB" ]; then
    [ -f "$VOCAB" ] || die "--vocab: no such file: $VOCAB"
    cache="${PYORBSLAM3_CACHE:-${XDG_CACHE_HOME:-$HOME/.cache}/pyorbslam3}"
    mkdir -p "$cache"
    cp -f "$VOCAB" "$cache/ORBvoc.txt"
    ok "copied to $cache/ORBvoc.txt"
else
    path=$(python3 -c "import pyorbslam3; print(pyorbslam3.vocabulary_path())")
    ok "$path ($(du -h "$path" | cut -f1))"
fi

# --- source code -----------------------------------------------------------------------
step "ros-pyorbslam3 (${BRANCH}) in ${WS}/src"
src="$WS/src/ros-pyorbslam3"
mkdir -p "$WS/src"
if [ -d "$src/.git" ]; then
    if [ -n "$(git -C "$src" status --porcelain)" ]; then
        warn "$src has local changes; leaving it as it is"
    else
        git -C "$src" fetch --quiet origin
        git -C "$src" checkout --quiet "$BRANCH"
        git -C "$src" pull --quiet --ff-only origin "$BRANCH"
        ok "updated to $(git -C "$src" log --oneline -1)"
    fi
elif [ -e "$src" ]; then
    die "$src exists but is not a git checkout"
else
    git clone --quiet -b "$BRANCH" "$REPO" "$src"
    ok "cloned $(git -C "$src" log --oneline -1)"
fi

# --- rosdep ------------------------------------------------------------------------------
step "rosdep"
if [ ! -d /etc/ros/rosdep/sources.list.d ] && [ "$SYSTEM" -eq 1 ]; then
    sudo rosdep init
fi
if [ ! -d /etc/ros/rosdep/sources.list.d ]; then
    warn "rosdep is not initialised (--skip-system); not checking ROS dependencies"
else
    rosdep update --rosdistro "$DISTRO" >/dev/null
    # pyorbslam3 comes from pip above; its rosdep key is not in rosdistro
    if [ "$SYSTEM" -eq 1 ]; then
        rosdep install --from-paths "$WS/src" --ignore-src -y --rosdistro "$DISTRO" \
            --skip-keys python3-pyorbslam3-pip
    else
        rosdep check --from-paths "$WS/src" --ignore-src --rosdistro "$DISTRO" \
            --skip-keys python3-pyorbslam3-pip || die "missing dependencies; run without --skip-system"
    fi
    ok "dependencies satisfied"
fi

# --- build -------------------------------------------------------------------------------
step "colcon build"
log="$WS/log/install_build.log"
mkdir -p "$WS/log"
if ! (cd "$WS" && colcon build --packages-up-to pyorbslam3_ros) >"$log" 2>&1; then
    tail -n 40 "$log"
    die "colcon build failed (full output: $log)"
fi
tail -n 2 "$log" | sed 's/^/    /'
set +u; . "$WS/install/setup.bash"; set -u
ros2 pkg prefix pyorbslam3_ros >/dev/null || die "build finished but pyorbslam3_ros is not found"
ok "pyorbslam3_ros installed in $WS/install"

# --- ~/.bashrc ----------------------------------------------------------------------------
if [ "$BASHRC" -eq 1 ]; then
    step "~/.bashrc"
    begin="# >>> ros-pyorbslam3 >>>"; end="# <<< ros-pyorbslam3 <<<"
    block="$begin
source /opt/ros/${DISTRO}/setup.bash
source ${WS}/install/setup.bash"
    [ -n "$DOMAIN_ID" ] && block="$block
export ROS_DOMAIN_ID=${DOMAIN_ID}"
    block="$block
$end"
    touch "$HOME/.bashrc"
    if grep -qF "$begin" "$HOME/.bashrc"; then
        # replace the existing block
        python3 - "$HOME/.bashrc" "$begin" "$end" "$block" <<'EOF'
import re, sys
path, begin, end, block = sys.argv[1:]
s = open(path).read()
s = re.sub(re.escape(begin) + r'.*?' + re.escape(end), lambda _: block, s, flags=re.S)
open(path, 'w').write(s)
EOF
        ok "updated the ros-pyorbslam3 block"
    else
        printf '\n%s\n' "$block" >> "$HOME/.bashrc"
        ok "added the ros-pyorbslam3 block"
    fi
fi

# --- camera check ------------------------------------------------------------------------
if [ "$REALSENSE" -eq 1 ]; then
    step "RealSense camera"
    yaml="$WS/src/ros-pyorbslam3/pyorbslam3_ros/config/orbslam3/d435i_stereo_imu.yaml"
    want=$(grep -oE 'SN [0-9]+' "$yaml" | head -1 | cut -d' ' -f2 || true)
    if ! command -v rs-enumerate-devices >/dev/null; then
        warn "rs-enumerate-devices not found; skipping the camera check"
    elif ! lsusb 2>/dev/null | grep -qi "8086:0b3a"; then
        warn "no D435i plugged in; skipping the camera check"
    else
        sn=$(timeout 20 rs-enumerate-devices -s 2>/dev/null | grep -i 'D435I' \
             | grep -oE '\b[0-9]{9,}\b' | head -1 || true)
        speed=$(lsusb -t 2>/dev/null | grep -m1 -i "Class=Video" | grep -oE '[0-9]+M$' || true)
        if [ -z "$sn" ]; then
            warn "D435i found by lsusb but not by librealsense; replug it (udev rules apply on replug)"
        elif [ -n "$want" ] && [ "$sn" != "$want" ]; then
            warn "camera SN $sn, but the bundled d435i_*.yaml are calibrated for SN $want."
            warn "read this camera's calibration with 'rs-enumerate-devices -c' and update them."
        else
            ok "D435i SN $sn matches the bundled calibration"
        fi
        case "$speed" in
            5000M|10000M) ok "USB 3 link ($speed)" ;;
            480M) warn "USB 2 link (480M): stereo_imu works, RGB-D may drop frames; use a USB 3 cable/port" ;;
        esac
    fi
fi

step "Done"
echo "    Open a new terminal (or: source ~/.bashrc), then:"
echo "    ros2 launch pyorbslam3_ros d435i.launch.py sensor:=stereo_imu start_camera:=true rviz:=true"
echo "    Inertial modes: keep the camera moving for the first ~15-20 s after tracking starts."
