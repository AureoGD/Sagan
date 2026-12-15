#!/bin/bash
# Prepares a PC to run the Sagan simulation: checks everything it needs and
# installs what is missing, in the right order. Safe to run again at any time.
#
#   ./setup_pc.sh            check, ask once, install what is missing, build, test
#   ./setup_pc.sh --check    only check: changes nothing
#   ./setup_pc.sh --yes      do not ask
#   ./setup_pc.sh --no-test  skip the simulator test at the end
#   ./setup_pc.sh --no-bashrc  do not add the "source" lines to ~/.bashrc
#
# Run it as your normal user (it calls sudo itself), from any folder: the
# workspace is the folder this file is in.
#
# Order: 1 system  2 ROS 2 Humble  3 ROS packages (from the package.xml files)
#        4 MuJoCo and Python  5 build  6 ~/.bashrc  7 simulator test

ROS=/opt/ros/humble
MUJOCO_VERSION=3.17.0     # version this workspace was tested with
SCIPY_VERSION=1.15.3      # only installed if Ubuntu's scipy does not load
PY=/usr/bin/python3       # ROS 2 Humble works only with Ubuntu's own Python 3.10
WS="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PACKAGES="swerve_msgs swerve_description swerve_hardware swerve_controller swerve_mujoco swerve_bringup swerve_navigation"

CHECK=0 YES=0 TEST=1 BASHRC=1
for a in "$@"; do
  case "$a" in
    --check) CHECK=1 ;;
    --yes|-y) YES=1 ;;
    --no-test) TEST=0 ;;
    --no-bashrc) BASHRC=0 ;;
    -h|--help) sed -n '2,15s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *) echo "unknown option: $a (see --help)"; exit 2 ;;
  esac
done

if [ -t 1 ]; then R=$'\e[31m' G=$'\e[32m' Y=$'\e[33m' B=$'\e[1m' N=$'\e[0m'; else R= G= Y= B= N=; fi
MISSING=0
step() { echo; echo "${B}== $*${N}"; }
ok()   { echo "  ${G}[ok]${N}      $*"; }
miss() { echo "  ${Y}[missing]${N} $*"; MISSING=$((MISSING + 1)); }
warn() { echo "  ${Y}[warning]${N} $*"; }
die()  { echo "  ${R}[error]${N}   $*"; exit 1; }
run()  { echo "  + $*"; "$@" || die "failed: $*"; }
source_ros() { [ -f "$ROS/setup.bash" ] && source "$ROS/setup.bash"; }

# --- checks (each returns 0 when fine) ---
has_deb()  { dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q "install ok installed"; }
TOOLS="build-essential cmake git curl python3-pip"
tools_missing() { for p in $TOOLS; do has_deb "$p" || echo "$p"; done; }
has_rosdep() { command -v rosdep >/dev/null && [ -f /etc/ros/rosdep/sources.list.d/20-default.list ]; }
has_ros_source() { apt-cache show ros-humble-desktop >/dev/null 2>&1; }
deps_ok() { # every dependency written in the package.xml files
  ( source_ros; cd "$WS" && rosdep check --from-paths src --ignore-src --rosdistro humble ) >/tmp/sagan_rosdep.$$ 2>&1
  local r=$?; DEPS_OUT="$(cat /tmp/sagan_rosdep.$$)"; rm -f /tmp/sagan_rosdep.$$; return $r
}
has_mujoco() {
  "$PY" - 2>/dev/null <<'PYEOF'
import glob, os, sys, mujoco
d = os.path.dirname(mujoco.__file__)
sys.exit(not (os.path.exists(d + "/include/mujoco/mujoco.h") and glob.glob(d + "/libmujoco.so*")))
PYEOF
}
python_ok() { # plan_route.py needs these; Ubuntu's scipy breaks with pip's numpy 2
  "$PY" -c "import numpy, yaml; from PIL import Image; from scipy import ndimage; from scipy.sparse.csgraph import dijkstra" >/dev/null 2>&1
}
moved_build() { # build made in another folder (workspace copied, not cloned)
  local f h
  for f in "$WS"/build/*/CMakeCache.txt; do
    [ -f "$f" ] || continue
    h="$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$f")"
    case "$h" in "$WS"/*) ;; *) echo "$h"; return 0 ;; esac
  done
  return 1
}
built() {
  local p
  for p in $PACKAGES; do [ -f "$WS/install/$p/share/$p/package.xml" ] || return 1; done
  ! ( source_ros; ldd "$WS/install/swerve_mujoco/lib/swerve_mujoco/swerve_mujoco_node" 2>&1 ) | grep -q "not found"
}
RC_ROS="source $ROS/setup.bash"
RC_WS="source \"$WS/install/setup.bash\""
rc_has() { grep -qF "$1" "$HOME/.bashrc" 2>/dev/null; }

# --- 1. things the script cannot install: stop early ---
step "1. System"
[ "$(id -u)" -ne 0 ] || die "run it as your normal user, without sudo"
. /etc/os-release
[ "$VERSION_ID" = "22.04" ] && [ "$ID" = "ubuntu" ] \
  || die "this PC has $PRETTY_NAME. ROS 2 Humble packages need Ubuntu 22.04."
ok "$PRETTY_NAME"
case "$(uname -m)" in
  x86_64|aarch64) ok "processor $(uname -m)" ;;
  *) die "processor $(uname -m): no ROS 2 Humble and MuJoCo packages" ;;
esac
[ -d "$WS/src/swerve_mujoco" ] || die "$WS/src/swerve_mujoco not found: keep this file in the workspace folder"
ok "workspace $WS"
case "$WS" in *" "*) die "the workspace path has a space: move it, colcon and CMake can fail there" ;; esac
[ -w "$WS" ] || die "no write permission in $WS"
FREE=$(df -Pk "$WS" | awk 'NR==2{print int($4/1048576)}')
[ "$FREE" -ge 8 ] && ok "free disk: $FREE GB" || warn "free disk: $FREE GB (8 GB or more advised)"
CORES=$(nproc); MEM=$(awk '/MemTotal/{print int($2/1048576+0.5)}' /proc/meminfo)
if [ "$CORES" -ge 4 ] && [ "$MEM" -ge 8 ]; then ok "$CORES cores, $MEM GB memory"
else warn "$CORES cores, $MEM GB memory: simulator + Nav2 + SLAM may not keep up (4 cores, 8 GB advised)"; fi
if [ -n "$CONDA_PREFIX" ] || [ -n "$VIRTUAL_ENV" ]; then
  die "a conda or virtualenv environment is active (${CONDA_PREFIX:-$VIRTUAL_ENV}). Run 'conda deactivate' or 'deactivate' first: ROS 2 needs Ubuntu's Python."
fi
[ -n "$ROS_DISTRO" ] && [ "$ROS_DISTRO" != humble ] && die "ROS '$ROS_DISTRO' is loaded in this terminal: remove it from ~/.bashrc and open a new one"
[ "$(command -v python3)" = "$PY" ] && ok "python3 is $PY" \
  || die "python3 is $(command -v python3), not $PY: fix PATH (pyenv, conda?)"
[ -n "$DISPLAY$WAYLAND_DISPLAY" ] && ok "graphical session (viewer and RViz can open)" \
  || warn "no graphical session: only headless:=true rviz:=false works here"

# --- what is missing ---
step "2-6. Software"
T="$(tools_missing | xargs)"
[ -z "$T" ] && ok "build tools" || miss "build tools: $T"
[ -f "$ROS/setup.bash" ] && has_deb ros-humble-desktop && ok "ROS 2 Humble desktop" || miss "ROS 2 Humble desktop"
command -v colcon >/dev/null && ok "colcon" || miss "colcon (ros-dev-tools)"
has_rosdep && ok "rosdep" || miss "rosdep"
if has_rosdep && [ -f "$ROS/setup.bash" ]; then
  if deps_ok; then ok "ROS packages (Nav2, slam_toolbox, ros2_control, ...)"
  else miss "ROS packages:"; echo "$DEPS_OUT" | sed 's/^/              /'; fi
else miss "ROS packages (Nav2, slam_toolbox, ros2_control, ...)"; fi
if has_mujoco; then
  V="$("$PY" -c 'import mujoco; print(mujoco.__version__)')"
  [ "$V" = "$MUJOCO_VERSION" ] && ok "MuJoCo $V" || warn "MuJoCo $V (tested with $MUJOCO_VERSION): kept"
else miss "MuJoCo $MUJOCO_VERSION (pip)"; fi
python_ok && ok "Python: numpy, scipy, PIL, yaml" || miss "Python: numpy, scipy, PIL or yaml missing, or scipy does not match numpy"
OLD="$(moved_build)" && miss "build/ was made in another folder ($OLD): build/, install/ and log/ must be remade"
if [ -z "$OLD" ] && built; then ok "workspace is built"; else miss "workspace is not built"; fi
if [ "$BASHRC" = 1 ]; then
  rc_has "$ROS/setup.bash" && ok "~/.bashrc loads ROS 2" || miss "~/.bashrc does not load ROS 2"
  rc_has "$WS/install/setup.bash" && ok "~/.bashrc loads this workspace" || miss "~/.bashrc does not load this workspace"
fi

if [ "$CHECK" = 1 ]; then
  echo
  [ "$MISSING" = 0 ] && { echo "${G}Everything is installed.${N}"; exit 0; }
  echo "${Y}$MISSING item(s) missing.${N} Run ./setup_pc.sh to install them."; exit 1
fi
if [ "$MISSING" -gt 0 ] && [ "$YES" = 0 ]; then
  echo
  has_deb ros-humble-desktop || echo "ROS 2 is missing: its install also updates all Ubuntu packages (apt upgrade), as the ROS 2 docs ask. Several GB, can take long."
  read -r -p "Install the $MISSING missing item(s) and build? Uses sudo and the internet. [y/N] " ans
  case "$ans" in y|Y|yes|s|S|sim) ;; *) echo "Nothing changed."; exit 1 ;; esac
fi

# --- 2. ROS 2 Humble (docs.ros.org/en/humble, Ubuntu deb packages) ---
step "2. Build tools and ROS 2 Humble"
APT="sudo DEBIAN_FRONTEND=noninteractive apt-get"
T="$(tools_missing | xargs)"
if [ -n "$T" ]; then run $APT update; run $APT install -y $T; fi
if ! has_deb ros-humble-desktop || ! command -v colcon >/dev/null || ! command -v rosdep >/dev/null; then
  if ! has_ros_source; then
    run $APT install -y software-properties-common locales
    run sudo add-apt-repository -y universe
    locale -a | grep -qi "utf-\?8" || run sudo locale-gen en_US.UTF-8
    REPO=https://github.com/ros-infrastructure/ros-apt-source/releases
    V="$(curl -fsSL -o /dev/null -w '%{url_effective}' "$REPO/latest")"; V="${V##*/}"
    [ -n "$V" ] || die "could not reach github.com for the ROS 2 package source"
    DEB="$(mktemp -d)/ros2-apt-source.deb"
    run curl -fL -o "$DEB" "$REPO/download/$V/ros2-apt-source_$V.jammy_all.deb"
    run sudo dpkg -i "$DEB"
  fi
  run $APT update
  run $APT upgrade -y     # the ROS 2 docs ask for an updated Ubuntu 22.04 first
  run $APT install -y ros-humble-desktop ros-dev-tools
fi
ok "ROS 2 Humble"

# --- 3. dependencies listed in src/*/package.xml ---
step "3. ROS packages of this workspace"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || run sudo rosdep init
if ! deps_ok; then
  run $APT update
  run rosdep update --rosdistro humble
  source_ros
  ( cd "$WS" && rosdep install --from-paths src --ignore-src --rosdistro humble -y ) || die "rosdep install failed (see above)"
  deps_ok || die "still missing: $DEPS_OUT"
fi
ok "all dependencies"

# --- 4. MuJoCo: before the build, CMake takes its library from the Python package ---
step "4. MuJoCo and Python"
has_mujoco || run "$PY" -m pip install --user "mujoco==$MUJOCO_VERSION"
has_mujoco || die "MuJoCo installed but not usable: '$PY -c \"import mujoco\"' shows why"
python_ok || run "$PY" -m pip install --user "scipy==$SCIPY_VERSION"
python_ok || die "numpy/scipy do not load: '$PY -c \"from scipy import ndimage\"' shows why"
ok "MuJoCo, numpy, scipy"

# --- 5. build ---
step "5. Build"
if moved_build >/dev/null; then
  echo "  build/, install/ and log/ come from another folder: removing them (colcon makes them again)"
  run rm -rf "$WS/build" "$WS/install" "$WS/log"
fi
source_ros
( cd "$WS" && colcon build --symlink-install ) || die "build failed (see above)"
built || die "the build ended but packages or libraries are missing in $WS/install"
ok "built in $WS/install"

# --- 6. ~/.bashrc ---
if [ "$BASHRC" = 1 ]; then
  step "6. ~/.bashrc"
  rc_has "$ROS/setup.bash" || { echo "$RC_ROS" >> "$HOME/.bashrc"; echo "  added: $RC_ROS"; }
  rc_has "$WS/install/setup.bash" || { echo "$RC_WS" >> "$HOME/.bashrc"; echo "  added: $RC_WS"; }
  OTHER="$(grep -nE '^[^#]*(source|\.) .*install/(local_)?setup\.bash' "$HOME/.bashrc" | grep -vF "$WS/install")"
  [ -n "$OTHER" ] && warn "other workspaces are loaded too; another copy of Sagan there would get mixed in:" && echo "$OTHER" | sed 's/^/              /'
  ok "new terminals load ROS 2 and this workspace"
fi

# --- 7. simulator + Nav2 for half a minute, no windows ---
if [ "$TEST" = 1 ]; then
  step "7. Simulator test (no windows, about 1 minute)"
  source "$WS/install/setup.bash"
  export ROS_DOMAIN_ID=78      # apart from any robot or simulator in use
  LOG="$(mktemp /tmp/sagan_test_XXXX.log)"
  setsid ros2 launch swerve_navigation navigation.launch.py world:=trek1 headless:=true rviz:=false >"$LOG" 2>&1 &
  PID=$!
  stop_test() { kill -INT -- -$PID 2>/dev/null; for _ in $(seq 20); do kill -0 -- -$PID 2>/dev/null || return; sleep 0.5; done; kill -KILL -- -$PID 2>/dev/null; }
  trap stop_test EXIT
  trap 'exit 130' INT TERM
  "$PY" - <<'PYEOF'
import sys, time, rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node("sagan_setup_test"); got = {}
def sub(t, name, what, qos=qos_profile_sensor_data):
    n.create_subscription(t, name, lambda m: got.__setitem__(what, m), qos)
sub(Clock, "/clock", "simulator clock")
sub(Odometry, "/swerve/ground_truth", "simulated robot")
sub(LaserScan, "/scan", "lidar scan")
sub(Odometry, "/odometry/filtered", "odometry (EKF)")
sub(OccupancyGrid, "/map", "SLAM map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
nav = ActionClient(n, NavigateToPose, "navigate_to_pose")
want = ["simulator clock", "simulated robot", "lidar scan", "odometry (EKF)", "SLAM map"]
end = time.time() + 90
while time.time() < end and not (all(w in got for w in want) and nav.server_is_ready()):
    rclpy.spin_once(n, timeout_sec=0.1)
bad = [w for w in want if w not in got] + ([] if nav.server_is_ready() else ["Nav2"])
for w in want + ["Nav2"]:
    print(f"  {'[error]  ' if w in bad else '[ok]     '} {w}")
if "simulated robot" not in bad:
    pub = n.create_publisher(Twist, "/cmd_vel", 10); c = Twist(); c.linear.x = 0.3
    stamp = lambda: got["simulator clock"].clock.sec + got["simulator clock"].clock.nanosec * 1e-9
    x0 = got["simulated robot"].pose.pose.position.x; w0 = time.time()
    s0 = stamp() if "simulator clock" in got else 0.0
    while time.time() - w0 < 4.0:
        pub.publish(c); rclpy.spin_once(n, timeout_sec=0.05)
    dx = got["simulated robot"].pose.pose.position.x - x0
    print(f"  {'[ok]     ' if dx > 0.3 else '[error]  '} the robot drives: {dx:.2f} m in 4 s at 0.3 m/s")
    if dx <= 0.3: bad.append("driving")
    if "simulator clock" in got:
        f = (stamp() - s0) / (time.time() - w0)
        print(f"  {'[ok]     ' if f > 0.9 else '[warning]'} simulator speed: {100 * f:.0f} % of real time")
sys.exit(bool(bad))
PYEOF
  RES=$?
  stop_test; trap - EXIT INT TERM
  [ "$RES" = 0 ] || die "the simulator test failed. Log: $LOG"
  rm -f "$LOG"
fi

echo
echo "${G}${B}Ready.${N} Open a new terminal and run:"
[ "$BASHRC" = 1 ] || { echo "  $RC_ROS"; echo "  $RC_WS"; }
cat <<'MSG'
  ros2 launch swerve_navigation navigation.launch.py world:=trek1     # simulator + Nav2 + RViz
  ros2 run teleop_twist_keyboard teleop_twist_keyboard                # in another terminal

Two PCs on the same network share ROS topics: the keyboard of one would also
drive the robot of the other. Give each PC its own number in ~/.bashrc:
  export ROS_DOMAIN_ID=5      # 0 to 101, different on each PC
MSG
