#!/usr/bin/env bash
# Install the optional Gazebo demonstration. Does not launch or control a drone.
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
MODULE_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
SITL_DIR="$MODULE_DIR/.sitl"
PLUGIN_DIR="$SITL_DIR/ardupilot_gazebo"
PLUGIN_COMMIT=082a0fe231f6e63bc8d1598f1cba461d9e2ea7f5
BINARY_SHA=011627d41dd95640c3aca02d45283474be48721c8b1bb7a4b234d38b69063482
BINARY_URL=https://firmware.ardupilot.org/Copter/stable-4.7.1/SITL_x86_64_linux_gnu/arducopter

die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }
trap 'printf "Setup stopped at line %s. Resolve the error and run setup.sh again.\n" "$LINENO" >&2' ERR

[[ -f /etc/os-release ]] || die "This setup requires Ubuntu 24.04."
# shellcheck source=/dev/null
source /etc/os-release
[[ "${ID:-}" == ubuntu ]] || die "This setup requires Ubuntu, found ${ID:-unknown}."
case "${VERSION_ID:-}" in
    24.04) ;;
    *) die "Supported Ubuntu version: 24.04 (Python 3.12 and matching Gazebo bindings); found ${VERSION_ID:-unknown}." ;;
esac
[[ "$(dpkg --print-architecture)" == amd64 ]] || die "The pinned SITL binary requires an amd64/x86_64 system."
[[ -n "${VERSION_CODENAME:-}" ]] || die "Ubuntu codename is unavailable."
[[ -f "$MODULE_DIR/requirements.txt" && -f "$MODULE_DIR/tools/run_gazebo.py" ]] ||
    die "Keep this script in modules/follow/simulation/gazebo/."

if (( EUID == 0 )); then
    AS_ROOT=()
else
    command -v sudo >/dev/null || die "Install sudo or run setup as root."
    AS_ROOT=(sudo)
fi

mkdir -p -- "$SITL_DIR/setup"
printf '\n[1/5] Installing Gazebo Harmonic and build dependencies for Ubuntu %s.\n' "$VERSION_ID"
"${AS_ROOT[@]}" apt-get update
"${AS_ROOT[@]}" apt-get install -y ca-certificates curl gnupg git cmake build-essential pkg-config python3-venv
curl --fail --location --retry 3 https://packages.osrfoundation.org/gazebo.gpg \
    --output "$SITL_DIR/setup/gazebo-download.gpg"
gpg --batch --yes --dearmor --output "$SITL_DIR/setup/gazebo-keyring.gpg" "$SITL_DIR/setup/gazebo-download.gpg"
gpg --batch --show-keys "$SITL_DIR/setup/gazebo-keyring.gpg" >/dev/null
"${AS_ROOT[@]}" install -m 0644 "$SITL_DIR/setup/gazebo-keyring.gpg" /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
printf 'deb [arch=amd64 signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable %s main\n' "$VERSION_CODENAME" > "$SITL_DIR/setup/gazebo-stable.list"
"${AS_ROOT[@]}" install -m 0644 "$SITL_DIR/setup/gazebo-stable.list" /etc/apt/sources.list.d/gazebo-stable.list
"${AS_ROOT[@]}" apt-get update
"${AS_ROOT[@]}" apt-get install -y \
    gz-harmonic libgz-sim8-dev rapidjson-dev libopencv-dev nlohmann-json3-dev \
    libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
    python3-gz-transport13 python3-gz-msgs10

printf '\n[2/5] Preparing pinned ArduPilot Gazebo plugin %s.\n' "$PLUGIN_COMMIT"
if [[ -e "$PLUGIN_DIR" ]]; then
    [[ -d "$PLUGIN_DIR/.git" ]] || die "$PLUGIN_DIR already exists but is not the expected Git checkout."
    actual_commit="$(git -C "$PLUGIN_DIR" rev-parse HEAD)"
    [[ "$actual_commit" == "$PLUGIN_COMMIT" ]] ||
        die "Existing plugin checkout is at $actual_commit, expected $PLUGIN_COMMIT. Preserve your checkout and choose the pinned revision manually; this script will not reset it."
    [[ -z "$(git -C "$PLUGIN_DIR" status --porcelain --untracked-files=no)" ]] ||
        die "Existing plugin checkout has tracked changes. Preserve or commit them before building the pinned version."
else
    git clone --no-checkout --depth 1 https://github.com/ArduPilot/ardupilot_gazebo.git "$PLUGIN_DIR"
    git -C "$PLUGIN_DIR" fetch --depth 1 origin "$PLUGIN_COMMIT"
    git -C "$PLUGIN_DIR" checkout --detach "$PLUGIN_COMMIT"
fi
export GZ_VERSION=harmonic
cmake -S "$PLUGIN_DIR" -B "$PLUGIN_DIR/build" -DCMAKE_BUILD_TYPE=RelWithDebInfo
build_jobs="${GEPARD_BUILD_JOBS:-2}"
[[ "$build_jobs" =~ ^[1-9][0-9]*$ ]] || die "GEPARD_BUILD_JOBS must be a positive integer."
cmake --build "$PLUGIN_DIR/build" --target ArduPilotPlugin --parallel "$build_jobs"
[[ -f "$PLUGIN_DIR/build/libArduPilotPlugin.so" ]] || die "The ArduPilot plugin library was not built."

printf '\n[3/5] Verifying ArduCopter 4.7.1 SITL binary.\n'
if [[ -e "$SITL_DIR/arducopter" ]]; then
    actual_sha="$(sha256sum "$SITL_DIR/arducopter")"
    actual_sha="${actual_sha%% *}"
    [[ "$actual_sha" == "$BINARY_SHA" ]] ||
        die "Existing .sitl/arducopter has SHA256 $actual_sha, expected $BINARY_SHA. It was not overwritten."
else
    curl --fail --location --retry 3 "$BINARY_URL" --output "$SITL_DIR/setup/arducopter.download"
    actual_sha="$(sha256sum "$SITL_DIR/setup/arducopter.download")"
    actual_sha="${actual_sha%% *}"
    [[ "$actual_sha" == "$BINARY_SHA" ]] ||
        die "The firmware archive serves SHA256 $actual_sha instead of the verified ArduCopter 4.7.1 binary. Nothing was installed. Verify the archive before changing this pin."
    install -m 0755 "$SITL_DIR/setup/arducopter.download" "$SITL_DIR/arducopter"
fi
chmod u+x "$SITL_DIR/arducopter"

printf '\n[4/5] Preparing the Linux Python environment.\n'
if [[ ! -e "$MODULE_DIR/.venv" ]]; then
    python3 -m venv "$MODULE_DIR/.venv"
fi
[[ -x "$MODULE_DIR/.venv/bin/python" ]] ||
    die ".venv exists but is not a usable Linux environment. Keep a Windows venv separately and create a Linux .venv for WSL."
"$MODULE_DIR/.venv/bin/python" -m pip install -r "$MODULE_DIR/requirements-vision.txt"
"$MODULE_DIR/.venv/bin/python" "$MODULE_DIR/tools/build_vision_geometry.py"
"$MODULE_DIR/.venv/bin/python" -c 'import sys; sys.path.append("/usr/lib/python3/dist-packages"); from gz.transport13 import Node; from gz.msgs10.pose_pb2 import Pose; import pymavlink; print("Python: MAVLink and Gazebo transport imports OK")'

printf '\n[5/5] Checking XML and local model resources.\n'
"$MODULE_DIR/.venv/bin/python" "$SCRIPT_DIR/validate_assets.py" --plugin-repo "$PLUGIN_DIR"

printf '\nReady. Run from the module folder:\n  .venv/bin/python tools/run_gazebo.py\n'
printf 'On Windows, double-click simulation/gazebo/run-demo.cmd. Close Gazebo or press Ctrl+C to stop this simulation.\n'

