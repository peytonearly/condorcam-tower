
    
  
#!/usr/bin/env bash
set -euo pipefail

# =============================================================================
# install_service.sh
#
# Installs/updates the tower systemd service, and optionally ensures pigpiod is
# installed + enabled (including a source-build fallback if APT has no pigpio).
#
# Usage:
#   sudo ./deploy/install_service.sh --enable-pigpiod
#   sudo ./deploy/install_service.sh --no-override-execstart
#   sudo ./deploy/install_service.sh --service-name tower
# =============================================================================

# ---- Must run as root because we write /etc/systemd/system and call systemctl ----
if [[ "${EUID:-$(id -u)}" -ne 0 ]]; then
  echo "ERROR: Please run with sudo:"
  echo "  sudo ./deploy/install_service.sh [options]"
  exit 1
fi

# ---- Resolve repo root robustly ----
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

SERVICE_NAME="condorcam"
ENABLE_PIGPIOD="false"
NO_OVERRIDE_EXECSTART="false"
START_NOW="false"
RUN_USER="${SUDO_USER:-pi}"

usage() {
  cat <<EOF
Usage: sudo ./deploy/install_service.sh [options]

Options:
  --service-name <name>         Systemd unit base name (default: condorcam -> condorcam.service)
  --enable-pigpiod              Ensure pigpiod is installed and enabled (APT or source-build fallback)
  --no-override-execstart       Do not write a drop-in override for ExecStart/WorkingDirectory
  --start-now                   Enable and start/restart tower immediately
  --user <name>                 Runtime account (default: sudo invoking user)
  -h, --help                    Show this help
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --service-name)
      [[ $# -ge 2 ]] || { echo "Missing service name"; exit 1; }
      SERVICE_NAME="$2"
      shift 2
      ;;
    --enable-pigpiod)
      ENABLE_PIGPIOD="true"
      shift
      ;;
    --no-override-execstart)
      NO_OVERRIDE_EXECSTART="true"
      shift
      ;;
    --start-now)
      START_NOW="true"
      shift
      ;;
    --user)
      [[ $# -ge 2 ]] || { echo "Missing user name"; exit 1; }
      RUN_USER="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1"
      usage
      exit 1
      ;;
  esac
done

[[ "${SERVICE_NAME}" =~ ^[a-zA-Z0-9_-]+$ ]] || { echo "Invalid service name"; exit 1; }
[[ "${RUN_USER}" =~ ^[a-zA-Z_][a-zA-Z0-9_-]*$ ]] && id "${RUN_USER}" >/dev/null 2>&1 && [[ $(id -u "${RUN_USER}") != 0 ]] || { echo "Invalid non-root runtime user"; exit 1; }
if [[ "${REPO_ROOT}" =~ [[:space:]%] || "${REPO_ROOT}" == *'"'* || "${REPO_ROOT}" == *'\'* || "${REPO_ROOT}" == *'$'* ]]; then
  echo "ERROR: Use a repository path without whitespace or systemd special characters."
  exit 1
fi
UNIT="${SERVICE_NAME}.service"
SYSTEMD_DIR="/etc/systemd/system"
DROPIN_DIR="${SYSTEMD_DIR}/${UNIT}.d"
DROPIN_FILE="${DROPIN_DIR}/override.conf"

# =============================================================================
# Helper functions
# =============================================================================

have_unit_file() {
  systemctl list-unit-files --type=service --no-legend 2>/dev/null \
    | awk '{print $1}' | grep -qx "$1"
}

apt_install() {
  # Usage: apt_install pkg1 pkg2 ...
  if command -v apt-get >/dev/null 2>&1; then
    apt-get update || return 1
    apt-get install -y "$@"
  elif command -v apt >/dev/null 2>&1; then
    apt update || return 1
    apt install -y "$@"
  else
    echo "ERROR: Neither apt-get nor apt was found; cannot install packages: $*"
    return 1
  fi
}

install_pigpio_via_apt() {
  # Best-effort. Returns nonzero if not available.
  echo "Attempting APT install: pigpio"
  if command -v apt-get >/dev/null 2>&1; then
    apt-get update || return 1
    apt-get install -y pigpio
  elif command -v apt >/dev/null 2>&1; then
    apt update || return 1
    apt install -y pigpio
  else
    return 1
  fi

