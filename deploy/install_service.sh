#!/usr/bin/env bash
set -euo pipefail

# =============================================================================
# install_service.sh
#
# Installs/updates the CondorCam systemd service, and optionally ensures pigpiod is
# installed + enabled (including a source-build fallback if APT has no pigpio).
#
# Usage:
#   sudo ./deploy/install_service.sh --enable-pigpiod
#   sudo ./deploy/install_service.sh --no-override-execstart
#   sudo ./deploy/install_service.sh --service-name condorcam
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
  --start-now                   Enable and start/restart CondorCam immediately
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
}

install_pigpiod_from_source() (
  echo "APT package 'pigpio' unavailable. Attempting source build/install of pigpio (pigpiod)..."

  # Build dependencies
  apt_install git make gcc || return 1

  local tmpdir
  tmpdir="$(mktemp -d)"
  echo "Using temp build dir: ${tmpdir}"

  # Ensure we clean up temp dir
  trap 'rm -rf "${tmpdir}"' EXIT

  git clone --depth=1 https://github.com/joan2937/pigpio.git "${tmpdir}/pigpio" || return 1
  make -C "${tmpdir}/pigpio" || return 1
  # Install native runtime only; Python client is managed by bootstrap_pi.sh.
  local src="${tmpdir}/pigpio"
  install -d -m 0755 /usr/local/lib /usr/local/bin || return 1
  install -m 0755 "${src}/libpigpio.so.1" "${src}/libpigpiod_if.so.1" "${src}/libpigpiod_if2.so.1" /usr/local/lib/ || return 1
  local lib
  for lib in libpigpio libpigpiod_if libpigpiod_if2; do
    ln -sfn "${lib}.so.1" "/usr/local/lib/${lib}.so" || return 1
  done
  install -m 0755 "${src}/pigpiod" "${src}/pigs" "${src}/pig2vcd" /usr/local/bin/ || return 1
  ldconfig || return 1

  if ! command -v pigpiod >/dev/null 2>&1; then
    echo "ERROR: Source install completed but pigpiod not found in PATH."
    return 1
  fi

  echo "Source install OK: $(command -v pigpiod)"
  return 0
)

ensure_pigpiod_unit_exists() {
  # If pigpiod exists but no systemd unit file, create a minimal unit.
  if have_unit_file "pigpiod.service"; then
    return 0
  fi

  if ! command -v pigpiod >/dev/null 2>&1; then
    return 1
  fi

  local pigpiod_bin
  pigpiod_bin="$(command -v pigpiod)"

  echo "pigpiod found at ${pigpiod_bin}, but pigpiod.service is missing. Creating a minimal systemd unit..."

  cat > "${SYSTEMD_DIR}/pigpiod.service" <<EOF
[Unit]
Description=Pigpio daemon
After=network.target

[Service]
Type=simple
ExecStart=${pigpiod_bin} -g -l
Restart=on-failure

[Install]
WantedBy=multi-user.target
EOF

  systemctl daemon-reload
  return 0
}

ensure_pigpiod() {
  # Repair a stale linker cache left by an interrupted source installation.
  ldconfig || return 1
  if ! command -v pigpiod >/dev/null 2>&1 || ! pigpiod -v >/dev/null 2>&1; then
    if install_pigpio_via_apt; then
      echo "APT install of pigpio completed."
    else
      echo "APT install unavailable or failed."
    fi
    ldconfig || return 1
    if ! command -v pigpiod >/dev/null 2>&1 || ! pigpiod -v >/dev/null 2>&1; then
      install_pigpiod_from_source || return 1
    fi
  fi
  if ! pigpiod -v; then
    echo "ERROR: pigpiod executable cannot run." >&2
    return 1
  fi
  ensure_pigpiod_unit_exists || return 1
}

# =============================================================================
# Locate CondorCam service file in repo
# =============================================================================

SRC_SERVICE=""
if [[ -f "${REPO_ROOT}/deploy/systemd/${UNIT}" ]]; then
  SRC_SERVICE="${REPO_ROOT}/deploy/systemd/${UNIT}"
elif [[ -f "${REPO_ROOT}/${UNIT}" ]]; then
  SRC_SERVICE="${REPO_ROOT}/${UNIT}"
else
  echo "ERROR: Could not find ${UNIT} in:"
  echo "  - ${REPO_ROOT}/deploy/systemd/${UNIT}"
  echo "  - ${REPO_ROOT}/${UNIT}"
  exit 1
fi

echo "Repo root: ${REPO_ROOT}"
echo "Installing ${UNIT} from: ${SRC_SERVICE}"

# =============================================================================
# Ensure venv exists if we are overriding ExecStart to use it
# =============================================================================

VENV_PY="${REPO_ROOT}/.venv/bin/python"
if [[ "${NO_OVERRIDE_EXECSTART}" == "false" && ! -x "${VENV_PY}" ]]; then
  echo "ERROR: Expected venv python at ${VENV_PY} but it was not found/executable."
  echo "Run: ./deploy/bootstrap_pi.sh"
  exit 1
fi

# =============================================================================
# Install base unit
# =============================================================================

if [[ "${START_NOW}" == "true" ]]; then
  echo "WARNING: Tower startup may initiate hardware activity."
  read -r -p "Hardware safe to operate? Type YES: " confirmation
  [[ "${confirmation}" == YES ]] || { echo "Cancelled."; exit 1; }
fi


# =============================================================================
# Optionally install/enable pigpiod
# =============================================================================

if [[ "${ENABLE_PIGPIOD}" == "true" ]]; then
  ensure_pigpiod
  echo "Enabling/starting pigpiod.service..."
  systemctl enable --now pigpiod.service
  sleep 2
  if ! systemctl is-active --quiet pigpiod.service; then
    journalctl -u pigpiod.service -n 30 --no-pager || true
    echo "ERROR: pigpiod failed to remain active." >&2
    exit 1
  fi
else
  if ! have_unit_file pigpiod.service; then
    echo "ERROR: pigpiod.service missing. Rerun with --enable-pigpiod."
    exit 1
  fi
fi

install -m 0644 "${SRC_SERVICE}" "${SYSTEMD_DIR}/${UNIT}"

# =============================================================================
# Drop-in override so the unit runs THIS checkout + THIS venv
# =============================================================================

if [[ "${NO_OVERRIDE_EXECSTART}" == "false" ]]; then
  echo "Writing drop-in override: ${DROPIN_FILE}"
  mkdir -p "${DROPIN_DIR}"

  cat > "${DROPIN_FILE}" <<EOF
[Service]
User=${RUN_USER}
WorkingDirectory=${REPO_ROOT}
Environment=PYTHONUNBUFFERED=1
# Reset ExecStart from base unit and replace with venv invocation
ExecStart=
ExecStart=${VENV_PY} -m pi_runtime.main
EOF
else
  rm -f "${DROPIN_FILE}"
fi

# =============================================================================
# Reload systemd and start CondorCam service
# =============================================================================

echo "Reloading systemd..."
systemctl daemon-reload

systemd-analyze verify "${SYSTEMD_DIR}/${UNIT}"
if [[ "${START_NOW}" == "true" ]]; then
  systemctl enable "${UNIT}"
  systemctl restart "${UNIT}"
else
  echo "Installed without starting or changing CondorCam boot enablement."
  echo "When hardware is safe: sudo systemctl enable --now ${UNIT}"
  echo "If already running, restart explicitly to apply changes."
fi

echo
echo "Done."
echo "Useful commands:"
echo "  systemctl status ${UNIT} --no-pager"
echo "  journalctl -u ${UNIT} -n 200 --no-pager"
echo "  systemctl status pigpiod.service --no-pager"
