#!/usr/bin/env bash
set -euo pipefail

# Resolve repo root robustly
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "${SCRIPT_DIR}/.." && pwd)"

# Ensure we run from the repo root so imports like 'pi_runtime.*' resolve
cd "${REPO_ROOT}"

VENV_DIR="${REPO_ROOT}/.venv"
REQ_FILE="${REPO_ROOT}/requirements.txt"

echo "Repo root: ${REPO_ROOT}"

# Run as the deployment user, not root (APT uses sudo below).
if [[ $EUID -eq 0 ]]; then
	echo "ERROR: Run this script as your normal deployment user, without sudo."
	exit 1
fi

if [[ ! -f "${REQ_FILE}" ]]; then
	echo "ERROR: requirements.txt not found at ${REQ_FILE}"
	exit 1
fi

# Ensure python3 exists
if ! command -v python3 >/dev/null 2>&1; then
	echo "ERROR: python3 not found. Install Python 3 first."
	exit 1
fi

# Install required system packages (safe to run multiple times)
if command -v apt-get >/dev/null 2>&1; then
	echo "Installing system dependencies (python3-venv, python3-pip)..."
	sudo apt-get update
	sudo apt-get install -y python3-venv python3-pip
else
	echo "WARNING: apt-get not found; skipping system package install."
fi

# Create venv if missing
if [[ ! -x "${VENV_DIR}/bin/python" ]]; then
	echo "Creating virtual environment at ${VENV_DIR}..."
	python3 -m venv "${VENV_DIR}"
else
	echo "Virtual environment already exists at ${VENV_DIR}."
fi

VENV_PY="${VENV_DIR}/bin/python"

echo "Upgrading pip..."
"${VENV_PY}" -m pip install --upgrade pip

echo "Installing Python dependencies from requirements.txt..."
"${VENV_PY}" -m pip install -r "${REQ_FILE}"
"${VENV_PY}" -m pip check

# Basic sanity check: import only (does not run hardware logic)
echo "Running import sanity check..."
"${VENV_PY}" - <<'PY'
import importlib
import sys

mods = [
	"pi_runtime",
	"pi_runtime.Driver_Class",
	"pi_runtime.Encoder_Class",
	"pi_runtime.Event_Class",
	"pi_runtime.Tower_Class",
]

failed = []
for m in mods:
	try:
		importlib.import_module(m)
	except Exception as e:
		failed.append((m, str(e)))

if failed:
	print("Import check FAILED:")
	for m, e in failed:
		print(f"  - {m}: {e}")
	sys.exit(1)

print("Import check OK.")
PY

echo
echo "Bootstrap complete."