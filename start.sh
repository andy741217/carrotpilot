#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="/data/openpilot:${PYTHONPATH:-}"
exec python3 -u server.py
