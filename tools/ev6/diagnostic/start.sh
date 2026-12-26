#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$(cd ../../.. && pwd):${PYTHONPATH:-}"
exec python3 -u server.py
