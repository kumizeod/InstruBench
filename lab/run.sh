#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
py=${LABSIM_PYTHON:-"$HOME/miniconda3/envs/labsim/bin/python"}
exec "$py" benchmark.py "$@"
