#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
py=${LABSIM_PYTHON:-"$HOME/miniconda3/envs/labsim/bin/python"}
export LAB_FRAMES=${LAB_FRAMES:-"$PWD/frames"}
mkdir -p "$LAB_FRAMES"
# Isolate the arm's World and render callbacks from the instrument scenes.
SCENES="door lid insert stage plate pan" "$py" record_lab.py
SCENES=remove "$py" record_lab.py
exec "$py" compose_lab.py
