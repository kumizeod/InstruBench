#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
py=${LABSIM_PYTHON:-"$HOME/miniconda3/envs/labsim/bin/python"}
if [[ ! -x "$py" ]]; then py=python3; fi
if [[ $# == 0 ]]; then set -- --gui --full; fi
exec "$py" screw.py "$@"
