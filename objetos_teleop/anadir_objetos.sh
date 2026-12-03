#!/usr/bin/env bash
# Crea en Gazebo los objetos de objetos.json (ver crear_objetos.py).
# Uso: bash anadir_objetos.sh [--recrear]
set -e
source /opt/ros/jazzy/setup.bash
source /teleoperacion/control/install/setup.bash
D="$(cd "$(dirname "$0")" && pwd)"
python3 "$D/crear_objetos.py" "$D/objetos.json" "$@"
