#!/usr/bin/env bash
# Lanza la simulación de gen3_ft_sim preparada para las cámaras de la interfaz
# (v2 con ui:=camaras). Sustituye al `ros2 launch gen3_ft_sim ...` de T1.
#
# Qué cambia respecto al launch original (sin tocar la imagen de Docker):
#   el mundo gen3_ft_world.sdf y el robot cargan cada uno el sistema Sensors;
#   sin cámaras no pasa nada, pero con una cámara los dos crean la misma escena
#   ("Scene already exists") y Gazebo se cae. Se usa una copia del mundo sin
#   su Sensors (se queda el del robot).
#
# El contenedor tiene que usar la GPU NVIDIA: añadir al `docker run`
#   --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
#   -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia
# Las dos últimas variables son para portátiles con gráfica integrada (PRIME):
# sin ellas OpenGL usa la CPU (llvmpipe) y la simulación va al 1 % del tiempo
# real, con las cámaras a ~4 fps (comprobado el 2026-12-10).
#
# Uso (dentro del contenedor):  bash /alumno/lanzar_sim_camaras.sh [--sin-ventana]
set -e
source /opt/ros/jazzy/setup.bash
source /teleoperacion/kinova/install/setup.bash
source /teleoperacion/control/install/setup.bash
P=$(ros2 pkg prefix gen3_ft_sim)/share/gen3_ft_sim
python3 - "$P/worlds/gen3_ft_world.sdf" /tmp/mundo_camaras.sdf <<'PY'
import re, sys
s = open(sys.argv[1]).read()
s, n = re.subn(r'<plugin filename="gz-sim-sensors-system".*?</plugin>', '', s, flags=re.S)
if n != 1:
    sys.exit(f'No encuentro el Sensors del mundo (encontrados: {n})')
open(sys.argv[2], 'w').write(s)
PY
ARGS="-r /tmp/mundo_camaras.sdf"
[ "$1" == "--sin-ventana" ] && ARGS="-s $ARGS"
sed "s#\"gz_args\": f\"-r {world}\"#\"gz_args\": \"$ARGS\"#" "$P/launch/gen3_ft_sim.launch.py" \
  > /tmp/gen3_ft_sim_camaras.launch.py
grep -q mundo_camaras /tmp/gen3_ft_sim_camaras.launch.py || { echo "No se pudo adaptar el launch"; exit 1; }
exec ros2 launch /tmp/gen3_ft_sim_camaras.launch.py robot_type:=gen3 dof:=7 \
  gripper:=robotiq_2f_140 use_force_torque:=true
