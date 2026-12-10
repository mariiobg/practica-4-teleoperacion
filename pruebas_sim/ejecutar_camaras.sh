#!/usr/bin/env bash
# Como ejecutar.sh, pero para pruebas de la interfaz con cámaras: contenedor
# AISLADO (ROS_DOMAIN_ID=88, GZ_PARTITION propia) con la GPU NVIDIA y la
# pantalla del host (Ogre necesita un servidor X aunque Gazebo vaya sin ventana).
#
# Uso (desde el host, en ~/Teleoperacion):
#   bash pruebas_sim/ejecutar_camaras.sh pruebas_sim/prueba_v2_camaras.py teleop_omni_kinova_p4_v2.py
set -e
PRUEBA="$1"; SCRIPT="${2:-}"
[ -f "$PRUEBA" ] || { echo "Uso: $0 pruebas_sim/<prueba>.py [script_teleop.py]"; exit 1; }
RAIZ="$(cd "$(dirname "$0")/.." && pwd)"
XA="${XAUTHORITY:-$HOME/.Xauthority}"
docker stop p4sim >/dev/null 2>&1 || true
sleep 2
docker run -d --rm --name p4sim --net=host --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
  -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia \
  -e ROS_DOMAIN_ID=88 -e GZ_PARTITION=p4camaras -e DISPLAY -e XAUTHORITY=/tmp/.xa \
  -v "$XA":/tmp/.xa:ro -v /tmp/.X11-unix:/tmp/.X11-unix:rw -e SDL_VIDEODRIVER=dummy \
  -e SDL_AUDIODRIVER=dummy -v "$RAIZ":/alumno --entrypoint bash kinova-phantom \
  -c 'bash /alumno/lanzar_sim_camaras.sh --sin-ventana > /tmp/sim.log 2>&1' >/dev/null
echo "Esperando a Gazebo..."
for i in $(seq 120); do
  docker exec p4sim grep -q "controller ready" /tmp/sim.log 2>/dev/null && break
  sleep 1
done
sleep 3
docker exec p4sim bash -c 'source /opt/ros/jazzy/setup.bash; source /teleoperacion/control/install/setup.bash; bash /alumno/objetos_teleop/anadir_objetos.sh >/dev/null 2>&1'
docker exec p4sim bash -c "source /opt/ros/jazzy/setup.bash; source /teleoperacion/control/install/setup.bash; timeout 300 python3 /alumno/$PRUEBA ${SCRIPT:+/alumno/$SCRIPT}" 2>&1 \
  | grep -v -E "ALSA|message was lost|total count|pygame" || true
docker exec p4sim grep -q "process has died" /tmp/sim.log && echo "AVISO: Gazebo se ha caído (docker exec p4sim tail /tmp/sim.log)"
docker stop p4sim >/dev/null
