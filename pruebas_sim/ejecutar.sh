#!/usr/bin/env bash
# Pruebas SIN Omni contra un Gazebo sin ventana, en un contenedor AISLADO
# (sin --net=host y con ROS_DOMAIN_ID=88): no interfiere con una sesión real.
#
# Uso (desde el host, en ~/Teleoperacion):
#   bash pruebas_sim/ejecutar.sh pruebas_sim/prueba_v1_home.py teleop_omni_kinova_p4_haptica.py
#   bash pruebas_sim/ejecutar.sh pruebas_sim/prueba_v2_home_retardo.py teleop_omni_kinova_p4_v2.py
#   bash pruebas_sim/ejecutar.sh pruebas_sim/prueba_v2_haptica.py teleop_omni_kinova_p4_v2.py
#   bash pruebas_sim/ejecutar.sh pruebas_sim/sonda_estado.py      (pose/fuerza actuales)
# Cada ejecución arranca una simulación NUEVA (robot vertical) y la para al final.
# Las pruebas v2 guardan capturas de la interfaz en pruebas_sim/capturas/.
set -e
PRUEBA="$1"; SCRIPT="${2:-}"
[ -f "$PRUEBA" ] || { echo "Uso: $0 pruebas_sim/<prueba>.py [script_teleop.py]"; exit 1; }
RAIZ="$(cd "$(dirname "$0")/.." && pwd)"
docker stop p4sim >/dev/null 2>&1 || true
sleep 2
docker run -d --rm --name p4sim -e ROS_DOMAIN_ID=88 -e SDL_VIDEODRIVER=dummy \
  -e SDL_AUDIODRIVER=dummy -v "$RAIZ":/alumno --entrypoint bash kinova-phantom \
  /alumno/pruebas_sim/arrancar_sim_headless.sh >/dev/null
echo "Esperando a Gazebo..."
for i in $(seq 120); do
  docker exec p4sim grep -q "controller ready" /tmp/sim.log 2>/dev/null && break
  sleep 1
done
sleep 3
if [[ "$PRUEBA" == *v2_retardo_vistas* || "$PRUEBA" == *v2_haptica* ]]; then
  docker exec p4sim bash -c 'source /opt/ros/jazzy/setup.bash; source /teleoperacion/control/install/setup.bash; bash /alumno/objetos_teleop/anadir_objetos.sh >/dev/null 2>&1'
fi
docker exec p4sim bash -c "source /opt/ros/jazzy/setup.bash; source /teleoperacion/control/install/setup.bash; timeout 300 python3 /alumno/$PRUEBA ${SCRIPT:+/alumno/$SCRIPT}" 2>&1 \
  | grep -v -E "ALSA|message was lost|total count|pygame" || true
docker stop p4sim >/dev/null
