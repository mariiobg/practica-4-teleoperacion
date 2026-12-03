#!/usr/bin/env bash
# Igual que ejecutar.sh, pero DENTRO del contenedor ya abierto
# (kinova-phantom_container, el que crea el alias `omni`), sin crear otro.
# Aísla la prueba con ROS_DOMAIN_ID=88 y GZ_PARTITION=p4sim: no interfiere
# con un Gazebo/Omni reales abiertos en el dominio por defecto.
#
# Uso (desde el host, en la carpeta del repo):
#   bash pruebas_sim/ejecutar_en_contenedor.sh pruebas_sim/prueba_v2_haptica.py teleop_omni_kinova_p4_v2.py
# El repo tiene que estar dentro de ~/Teleoperacion (montado como /alumno).
set -e
PRUEBA="$1"; SCRIPT="${2:-}"
[ -f "$PRUEBA" ] || { echo "Uso: $0 pruebas_sim/<prueba>.py [script_teleop.py]"; exit 1; }
C=${CONTENEDOR:-kinova-phantom_container}
RAIZ="$(cd "$(dirname "$0")/.." && pwd)"
BASE="$(cd "${TELEOP_HOST:-$HOME/Teleoperacion}" && pwd)"
case "$RAIZ" in "$BASE"*) ;; *) echo "El repo no está dentro de $BASE (montado como /alumno)"; exit 1;; esac
D="/alumno${RAIZ#$BASE}"
docker ps --format '{{.Names}}' | grep -qx "$C" || { echo "El contenedor $C no está en marcha (lanza: omni)"; exit 1; }
ENV=(-e ROS_DOMAIN_ID=88 -e GZ_PARTITION=p4sim -e SDL_VIDEODRIVER=dummy -e SDL_AUDIODRIVER=dummy)
SRC='source /opt/ros/jazzy/setup.bash; source /teleoperacion/control/install/setup.bash'
parar() {
  docker exec "$C" bash -c 'pkill -f "[/]tmp/headless.launch.py" ; pkill -f "[g]z sim -s -r"; true' >/dev/null 2>&1 || true
  docker exec "$C" bash -c 'for p in $(pgrep -f "[p]arameter_bridge"); do grep -qz "GZ_PARTITION=p4sim" /proc/$p/environ 2>/dev/null && kill $p; done; for p in $(pgrep -f "[r]obot_state_publisher") $(pgrep -f "[g]en3_cartesian_controller"); do grep -qz "ROS_DOMAIN_ID=88" /proc/$p/environ 2>/dev/null && kill $p; done; true' >/dev/null 2>&1 || true
}
trap parar EXIT
parar; sleep 2
docker exec "$C" rm -f /tmp/sim.log
docker exec -d "${ENV[@]}" "$C" bash "$D/pruebas_sim/arrancar_sim_headless.sh"
echo "Esperando a Gazebo (dentro de $C)..."
for i in $(seq 120); do
  docker exec "$C" grep -q "controller ready" /tmp/sim.log 2>/dev/null && break
  sleep 1
done
sleep 3
if true; then   # objetos siempre (las pruebas de pinza y v2 los usan)
  docker exec "${ENV[@]}" "$C" bash -c "$SRC; bash $D/objetos_teleop/anadir_objetos.sh >/dev/null 2>&1"
fi
docker exec "${ENV[@]}" "$C" bash -c "$SRC; cd $D; timeout ${TIEMPO:-400} python3 $D/$PRUEBA ${SCRIPT:+$D/$SCRIPT}" 2>&1 \
  | grep -v -E "ALSA|message was lost|total count|pygame" || true
