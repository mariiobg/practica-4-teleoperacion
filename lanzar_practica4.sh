#!/usr/bin/env bash
# Panel de la Práctica 4 en UNA terminal (sustituye a T1..T4). Se usa en el HOST:
#
#   bash lanzar_practica4.sh            arranca todo y abre el panel
#   bash lanzar_practica4.sh --ver-gazebo   igual, con la ventana de Gazebo
#   bash lanzar_practica4.sh --panel    solo el panel (no arranca nada)
#   bash lanzar_practica4.sh --parar    para lo que arrancó este script
#
# Solo EJECUTA los programas del repo con sus parámetros; no cambia el control,
# la háptica ni las interfaces. Gazebo va sin ventana: el robot se ve por las
# cámaras de la interfaz (ui:=camaras).
C=${CONTENEDOR:-kinova-phantom_container}
RAIZ="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BASE="$(cd "${TELEOP_HOST:-$HOME/Teleoperacion}" 2>/dev/null && pwd)"
D="/alumno${RAIZ#"$BASE"}"
P=/tmp/p4panel                       # dentro del contenedor: PIDs y registros
SRC='source /opt/ros/jazzy/setup.bash; source /teleoperacion/phantom/install/setup.bash; source /teleoperacion/kinova/install/setup.bash; source /teleoperacion/control/install/setup.bash'
# Solo para Gazebo: que las cámaras se dibujen con la NVIDIA.
GPU=(-e NVIDIA_DRIVER_CAPABILITIES=all -e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia)

# Solo para la interfaz: dibujar por OpenGL. Por defecto SDL usa memoria compartida
# (MIT-SHM) y la del contenedor no es la del escritorio: si el número de segmento
# coincide con el de otro programa, la ventana sale negra o con restos de iconos.
DIBUJO=(-e SDL_FRAMEBUFFER_ACCELERATION=opengl)

# Configuración del panel (parámetros que ya admite la v2)
UI=camaras; RETARDO=0; MODO=AUTO; FUERZA=0.5
VENTANA=no; SOLO_PANEL=no; AVISO=""

N=$'\e[0m'; B=$'\e[1m'; R=$'\e[31m'; V=$'\e[32m'; A=$'\e[33m'; Z=$'\e[36m'; G=$'\e[90m'
ok()   { echo "  ${V}✔${N} $*"; }
mal()  { echo "  ${R}✘${N} $*"; }
ojo()  { echo "  ${A}!${N} $*"; }
paso() { echo; echo "${B}${Z}▶ $*${N}"; }

# ------------------------------------------------------------ procesos
patron() {
  case $1 in
    gazebo)   echo 'gen3_ft_sim_camaras.launch.py|lanzar_sim_camaras.sh';;
    omni)     echo 'sensable_phantom';;
    interfaz) echo 'teleop_omni_kinova_p4';;
  esac
}

vivo() {   # vivo <nombre>: ¿sigue en marcha lo que arrancó este script?
  docker exec "$C" bash -c "p=\$(cat $P/$1.pid 2>/dev/null) && ps -o args= -p \$p | grep -qE '$(patron "$1")'" 2>/dev/null
}

arrancar() {   # arrancar <nombre> <orden> [opciones de docker exec]
  local n=$1 orden=$2; shift 2
  docker exec -d -e DISPLAY="$DISPLAY" "$@" "$C" setsid bash -c \
    "mkdir -p $P; echo \$\$ > $P/$n.pid; $SRC; exec $orden > $P/$n.log 2>&1"
  sleep 1
}

parar() {   # SIGINT al grupo (parada segura) y, si no responde en 8 s, SIGKILL
  vivo "$1" || return 0
  docker exec "$C" bash -c "g=\$(cat $P/$1.pid); kill -INT -- -\$g; for i in \$(seq 16); do pgrep -g \$g >/dev/null || break; sleep .5; done; pkill -KILL -g \$g; rm -f $P/$1.pid" >/dev/null 2>&1
}

ajeno() {   # ¿hay algo abierto a mano en otra terminal?
  vivo "$1" && return 1
  case $1 in
    gazebo)   docker exec "$C" pgrep -f '[g]z sim|[g]en3_cartesian_controller' >/dev/null;;
    omni)     docker exec "$C" pgrep -f '[s]ensable_phantom/lib|[s]ensable_phantom sensable' >/dev/null;;
    interfaz) docker exec "$C" pgrep -f '[t]eleop_omni_kinova_p4' >/dev/null;;
  esac
}

registro() { docker exec "$C" tail -n "${2:-15}" "$P/$1.log" 2>/dev/null; }

esperar_log() {   # esperar_log <nombre> <texto> <segundos>
  local i
  for ((i = 0; i < $3; i++)); do
    docker exec "$C" grep -q "$2" "$P/$1.log" 2>/dev/null && { printf '\r\e[K'; return 0; }
    vivo "$1" || { printf '\r\e[K'; return 1; }
    printf '\r  %s esperando… %2d s' "${A}⋯${N}" "$i"; sleep 1
  done
  printf '\r\e[K'; return 1
}

# ------------------------------------------------------------ arranque
comprobar() {
  paso "Comprobaciones"
  local f=0
  case "$RAIZ" in "$BASE"*) ok "repositorio en $D";; *) mal "el repo tiene que estar dentro de ~/Teleoperacion"; return 1;; esac
  if ! docker container inspect "$C" >/dev/null 2>&1; then
    mal "no existe el contenedor $C: ejecuta «omni» una vez, sal con exit y repite"; return 1
  fi
  [ "$(docker inspect -f '{{.State.Running}}' "$C")" = true ] || docker start "$C" >/dev/null || { mal "no arranca $C"; return 1; }
  ok "contenedor en marcha"
  xhost +local:root >/dev/null 2>&1 && ok "pantalla $DISPLAY" || { mal "sin acceso a la pantalla"; f=1; }
  docker exec "$C" nvidia-smi -L >/dev/null 2>&1 && ok "GPU NVIDIA dentro del contenedor" \
    || { mal "sin GPU NVIDIA: las cámaras no funcionan (sirve la interfaz clásica, tecla i)"; f=1; }
  docker exec "$C" test -f /alumno/gravity_well_config.json && ok "ejes del Omni configurados" \
    || { mal "falta ~/Teleoperacion/gravity_well_config.json: los ejes del Omni saldrían cambiados"; f=1; }
  [ -e /dev/ttyACM0 ] && ok "Omni conectado (/dev/ttyACM0)" || ojo "Omni no conectado: se podrá lanzar luego con «o»"
  return $f
}

gazebo() {
  paso "Gazebo"
  ajeno gazebo && { mal "ya hay un Gazebo abierto en otra terminal: ciérralo (Ctrl+C) y pulsa g"; return 1; }
  vivo gazebo && { ok "ya estaba en marcha"; return 0; }
  local op=--sin-ventana; [ $VENTANA = si ] && op=""
  arrancar gazebo "bash $D/lanzar_sim_camaras.sh $op" "${GPU[@]}"
  if esperar_log gazebo "controller ready" 120; then
    ok "simulación lista ($([ $VENTANA = si ] && echo con || echo sin) ventana)"; sleep 3; objetos
  else
    mal "Gazebo no arranca:"; registro gazebo 8; return 1
  fi
}

objetos() {   # objetos [--recrear]
  docker exec "$C" timeout 60 bash "$D/objetos_teleop/anadir_objetos.sh" "$@" >/tmp/p4_objetos.log 2>&1 \
    && ok "objetos colocados" || { mal "objetos:"; tail -4 /tmp/p4_objetos.log; return 1; }
}

omni() {
  paso "Phantom Omni"
  ajeno omni && { ok "ya hay un driver abierto en otra terminal; se usa ese"; return 0; }
  vivo omni && { ok "ya estaba en marcha"; return 0; }
  [ -e /dev/ttyACM0 ] || { ojo "no está conectado: enchúfalo y pulsa o"; return 1; }
  echo "  Se abre Touch_Setup: comprueba el Omni y CIERRA esa ventana para seguir."
  docker exec -e DISPLAY="$DISPLAY" "$C" bash -c 'cd /teleoperacion/phantom && ./start_omni_USB.sh' >/dev/null 2>&1
  echo "  Deja el stylus en su tintero."
  arrancar omni "ros2 run sensable_phantom sensable_phantom" -w /teleoperacion/phantom
  sleep 4
  vivo omni && ok "driver en marcha" || { mal "el driver se ha cerrado:"; registro omni 8; return 1; }
}

interfaz() {
  paso "Interfaz: $UI · $RETARDO ms por sentido · háptica $MODO (máx. $FUERZA N)"
  ajeno interfaz && { mal "hay otra interfaz abierta en otra terminal: ciérrala con ESC"; return 1; }
  parar interfaz
  if [ $UI = camaras ] && ! vivo gazebo; then
    mal "la interfaz con cámaras necesita el Gazebo de este panel (g)"; return 1
  fi
  arrancar interfaz "python3 -u $D/teleop_omni_kinova_p4_v2.py --ros-args -p ui:=$UI -p enable_haptics:=true -p haptic_max_force:=$FUERZA -p delay_ms:=$RETARDO -p haptic_mode:=$MODO" "${DIBUJO[@]}"
  sleep 4
  if vivo interfaz; then
    ok "abierta. El robot va solo a la posición inicial (~25 s)"
    echo "  Después, en la ventana: ${B}B${N} (calibrar, sin tocar nada) → ${B}H${N} (háptica) → botón del stylus"
  else
    mal "la interfaz se ha cerrado:"; registro interfaz 12; return 1
  fi
}

parar_todo() { paso "Parando"; local n; for n in interfaz omni gazebo; do parar $n; ok "$n parado"; done; }

# ------------------------------------------------------------ panel
fila() {   # fila <nombre> <título>
  local e
  if vivo "$1"; then e="${V}● en marcha${N}"
  elif ajeno "$1"; then e="${A}● abierto en otra terminal${N}"
  else e="${G}○ parado${N}"; fi
  printf '  %-14s %s\n' "$2" "$e"
}

panel() {
  local s; s="$(
    echo "${B}${Z}  PRÁCTICA 4 · TELEOPERACIÓN   Phantom Omni → Kinova Gen3${N}"
    echo "  ${G}──────────────────────────────────────────────────────────${N}"
    fila gazebo "Gazebo"; fila omni "Phantom Omni"; fila interfaz "Interfaz"
    [ -e /dev/ttyACM0 ] || echo "  ${R}✘ Omni desenchufado${N}"
    if vivo omni && registro omni 40 | grep -qi "maximum velocity\|fatal error"; then
      echo "  ${R}✘ El Omni ha saltado por seguridad: cierra la interfaz (x) y relánzalo (r)${N}"
    fi
    echo
    echo "  Interfaz ${B}$UI${N} · retardo ${B}$RETARDO ms${N} por sentido · háptica ${B}$MODO${N} · máx. ${B}$FUERZA N${N}"
    echo "  ${G}──────────────────────────────────────────────────────────${N}"
    echo "  ${B}Retardo${N}   ${Z}0${N} 0 ms     ${Z}3${N} 300 ms     ${Z}5${N} 500 ms     ${Z}9${N} 1000 ms"
    echo "  ${B}Ajustes${N}   ${Z}i${N} cámaras/clásica     ${Z}m${N} modo háptico     ${Z}f${N} fuerza máx."
    echo "  ${B}Lanzar${N}    ${Z}l${N} (re)lanzar interfaz con estos ajustes     ${Z}x${N} cerrarla"
    echo "            ${Z}g${N} Gazebo     ${Z}o${N} Omni     ${Z}r${N} relanzar Omni     ${Z}c${N} recolocar objetos"
    echo "  ${B}Registros${N} ${Z}G${N} Gazebo     ${Z}O${N} Omni     ${Z}I${N} interfaz"
    echo "  ${B}Salir${N}     ${Z}q${N} parar todo y salir     ${Z}s${N} salir sin parar nada"
    [ -n "$AVISO" ] && { echo; echo "  ${A}$AVISO${N}"; }
  )"
  printf '\e[H\e[2J%s\n' "$s"
}

pausa() { echo; read -rsn1 -p "  ${G}Pulsa una tecla para volver al panel${N}" _; }
ajuste() { AVISO="Cambiado. Pulsa l para lanzar la interfaz con estos ajustes."; }

bucle() {
  local k i modos=(AUTO MODELO SENSOR ONDAS) fuerzas=(0.3 0.4 0.5 0.8)
  trap 'AVISO="Para salir: q (para todo) o s (deja todo en marcha)."' INT
  while true; do
    panel; k=""
    read -rsn1 -t 3 k || continue
    AVISO=""
    case $k in
      0) RETARDO=0; ajuste;; 3) RETARDO=300; ajuste;; 5) RETARDO=500; ajuste;; 9) RETARDO=1000; ajuste;;
      i) [ $UI = camaras ] && UI=clasica || UI=camaras; ajuste;;
      m) for i in 0 1 2 3; do [ $MODO = ${modos[i]} ] && { MODO=${modos[(i+1)%4]}; break; }; done; ajuste
         [ $MODO = SENSOR ] && [ $RETARDO != 0 ] && AVISO="SENSOR está bloqueado con retardo: no habrá fuerza.";;
      f) for i in 0 1 2 3; do [ $FUERZA = ${fuerzas[i]} ] && { FUERZA=${fuerzas[(i+1)%4]}; break; }; done; ajuste;;
      l) interfaz; pausa;;
      x) parar interfaz; AVISO="Interfaz cerrada.";;
      g) gazebo; pausa;;
      o) omni; pausa;;
      r) if vivo interfaz; then AVISO="Cierra antes la interfaz (x)."; else parar omni; omni; pausa; fi;;
      c) paso "Objetos"; echo "  (la pinza tiene que estar vacía y apartada)"; objetos --recrear; pausa;;
      G) clear; registro gazebo 35; pausa;;
      O) clear; registro omni 35; pausa;;
      I) clear; registro interfaz 35; pausa;;
      q) parar_todo; echo; exit 0;;
      s) echo; echo "  Todo sigue en marcha. Volver: bash lanzar_practica4.sh --panel"; exit 0;;
    esac
  done
}

# ------------------------------------------------------------ principal
for a in "$@"; do
  case $a in
    --ver-gazebo) VENTANA=si;;
    --panel) SOLO_PANEL=si;;
    --parar) parar_todo; exit 0;;
    *) sed -n '2,12p' "${BASH_SOURCE[0]}" | cut -c3-; exit 1;;
  esac
done
if [ $SOLO_PANEL = no ]; then
  comprobar || { echo; read -rp "  Hay avisos en rojo. ¿Seguir igualmente? [s/N] " r; [ "$r" = s ] || exit 1; }
  gazebo && { omni; interfaz; }
  pausa
fi
bucle
