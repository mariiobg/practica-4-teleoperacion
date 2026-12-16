# Contexto del proyecto — Práctica 4 Teleoperación (33734, curso 26/27)

> Documento vivo. **Cualquier persona o IA (Claude, ChatGPT…) que trabaje en
> el repo lo lee entero antes de empezar y lo actualiza al terminar**
> (secciones 7 «Estado» y 9 «Bitácora»). Última actualización: 2026-12-03.

## 1. Qué pide la práctica

Teleoperar un **Kinova Gen3 (7 GDL) con pinza Robotiq 2F-140 y sensor F/T en
la muñeca**, simulado en **Gazebo** dentro del Docker `kinova-phantom`, con el
**Phantom Omni real** de la Práctica 3. El enunciado pide:

- Interfaz con la posición del Omni (local) y del robot (remoto), las
  articulaciones, el extremo y la fuerza.
- Control del robot con el Omni en vez del teclado.
- Retroalimentación háptica al tocar objetos de Gazebo (cubos/esferas).
- Simular retardos y que el controlador los tenga en cuenta.
- Opción 1: el operador ve Gazebo (nota máx. 8). **Opción 2**: solo ve la
  interfaz (sin tope de nota).
- Entregables: memoria técnica, código, vídeo y presentación. Punto extra:
  robot y operador en ordenadores distintos.

Enunciado original: `GIR - 33734 - Práctica 4 - Interfaz de teleoperación.pdf`
(UACloud). En la sesión de prácticas, el profesor recomendó **arrancar con la
pinza mirando hacia abajo**.

## 2. Hechos VERIFICADOS (leyendo el código de la imagen y en simulación)

No fiarse de suposiciones antiguas: estos datos están comprobados.

| Elemento | Realidad |
|---|---|
| `/tool_twist_vel` | `geometry_msgs/Twist`. El controlador `gen3_cartesian_controller` usa el Jacobiano en **`base_link`**: la velocidad lineal **y la angular** van en ejes de la BASE, no de la pinza. No existe ningún frame `tool`. Límites: 0.25 m/s y 0.8 rad/s. Si no llega orden en 0.25 s, el controlador manda velocidad cero. |
| `/gripper_cmd` | `std_msgs/Float64`, 0 abierta y 1 cerrada (se escala a `finger_joint` 0..0.7). |
| `/wrist_ft` | **`geometry_msgs/Wrench` (SIN cabecera)**, no `WrenchStamped`. El sensor está en `joint_7`, con `<frame>child</frame>` (= `bracelet_link`) y `child_to_parent`. En reposo y con la pinza hacia arriba marca Fz ≈ +7.14 N en `bracelet_link`, que es el peso de la pinza. **Tras tarar, el residuo rotado a `base_link` es la fuerza que el ENTORNO hace sobre la pinza.** Comprobado: tocar un objeto desde arriba da Fz positiva (+20…+130 N), así que `haptic_sign = +1`. |
| Frames | `world = base_link` → … → `bracelet_link` → `end_effector_link` → pinza. Las yemas son `left/right_inner_finger_pad`, unos 0.20 m más allá de `end_effector_link`. |
| Pose inicial de Gazebo | Brazo **vertical** con la pinza **apuntando hacia arriba** (extremo en (0, −0.025, 1.187)). Estar justo a 180° de la orientación «pinza abajo» hace que el error de orientación vectorial salga 0 (singularidad); está tratado en el código. |
| Omni (sensable_phantom) | Posición `/arm/measured_cp` (`PoseStamped`, en metros según el PDF de la explicación). Botones en `/arm/front` (`sensor_msgs/Joy`): botón 0 y botón 1. Fuerza en `/arm/servo_cf` (`WrenchStamped`). Con `omni_teleop.py` (el script del PDF explicativo) el Omni ya movía el robot en otro ordenador. |
| `/joint_states` | El nodo del Omni también puede publicar aquí, así que se filtran los mensajes que traen `joint_1..7`. |
| Objetos | Se definen en `objetos_teleop/objetos.json` y los crea `anadir_objetos.sh` (→ `crear_objetos.py`) en el mundo `default`, como modelos `<nombre>_teleop`: cubo fijo de 0.12 m en (0.52, +0.16, 0.06), esfera fija r = 0.075 en (0.54, −0.16, 0.075), esfera fija r = 0.04 en (0.33, 0.30, 0.04) y **cubo móvil** de 0.05 m y 0.1 kg en (0.45, 0, 0.025). |
| Gazebo desde Python | La imagen trae las bindings `gz.transport13` / `gz.msgs10` (con `/opt/ros/jazzy/setup.bash` cargado). El servicio `/world/default/scene/info` (Empty → Scene) da la geometría y el color de cada modelo (`Geometry.type`: 0 caja, 2 esfera) y el topic `/world/default/pose/info` (Pose_V) la pose en vivo de todos los modelos, también de los estáticos. Comprobado en simulación el 2026-12-03. |
| Contenedor y pruebas | El alias `omni` (`~/omni_docker.sh`) crea/arranca `kinova-phantom_container` **sin `--rm`** y monta `~/Teleoperacion` en `/alumno`: si el repo se clona en `~/Teleoperacion/practica4-teleoperacion`, dentro está en `/alumno/practica4-teleoperacion`. Para probar dentro de ese contenedor sin interferir se usa `ROS_DOMAIN_ID=88` y `GZ_PARTITION=p4sim` (`pruebas_sim/ejecutar_en_contenedor.sh`). |
| Gazebo sin pantalla | La GUI de gz se cae sin pantalla y arrastra al servidor. Para pruebas se usa una copia del launch con `gz_args "-s -r {world}"` (ver `pruebas_sim/`). |
| Cámaras en Gazebo | Comprobado el 2026-12-10 (portátil con RTX 3050). (1) El mundo `gen3_ft_world.sdf` y el robot cargan **cada uno** el sistema `Sensors` (ogre): en cuanto se crea una cámara, los dos crean la escena `scene` y Gazebo se cae. Solución: `lanzar_sim_camaras.sh` usa una copia del mundo sin su `Sensors`. (2) Hace falta la **GPU NVIDIA** en el contenedor (`--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all`, y en portátiles con gráfica integrada también `-e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia`). Con la Intel por `/dev/dri` Ogre no crea los buffers («Cannot create GL vertex buffer») y Gazebo se cae; sin las variables PRIME dibuja con la CPU (llvmpipe): la simulación va al 1 % del tiempo real y las cámaras a ~4 fps. Con la NVIDIA: tiempo real (RTF 0.98), cámaras a 15 fps y GPU al 44 %. (3) Aunque Gazebo vaya sin ventana (`-s`), Ogre necesita un servidor X (`DISPLAY`). Las imágenes se leen con `gz.transport13` (`gz.msgs10.Image`, RGB). |

## 3. Arranque real (resumen; detalle en `GUIA_PRUEBAS_P4.txt`)

```bash
# host
xhost +
sudo docker run --shm-size=1g --privileged --ulimit memlock=-1 --ulimit stack=67108864 \
  --rm -it --net=host -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  [--device=/dev/ttyACM0:/dev/ttyACM0] --name kinova-phantom_container --cpuset-cpus=0-3 \
  -v $HOME/Teleoperacion:/alumno -v /run/udev:/run/udev kinova-phantom
# T1 (dentro):
ros2 launch gen3_ft_sim gen3_ft_sim.launch.py robot_type:=gen3 dof:=7 gripper:=robotiq_2f_140 use_force_torque:=true
# T2..T4: sudo docker exec -it kinova-phantom_container /bin/bash
#         source /opt/ros/jazzy/setup.bash; source /teleoperacion/control/install/setup.bash
# T2: cd /teleoperacion/phantom && ./start_omni_USB.sh (o LAN); ros2 run sensable_phantom sensable_phantom
# T3: bash /alumno/objetos_teleop/anadir_objetos.sh
# T4: python3 /alumno/teleop_omni_kinova_p4_haptica.py [--ros-args -p enable_haptics:=true]
#  o  python3 /alumno/teleop_omni_kinova_p4_v2.py --ros-args -p enable_haptics:=true -p haptic_max_force:=0.4
```

`docker run` crea el contenedor (solo en T1); `docker exec` entra en el que ya
está en marcha. Si se cierra T1, se borra el contenedor (salvo `/alumno`).

## 4. Archivos

| Archivo | Qué es |
|---|---|
| `teleop_omni_kinova_p4_haptica.py` | **v1**: teleoperación + háptica por sensor, posición inicial, interfaz pygame. Es la que se está probando con el Omni real. |
| `teleop_omni_kinova_p4_v2.py` | **v2**: retardo bidireccional con compensación, **opción 2** (vistas 2D), objetos leídos de Gazebo y modo de **variables de onda**. Probada solo en simulación. |
| `objetos_gazebo.py` | Lector de objetos de Gazebo (geometría + pose en vivo) que usa el lado remoto de la v2. |
| `GUIA_PRUEBAS_P4.txt` | Guía paso a paso de las pruebas reales: controles, qué debe salir y qué anotar (plantilla al final). |
| `README_P4_HAPTICA.txt` | Notas de arranque y parámetros de la v1 (algo anteriores a la posición inicial; manda la guía). |
| `objetos_teleop/` | `objetos.json` (lista única de objetos), `crear_objetos.py` (genera el SDF y los crea; `--recrear` los vuelve a poner en su sitio) y `anadir_objetos.sh`. |
| `pruebas_sim/` | Pruebas automáticas sin Omni contra Gazebo sin pantalla (ver su README), en un contenedor aparte (`ejecutar.sh`) o dentro del abierto (`ejecutar_en_contenedor.sh`). Resultados en `resultados/` y `capturas/`. |
| `camaras_gazebo.py` | Lado remoto de la interfaz con cámaras: crea 4 cámaras invisibles en Gazebo (vista general, eje X, eje Y y pinza), recibe las imágenes y mueve la de la pinza con `set_pose` siguiendo `end_effector_link`. |
| `interfaz_camaras.py` | Interfaz del operador con cámaras (v2 con `-p ui:=camaras`). |
| `lanzar_sim_camaras.sh` | Lanza Gazebo como T1 pero preparado para las cámaras (mundo sin el `Sensors` duplicado). `--sin-ventana` para pruebas. |
| `lanzar_practica4.sh` | Panel en una sola terminal del host: comprueba el equipo y lanza Gazebo (sin ventana), objetos, Omni y la v2 con cámaras. Solo ejecuta los programas del repo. |
| `docs/memoria/` | Memoria técnica en LaTeX (`Practica4.tex`, estilo de la P3). Compilar con `latexmk -pdf Practica4.tex`. |
| `teleop_omni_kinova_p4_haptica.orig.py` | Script original que se recibió, antes de los arreglos. No se versiona (está en `.gitignore`); solo como referencia local. |

## 5. Diseño (decisiones y por qué; sirve para la memoria)

### 5.1 Control (v1 y v2)
- **Control en velocidad con embrague**. El botón 0 del stylus (o ESPACIO)
  hace de hombre muerto: al pulsarlo, la posición del stylus pasa a ser la
  referencia y el robot se mueve a `v = gain · B · (p − ref)`, con zona muerta
  y saturación de módulo. `B = diag(signos) · axis_map`, con el `axis_map`
  del pozo de gravedad de la P3 (`X = −x_omni, Y = z_omni, Z = y_omni`). Por
  qué: el espacio de trabajo del Omni es mucho menor que el del robot, y el
  control en velocidad con embrague permite recolocar la mano sin saltos.
- Valores por defecto: `gain 2.0`, `deadzone 0.005 m`, `v_max 0.10 m/s` (los
  que funcionaron con `omni_teleop.py`); tope absoluto 0.2 m/s.
- **Posición inicial automática** (recomendación del profesor): al arrancar
  (o con la tecla I) el robot va solo a (0.45, 0, 0.45) m con la pinza hacia
  abajo. Pasa por (0.40, 0, 0.70) para salir de la singularidad del brazo
  vertical; con P en posición, P en orientación y saturación, tarda ~25 s.
  Pulsar el botón 0 o ESPACIO lo cancela. Al llegar activa **O** (mantener la
  pinza hacia abajo), porque el Omni solo traslada.
- **Control de orientación**: `w = KP · ½ Σ (r_i × r_d,i)`, saturado a 0.4
  rad/s, con R_d = diag(1, −1, −1). Si el ángulo es casi 180°, se gira sobre
  el eje x propio de la pinza.
- **Reflejo de contacto** (`contact_block`): con la fuerza filtrada por encima
  de 1.5 N, se elimina la componente de la velocidad que va contra la fuerza
  del entorno. Además hay admitancia: por encima de 5 N la pinza retrocede a
  0.0006 (m/s)/N, máximo 0.02 m/s. Por qué: con control de velocidad y
  objetos estáticos, el robot apretaba con 50–130 N. Con el reflejo, el
  contacto queda en unos pocos N.
- Seguridad: watchdog de datos del Omni (0.3 s), parada al soltar el botón 0,
  ESC para y manda fuerza cero, y Ctrl+C también para (el manejador de
  señales de rclpy está desactivado para poder publicar la parada).

### 5.2 Háptica
- **v1 / v2 sin retardo: sensor real.** Se tara con B (sin contacto), se
  filtra con un paso bajo (α = 0.25), se aplica un umbral de 1.5 N y una
  ganancia de 0.015 N Omni por N medido. Se pasa a ejes del Omni con **Bᵀ**
  (la fuerza es el vector dual de la velocidad), se satura a
  `haptic_max_force` (0.15 N por defecto, tope 1.0 N) y se limita la
  pendiente. Solo actúa con la háptica armada (H) y el hombre muerto pulsado.
- **v2 con retardo: háptica mediada por modelo.** La fuerza se calcula en
  local: `F = k · penetración · normal`, con la yema **predicha** contra un
  modelo del cubo, la esfera y el suelo (`k = 30 N/m`, radio de yema 1.5 cm).
  Por qué: realimentar el sensor con retardo hace el lazo inestable; con el
  modelo local, el lazo háptico no tiene retardo. Los objetos del modelo se
  leen de Gazebo (T8, ver 5.5).
- **v2: variables de onda (modo ONDAS, T9).** Niemeyer y Slotine adaptado al
  control en velocidad: ẋ_m = velocidad ordenada. Operador con **impedancia
  adaptada**: `u_m = √(b/2)·ẋ_m` (no depende de v_m, así que absorbe la onda que
  vuelve) y fuerza al Omni `−G_w·Bᵀ(b·ẋ_m − √(2b)·v_m)`. La fórmula sin adaptar
  (`u_m = √(2b)·ẋ_m − v_m`) hacía que la onda rebotara entre los dos lados:
  oscilación de periodo 2·RTT y fuerzas que tiraban hacia el objeto
  (comprobado en `prueba_v2_ondas`; datos en `resultados/ondas_sin_adaptar_*`). Remoto:
  `ẋ_sd = √(2/b)·u_s + F_e/b` (saturada a v_max, y después el reflejo de
  contacto) y `v_s = (b·ẋ_s + F_e)/√(2b)` con la velocidad realmente mandada.
  `b = 40 N·s/m` (`wave_impedance`), `G_w = 0.05`. Canal pasivo sea cual sea el
  retardo; a cambio, sensación más blanda y un empujón transitorio al
  arrancar o parar en el aire. El parámetro `experimental_sensor_delay`
  (por defecto false) permite SENSOR con retardo SOLO para la comparativa.
- Modos (tecla M o `haptic_mode`): AUTO (sensor sin retardo, modelo con
  retardo), MODELO, SENSOR (bloqueado si hay retardo) y ONDAS.

### 5.3 Retardo (v2)
- Dos canales `CanalRetardo`: **ida** (órdenes: v, hombre muerto, orientar,
  pinza, tara, posición inicial) y **vuelta** (telemetría: pose, eslabones,
  articulaciones, fuerza, estado). Tienen retardo fijo por sentido (+/−, hasta
  1000 ms), jitter y pérdidas por parámetro, y conservan el orden de los
  paquetes.
- Arquitectura **operador | remoto** dentro del mismo nodo: el lado remoto
  hace los reflejos (contacto, orientación, posición inicial, tara) con datos
  frescos, y el operador solo ve la telemetría retardada. La tara y la
  posición inicial también llegan con retardo.
- Compensación:
  1. `v_max_ef = v_max / (1 + RTT / 0.25 s)`.
  2. **Display predictivo**: yema predicha = yema retardada + ∫ de las
     órdenes enviadas después de la última orden que el robot aplicó
     (`t_orden` en la telemetría).
  3. Reflejo de contacto en el lado remoto.
  4. Háptica por modelo.
- ESC es una parada de emergencia sin retardo (canal independiente). Soltar
  el botón 0 sí llega con retardo, como en un robot real.

### 5.5 Objetos (v2, T8)
- Una sola lista (`objetos_teleop/objetos.json`) para crearlos en Gazebo y
  como respaldo. El **lado remoto** lee de Gazebo la geometría (scene/info,
  cada 2 s en un hilo) y la pose en vivo (pose/info) con `objetos_gazebo.py`,
  y la manda al operador en la telemetría: el operador la recibe con el
  mismo retardo que el resto, como pasaría con dos ordenadores. Las cajas
  giradas se tienen en cuenta (distancia en ejes de la caja y dibujo como
  envolvente de las 8 esquinas). Parámetros `objects_source` (`gazebo` por
  defecto o `file`), `objects_file` y `gz_world`. La interfaz dice de dónde
  salen los objetos.

### 5.4 Interfaz
- v1: ventana pygame de 1024×810 con el estado, por eje (Omni, referencia, v,
  signo, extremo), articulaciones, fuerza bruta y del entorno, háptica y
  avisos de TF.
- v2 (opción 2): ventana de 1280×800. Paneles a la izquierda (estado y
  retardo, tabla yema retardada/predicha, «Yema → objeto: x cm» con colores,
  telemetría, háptica) y **vista superior y lateral** a la derecha: el brazo
  desde la TF, los objetos (el más cercano con borde amarillo), la yema real
  en azul, la predicha en amarillo y la fuerza en rojo. Capturas en
  `pruebas_sim/capturas/`.
- **v2 con cámaras** (`-p ui:=camaras`, 2026-12-10). El profesor dijo que la
  interfaz anterior era demasiado técnica. Diseño nuevo, 1280×800:
  - Una cámara grande (por defecto la vista general, picada desde la derecha
    del robot) y tres pequeñas debajo: desde el eje X, desde el eje Y y la
    cámara de la pinza (mira hacia donde apunta la pinza). Clic en una pequeña
    (o TAB) para verla en grande.
  - A la derecha solo lo necesario: estado (MOVIENDO / PARADO), retardo,
    **distancia de la pinza al objeto más cercano** (cifra, nombre y barra
    que se llena al acercarse; idea del profesor), altura sobre el suelo,
    pinza, háptica y avisos (contacto, tope, sin tarar).
  - Posiciones del Omni y del robot, articulaciones, fuerzas y retardo en
    secciones desplegables cerradas por defecto (solo una abierta).
  - El vídeo es telemetría: llega por el canal de vuelta con el mismo retardo.
    Con retardo se dibuja encima la yema **predicha** (círculo amarillo),
    proyectada con la pose y el campo de visión de cada cámara.
  - **Ancho de banda** (propuesta del profesor, 2026-12-10). La configuración
    de vídeo viaja en las órdenes (canal de ida, con retardo): qué cámaras
    están encendidas, cuál va en grande y el tamaño de captura.
    - Botón ON/OFF en cada cámara pequeña. Una cámara apagada se borra de
      Gazebo (`/world/<mundo>/remove`): no se dibuja ni publica su topic. La
      grande no se puede apagar.
    - Tamaño de captura 320×180 / 640×360 / 960×540: es el del sensor (al
      cambiarlo se vuelven a crear las cámaras).
    - Solo se mandan fotogramas nuevos, en JPEG (calidad 70, OpenCV), por un
      canal de vídeo propio. La grande a tamaño completo y 30 fps; las
      pequeñas a mitad de tamaño y 5 fps.
    - La interfaz muestra los KB/s de vídeo que llegan y lo que serían sin
      comprimir. Medidas en la bitácora (2026-12-10, fluidez).
  - Fuerza de contacto como barra (0-30 N, verde < 5 N, ámbar hasta el
    F_MAX de `control_fuerza.py` (15 N, marcado), rojo por encima). Usa la
    fuerza del entorno tarada (`f_res`) de la telemetría; sin tarar lo dice.

## 6. Controles (v1; la v2 añade +/- por sentido y M)

| Tecla / botón | Acción |
|---|---|
| Botón 0 del stylus / ESPACIO (mantener) | Mover (hombre muerto). Fija la referencia. |
| Botón 1 del stylus | Pinza abierta/cerrada (con rampa). |
| F / G | Abrir / cerrar la pinza poco a poco. |
| I | Ir a la posición inicial (pinza hacia abajo). |
| O | Mantener la pinza hacia abajo (ON/OFF). |
| R | Fijar la referencia actual. |
| B | Tarar la fuerza (quieto y sin contacto). |
| H | Armar/desarmar la háptica (requiere `enable_haptics:=true` y B). |
| 1 / 2 / 3 | Invertir el eje X / Y / Z. |
| + / − | Retardo (v1: solo órdenes; v2: por sentido). |
| M (v2) | Modo háptico AUTO / MODELO / SENSOR / ONDAS. |
| J/L, Y/K, U/M (v1) | Offset visual X/Y/Z del marcador de RViz (no mueve el robot). |
| P (v1) | Guardar axis_map y offset en `/alumno/gravity_well_config.json`. |
| ESC | Parar, fuerza cero y salir. |

Parámetros (`--ros-args -p nombre:=valor`): `enable_haptics`, `haptic_sign`,
`haptic_max_force`, `pos_scale` (0.001 si el Omni da mm), `gain`, `deadzone`,
`v_max`, `omni_pose_topic`, `omni_buttons_topic`, `omni_force_topic`,
`deadman_button`, `gripper_button`, `contact_block`, `home_on_start`,
`home_position`. Solo v2: `delay_ms`, `jitter_ms`, `packet_loss`,
`model_stiffness`, `orient_down`, `objects_source` (`gazebo`/`file`),
`objects_file` (JSON con la lista de objetos), `gz_world`, `haptic_mode`,
`wave_impedance`, `experimental_sensor_delay` (solo pruebas).

## 7. ESTADO (actualizar siempre)

### Probado con el Omni REAL (sesión del 2026-11-26)
- Fases 1–3 de la guía: contenedor, Gazebo, Omni, objetos creados y robot
  movido con el Omni usando la v1. ✔
- Fase 4: **no se podía girar la pinza** (salía apuntando hacia arriba), así
  que no se podía tocar desde arriba. Se resolvió con la posición inicial
  automática, **que aún no se ha probado con el Omni real**.
- Fase 4: al acercar el robot de lado a la esfera, **se para y no avanza**,
  es decir, el bloqueo por contacto funciona. ✔
- Todavía no se han pasado los valores de la plantilla de la guía ([2a]…[5d]).

### Probado SOLO en simulación (pruebas automáticas, Omni falso)
- v1: posición inicial desde la vertical en ~22 s (zz = −1.0); la orientación
  se mantiene al teleoperar; el contacto se bloquea y cede (de 50 N a ~2 N);
  el signo de la fuerza es correcto.
- v2: posición inicial con RTT de 600 ms; display predictivo (adelanto de
  ≈ v·RTT ≈ 2 cm); contacto con la esfera medido a z = 0.152 (cima 0.150);
  fuerza al Omni hacia arriba (+y Omni) en los modos sensor (0.26 N) y modelo
  (0.40 N); fuerza cero al soltar el hombre muerto.
- 2026-12-03, todo repetido **dentro de `kinova-phantom_container`** con
  `pruebas_sim/ejecutar_en_contenedor.sh`: v1 home y contacto, v2 háptica,
  retardo_vistas y home_retardo pasan como antes (sensor 0.19 N, modelo
  0.40 N, contacto en la esfera a z = 0.149, home con RTT 600 ms en ~27 s).
- **T8** (`prueba_v2_objetos`): los 4 objetos llegan de Gazebo; al mover y
  girar 45° el cubo móvil con `set_pose`, el operador lo ve en su sitio y
  giro (con 300 ms, a los 0.35 s); distancia a la caja girada correcta.
  TODO OK.
- **T9** (`prueba_v2_ondas`, lazo cerrado con operador virtual): ver la
  tabla en la memoria (`docs/memoria/resultados_ondas.tex`). ONDAS a 300 ms:
  la menor fuerza de contacto (media de 2.6 N frente a 10–12 N), sin
  oscilación en el aire una vez adaptada la impedancia, pero con una fuerza
  intermitente en la mano. MODELO: el más suave (stylus quieto) y se
  adelanta 0.8 s al contacto. SENSOR a 300 ms: no se inestabiliza en esta
  prueba, pero la fuerza llega 0.36 s tarde (sigue bloqueado).

### Tablero de tareas (pendiente)
Para coger una tarea: pon tu nombre en «Responsable», cambia el estado a
«en curso», haz commit y push **antes de empezar** (así nadie la duplica) y
trabaja en una rama propia. Estados: `libre` · `en curso` · `hecha` ·
`bloqueada`.

| ID | Tarea | Necesita | Responsable | Estado |
|----|-------|----------|-------------|--------|
| T1 | Fases 4 y 5 de la guía con el Omni real: posición inicial, tara, contacto desde arriba, signo y sensación de la háptica, `haptic_max_force` cómodo. Rellenar la plantilla de la guía y pegar los resultados en la sección 7. | Laboratorio + Omni | | libre |
| T2 | Fase 5B: v2 con el Omni real (opción 2 sin mirar Gazebo, retardo de 0/300/1000 ms, háptica por modelo). | Laboratorio + Omni (después de T1) | | libre |
| T3 | Ajustes con los resultados de T1/T2: `axis_map`, signos, `pos_scale`, botones, ganancias, y dejarlos como valores por defecto. | Resultados de T1 | | libre |
| T4 | Memoria técnica: diseño de la interfaz, opciones elegidas y por qué (base: sección 5 de este documento), figuras con las capturas de `pruebas_sim/capturas/` y resultados de las pruebas. | Nada (se puede empezar ya) | Mario (Claude) | borrador hecho en `docs/memoria/`; faltan los resultados con el Omni real (marcados en naranja como «pendiente») |
| T5 | Vídeo demostrativo: uso de la interfaz, contacto y háptica, retardo con y sin compensación, opción 2. Guion primero. | T1, T2 | | libre |
| T6 | Presentación para el turno de prácticas. | T4 | | libre |
| T7 | Punto extra: operador y robot en dos ordenadores (misma red, `--net=host`, mismo `ROS_DOMAIN_ID`). Probar primero con `ros2 topic hz` entre ellos. | Dos PCs en el laboratorio | | libre |
| T8 | Mejora: leer la posición real de los objetos de Gazebo (o generar `objects_file` desde `anadir_objetos.sh`) para que la vista y el modelo háptico de la v2 no dependan de valores fijos. Probar con `pruebas_sim/`. | Nada (sin hardware) | Mario (Claude) | hecha (en simulación) |
| T9 | Opcional, para la memoria: variables de onda como alternativa a la háptica por modelo y comparación con retardo. | Nada (sin hardware) | Mario (Claude) | hecha (en simulación); falta probar la sensación con el Omni real (fase 5B.3) |
| T11 | Interfaz con cámaras (petición del profesor): `interfaz_camaras.py` + `camaras_gazebo.py`. Siguiente: probarla con el Omni real. | GPU NVIDIA | Antonio (Claude) | hecha en simulación (rama `antonio/interfaz-camaras`, ver `INTERFAZ_CAMARAS.md`); falta probarla con el Omni real |
| T10 | Suavizar el ciclo límite del reflejo de contacto (la fuerza oscila entre 2 y 40 N en todos los modos): admitancia continua en vez de conmutar por umbral. | Nada (sin hardware) | | libre |

### Limitaciones conocidas
- Objetos de Gazebo: solo se reconocen cajas y esferas (la primera visual
  de cada modelo, sin su offset). El robot y el suelo se ignoran.
- La v1 sigue con los objetos solo en Gazebo (no los dibuja).
- El sensor solo mide los contactos de la pinza (lo que cuelga de
  `joint_7`), no los del resto del brazo.
- Contra el **suelo**, la muñeca solo mide ~2 N al tocar y ~0.7 N empujando
  (`prueba_v1_contacto`, 2026-12-03), mientras que contra la esfera mide
  8–40 N. Parece que la fuerza se queda en los dedos (sin comprobar). En el
  modo MODELO de la v2 el suelo está en el modelo y sí da fuerza.
- La fuerza de contacto oscila entre ~2 y 40 N en todos los modos: es un
  ciclo límite del reflejo (bloquear, ceder, volver a tocar). Ver T10.
- Con el reflejo de contacto, el aviso de contacto puede parpadear en el
  límite (la pinza cede y vuelve a tocar); es normal.
- La v1 solo retrasa las órdenes; el retardo completo está en la v2.

## 8. Para empezar (compañeros) y cómo colaborar

Repositorio (privado): https://github.com/Halcon001/practica4-teleoperacion.
Pide a Joan que te añada como colaborador.

**1. Clonar en `~/Teleoperacion`**, que es la carpeta que el Docker monta
como `/alumno`. Si ya existe esa carpeta, renómbrala antes.
```bash
git clone https://github.com/Halcon001/practica4-teleoperacion.git ~/Teleoperacion
```
Para clonar y hacer push, GitHub pide como contraseña un *Personal access
token* (Settings → Developer settings → Tokens (classic), permiso `repo`),
no la contraseña normal.

**2a. Si usas Claude (Claude Code, incluido en Claude Pro)**
```bash
cd ~/Teleoperacion && claude
```
`CLAUDE.md` le carga automáticamente `AGENTS.md` y este documento. Pídele,
por ejemplo: «lee el contexto y coge la tarea T4» o «vamos a hacer T1,
guíame por la guía de pruebas». En claude.ai (web), en cambio, no ve el repo:
adjunta `CONTEXTO_PROYECTO.md` y los archivos que vayas a tocar.

**2b. Si usas ChatGPT**
- **Codex** (CLI o el de chatgpt.com conectado a GitHub): lee `AGENTS.md`
  automáticamente. Dile: «lee CONTEXTO_PROYECTO.md y coge la tarea T8».
- **Chat normal**: no ve el repo. Pégale o adjunta primero `AGENTS.md` y
  `CONTEXTO_PROYECTO.md` y después los archivos que vaya a modificar. Los
  cambios los aplicas tú, los pruebas y haces commit.

**3. Flujo de trabajo** (detalle en `AGENTS.md`)
```bash
git pull                                  # siempre antes de empezar
git checkout -b <nombre>/<tarea>          # p. ej. ana/T4-memoria
# ... trabajar y probar (py_compile y/o pruebas_sim) ...
git add -A && git commit -m "T4: borrador de diseño de la interfaz"
git push -u origin <nombre>/<tarea>       # y abrir un Pull Request en GitHub
```
Al acabar: actualiza la sección 7 (estado y tablero) y la 9 (bitácora).
Reglas importantes: no contradecir la sección 2 sin pruebas; no tocar los
límites de seguridad del Omni; decir siempre si algo está probado con el
Omni real, en simulación o sin probar.

## 9. Bitácora (añadir al final; fecha, quién/qué IA, qué y resultado)
- 2026-11-26 (Claude, sesión con Joan):
  - Revisado el código de `gen3_ft_sim` y corregido el tipo de `/wrist_ft`
    (Wrench) y el frame de control (`base_link`).
  - Añadidos: feedback del extremo, botones del Omni, reflejo de contacto con
    admitancia, parada segura con Ctrl+C, posición inicial con la pinza hacia
    abajo y la v2 completa (retardo + opción 2).
  - Creados la guía de pruebas, las pruebas automáticas en `pruebas_sim/` y
    este documento.
  - Pruebas reales hasta la fase 4 (ver sección 7).
- 2026-12-03 (Claude, con Joan): repositorio subido a GitHub (privado);
  añadidos el tablero de tareas (sección 7) y la guía de inicio para quienes
  usan Claude o ChatGPT (sección 8).
- 2026-12-03 (Claude, con Mario): repo clonado en
  `~/Teleoperacion/practica4-teleoperacion`; todo probado dentro de
  `kinova-phantom_container` (el Omni no estaba conectado: nada probado con
  el Omni real).
  - Nuevo `pruebas_sim/ejecutar_en_contenedor.sh` (pruebas dentro del
    contenedor abierto, con `ROS_DOMAIN_ID=88` y `GZ_PARTITION=p4sim`); las
    rutas de capturas de las pruebas ya no dependen de `/alumno`.
  - **T8**: `objetos.json` + `crear_objetos.py` (4 objetos, uno móvil);
    `objetos_gazebo.py`; la v2 lee los objetos de Gazebo en el lado remoto y
    los manda por la telemetría; cajas giradas. `prueba_v2_objetos`: TODO OK.
  - **T9**: modo ONDAS en la v2. La primera versión (sin adaptar la
    impedancia) rebotaba: oscilación de periodo 2·RTT y fuerza que tiraba
    hacia el objeto. Corregido con `u_m = √(b/2)·ẋ_m`. Comparativa en lazo
    cerrado en `prueba_v2_ondas` (CSV + gráfica).
  - **T4**: borrador de la memoria en `docs/memoria/` (LaTeX, estilo de la
    P3), con los resultados de simulación; lo del Omni real queda en naranja
    como «pendiente».
  - Guía: objetos nuevos y fase **5B** (v2 con el Omni real) con su
    plantilla.
- 2026-12-10 (Claude, con Mario, laboratorio con el Omni REAL):
  - Nuevo `control_fuerza.py`: control híbrido fuerza/velocidad del contacto
    (tangencial en velocidad, normal en fuerza con F_d proporcional al empuje)
    en v1 y v2, en lugar del reflejo por umbral. En simulación
    (`prueba_v1_fuerza`): media cerca de F_d, pero picos de 70-130 N al
    impactar (contacto rígido). Se apaga con la pinza cerrada (el peso del
    objeto frenaba la subida a 4 mm/s; comprobado con el Omni real).
  - Háptica v1 (Omni real): no se notaba (ganancia 0.015 y rampa 0.6 N/s).
    Ahora ganancia 0.05, rampa 2 N/s (con 4 N/s el driver saltó con «Device
    exceeded the maximum velocity limit»; se recupera relanzando el driver),
    intensidad = máx(medida, F_d). Con la pinza cerrada se resta el peso del
    objeto en ~1 s (si no, desviaba el stylus y los ejes). Amortiguamiento
    local siempre activo (AMORT_LIBRE 1.5, +AMORT_CARGA 3.0 N/(m/s) con la
    pinza cerrada). Probado con el Omni real: «ya va bien».
  - v1: parámetro `delay_ms` (antes se ignoraba), máximo 1000 ms.
  - v2: mismas mejoras de háptica (amortiguamiento salvo en ONDAS, resta del
    peso en SENSOR, rampa ≤ 2 N/s); compensación más suave
    (T0 = 0.6 s, mínimo 0.025 m/s; con T0 = 0.25 y 1000 ms el robot apenas se
    movía) y parámetro `compensation` (false para la prueba 2.5). Con el Omni
    real: a 300 ms se mueve pero cuesta; los cambios de compensación, SIN probar.
- 2026-12-10 (Claude, con Antonio): **T11, interfaz con cámaras** (rama
  `antonio/interfaz-camaras`, sobre `mario/botones-omni`; resumen para
  integrarla en `INTERFAZ_CAMARAS.md`).
  - Diagnóstico de las cámaras en Gazebo: se caía por el `Sensors` duplicado
    (mundo + robot) y sin GPU NVIDIA. Nuevo `lanzar_sim_camaras.sh`.
  - Nuevos `camaras_gazebo.py` e `interfaz_camaras.py`; la v2 los usa con
    `-p ui:=camaras` (por defecto sigue la interfaz clásica). Cambios en la
    v2: parámetro `ui`, imágenes en la telemetría, clic/TAB y `dist_cercano`
    (distancia al objeto más cercano sin contar el suelo).
  - `pruebas_sim/prueba_v2_camaras.py` con `ejecutar_camaras.sh`: llegan las
    4 cámaras (640×360, ~13 fps), la de la pinza va con el extremo (3 cm) y la
    distancia se calcula. RESULTADO: TODO OK. Capturas `v3_camaras_*.png`.
    Sin probar con el Omni real.
- 2026-12-10 (Claude, con Antonio): **T11, ancho de banda del vídeo**
  (propuesta del profesor): ON/OFF por cámara (se borran de Gazebo),
  tamaño de captura seleccionable, JPEG y solo fotogramas nuevos, medida de
  KB/s en la interfaz. `prueba_v2_camaras`: TODO OK (medidas en la sección
  5.4). Arreglado también el arranque con GPU en portátiles (variables PRIME).
- 2026-12-10 (Claude, con Antonio): **fluidez de la interfaz con cámaras**.
  - Causa de los tirones: las llamadas a servicios de gz.transport desde
    Python no sueltan el GIL mientras esperan (medido: otro hilo pasa de 944
    a 10 vueltas/s), así que congelaban la v2 entera 1-3 s cada poco.
  - **`objetos_gazebo.py` (cambio en código de Mario)**: `scene/info` ya no se
    pide cada 2 s, sino al arrancar y cuando `pose/info` trae un objeto
    `_teleop` desconocido. Las poses siguen en vivo por `pose/info`.
  - `camaras_gazebo.py`: crear/borrar/mover cámaras en un subproceso
    (`camaras_gazebo.py --servidor`); vídeo por un canal propio con el
    retardo de vuelta (cada fotograma en cuanto llega); sensores a 30 fps;
    la interfaz solo reescala cuando llega un fotograma nuevo.
  - Resultado (`prueba_v2_camaras`, TODO OK): la grande a 29.5 fps estables,
    las pequeñas a 5 fps; 4 cámaras a 640×360 ≈ 340 KB/s (sin comprimir
    ≈ 22 MB/s); solo la grande ≈ 115 / 285 / 515 KB/s a 320×180 / 640×360 /
    960×540.
- 2026-12-11 (Claude, con Antonio): **barra de fuerza** en la interfaz con
  cámaras. `prueba_v2_camaras` ahora tara, baja hasta tocar el cubo móvil y
  captura la barra en el pico (16.5 N, `v3_camaras_fuerza.png`). TODO OK.
- 2026-12-11 (Claude, con Antonio): **interfaz con cámaras más humana**:
  objetivo marcado en la cámara grande (clic para elegirlo), borde según la
  cercanía, botones clicables, guía de arranque y letra más grande. Nueva
  `pruebas_sim/prueba_v2_propuestas.py`: TODO OK. pygame con
  `SDL_FRAMEBUFFER_ACCELERATION=0` (con las variables PRIME fallaba al abrir
  la ventana). Solo en simulación.
  Botones finales: Calibrar sensor, Háptica y Parar y salir; se quitaron
  los de posición inicial y pinza hacia abajo (mueven el robot solo y se
  pierde la realimentación de fuerza en el Omni).
- 2026-12-16 (Claude, con Mario): `antonio/interfaz-camaras` unida a `main`
  (avance directo, sin cambios de código). `prueba_v2_camaras` y
  `prueba_v2_propuestas`: TODO OK; `prueba_v2_haptica` pasa. Nuevo
  `lanzar_practica4.sh`, probado en `kinova-phantom_container` con Gazebo, los
  objetos y la v2 con cámaras (28 fps); la parte del Omni, SIN probar (no estaba
  conectado). La interfaz con cámaras sigue sin probarse con el Omni real.
  No existe en ninguna rama una esfera de seguridad alrededor de la pinza con
  parada y rearme.
