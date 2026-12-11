# Interfaz con cámaras (T11): qué es y cómo integrarla

> Nota para el grupo y para su asistente (Claude, Codex…). Rama
> `antonio/interfaz-camaras`, hecha por Antonio con Claude el 2026-12-10,
> sobre `mario/botones-omni`. Probada **solo en simulación** (sin Omni real).

## Qué es

El profesor dijo que la interfaz de la v2 era demasiado técnica. Esta rama
añade una interfaz nueva para la v2, **opcional**: se activa con
`-p ui:=camaras`. Sin ese parámetro sale la interfaz de siempre, así que no
cambia nada de lo que ya funciona.

- Una cámara de Gazebo en grande (vista general, picada desde la derecha del
  robot) y tres pequeñas debajo: desde el eje X, desde el eje Y y la cámara de
  la pinza. Clic en una pequeña (o TAB) para verla en grande.
- A la derecha, solo lo necesario: estado, retardo, **distancia de la pinza al
  objeto más cercano** (idea del profesor), **fuerza de contacto como barra**
  (0-30 N; verde < 5 N, ámbar hasta 15 N —el F_MAX de `control_fuerza.py`,
  marcado en la barra— y rojo por encima), pinza, háptica y avisos.
- Posiciones, articulaciones, fuerzas y retardo en secciones desplegables,
  cerradas por defecto.
- Más humana: anillo sobre cada objeto en la cámara grande y el objetivo en
  amarillo con su distancia (clic en un objeto para elegirlo); borde de la
  cámara grande verde/ámbar/rojo según la cercanía; botones clicables
  (Calibrar sensor, Háptica, Parar y salir; siguen sus teclas). A propósito
  no hay botones que muevan el robot solo (posición inicial, pinza hacia
  abajo): se pierde la realimentación de fuerza en el Omni; siguen las
  teclas I y O y guía de arranque paso a paso que se esconde al
  terminar.
- **Ancho de banda** (propuesta del profesor): botón ON/OFF por cámara (una
  apagada se borra de Gazebo y no manda nada), tamaño de captura
  320×180 / 640×360 / 960×540, vídeo en JPEG y solo fotogramas nuevos. La
  interfaz muestra los KB/s y los fps.
- El vídeo va por un canal con el mismo retardo que la telemetría, y con
  retardo se dibuja encima la posición predicha de la pinza.

Capturas: `pruebas_sim/capturas/v3_camaras_*.png`.

## Archivos

| Archivo | Cambio |
|---|---|
| `interfaz_camaras.py` | Nuevo. Interfaz del operador (solo dibuja y gestiona clics). |
| `camaras_gazebo.py` | Nuevo. Lado del robot: crea/borra las cámaras, mueve la de la pinza, comprime y manda los fotogramas. Las llamadas a servicios de Gazebo van en un subproceso (`camaras_gazebo.py --servidor`). |
| `lanzar_sim_camaras.sh` | Nuevo. Lanza Gazebo como T1, pero con el mundo sin el `Sensors` duplicado. |
| `teleop_omni_kinova_p4_v2.py` | Solo añadidos, todos bajo `ui == 'camaras'` salvo `dist_cercano`: parámetro `ui`, canal de vídeo, imágenes y config de cámaras en telemetría/órdenes, clic y TAB, y `dist_cercano` (distancia al objeto más cercano sin contar el suelo). **No cambia el control ni la háptica**: `prueba_v2_haptica` da lo mismo que antes. |
| `objetos_gazebo.py` | **Cambio en código de Mario, revisadlo.** `scene/info` ya no se pide cada 2 s, sino al arrancar y cuando `pose/info` trae un objeto `_teleop` nuevo. Motivo: la llamada bloquea todo el proceso de Python mientras espera (gz.transport no suelta el GIL) y con las cámaras congelaba la v2 1-3 s cada vez. Las poses siguen llegando en vivo por `pose/info`. |
| `pruebas_sim/prueba_v2_camaras.py`, `pruebas_sim/ejecutar_camaras.sh` | Nuevos. Prueba automática de la interfaz con cámaras. |
| `CONTEXTO_PROYECTO.md`, `GUIA_PRUEBAS_P4.txt`, `pruebas_sim/README.md` | Documentación: hechos de las cámaras (sección 2), archivos (4), diseño (5.4), tarea T11, bitácora y fase 5B.6 de la guía. |

## Cómo integrarla en vuestra rama

```bash
git fetch origin
git merge origin/antonio/interfaz-camaras     # desde vuestra rama de trabajo
python3 -m py_compile teleop_omni_kinova_p4_v2.py interfaz_camaras.py camaras_gazebo.py objetos_gazebo.py
```

La rama ya está puesta encima del último commit de `mario/botones-omni`
(`4903e37`), así que el merge debería ser directo. Si habéis tocado después la
v2 o `CONTEXTO_PROYECTO.md`, los conflictos serán en zonas pequeñas: en la v2,
quedaos con lo vuestro y añadid los bloques `ui`/`camaras`/`estado_ui`/
`canal_video`/`dist_cercano`.

## Cómo lanzarla (requisitos importantes)

Las cámaras necesitan la **GPU NVIDIA** dentro del contenedor y lanzar Gazebo
con nuestro script (detalle en `GUIA_PRUEBAS_P4.txt`, fase 5B.6):

```bash
# host: añadir al docker run de siempre
--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
-e __NV_PRIME_RENDER_OFFLOAD=1 -e __GLX_VENDOR_LIBRARY_NAME=nvidia
# T1 (dentro), en vez del ros2 launch:
bash /alumno/lanzar_sim_camaras.sh
# T4:
python3 /alumno/teleop_omni_kinova_p4_v2.py --ros-args -p ui:=camaras \
  -p enable_haptics:=true -p haptic_max_force:=0.4
```

- Sin `--gpus all`, Gazebo se cae al crear la primera cámara.
- Sin las dos variables PRIME (portátiles con gráfica integrada), todo se dibuja
  con la CPU: la simulación va al 1 % del tiempo real y la imagen a tirones.
- Sin `lanzar_sim_camaras.sh`, Gazebo se cae al crear la primera cámara
  ("Scene already exists").

- Si pygame falla con «BadValue ... X_GLXCreateContext», es por las
  variables PRIME; `interfaz_camaras.py` ya pone
  `SDL_FRAMEBUFFER_ACCELERATION=0` para evitarlo.

## Prueba sin Omni

```bash
bash pruebas_sim/ejecutar_camaras.sh pruebas_sim/prueba_v2_camaras.py teleop_omni_kinova_p4_v2.py
```

Y la de las mejoras de la interfaz (objetivo, botones, guía, borde):
`pruebas_sim/prueba_v2_propuestas.py`, igual. Resultado esperado en las dos: «RESULTADO: TODO OK», la grande a ~30 fps y las medidas de
ancho de banda (4 cámaras a 640×360 ≈ 340 KB/s frente a ≈ 22 MB/s sin
comprimir).

## Pendiente

- Probarla con el Omni real.
