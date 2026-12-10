# Pruebas sin Omni (Gazebo sin pantalla)

Sirven para comprobar cambios en el control, la háptica o la interfaz **sin
el Phantom Omni ni el laboratorio**. Solo hace falta Docker con la imagen
`kinova-phantom` cargada.

`ejecutar.sh` arranca un contenedor **aislado** (`p4sim`: sin `--net=host`,
con `ROS_DOMAIN_ID=88`) y un Gazebo solo con el servidor, con el robot
**vertical como en la realidad**. Después carga el script de teleoperación
como módulo, le pasa un Omni falso y llama directamente a sus funciones.
Al terminar para el contenedor. No interfiere con una sesión real abierta.

**Dentro del contenedor ya abierto** (el del alias `omni`,
`kinova-phantom_container`), sin crear otro: `ejecutar_en_contenedor.sh`.
Usa `ROS_DOMAIN_ID=88` y `GZ_PARTITION=p4sim`, así que tampoco interfiere con
un Gazebo u Omni reales abiertos en el mismo contenedor. Mismos argumentos:

```bash
bash pruebas_sim/ejecutar_en_contenedor.sh pruebas_sim/prueba_v2_objetos.py teleop_omni_kinova_p4_v2.py
TIEMPO=900 bash pruebas_sim/ejecutar_en_contenedor.sh pruebas_sim/prueba_v2_ondas.py teleop_omni_kinova_p4_v2.py
```

Con un contenedor nuevo y aislado (`p4sim`):

```bash
cd ~/Teleoperacion
bash pruebas_sim/ejecutar.sh pruebas_sim/prueba_v1_home.py         teleop_omni_kinova_p4_haptica.py
bash pruebas_sim/ejecutar.sh pruebas_sim/prueba_v1_contacto.py     teleop_omni_kinova_p4_haptica.py
bash pruebas_sim/ejecutar.sh pruebas_sim/prueba_v2_home_retardo.py teleop_omni_kinova_p4_v2.py
bash pruebas_sim/ejecutar.sh pruebas_sim/prueba_v2_haptica.py      teleop_omni_kinova_p4_v2.py
bash pruebas_sim/ejecutar.sh pruebas_sim/prueba_v2_retardo_vistas.py teleop_omni_kinova_p4_v2.py
bash pruebas_sim/ejecutar.sh pruebas_sim/sonda_estado.py
```

| Prueba | Qué comprueba | Resultado esperado (2026-11-26) |
|---|---|---|
| `prueba_v1_home` | Posición inicial desde la vertical y que la orientación se mantiene al teleoperar | Llega en ~25 s a (0.45, 0, 0.45) con zz = −1.0 |
| `prueba_v1_contacto` | Orientación (O), tara y bajada hasta el contacto con bloqueo y cesión | «CONTACTO»; vz ≈ 0 o retirada (≤ +0.02 m/s); la fuerza oscila mientras cede |
| `prueba_v2_home_retardo` | Posición inicial con un RTT de 600 ms | Llega igual y la teleoperación va más lenta |
| `prueba_v2_haptica` | Fuerza que se mandaría al Omni con el sensor (0 ms) y con el modelo (300 ms) | +y Omni (hacia arriba), unos 0.26 y 0.40 N, y 0 al soltar |
| `prueba_v2_retardo_vistas` | Predicción con retardo y contacto con la esfera; guarda capturas | Yema predicha unos 2 cm por delante; contacto a z ≈ 0.15 |
| `prueba_v2_objetos` | T8: objetos leídos de Gazebo; mover y girar el cubo móvil con `set_pose` y ver que el operador lo ve (y tarde con retardo) | «RESULTADO: TODO OK»; con 300 ms lo ve a ~0.35 s |
| `prueba_v2_ondas` | T9: háptica con retardo en lazo cerrado con un operador virtual (masa-muelle-amortiguador): SENSOR 0/300 ms, MODELO 300 ms, ONDAS 0/300 ms | Métricas por caso, CSV en `resultados/` y `capturas/comparativa_ondas.png` |
| `prueba_v2_camaras` | Interfaz con cámaras (`ui:=camaras`). Se lanza con `ejecutar_camaras.sh` (GPU NVIDIA + pantalla) | Llegan las 4 cámaras, la de la pinza en el extremo, «TODO OK» y capturas `v3_camaras_*.png` |
| `sonda_estado` | Muestra la pose del extremo, la de las yemas y la fuerza | |

Notas:
- `prueba_v1_contacto` empieza moviendo el robot desde donde esté. En una
  simulación nueva primero hace la posición inicial (por defecto,
  `home_on_start`).
- Las capturas de la interfaz v2 se guardan en `pruebas_sim/capturas/`.
- Las pruebas v2 crean antes los objetos de `objetos_teleop/objetos.json`.
- Si sale `Timed out when getting world names`, el servidor de Gazebo no ha
  arrancado: mira `docker exec p4sim tail /tmp/sim.log` mientras corre.
