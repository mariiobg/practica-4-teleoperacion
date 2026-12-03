# Pruebas sin Omni (Gazebo sin pantalla)

Sirven para comprobar cambios en el control, la háptica o la interfaz **sin
el Phantom Omni ni el laboratorio**. Solo hace falta Docker con la imagen
`kinova-phantom` cargada.

`ejecutar.sh` arranca un contenedor **aislado** (`p4sim`: sin `--net=host`,
con `ROS_DOMAIN_ID=88`) y un Gazebo solo con el servidor, con el robot
**vertical como en la realidad**. Después carga el script de teleoperación
como módulo, le pasa un Omni falso y llama directamente a sus funciones.
Al terminar para el contenedor. No interfiere con una sesión real abierta.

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
| `sonda_estado` | Muestra la pose del extremo, la de las yemas y la fuerza | |

Notas:
- `prueba_v1_contacto` empieza moviendo el robot desde donde esté. En una
  simulación nueva primero hace la posición inicial (por defecto,
  `home_on_start`).
- Las capturas de la interfaz v2 se guardan en `pruebas_sim/capturas/`.
- Si sale `Timed out when getting world names`, el servidor de Gazebo no ha
  arrancado: mira `docker exec p4sim tail /tmp/sim.log` mientras corre.
