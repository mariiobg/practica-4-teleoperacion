PRÁCTICA 4 — KINOVA GEN3 EN GAZEBO + PHANTOM OMNI REAL (LAN)
============================================================

EL ARCHIVO teleop_omni_kinova_p4_haptica.py es la versión NUEVA del
programa de teleoperación con retroalimentación háptica.

Conserva la transformación del pozo de gravedad:
   (x_visual, y_visual, z_visual) = (-x_omni, z_omni, y_omni)
El offset del gravity_well_config.json es SOLAMENTE VISUAL.

DATOS COMPROBADOS EN EL CÓDIGO DE gen3_ft_sim (imagen kinova-phantom)
- /tool_twist_vel: gen3_cartesian_controller construye el Jacobiano en
  base_link, así que la velocidad lineal se interpreta en base_link (NO en
  la pinza, aunque el topic se llame "tool"). No existe ningún frame "tool".
- /wrist_ft es geometry_msgs/msg/Wrench (SIN cabecera ni frame_id). El
  sensor está en joint_7 con <frame>child</frame>, o sea bracelet_link, y
  measure_direction child_to_parent: tras tarar, el residuo es la fuerza
  que el entorno ejerce sobre la pinza. El script la rota a base_link con
  la TF que publica robot_state_publisher.
- El extremo es end_effector_link; su posición en base_link (TF) se
  muestra en la interfaz.

REQUISITOS
- Docker kinova-phantom arrancado con --net=host y la carpeta
  ~/Teleoperacion montada en /alumno.
- Phantom Omni LAN emparejado en Touch_Setup; nodo sensable_phantom ejecutándose.
- Gazebo con gen3_ft_sim ejecutándose (use_force_torque:=true).
- Solo Kinova SIMULADO. /arm/servo_cf se envía al PHANTOM OMNI REAL.

ARRANQUE (cada terminal nueva: docker exec -it kinova-phantom_container bash)
  T1 (host):  sudo docker run --shm-size=1g --privileged --ulimit memlock=-1 \
                --ulimit stack=67108864 --rm -it --net=host -e DISPLAY \
                -v /tmp/.X11-unix:/tmp/.X11-unix:rw --name kinova-phantom_container \
                --cpuset-cpus=0-3 -v $HOME/Teleoperacion:/alumno -v /run/udev:/run/udev \
                kinova-phantom
              (antes, en el host: xhost +local:root)
  T1 (docker): ros2 launch gen3_ft_sim gen3_ft_sim.launch.py robot_type:=gen3 \
                 dof:=7 gripper:=robotiq_2f_140 use_force_torque:=true
  T2 (docker): Phantom (igual que con omni_teleop.py):
                 cd /teleoperacion/phantom && ./start_omni_USB.sh   (o LAN)
                 ros2 run sensable_phantom sensable_phantom
  T3 (docker): comprobar topics:
                 ros2 topic list | grep -E "arm|wrist|tool_twist"
                 ros2 topic info /wrist_ft     (debe decir geometry_msgs/msg/Wrench)
                 ros2 topic hz /arm/measured_cp
               Si en omni_teleop.py hizo falta pos_scale:=0.001, pasarlo
               también aquí (-p pos_scale:=0.001).

PARÁMETROS DEL SCRIPT (--ros-args -p nombre:=valor)
  enable_haptics (false)   crea el publicador de fuerza al Omni real
  omni_pose_topic (/arm/measured_cp)   omni_force_topic (/arm/servo_cf)
  omni_buttons_topic (/arm/front, sensor_msgs/Joy)
  deadman_button (0)  gripper_button (1)   pos_scale (1.0; 0.001 si mm)
  gain (2.0)  deadzone (0.005)  v_max (0.10, tope 0.2)   como omni_teleop.py
  ft_topic (/wrist_ft)     ft_frame (bracelet_link)
  control_frame (base_link)  ee_frame (end_effector_link)
  haptic_sign (1.0)        cambiar a -1.0 solo si la fuerza sale al revés
  haptic_max_force (0.15)  N, tope absoluto 1.0 N
  contact_block (true)     anula la velocidad que empuja contra un objeto

A) AÑADIR OBJETOS A GAZEBO (otra terminal dentro de Docker):
    source /opt/ros/jazzy/setup.bash
    source /teleoperacion/control/install/setup.bash
    bash /alumno/objetos_teleop/anadir_objetos.sh

B) PRUEBA SIN FUERZAS FÍSICAS (otra terminal dentro de Docker):
    source /opt/ros/jazzy/setup.bash
    source /teleoperacion/control/install/setup.bash
    python3 /alumno/teleop_omni_kinova_p4_haptica.py

C) HABILITAR POSIBILIDAD DE FUEZA HÁPTICA REAL, SOLO TRAS CALIBRAR
   LAS TRANSFORMACIONES Y COMPROBAR EL SENTIDO DE LA FUERZA:
    python3 /alumno/teleop_omni_kinova_p4_haptica.py --ros-args \
      -p enable_haptics:=true

   No ejecutar el pozo de gravedad ni el teleop por teclado a la vez.

CONTROLES
- Botón 0 del stylus (mantener): igual que ESPACIO (hombre muerto).
- Botón 1 del stylus: alternar pinza abierta/cerrada.
- R: poner el Omni en la referencia actual.
- ESPACIO (mantener): permitir movimiento del Kinova y fuerzas si están armadas.
- F/G: abrir/cerrar pinza.
- B: tarar la fuerza de la muñeca, con el Kinova quieto, SIN tocar objetos.
- H: armar/desarmar retroalimentación háptica física.
- 1/2/3: invertir el sentido del movimiento, y desarmar haptica.
- +/-: retardo de comunicación simulado; con retardo >0 la háptica
  se deshabilita automáticamente para evitar una respuesta peligrosa.
- J/L, Y/K, U/M: offset VISUAL X/Y/Z (no afecta a la fuerza).
- P: guardar axis_map y offset en /alumno/gravity_well_config.json.
- ESC: detener velocidades, enviar fuerza cero y salir.

IMPORTANTE PARA ACTIVAR HAPTICA
1. Hacer primero pruebas con enable_haptics:=false, comprobando que
   se mueve el Kinova correctamente y que cambia el sensor /wrist_ft.
   Comprobación del signo (sin háptica): pulsar B sin contacto, bajar la
   pinza encima del cubo y mirar "Entorno en base_link": Fz debe salir
   POSITIVA (el cubo empuja la pinza hacia arriba). Si sale negativa,
   usar -p haptic_sign:=-1.0 en el paso C.
2. Cerrar la prueba sin fuerzas y ejecutar de nuevo con
   -p enable_haptics:=true, tras validar las transformaciones.
3. En esta ejecución, sin contacto con ningún objeto, dejar la muñeca
   inmóvil y pulsar B para tarar el sensor. Después pulsar H con el
   operador sujetando el Omni y supervisión presencial.
4. Mantener ESPACIO y aproximarse suavemente a un objeto. La fuerza
   se limita a un máximo de 0.15 N y se desvanece al perder los datos.
5. Si el sentido de realimentación es incorrecto, detener con H/ESC.
   Corregir la transformación entre frames y/o la convención de signo
   ANTES de reactivar.

El sensor puede medir gravedad/cargas estáticas y no solo contactos:
la tara B debe realizarse sin contacto. Si al cambiar la orientación del
Kinova aparece una fuerza sin contacto, hay que incorporar compensación
de gravedad y recalibrar antes de usar realimentación continua.

Si la interfaz informa 'Sin TF bracelet_link -> base_link', el código bloquea la
realimentación a propósito: hace falta la transformación verdadera.
No inventar la transformada de la muñeca. El brazo puede continuar
moviéndose mientras la haptica esté bloqueada.

Los botones físicos se leen de /arm/front (sensor_msgs/Joy), el mismo
topic con el que funcionó omni_teleop.py.
