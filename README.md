# Práctica 4 — Teleoperación Kinova Gen3 con Phantom Omni

Phantom Omni real → Kinova Gen3 (7 GDL, pinza Robotiq 2F-140, sensor F/T)
simulado en Gazebo dentro del Docker `kinova-phantom`. Incluye
retroalimentación háptica, retardo de comunicación con compensación y una
interfaz para operar sin ver Gazebo (opción 2).

- **Estado, decisiones y hechos verificados:** [`CONTEXTO_PROYECTO.md`](CONTEXTO_PROYECTO.md)
- **Guía de pruebas con el Omni (paso a paso):** [`GUIA_PRUEBAS_P4.txt`](GUIA_PRUEBAS_P4.txt)
- **Cómo colaborar (personas e IAs):** [`AGENTS.md`](AGENTS.md)
- **Pruebas sin hardware:** [`pruebas_sim/README.md`](pruebas_sim/README.md)

## Puesta en marcha rápida
Clona el repo **en `~/Teleoperacion`**, que es la carpeta que el Docker monta
como `/alumno`:

```bash
git clone https://github.com/Halcon001/practica4-teleoperacion.git ~/Teleoperacion
```

Después sigue la sección 1 de `GUIA_PRUEBAS_P4.txt` (contenedor, Gazebo, Omni
y objetos) y lanza dentro del contenedor:

```bash
python3 /alumno/teleop_omni_kinova_p4_haptica.py                 # v1
python3 /alumno/teleop_omni_kinova_p4_v2.py --ros-args \
  -p enable_haptics:=true -p haptic_max_force:=0.4                # v2
```

Al arrancar, el robot va solo a la posición inicial con la pinza hacia abajo
(~25 s). Después: B para tarar, botón 0 del stylus para mover y H para la
háptica.

La v2 lee los objetos (geometría y pose en vivo) directamente de Gazebo y
tiene cuatro modos hápticos (tecla M): AUTO, MODELO, SENSOR y ONDAS
(variables de onda).

- **Memoria técnica:** [`docs/memoria/`](docs/memoria/) (LaTeX; `latexmk -pdf Practica4.tex`)
- **Pruebas dentro del contenedor del alias `omni`:**
  `bash pruebas_sim/ejecutar_en_contenedor.sh pruebas_sim/<prueba>.py <script>`
