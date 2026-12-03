# Instrucciones para agentes de IA (Claude, ChatGPT/Codex…) y personas

Proyecto: Práctica 4 de Teleoperación. Phantom Omni real → Kinova Gen3 en
Gazebo (Docker `kinova-phantom`), con háptica, retardo e interfaz.
Idioma del proyecto: **español** (código, comentarios, commits y docs).

## Antes de tocar nada
1. Lee **`CONTEXTO_PROYECTO.md` entero**. Están los hechos verificados (tipos
   de los topics, frames, signo de la fuerza), las decisiones de diseño, el
   estado y la bitácora.
2. `git pull` para trabajar sobre lo último.
3. Mira en «Pendiente» (sección 7) qué hay sin hacer y quién lo tiene.

## Reglas
- **No contradigas los hechos de la sección 2 de CONTEXTO sin comprobarlo.**
  Por ejemplo: `/wrist_ft` es `Wrench` y no `WrenchStamped`; la velocidad va
  en `base_link`; no existe el frame `tool`; `haptic_sign = +1`. Si
  encuentras algo distinto, demuéstralo (comando y salida) y actualiza la
  sección 2.
- **Una rama por tarea**: `git checkout -b <nombre>/<tarea>` (p. ej.
  `ana/memoria`, `pablo/variables-onda`). Nada de commits directos a `main`
  salvo cambios triviales de documentación. Al acabar: pull request o merge
  avisando al grupo.
- **No rompas lo que funciona con el Omni real.** La v1
  (`teleop_omni_kinova_p4_haptica.py`) es la versión probada en el
  laboratorio. Para experimentos grandes, mejor en la v2 o en un archivo
  nuevo.
- **Seguridad del Omni real**: no subas `FMAX_HAPTICA_TOPE` (1.0 N) ni quites
  el hombre muerto, el watchdog, la tara previa, la rampa ni la parada con
  ESC sin decirlo explícitamente en el PR.
- **Prueba antes de subir.** Como mínimo `python3 -m py_compile <archivo>`.
  Si tocas el control, la háptica o la interfaz, usa las pruebas sin Omni:
  `bash pruebas_sim/ejecutar.sh pruebas_sim/<prueba>.py <script>` (ver
  `pruebas_sim/README.md`; solo necesitas Docker y la imagen
  `kinova-phantom`). Pon el resultado en el PR o en la bitácora.
- Distingue siempre entre **probado con el Omni real**, **probado en
  simulación** y **sin probar**. No digas que algo funciona si no se ha
  probado.
- Si cambias controles, parámetros o el flujo de pruebas, actualiza también
  `GUIA_PRUEBAS_P4.txt` y la sección 6 de CONTEXTO.

## Al terminar una tarea
1. Actualiza `CONTEXTO_PROYECTO.md`:
   - Sección 7 (Estado): qué se ha probado y cómo, y qué queda pendiente.
   - Sección 9 (Bitácora): una entrada con fecha, persona y/o IA, qué se ha
     hecho y el resultado.
2. Commits pequeños y descriptivos en español: `v2: háptica por modelo
   también contra el suelo`, `docs: resultados fase 4`.
3. `git push` y avisa al grupo.

## Mapa rápido
- `teleop_omni_kinova_p4_haptica.py`: v1 (laboratorio).
- `teleop_omni_kinova_p4_v2.py`: v2 (retardo + opción 2).
- `GUIA_PRUEBAS_P4.txt`: guía de pruebas con el Omni real (con plantilla).
- `objetos_teleop/`: cubo y esfera para Gazebo.
- `pruebas_sim/`: pruebas automáticas sin hardware.
- `docs/` (si se crea): memoria, figuras, vídeo.
