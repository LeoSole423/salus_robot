# Issue #355 · Recuperación tras un obstáculo pasajero

El incidente de patrulla del 30/11/2026 quedó registrado en el
[issue #355](https://github.com/LeoSole423/salus_robot/issues/355).
La secuencia observada fue `candidate_invalid:clearance_degraded` seguida de
`GOAL_RESULT_ABORTED`. Cockpit quedó en `COSTMAP_STALE · retry 1/3` cuando el
monitor de colisión ya indicaba paso libre. El coste por inflación del candidato
explica su rechazo. El aviso no acreditaba un costmap vencido.

## Contrato de recuperación

- El ejecutor usa el resultado terminal de Nav2 y conserva el motivo del
  último candidato rechazado. `path_health` informa independientemente la
  frescura de TF y del costmap global, también cuando Nav2 no tiene meta activa.
- Con datos frescos, el ejecutor repite el tramo aún pendiente, sin borrar los
  costmaps para ese reintento ni dar el waypoint por alcanzado por proximidad.
  El interbloqueo de admisión mantiene el stop hasta validar un nuevo camino.
- Datos vencidos mantienen la espera. Un aborto sin evaluación válida por
  falta de datos devuelve el intento al presupuesto. Un obstáculo que sigue
  invalidando el camino desemboca en intervención después del último intento.
- El historial operativo registra la espera, los intentos, la recuperación y
  el pedido de intervención. La protección por colisión del controlador y el
  Collision Monitor conservan sus propios criterios de frenado.

## Evidencia

La reproducción a nivel de adaptador quedó en `WAITING_DATA` sobre
`7197c16`, con el mismo rechazo y resultado terminal del incidente. El test
`test_transient_obstacle_recovery.py` cubre también ausencia de datos de
planificación, TF vencido, aborto durante un reintento con datos vencidos y
agotamiento del presupuesto.

Ejecutar sobre un build Humble con `tools/build.sh`:

```bash
for mode in transient stale persistent; do
  SMOKE_OBSTACLE_MODE="$mode" ./tools/smoke_transient_obstacle_sim.sh
done
```

El smoke usa Gazebo, Nav2, el ejecutor y el arbitraje reales de la composición
de simulación. Inyecta un costmap de margen insuficiente en la entrada de
`PathHealth` y deja que Nav2 genere el candidato. Comprueba los reintentos
sobre las mismas coordenadas, comandos finales en cero hasta aprobar un camino,
llegada al waypoint tras el despeje o intervención según el escenario. En el
caso stale entrega un costmap con un stamp vencido durante más que la espera
normal de reintento. El fixture modela el rechazo por margen, sin reproducir
la detección LiDAR de perros. Queda pendiente validar en el rover real.

## Vencimiento de la solicitud

La revisión previa al merge reprodujo una espera indefinida en
`RECOVERING` ante una llamada a `SetNavGoalLL` sin respuesta. El ejecutor
ahora pasa a `NEEDS_OPERATOR` y solicita freno y cancelación. Las pruebas
comprueban la respuesta tardía antes y después de que se ejecute el timer,
y el vencimiento antes de que el servidor despache una acción a Nav2.
