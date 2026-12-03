# Intención: recuperación de rutas bloqueadas

Fuentes históricas: `e190157`, `23d56b7`, `3457b65`, `4a1a2b4` y los tests
de bloqueo/reanclaje de `route_executor.py` en `ROS2_SALUS`.

## Invariantes preservados

- Un bloqueo transitorio no consume intentos ni reinicia el tramo.
- TF o costmap vencidos producen espera segura; no justifican limpiar mapas.
- Solo la máquina de misión posee los reintentos. El BT protege el path activo.
- Antes de reintentar se cancelan movimiento y goal y se limpian ambos costmaps.
- El request pendiente se recorta sólo tras checkpoints acreditados de forma
  consecutiva por `ROUTE_CHECKPOINT_REACHED`. La identidad incluye vuelta e
  índice original; el cierre del loop puede estar dentro del mismo chunk.
- Los baselines heredados son tres intentos y cinco segundos de espera. La
  tolerancia geométrica existente sólo permite completar el terminal.
- Al agotar intentos se expone `NEEDS_OPERATOR`; no hay reinicio silencioso.

## Diseño migrado

`BlockedRecoveryPolicy`, `resolve_forward_reanchor` y
`pending_checkpoint_suffix` son lógica pura. Reciben
observaciones y devuelven decisiones tipadas sin conocer ROS, parámetros,
relojes ni servicios. `route_executor_node` adapta `PathHealth`, telemetría y
servicios Nav2; publica estados y eventos, pero no redefine la política.

Los estados son `CLEAR`, `PENDING`, `WAITING_DATA`, `WAITING_RETRY`,
`RECOVERING` y `NEEDS_OPERATOR`. Los campos `blocked_*` del contrato existente
reflejan directamente ese estado, sin añadir una API pública.

## Corrección #302

Hecho observado en el runtime: un chunk `5(vuelta 0) → 0 → 1 → 2(vuelta 1)`
puede haber acreditado `5` antes del bloqueo. El reanclaje anterior no permitía
envolver el índice; reconstruía el chunk y volvía a despachar `5`. La autoridad
de progreso es el evento acreditado, no la cercanía de la pose a un waypoint.

La política recorta el chunk activo después del último checkpoint acreditado
consecutivamente. Conserva puntos sintéticos, yaws, acciones y el terminal
original. Una acreditación posterior sin las previas no permite saltar ninguna.
El nodo mantiene `mission_id` y `chunk_id`, reconstruye el tracker sólo con los
pendientes y preserva el registro de eventos ya acreditados. No cambia Nav2,
tolerancias, contratos públicos ni el disparador inicial del bloqueo (#303).
La validación causal en PC/sim usa `tools/smoke_route_recovery_sim.sh`:
espera un evento de checkpoint y el paso físico más allá de su coordenada,
inyecta STOP acotado en el monitor de colisión y verifica el request efectivo,
el plan nuevo y la odometría posteriores al retry. Otra variante cancela durante
`WAITING_RETRY` y exige un comando safe-zero posterior al cancel. El caso de
loop construye físicamente `5(vuelta 0) → 0 → 1 → 2(vuelta 1)` sin necesitar
completar una vuelta de navegación para llegar al cierre. La regresión del
algoritmo y el humo sim cubren el objetivo de no volver al checkpoint
acreditado; la ruta y el plan sim no prueban por sí solos que Nav2 nunca elegirá
un giro en U en cualquier calle. Validación en robot permanece pendiente.

## Seguimiento: crédito durante el envío del goal

Un obstáculo en Gazebo volvió a producir un retry con el chunk completo. El
commit de #302 sigue en `main`; su recorte sólo funciona si el primer
checkpoint del chunk recibió crédito. El tracker se preparaba antes de llamar
`SetNavGoalLL`, pero descartaba odometría fresca mientras la respuesta del
servicio estaba pendiente. Si el robot atravesaba el primer checkpoint en ese
intervalo, podía quedar sin crédito y el retry lo reenviaba. Se conserva la
misma evidencia física, ordenada y de radio 2,5 m durante la petición; el
estado del goal no decide si la pose alcanzó el checkpoint. El test caracteriza
el caso y comprueba que el retry conserva sólo el sufijo. La observación del
operador no trae un log del dispatch anterior, por lo que esta es una causa
plausible demostrada en código, no una atribución confirmada a ese episodio.

## Reintento con prefijo sintético ya recorrido

El incidente `7b68e381db084b6fa96df8a1fb4d72fd` del 2 de diciembre de 2026
registró un retry con índices `[39,39,40]` y offsets sintéticos `[0,1]`.
El checkpoint real 40 seguía pendiente. La pose al reenviar ya había
pasado ambas referencias sintéticas. Nav2 produjo un plan de unos 127 m
para una meta a unos 16 m y el guard lo vetó por giro en U.

El retry conserva la regla de acreditación de checkpoints. Al despachar,
aplica además el criterio geométrico del despacho normal al prefijo
sintético de la ventana pendiente, con una pose fresca y sin cruzar el
terminal. La regresión usa la geometría grabada y comprueba que el
checkpoint 40, su vuelta y su acción siguen pendientes. Con una pose
vencida o fuera del corredor, conserva el prefijo.
