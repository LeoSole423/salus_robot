# Patrulla automática con rumbo inferido en Gazebo

Código local `3f1adb3`. Diez ensayos en instancias nuevas de Gazebo,
contenedores sin red, ruta iniciada por `SetPatrolMissionLL` con todos los
rumbos del bucle en NaN, y ejecutor `adaptive_dense` (20 m por pierna, horizonte
60 m). Nav2 leyó 4,0 o 3,0 m y 1,6 m/s según el par. Se usó detección de
obstáculos en un mundo libre. La configuración de Nav2 de simulación coincide
con la real salvo reloj y alcance de marcado de obstáculos del costmap global
(19 m sim, 15 m real). Se observó la pose de Gazebo y no se intervino en la Jetson.

## Resultados

| Caso | R4 | R3 |
|---|---|---|
| Bucle sin tramo cercano de entrada hacia adelante, izquierda y derecha | `no_forward_segment` antes de despachar | Igual |
| Bucle con tramo de entrada, primer waypoint a (3, ±3) m, segundo a (3, ±8) m | `PLANNER_LOOP`, detenido en ambos sentidos | Igual |
| Control izquierdo con puntos a (6, 6) y (6, 12) m | Dos checkpoints. Replan transitorio por rulo | Dos checkpoints, sin eventos de rulo |

En el caso cercano con tramo de entrada, SALUS envió aproximadamente
±50,6° para la primera meta y ±90° para la segunda. Hubo un despacho de
chunk y 11–12 planes publicados por corrida. En el primer plan, la longitud
hasta la muestra más próxima al primer waypoint fue aproximadamente 29 m
con R4 y 23 m con R3. La meta estaba a 4,24 m en línea recta. El vehículo
no se desplazó en ninguno de los cuatro ensayos bloqueados.

En los controles con más espacio, los checkpoints se acreditaron por el
ejecutor de ruta. En ambos hubo muestras de huella fuera de un corredor
virtual de 3 m. El ensayo no usó paredes de calle y queda como control
positivo de ejecución de patrulla, con verificación de despeje pendiente.

Los intentos iniciales de preparación R4 guardan resultado `timeout` del
observador después de registrar el rechazo `no_forward_segment`. Las
corridas R3 cerraron al detectar ese rechazo. Los intentos con fallos de
arranque del banco se conservan aparte en `setup-attempts`.

Evidencia por caso en [entrada sin tramo hacia adelante](no-forward-segment.json),
[waypoints cercanos](near-waypoints.json) y [control amplio](wider-control.json).
Los eventos de despacho registran el rumbo entregado por SALUS al primer
envío. Los replans internos se observaron por sus planes publicados.

## Escenarios

Desde (0, 0) con rumbo 0°, los bucles ensayados tienen estos puntos en metros.
Para el giro derecho se refleja el eje Y. El valor de HOME fue la posición
inicial con rumbo 0°. Los campos de espaciado se dejaron en los defaults de
patrulla. La observación se cerró tras dos checkpoints o bloqueo.

| Caso | Puntos, en orden |
|---|---|
| Sin entrada | (3,3), (3,8), (3,18), (-12,18), (-12,-10), (8,-10) |
| Cercano | (3,3), (3,8), (3,18), (-12,18), (-12,0) |
| Control amplio | (6,6), (6,12), (6,20), (-12,18), (-12,0) |
