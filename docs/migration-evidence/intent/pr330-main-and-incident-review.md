# Revisión del PR #330 frente a main y los incidentes reales

## Base de integración

Revisión del 30/11/2026. Base main `665e159`, cabeza original #330 `68a75da`,
integración `d59c200` y corrección de captura `c6ded66`. El checkout de la Jetson reportó `665e159`
con el servicio real activo. La inspección remota fue de solo lectura.

| PR en main | Cambio | Impacto para #330 |
|---|---|---|
| #332 | Biblioteca compartida de rutas | Conservar persistencia y metas ordenadas al reconstruir misiones |
| #333 | Grabaciones manuales y de misión | Conservar montaje y gateway, con video como contexto |
| #334 | Perfiles de video normal | Fuera de la ruta de control |
| #335 | Relay TCP de cámara frontal | Conservar prueba de relay |
| #336 | Detección GPU y alertas | Conservar prueba de person watch |
| #337 | Disponibilidad web con grabador tardío | Conservar prueba de arranque web |
| #338 | Capturas anotadas en alertas | Fuera de la ruta de control |
| #339 | Relay TCP para móviles | Fuera de la ruta de control |
| #340 | Resultados correlacionados de preparación | Conservar correlación para asociar incidentes a misiones |
| #341 | Timestamp y GNSS de detecciones | Fuera de la ruta de control |
| #342 | Servicio opcional de reinicio | Conservar tests de despliegue |
| #343 | Relay restringido de mantenimiento | Fuera de la ruta de control |
| #344 | Barrido PTZ y luces | Fuera de la ruta de control |
| #345 | Historial operativo | Fuente de eventos y misiones |
| #346 | Límites configurables de barrido PTZ | Fuera de la ruta de control |
| #347 | Rango de barrido PTZ | Fuera de la ruta de control |
| #348 | Historial de llegadas GPS | Fuente potencial de controles; conserva llegadas y tolerancias |
| #349 | Preparación y reemplazo seguro de misiones pausadas | Verificar navegación y preservar protecciones |
| #350 | Grabación y replay offline de incidentes | Fuente de bags y parámetros. Conservar bringup y pruebas |
| #351 | Benchmark de filtrado del RS16 | Evidencia de coste de percepción |
| #352 | Clasificador radial C++ para RS16 real | Verificar integración del perfil real y considerar la versión del costmap al reproducir |

Se resolvieron los conflictos sumando las entradas de migración y los tests de
ambos lados. El mapa de paquetes conserva salus_incident y la referencia de
pose del simulador. La comparación Git de `d59c200` contra `665e159` deja
idénticos los paquetes de bringup, navegación, hardware e incidentes. La
modificación de compensación GNSS tiene el mismo default y su nodo se
instancia en el launch global sim. En los seis incidentes de giro los parámetros
capturados fueron radio 4 m y velocidad deseada 1,6 m/s. El límite automático
de dirección de 18° sigue vigente.

## Historial y replay diagnóstico

Se encontraron 18 manifiestos archivados, seis con disparo `PLANNER_U_TURN` en tres misiones.
El historial contiene 11 eventos `PATH_STOP_AND_WAIT` con giro en U y 13 con
bucle, más 5 y 8 eventos `ROUTE_BLOCKED_WAITING` respectivamente. Estas filas
pueden describir la misma maniobra. Dos filas de espera de giro en U enlazaron
por misión y ventana, tres por ventana. Ninguna de las ocho filas de espera por
bucle ni de los trece eventos de parada por bucle cayó en una ventana
disponible. Las paradas del historial abarcan del 26 al 29 de noviembre. El grabador vigente dispara por giro en
U, con otros disparadores aparte, y carece de un disparador directo de bucle.

Se deserializaron offline el último plan publicado, odometría global, ruta de
misión y costmap completo anteriores a cada disparo de giro. La prueba con el
guard de main, yaw de odometría y última pose del plan como meta aproximada,
clasificó todos los planes como giro en U (2) o bucle (4). No equivale a
reproducir la llamada al guard: no se recuperaron la solicitud, sus metas
intermedias ni el progreso monotónico interno.

Se ejecutó el plugin Smac de Humble con el harness `tools/offline_smac_replay`
en contenedor sin red. Cada par usó igual pose, meta terminal, footprint y
costmap, cambiando exclusivamente el radio 4→3 m. Se probaron los dos límites
de la inversión de costes de OccupancyGrid. El costmap completo tenía entre
0,002 y 11,684 s de antigüedad respecto al disparo. La prueba no aplica
actualizaciones incrementales ni reconstruye toda la solicitud multitrayecto.

| Prefijo | Plan guardado | R4 regenerado | R3 regenerado |
|---|---|---|---|
| 67b2ea3e | LOOP | Libre, 4,0 m | Libre, 4,0 m |
| 6fcd1e05 | LOOP | Libre, 18,3 m | Libre, 18,3 m |
| 70f7402d | LOOP | Libre, 4,0 m | Libre, 4,0 m |
| b0257794 | LOOP | U, 32,6–34,1 m | U, 29,9–30,0 m |
| bd1541f9 | U | U, 21,6 m | U, 18,8 m |
| da6350f6 | U | Libre, 37,1 m | Libre, 37,1 m |

En los seis pares no cambió la decisión de admisión. Los cuatro casos que
quedaron libres ya lo estaban al regenerar con R4, por lo que el radio no explica ese
resultado. Los dos restantes siguieron bloqueados. En ambos la meta reconstruida estaba detrás del robot: 1,96 m y 9,21 m de componente longitudinal negativa. Esto orienta la revisión a selección y orientación de la meta en esas dos maniobras. Las muestras extraídas y las entradas del replay quedan en
`artifacts/pr330-private-incident-replay`, en local y fuera de Git, porque
contienen geometría del sitio. Falta confirmar
metas efectivas y mapa al instante de planificación antes de simular un
contrafactual del incidente con seguimiento.

## Arranque cerca del waypoint

El operador identifica como caso principal el arranque con el primer waypoint
cerca y una orientación de llegada que puede forzar un rodeo. El guard evita
aceptar esos giros en U y rulos porque la maniobra puede sacar al robot de la
calle. Se mantuvo la misma orientación de llegada y el mismo guard en cada par.

Se generaron 24 casos sintéticos en calles en L, con giros de ±90°, anchos de 3,
4 y 5 m y waypoint desplazado 2,5, 3, 4 o 5 m tanto hacia adelante como hacia
el lado del giro. Smac recibió celdas letales fuera del corredor. Se verificó
el footprint acolchado sobre cada plan interpolado, además de la admisión por
el guard y error de la pose final. La comparación es de planificación offline
en una geometría ilustrativa, con límites dibujados y sin capas dinámicas.
Resultados por caso en `artifacts/pr330-corridor/comparison.json`.

| Desplazamiento por eje | Casos | Plan admisible R4 | Plan admisible R3 |
|---|---:|---:|---:|
| 2,5 m | 6 | 0 | 0 |
| 3,0 m | 6 | 0 | 6 |
| 4,0 m | 6 | 3 | 6 |
| 5,0 m | 6 | 4 | 5 |

R3 abrió 11 casos que R4 no resolvió. En uno que R4 sí resolvió, al girar
a izquierda con desplazamiento de 5 m y ancho de 4 m, el plan de R3 cruzó
el borde según el muestreo de footprint y quedó excluido. La apertura de una
trayectoria y el margen lateral son criterios separados.

## Simulación con seguimiento

Desde reposo, con una meta a 3 m hacia adelante y 3 m hacia el lado del giro
y el perfil de sensores independiente, R4 se quedó bloqueado a ambos lados.
R3 hizo ambos giros. A la izquierda completó la prueba y quedó a 2,23 m de la
meta según la referencia física. A la derecha llegó a 2,51 m, fuera de la
tolerancia de 2,5 m. Ninguna de las dos curvas adquirió rumbo GNSS absoluto.
Se conservaron también las cuatro pruebas `clean` iniciales, cuya exportación
de parámetros falló porque el perfil no inicia el adaptador de perturbaciones.
`c6ded66` corrige la selección de nodos a exportar para ese perfil. Una repetición
`clean` de la izquierda con R3 pasó, incluida la captura de parámetros.

### Comparación con recta previa


Rutas libres con recta nominal de adquisición, metas ordenadas, seed 6500,
límite automático de 18°, compensación GNSS y guard activos. R4 y R3 usan las
mismas metas a 1,6 m/s. La pose física proviene de `/simulation/ground_truth`.

| Radio de planificación y lado | Resultado a 1,6 m/s | Llegada física | RMS de seguimiento causal | Replans |
|---|---|---:|---:|---:|
| R4 izquierda | Pasa | 2,37 m | 0,12 m | 3 |
| R4 derecha | PLANNER_LOOP, inmóvil | — | — | 0 |
| R3 izquierda | Pasa | 2,09 m | 0,15 m | 3 |
| R3 derecha | Pasa | 1,87 m | 0,17 m | 3 |

En los dos casos R3 se observó GNSS absoluto válido más de 16 s antes
del primer cambio de rumbo de 0,25 rad. El radio representativo
estimado con arcos de 0,49 s en movimiento fue 3,85 m a izquierda y 5,31 m a
derecha. Un radio menor de planificación puede cambiar qué plan se genera sin
implicar ese radio en el vehículo. En este escenario sintético R3 permitió
la derecha que R4 bloqueó. El replay de los incidentes reales no mostró esa
diferencia.

## Comparación de velocidad en R4

El mismo caso izquierdo completó la ruta a 1,6 m/s en aproximadamente 32,38 s
de ventana observada, con 1,61 m/s de pico físico y error final de 2,37 m.
Con 1,8 m/s el primer intento falló al leer el parámetro. El reintento
con un único ensayo alcanzó 1,80 m/s en recta y quedó en `NEEDS_OPERATOR` por giro en U sin completar
la curva. En esa parada se observaron 0,43 m desde el comando de freno hasta
que la velocidad física estimada bajó de 0,05 m/s durante tres intervalos.
El ensayo de 1,6 m/s terminó por llegada y no produjo una frenada comparable.
La ruta derecha R4 quedó inmóvil por bucle a ambos límites.

El 1,8 no produjo una reducción comparable del tiempo de recorrido. Los
mundos libres no miden despeje ante obstáculos. La parada observada es un
dato de simulación y no establece un margen de frenado comparativo.

## Verificación y decisiones

La integración pasó validación del repositorio, build y smokes de control,
localización, safety, navigation-core e integración estructural. La primera
suite detectó un fallo del fixture real en PC al esperar avance con nube
despejada. Colcon lo contabilizó en dos reportes. La prueba focalizada pasó
tanto en main como en el candidato. La suite aislada pasó antes y después
de corregir la captura, con 1458 tests, cero fallos y cuatro omitidos. La
prueba de captura cubre los perfiles con y sin el adaptador. La integración
`d59c200` pasó ocho checks de GitHub. La rama del #330 está en `c6ded66`,
con ocho checks en verde también en la ejecución 46424341145. El PR sigue
en borrador.

Conservar R4 y 1,6 m/s como referencia. La campaña previa del PR mostró
regresiones de llegada a 1,8 m/s para un perfil de giro más cerrado. Para verificar si R3 evita estos fallos reales hace falta recuperar la
solicitud exacta del planificador y probar el seguimiento con los bordes de
la calle en el mismo escenario. Falta una comparación controlada de frenado. No se promueve una reducción de radio de
planificación ni un aumento de dirección o velocidad a partir de este diagnóstico.

Las matrices de control y los ensayos interrumpidos se conservan en
`artifacts/pr330-*`. La comparación usa las matrices explícitas de radio
con referencia de pose física. La matriz inicial basada en odometría cruda y
la repetición amplia interrumpida por contención de recursos quedan como
diagnóstico de ejecución.

## Selector de patrulla R3 en simulación

`sim_operational.launch.py` e `integration_sim.launch.py` exponen
`patrol_turn_profile:=r3`. Ambos perfiles de detección de obstáculos
propagan la selección. `standard` mantiene el archivo de configuración
recibido. `r3` sobrescribe únicamente el radio de Smac al iniciar Nav2.
El lanzamiento gráfico con detección de obstáculos confirmó 3,0 m mediante
lectura del parámetro efectivo. Gazebo servidor y el cliente gráfico se
ejecutaron por separado tras observar un bloqueo en el lanzamiento conjunto.

Con detección de obstáculos y desde reposo, la ruta (3,3) → (3,8), con
rumbo objetivo de 90° en ambos puntos, terminó en `PLANNER_LOOP` y quedó
detenida. La trayectoria publicada del primer intento se alejaba hasta
cerca de x=9 m antes de volver al waypoint. Un radio aceptado por el
planificador y una ruta adecuada para patrulla son dos criterios distintos.

La reproducción de los giros individuales con el selector y pose de Gazebo
confirmó la llegada izquierda y el fallo de tolerancia estimada a derecha.
La referencia física terminó a 2,03 m y 2,42 m respectivamente, con errores
de rumbo de 45,9° y 55,1°. El `PositionGoalChecker` vigente acepta llegada
por posición. Por ello el resultado de Nav2 por sí solo no acredita la
orientación pedida.

En el replay offline de la secuencia de dos metas, cambiar la resolución
del mapa de 0,25 a 0,10 m no resolvió los rulos en ambos sentidos. La
prueba deja el radio del caso experimental en 3 m y descarta ese cambio
aislado de resolución como solución general a la secuencia.

Como diagnóstico se ensayó `SimpleGoalChecker` con 0,5 m y 10° en un
archivo experimental. Ambos sentidos se acercaron más a la meta (1,32 m
y 1,03 m en la referencia física), pero quedaron detenidos por
`PLANNER_U_TURN` tras el replan. Ese cambio no integra el perfil R3.

Se mantienen los requisitos de llegada y los guards del perfil vigente.
El selector R3 queda disponible para experimentación. El resultado actual
deja pendiente una estrategia de ejecución que conserve el rumbo y el
margen lateral en los dos sentidos, antes de trasladar el perfil al real.

## Repetición por la entrada normal de patrulla

La [prueba con rumbo automático](../patrol-auto-yaw-20261130/README.md)
reemplaza la secuencia de ángulos explícitos como referencia para el
arranque de patrulla. El caso cercano se bloqueó con R4 y R3 en ambos
sentidos, con rumbo inicial calculado por SALUS.

## Selección automática de rumbo de entrada en R3

El barrido offline mantuvo los waypoints y la pose de arranque, con Smac
Humble sobre un mapa libre de 60 m y resolución de 0,25 m. Se comprobaron
44 combinaciones por radio para el chunk completo, con ambos sentidos y
el rumbo original incluido en cada lado. R4 no produjo candidatos que
pasaran el guard. R3 produjo siete, con 65°, 70° y 80° disponibles en
ambos sentidos. La prueba manual de ±70° completó dos checkpoints a
cada lado en Gazebo. El operador aprobó el resultado visual y eligió
mantener el corredor de RViz como referencia de observación.

El selector R3 de simulación ahora previsualiza el primer chunk cercano
del bucle de patrulla. Prueba primero el rumbo habitual, y después hasta
cuatro alternativas interpoladas hacia el rumbo de un arco de entrada
desde la pose actual, teniendo en cuenta el tramo de salida. Solo envía
el chunk cuando la geometría del plan completo pasa el guard y la pose
sigue fresca y próxima a la inicial. La búsqueda tiene un plazo de 8 s.
El despacho normal vuelve a aplicar las protecciones de Nav2.

En Gazebo, con waypoints automáticos, el prototipo eligió aproximadamente
±70,2° y acreditó dos checkpoints en ambos sentidos. Con el primer punto
a (2, 2) m, la patrulla se pausó con `ROUTE_ENTRY_NO_ADMISSIBLE_PLAN`,
sin enviar un chunk ni mover el robot simulado. El observador de esa
corrida registró timeout después de la pausa; el servicio de estado
confirmó el motivo. Las trazas locales están en `artifacts/patrol-entry-auto`,
`artifacts/patrol-entry-auto-final` y `artifacts/patrol-entry-auto-tight`.

## Integración con main del 2 de diciembre

La integración con `20e614b` conserva el frenado predictivo habilitado
por defecto del #356 y el perfil de giro R4 predeterminado. La selección
R3 sigue siendo explícita. La recuperación de obstáculos del #357
conserva el waypoint pendiente, la validación del camino y el plazo
monotónico de despacho. El ejecutor transmite esa opción hasta la
solicitud a Nav2 y reserva la búsqueda de rumbo R3 para la entrada
inicial de la patrulla, fuera de los reintentos de recuperación.
Los consumidores ROS de `SetNavGoalLL` se compilan juntos.

La suite Humble aislada pasó con 1510 pruebas, cero fallos y cinco omitidas.
El bringup real en PC verificó R4 y R3, la selección de entrada y el
controlador de frenado predictivo. Pasaron los smokes de recuperación
por obstáculo transitorio, datos vencidos y obstáculo persistente.
En Gazebo, ambos giros R3 eligieron aproximadamente ±70,2° y acreditaron
dos checkpoints sin rulos ni giros en U. Sin validación en la Jetson.
