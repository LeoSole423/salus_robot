# Incidente del camión del 29 de noviembre de 2026

## Evidencia

El incidente `99a2ca87cd03423b97003fb8bf6a9518` quedó disponible en la caja
negra. Su manifiesto no reportó descartes de cola. Se analizaron extractos
de los bags entre 11:32:35 y 11:33:08, hora de Córdoba, y el video frontal.
El video muestra al rover avanzando por el lado izquierdo del camión y
acercándose a sus ruedas del lado derecho tras la alarma.

- A las 11:32:54.228 llegó el plan de 39 poses. Path health informó
  `far_obstacle_persistent`, seguido de `clearance_degraded` a las
  11:32:58.992.
- Los cuadros del costmap global retenidos son discretos. El cuadro previo
  a las 11:33:00 tenía 1,47 s de antigüedad. Al superponer el resto del plan
  sobre ese cuadro, la huella toca celdas ocupadas. Esto describe la
  captura y no identifica el costmap exacto que leyó Smac al generar el plan.
- Después de la alarma de 11:33:00.092 se grabó un cero en `/cmd_vel`, luego
  una orden de 1,6 m/s y un segundo cero. El comando reapareció antes del
  monitor de colisión, que lo entregó como 1,2 m/s. El árbitro lo pasó como
  orden autónoma con 0% de freno. Los dos ceros no eran una orden sostenida
  de frenado. `NO_VALID_PATH` ocurrió a las 11:33:33 y el guardia intervino
  a las 11:33:47. La ruta volvió a iniciarse a las 11:34:47.

## Experimento preliminar

El modelo cerrado reducido usa cinemática Ackermann y huella rectangular.
Representa la alerta y el pulso de recuperación observados con una secuencia
determinista. El camión se aproxima por un rectángulo y el modelo no reproduce
la geometría lateral exacta del incidente. El caso de paso transitable evalúa
el barrido de la huella antes de autorizar un desvío. Se ejecutaron 49
ensayos: cuatro variantes en cuatro escenarios con las semillas 29, 33 y 47,
más un paso transitable con entradas vencidas para la variante combinada.
Las semillas perturban la posición longitudinal del camión. La desaceleración al soltar tracción
(0,31 m/s²) aproxima la telemetría del caso. La desaceleración activa
(1,1 m/s²) y el retardo de 0,25 s son hipótesis de simulación. Se incluyen
sensibilidades de 0,8 a 1,5 m/s² a tres velocidades.

```bash
PYTHONPATH=src/salus_evaluation python3 -m salus_evaluation.truck_incident \
  --output /tmp/truck-matrix.json
```

| Variante | Mediana de distancia de parada con camión | Pasos transitables completados | Órdenes positivas antes de validación en caso camión |
|---|---:|---:|---:|
| Base | 4,41 m | 0/3 | 6 |
| Parada enclavada | 1,40 m | 3/3 | 0 |
| Margen y velocidad | 2,31 m | 0/3 | 8 |
| Combinada | 0,60 m | 3/3 | 0 |

El modelo combinado quedó detenido en el corredor bloqueado y con entradas
vencidas. En calle despejada, los cuatro perfiles completaron en el mismo
tiempo modelado. Los tiempos son resultados del modelo, cuya cadencia de
50 ms es fija. Este experimento no mide p99 real de ROS ni avisos de 20 Hz.

El siguiente nivel de validación requiere recrear el camión junto al rover,
reproducir el baseline sin inyectar la alerta, integrar las variantes con
Nav2 y el árbitro reales en simulación y medir el frenado del modelo de
actuación. El bag completo permanece en la Jetson. Se procesaron extractos
y no se ejecutó el replay completo en RViz. No se modificó la navegación
operativa.

## Comparación pendiente en simulación integrada

El cambio `40855eee` (#306) conservó el plan activo ante una marca
lejana aislada. La confirmación de ocupación y la autorización de avance
se evaluarán como factores independientes. En el incidente, el replan ya
había ocurrido cuando se degradó el margen y más tarde llegó la alerta RPP.
El árbitro permite recibir órdenes autónomas mientras el estado es
`REPLAN`.

| Perfil | Confirmación de ocupación lejana | Autorización de avance |
|---|---|---|
| Base | ≥1,0 s y dos costmaps distintos | Política actual |
| Confirmación corta | ≥0,5 s y dos costmaps distintos | Política actual |
| Avance condicionado | ≥1,0 s y dos costmaps distintos | Margen de frenado y parada enclavada |
| Combinado | ≥0,5 s y dos costmaps distintos | Margen de frenado y parada enclavada |

Los 0,5 s son un valor experimental. Mantener en los cuatro perfiles la
geometría corregida del LiDAR, los horizontes y el requisito de dos stamps
distintos. Medir la demora efectiva entre costmaps, porque su cadencia
puede hacer equivalentes los dos umbrales. Calcular el margen disponible
sobre la huella barrida considerando velocidad, retardo y desaceleración
del modelo de actuación. Limitar la velocidad mientras haya margen. Ante
margen insuficiente, datos vencidos o alerta RPP, aplicar freno y sostener
la parada hasta validar independientemente un plan generado después del
bloqueo, con datos recientes y la huella libre. Si sigue bloqueado, sostener
la parada y registrar la necesidad de intervención.

Ejecutar los cuatro perfiles con las semillas 29, 33 y 47, las mismas
poses iniciales y los mismos tiempos de aparición del obstáculo dentro
de cada escenario:

| Escenario | Qué debe revelar |
|---|---|
| Camión lateral como en el incidente | Si el desvío empieza antes y si se evita el pulso de avance tras la alerta. |
| Paso transitable | Si la reanudación automática ocurre después de validar el desvío. |
| Corredor bloqueado | Si el rover permanece detenido sin un plan válido. |
| Paso transitable con percepción vencida | Si se mantiene la parada hasta recuperar datos y validar el plan. |
| Giro libre con geometría corregida | Cuántos replanteos espurios aparecen con las observaciones normales. |
| Mismo giro con una marca lejana de un solo costmap | Si se conserva el plan ante una observación aislada. |
| Calle despejada | Si se conserva la finalización y el rendimiento de la misión. |

Registrar el primer costmap ocupado, la confirmación, el replan, la
validación y la reanudación con tiempos ROS. Comparar replanteos
espurios, distancia mínima de la huella, contactos, distancia y tiempo
de parada, órdenes positivas entre bloqueo y validación, finalización,
p99 del intervalo de `/cmd_vel_final` y avisos del lazo de control.
Usar el mismo escenario y semilla para cada diferencia contra la base.

Exigir cero contactos y cero órdenes positivas después del bloqueo y
antes de la validación para las variantes con avance condicionado.
Exigir que reanuden en el paso transitable con percepción fresca y que
permanezcan detenidas en el corredor bloqueado y durante la pérdida de
frescura. En calle despejada, exigir finalización, hasta 10% de aumento en
tiempo y p99 y ningún aumento de avisos del lazo. Conservar la confirmación
corta como candidata solo si adelanta el replan ante el camión sin
aumentar los replanteos espurios en los giros. Estos ensayos integrados
quedan pendientes.

### Primeras ejecuciones

Se ejecutó la política `PathHealthPolicy` en Humble con una marca letal
lejana, avance de 1,6 m/s y evaluaciones cada 50 ms. Se mantuvo la misma
primera medición y se varió el tiempo de la segunda publicación. Estos
tiempos se miden desde la primera observación ocupada.

| Segunda publicación | Observación | Replan con 1,0 s | Replan con 0,5 s |
|---|---|---:|---:|
| 0,75 s | Ocupación persistente | 1,00 s | 0,75 s |
| 1,00 s | Ocupación persistente | 1,00 s | 1,00 s |
| 1,25 s | Ocupación persistente | 1,25 s | 1,25 s |
| 0,75 s o 1,00 s | Marca aislada, siguiente mapa libre | Ninguno | Ninguno |

Ambos perfiles Nav2 configuran la publicación del costmap global en 1 Hz.
Dos mapas espaciados exactamente 1 s dan el mismo resultado. La diferencia
aparece cuando el segundo mapa llega entre 0,5 y 1,0 s desde la primera
evaluación ocupada. Esta prueba usa entradas sintéticas y no mide la
cadencia efectiva de `/global_costmap/costmap_raw` ni los falsos positivos
del LiDAR durante giros.

El smoke `SMOKE_ROS_DOMAIN_ID=117 ./tools/smoke_route_recovery_sim.sh`
pasó en Gazebo con Nav2 y el árbitro del overlay local. Verifica progreso
parcial y recuperación tras inyectar un estado de colisión en una ruta.
También pasó `SMOKE_ROS_DOMAIN_ID=118 ./tools/smoke_navigation_core_sim.sh`,
que verifica una meta en calle libre, giro, cancelación y toma manual.
Ambos smokes usan la política operativa del overlay con umbral de 1,0 s.
La matriz de cuatro perfiles con un camión detectado por LiDAR y la
variante de avance condicionado conectada al árbitro siguen pendientes.

### Sensibilidad de la política de avance

El runner offline agrega 180 casos pareados. Son cuatro políticas de
avance, cinco condiciones (camión, paso viable, bloqueo, calle libre y
paso viable con percepción vencida), tres semillas y tres desaceleraciones
activas (0,8, 1,1 y 1,5 m/s²). El comando offline anterior incluye estos
resultados en `sensitivity_trials`.

| Política | Mediana de parada ante camión | Peor margen ante camión | Desvíos frescos completados | Órdenes positivas tras el bloqueo |
|---|---:|---:|---:|---:|
| Base | 4,41 m | 0,01 m | 0/9 | 228 |
| Parada enclavada | 1,40 m | 2,62 m | 9/9 | 0 |
| Margen y velocidad | 2,31 m | 2,16 m | 0/9 | 264 |
| Parada enclavada + margen y velocidad | 0,60 m | 3,69 m | 9/9 | 0 |

Ningún perfil reanudó con percepción vencida en el modelo. Las cifras
suman las órdenes positivas de todos los contextos después del disparo.
El modelo favorece combinar limitación anticipada con parada enclavada y
reanudación validada. Priorizar el enclavamiento si se implementan los
cambios por separado. Mantener por ahora la confirmación de 1,0 s: reducirla
podría ayudar si las publicaciones efectivas son más juntas, pero no
bloquea el pulso posterior a la alerta. Las distancias son resultados
del modelo con geometría aproximada y frenado supuesto.

### Camión físico en Gazebo

El probe `tools/probe_truck_sim.sh` arranca la integración simulada en un
dominio local y agrega una caja estática de 4 × 2,5 × 2 m a (10,5; −0,85)
después de observar el primer plan y avance. La caja entra por el LiDAR
simulado. Para repetir el par en un workspace con overlay Humble
compilado por symlink, ejecutar con `TRUCK_CONFIRMATION_S=1.0` y
`TRUCK_CONFIRMATION_S=0.5`. Usar `SALUS_SIM_WORKSPACE` si el overlay
está en otro checkout.

| Confirmación | Resultado de Nav2 | Planes | Motivos de replan observados | Intervalo de costmap raw, mínimo / mediana |
|---|---|---:|---|---:|
| 1,0 s | Meta alcanzada | 3 | `clearance_degraded` | 1,023 / 1,077 s |
| 0,5 s | Meta alcanzada | 3 | `clearance_degraded` | 1,002 / 1,131 s |

En el par aislado, ambos rodearon el camión. Hubo observaciones lejanas
sin confirmación persistente y cuatro avisos de margen degradado en
cada ensayo. Una ejecución de preparación con partición Ignition
compartida se descartó por saltos de reloj. El probe separa ahora las
particiones de Gazebo e Ignition. Este par de ensayos no reproduce la
pérdida de margen y el pulso posterior a la alerta del incidente real.
Queda pendiente implementar y ensayar el avance condicionado dentro del
árbitro simulado y ejecutar la matriz integrada completa, incluidos
giros, percepción vencida y p99 de comandos. La comparación de las
políticas de frenado corresponde al modelo reducido.

### Arranque con una orden mínima de 1,2 m/s

Se reejecutaron los 49 ensayos originales y los 180 de sensibilidad con
una orden de al menos 1,2 m/s desde el arranque y durante todo el rodeo.
La limitación de aproximación sigue siendo 0,8 m/s mientras el rover ya
rueda en el escenario. Antes de autorizar la reanudación, el modelo
comprueba el barrido del rodeo y la posibilidad de detenerse sobre el
arco de dirección en cada paso, con 0,25 s de reacción y la
desaceleración activa de cada ensayo. Si la huella invade el margen de
0,35 m en cualquiera de los dos barridos, se conserva la parada.

En los ensayos de sensibilidad, la parada enclavada sola y la combinada
completaron 9/9 rodeos. El menor margen del rodeo fue de 0,36 m con
enclavamiento solo y de 1,00 m con la combinada. Ambas quedaron detenidas
con el corredor bloqueado o la percepción vencida. El modelo sigue
suponiendo que el rover puede sostener 0,8 m/s en movimiento y que
obedece la orden de 1,2 m/s al arrancar. Queda por medir ambas respuestas
físicas y validar la política con Nav2 y el árbitro.

### Primera integración del enclavamiento

`integration_sim.launch.py experimental_collision_hold:=true` habilita
el prototipo. El valor por defecto es `false`. Recibe la alerta RPP
por `/rosout` y la limita al logger de `controller_server` con meta
activa. El árbitro emite cero y 100% de freno inmediatamente y mantiene
la orden mediante un temporizador steady y al recibir comandos
autónomos. Un cambio normal de estado del monitor o de `PathHealth`
no libera el enclavamiento. El modo manual conserva autoridad. Al
volver a autónomo se conserva el enclavamiento; para un nuevo ensayo
se reinicia el nodo simulado.

```bash
EXPERIMENTAL_COLLISION_HOLD=true ./tools/probe_truck_sim.sh
```

El probe inyecta la alerta y reproduce pulsos positivos de 1,2 m/s
mientras está activa una meta de Nav2. En Gazebo se observaron 31
órdenes después del evento de enclavamiento, todas a cero y con 100%
de freno. El escenario inyecta la alerta; todavía no valida la
reproducción espontánea junto al camión.

`/diagnostics`, ya grabado por la caja negra, incluye la evaluación de
PathHealth con huella SHA-256 y timestamp del plan, contexto, motivo y
timestamp, recepción y edad del costmap global raw observado. Es
evidencia de evaluación, sin confirmación de `setPlan` del controlador.
Quedan pendientes la señal tipada en RPP, la liberación con un plan
nuevo validado a 1,2 m/s, la instrumentación de limpieza de mapas y el
rodeo con margen integrado. Este prototipo todavía no es candidato
a despliegue.

### Señal del controlador y prueba con obstáculo físico

Con `experimental_collision_hold:=true`, el bringup de simulación carga
`ObservedRpp`. Este plugin delega el seguimiento a RPP y publica
`salus_interfaces/ControllerPathEvent` en
`/controller_server/path_events` (reliable, volatile, profundidad 10).
`PLAN_RECEIVED` sale después de `setPlan` e incluye secuencia del
controlador, header original del plan y número de poses.
`COLLISION_PREDICTED` conserva esa identidad y se emite antes de
repropagar la excepción a Nav2. Humble usa la misma clase de excepción
para fallos distintos, por lo que el adaptador reconoce el mensaje de
colisión en el punto de captura. El árbitro usa el evento tipado.
El grabador incluye el tópico y conserva compatibilidad con el disparo
por `/rosout` del controlador anterior.

```bash
EXPERIMENTAL_COLLISION_HOLD=true TRUCK_PHYSICAL_COLLISION=true \
  ./tools/probe_truck_sim.sh
```

Con la pila de simulación en ejecución, el probe coloca la caja física
delante del rover durante una meta activa y espera la predicción
espontánea de RPP. Después inyecta los pulsos de 1,2 m/s para comprobar el
árbitro. Esto valida el disparo por LiDAR y mapa local y el bloqueo de la
orden repetida. El rodeo lateral completo y la reanudación validada a
1,2 m/s quedan pendientes. El parámetro permanece apagado de forma
predeterminada.

### Comprobación de margen de arranque en modo diagnóstico

El perfil experimental estima el primer arco de un candidato válido
desde la pose actual y lo coteja con los mapas local y global raw. La caja
negra registra `restart_candidate_curvature`, `restart_global_arc_clear`
y `restart_local_arc_clear`
dentro de `path_health/evaluation`. El chequeo usa una orden de 1,2 m/s,
0,25 s de reacción, 0,8 m/s² de desaceleración y 0,35 m de margen sobre
la huella acolchada. A esa velocidad se necesitan 1,20 m de recorrido
para reaccionar y detenerse. El mapa debe tener hasta 1 s de antigüedad.
Celdas inscritas, letales, desconocidas o fuera de los límites impiden
dar el resultado favorable.

La estimación toma el primer punto del candidato a partir de 2,3 m y
aún no usa la curvatura efectiva de RPP. Los
diagnósticos se publican en el perfil experimental y no autorizan
movimiento. El enclavamiento sigue vigente hasta reiniciar el ensayo.

### Liberación experimental con un plan posterior a la colisión

El plugin emite `COMMAND_PREVIEW` para comandos positivos exitosos de
RPP, hasta 5 Hz. La evidencia incluye la curvatura efectiva y el plan
cargado. PathHealth pide replantear cuando el plan activo precede a la
última alerta. La validación de reanudación compara el header y número
de poses con el candidato admitido, vuelve a evaluarlo y comprueba el
arco a 1,2 m/s con ambos costmaps posteriores a la alerta. El permiso
caduca en 250 ms de reloj monotónico o al vencer uno de los mapas,
lo que ocurra primero. El árbitro exige escaneo posterior a la alerta,
odometría reciente con el rover detenido, la misma meta y el mismo
plan cargado. Libera solo al recibir un comando seguro coherente con
el arco validado y emite 1,2 m/s en la primera orden.

El probe sin obstáculo inyecta la alerta y verifica que el freno
bloquee los pulsos antes de la reanudación. En modo obstáculo físico,
la alerta proviene de RPP y el probe verifica que los pulsos de
reintento queden bloqueados durante la ventana de prueba. La prueba
de calle libre no acredita un rodeo que ya haya despejado un camión.
Quedan pendientes el rodeo completo, las pruebas de rendimiento y
el registro de limpiezas de costmap con su relación a nuevas
observaciones. La función sigue habilitada solo por el perfil
experimental de simulación.

### Rodeo completo con remolque de 12 m

El probe integrado fija la meta 30 m adelante en el eje inicial. Coloca
un remolque de 12 × 2,5 × 2 m después de que empieza el movimiento.
Para medir la huella usa la pose del modelo en el mundo de Gazebo,
porque la odometría de ruedas se desvió lateralmente varios metros
respecto de esa referencia. La distancia entre las cajas envolventes
es un límite inferior conservador de la separación en las poses muestreadas.

```bash
TRUCK_LONG_TRAILER=true EXPERIMENTAL_COLLISION_HOLD=false ./tools/probe_truck_sim.sh
TRUCK_LONG_TRAILER=true EXPERIMENTAL_COLLISION_HOLD=true ./tools/probe_truck_sim.sh
```

Con el remolque centrado a 14,5 m en sentido longitudinal y −0,85 m
lateral, ambos perfiles pasaron con la huella completa y Nav2 informó
éxito. La línea base dejó 0,777 m de separación mínima estimada y
terminó a 0,073 m del eje. El perfil experimental dejó 0,644 m y terminó
a 0,159 m del eje. Ambas corridas superaron 0,35 m y no activaron
el enclavamiento. Un par de corridas no permite atribuir la diferencia
de separación al cambio de seguridad.

Para provocar el fallo con un obstáculo físico, repetir ambos perfiles
con `TRUCK_CENTER_X_M=9 TRUCK_OFFSET_M=-0.65`. En ese escenario RPP
predijo espontáneamente una colisión. La primera orden registrada tras
la alerta en la línea base fue 0,640 m/s con 0% de freno (+6,0 ms).
Con el enclavamiento, la primera orden fue cero con 100% de freno
(+2,5 ms). La orden residual de la línea base demuestra la diferencia
en la reacción inmediata; no reproduce el pulso de 1,2 m/s del
reintento grabado en campo.

En el par exigente ambos intentos abortaron sin un nuevo plan válido.
Ninguno llegó a ponerse al lado del remolque. El margen mínimo fue
1,259 m en la base y 1,293 m con el enclavamiento. El perfil experimental
registró un enclavamiento y ninguna liberación ni orden positiva tras
la alerta. Este par prueba la reacción de seguridad y el anterior
comprueba que el perfil completa un rodeo viable. La prueba todavía no
reproduce un bloqueo a mitad de un rodeo viable seguido de reanudación
y finalización. La validación física queda fuera del ensayo.

### Reanudación autónoma al lado del remolque

```bash
TRUCK_LONG_TRAILER=true TRUCK_RESTART_BESIDE=true EXPERIMENTAL_COLLISION_HOLD=true \
  ./tools/probe_truck_sim.sh
```

La prueba conserva el remolque físico de 12 m en Gazebo. Inyecta una
predicción de colisión cuando el rover ya circula junto al remolque
para forzar la transición a recuperación en un tramo transitable.
Después del disparo, la parada, el replanteo, la validación y la llegada
a meta usan la pila experimental sin cambios al escenario ni órdenes
del operador. El probe exige reposo junto al remolque, una primera orden
positiva de 1,2 m/s, paso de la huella completa, un margen muestreado
de al menos 0,35 m y éxito de Nav2.

Con desplazamiento lateral −0,85 m, el rover frenó junto al remolque,
reanudó con una orden de 1,2 m/s a los 4,63 s de tiempo de pared y
completó la maniobra. El límite inferior muestreado de separación fue
0,73 m (1,05 m lateral junto al remolque). Terminó a 0,65 m del eje físico.
Se registró un enclavamiento y una liberación. La inyección prueba la
recuperación completa en un paso viable, pero no demuestra que RPP
genere espontáneamente una alerta en esa misma trayectoria.

Con el remolque desplazado −0,35 m, la repetición también llegó a meta.
La primera orden fue 1.2 m/s tras 4.57 s de pared
y la separación mínima estimada fue 0.86 m. Se descartó un intento
previo de ese escenario porque el navegador de Nav2 falló durante el inicio.

### Waypoint ocupado, línea base y detección experimental

`TRUCK_LONG_TRAILER=true TRUCK_BLOCK_GOAL=true ./tools/probe_truck_sim.sh`
coloca una meta de navegación dentro del remolque de 12 m después de
iniciar la marcha. Esta línea base usa una meta simple de Nav2 como
reproducción de la geometría, sin el ejecutor de patrulla.

El ejecutor puede emitir `ROUTE_CHECKPOINT_OCCUPIED` en el perfil
experimental. Usa el primer checkpoint pendiente de una ruta en bucle,
y exige mapas globales distintos con ocupación letal en la huella de
llegada expandida 0,35 m durante al menos un segundo. Una actualización
libre, un dato vencido o una pose protegida invalida la confirmación.
El evento es diagnóstico. La omisión por vuelta, el despacho del
siguiente checkpoint y su visualización en Cockpit quedan pendientes.

En la línea base, la meta (14,50; −0,85) coincidió con el centro del
remolque. Nav2 agotó la espera del guard con `PLANNER_LOOP` después de
rechazar un candidato por margen y terminó en estado abortado. La
huella no llegó a ponerse al lado del remolque. Pasaron 501 pruebas
funcionales de navegación y evaluación, y compiló el conjunto de
paquetes salus_navigation, salus_incident y salus_bringup en Humble.

La selección provisional del desvío valida que el punto bloqueado siga
siendo elegible, busca el siguiente checkpoint real y conserva su vuelta,
rol y acción. El resultado respeta el horizonte y deja intacta la ruta.
En el perfil experimental, `/nav_command_server/hold_for_waypoint_bypass`
(`std_srvs/Trigger`) aplica el freno y obliga a validar un plan posterior.
El servicio exige que la meta anterior sea terminal y que el modo manual
esté desactivado. Pasaron 28 pruebas focalizadas de ocupación, selección,
cancelación y arbitraje. El ejecutor aún debe encadenar cancelación,
enclavamiento, despacho provisional y confirmación de la omisión.

### Recuperación integrada hacia el checkpoint siguiente

```bash
EXPERIMENTAL_COLLISION_HOLD=true TRUCK_PATROL_BYPASS=true ./tools/probe_truck_sim.sh
```

El ejecutor verifica la ocupación, espera la cancelación terminal,
solicita el enclavamiento y despacha solo el siguiente checkpoint real.
La liberación del árbitro se correlaciona con el identificador devuelto
por el servicio de enclavamiento. Solo entonces se emite
`ROUTE_CHECKPOINT_SKIPPED`. El gateway lo guarda como evento de navegación
asociado a la patrulla, sin crédito de visita. Si la verificación no
termina dentro de la ventana experimental de 20 s, se conserva el
checkpoint pendiente y se pausa la ruta para intervención.

Al ubicar la meta en la cara trasera del remolque, la prueba con un
obstáculo que apareció durante el avance confirmó ocupación y despachó
el siguiente checkpoint, pero Smac tampoco encontró una ruta válida
desde la posición de parada. El freno se mantuvo y no se emitió una
omisión. Con el remolque ya estacionado al iniciar la misión, el ejecutor
confirmó ocupación, recibió autorización del árbitro, omitió el
checkpoint bloqueado y acreditó el siguiente sin intervención. El
escenario usa los índices sintéticos de prueba 1 y 2 para representar
los puntos de campo 36 y 37.

Una repetición con la pose mundial de Gazebo confirmó que toda la
huella pasó el remolque y el margen mínimo conservador fue 0,98 m
(1,08 m lateral mientras la huella se solapaba longitudinalmente).

En esa repetición se registraron 30 órdenes de velocidad cero desde
el enclavamiento hasta la primera orden positiva de 1,2 m/s. La línea
base con el mismo circuito y el remolque instalado terminó la meta
bloqueada con un aborto y no acreditó el siguiente punto. Pasaron
386 pruebas funcionales de navegación e historial en Humble.

Con el remolque estacionado desde el inicio, las repeticiones con
semillas 29, 33 y 47 completaron el rodeo de forma autónoma con
0,84 m, 0,81 m y 0,74 m de margen mínimo muestreado, respectivamente.
Se descartaron arranques de Nav2 que agotaron su plazo bajo carga
paralela. Se repitió la semilla 47 con 90 s de espera para la llegada.
Cockpit muestra la omisión en la rama del incidente. Su build y las
pruebas focalizadas de historial pasaron. Dos pruebas de la barra
lateral fallaron en la suite completa.

El primer ensayo con el sucesor bloqueado reveló que un arco despejado
al arranque podía liberar el freno aunque quedara un obstáculo en el
destino. La comprobación de reanudación incluye ahora la huella en la
meta solicitada, además del arco inicial. El probe de sucesor bloqueado
sitúa la cara visible del segundo obstáculo sobre esa meta.

El ensayo corregido con el sucesor visiblemente ocupado dentro del
alcance del LiDAR pasó. El ejecutor solicitó intervención y no publicó
ni liberación ni omisión. Un obstáculo fuera de alcance puede quedar
sin marcar en el mapa global, por lo que un mapa reciente por sí solo
no acredita que se haya observado un destino lejano. La repetición
viable con la comprobación de destino habilitada completó el rodeo con
0,98 m de margen mínimo estimado. La validación de la vuelta siguiente se registra abajo.

### Regresión de la vuelta siguiente

```bash
EXPERIMENTAL_COLLISION_HOLD=true TRUCK_PATROL_BYPASS=true TRUCK_VERIFY_NEXT_LAP=true \
  ./tools/probe_truck_sim.sh
```

El probe retira el remolque físico después de acreditar el sucesor de
la primera vuelta. Espera que la misma misión alcance el punto omitido
en la siguiente vuelta y comprueba que haya una sola omisión. El
margen se calcula con las poses de la primera vuelta, antes de retirar
el obstáculo.

Con la semilla 29 y el modo adaptive_dense, la misma misión registró
una omisión del punto de prueba 1 en loop_iteration=0 y acreditó ese
mismo punto en loop_iteration=1 tras retirar el remolque. El
primer rodeo mantuvo 0,95 m de margen mínimo muestreado. Los
primeros ensayos con metas individuales se detuvieron en los giros
del retorno. Un intento con adaptive_dense agotó el inicio de Nav2.
La ejecución exitosa usó el retorno redondeado y
`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`.
