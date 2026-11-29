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
