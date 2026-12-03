# Parada remota de SALUS

El botón de bloqueo de Cockpit revoca la sesión de mando web. El puente
WebSocket procesa ese cambio por separado de Nav2. Por eso una misión
ya activa puede seguir publicando movimiento. La parada por radio y el
E‑STOP UART se aplican más abajo, en el control de actuadores del ESP32.
Este trabajo comienza por ubicar la orden de parada remota en el punto
de aplicación del comando, por delante de los dos modos de entrada del
controlador.

## Primer corte

El servicio ROS de activación existe en `sim_gazebo`. La parada se aplica
en el callback y se mantiene en los ciclos siguientes. La solicitud es
idempotente. El estado aparece en `/controller/status`. El servicio
sigue el contrato documentado en el README de `salus_control`.

## Puente web en simulación

La composición integrada habilita `activate_remote_stop`. Una conexión
normal puede pedirla con el mando bloqueado o tomado por otra conexión.
La vista de solo lectura conserva su restricción. El puente devuelve un
acuse correlacionado después de la respuesta del controlador. Ese acuse
informa la aceptación de la orden y requiere telemetría independiente
para confirmar el freno y la detención.

## Evidencia local

En ROS Humble, un nodo de prueba publicó órdenes automáticas de 1 m/s
de forma continua. El puente WebSocket aceptó la parada con el mando
bloqueado. En los ciclos siguientes, el estado del controlador mostró
tracción inhibida, velocidad solicitada cero y freno solicitado al
100 %. La prueba ejercitó los nodos web y de control con backend de
simulación, sin dinámica de Gazebo ni actuadores físicos.

## Pérdida de conectividad durante una misión autónoma

La misión activa puede continuar durante los primeros 15 minutos
consecutivos sin enlace. El rover mide el tiempo localmente. Si el
enlace regresa antes del límite, termina el conteo y la misión continúa.

Al alcanzar 15 minutos, el rover inicia una detención suave. Mantiene
inhibido el movimiento autónomo una vez detenido y libera el freno
para permitir el desplazamiento manual. La liberación requiere confirmar
velocidad cero. Queda pendiente establecer cómo verificar que el rover
pueda quedarse inmóvil sin freno en una pendiente. Una reconexión después
de la detención permite al operador enviar una nueva orden de marcha.

Esta política es independiente de `DETENER ROBOT`, que solicita
frenado inmediato cuando recibe la orden. El heartbeat actual del puente
web vigila la sesión del dueño del mando. Cerrar Cockpit, bloquear los
controles o transferir el mando no demuestra un corte de 4G. Queda por
definir la señal de conectividad que alimentará el temporizador local.

## Integración pendiente

- Incorporar al estado de rearme el resultado de la cancelación y
  verificar que no aparezcan nuevas órdenes de movimiento.
- Diseñar el rearme para exigir que el robot esté detenido y que no
  queden misiones ni órdenes de movimiento capaces de reanudar la marcha.
- Verificar la persistencia ante reinicios del sistema integrado y en el rover.
- Implementar y probar la política de pérdida de conectividad descrita arriba.
- Integrar la orden autorizada con Cockpit y distinguir aceptación del
  controlador, freno aplicado y velocidad cero.
- Validar en simulación integrada y en banco la prioridad sobre Nav2 y
  el control manual, el corte del enlace y la recuperación. Validar
  UART, firmware y distancia de frenado antes de habilitar el botón
  rojo para operación real.

## Primer paso del rearme

El controlador descarta consignas mientras la parada está enclavada.
La política de rearme exige confirmación positiva de telemetría
vigente, velocidad dentro del umbral de reposo, cancelación terminal
de todas las órdenes autónomas y mando manual en neutro. Una respuesta
ausente o un valor inválido conserva el bloqueo. El umbral de velocidad
se deberá fijar con mediciones del sensor. La integración del botón se describe más abajo.


## Cancelación después de activar la parada

Tras aceptar el enclavamiento, el puente cancela primero la patrulla,
luego la ruta y finalmente el objetivo Nav2. También desactiva el mando
manual. Cada intento se realiza aunque el anterior falle. El acuse se
devuelve al recibir la aceptación del controlador. El puente conserva
la cancelación en segundo plano aunque el cliente se desconecte y agrupa
las solicitudes repetidas mientras está trabajando. Publica el resultado
aparte y lo incluye en el estado para clientes que se reconecten. El
rearme exige además telemetría vigente y confirmar que no haya movimiento pendiente.

## Rearme del botón en simulación

El puente publica `remote_stop_status` en `state`. Cuando la cancelación
termina y la telemetría reciente confirma E‑STOP y velocidad dentro de
0,02 m/s, muestra que el rearme está disponible. El operador con el
mando debe confirmar. El puente vuelve a comprobar ruta, patrulla,
objetivo y mando manual antes de llamar al controlador. El controlador
comprueba de nuevo su propia telemetría e invalida las consignas
almacenadas antes de liberar la parada. El botón vuelve a su acción de
parada y el controlador aplica una consigna de reposo.

La disponibilidad y el umbral de 0,02 m/s son para simulación. La simulación integrada persiste el enclavamiento en disco. La integración
UART y las pruebas de reinicio y detención en el rover siguen pendientes.


### Temporizador de pérdida de enlace

La política pura toma una observación de conectividad y tiempo monotónico
local. Antes de 900 s consecutivos permite que continúe la misión. Una
reconexión antes del límite reinicia el conteo. Tras alcanzar el límite
mantiene la pausa al reconectar. Falta conectar esta política a una
observación de 4G independiente de la sesión de Cockpit y a la autoridad
de consignas de navegación. No se habilita sobre equipos reales.

## Preparación del perfil UART y observación del enlace

El perfil real mantiene `enable_uart_remote_stop:=false`. Con el perfil
de banco habilitado, el controlador requiere un archivo persistente.
Una parada guardada o un estado ilegible arranca enclavado. Si el
archivo aún no existe, arranca a velocidad cero con tracción inhibida y
freno liberado. El transporte prepara
la trama de parada antes de abrir el puerto, conserva E‑STOP al cerrar
y actualiza los campos de mando bajo un solo bloqueo. Cockpit distingue
acuse, freno confirmado, reposo y datos vencidos.

La rama de firmware `agent/remote-stop-uart` mantiene el E‑STOP recibido
mientras falten tramas frescas y evita que los overrides de tracción
lo anulen. Una trama fresca vuelve a ser la autoridad, por lo que la
primera trama conservada por el controlador tras reiniciar debe mantener
el E‑STOP. El latch del ESP32 reside en RAM. La prueba al reiniciar el
propio ESP32 y la validación física siguen pendientes.

El monitor `remote_link_monitor` comprueba por HTTP(S) el endpoint
configurado cada 5 s con 2 s de timeout, sin proxy ni redirecciones.
Publica `/salus/remote_link_connected` y
`/salus/remote_link_pause_due` como `std_msgs/msg/Bool`, fiables y
transient local. El controlador tiene una entrada de prueba
`enable_remote_link_motion_hold` desactivada por defecto, que cuando se
enclava emite reposo mientras respeta solicitudes de freno y E‑STOP.
Todavía falta conectar la pausa de la misión y la orden de continuar
conservando el progreso. El perfil real no habilita la retención por enlace.

Inspección de solo lectura en la Jetson: checkout `63b9906`, servicio
`salus-robot-real.service` activo, servicio legacy inactivo, interfaz
`tailscale0` activa y dispositivo `/dev/ttyUSB0` presente. Las
versiones de firmware y el dueño efectivo de la UART aún deben
verificarse en banco. No se modificó el despliegue.

### Recepción de la pausa en navegación

Nav2, el ejecutor de rutas y el coordinador de patrullas reciben
`/salus/remote_link_pause_due`. El servidor de navegación cancela el
objetivo sin solicitar frenado de emergencia y convierte las consignas
automáticas de marcha a cero. Las solicitudes de freno de seguridad
siguen pasando. Ruta y patrulla conservan su estado pausado y rechazan
nuevas misiones mientras la pausa siga activa. Un mensaje falso de
reconexión conserva el enclavamiento. Queda pendiente la orden
autorizada de continuar desde el progreso guardado y la prueba
integrada de los tres nodos.

### Progreso al continuar

La transición de ruta conserva el checkpoint, los puntos alcanzados y la
vuelta del circuito. La patrulla guarda la fase previa y el contexto de
retorno a HOME. Estas transiciones solo liberan pausas causadas por el
enlace. Aún falta exponer y coordinar la orden de continuar entre el
monitor, el arbitraje y los ejecutores. El despliegue real conserva los
valores por defecto.

### Orden CONTINUAR

El panel de misión de Cockpit presenta CONTINUAR al recuperar el enlace.
`resume_remote_link` exige la sesión de mando, telemetría válida de
reposo y el objetivo anterior cancelado. La Jetson comprueba otra vez
`/health` (respuesta HTTP 204). El puente libera primero el arbitraje,
restaura la fase de patrulla y finalmente solicita al ejecutor retomar
su checkpoint. Si falla una etapa, vuelve a solicitar el enclavamiento
al monitor. El acuse corresponde a la solicitud de reanudación. El
estado posterior de misión y Nav2 informa el resultado de la ejecución.

La simulación y la composición real pueden arrancar el monitor con
`enable_remote_link_monitor` y `operator_health_url`. Los perfiles
mantienen esa opción apagada por defecto. La ruta de producción debe
confirmarse con el endpoint real desde la Jetson.

### Verificación de la integración y condición de despliegue

Compilaron los 15 paquetes ROS. La suite completa registró 1554 pruebas,
cero fallos y cinco omitidas. Pasó el smoke operativo de Cockpit.
Una prueba adicional con HTTP real, monitor ROS y WebSocket confirmó que
la recuperación mantiene la pausa, que el mando bloqueado impide continuar
y que el operador autorizado llama en orden a arbitraje, patrulla y ruta.
En esta prueba los servicios de navegación fueron dobles. Las pruebas de
Gazebo de ruta y patrulla encontraron un bloqueo de arranque Nav2/TF antes
de ejecutar las misiones. La repetición aislada de ruta también quedó
bloqueada en el arranque.

La Jetson alcanzó `https://rover.seguridadautonoma.com/health`, pero
prod devolvió HTTP 200 con `text/html` para esa ruta y para la raíz.
Antes de habilitar el monitor, publicar la regla del proxy de Cockpit
y comprobar desde la Jetson que `/health` devuelve HTTP 204. La prueba
fue de solo lectura y no cambió el servicio ni el ESP32.

### Recuperación del enlace sin misión

El 3 de diciembre de 2026, con Jetson en `0f23c0f`, Cockpit mostró una
pausa de enlace y recibió `CONTROL_OWNED` al continuar. El puente
rechazaba la orden por titularidad antes de consultar la navegación.
Por separado, el monitor podía enclavar la pausa tras un corte aun con
el robot inactivo, y el camino de reanudación exigía una ruta pausada.

El puente consulta Nav2, ruta y patrulla tras recuperar el enlace.
Cuando los tres confirman que no hay movimiento solicitado ni misión
activa o pausada, libera la pausa mediante servicios de desarme que
no reanudan misiones. El monitor vuelve a verificar el endpoint antes
de liberar el enclavamiento. Las misiones pausadas conservan la
confirmación explícita desde la sesión de mando. Una conexión cerrada
entrega el mando antes de esperar sus solicitudes pendientes.
