# 0018 · Plazo de despacho para reintentos de navegación

Una llamada ROS a `SetNavGoalLL` puede quedar pendiente sin respuesta. El
ejecutor necesita vencer la espera y detener la recuperación aunque Nav2
siga publicando telemetría. La expiración no demuestra si el servidor alcanzó
a enviar la orden a Nav2.

El request añade `dispatch_deadline_steady_ns` (`uint64`, nanosegundos
monotónicos del host, default 0). Cero conserva el comportamiento de los
llamadores que no solicitan plazo. El productor para este flujo es
`route_executor` y el consumidor es `nav_command_server` en el servicio
fiable existente `/nav_command_server/set_goal_ll`. Ambos procesos viven
en el mismo host en las composiciones soportadas y comparten el reloj
monotónico, incluso con el reloj de simulación pausado.

El servidor descarta requests vencidos al recibirlos y vuelve a comprobar
el plazo antes de despachar la acción, después de convertir las coordenadas
y reiniciar la admisión del path. Si el ejecutor vence la espera, invalida la
respuesta pendiente, solicita cancelación y freno y pide intervención. La
ruta conserva el waypoint hasta que el operador resuelva el estado de la
meta. El timeout no autoriza otra meta automática, porque una respuesta
perdida puede corresponder a una meta ya enviada.

El campo conserva la semántica de los clientes actuales tras recompilar. El
cambio de definición ROS requiere actualizar juntos los nodos y los clientes
ROS que usan `SetNavGoalLL`. La interfaz web conserva sus campos.
