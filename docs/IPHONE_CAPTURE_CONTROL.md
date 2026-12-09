# Control de captura desde una Mac enlazada

ATLAS Viewer lee `Documents/ATLASControl/request.json` una vez por segundo mientras
la app está en primer plano, además de comprobarlo al entrar en primer plano.
El temporizador pertenece al coordinador persistente de la app: las actualizaciones
del mapa y los contadores de imágenes no reinician su intervalo. Se invalida cuando
la escena deja de estar activa y al destruir el coordinador.
Esta carpeta se crea al abrir la app. El supervisor puede escribir mediante
`devicectl device copy to --domain-type appDataContainer --domain-identifier
com.atlas.viewer`. No hay URL pública que active la cámara ni puerto nuevo.
La app debe estar instalada, el dispositivo desbloqueado y autorizado para la Mac.
`devicectl device process launch` usa `--activate` por defecto; no se debe usar
`--terminate-existing` para entregar una orden.

No reemplazar ni borrar el contenido de `ATLASControl`: sus carpetas `commands/`
y `sessions/` conservan los recibos que impiden repetir capturas al relanzar la app.
Una copia parcial de `request.json` se ignora hasta que sea JSON válido.

## Orden v1

Cada orden necesita un `command_id` UUID nuevo. Cada recorrido necesita un
`session_id` UUID nuevo, compartido con la sesión del supervisor en la Mac.

```json
{
  "schema_version": 1,
  "command_id": "8d74f307-b44b-4a12-ac16-f5b2e66568ac",
  "session_id": "7a12f0be-5d32-48b1-aef9-4c96cdd27be2",
  "action": "start",
  "host": "192.168.100.160",
  "issued_unix_s": 1793400000,
  "expires_unix_s": 1793400060
}
```

Los tiempos del ejemplo deben sustituirse por la hora actual al emitir la orden.
El plazo máximo es 120 segundos; no se aceptan órdenes vencidas ni emitidas más
de 5 segundos en el futuro. Son tiempos de **caducidad de la orden**, sin relación
con los timestamps de exposición ni con la sincronización LiDAR/cámara.

`host` es opcional: acepta dirección IPv4/IPv6 o nombre de host, con puerto
opcional. No admite URLs, rutas ni credenciales. Sin `host`, la app conserva la
conexión actual y busca por Bonjour si está desconectada. No modifica interfaces
de red ni deduce la IP de Ethernet, Wi-Fi o el hotspot.

Para un arranque RGB provisional, START admite `rgb_preview_profile_id`, un
identificador del catálogo de 1–128 caracteres ASCII `[A-Za-z0-9._-]`. Se exige
coincidencia exacta: un perfil desconocido se rechaza sin iniciar captura. La app
selecciona y persiste ese perfil, configura el encoder de color, activa el envío
RGB y muestra el mapa antes de comenzar la grabación. No cambia `verified`.
El ACK de un START aceptado incluye el mismo `rgb_preview_profile_id`; el
supervisor lo exige antes de abrir el servidor LiDAR para evitar imágenes
pendientes de un perfil anterior. La app antigua que no admita este campo debe
actualizarse. STOP no admite el campo, ni siquiera como `null`.

El START RGB de `startFusion.sh` incluye `stream_only: true`. En ese modo,
`recording` indica que la cámara ya entregó una imagen con tracking normal y
está preparada para transmitir. Los ACK de START y STOP incluyen `stream_only`,
`transmitted_frames` cuenta los envíos completados por la conexión y los
contadores de archivos permanecen en cero. La carpeta es `null`. Al terminar,
la Mac copia el mapa RGB validado a Documents. Un START sin este campo conserva
la grabación original, como solicita `--save-camera-originals`.

`start` se rechaza si existe grabación, finalización o inicio pendiente. Selecciona
cámara trasera 1×, solicita permiso si es necesario y espera hasta 30 segundos
una imagen nueva con tracking ARKit normal. En el modo de grabación, sólo entonces inicia el registro JPEG
y las poses a frecuencia completa. El manifiesto `session.json` incorpora
`mac_session_id`, con el UUID del recorrido. Repetir una orden consumida o intentar
reutilizar un `session_id` aceptado no inicia otra grabación, incluso al relanzar.

Para detener, escribir otra orden con `action: "stop"`, `command_id` nuevo y el
**mismo** `session_id`; omitir `host`. Sólo detiene/cancela esa grabación administrada
por la Mac. Una grabación manual o de otra sesión permanece intacta. El visor y la
sesión de cámara pueden permanecer abiertos para revisar el encuadre.

## Confirmación v1

La app escribe atómicamente `Documents/ATLASControl/status.json`:

```json
{
  "schema_version": 1,
  "command_id": "8d74f307-b44b-4a12-ac16-f5b2e66568ac",
  "session_id": "7a12f0be-5d32-48b1-aef9-4c96cdd27be2",
  "state": "recording",
  "recording_directory": "ATLASCaptures/6D99C010-997A-4F7E-94FB-58396CD25024",
  "keyframes": 4,
  "pose_samples": 50,
  "error": null,
  "updated_unix_s": 1793400002
}
```

Estados: `pending`, `recording`, `stopping`, `complete`, `failed`, `rejected`.
El supervisor debe comprobar versión y coincidencia de **ambos UUID**, y esperar
`recording` para confirmar la cámara; lanzar la app o copiar la orden no confirma
que esté grabando. `recording_directory` es relativa a Documents; puede ser `null`
si falla el inicio o si se cancela antes de la primera imagen. Validar esa ruta
antes de usarla en la Mac.

En el modo de grabación, después de STOP, `complete` sólo se emite cuando terminan ambos escritores y se
crea `complete.json`. Copiar esa carpeta exacta conserva JPEG, poses, calibración,
manifiesto y marcador de finalización. Una orden STOP cancelada durante `pending`
puede completar sin carpeta y con cero muestras: no debe presentarse como captura.

Si la app pasa a segundo plano, cancela el inicio pendiente o finaliza la grabación
administrada y comunica `failed`; no intenta mantener la cámara grabando bloqueada.
Después de un cierre inesperado, un ACK pendiente/activo anterior se invalida y
no se reanuda automáticamente. La suspensión del dispositivo puede retrasar el
último ACK: el supervisor debe informar del timeout y pedir abrir/desbloquear ATLAS,
sin matar la app ni asumir que la copia terminó.

Este control automatiza el inicio y la asociación de carpetas. No verifica
extrínsecos, no sincroniza relojes y no habilita por sí solo la fusión RGB.

## Pruebas sin dispositivos

`bash tests/ios/run_capture_control_tests.sh` ejecuta el parser y coordinador real
con cámara/conexión simuladas y una carpeta temporal. Comprueba caducidad, hosts,
propiedad de la sesión, grabaciones manuales, repetición, reinicio, JSON parcial,
espera de primera imagen y finalización de escritores. La captura ARKit y el
transporte `devicectl` se deben comprobar por separado con un dispositivo.
