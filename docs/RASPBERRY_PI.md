# ATLAS en la Raspberry Pi 5

La Pi une el puerto Ethernet del MID-360 con una red Wi-Fi de campo. La Mac ejecuta el SDK de Livox, el SLAM, el visor y la exportación LAZ. El iPhone o iPad muestra el mapa servido por la Mac. No se inicia ninguna captura al encender la Pi.

## Desde la Mac

Con la Pi y la Mac en la misma red guardada, abre Terminal.

```sh
ssh daniel@atlas-pi.local
```

Una vez dentro de la Pi, estos comandos consultan el estado, ejecutan una prueba sin sensor y muestran la clave de la red de campo, respectivamente.

```sh
atlas-pi estado
sudo atlas-pi prueba
sudo atlas-pi clave
```

Guarda la clave en tu gestor de contraseñas antes de salir. Se genera en la Pi y se conserva al reinstalar. La prueba utiliza redes virtuales aisladas y datos sintéticos. No mide velocidad, pérdida de paquetes ni calidad de una captura real.

## Pasar al modo de campo

1. Alimenta la Pi y el MID-360. Conecta el Ethernet **directamente entre el sensor y la Pi**. Evita conectar ese cable a un router o a la red del cliente.
2. Accede a la Pi desde la Mac por una red guardada. Fuera de casa puedes usar el hotspot del iPhone si ambos dispositivos están conectados y se ven entre sí.
3. En la Pi ejecuta `sudo atlas-pi campo`. La Pi comprueba el cable y busca respuesta de `192.168.1.133` por Ethernet antes de cambiar de Wi-Fi. La sesión SSH se interrumpirá al crear la red. Si la red de acceso usa también `192.168.1.0/24`, utiliza otra red de acceso para evitar conflictos.
4. En la Mac, conéctate al Wi-Fi **ATLAS-Campo**. Configura la dirección de la tabla. Puedes crear una ubicación de red separada en macOS para no modificar la configuración habitual. Desconecta el adaptador Ethernet anterior si utiliza la misma IP. Conecta el visor a la misma red con su propia dirección.
5. Desde la carpeta ATLAS en la Mac, con el MID-360 encendido, ejecuta el chequeo correspondiente. Para iniciar la captura quita `--check`. No ejecutes los dos lanzadores a la vez.

```sh
./startAtlas.sh --lidar-wifi-bridge --check
./startFusion.sh --lidar-wifi-bridge --wireless-viewer --without-gnss --tapa-abierta --check
```

| Dispositivo | IPv4 |
| --- | --- |
| Mac, interfaz Wi-Fi | 192.168.1.1 |
| Raspberry Pi, br-atlas | 192.168.1.2 |
| iPad o iPhone con ATLAS Viewer | 192.168.1.3 |
| Segundo visor, si se usa | 192.168.1.4 |
| MID-360 según mid360.json | 192.168.1.133 |

La máscara es `255.255.255.0`. Deja el router y DNS vacíos. El puente local no ofrece DHCP ni Internet. Usa 2,4 GHz, canal 6, WPA2 con clave propia y comunicación entre los clientes. En ATLAS Viewer, abre **Mapa → Ajustes** y usa la IP de la Mac. La prueba de campo pendiente consiste en comparar una captura breve con otra por cable, revisando pérdida de datos, continuidad de la IMU y trayectoria antes de usarla en producción. Consulta la [guía de fusión](FUSION_SESSION.md).

## Volver al Wi-Fi normal

Detén primero la captura y espera a que se guarden los archivos. En una Terminal de la Mac conectada a ATLAS-Campo ejecuta lo siguiente.

```sh
ssh -t -o HostKeyAlias=atlas-pi.local daniel@192.168.1.2 'sudo atlas-pi casa'
```

Restablece en la Mac tu ubicación de red normal o IPv4 por DHCP y vuelve a tu Wi-Fi. El comando `casa` intenta recuperar el perfil que estaba activo antes, incluso si era el hotspot. Si la red de campo queda **cinco minutos sin clientes Wi-Fi**, la Pi también intenta regresar. Si se pierde el acceso, desconecta los clientes de ATLAS-Campo y espera esos cinco minutos. El modo de campo no arranca automáticamente al encender la Pi.

Si el punto de acceso no aparece, consulta desde la red habitual `sudo journalctl -u atlas-campo -b -n 30 --no-pager`. Confirma cable, alimentación, IP del sensor y ausencia de otra red en el mismo rango.

## Copiar una nube a un USB de cliente

Espera el aviso **LAZ verificado** en la Mac. La transferencia es manual. Para enviar una nube a la Pi, sustituye el nombre del ejemplo por el de tu sesión. Elige un nombre nuevo para cada entrega.

```sh
scp "$HOME/Dev/PC_DATA/mi-sesion.laz" daniel@atlas-pi.local:ATLAS/entregas/
```

Conecta la memoria USB a la Pi. Desde SSH, identifica su partición por tamaño, modelo y etiqueta. Si ya está montada usa su ruta real. Si está desmontada, usa `udisksctl mount -b /dev/sdX1` sustituyendo `sdX1` por la partición USB correcta. Evita seleccionar la microSD `mmcblk0`. Una sesión remota puede necesitar autorización local para montar la memoria.

```sh
lsblk -o NAME,TRAN,SIZE,MODEL,LABEL,FSTYPE,MOUNTPOINTS
atlas-entrega mi-sesion.laz /media/daniel/CLIENTE
```

La ruta es un ejemplo. La herramienta exige la raíz de una unidad USB montada y escribible por tu usuario, rechaza enlaces y comprueba firma LASF y espacio. Verifica la copia por SHA-256 antes de publicarla sin sustituir archivos existentes. No valida la geometría. Para archivos de 4 GiB o más usa exFAT u otro sistema compatible. El original permanece en `~/ATLAS/entregas`. Desmonta la partición correcta con `udisksctl unmount -b /dev/sdX1` antes de retirarla.

## Mantenimiento

En la Pi se instaló el código en `~/ATLAS`, los comandos en `/usr/local/bin`, las pruebas de red y el JSON del LiDAR en `/usr/local/share/atlas-pi`, y el servicio manual en `/etc/systemd/system/atlas-campo.service`. Los perfiles de NetworkManager son `atlas-puente`, `atlas-lidar` y `atlas-ap`. No incluyen USB ni sustituyen los perfiles Wi-Fi guardados.

Para reinstalar desde la copia de la Pi, con el modo de campo detenido, ejecuta lo siguiente.

```sh
cd ~/ATLAS
python3 -B -m unittest discover -s tests/pi
sudo bash tools/pi/install.sh
sudo atlas-pi prueba
```

Para retirar el modo de campo, primero vuelve a la red habitual. Luego se pueden borrar exclusivamente esos tres perfiles mediante `sudo nmcli connection delete atlas-ap atlas-lidar atlas-puente`. Al eliminar `atlas-ap` también se elimina su clave. No se borran las nubes guardadas.
