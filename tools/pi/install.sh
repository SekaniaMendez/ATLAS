#!/bin/bash
# Instalación local en Raspberry Pi OS. El servicio queda inactivo hasta "campo".
set -euo pipefail
umask 077
export LC_ALL=C
cd "$(dirname "$0")"
[[ $EUID == 0 ]] || { echo 'Usa sudo bash tools/pi/install.sh' >&2; exit 1; }
for tool in nmcli ip /usr/sbin/iw systemctl systemd-analyze python3 findmnt ping unshare; do
  command -v "$tool" >/dev/null || { echo "Falta $tool" >&2; exit 1; }
done
test -d /sys/class/net/eth0 && test -d /sys/class/net/wlan0 || exit 1
systemctl is-active --quiet NetworkManager
if systemctl is-active --quiet atlas-campo.service; then
  echo 'Sal del modo de campo antes de actualizar.' >&2
  exit 1
fi
/usr/bin/python3 -I - <<'PY'
from pathlib import Path
import configparser, json, os, secrets, subprocess, sys, tempfile
if sys.version_info < (3, 11):
    sys.exit("ATLAS para Pi necesita Python 3.11 o posterior.")
config=json.loads(Path("../../config/livox/mid360.json").read_text())
host=config["MID360"]["host_net_info"]
if (config["lidar_configs"][0]["ip"]!="192.168.1.133" or any(
        host[k+"_ip"]!="192.168.1.1" for k in ("cmd_data","point_data","imu_data","push_msg"))):
    sys.exit("El perfil del MID-360 cambió. Revisa las direcciones antes de instalar.")
for source in ("atlas_pi.py", "atlas_entrega.py", "check_bridge.py"):
    compile(Path(source).read_bytes(), source, "exec")
directory=Path("/etc/NetworkManager/system-connections")
names=("atlas-puente","atlas-lidar","atlas-ap")
files=[directory/(name+".nmconnection") for name in names]
uuids=("62bc5ef1-b24e-4c87-91ad-cacf18ed92b2","5a383761-ae03-4697-a82a-97aadce25a01",
       "0a2cfdbd-2359-4e8b-9f2a-aba505bc71af")
key=secrets.token_hex(12)
known=subprocess.check_output(["nmcli","-t","-f","NAME,UUID","con","show"],text=True).splitlines()
for name,uid,path in zip(names,uuids,files):
    for row in known:
        if (row.startswith(name+":") or row.endswith(":"+uid)) and (
                row!=name+":"+uid or not path.is_file()):
            sys.exit(f"Conflicto con el perfil {name}. No se reemplazará.")
    if path.exists():
        prior=configparser.ConfigParser(interpolation=None)
        prior.read(path)
        if path.is_symlink() or prior.get("connection","uuid")!=uid:
            sys.exit(f"El perfil {path} no pertenece a esta instalación.")
        if name=="atlas-ap":
            key=prior.get("wifi-security","psk")

def profile(i, kind, device, body):
    link="autoconnect-ports=0" if i==0 else f"controller={uuids[0]}\nport-type=bridge"
    return f"""[connection]
id={names[i]}
uuid={uuids[i]}
type={kind}
interface-name={device}
autoconnect=false
{link}

{body}
"""

profiles=[
    profile(0,"bridge","br-atlas","""[bridge]
stp=false
multicast-snooping=false

[ipv4]
method=manual
address1=192.168.1.2/24
never-default=true

[ipv6]
method=disabled"""),
    profile(1,"ethernet","eth0","[ethernet]\n\n[bridge-port]"),
    profile(2,"wifi","wlan0",f"""[wifi]
mode=ap
ssid=ATLAS-Campo
band=bg
channel=6
ap-isolation=0

[wifi-security]
key-mgmt=wpa-psk
proto=rsn;
pairwise=ccmp;
group=ccmp;
psk={key}

[bridge-port]""")
]
# Validar todos antes de copiar. La clave se genera en la Pi y nunca se pasa por argv.
with tempfile.TemporaryDirectory(dir=directory) as scratch:
    for name,data,file in zip(names,profiles,files):
        subprocess.run(["nmcli","--offline","con","modify","connection.id",name],
                       input=data,text=True,stdout=subprocess.DEVNULL,check=True)
        target=Path(scratch)/file.name
        target.write_text(data)
        target.chmod(0o600)
    for file in files:
        os.replace(Path(scratch)/file.name,file)
subprocess.run(["nmcli","con","load",*map(str,files)], check=True)
for uid in uuids:
    value=subprocess.check_output(["nmcli","-g","connection.autoconnect","con","show","uuid",uid],text=True)
    if value.strip()!="no":
        sys.exit("No se pudo confirmar que el modo de campo esté desactivado.")
PY
install -d -m 0755 /usr/local/share/atlas-pi
install -m 0644 ../../config/livox/mid360.json check_bridge.py /usr/local/share/atlas-pi/
install -m 0755 atlas_pi.py /usr/local/bin/atlas-pi
install -m 0755 atlas_entrega.py /usr/local/bin/atlas-entrega
install -m 0644 atlas-campo.service /etc/systemd/system/atlas-campo.service
systemd-analyze verify /etc/systemd/system/atlas-campo.service
systemctl daemon-reload
/usr/local/bin/atlas-pi estado
