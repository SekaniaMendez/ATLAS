"""Publish an ATLAS multiview fixture chronologically through the actual HTTP server and inference worker."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
from urllib.error import URLError
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[2]


def write_atomic(path, obj):
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(obj, ensure_ascii=False, allow_nan=False))
    temp.replace(path)


def wait_for_frame(url, server, session, view=None):
    deadline = time.monotonic()+120
    while time.monotonic()<deadline:
        if server.poll() is not None:
            raise RuntimeError(f"El servidor terminó con código {server.returncode}")
        try:
            with urlopen(url, timeout=5) as response:
                state=json.load(response)
        except URLError:
            time.sleep(.15)
            continue
        if state.get('session')!=session:
            raise RuntimeError("El puerto está publicando otra sesión")
        if state['state']=='error':
            raise RuntimeError(state.get('message', 'Falló el clasificador'))
        if state['state']=='ready' and (view is None or (state.get('latest') or {}).get('view')==view):
            return state
        time.sleep(.1)
    raise TimeoutError(f"El servidor no publicó la vista {view}")


def main(args):
    manifest=json.loads((args.fixture/'vistas.json').read_text())
    args.destination.mkdir(exist_ok=False,parents=True)
    sectors=args.destination/'sectores-foto'
    def link(source,target):
        try:
            os.link(source,target)
        except OSError:
            shutil.copyfile(source,target)
    shutil.copytree(args.fixture/'sectores-foto',sectors,copy_function=link,
                    ignore=shutil.ignore_patterns('status.json','*.tmp'))
    status=sectors/'status.json'
    write_atomic(status, {'sector':0, 'views':0})
    url=f'http://127.0.0.1:{args.port}'
    command=[sys.executable,str(ROOT/'tools/fusion/live_photo_server.py'),'--sectors',str(sectors),
             '--objetos-dir',str(args.destination/'observados'),'--clasificar-en-vivo','--port',str(args.port)]
    with (args.destination/'http.log').open('w') as log:
        server=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
        try:
            wait_for_frame(url+'/objetos.json',server,args.destination.name)
            for f in manifest['frames']:
                if server.poll() is not None:
                    raise RuntimeError(f"El visor terminó: {server.returncode}")
                write_atomic(status,{'sector':f['sector'],'views':f['revision']})
                state=wait_for_frame(url+'/objetos.json',server,args.destination.name,f['view'])
                print(f"{f['seq']} / {f['view']} · {state['processed']} vistas",flush=True)
                saved=args.destination/'estados'
                saved.mkdir(exist_ok=True)
                write_atomic(saved/f"{f['seq']}.json",state)
            print(f"Reproducción completa. {url}",flush=True)
            if args.keep:
                server.wait()
        finally:
            if server.poll() is None:
                server.send_signal(signal.SIGINT)
                server.wait(timeout=15)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fixture',type=Path)
    parser.add_argument('destination',type=Path)
    parser.add_argument('--port',type=int,default=47840)
    parser.add_argument('--keep',action='store_true',help='Mantener el visor local abierto al terminar.')
    main(parser.parse_args())
