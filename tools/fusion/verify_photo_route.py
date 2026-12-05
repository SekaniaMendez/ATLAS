"""Publish a route with only photographic patches confirmed in independent rendered views."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


TOOLS = Path(__file__).resolve().parent
STRUCTURE = TOOLS.parents[1] / 'build/structure-venv/bin/python'


def read(path):
    return json.loads(path.read_text())


def save(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n')


def material_configs(directory):
    manifest = read(directory/'manifest.json')
    return [directory/p for p in manifest['patches']]


def copy_output(source, target):
    # Keep the editable deliverable independent of the input.
    shutil.copy2(source, target)


def model_inputs(metadata, model, scratch):
    if metadata == model:
        return metadata
    scratch.mkdir()
    for p in metadata.iterdir():
        if p.name not in {'recorrido.glb', 'recorrido-OBJ.zip', 'comprobacion', 'materiales'}:
            (scratch/p.name).symlink_to(p, target_is_directory=p.is_dir())
    for name in ('recorrido.glb', 'recorrido-OBJ.zip', 'materiales', 'comprobacion'):
        p = model/name
        if p.exists():
            (scratch/name).symlink_to(p, target_is_directory=p.is_dir())
    return scratch


def verify(session, metadata, dest, model=None):
    if os.path.lexists(dest):
        raise FileExistsError(dest)
    session = session.resolve(strict=True)
    metadata = metadata.resolve(strict=True)
    model = model.resolve(strict=True) if model else metadata
    previous = model/'comprobacion/resumen.json'
    prior = read(previous) if previous.is_file() else {}
    if prior and prior.get('sesion') != session.name:
        raise ValueError('La malla verificada de entrada pertenece a otra sesión.')
    glb = model/'recorrido.glb'
    archive = model/'recorrido-OBJ.zip'
    for p in (glb, archive, metadata/'registro-camaras.npz'):
        if not p.is_file():
            raise FileNotFoundError(p)
    dest = dest.absolute()
    dest.parent.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    for key in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','VECLIB_MAXIMUM_THREADS'):
        env.setdefault(key, '1')

    def run(tool, *args):
        subprocess.run([STRUCTURE, TOOLS/tool, *args], check=True, env=env)

    with tempfile.TemporaryDirectory(dir=dest.parent, prefix='.atlas-fotocontrol-') as tmp:
        work = Path(tmp)
        publish = work/'publicacion'
        checks = publish/'comprobacion'
        checks.mkdir(parents=True)
        route = model_inputs(metadata, model, work/'entrada')
        regions = checks/'regiones.json'
        proposals = checks/'propuestas'
        run('evaluate_route_photo_alignment.py', session, route, regions)
        run('propose_photo_patches.py', session, route, regions, proposals)
        configs = material_configs(proposals)
        by_name = {read(p)['name']:p for p in configs}
        if len(by_name) != len(configs):
            raise ValueError('Nombres duplicados en las propuestas de material')
        active = list(by_name)
        rounds = []
        excluded_sources = set(prior.get('excluded_source_frames', []))
        if prior.get('rondas'):
            final_report = previous.parent/prior['rondas'][-1]['informe']
            excluded_sources.update(read(final_report)['excluded_source_frames'])
        chosen = None
        while active:
            number = len(rounds)+1
            candidate = work/f'malla-{number}'
            run('apply_photo_patches.py', glb, session, metadata/'registro-camaras.npz', candidate,
                *[by_name[n] for n in active], '--automatic', '--obj')
            evidence = checks/f'vistas-{number}'
            run('check_photo_patch_views.py', session, route, candidate/'recorrido.glb', proposals, evidence)
            validation = read(evidence/'validacion.json')
            excluded_sources.update(validation['excluded_source_frames'])
            confirmed = set(validation['accepted'])
            next_active = [name for name in active if name in confirmed]
            rounds.append(dict(evaluadas=active, aprobadas=next_active, informe=f'{evidence.name}/validacion.json'))
            if next_active == active:
                chosen = candidate
                break
            # Regenerating a smaller set may expose a different edge. Check the exact final GLB.
            active = next_active
            shutil.rmtree(candidate)
        if chosen is not None:
            for filename in ('recorrido.glb','recorrido-OBJ.zip'):
                (chosen/filename).rename(publish/filename)
        else:
            copy_output(glb, publish/glb.name)
            copy_output(archive, publish/archive.name)
        fields = read(regions)['summary']
        summary = dict(sesion=session.name, sectores=fields['sectors'],
                       regiones_entre_fotos=fields['accepted_regions'], materiales_propuestos=len(configs),
                       aplicados=active, rondas=rounds, excluded_source_frames=sorted(excluded_sources),
                       resultado='ajustes_confirmados' if active else 'se_conserva_la_malla_de_entrada')
        save(checks/'resumen.json', summary)
        if os.path.lexists(dest):
            raise FileExistsError(dest)
        publish.rename(dest)
    print(f"Comprobación fotográfica: {len(active)} materiales aprobados. {dest}", flush=True)
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('route', type=Path, help='Ruta refinada con poses y sectores')
    parser.add_argument('destination', type=Path, help='Carpeta nueva de entrega')
    parser.add_argument('--model-dir', type=Path, help='Última versión de la misma ruta con GLB y OBJ')
    args = parser.parse_args()
    try:
        verify(args.session, args.route, args.destination, args.model_dir)
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
