"""Segundo LAZ de una captura con JPEG originales. No modifica las mediciones."""
import argparse
import json
import os
from pathlib import Path
import sys
import tempfile


def validate_camera(session, report):
    camera = session / "camera"
    mac = json.loads((camera / "session.json").read_text())
    complete = json.loads((camera / "complete.json").read_text())
    if not report.get("session_id") or mac.get("mac_session_id") != report["session_id"]:
        raise ValueError("El registro del teléfono pertenece a otra sesión.")
    if report["camera"]["state"] != "copied" or not complete.get("complete") or complete["keyframes"] < 2:
        raise ValueError("Se requieren al menos dos JPEG originales y una copia completa.")
    return camera


def validate_cloud(session, source):
    """También admite LAZ antiguos o clasificados que conserven XYZ e intensidad."""
    import laspy
    import numpy as np
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "capture"))
    from atlas_ply import read_header, read_points

    with (session / "lidar/mediciones.ply").open(encoding="ascii") as stream, laspy.open(source) as las:
        count, columns = read_header(stream)
        if columns < 4 or count != las.header.point_count:
            raise ValueError("La nube no corresponde al PLY de la sesión.")
        for chunk in las.chunk_iterator(65536):
            data = read_points(stream, len(chunk), columns)
            if (not np.array_equal(chunk.intensity, data[:, 3]) or
                    not np.allclose(np.column_stack([chunk.x, chunk.y, chunk.z]), data[:, :3],
                                    rtol=0., atol=.0005001)):
                raise ValueError("La nube no conserva XYZ, reflectividad u orden de la sesión.")
        if stream.readline(1):
            raise ValueError("El PLY tiene filas adicionales.")


def process(session, report, source, output, *, registry=None, progress=print, **options):
    from multiview import colorize

    camera = validate_camera(session, report)
    if os.path.lexists(output):
        raise FileExistsError(f"El destino ya existe: {output}")
    with tempfile.TemporaryDirectory(prefix="atlas-rgb-") as folder:
        alignment = {"method": "external", "registry": str(registry)}
        if registry is None:
            from multiview_registry import make_registry
            progress("RGB multivista · registrando las fotos en la trayectoria LiDAR")
            registry = Path(folder) / "registro-camaras.npz"
            alignment = make_registry(session, report, registry)
        result = colorize(source, output, camera, registry, session_id=session.name, progress=progress, **options)
    return dict(result, alignment=alignment, published_path=str(output))


def finish_multiview(session, status, source, announce, *, temporal=False):
    """Un problema del derivado deja disponible la entrega verificada."""
    from session_manifest import keep_session_cloud
    suffix = "-multivista-temporal.laz" if temporal else "-multivista.laz"
    target = source.with_name(source.stem + suffix)
    try:
        if not status.get("laz_export"):
            raise ValueError("No se publicó el LAZ original.")
        result = process(session, status, source, target, progress=announce, temporal=temporal)
    except Exception as error:
        # El suplemento no debe impedir el cierre del manifiesto del capturador.
        status["rgb_multiview"] = {"state": "failed", "error": str(error)}
        if temporal:
            status["rgb_multiview"]["mode"] = "temporal"
        status["warnings"].append("Sin LAZ multivista. " + str(error))
        announce(status["warnings"][-1])
        return
    result["state"] = "saved"
    status["rgb_multiview"] = result
    announce(f"LAZ multivista · {target} · {result['recovered']} puntos recuperados, {result['missing']} sin RGB.")
    try:
        local = session / ("mediciones"+suffix)
        keep_session_cloud(target, local)
        result["path"] = local.name
    except OSError as error:
        status["warnings"].append(f"Multivista disponible en {target}, sin copia en la sesión. {error}")
        announce(status["warnings"][-1])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--cloud", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--registry", type=Path, help="Registro NPZ externo de esta captura.")
    parser.add_argument("--measurements", type=Path, help="NPZ adicional para el comparador.")
    parser.add_argument("--work", type=Path, help="Directorio para archivos temporales.")
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--rgb-temporal", action="store_true",
                        help="Filtrar cambios entre pasadas antes de fusionar el color.")
    parser.add_argument("--vehicle-masks", type=Path,
                        help="NPZ de máscaras por JPEG para vehículos con instance_id y clase 72.")
    args = parser.parse_args(argv)
    if args.vehicle_masks is not None and not args.rgb_temporal:
        parser.error("--vehicle-masks requiere --rgb-temporal.")
    session = args.session.resolve()
    report = json.loads((session / "session.json").read_text())
    if report.get("state") not in ("recorded", "partial"):
        parser.error("Se requiere una sesión cerrada.")
    if report["state"] == "partial":
        print("Sesión parcial. Solo se procesa el tramo disponible.", file=sys.stderr)
    validate_cloud(session, args.cloud)
    result = process(session, report, args.cloud, args.output, registry=args.registry, work=args.work,
                     workers=args.workers, measurements=args.measurements,
                     temporal=args.rgb_temporal, masks=args.vehicle_masks,
                     progress=lambda text: print(text, file=sys.stderr, flush=True))
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
