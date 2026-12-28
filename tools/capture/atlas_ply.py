"""Scalar ASCII point streams emitted by ATLAS, in the sensor or SLAM frame."""
from itertools import islice


FIELDS = ("x", "y", "z", "reflectivity", "red", "green", "blue", "has_color")


def read_header(stream, *, sensor=False):
    """Accept only the scalar vertex layouts written by ATLAS."""
    if stream.readline(1024).strip() != "ply" or stream.readline(1024).strip() != "format ascii 1.0":
        raise ValueError("Se requiere una nube PLY ASCII de ATLAS.")
    count = None
    names = []
    for _ in range(256):
        fields = stream.readline(1024).split()
        if fields == ["end_header"]:
            break
        if fields[:1] == ["comment"]:
            continue
        if len(fields) == 3 and fields[:2] == ["element", "vertex"] and count is None:
            count = int(fields[2])
        elif len(fields) == 3 and fields[0] == "property" and count is not None:
            types = ("float", "double") if len(names) < 3 else ("uchar", "uint8")
            if fields[1] not in types:
                raise ValueError(f"Tipo de propiedad PLY inesperado: {fields[1]}.")
            names.append(fields[2])
        else:
            raise ValueError("Cabecera PLY inválida o incompleta.")
    else:
        raise ValueError("Cabecera PLY demasiado larga.")
    layouts = (FIELDS[:3], FIELDS[:4] + ("tag",)) if sensor else (FIELDS[:3], FIELDS[:4], FIELDS)
    if count is None or count <= 0 or tuple(names) not in layouts:
        raise ValueError("Se requieren vértices XYZ y atributos de captura válidos en el PLY.")
    return count, len(names)


def read_points(stream, size, columns):
    import numpy as np

    data = np.loadtxt(islice(stream, size), comments=None, ndmin=2)
    if data.shape != (size, columns) or not np.isfinite(data).all():
        raise ValueError("PLY incompleto o con coordenadas o atributos inválidos.")
    attributes = data[:, 3:]
    if ((attributes < 0).any() or (attributes > 255).any()
            or not np.equal(attributes, np.floor(attributes)).all()):
        raise ValueError("Los atributos del punto deben ser enteros de 0 a 255.")
    if columns == len(FIELDS) and (data[:, 7] > 1).any():
        raise ValueError("has_color debe ser 0 o 1.")
    return data
