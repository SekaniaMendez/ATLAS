"""Elegir observaciones compatibles antes de contar vistas o fusionar RGB."""
from pathlib import Path
import numpy as np

from .episodes import conflicts
from .timeline import timeline, anchors
from .visibility import regions, GAP, CELL


class Filter:
    def __init__(self, las, camera, poses, masks, session_id):
        xyz = las.xyz
        self.clock = timeline(camera, poses)
        self.stamps = anchors(camera, xyz, np.asarray(las.intensity), self.clock)
        self.labels = np.zeros(len(xyz), np.int32)
        self.exclude = {}
        self.cells = regions(xyz, self.stamps, self.clock)
        reports = []
        if masks is not None:
            from .tracks import detect
            if "instance_id" not in las.point_format.dimension_names:
                raise ValueError("Las máscaras de vehículos requieren instance_id en la nube.")
            self.labels = np.where(las.classification == 72, las.instance_id, 0)
            if not np.any(self.labels > 0):
                raise ValueError("La nube no tiene vehículos de la clase 72 con identificador.")
            self.exclude, reports = detect(xyz, self.labels, camera, poses, Path(masks),
                                           session_id, stamps=self.stamps)
        self.objects = {row["instance_id"]: row for row in reports}
        self.stats = dict(anchors=int(np.isfinite(self.stamps).sum()), tracks=reports,
                          region_candidates=self.cells[-1] if self.cells else [],
                          cell_m=CELL, object_rejected=0, spatial_rejected=0,
                          free_space_candidates=0, affected_points=0)

    def mask(self, rows, start, stop):
        """Una marca de color aislada no prueba un cambio físico en la escena."""
        ids = rows["id"]
        reject = np.zeros(len(rows), bool)
        for key, sequences in self.exclude.items():
            if not np.any(self.labels[start:stop] == key):
                continue
            candidates = np.flatnonzero(self.labels[ids] == key)
            drop = candidates[np.isin(rows["seq"][candidates], sequences)]
            reject[drop] = True
            info = self.objects[key]
            info["excluded_observations"] = info.get("excluded_observations", 0)+len(drop)
        self.stats["object_rejected"] += int(reject.sum())
        if self.cells:
            group, code, low, high, _ = self.cells
            active = code[group[start:stop]]
            candidates = np.flatnonzero((active[ids-start] > 0) & ~reject & (self.labels[ids] == 0))
            if len(candidates):
                # La geometría de los rayos es aproximada. Exigir además dos visitas
                # con colores estables que discrepen entre sí, no sólo un borde o sombra.
                local = rows[candidates]
                times = self.clock.times[self.clock.seq.searchsorted(local["seq"])]
                cell = group[local["id"]]
                vacant = ((((code[cell] & 1) != 0) & (times < low[cell]-GAP)) |
                          (((code[cell] & 2) != 0) & (times > high[cell]+GAP)))
                self.stats["free_space_candidates"] += int(vacant.sum())
                if vacant.any():
                    vacant &= conflicts(local, start, self.stamps[start:stop], times)
                    reject[candidates[vacant]] = True
                    self.stats["spatial_rejected"] += int(vacant.sum())
        self.stats["affected_points"] += len(np.unique(ids[reject]))
        return ~reject
