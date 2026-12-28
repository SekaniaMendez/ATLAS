"""Optional Open3D adapter for Hephaestus. No GUI or capture dependencies."""

import numpy as np

if __package__:
    from .copc_export import query_copc
else:
    from copc_export import query_copc


def to_open3d(points):
    """Convert a laspy point record, including the mask for unobserved RGB."""
    import open3d as o3d

    tensor = o3d.core.Tensor.from_numpy
    xyz = np.column_stack((points.x, points.y, points.z))
    cloud = o3d.t.geometry.PointCloud(tensor(xyz))
    rgb = np.column_stack((points.red, points.green, points.blue))
    cloud.point.colors = tensor(rgb.astype(np.float32) / 65535)
    for field in ("intensity", "has_color", "color_source"):
        cloud.point[field] = tensor(np.asarray(points[field]).copy().reshape(-1, 1))
    return cloud


def load_region(path, bounds, *, resolution=None, normal_radius=None, max_nn=30):
    """Load an inclusive COPC box in metres. Fit normals before removing the halo."""
    box = np.asarray(bounds, dtype=float)
    if box.shape != (6,) or not np.isfinite(box).all() or np.any(box[:3] > box[3:]):
        raise ValueError("Se requieren tres mínimos y tres máximos finitos.")
    if normal_radius is None:
        return to_open3d(query_copc(path, bounds=box, resolution=resolution))
    if not np.isfinite(normal_radius) or normal_radius <= 0 or max_nn < 3:
        raise ValueError("Las normales requieren radio positivo y al menos tres vecinos.")

    import open3d as o3d

    padded = np.r_[box[:3] - normal_radius, box[3:] + normal_radius]
    points = query_copc(path, bounds=padded, resolution=resolution)
    cloud = to_open3d(points)
    if not len(points):
        return cloud
    cloud.estimate_normals(max_nn=max_nn, radius=normal_radius)
    xyz = cloud.point.positions.numpy()
    keep = ((xyz >= np.nextafter(box[:3], -np.inf)) &
            (xyz <= np.nextafter(box[3:], np.inf))).all(axis=1)
    return cloud.select_by_mask(o3d.core.Tensor.from_numpy(keep))
