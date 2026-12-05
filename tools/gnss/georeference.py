#!/usr/bin/env python3
"""Measured GNSS control points -> rigid, gravity-preserving SLAM georeference.

No reception-time pairing, inferred lever arm, non-rigid correction, or default
verification. A rejected fit never exports a purported georeferenced cloud.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import itertools
import json
import math
from pathlib import Path
import re

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp

WGS84_A = 6378137.0
WGS84_F = 1 / 298.257223563
CONTROL_FIELDS = ["id", "timestamp_ns", "x_m", "y_m", "z_m", "quality", "state",
                  "sigma_horizontal_m", "sigma_vertical_m", "residual_m",
                  "coordinate_frame", "source_cloud_sha256"]


def finite(value, name):
    if isinstance(value, bool):
        raise ValueError(f"{name}: expected finite number")
    try:
        number = float(value)
    except (ValueError, TypeError) as error:
        raise ValueError(f"{name}: expected finite number") from error
    if not math.isfinite(number):
        raise ValueError(f"{name}: non-finite value")
    return number


def uint(value, name):
    if type(value) is not int or not 0 <= value < 2**64:
        raise ValueError(f"{name}: expected uint64")
    return value


def validate_calibration(value):
    if not isinstance(value, dict) or type(value.get("schema_version")) is not int or value.get("schema_version") != 1:
        raise ValueError("GNSS calibration schema_version must be 1")
    for field in ("rigid_mount_verified", "lever_arm_verified", "datum_reference_verified",
                  "height_reference_verified", "slam_gravity_verified"):
        if value.get(field) is not True:
            raise ValueError(f"Calibration pending: {field}")
    if value.get("gnss_reference_point") != "antenna_reference_point":
        raise ValueError("The GNSS output must refer to the measured antenna reference point")
    if value.get("datum") != "WGS84" or value.get("height_reference") != "ellipsoidal":
        raise ValueError("Only verified WGS84 datum and ellipsoidal heights are supported")
    raw_lever = value.get("lidar_to_gnss_reference_m")
    if not isinstance(raw_lever,list) or len(raw_lever) != 3 or any(isinstance(v,bool) for v in raw_lever):
        raise ValueError("Measured LiDAR-to-antenna lever arm must contain 3 finite metres")
    lever = np.asarray(raw_lever, dtype=float)
    if lever.shape != (3,) or not np.isfinite(lever).all() or np.linalg.norm(lever) > 10:
        raise ValueError("Measured LiDAR-to-antenna lever arm must contain 3 finite metres")
    lever_sigma = finite(value.get("lever_arm_uncertainty_m"), "lever_arm_uncertainty_m")
    if not 0 <= lever_sigma <= 0.1:
        raise ValueError("Lever-arm uncertainty must be in [0,0.1] m")
    clock = value.get("clock_alignment")
    if not isinstance(clock, dict) or clock.get("verified") is not True:
        raise ValueError("Calibration pending: clock_alignment.verified")
    for field in ("lidar_reference_ns", "utc_reference_ns", "uncertainty_ns",
                  "valid_from_lidar_ns", "valid_to_lidar_ns"):
        uint(clock.get(field), field)
    if type(clock.get("lidar_clock_source")) is not int or clock["lidar_clock_source"] not in (0,1,2):
        raise ValueError("Declare the measured LiDAR clock source (0 unsynchronized, 1 PTP, 2 GPS)")
    if clock["uncertainty_ns"] > 50_000_000:
        raise ValueError("Clock uncertainty exceeds the 50 ms georeferencing limit")
    rate = finite(clock.get("rate"), "clock rate")
    if abs(rate - 1) > 0.0001:
        raise ValueError("Clock rate must be measured within 100 ppm of nominal")
    if not clock["valid_from_lidar_ns"] <= clock["lidar_reference_ns"] <= clock["valid_to_lidar_ns"]:
        raise ValueError("Clock reference must lie inside its measured validity interval")
    if clock["valid_from_lidar_ns"] >= clock["valid_to_lidar_ns"]:
        raise ValueError("Clock validity interval is empty")
    return value


def utc_ns(text):
    """Parse UTC without converting its large integer epoch through float."""
    match = re.fullmatch(r"(\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d)(?:\.(\d{1,9}))?(?:Z|\+00:00)", text)
    if not match:
        raise ValueError("Expected explicit UTC ISO timestamp")
    date = datetime.strptime(match[1], "%Y-%m-%dT%H:%M:%S").replace(tzinfo=timezone.utc)
    delta = date - datetime(1970, 1, 1, tzinfo=timezone.utc)
    return (delta.days * 86400 + delta.seconds) * 1_000_000_000 + int((match[2] or "").ljust(9, "0"))


def lidar_time_from_utc(stamp, clock):
    result = clock["lidar_reference_ns"] + round((stamp - clock["utc_reference_ns"]) / clock["rate"])
    if not clock["valid_from_lidar_ns"] <= result <= clock["valid_to_lidar_ns"]:
        raise ValueError("GNSS epoch is outside measured clock validity")
    return result


def geodetic_to_ecef(latitude, longitude, height):
    lat, lon = np.deg2rad([latitude, longitude])
    e2 = WGS84_F * (2 - WGS84_F)
    n = WGS84_A / math.sqrt(1 - e2 * math.sin(lat)**2)
    return np.array([(n + height) * math.cos(lat) * math.cos(lon),
                     (n + height) * math.cos(lat) * math.sin(lon),
                     (n * (1 - e2) + height) * math.sin(lat)])


def ecef_to_enu_rotation(latitude, longitude):
    lat, lon = np.deg2rad([latitude, longitude])
    return np.array([[-math.sin(lon), math.cos(lon), 0],
                     [-math.sin(lat)*math.cos(lon), -math.sin(lat)*math.sin(lon), math.cos(lat)],
                     [math.cos(lat)*math.cos(lon), math.cos(lat)*math.sin(lon), math.sin(lat)]])


@dataclass
class Trajectory:
    timestamps: np.ndarray
    positions: np.ndarray
    quaternions: np.ndarray  # xyzw; world-from-LiDAR
    segments: np.ndarray | None = None  # Explicit tracking gaps, even shorter than 0.5 s.

    def sample_antenna(self, stamp, lever):
        if stamp < int(self.timestamps[0]) or stamp > int(self.timestamps[-1]):
            raise ValueError("GNSS epoch is outside the SLAM trajectory")
        i = min(max(int(np.searchsorted(self.timestamps, stamp, side="right")) - 1, 0), len(self.timestamps)-2)
        t0, t1 = int(self.timestamps[i]), int(self.timestamps[i+1])
        if self.segments is not None and self.segments[i] != self.segments[i+1]:
            raise ValueError("SLAM interpolation crosses a tracking recovery gap")
        gap = (t1-t0)*1e-9
        if not 0 < gap <= 0.5:
            raise ValueError("SLAM interpolation gap exceeds 0.5 s")
        fraction = (stamp-t0)/(t1-t0)
        rotations = Rotation.from_quat(self.quaternions[i:i+2])
        rotation = Slerp([0, 1], rotations)([fraction])[0]
        position = (1-fraction)*self.positions[i] + fraction*self.positions[i+1]
        antenna = position + rotation.apply(lever)
        endpoints = self.positions[i:i+2] + rotations.apply(lever)
        velocity = (endpoints[1]-endpoints[0])/gap
        return antenna, velocity


def load_trajectory(path):
    stamps, positions, quaternions, segments = [], [], [], []
    with Path(path).open(newline="") as source:
        for row in csv.DictReader(source):
            if not re.fullmatch(r"\d+", row["timestamp_ns"]):
                raise ValueError("Invalid trajectory timestamp")
            stamp = uint(int(row["timestamp_ns"]), "trajectory timestamp")
            if stamps and stamp <= stamps[-1]:
                raise ValueError("SLAM timestamps must increase strictly; do not mix clock epochs")
            position = [finite(row[k], k) for k in ("x_m", "y_m", "z_m")]
            quaternion = [finite(row[k], k) for k in ("qx", "qy", "qz", "qw")]
            if abs(np.linalg.norm(quaternion)-1) > 0.001:
                raise ValueError("Trajectory contains non-unit orientation")
            segment = row.get("segment_id", "0")
            if not re.fullmatch(r"\d+", segment):
                raise ValueError("Invalid trajectory segment")
            segment = uint(int(segment), "trajectory segment")
            if segments and segment < segments[-1]:
                raise ValueError("SLAM trajectory segments must not decrease")
            segments.append(segment)
            stamps.append(stamp); positions.append(position); quaternions.append(quaternion)
    if len(stamps) < 2:
        raise ValueError("At least two SLAM poses are required")
    return Trajectory(np.asarray(stamps, dtype=np.uint64), np.asarray(positions), np.asarray(quaternions),
                      np.asarray(segments, dtype=np.uint64))


def validate_slam_report(path, calibration):
    report = {}
    for line in Path(path).read_text().splitlines():
        if "=" in line:
            key,value=line.split("=",1);report[key]=value
    if (report.get("fatal_error") != "0" or report.get("tracking_state") != "2"
            or int(report.get("scans_accepted","0")) <= 0):
        raise ValueError("SLAM capture did not finish with valid tracking; review it before georeferencing")
    if "stationary gravity initialization" not in report.get("imu_mode",""):
        raise ValueError("SLAM report does not confirm a gravity-aligned map")
    if int(report.get("clock_source","-1")) != calibration["clock_alignment"]["lidar_clock_source"]:
        raise ValueError("SLAM clock source does not match the measured GNSS alignment")
    return report


def true_csv(value):
    return value in (True, "True", "true", "1")


def load_control_observations(path, trajectory, calibration):
    """Keep rejected rows as evidence, never pair by HTTP reception time."""
    clock = calibration["clock_alignment"]
    lever = np.asarray(calibration["lidar_to_gnss_reference_m"])
    observations, rejected, previous = [], [], None
    origin, origin_ecef, enu_r = None, None, None
    with Path(path).open(newline="") as source:
        for index, row in enumerate(csv.DictReader(source)):
            if index >= 10000:
                raise ValueError("At most 10,000 GNSS control epochs are supported per fit")
            label = f"gnss-{index+1:06d}"
            try:
                if not all(true_csv(row.get(k)) for k in ("position_valid", "time_valid", "epoch_coherent", "quality_usable")):
                    raise ValueError("GNSS telemetry did not pass position/time/epoch/quality checks")
                if row.get("fix_type") != "rtk_fixed" or row.get("solution_status") != "SOL_COMPUTED":
                    raise ValueError("Only computed RTK FIX observations are accepted")
                if row.get("datum") != "WGS84":
                    raise ValueError("Observation datum is not WGS84")
                utc = utc_ns(row["utc_timestamp"])
                if previous is not None and utc <= previous:
                    raise ValueError("Duplicate or out-of-order GNSS epoch")
                previous = utc
                correction_age = finite(row["correction_age_s"], "correction age")
                solution_age = finite(row["solution_age_s"], "solution age")
                if not 0 <= correction_age <= 5 or not 0 <= solution_age <= 2:
                    raise ValueError("Stale corrections or propagated/old solution")
                lat, lon, height = [finite(row[k], k) for k in ("latitude_deg", "longitude_deg", "height_ellipsoid_m")]
                if not -90 <= lat <= 90 or not -180 <= lon <= 180 or not -1000 <= height <= 10000:
                    raise ValueError("GNSS coordinates outside supported bounds")
                sigma = np.array([finite(row[k], k) for k in ("sigma_longitude_m", "sigma_latitude_m", "sigma_height_m")])
                if np.any(sigma < 0) or np.any(sigma[:2] > 0.15) or sigma[2] > 0.3:
                    raise ValueError("GNSS reported uncertainty too large")
                stamp = lidar_time_from_utc(utc, clock)
                antenna, velocity = trajectory.sample_antenna(stamp, lever)
                timing_sigma = np.linalg.norm(velocity)*clock["uncertainty_ns"]*1e-9
                effective = np.sqrt(np.maximum(sigma, 0.01)**2 + timing_sigma**2 + calibration["lever_arm_uncertainty_m"]**2)
                if origin is None:
                    origin = dict(latitude_deg=lat, longitude_deg=lon, ellipsoidal_height_m=height, datum="WGS84")
                    origin_ecef = geodetic_to_ecef(lat, lon, height)
                    enu_r = ecef_to_enu_rotation(lat, lon)
                enu = enu_r @ (geodetic_to_ecef(lat, lon, height)-origin_ecef)
                if np.linalg.norm(enu[:2]) > 2000:
                    raise ValueError("Local ENU extent exceeds 2 km; split the survey")
                observations.append(dict(id=label, timestamp_ns=stamp, utc_timestamp=row["utc_timestamp"],
                    latitude_deg=lat, longitude_deg=lon, height_ellipsoid_m=height,
                    quality="rtk_fixed", antenna_map_m=antenna.tolist(), reference_enu_m=enu.tolist(),
                    receiver_sigma_enu_m=sigma.tolist(), effective_sigma_enu_m=effective.tolist(),
                    timing_position_uncertainty_m=timing_sigma, correction_age_s=correction_age,
                    solution_age_s=solution_age, role="gnss_reference", source_row=index+2,
                    source_file=str(Path(path).resolve()), reference_point="antenna_reference_point"))
            except (ValueError, KeyError, TypeError) as error:
                rejected.append(dict(id=label, utc_timestamp=row.get("utc_timestamp"), reason=str(error)))
    return observations, rejected, origin


def yaw_matrix(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def baseline(points):
    if len(points) < 2:
        return 0.0
    return float(np.linalg.norm(np.ptp(points[:, :2], axis=0)))


def fit_rigid_control_points(observations):
    """RANSAC/refinement train only; every third epoch is untouched validation."""
    if len(observations) < 6:
        raise ValueError("Need at least 6 valid epochs (≥3 fit + ≥2 held-out), across a moving trajectory")
    source = np.asarray([v["antenna_map_m"] for v in observations])
    target = np.asarray([v["reference_enu_m"] for v in observations])
    sigma = np.asarray([v["effective_sigma_enu_m"] for v in observations])
    validation = np.arange(len(source)) % 3 == 2
    train = ~validation
    if baseline(source[train]) < 2 or baseline(target[train]) < 2:
        raise ValueError("Insufficient horizontal baseline: need at least 2 m to observe heading")
    if baseline(source[validation]) < 0.5:
        raise ValueError("Held-out positions do not cover at least 0.5 m")
    # Validation at the exact same stationary position is not independent spatial evidence.
    if any(np.linalg.norm(source[train, :2]-p[:2], axis=1).min() < 0.05 for p in source[validation]):
        raise ValueError("Held-out positions duplicate training locations; collect distinct positions")
    train_indices = np.flatnonzero(train)
    if len(train_indices)*(len(train_indices)-1)//2 <= 512:
        candidates = list(itertools.combinations(train_indices, 2))
    else:
        rng = np.random.default_rng(17)
        pairs = set()
        while len(pairs) < 512:
            pairs.add(tuple(sorted(rng.choice(train_indices,2,replace=False).tolist())))
        candidates = sorted(pairs)
    best = None
    for i, j in candidates:
        a, b = source[j]-source[i], target[j]-target[i]
        if min(np.linalg.norm(a[:2]), np.linalg.norm(b[:2])) < 0.75:
            continue
        yaw = math.atan2(b[1], b[0])-math.atan2(a[1], a[0])
        r = yaw_matrix(yaw)
        translation = ((target[[i,j]]-source[[i,j]]@r.T)/sigma[[i,j]]**2).sum(axis=0)/(1/sigma[[i,j]]**2).sum(axis=0)
        residual = np.linalg.norm((source@r.T+translation-target)/sigma, axis=1)
        mask = train & (residual <= 3.5)
        score = (int(mask.sum()), -float(np.median(residual[mask])) if mask.any() else -math.inf)
        if best is None or score > best[0]:
            best = score, np.r_[yaw, translation], mask
    if best is None or best[2].sum() < 3:
        raise ValueError("No consistent GNSS/SLAM consensus")
    _, parameters, mask = best
    for _ in range(4):
        def residual(p):
            return ((source[mask]@yaw_matrix(p[0]).T+p[1:]-target[mask])/sigma[mask]).ravel()
        parameters = least_squares(residual, parameters, method="lm").x
        r, translation = yaw_matrix(parameters[0]), parameters[1:]
        residual_m = source@r.T+translation-target
        normalized = np.linalg.norm(residual_m/sigma, axis=1)
        updated = train & (normalized <= 3.5)
        if updated.sum() < 3 or np.array_equal(updated, mask):
            break
        mask = updated
    parameters = least_squares(lambda p: ((source[mask]@yaw_matrix(p[0]).T+p[1:]-target[mask])/sigma[mask]).ravel(),
                               parameters,method="lm").x
    r, translation = yaw_matrix(parameters[0]), parameters[1:]
    residual_m = source@r.T+translation-target
    distance = np.linalg.norm(residual_m, axis=1)
    normalized = np.linalg.norm(residual_m/sigma, axis=1)
    reasons = []
    if mask.sum() < max(3, math.ceil(train.sum()*0.7)) or baseline(source[mask]) < 2:
        reasons.append("insufficient_consensus_or_baseline")
    if np.max(distance[validation]) > 0.35 or np.percentile(distance[validation],95) > 0.25:
        reasons.append("held_out_metric_residual_exceeds_limit")
    if np.max(normalized[validation]) > 4.5:
        reasons.append("held_out_residual_exceeds_reported_uncertainty")
    # Heading observability: horizontal spread and receiver weights determine
    # a linearized yaw sigma. This is conditional, not a field accuracy certificate.
    weights = 1/np.mean(sigma[mask,:2]**2, axis=1)
    centroid = np.average(source[mask,:2], axis=0, weights=weights)
    yaw_information = float((weights*np.sum((source[mask,:2]-centroid)**2,axis=1)).sum())
    yaw_sigma = 1/math.sqrt(yaw_information) if yaw_information > 0 else math.inf
    if yaw_sigma > math.radians(2):
        reasons.append("heading_uncertainty_exceeds_two_degrees")
    for i, observation in enumerate(observations):
        observation.update(split="validation" if validation[i] else "train",
                           state="validation" if validation[i] else "accepted" if mask[i] else "rejected",
                           residual_m=float(distance[i]), normalized_residual=float(normalized[i]),
                           residual_vector_enu_m=residual_m[i].tolist(),
                           reference_map_m=(r.T@(target[i]-translation)).tolist(),
                           predicted_antenna_enu_m=(r@source[i]+translation).tolist())
    return dict(accepted=not reasons, reasons=reasons, rotation_enu_from_map_row_major=r.ravel().tolist(),
                translation_enu_from_map_m=translation.tolist(), scale=1.0,
                yaw_rad=math.atan2(r[1,0],r[0,0]), conditional_yaw_sigma_deg=math.degrees(yaw_sigma),
                training_epochs=int(train.sum()), training_inliers=int(mask.sum()),
                validation_epochs=int(validation.sum()), training_baseline_m=baseline(source[mask]),
                validation_max_residual_m=float(np.max(distance[validation])),
                validation_p95_residual_m=float(np.percentile(distance[validation],95)))


def sha256(path):
    value = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b""):
            value.update(chunk)
    return value.hexdigest()


def transform_ply(source, destination, rotation, translation):
    """Stream ASCII point PLY; preserve non-coordinate measurements and colors."""
    temporary = Path(str(destination)+".partial")
    with Path(source).open() as incoming, temporary.open("x") as outgoing:
        if incoming.readline().strip() != "ply":
            raise ValueError("Cloud must be an ASCII PLY point cloud")
        header, properties, count, current, ascii_format = [], [], None, None, False
        for _ in range(256):
            line = incoming.readline()
            if not line:
                raise ValueError("Truncated PLY header")
            fields = line.strip().split()
            if fields[:1] == ["format"]:
                ascii_format = fields[1:] == ["ascii", "1.0"]
            elif fields[:1] == ["element"]:
                current = fields[1]
                if current == "vertex": count = int(fields[2])
                elif int(fields[2]): raise ValueError("PLY must contain only measured points")
            elif fields[:1] == ["property"] and current == "vertex":
                if len(fields) != 3 or fields[1] == "list": raise ValueError("Unsupported PLY property")
                properties.append(fields[2])
            if fields == ["end_header"]: break
            header.append(line)
        else: raise ValueError("PLY header too long")
        if not ascii_format or count is None or count < 1 or not all(k in properties for k in "xyz"):
            raise ValueError("PLY requires ASCII measured vertices and x/y/z")
        outgoing.write("ply\ncomment ATLAS WGS84 local ENU; see georeference.json for origin\n")
        outgoing.writelines(header); outgoing.write("end_header\n")
        axes = [properties.index(k) for k in "xyz"]
        for _ in range(count):
            values = incoming.readline().split()
            if len(values) != len(properties): raise ValueError("Truncated or malformed PLY vertex")
            point = np.array([finite(values[k], "PLY coordinate") for k in axes])
            transformed = rotation@point+translation
            if not np.isfinite(transformed).all():
                raise ValueError("Transformed PLY coordinate overflow")
            for k, value in zip(axes, transformed): values[k] = f"{value:.9f}"
            outgoing.write(" ".join(values)+"\n")
        if incoming.read().strip(): raise ValueError("PLY has excess data")
    temporary.replace(destination)


def write_trajectory(destination, trajectory, rotation, translation):
    positions = trajectory.positions@rotation.T+translation
    quaternions = (Rotation.from_matrix(rotation)*Rotation.from_quat(trajectory.quaternions)).as_quat()
    with Path(destination).open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["timestamp_ns","x_m","y_m","z_m","qx","qy","qz","qw","segment_id"])
        segments = trajectory.segments if trajectory.segments is not None else np.zeros(len(positions), dtype=np.uint64)
        for stamp, position, q, segment in zip(trajectory.timestamps, positions, quaternions, segments):
            writer.writerow([int(stamp),*position,*q,int(segment)])


def write_controls(path, observations, frame, cloud_hash):
    with Path(path).open("x",newline="") as stream:
        writer = csv.DictWriter(stream,fieldnames=CONTROL_FIELDS); writer.writeheader()
        for item in observations:
            point = item["reference_map_m"] if frame == "slam_local" else item["reference_enu_m"]
            sigma = item["effective_sigma_enu_m"]
            writer.writerow(dict(id=item["id"],timestamp_ns=item["timestamp_ns"],
                x_m=point[0],y_m=point[1],z_m=point[2],quality=item["quality"],state=item["state"],
                sigma_horizontal_m=math.hypot(sigma[0],sigma[1]),sigma_vertical_m=sigma[2],
                residual_m=item["residual_m"],coordinate_frame=frame,source_cloud_sha256=cloud_hash))


def run(fixes, trajectory_path, cloud, calibration_path, output, slam_report=None):
    output = Path(output)
    output.mkdir(parents=True,exist_ok=False)
    report = dict(schema_version=1,status="rejected",georeferenced_lidar=False,
                  method="robust yaw and translation; metric scale fixed to one",
                  internal_drift_corrected=False, clock_alignment_inferred=False,
                  accuracy_independently_certified=False,
                  height_note="WGS84 ellipsoidal height; not orthometric height or a local surveying datum")
    try:
        calibration = validate_calibration(json.loads(Path(calibration_path).read_text()))
        slam_report = Path(slam_report) if slam_report is not None else Path(trajectory_path).with_name("slam_session.txt")
        validate_slam_report(slam_report,calibration)
        trajectory = load_trajectory(trajectory_path)
        if int(trajectory.timestamps[0]) < calibration["clock_alignment"]["valid_from_lidar_ns"] or int(trajectory.timestamps[-1]) > calibration["clock_alignment"]["valid_to_lidar_ns"]:
            raise ValueError("Entire SLAM trajectory must lie within measured clock validity")
        observations, rejected, origin = load_control_observations(fixes, trajectory, calibration)
        report.update(origin=origin, valid_epochs=len(observations),rejected_input_epochs=rejected,
                      calibration=calibration,
                      calibration_sha256=sha256(calibration_path),source_cloud_sha256=sha256(cloud),
                      source_trajectory_sha256=sha256(trajectory_path),source_fixes_sha256=sha256(fixes),
                      source_slam_report_sha256=sha256(slam_report))
        fit = fit_rigid_control_points(observations)
        report["fit"] = fit
        (output/"control_points.json").write_text(json.dumps(dict(schema_version=1,
            coordinate_frame="slam_local",source_cloud_sha256=report["source_cloud_sha256"],
            source_fixes_sha256=report["source_fixes_sha256"],
            global_fit_accepted=fit["accepted"],origin=origin,points=observations),indent=2,allow_nan=False)+"\n")
        if fit["accepted"]:
            rotation = np.asarray(fit["rotation_enu_from_map_row_major"]).reshape(3,3)
            translation = np.asarray(fit["translation_enu_from_map_m"])
            transform_ply(cloud,output/"cloud_enu.ply",rotation,translation)
            write_trajectory(output/"trajectory_enu.csv",trajectory,rotation,translation)
            write_controls(output/"control_points.csv",observations,"slam_local",report["source_cloud_sha256"])
            write_controls(output/"control_points_enu.csv",observations,"enu_local_m",sha256(output/"cloud_enu.ply"))
            report.update(status="georeferenced",georeferenced_lidar=True,
                          coordinate_frame="enu_local_m",linear_unit="metre",
                          output_cloud="cloud_enu.ply",output_trajectory="trajectory_enu.csv")
    except (ValueError,KeyError,TypeError,OSError) as error:
        report["error"] = str(error)
    (output/"georeference.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-calibration",type=Path,help="Validate calibration file only; no network or writes")
    parser.add_argument("--fixes",type=Path)
    parser.add_argument("--trajectory",type=Path)
    parser.add_argument("--cloud",type=Path)
    parser.add_argument("--calibration",type=Path)
    parser.add_argument("--output",type=Path)
    parser.add_argument("--slam-report",type=Path,help="Defaults to slam_session.txt beside trajectory")
    args=parser.parse_args()
    if args.check_calibration:
        if any(getattr(args,k) is not None for k in ("fixes","trajectory","cloud","calibration","output","slam_report")):
            parser.error("--check-calibration is exclusive with capture/export options")
        try:
            validate_calibration(json.loads(args.check_calibration.read_text()))
            print(json.dumps(dict(valid=True,note="Measured calibration declarations are present; actual capture and residual checks still required")))
            return 0
        except (ValueError,TypeError,KeyError,OSError) as error:
            print(json.dumps(dict(valid=False,error=str(error))))
            return 2
    if not all(getattr(args,k) is not None for k in ("fixes","trajectory","cloud","calibration","output")):
        parser.error("--fixes --trajectory --cloud --calibration --output are required for a fit")
    try:
        report=run(args.fixes,args.trajectory,args.cloud,args.calibration,args.output,args.slam_report)
    except OSError as error:
        parser.error(str(error))
    print(json.dumps(report,indent=2,allow_nan=False))
    return 0 if report["georeferenced_lidar"] else 2


if __name__=="__main__":
    raise SystemExit(main())
