"""Read complete diagnostic records from an ATLAS acquisition."""
from pathlib import Path


def lidar_failure_line(line):
    prefixes = ("[ATLAS SLAM] stopping after fatal error: ", "[ATLAS SLAM] capture failed: ",
                "[ATLAS CAPTURE] RAW failed: ", "[MID-360] start failed: ", "[MID-360] stream failed: ", "[ATLAS] ")
    for prefix in prefixes:
        if line.startswith(prefix):
            return line[len(prefix):].strip()[:1024]
    return None


def read_failure(log, parse_line):
    try:
        with Path(log).open("rb") as stream:
            stream.seek(0, 2)
            start = max(0, stream.tell() - 65536)
            stream.seek(start)
            lines = stream.read().decode("utf-8", errors="replace").splitlines(keepends=True)
    except OSError:
        return None
    for line in lines[1 if start else 0:]:
        if line.endswith("\n"):
            reason = parse_line(line)
            if reason:
                return reason
    return None


def read_lidar_failure(log):
    return read_failure(log, lidar_failure_line)


def read_gnss_failure(log):
    prefix = "ATLAS GNSS · Error fatal: "
    return read_failure(log, lambda line: line[len(prefix):].strip() if line.startswith(prefix) else None)


def read_slam_failure(report):
    try:
        with Path(report).open(encoding="utf-8", errors="replace") as stream:
            fields = dict(line.split("=", 1) for line in stream.read(65536).splitlines() if "=" in line)
    except OSError:
        return None
    if fields.get("fatal_error") == "1":
        return fields.get("status") or "Error fatal de SLAM"
    return None
