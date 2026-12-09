#!/usr/bin/env python3
"""Real preview TCP transport, synthetic points only; no Livox/Z1 or Bonjour."""
import csv
import hashlib
import json
from pathlib import Path
import signal
import socket
import struct
import subprocess
import tempfile
import time

ROOT = Path(__file__).resolve().parents[2]
BINARY = ROOT / "build/mac-release/apps/atlas_geometry_preview"


def exactly(stream, count):
    result = bytearray()
    while len(result) < count:
        block = stream.recv(count - len(result))
        if not block:
            raise RuntimeError("Preview closed before expected control snapshots")
        result.extend(block)
    return result


def main():
    with tempfile.TemporaryDirectory(prefix="atlas-gnss-stream-") as temporary:
        work = Path(temporary)
        cloud = work / "synthetic.ply"
        cloud.write_text("ply\nformat ascii 1.0\nelement vertex 4\nproperty float x\nproperty float y\nproperty float z\nend_header\n1 1 0\n1 2 0\n2 1 0\n2 2 0\n")
        checksum = hashlib.sha256(cloud.read_bytes()).hexdigest()
        controls = work / "controls.csv"
        with controls.open("w", newline="") as output:
            writer = csv.writer(output)
            writer.writerow("id,timestamp_ns,x_m,y_m,z_m,quality,state,sigma_horizontal_m,sigma_vertical_m,residual_m,coordinate_frame,source_cloud_sha256".split(","))
            for i, state in enumerate(("accepted", "validation", "rejected")):
                writer.writerow([f"synthetic-{i}", 800+i, 1+i*.2, 1, 3, "rtk_fixed", state,
                                 .01, .02, .03, "enu_local_m", checksum])
        # A frame/hash mismatch must fail before listening.
        bad = work / "bad.csv"
        bad.write_text(controls.read_text().replace(checksum, "0" * 64))
        failed = subprocess.run([str(BINARY), "--input", str(cloud), "--control-points", str(bad), "--no-bonjour"],
                                text=True, capture_output=True, timeout=5)
        assert failed.returncode != 0 and "SHA-256" in failed.stderr
        with socket.socket() as reserve:
            reserve.bind(("127.0.0.1", 0))
            port = reserve.getsockname()[1]
        with (work / "preview.log").open("w") as log:
            process = subprocess.Popen([str(BINARY), "--input", str(cloud), "--control-points", str(controls),
                "--port", str(port), "--seconds", "12", "--exercise-clears", "--no-bonjour"],
                stdout=log, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 5
                while True:
                    try:
                        client = socket.create_connection(("127.0.0.1", port), timeout=1)
                        break
                    except OSError:
                        if time.monotonic() >= deadline or process.poll() is not None:
                            raise RuntimeError((work / "preview.log").read_text())
                        time.sleep(.05)
                seen_full = seen_clear = seen_reappearance = seen_hello = False
                packets = 0
                with client:
                    client.settimeout(3)
                    deadline = time.monotonic() + 11
                    while time.monotonic() < deadline and not seen_reappearance:
                        header = exactly(client, 32)
                        magic, version, kind, size, sequence, stamp, count, flags = struct.unpack("<IHHIIQII", header)
                        assert magic == 0x534C5441 and version == 1 and size <= 1_048_576
                        payload = exactly(client, size)
                        if kind == 1:
                            assert payload == struct.pack("<HBB", 1, 2, 0)
                            seen_hello = True
                        if kind != 2 or flags != 3:
                            continue
                        packets += 1
                        prefix = struct.unpack_from("<HHIII", payload)
                        assert prefix == (1, 1, 2, count, 0) and len(payload) == 16 + count * 40
                        if count:
                            assert count == 3
                            for i in range(count):
                                point = struct.unpack_from("<IIQffffff", payload, 16 + i*40)
                                assert point[0:3] == (i+1, (1,2,4)[i] | 8, 800+i)
                                assert abs(point[3] - (1+i*.2)) < 1e-6 and point[5] == 3
                            if seen_clear:
                                seen_reappearance = True
                            seen_full = True
                        elif seen_full:
                            seen_clear = True
                assert seen_hello and seen_full and seen_clear and seen_reappearance
                assert hashlib.sha256(cloud.read_bytes()).hexdigest() == checksum
                print(json.dumps({"passed": True, "packets": packets, "full_clear_reappearance": True,
                                  "source_unmodified": True, "hardware_used": False, "bonjour": False}))
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                process.wait(timeout=5)


if __name__ == "__main__":
    main()
