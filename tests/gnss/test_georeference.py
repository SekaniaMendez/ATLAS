import copy
import csv
from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import sys
import tempfile
import subprocess
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"tools/gnss"))
import georeference as geo


def iso_ns(value):
    seconds, nanos = divmod(value,1_000_000_000)
    return datetime.fromtimestamp(seconds,tz=timezone.utc).strftime("%Y-%m-%dT%H:%M:%S")+f".{nanos:09d}Z"


def ecef_geodetic(point):
    # Bowring's independent closed-form inverse for synthetic fixture creation.
    a, b = 6378137., 6356752.314245179
    x,y,z = point; p=math.hypot(x,y)
    theta=math.atan2(z*a,p*b)
    e2=(a*a-b*b)/(a*a); ep2=(a*a-b*b)/(b*b)
    lat=math.atan2(z+ep2*b*math.sin(theta)**3,p-e2*a*math.cos(theta)**3)
    lon=math.atan2(y,x); n=a/math.sqrt(1-e2*math.sin(lat)**2)
    h=p/math.cos(lat)-n
    return math.degrees(lat),math.degrees(lon),h


class GeoreferenceTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name)
        self.sensor_ref=2**60+123456789
        self.utc_ref=geo.utc_ns("2026-10-30T06:00:00Z")
        self.config={"schema_version":1,"rigid_mount_verified":True,"lever_arm_verified":True,
            "lidar_to_gnss_reference_m":[0.22,-0.11,1.1],"lever_arm_uncertainty_m":0.01,
            "gnss_reference_point":"antenna_reference_point","datum_reference_verified":True,
            "datum":"WGS84","height_reference_verified":True,"height_reference":"ellipsoidal",
            "slam_gravity_verified":True,"clock_alignment":{"verified":True,
                "lidar_clock_source":0,
                "lidar_reference_ns":self.sensor_ref,"utc_reference_ns":self.utc_ref,"rate":1.000002,
                "uncertainty_ns":2_000_000,"valid_from_lidar_ns":self.sensor_ref,
                "valid_to_lidar_ns":self.sensor_ref+24_000_000_000}}
        t=np.arange(241)*.1
        self.positions=np.c_[.4*t,2*np.sin(t/4),.15*np.sin(t/3)]
        self.rotations=Rotation.from_euler("zyx",np.c_[.5*np.sin(t/5),.13*np.cos(t/7),.2*np.sin(t/6)])
        self.trajectory=geo.Trajectory(np.array([self.sensor_ref+round(float(v)*1e9) for v in t],dtype=np.uint64),
                                       self.positions,self.rotations.as_quat())
        self.r=geo.yaw_matrix(.65)
        self.origin=np.array([10.,-84.,100.])
        self.ecef=geo.geodetic_to_ecef(*self.origin)
        self.enu_r=geo.ecef_to_enu_rotation(*self.origin[:2])
        first_antenna,_=self.trajectory.sample_antenna(self.sensor_ref+2_000_000_000,np.array(self.config["lidar_to_gnss_reference_m"]))
        self.translation=-self.r@first_antenna
        self.rows=[]
        for i,second in enumerate(range(2,23)):
            stamp=self.sensor_ref+second*1_000_000_000
            antenna,_=self.trajectory.sample_antenna(stamp,np.array(self.config["lidar_to_gnss_reference_m"]))
            enu=self.r@antenna+self.translation
            lat,lon,h=ecef_geodetic(self.ecef+self.enu_r.T@enu)
            utc=self.utc_ref+round(second*1e9*self.config["clock_alignment"]["rate"])
            self.rows.append(dict(utc_timestamp=iso_ns(utc),position_valid=True,time_valid=True,
                epoch_coherent=True,quality_usable=True,fix_type="rtk_fixed",solution_status="SOL_COMPUTED",
                datum="WGS84",correction_age_s=.5,solution_age_s=0,latitude_deg=lat,longitude_deg=lon,
                height_ellipsoid_m=h,sigma_longitude_m=.02,sigma_latitude_m=.02,sigma_height_m=.04))
        self.write_inputs()

    def write_inputs(self):
        self.fixes=self.root/"fixes.csv"
        with self.fixes.open("w",newline="") as stream:
            writer=csv.DictWriter(stream,fieldnames=list(self.rows[0]));writer.writeheader();writer.writerows(self.rows)
        self.trajectory_path=self.root/"trajectory.csv"
        with self.trajectory_path.open("w",newline="") as stream:
            writer=csv.writer(stream);writer.writerow(["timestamp_ns","x_m","y_m","z_m","qx","qy","qz","qw"])
            for stamp,p,q in zip(self.trajectory.timestamps,self.positions,self.trajectory.quaternions):
                writer.writerow([int(stamp),*p,*q])
        self.calibration=self.root/"calibration.json";self.calibration.write_text(json.dumps(self.config))
        (self.root/"slam_session.txt").write_text("fatal_error=0\ntracking_state=2\nscans_accepted=241\nclock_source=0\nimu_mode=gyro prediction and rotational deskew; stationary gravity initialization\n")
        self.cloud=self.root/"cloud.ply"
        self.cloud.write_text("ply\nformat ascii 1.0\nelement vertex 3\nproperty double x\nproperty double y\nproperty double z\nproperty uchar red\nend_header\n1 2 3 99\n4 5 6 128\n-2 0 1 255\n")

    def test_ecef_enu_known_axes_and_integer_timestamp(self):
        np.testing.assert_allclose(geo.geodetic_to_ecef(0,0,0),[6378137,0,0],atol=1e-8)
        np.testing.assert_allclose(geo.geodetic_to_ecef(90,0,0),[0,0,6356752.314245179],atol=1e-7)
        np.testing.assert_allclose(geo.ecef_to_enu_rotation(0,0)@np.array([1,2,3]),[2,3,1],atol=1e-10)
        stamp=self.utc_ref+123456789
        self.assertEqual(geo.utc_ns(iso_ns(stamp)),stamp)
        clock=self.config["clock_alignment"]
        target=self.sensor_ref+1_000_000_000
        self.assertEqual(geo.lidar_time_from_utc(self.utc_ref+1_000_002_000,clock),target)

    def test_rotating_lever_arm_and_rigid_fit_full_export(self):
        result=geo.run(self.fixes,self.trajectory_path,self.cloud,self.calibration,self.root/"output")
        self.assertTrue(result["georeferenced_lidar"],result)
        self.assertFalse(result["internal_drift_corrected"])
        r=np.array(result["fit"]["rotation_enu_from_map_row_major"]).reshape(3,3)
        trans=np.array(result["fit"]["translation_enu_from_map_m"])
        np.testing.assert_allclose(r,self.r,atol=2e-7)
        np.testing.assert_allclose(trans,self.translation,atol=2e-7)
        self.assertEqual(result["fit"]["scale"],1)
        output=(self.root/"output/cloud_enu.ply").read_text().split("end_header\n")[1]
        transformed=np.array([[float(v) for v in line.split()] for line in output.splitlines()])
        np.testing.assert_allclose(transformed[:,:3],np.array([[1,2,3],[4,5,6],[-2,0,1]])@r.T+trans,atol=1e-8)
        np.testing.assert_array_equal(transformed[:,3],[99,128,255])
        with (self.root/"output/control_points.csv").open() as stream: controls=list(csv.DictReader(stream))
        self.assertEqual(controls[0]["source_cloud_sha256"],geo.sha256(self.cloud))
        self.assertEqual(controls[0]["coordinate_frame"],"slam_local")
        self.assertIn("validation",{r["state"] for r in controls})
        self.assertEqual(int(controls[0]["timestamp_ns"]),self.sensor_ref+2_000_000_000)
        with (self.root/"output/control_points_enu.csv").open() as stream: enu_controls=list(csv.DictReader(stream))
        self.assertEqual(enu_controls[0]["source_cloud_sha256"],geo.sha256(self.root/"output/cloud_enu.ply"))

    def test_training_outlier_rejected_without_biasing_validation(self):
        observations,_,_=geo.load_control_observations(self.fixes,self.trajectory,self.config)
        observations[3]["reference_enu_m"][0]+=10
        result=geo.fit_rigid_control_points(observations)
        self.assertTrue(result["accepted"],result)
        self.assertEqual(observations[3]["state"],"rejected")
        self.assertAlmostEqual(result["yaw_rad"],.65,places=7)

    def test_heldout_error_is_not_removed_or_used_to_fit(self):
        observations,_,_=geo.load_control_observations(self.fixes,self.trajectory,self.config)
        baseline=geo.fit_rigid_control_points(copy.deepcopy(observations))
        observations[2]["reference_enu_m"][0]+=1
        result=geo.fit_rigid_control_points(observations)
        self.assertFalse(result["accepted"])
        self.assertEqual(observations[2]["state"],"validation")
        np.testing.assert_allclose(result["translation_enu_from_map_m"],baseline["translation_enu_from_map_m"],atol=1e-10)

    def test_wrong_time_alignment_and_missing_rotating_lever_reject_export(self):
        # Both mistakes could hide in translation on a static/straight path;
        # curved translation and changing attitude make them observable here.
        for mistake in ("clock", "lever"):
            with self.subTest(mistake=mistake):
                config=copy.deepcopy(self.config)
                if mistake == "clock":
                    config["clock_alignment"]["utc_reference_ns"]+=1_200_000_000
                else:
                    config["lidar_to_gnss_reference_m"]=[0,0,0]
                self.calibration.write_text(json.dumps(config))
                output=self.root/mistake
                result=geo.run(self.fixes,self.trajectory_path,self.cloud,self.calibration,output)
                self.assertFalse(result["georeferenced_lidar"])
                self.assertFalse((output/"cloud_enu.ply").exists())
                self.assertFalse((output/"control_points.csv").exists())

    def test_rejects_unverified_mount_time_height_and_boolean_numbers(self):
        modifications=[{"rigid_mount_verified":False},{"lever_arm_verified":False},
            {"height_reference_verified":False},{"datum_reference_verified":False},
            {"slam_gravity_verified":False},{"schema_version":True},
            {"lidar_to_gnss_reference_m":[True,0,0]},{"datum":"LOCAL"}]
        for change in modifications:
            with self.subTest(change=change):
                with self.assertRaises(ValueError):geo.validate_calibration({**self.config,**change})
        bad=copy.deepcopy(self.config);bad["clock_alignment"]["verified"]=False
        with self.assertRaises(ValueError):geo.validate_calibration(bad)
        bad=copy.deepcopy(self.config);bad["clock_alignment"]["uncertainty_ns"]=True
        with self.assertRaises(ValueError):geo.validate_calibration(bad)

    def test_invalid_rows_stale_float_duplicate_and_clock_expiry_not_applied(self):
        self.rows[1]["fix_type"]="rtk_float"
        self.rows[2]["correction_age_s"]=8
        self.rows[3]["quality_usable"]=False
        self.rows.insert(5,copy.deepcopy(self.rows[4]));self.write_inputs()
        obs,rejected,_=geo.load_control_observations(self.fixes,self.trajectory,self.config)
        self.assertEqual(len(rejected),4)
        self.assertEqual(len(obs),18)
        self.config["clock_alignment"]["valid_to_lidar_ns"]=self.sensor_ref+10_000_000_000
        self.write_inputs()
        result=geo.run(self.fixes,self.trajectory_path,self.cloud,self.calibration,self.root/"bad")
        self.assertFalse(result["georeferenced_lidar"])
        self.assertFalse((self.root/"bad/cloud_enu.ply").exists())

    def test_check_calibration_cli_is_read_only_and_rejects_unverified(self):
        command=[sys.executable,str(ROOT/"tools/gnss/georeference.py"),"--check-calibration",str(self.calibration)]
        before=set(self.root.iterdir())
        result=subprocess.run(command,capture_output=True,text=True)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertTrue(json.loads(result.stdout)["valid"])
        self.assertEqual(set(self.root.iterdir()),before)
        self.config["rigid_mount_verified"]=False;self.write_inputs()
        result=subprocess.run(command,capture_output=True,text=True)
        self.assertEqual(result.returncode,2,result.stderr)
        self.assertFalse(json.loads(result.stdout)["valid"])

    def test_actual_slam_clock_and_tracking_are_checked(self):
        (self.root/"slam_session.txt").write_text("fatal_error=0\ntracking_state=2\nscans_accepted=241\nclock_source=1\nimu_mode=stationary gravity initialization\n")
        result=geo.run(self.fixes,self.trajectory_path,self.cloud,self.calibration,self.root/"mismatch")
        self.assertFalse(result["georeferenced_lidar"])
        self.assertIn("clock source",result["error"])

    def test_static_baseline_and_gap_fail(self):
        obs,_,_=geo.load_control_observations(self.fixes,self.trajectory,self.config)
        for row in obs:row["antenna_map_m"]=[0,0,0]
        with self.assertRaisesRegex(ValueError,"baseline"):geo.fit_rigid_control_points(obs)
        t=geo.Trajectory(np.array([1,2_000_000_001],dtype=np.uint64),np.zeros((2,3)),np.tile([0,0,0,1],(2,1)))
        with self.assertRaisesRegex(ValueError,"gap"):t.sample_antenna(1_000_000_001,np.array([0,0,1]))

    def test_recovery_segments_prevent_interpolation_across_short_gap(self):
        with self.trajectory_path.open(newline="") as source:
            rows = list(csv.DictReader(source))
        for i, row in enumerate(rows):
            row["segment_id"] = "0" if i < 10 else "1"
        with self.trajectory_path.open("w", newline="") as target:
            writer = csv.DictWriter(target, fieldnames=list(rows[0]))
            writer.writeheader(); writer.writerows(rows)
        loaded = geo.load_trajectory(self.trajectory_path)
        with self.assertRaisesRegex(ValueError, "recovery gap"):
            loaded.sample_antenna(self.sensor_ref + 950_000_000, np.zeros(3))
        antenna, _ = loaded.sample_antenna(self.sensor_ref + 1_050_000_000, np.zeros(3))
        np.testing.assert_allclose(antenna, (self.positions[10] + self.positions[11]) / 2)
        transformed = self.root / "segmented_enu.csv"
        geo.write_trajectory(transformed, loaded, np.eye(3), np.zeros(3))
        np.testing.assert_array_equal(geo.load_trajectory(transformed).segments, loaded.segments)
        # Legacy trajectories remain readable, but malformed/decreasing segment IDs do not.
        rows[11]["segment_id"] = "0"
        with self.trajectory_path.open("w", newline="") as target:
            writer = csv.DictWriter(target, fieldnames=list(rows[0]))
            writer.writeheader(); writer.writerows(rows)
        with self.assertRaisesRegex(ValueError, "must not decrease"):
            geo.load_trajectory(self.trajectory_path)

    def test_source_protected_and_outputs_new(self):
        before=self.cloud.read_bytes()
        output=self.root/"existing";output.mkdir();(output/"keep").write_text("keep")
        with self.assertRaises(FileExistsError):geo.run(self.fixes,self.trajectory_path,self.cloud,self.calibration,output)
        self.assertEqual(self.cloud.read_bytes(),before)
        self.assertEqual(list(output.iterdir()),[output/"keep"])


if __name__=="__main__":unittest.main()
