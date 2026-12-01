"""Small software-only public-packet -> normal server -> loopback UDP screen.

No hardware endpoints, truth/reference files or qualification campaigns.
"""
import json
import math
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"hexapod-server/tools"))
from generate_practical_probabilistic_trial import make_trial


class ReplayLaunch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.directory = Path(cls.temp.name)
        cls.inputs = make_trial("changing_velocity", "nominal", 2026110307, delivery="ordered")[0]
        cls.path = cls.directory/"inputs.json"
        cls.path.write_text(json.dumps(cls.inputs, allow_nan=False))
        cls.config = cls.directory/"config.toml"
        cls.config.write_text((ROOT/"hexapod-server/config.sim.txt").read_text())

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_source_preserves_every_packet_and_explicitly_fences_loss(self):
        result = subprocess.run([str(self.source_test), str(self.path)], text=True, capture_output=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_malformed_public_inputs_rejected(self):
        variants = []
        for key, value in (("frame", "world_xy"), ("epoch", 2), ("queries_us", []), ("truth", {})):
            j = dict(self.inputs);j[key] = value;variants.append(json.dumps(j))
        j = json.loads(self.path.read_text());j["events"][0]["delivered_us"] = 0;variants.append(json.dumps(j))
        j = json.loads(self.path.read_text());j["events"].append(j["events"][0]);variants.append(json.dumps(j))
        j = json.loads(self.path.read_text());j["context_noise_model"]["white_covariance"][0][0] = -1;variants.append(json.dumps(j))
        variants.append(self.path.read_text().replace('"epoch": 1', '"epoch": 1, "epoch": 1', 1))
        for index, text in enumerate(variants):
            path=self.directory/f"bad-{index}.json";path.write_text(text)
            result=subprocess.run([str(self.source_test),str(path)],capture_output=True,text=True,timeout=5)
            self.assertEqual(result.returncode,2, result.stdout)

    def test_cli_fails_before_motor_or_sensor_setup(self):
        args=[str(self.server),"--config",str(self.config),"--console-only"]
        for extra in (("--probabilistic-observe-replay",),
                      ("--probabilistic-observe-tilt99",),
                      ("--probabilistic-observe-tilt99","--probabilistic-observe-tilt99"),
                      ("--probabilistic-observe-replay",str(self.path),"--probabilistic-observe-replay",str(self.path)),
                      ("--probabilistic-observe-replay",str(self.path),"--telemetry-disable")):
            result=subprocess.run([*args,*extra],capture_output=True,text=True,timeout=5)
            self.assertNotEqual(result.returncode,0,result.stdout)
        serial=self.directory/"serial.toml";serial.write_text(self.config.read_text().replace('Runtime.Mode = "sim"','Runtime.Mode = "serial"'))
        result=subprocess.run([str(self.server),"--config",str(serial),"--console-only","--telemetry-enable",
                               "--probabilistic-observe-replay",str(self.path)],capture_output=True,text=True,timeout=5)
        self.assertEqual(result.returncode,1)
        self.assertIn("requires Runtime.Mode=sim",result.stdout+result.stderr)

    def test_normal_server_publishes_changing_motion_under_short_cpu_load(self):
        # Deliberately short engineering screen. This is not a p99 admission or
        # a substitute for qualification of sensor/model uncertainty.
        receiver=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);receiver.bind(("127.0.0.1",0));receiver.settimeout(.2)
        self.addCleanup(receiver.close)
        rows=[];loads=[]
        with open(self.directory/"server.log","w+") as log:
            child=subprocess.Popen([str(self.server),"--config",str(self.config),"--console-only","--command-disable","--telemetry-enable",
                "--telemetry-host","127.0.0.1","--telemetry-port",str(receiver.getsockname()[1]),
                "--probabilistic-observe-replay",str(self.path),"--probabilistic-observe-tilt99"],cwd=self.directory,stdout=log,stderr=log)
            try:
                loads=[subprocess.Popen([sys.executable,"-c","while True: pass"],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL) for _ in range(2)]
                deadline=time.monotonic()+4
                while time.monotonic()<deadline:
                    if child.poll() is not None:break
                    try:packet=json.loads(receiver.recv(65535))
                    except socket.timeout:continue
                    if "probabilistic_observation" in packet:rows.append(packet["probabilistic_observation"])
            finally:
                for process in loads:
                    process.terminate();process.wait(timeout=3)
                child.send_signal(signal.SIGTERM) if child.poll() is None else None
                try:child.wait(timeout=5)
                except subprocess.TimeoutExpired:child.kill();child.wait();raise
                receiver.close()
            log.seek(0);text=log.read()
        self.assertEqual(child.returncode,0,text[-4000:])
        self.assertGreater(len(rows),20,text[-4000:])
        useful=[r for r in rows if r["height_available"] and r["velocity_available"]]
        self.assertGreater(len(useful),10,rows[-3:])
        tilt=[r["tilt99"] for r in rows if "tilt99" in r and r["tilt99"]["available"]]
        self.assertGreater(len(tilt),10,rows[-3:])
        for t in tilt:
            self.assertEqual(t["probability"],.99)
            self.assertAlmostEqual(t["chi2_limit"],-2*math.log(.01))
            self.assertEqual(t["profile"],"nominal_gaussian_99_not_certified_coverage")
            self.assertFalse(t["qualified"]);self.assertFalse(t["control_authority"])
            self.assertTrue(all(math.isfinite(v) for v in t["mean_rp_rad"]+t["covariance_rp"]))
        for r in rows:
            for key in ("active","control_authority","software_qualified","uncertainty_qualified","hardware_qualified"):
                self.assertIs(r[key],False)
        for r in useful:
            self.assertTrue(0<r["imu_us"]<=r["estimate_us"]<=r["completed_us"]<=r["sampled_us"])
            self.assertLessEqual(r["sampled_us"]-r["estimate_us"],50000)
            self.assertLessEqual(r["sampled_us"]-r["imu_us"],50000)
            self.assertTrue(0<r["range_us"]<=r["estimate_us"] and r["sampled_us"]-r["range_us"]<=150000)
            self.assertTrue(0<r["flow_us"]<=r["estimate_us"] and r["sampled_us"]-r["flow_us"]<=50000)
            self.assertTrue(all(math.isfinite(v) for v in r["mean_h_vx_vy"]+r["covariance_h_vx_vy"]))
        self.assertGreater(max(r["mean_h_vx_vy"][1] for r in useful)-min(r["mean_h_vx_vy"][1] for r in useful),.005)
        print(json.dumps({"screen":"normal_server_two_cpu_load_4s","packets":len(rows),"useful":len(useful),"tilt99_useful":len(tilt),
                          "max_estimate_age_us":max(r["sampled_us"]-r["estimate_us"] for r in useful),
                          "peak_deadline_misses":max(r["deadline_misses"] for r in rows),"control_authority":False}))


if __name__=="__main__":
    ReplayLaunch.server=Path(sys.argv[1]).resolve();ReplayLaunch.source_test=Path(sys.argv[2]).resolve()
    unittest.main(argv=[sys.argv[0]])
