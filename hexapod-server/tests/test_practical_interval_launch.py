"""Bounded public interval replay -> real asynchronous server -> UDP screen.

Software only, no statistical campaign or physical endpoints. References are
never passed to the server; no control consumer is enabled.
"""
import copy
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

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"hexapod-server/tools"))
import study_practical_interval_imu as study


class IntervalLaunch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp=tempfile.TemporaryDirectory();cls.directory=Path(cls.temp.name)
        trace=cls.directory/"trace.jsonl"
        rows=[{"kind":"C5_plant_truth_not_native_packets","dt_us":5000,"schema_version":1,
               "imu_sampling_revision":1,"point_velocity_frame":"body"}]
        previous=None
        for k in range(601):
            t=k*.005;vx=.04*math.sin(2*t);ax=0 if previous is None else (vx-previous)/.005
            rows.append({"time_us":1000000+k*5000,"sequence":k+1,"imu_valid":True,
                         "imu_acceleration_operator":"physics_world_mean_endpoint_body_at_com","imu_integration_interval_s":.005,
                         "position_world_m":[.02*(1-math.cos(2*t)),0,.14],"velocity_world_mps":[vx,0,0],
                         "rpy_rad":[0,0,0],"gyro_body_radps":[0,0,0],"specific_force_body_mps2":[ax,0,9.81],
                         "measurement_window":k>=60,"fault":0,"mode":3})
            previous=vx
        trace.write_text("\n".join(json.dumps(row) for row in rows)+"\n")
        study.generate(trace,cls.directory/"bundle",9.81)
        cls.path=cls.directory/"bundle/inputs.json";cls.inputs=json.loads(cls.path.read_text())
        cls.config=cls.directory/"config.toml";cls.config.write_text((ROOT/"hexapod-server/config.sim.txt").read_text())

    @classmethod
    def tearDownClass(cls):cls.temp.cleanup()

    def test_source_exact_packets_and_no_point_admission(self):
        result=subprocess.run([str(self.source_test),str(self.path),"--interval"],capture_output=True,text=True,timeout=5)
        self.assertEqual(result.returncode,0,result.stderr)
        wrong=subprocess.run([str(self.source_test),str(self.path)],capture_output=True,text=True,timeout=5)
        self.assertEqual(wrong.returncode,2)

    def test_strict_interval_inputs(self):
        variants=[]
        for key,value in (("schema","point"),("profile_id","declared_point_imu_integrated_flow_range_v1"),
                          ("frame","world"),("epoch",2),("references",[]),("queries_us",[])):
            j=copy.deepcopy(self.inputs);j[key]=value;variants.append(json.dumps(j))
        for variant in range(6):
            j=copy.deepcopy(self.inputs)
            if variant==0:j["events"].append(j["events"][0])
            if variant==1:j["events"][3]["acquired_start_us"]=j["events"][3]["acquired_end_us"]
            if variant==2:j["model"]["white"][0][0]=-1
            if variant==3:j["events"][0]["delivered_us"]=0
            if variant==4:j["model"]["persistent_sd"]=[0]
            if variant==5:j["camera_m"]=[99,0,0]
            variants.append(json.dumps(j))
        variants.append(self.path.read_text().replace('"epoch": 1','"epoch": 1, "epoch": 1',1))
        for n,text in enumerate(variants):
            path=self.directory/f"bad-{n}.json";path.write_text(text)
            result=subprocess.run([str(self.source_test),str(path),"--interval"],capture_output=True,text=True,timeout=5)
            self.assertEqual(result.returncode,2,(n,result.stdout,result.stderr))

    def test_cli_profile_is_explicit_and_hardware_modes_rejected(self):
        args=[str(self.server),"--config",str(self.config),"--console-only","--telemetry-enable"]
        for extra in (("--probabilistic-observe-interval",),
                      ("--probabilistic-observe-collect-20ms",),
                      ("--probabilistic-observe-collect-20ms","--probabilistic-observe-replay",str(self.path)),
                      ("--probabilistic-observe-interval","--probabilistic-observe-collect-20ms","--probabilistic-observe-collect-20ms"),
                      ("--probabilistic-observe-interval","--probabilistic-observe-interval"),
                      ("--probabilistic-observe-replay",str(self.path)),
                      ("--probabilistic-observe-interval","--probabilistic-observe-replay",str(self.path),"--telemetry-disable")):
            result=subprocess.run([*args,*extra],capture_output=True,text=True,timeout=5)
            self.assertNotEqual(result.returncode,0,result.stdout)
        for mode in ("serial","physics-sim"):
            path=self.directory/f"{mode}.toml";path.write_text(self.config.read_text().replace('Runtime.Mode = "sim"',f'Runtime.Mode = "{mode}"'))
            result=subprocess.run([str(self.server),"--config",str(path),"--console-only","--telemetry-enable",
                                   "--probabilistic-observe-interval","--probabilistic-observe-replay",str(self.path)],capture_output=True,text=True,timeout=5)
            self.assertEqual(result.returncode,1)
            self.assertIn("requires Runtime.Mode=sim",result.stdout+result.stderr)

    def test_server_completed_endpoints_not_wall_clock_predictions(self):
        self.server_screen(False)

    def test_server_collected_endpoints_not_future_measurements(self):
        self.server_screen(True)

    def server_screen(self,collected):
        receiver=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);receiver.bind(("127.0.0.1",0));receiver.settimeout(.2)
        self.addCleanup(receiver.close);rows=[];loads=[]
        with open(self.directory/"server.log","w+") as log:
            child=subprocess.Popen([str(self.server),"--config",str(self.config),"--console-only","--command-disable","--telemetry-enable",
                "--telemetry-host","127.0.0.1","--telemetry-port",str(receiver.getsockname()[1]),
                "--probabilistic-observe-replay",str(self.path),"--probabilistic-observe-interval","--probabilistic-observe-tilt99",
                *(["--probabilistic-observe-collect-20ms"] if collected else [])],
                cwd=self.directory,stdout=log,stderr=log)
            try:
                loads=[subprocess.Popen([sys.executable,"-c","while True: pass"],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL) for _ in range(2)]
                deadline=time.monotonic()+4
                while time.monotonic()<deadline and child.poll() is None:
                    try:packet=json.loads(receiver.recv(65535))
                    except socket.timeout:continue
                    if "probabilistic_observation" in packet:rows.append(packet["probabilistic_observation"])
            finally:
                for process in loads:process.terminate();process.wait(timeout=3)
                if child.poll() is None:child.send_signal(signal.SIGTERM)
                try:child.wait(timeout=5)
                except subprocess.TimeoutExpired:child.kill();child.wait();raise
            log.seek(0);text=log.read()
        self.assertEqual(child.returncode,0,text[-4000:]);self.assertGreater(len(rows),30,text[-4000:])
        useful=[r for r in rows if r["height_available"] and r["velocity_available"]]
        self.assertGreater(len(useful),10,rows[-4:])
        for r in rows:
            self.assertEqual(r["profile"],study.PROFILE)
            self.assertEqual(r["kind"],"completed_interval_state");self.assertFalse(r["future_prediction"])
            for flag in ("active","control_authority","software_qualified","uncertainty_qualified","hardware_qualified","tilt_qualified","joint_package_admission"):
                self.assertFalse(r[flag])
        for r in useful:
            self.assertTrue(r["completed_at_query"]);self.assertEqual(r["estimate_us"],r["query_us"])
            self.assertLess(r["estimate_us"],r["sampled_us"])
            self.assertLessEqual(r["sampled_us"]-r["estimate_us"],50000)
            self.assertTrue(r["tilt99"]["available"])
            self.assertEqual(r["collection_allowance_us"],20000 if collected else 0)
            if collected:
                self.assertEqual(r["data_ready_us"],r["query_us"]+20000)
                self.assertEqual(r["max_assimilated_end_us"],r["query_us"])
                self.assertGreaterEqual(r["completed_us"],r["data_ready_us"])
        self.assertGreater(max(r["mean_h_vx_vy"][1] for r in useful)-min(r["mean_h_vx_vy"][1] for r in useful),.02)
        self.assertTrue(any(r["health"]=="stopped" and not r["velocity_available"] for r in rows))
        print(json.dumps({"screen":"interval_async_server_two_cpu_load_4s","collected":collected,"packets":len(rows),"useful":len(useful),
                          "max_estimate_age_us":max(r["sampled_us"]-r["estimate_us"] for r in useful),
                          "peak_deadline_misses":max(r["deadline_misses"] for r in rows),"control_authority":False}))


if __name__=="__main__":
    IntervalLaunch.server=Path(sys.argv[1]).resolve();IntervalLaunch.source_test=Path(sys.argv[2]).resolve()
    unittest.main(argv=[sys.argv[0]])
