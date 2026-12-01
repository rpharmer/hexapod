import copy
import importlib.util
import json
import pathlib
import subprocess
import sys
import tempfile
import unittest

TOOLS = pathlib.Path(__file__).resolve().parents[1]/'tools'
sys.path.insert(0, str(TOOLS))
import native_interval_replay_campaign as n

BINARY = pathlib.Path(sys.argv[1]).resolve()
sys.argv = sys.argv[:1]


class Contract(unittest.TestCase):
    def test_strict_json(self):
        for value in ('{"x":1,"x":2}', '{"x":NaN}', '{"x":Infinity}'):
            with self.assertRaises(ValueError):n.loads(value)

    def test_no_overwrite(self):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory)/'record.json'
            n.write(path, {'x': 1})
            with self.assertRaises(FileExistsError):n.write(path, {'x': 2})
            self.assertEqual(n.read(path), {'x': 1})

    def test_noise_generator_identity(self):
        value = dict(schema='practical-interval-development-v1', profile_id=n.PROFILE,
                     frame='local_gravity_aligned_initial_heading', epoch=1, trial='test', start_us=1000000,
                     gravity_mps2=9.81, camera_m=[.035,.01,.04], sonar_m=[.02,-.01,.015], model={},
                     queries_us=[1000000], events=[dict(kind='imu', sequence=1, epoch=1, acquired_start_us=1000000,
                                                      acquired_end_us=1000000, delivered_us=1000000, values=[0]*9)])
        with tempfile.TemporaryDirectory() as directory:
            path=pathlib.Path(directory)/'input.json'
            def generate(item, regime='combined', seed='1'):
                path.write_text(json.dumps(item))
                return subprocess.run([str(BINARY), str(path), regime, seed], capture_output=True, text=True)
            first, second = generate(value), generate(value)
            self.assertEqual(first.returncode, 0, first.stderr)
            self.assertEqual(first.stdout, second.stdout)
            changed=n.loads(first.stdout)
            for key in value['events'][0]:
                if key!='values':self.assertEqual(changed['events'][0][key], value['events'][0][key])
            self.assertNotEqual(changed['events'][0]['values'], value['events'][0]['values'])
            for seed in ('0','-1','1x'):
                self.assertNotEqual(generate(value, seed=seed).returncode, 0)
            bad=copy.deepcopy(value);bad['truth']={'height': .14}
            self.assertNotEqual(generate(bad).returncode, 0)
            bad=copy.deepcopy(value);del bad['frame'];bad['truth']={}
            self.assertNotEqual(generate(bad).returncode, 0)
            bad=copy.deepcopy(value);bad['events'][0]['sequence']=-1
            self.assertNotEqual(generate(bad).returncode, 0)

    def test_covariance_and_counts(self):
        self.assertGreater(n.wilson_lower(196,200), .9)
        self.assertLess(n.wilson_lower(180,200), .9)
        with self.assertRaises(ValueError):n.mahalanobis([1,0], [[0,0],[0,1]])
        self.assertAlmostEqual(n.mahalanobis([1,2], [[1,0],[0,4]]), 2.)


if __name__=='__main__':unittest.main()
