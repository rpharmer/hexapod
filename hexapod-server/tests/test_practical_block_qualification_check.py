import importlib.util
from pathlib import Path
import tempfile
import unittest

SPEC=importlib.util.spec_from_file_location("qualification_check",Path(__file__).resolve().parents[1]/"tools/verify_practical_block_qualification.py")
module=importlib.util.module_from_spec(SPEC)
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
SPEC.loader.exec_module(module)


class Checks(unittest.TestCase):
    def test_junit_cannot_hide_failure_or_skip(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/"results.xml"
            path.write_text('<testsuite tests="1" failures="0"><testcase name="required"/></testsuite>')
            self.assertEqual(module.check_junit(path,1,("required",)),1)
            for xml in ('<testsuite failures="1"><testcase name="required"/></testsuite>',
                        '<testsuite><testcase name="required"><skipped/></testcase></testsuite>',
                        '<testsuite><testcase name="required"><failure/></testcase></testsuite>',
                        '<testsuite><testcase name="other"/></testsuite>'):
                path.write_text(xml)
                with self.assertRaises(ValueError):module.check_junit(path,1,("required",))

    def test_nonfinite_results_refused(self):
        with self.assertRaises(ValueError):module.strict_json('{"x":NaN}')

    def test_profiles_require_complete_event_and_authority_checks(self):
        row={"role":"block_region_actual_server_host_profile","background_load_threads":0,"source_events":962,"processed":962,
             "timed_events":962,"region_availability":1,"input_lost":0,"stale_completions":0,"active_estimate_polluted":False,
             "cached_read_scoring_or_fit":False,"physical_or_pinocchio_access":False,"software_admission_passed":False,
             "uncertainty_qualified":False,"control_authority":False,"profile_gates_passed":True,
             "prepared_real_calibration_quantiles":True,"compute_p99_us":200,"queue_p99_us":200,"combined_p99_us":300,
             "cached_description_p99_us":4,"max_processing_us":400}
        self.assertTrue(module.check_profile(row,0))
        for key,value in (("processed",961),("control_authority",True),("combined_p99_us",50001),("region_availability",.94)):
            changed=dict(row)
            changed[key]=value
            with self.assertRaises(ValueError):module.check_profile(changed,0)


if __name__=="__main__":
    unittest.main()
