import contextlib
import copy
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

SPEC = importlib.util.spec_from_file_location("block_runner", Path(__file__).resolve().parents[1]/"tools/run_practical_block_holdout.py")
runner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runner)


def fixture():
    q = [[1.4,2.1,2.2],[1.6,2.5,2.7],[1.5,2.6,3.6]]
    manifest = {"role":"frozen_software_holdout_not_production_admission","maximum_launches":1,
                "timeout_s":360,"independent_trials_per_regime":1000,"calibration_runs_per_profile":2048,
                "calibration_rank":1947,"alpha":.05,"runtime_profile_selection":False,
                "calibration_thresholds_by_group":q,"reference_signature":4505889458552089144}
    rows = [{"role":"block_calibration","group":k,"runs":2048,"rank":1947,"thresholds":values,
             "prepared_quantiles":True,"control_authority":False} for k,values in enumerate(q)]
    rows.append({"role":"block_fixed_envelope","groups":3,"records_per_group":2048,
                 "thresholds":[1.6,2.6,3.6],"model_signature":manifest["reference_signature"],
                 "runtime_profile_selection":False,"control_authority":False})
    for k in range(3):
        rows.append({"role":"all_output_block_evaluation","regime":k,"trials":1000,"queries":5601000,
                     "point_covariance_and_hard_limits_unchanged":True,"native_or_conditional_or_path_coverage_claimed":False,
                     "software_admission_passed":False,"uncertainty_qualified":False,"control_authority":False,
                     "covered":[960]*3,"coverage_lower":[runner.lower(960,1000)]*3,"height_rmse_m":.008,
                     "height_p95_m":.016,"velocity_rmse_mps":.008,"velocity_p95_mps":.016,
                     "point_availability":1.,"region_availability":1.,"max_half_widths":[.01]*6,
                     "extent_rejections":0,"time_bins":[{"count":n,"covered":[160]*3} for n in [167]*5+[165]],
                     "metric_gates_passed":True})
    rows.append({"all_metric_gates_passed":True,"software_admission_passed":False,"control_authority":False})
    return manifest,rows


class Validation(unittest.TestCase):
    def test_honest_pass_and_honest_fail(self):
        manifest,rows=fixture()
        self.assertTrue(runner.validate_rows(rows,manifest))
        rows[4]["covered"]=[900]*3
        rows[4]["coverage_lower"]=[runner.lower(900,1000)]*3
        rows[4]["time_bins"]=[{"count":n,"covered":[150]*3} for n in [167]*5+[165]]
        rows[4]["metric_gates_passed"]=False
        rows[-1]["all_metric_gates_passed"]=False
        self.assertFalse(runner.validate_rows(rows,manifest))

    def test_independent_validator_rejects_corruption(self):
        manifest,base=fixture()
        mutations=[lambda r:r.pop(), lambda r:r[4].update(trials=200), lambda r:r[4].update(control_authority=True),
                   lambda r:r[4].update(coverage_lower=[.99]*3), lambda r:r[0].update(prepared_quantiles=False),
                   lambda r:r[3].update(thresholds=[1.5,2.6,3.6]), lambda r:r[3].update(runtime_profile_selection=True),
                   lambda r:r[4].update(height_rmse_m=.02),lambda r:r[4].update(height_rmse_m=float("nan")),
                   lambda r:r[4].update(max_half_widths=[1]*6),lambda r:r[4]["time_bins"][0].update(count=2),
                   lambda r:r[4]["time_bins"][0].update(covered=[-1]*3),lambda r:r[3].update(model_signature=1),
                   lambda r:r[0]["thresholds"].__setitem__(0,1.41),lambda r:r[-1].update(all_metric_gates_passed=False)]
        for mutate in mutations:
            with self.subTest(mutate=mutate):
                rows=copy.deepcopy(base)
                mutate(rows)
                with self.assertRaises(ValueError):runner.validate_rows(rows,manifest)

    def test_exclusive_run_preserves_result_and_refuses_retry(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            binary=root/"hexapod-server/build-tests/bench_practical_block_outputs"
            binary.parent.mkdir(parents=True)
            binary.write_bytes(b"mock-child-not-executed")
            source=root/"fixture.hpp"
            source.write_text("frozen")
            manifest,rows=fixture()
            manifest.update(source_sha256={"fixture.hpp":runner.checksum(source)},binary_sha256=runner.checksum(binary))
            path=root/"manifest.json"
            path.write_text(json.dumps(manifest))
            output=root/"result"
            child=type("Child",(),{"stdout":"\n".join(json.dumps(row) for row in rows),"stderr":"","returncode":0})()
            args=["runner","--manifest",str(path),"--binary",str(binary),"--output-dir",str(output)]
            with patch.object(runner,"__file__",str(root/"hexapod-server/tools/run_practical_block_holdout.py")),patch.object(sys,"argv",args),patch.object(runner.subprocess,"run",return_value=child) as run,contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(runner.main(),0)
                report=json.loads((output/"report.json").read_text())
                self.assertTrue(report["metric_gates_passed"])
                self.assertFalse(report["software_admission_passed"])
                self.assertEqual(report["launches"],1)
                self.assertEqual((output/"stdout.jsonl").read_text(),child.stdout)
                args[-1]=str(root/"retry-other-directory")
                with self.assertRaises(FileExistsError):runner.main()
                self.assertEqual(run.call_count,1)

    def test_preflight_rejects_budget_change(self):
        manifest,_=fixture()
        manifest["timeout_s"]=120
        with self.assertRaises(ValueError):runner.preflight(manifest,Path("/unused"),Path("/unused"))


if __name__=="__main__":
    unittest.main()
