"""Runner controls only: never executes the held-out calculation."""
import hashlib
import importlib.util
from pathlib import Path
import tempfile

path = Path(__file__).resolve().parents[1] / "tools/run_practical_joint_holdout.py"
spec = importlib.util.spec_from_file_location("practical_holdout", path)
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


def rejected(call):
    try:
        call()
    except ValueError:
        return
    raise AssertionError("invalid frozen preflight was accepted")


with tempfile.TemporaryDirectory() as directory:
    root = Path(directory)
    source = root / "source"
    binary = root / "binary"
    source.write_text("frozen source")
    binary.write_bytes(b"not executable; never launched")
    manifest = {"role": "frozen_software_holdout_not_production_admission", "source_sha256": {"source": runner.checksum(source)},
                "binary_sha256": runner.checksum(binary), "timeout_s": 120, "maximum_launches": 1}
    runner.preflight(manifest, root, binary)
    source.write_text("changed source")
    rejected(lambda: runner.preflight(manifest, root, binary))
    source.write_text("frozen source")
    manifest["maximum_launches"] = 2
    rejected(lambda: runner.preflight(manifest, root, binary))
    manifest["maximum_launches"] = 1
    binary.write_bytes(b"changed binary")
    rejected(lambda: runner.preflight(manifest, root, binary))

rows = [{"regime": i, "trials": 200, "software_admission_passed": False} for i in range(3)]
rows.append({"all_metric_gates_passed": True, "software_admission_passed": False, "control_authority": False})
assert runner.complete_rows(rows)
assert not runner.complete_rows(rows[:3])
assert not runner.complete_rows([1, 2, 3, 4])
rows[1]["regime"] = 0
assert not runner.complete_rows(rows)
rows[1]["regime"] = 1
rows[-1]["control_authority"] = True
assert not runner.complete_rows(rows)
print("held-out preflight, source/binary identity, budget, complete denominator and authority controls passed; no scoring launched")
