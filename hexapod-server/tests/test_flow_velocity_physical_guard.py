"""Physical aid must reject before hardware init; no device or network opening."""
from pathlib import Path
import subprocess
import sys
import tempfile
def main():
    with tempfile.TemporaryDirectory(prefix="flow-physical-guard-") as directory:
        root=Path(directory);config=root/"serial.txt"
        original=Path(sys.argv[2]).read_text()
        assert 'Runtime.Mode = "sim"' in original
        config.write_text(original.replace('Runtime.Mode = "sim"','Runtime.Mode = "serial"'))
        result=subprocess.run([sys.argv[1],"--config",str(config),"--console-only","--telemetry-enable",
            "--flow-host","127.0.0.1","--flow-ca-file",str(root/"missing-ca"),
            "--flow-client-cert",str(root/"missing-cert"),"--flow-client-key",str(root/"missing-key"),
            "--flow-position-m","0","0",".1","--flow-axis-x","1","0","0","--flow-axis-y","0","-1","0",
            "--flow-velocity-aid","--confirm-flow-calibration","--flow-ground-z-m","0","--flow-rotation-model","uncorrected"],
            cwd=root,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,timeout=3)
        output=result.stdout+result.stderr
        assert result.returncode!=0 and "Physical velocity aiding awaits qualified mapped IMU/flow" in output,output
        assert "HardwareBridge init" not in output
        print("physical aiding rejected before hardware/source activation")
if __name__=="__main__":main()
