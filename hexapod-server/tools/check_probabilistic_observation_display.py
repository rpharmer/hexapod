"""Optional short WSLg/OpenGL display check; hidden, observe-only, no hardware.

Consumes an existing public inputs.json. Output directory must not exist.
"""
import argparse
import json
from pathlib import Path
import signal
import socket
import subprocess

ROOT=Path(__file__).resolve().parents[2]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs",type=Path,required=True)
    parser.add_argument("--output-dir",type=Path,required=True)
    parser.add_argument("--tilt99",action="store_true",help="request the explicit observe-only nominal-99%% tilt field")
    args=parser.parse_args()
    if not args.inputs.is_file():parser.error("--inputs must name an existing public input file")
    args.output_dir.mkdir(parents=False,exist_ok=False)
    image=(args.output_dir/"observation.ppm").resolve()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1",0));port=sock.getsockname()[1]
    with open(args.output_dir/"server.log","w") as server_log,open(args.output_dir/"visualiser.log","w") as visual_log:
        visual=subprocess.Popen([str(ROOT/"hexapod-opengl-visualiser/build/hexapod-opengl-visualiser"),
            "--observe-only","--probabilistic-panel","--capture-observation-frame",str(image),"--udp-port",str(port)],
            cwd=args.output_dir,stdout=visual_log,stderr=visual_log)
        server=None
        try:
            server=subprocess.Popen([str(ROOT/"hexapod-server/build-tests/hexapod-server"),"--config",str(ROOT/"hexapod-server/config.sim.txt"),
                "--console-only","--command-disable","--telemetry-enable","--telemetry-host","127.0.0.1","--telemetry-port",str(port),
                "--probabilistic-observe-replay",str(args.inputs.resolve()),*( ["--probabilistic-observe-tilt99"] if args.tilt99 else [])],cwd=args.output_dir,stdout=server_log,stderr=server_log)
            code=visual.wait(timeout=12)
            if code or not image.is_file():raise RuntimeError("display capture failed; inspect preserved logs")
            print(json.dumps({"framebuffer":str(image),"tilt99_requested":args.tilt99,"display_check_only":True,"control_authority":False}))
        finally:
            for child in (visual,server):
                if child is None:continue
                if child.poll() is None:child.send_signal(signal.SIGTERM)
                try:child.wait(timeout=5)
                except subprocess.TimeoutExpired:child.kill();child.wait()


if __name__=="__main__":main()
