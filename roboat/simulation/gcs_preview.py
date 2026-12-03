"""Run a loopback-only Ground Control preview with synthetic devices."""

import argparse
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time


ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8090)
    parser.add_argument("--recorder-port", type=int, default=8091)
    parser.add_argument("--runs", type=Path, default=ROOT / "runs" / "gcs-preview")
    parser.add_argument("--offline-tiles", type=Path)
    args = parser.parse_args()
    if not all(1 <= port <= 65535 for port in (args.port, args.recorder_port)) or args.port == args.recorder_port:
        parser.error("Choose two distinct TCP ports.")

    with TemporaryDirectory(prefix="roboat-gcs-") as temporary:
        password_file = Path(temporary) / "preview-password"
        password_file.write_text("preview", encoding="ascii")
        environment = os.environ.copy()
        for name in ("ROBOAT_PILOT_PASSWORD_FILE", "ROBOAT_HOTSPOT_BIND", "ROBOAT_HOTSPOT_TLS_PEM",
                     "ROBOAT_LIVE_PORT", "ROBOAT_MAP_OBSERVATIONS", "ROBOAT_OAK_IPV4"):
            environment.pop(name, None)
        pilot = [
            sys.executable, "-u", "server.py", "--simulate", "--simulation-only",
            "--port", str(args.port), "--gcs-lab-port", str(args.recorder_port),
            "--pilot-password-file", str(password_file),
        ]
        if args.offline_tiles is not None:
            pilot.extend(("--offline-tiles", str(args.offline_tiles.resolve())))
        recorder = [
            sys.executable, "-u", "-m", "roboat.propulsion.lab", "--simulate",
            "--port", str(args.recorder_port), "--runs", str(args.runs.resolve()),
        ]
        children = []
        try:
            for command in (pilot, recorder):
                children.append(subprocess.Popen(command, cwd=ROOT, env=environment))
            print(f"Ground Control preview: http://127.0.0.1:{args.port}/  Demo password: preview", flush=True)
            while all(child.poll() is None for child in children):
                time.sleep(0.25)
            raise SystemExit("A preview service exited.")
        except KeyboardInterrupt:
            pass
        finally:
            for child in children:
                if child.poll() is None:
                    child.terminate()
            for child in children:
                try:
                    child.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()


if __name__ == "__main__":
    main()
