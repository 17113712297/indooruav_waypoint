#!/usr/bin/env python3
"""Run the actual Tracker fixture against a dedicated, disposable ROS master."""
import argparse
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import time
import xmlrpc.client

parser = argparse.ArgumentParser()
parser.add_argument("--binary", required=True)
args = parser.parse_args()
with socket.socket() as reservation:
    reservation.bind(("127.0.0.1", 0))
    port = reservation.getsockname()[1]
env = os.environ.copy()
env.pop("ROS_HOSTNAME", None)
env["ROS_IP"] = "127.0.0.1"
env["ROS_MASTER_URI"] = "http://127.0.0.1:%d" % port
source_root = str(Path(__file__).resolve().parents[2])
env["ROS_PACKAGE_PATH"] = source_root + os.pathsep + env.get("ROS_PACKAGE_PATH", "")
with tempfile.TemporaryDirectory(prefix="tracker-detour-test-") as temp:
    env["ROS_HOME"] = temp
    with open(os.path.join(temp, "master.log"), "w") as log:
        master = subprocess.Popen(["rosmaster", "--core", "-p", str(port)], env=env,
                                  stdout=log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + 10
            while True:
                try:
                    xmlrpc.client.ServerProxy(env["ROS_MASTER_URI"]).getUri("/detour_fixture")
                    break
                except OSError:
                    if master.poll() is not None or time.monotonic() >= deadline:
                        raise RuntimeError("isolated ROS master failed to start")
                    time.sleep(.05)
            subprocess.run([args.binary], env=env, check=True, timeout=30)
        finally:
            master.terminate()
            try:
                master.wait(timeout=10)
            except subprocess.TimeoutExpired:
                master.kill()
                master.wait()
