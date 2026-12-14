"""Isolated caller test: existing PTY must receive output-resume on first open."""
import os
import pty
import select
import signal
import subprocess
import sys
import tempfile
import time

master, slave = pty.openpty()
with tempfile.TemporaryFile() as log:
    env = dict(os.environ, ROS_DOMAIN_ID="97", ROS_LOCALHOST_ONLY="1")
    proc = subprocess.Popen(
        [sys.argv[1], "--ros-args", "-p", "serial_port:=" + os.ttyname(slave)],
        env=env, stdout=log, stderr=log, start_new_session=True)
    try:
        seen = b""
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and b"AT+EOUT=1\n" not in seen.replace(b"\r", b""):
            ready, _, _ = select.select([master], [], [], 0.1)
            if ready:
                seen += os.read(master, 4096)
        if b"AT+EOUT=1\n" not in seen.replace(b"\r", b""):
            log.seek(0)
            print(log.read().decode(errors="replace"))
            raise AssertionError("first open did not resume device output")
        print("PASS: first open resumes existing stopped device")
    finally:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()
        os.close(master)
        os.close(slave)
