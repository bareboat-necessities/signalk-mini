"""Exercise an installed daemon from a fresh working directory (stdlib only)."""
import contextlib
import functools
import http.client
import json
import math
import operator
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time

HOST = "127.0.0.1"


def require(ok, detail):
    if not ok:
        raise RuntimeError(detail)


def stop(process):
    require(process.poll() is None, f"unexpected daemon exit {process.returncode}")
    if os.name == "nt":
        # CI services don't necessarily have a console for CTRL_BREAK_EVENT.
        import ctypes
        kernel = ctypes.WinDLL("kernel32", use_last_error=True)
        kernel.OpenEventW.restype = ctypes.c_void_p
        event = kernel.OpenEventW(2, False, f"Local\\signalk-mini-stop-{process.pid}")
        require(event, "missing shutdown event")
        handle = ctypes.c_void_p(event)
        try:
            require(kernel.SetEvent(handle), "failed to signal shutdown")
        finally:
            kernel.CloseHandle(handle)
    else:
        process.send_signal(signal.SIGTERM)
    require(process.wait(timeout=10) == 0, "unclean shutdown")


def check_position(value):
    for field, expected in (("latitude", 48.1173), ("longitude", 11.5166667)):
        require(math.isclose(value[field], expected, abs_tol=1e-5), value)


def exercise(process, tcp, http, udp):
    deadline = time.monotonic() + 15
    while True:
        require(process.poll() is None, "startup failed")
        try:
            stream = socket.create_connection((HOST, tcp), timeout=3)
            break
        except OSError:
            if time.monotonic() >= deadline:
                raise
            time.sleep(0.05)
    with stream, stream.makefile("rb") as lines, socket.socket(type=socket.SOCK_DGRAM) as source:
        hello = json.loads(lines.readline())
        require(hello["name"] == "signalk-mini", hello)
        stream.sendall(b'{"subscribe":"all"}\r\n')
        body = b"GPRMC,123519,A,4807.038,N,01131.000,E,5,84,311226,,,A"
        checksum = functools.reduce(operator.xor, body)
        source.sendto(b"$%s*%02X\r\n" % (body, checksum), (HOST, udp))
        found = False
        while not found and time.monotonic() < deadline:
            for update in json.loads(lines.readline())["updates"]:
                for item in update["values"]:
                    if item["path"] == "navigation.position":
                        check_position(item["value"])
                        found = True
        require(found, "stream position timeout")
        with contextlib.closing(http_client(http)) as conn:
            conn.request("GET", "/signalk/v1/api/vessels/self/navigation/position")
            response = conn.getresponse()
            require(response.status == 200, response.status)
            check_position(json.loads(response.read())["value"])
        status = Path(f"/proc/{process.pid}/status")
        if status.exists():
            print(next(line for line in status.read_text().splitlines() if line.startswith("VmRSS:")))
        print("Verified checksummed RMC on TCP and REST")
        stop(process)


def http_client(port):
    return http.client.HTTPConnection(HOST, port, timeout=5)


def smoke(binary, version, folder):
    def output(option):
        return subprocess.check_output([binary, option], text=True, timeout=10).strip()

    require(output("--version") == f"signalk-mini {version}", "wrong version")
    require("--config" in output("--help"), "missing --config")
    # Reserve both TCP ports simultaneously so they cannot be identical.
    kinds = (socket.SOCK_STREAM, socket.SOCK_STREAM, socket.SOCK_DGRAM)
    with contextlib.ExitStack() as stack:
        sockets = [stack.enter_context(socket.socket(type=k)) for k in kinds]
        for sock in sockets:
            sock.bind((HOST, 0))
        tcp, web, udp = ports = [sock.getsockname()[1] for sock in sockets]
    config = folder / "smoke test.conf"
    config.write_text(f'''
    signalk = {{ host = "{HOST}"; port = {tcp};
      websocket = {{ enabled = true; host = "{HOST}"; port = {web}; }};
    }};
    connectors = ({{ enabled = true; label = "test"; protocol = "nmea0183"; transport = "udp";
      access = {{ allow_rx = true; allow_tx = false; }};
      nmea0183 = {{ validate_checksum = true; }};
      udp = {{ listen_host = "{HOST}"; listen_port = {udp}; }};
    }});
    ''')
    for _ in range(2):
        process = subprocess.Popen([binary, "--config", config])
        try:
            exercise(process, tcp, web, udp)
        finally:
            if process.poll() is None:
                process.kill()
                process.wait(timeout=5)
        for port, kind in zip(ports, kinds):
            with socket.socket(type=kind) as probe:
                if kind == socket.SOCK_STREAM:
                    probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                probe.bind((HOST, port))
    print(f"PASS {binary} {version} startup, restart and port cleanup")


if __name__ == "__main__":
    executable = Path(sys.argv[1]).resolve(strict=True)
    with tempfile.TemporaryDirectory() as directory:
        previous = os.getcwd()
        try:
            os.chdir(directory)
            smoke(executable, sys.argv[2], Path(directory))
        finally:
            os.chdir(previous)
