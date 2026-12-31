"""Exercise the daemon's real stream identities and REST serialization."""
import contextlib
import functools
import http.client
import json
import operator
import socket
import subprocess
import sys
import tempfile
import time

HOST = "127.0.0.1"


def free_port(kind=socket.SOCK_STREAM):
    with socket.socket(socket.AF_INET, kind) as sock:
        sock.bind((HOST, 0))
        return sock.getsockname()[1]


def line(body):
    checksum = functools.reduce(operator.xor, body.encode())
    return f"!{body}*{checksum:02X}\r\n".encode()


def report(mmsi):
    # Replace just the header of the type 5 fixture used by test_ais_replay.
    prefix = ((5 << 32) | mmsi) << 4
    values = [(prefix >> i) & 63 for i in range(36, -1, -6)]
    header = "".join(chr(x + (48 if x < 40 else 56)) for x in values)
    return (line(f"AIVDM,2,1,7,B,{header}2Fe3t<4hk7;=@E=B1HE=<Dh000000,0"),
            line("AIVDM,2,2,7,B,000U1PR347?os;B0DPSlP00000000000000,2"))


def has_target(port, mmsi):
    with contextlib.closing(http.client.HTTPConnection(HOST, port, timeout=2)) as http:
        http.request("GET", "/signalk/v1/api/")
        response = http.getresponse()
        data = json.loads(response.read())
        assert response.status == 200, data
        return f"urn:mrn:imo:mmsi:{mmsi}" in data["vessels"]


def exercise(kind, port, rest, mmsi):
    with socket.socket(socket.AF_INET, kind) as a, socket.socket(socket.AF_INET, kind) as b:
        a.connect((HOST, port))
        b.connect((HOST, port))
        first, second = report(mmsi)
        a.sendall(first)
        time.sleep(0.05)
        b.sendall(second)
        time.sleep(0.05)
        assert not has_target(rest, mmsi)
        a.sendall(second)
        for _ in range(100):
            if has_target(rest, mmsi):
                return
            time.sleep(0.02)
        raise AssertionError("same-sender fragments were not assembled")


tcp, ws, sk = free_port(), free_port(), free_port()
udp = free_port(socket.SOCK_DGRAM)
with tempfile.NamedTemporaryFile(mode="w") as config:
    config.write(f"""
    signalk = {{host="{HOST}";port={sk};websocket={{enabled=true;host="{HOST}";port={ws};}};}};
    connectors=(
      {{enabled=true;label="ais1";protocol="nmea0183";transport="tcp_server";
        access={{allow_rx=true;allow_tx=false;}};tcp_server={{host="{HOST}";port={tcp};}};}},
      {{enabled=true;label="ais2";protocol="nmea0183";transport="udp";
        access={{allow_rx=true;allow_tx=false;}};udp={{listen_host="{HOST}";listen_port={udp};}};}}
    );
    """)
    config.flush()
    proc = subprocess.Popen([sys.argv[1], config.name])
    try:
        for _ in range(100):
            try:
                assert not has_target(ws, 234567891)
                break
            except ConnectionRefusedError:
                time.sleep(0.02)
        exercise(socket.SOCK_STREAM, tcp, ws, 234567891)
        exercise(socket.SOCK_DGRAM, udp, ws, 234567892)
        first, second = report(234567893)
        with socket.create_connection((HOST, tcp)) as peer:
            peer.sendall(first)
            time.sleep(0.05)
        time.sleep(0.05)
        with socket.create_connection((HOST, tcp)) as peer:
            peer.sendall(second)
            time.sleep(0.05)
            assert not has_target(ws, 234567893)
    finally:
        proc.terminate()
        proc.wait(timeout=3)
