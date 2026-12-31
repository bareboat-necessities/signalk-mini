"""Run the packaged client against the actual daemon's subscribe-all stream."""
import socket
import subprocess
import sys
import tempfile
import time


def port(kind=socket.SOCK_STREAM):
    with socket.socket(socket.AF_INET, kind) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


ws, udp, tcp = port(), port(socket.SOCK_DGRAM), port()
with tempfile.NamedTemporaryFile(mode="w") as config:
    config.write(f"""
    identity = {{ self = "vessels.urn:mrn:signalk:uuid:11111111-2222-4333-8444-555555555555"; }};
    signalk = {{ host = "127.0.0.1"; port = {tcp};
      websocket = {{ enabled = true; host = "127.0.0.1"; port = {ws}; }};
    }};
    connectors = ({{ enabled = true; label = "test"; protocol = "nmea0183"; transport = "udp";
      access = {{ allow_rx = true; allow_tx = false; }};
      nmea0183 = {{ validate_checksum = false; }};
      udp = {{ listen_host = "127.0.0.1"; listen_port = {udp}; }};
    }});
    """)
    config.flush()
    daemon = subprocess.Popen([sys.argv[2], config.name])
    try:
        with subprocess.Popen([sys.argv[1], f"http://127.0.0.1:{ws}/signalk", "mini"]) as client:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as source:
                for _ in range(150):
                    time.sleep(0.04)
                    if client.poll() is not None:
                        break
                    if daemon.poll() is not None:
                        raise RuntimeError("daemon startup failed")
                    source.sendto(b"$HEHDT,179.2,T*00\r\n", ("127.0.0.1", udp))
            assert client.wait(timeout=3) == 0
    finally:
        daemon.terminate()
        daemon.wait(timeout=3)
