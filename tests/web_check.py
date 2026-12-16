"""Loopback HTTPS check with synthetic data; no ROS clients or hardware."""
import http.client
import json
import os
from pathlib import Path
import ssl
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from PyQt5.QtCore import QCoreApplication
from PyQt5.QtTest import QTest
from remote_console import Remote


def check():
    app = QCoreApplication([])
    server = Remote()
    messages = []
    server.request.connect(lambda srv, msg, stamp: messages.append(msg))
    try:
        _, key, digest = server.start("127.0.0.1", 0)

        def request(path, auth="", body=None):
            client = http.client.HTTPSConnection("127.0.0.1", server.server.server_port,
                                                  timeout=3, context=ssl._create_unverified_context())
            client.connect()
            import hashlib
            assert hashlib.sha256(client.sock.getpeercert(True)).hexdigest() == digest
            client.request("GET" if body is None else "POST", path, body,
                           headers={"Authorization": "Bearer "+auth})
            resp = client.getresponse()
            data = resp.read()
            client.close()
            return resp.status, data

        page = request("/")[1]
        assert key.encode() not in page and "软件急停".encode() in page
        assert request("/status")[0] == 403
        assert request("/command", "bad", b'{}')[0] == 403
        assert request("/command", key, b'{"action":"release"}')[0] == 400
        assert request("/status", key)[0] == 200
        assert request("/command", key, b'{"action":"pause"}')[0] == 202
        QTest.qWait(100)
        assert messages == [{"action": "pause"}]
        server.close()
        _, new_key, digest = server.start("127.0.0.1", 0)
        assert new_key != key
        assert request("/status", key)[0] == 403
        print("PASS: TLS fingerprint, auth, allowlist, dispatch, token rotation")
    finally:
        server.close()


if __name__ == "__main__":
    check()
