"""Opt-in HTTPS control on one local interface. No shell or free-form motion API."""
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
from pathlib import Path
import secrets
import ssl
import subprocess
import tempfile
import threading
import time
from PyQt5.QtCore import QObject, pyqtSignal


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def finish_request(self, request, address):
        request.settimeout(4)
        try:
            with self.context.wrap_socket(request, server_side=True) as sock:
                super().finish_request(sock, address)
        except OSError:
            pass


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, status, body=b"", mime="application/json"):
        self.send_response(status)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        self.wfile.write(body)

    def valid(self):
        auth = self.headers.get("Authorization", "").encode()
        return secrets.compare_digest(auth, ("Bearer " + self.server.key).encode())

    def do_GET(self):
        if self.path == "/":
            self.reply(200, self.server.page, "text/html")
        elif self.path == "/status" and self.valid():
            self.reply(200, self.server.state)
        else:
            self.reply(403)

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 1024:
                raise ValueError()
            body = self.rfile.read(length)
            if self.path != "/command" or not self.valid():
                return self.reply(403)
            cmd = json.loads(body)
            if not isinstance(cmd, dict) or cmd.get("action") not in (
                    "go", "patrol", "pause", "resume", "cancel", "estop", "return"):
                raise ValueError()
            self.server.channel.request.emit(self.server, cmd, time.monotonic())
            self.reply(202, b'{}')
        except (ValueError, TypeError):
            self.reply(400)


class Remote(QObject):
    request = pyqtSignal(object, dict, float)
    server = None

    def start(self, ip, port):
        addr = ipaddress.IPv4Address(ip)
        if not addr.is_private or addr.is_unspecified or addr.is_multicast:
            raise ValueError("请选择本机局域网 IPv4 地址")
        page = Path(__file__).with_name("mobile.html").read_bytes()
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.minimum_version = ssl.TLSVersion.TLSv1_2
        with tempfile.TemporaryDirectory() as folder:
            key, cert = folder + "/key.pem", folder + "/cert.pem"
            subprocess.run(["/usr/bin/openssl", "req", "-x509", "-newkey", "ec", "-pkeyopt",
                            "ec_paramgen_curve:prime256v1", "-nodes", "-days", "2",
                            "-keyout", key, "-out", cert, "-subj", "/CN=Ranger",
                            "-addext", "subjectAltName=IP:" + ip], check=True, capture_output=True, timeout=4)
            ctx.load_cert_chain(cert, key)
            digest = hashlib.sha256(ssl.PEM_cert_to_DER_cert(Path(cert).read_text())).hexdigest()
        srv = Server((ip, port), Handler)
        srv.page, srv.context, srv.channel = page, ctx, self
        srv.key = secrets.token_urlsafe(16)
        srv.state = b'{}'
        self.server = srv
        threading.Thread(target=srv.serve_forever, args=(.1,), daemon=True).start()
        return f"https://{ip}:{srv.server_port}", srv.key, digest

    def close(self):
        if self.server:
            server, self.server = self.server, None
            server.shutdown()
            server.server_close()
