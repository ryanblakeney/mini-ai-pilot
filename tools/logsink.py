#!/usr/bin/env python3
"""Tiny log receiver for the Drone Relay phone app. Tailnet-bound only.
POST /log  (text body)  -> appended to ~/dji-relay-logs/app.log with time + client IP.
GET  /tail?n=200        -> last n lines.   GET /  -> short status."""
import os, sys, time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import urlparse, parse_qs
HOST = sys.argv[1] if len(sys.argv) > 1 else "100.115.127.16"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8233
LOG = os.path.expanduser("~/dji-relay-logs/app.log")
MAX = 512 * 1024
class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass
    def _send(self, code, body):
        b = body.encode(); self.send_response(code); self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
    def do_POST(self):
        u = urlparse(self.path)
        if u.path == "/file":      # flight recordings from the app -> ~/dji-relay-logs/flights/[<flight>/]<name>
            q = parse_qs(u.query)
            name = os.path.basename(q.get("name", ["flight.jsonl"])[0])
            n = min(int(self.headers.get("Content-Length", 0)), 50 * 1024 * 1024)
            d = os.path.expanduser("~/dji-relay-logs/flights")
            if "flight" in q:      # REC-1 frame uploads: name is sanitized above, the flight dir just as much
                d = os.path.join(d, os.path.basename(q["flight"][0]))
            os.makedirs(d, exist_ok=True)
            open(os.path.join(d, name), "wb").write(self.rfile.read(n))
            return self._send(200, "ok")
        n = min(int(self.headers.get("Content-Length", 0)), MAX)
        body = self.rfile.read(n).decode("utf-8", "replace")
        with open(LOG, "a") as f:
            for line in body.splitlines():
                f.write(f"{time.strftime('%H:%M:%S')} {self.client_address[0]} | {line}\n")
        self._send(200, "ok")
    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/tail":
            n = int(parse_qs(u.query).get("n", ["200"])[0])
            try: lines = open(LOG).read().splitlines()[-n:]
            except FileNotFoundError: lines = []
            self._send(200, "\n".join(lines) + "\n")
        else:
            self._send(200, "drone relay log sink ok\n")
os.makedirs(os.path.dirname(LOG), exist_ok=True)
HTTPServer((HOST, PORT), H).serve_forever()
