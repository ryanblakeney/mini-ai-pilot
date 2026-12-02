#!/usr/bin/env python3
"""Lab model mirror: static file server with HTTP Range support (206 Partial Content),
stdlib only. The Ask-the-drone beta (ModelStore.kt) resumes .litertlm downloads via Range,
so python3 -m http.server is not enough — this answers Range correctly.

Usage: python3 tools/lab_server.py <dir> <port>     (binds 0.0.0.0)
Example: systemd-run --user --collect --unit=llm-mirror \
    python3 /home/ryan/projects/dji-relay/tools/lab_server.py /home/ryan/llm-models/llm0 8234
"""
import html
import mimetypes
import os
import posixpath
import sys
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

CHUNK = 1 << 20
ROOT = os.getcwd()   # replaced in main()


def resolve(url_path: str) -> str:
    """URL path -> filesystem path under ROOT; '..' segments are dropped (no traversal)."""
    path = urllib.parse.unquote(urllib.parse.urlparse(url_path).path)
    parts = [p for p in path.split("/") if p and p not in (".", "..")]
    return os.path.normpath(os.path.join(ROOT, *parts))


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server_version = "LabMirror/1.0"

    # ------------------------------------------------------------------ GET/HEAD
    def do_GET(self):
        self.serve(head_only=False)

    def do_HEAD(self):
        self.serve(head_only=True)

    def serve(self, head_only: bool):
        fs = resolve(self.path)
        if os.path.isdir(fs):
            return self.listing(fs)
        if not os.path.isfile(fs):
            body = b"404 not found\n"
            self.send_response(404)
            self.send_header("Content-Type", "text/plain")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            if not head_only:
                self.wfile.write(body)
            return
        size = os.path.getsize(fs)
        ctype = mimetypes.guess_type(fs)[0] or "application/octet-stream"
        rng = self.headers.get("Range")
        span = self.parse_range(rng, size) if rng else None
        if rng is not None and span is None:
            # syntactically invalid or unsatisfiable range
            self.send_response(416)
            self.send_header("Content-Range", "bytes */%d" % size)
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        start, end = span if span is not None else (0, size - 1)
        length = end - start + 1
        self.send_response(206 if span is not None else 200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(length))
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("Last-Modified", self.date_time_string(int(os.path.getmtime(fs))))
        if span is not None:
            self.send_header("Content-Range", "bytes %d-%d/%d" % (start, end, size))
        self.end_headers()
        if head_only:
            return
        with open(fs, "rb") as f:
            f.seek(start)
            left = length
            while left > 0:
                buf = f.read(min(CHUNK, left))
                if not buf:
                    break
                try:
                    self.wfile.write(buf)
                except (BrokenPipeError, ConnectionResetError):
                    return  # client hung up mid-transfer (phone rebooting is normal)
                left -= len(buf)

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def parse_range(rng: str, size: int):
        """'bytes=a-b' / 'bytes=a-' / 'bytes=-n' -> (start, end) inclusive, or None if invalid."""
        try:
            unit, _, spec = rng.partition("=")
            if unit.strip().lower() != "bytes" or "," in spec:
                return None                     # only single byte-range GETs are supported
            lo, _, hi = spec.partition("-")
            if lo == "" and hi == "":
                return None
            if lo == "":                        # suffix form: last N bytes
                n = int(hi)
                if n <= 0:
                    return None
                n = min(n, size)
                return (size - n, size - 1) if size else None
            start = int(lo)
            end = int(hi) if hi else size - 1
            end = min(end, size - 1)
            if start > end or start >= size:
                return None
            return (start, end)
        except ValueError:
            return None

    def listing(self, fs: str):
        entries = []
        for name in sorted(os.listdir(fs)):
            p = os.path.join(fs, name)
            if os.path.isfile(p):
                entries.append((name, os.path.getsize(p)))
            elif os.path.isdir(p):
                entries.append((name + "/", os.path.getsize(p)))
        rows = "".join(
            '<tr><td><a href="%s">%s</a></td><td align="right">%d</td></tr>\n'
            % (html.escape(posixpath.basename(n)), html.escape(n), sz) for n, sz in entries)
        body = ("<html><head><title>lab mirror: %s</title></head><body>"
               "<h3>lab model mirror — %s</h3><table border=\"0\" cellpadding=\"3\">\n%s</table></body></html>"
               % (html.escape(os.path.basename(fs)), html.escape(fs), rows)).encode()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, format, *args):
        sys.stderr.write("%s %s\n" % (self.address_string(), format % args))
        sys.stderr.flush()


def main():
    global ROOT
    if len(sys.argv) != 3:
        print(__doc__, file=sys.stderr)
        sys.exit(2)
    ROOT = os.path.abspath(sys.argv[1])
    port = int(sys.argv[2])
    if not os.path.isdir(ROOT):
        print("not a directory: %s" % ROOT, file=sys.stderr)
        sys.exit(2)
    srv = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    print("serving %s on 0.0.0.0:%d" % (ROOT, port), flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
