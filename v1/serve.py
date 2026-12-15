"""serve.py [port]: static server for the HomeEgo-1K bundle on 127.0.0.1 with HTTP Range support (video seeking needs it; python -m http.server has none)."""
import os, sys, re, http.server, socketserver
class H(http.server.SimpleHTTPRequestHandler):
    extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map, ".ktx2": "image/ktx2", ".wasm": "application/wasm", ".mp4": "video/mp4", ".js": "text/javascript"}
    def send_head(self):
        rng = self.headers.get("Range"); path = self.translate_path(self.path)
        m = re.match(r"bytes=(\d*)-(\d*)$", rng or "")
        if not m or not os.path.isfile(path): return super().send_head()
        size = os.path.getsize(path); a, b = m.groups()
        start, end = (int(a), int(b) if b else size - 1) if a else (size - int(b), size - 1)
        if start >= size: self.send_error(416); return None
        end = min(end, size - 1); f = open(path, "rb"); f.seek(start)
        self.send_response(206); self.send_header("Content-Type", self.guess_type(path)); self.send_header("Accept-Ranges", "bytes")
        self.send_header("Content-Range", f"bytes {start}-{end}/{size}"); self.send_header("Content-Length", str(end - start + 1)); self.end_headers()
        self._left = end - start + 1; return f
    def copyfile(self, src, dst):
        n = getattr(self, "_left", None)
        if n is None: return super().copyfile(src, dst)
        while n > 0:
            buf = src.read(min(1 << 20, n))
            if not buf: break
            dst.write(buf); n -= len(buf)
        self._left = None
    def end_headers(self):
        if not self.headers.get("Range"): self.send_header("Accept-Ranges", "bytes")
        super().end_headers()
class S(socketserver.ThreadingMixIn, http.server.HTTPServer): daemon_threads = True
if __name__ == "__main__":
    os.chdir(os.path.dirname(os.path.abspath(__file__))); S(("127.0.0.1", int(sys.argv[1]) if len(sys.argv) > 1 else 8000), H).serve_forever()
