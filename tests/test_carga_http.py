import importlib.util
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import unittest


def module():
    spec = importlib.util.spec_from_file_location("load_tool", Path("tools/carga_http.py"))
    result = importlib.util.module_from_spec(spec); spec.loader.exec_module(result); return result


class Handler(BaseHTTPRequestHandler):
    def do_GET(self): self.send_response(200); self.end_headers(); self.wfile.write(b"ok")
    def log_message(self, *_): pass


class LoadTests(unittest.TestCase):
    def test_accepts_local_server_and_refuses_network_targets(self):
        tool = module(); server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        thread = threading.Thread(target=server.serve_forever); thread.start()
        try:
            report = tool.run_load("127.0.0.1", server.server_port, "/", requests=3, workers=2)
            self.assertEqual(report["ok"], 3)
            with self.assertRaises(ValueError): tool.request_once("example.com", 80, "/")
        finally:
            server.shutdown(); thread.join(); server.server_close()
