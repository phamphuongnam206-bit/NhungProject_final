"""Mở sa_ban.html qua http://localhost:8000 để chạy trên máy (Web Bluetooth/Web Serial cần localhost hoặc https).
Chạy: python3 tools/web/serve.py  (Ctrl+C để dừng). Dùng Chrome hoặc Edge."""
import functools
import http.server
import pathlib
import socketserver
import webbrowser

DIR = pathlib.Path(__file__).resolve().parent
PORT = 8000


class Server(socketserver.TCPServer):
    allow_reuse_address = True


class NoCache(http.server.SimpleHTTPRequestHandler):
    """Always send the file from disk: after a code change, a normal reload shows the new page."""

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()


if __name__ == "__main__":
    handler = functools.partial(NoCache, directory=str(DIR))
    url = f"http://localhost:{PORT}/sa_ban.html"
    try:
        httpd = Server(("127.0.0.1", PORT), handler)
    except OSError:  # port busy: a serve.py from earlier is still running and serves this folder
        print(f"Cong {PORT} dang co server chay san (serve.py cu). Mo {url}")
        print(f"Muon tat server cu: lsof -ti tcp:{PORT} | xargs kill")
        webbrowser.open(url)
        raise SystemExit(0)
    with httpd:
        print("Mo", url, "(Ctrl+C de dung)", flush=True)
        webbrowser.open(url)
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass
