"""A local viewer for a built design: click a face or a subsystem, get its stable ID back."""

from __future__ import annotations

from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from tcad.pipeline import BUILD_DIR

_SERVED = {"/model.glb": "model/gltf-binary", "/entities.json": "application/json", "/report.json": "application/json"}


def make_server(root: Path, port: int) -> ThreadingHTTPServer:
    build = root.resolve() / BUILD_DIR
    page = (
        (Path(__file__).parent / "templates" / "viewer.html")
        .read_text(encoding="utf-8")
        .replace("__DESIGN_DIRECTORY__", root.as_posix())
        .encode("utf-8")
    )

    class Handler(BaseHTTPRequestHandler):
        def _respond(self, body: bool) -> None:
            path = self.path.split("?", 1)[0]
            if path == "/":
                content, kind, tag = page, "text/html; charset=utf-8", None
            elif path in _SERVED and (build / path[1:]).is_file():
                target = build / path[1:]
                stat = target.stat()
                content, kind, tag = target.read_bytes(), _SERVED[path], f'"{stat.st_mtime_ns}-{stat.st_size}"'
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(content)))
            self.send_header("Cache-Control", "no-store")
            if tag:
                self.send_header("ETag", tag)
            self.end_headers()
            if body:
                self.wfile.write(content)

        def do_GET(self) -> None:  # noqa: N802 - http.server's naming
            self._respond(body=True)

        def do_HEAD(self) -> None:  # noqa: N802
            self._respond(body=False)

        def log_message(self, format: str, *args: object) -> None:  # noqa: A002
            pass

    # Loopback only: the page is a development tool, not something to expose on a network.
    return ThreadingHTTPServer(("127.0.0.1", port), Handler)
