#!/usr/bin/env python3
"""Serve the CopTrans history workspace on this computer."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
from secrets import compare_digest, token_urlsafe
from threading import RLock
from urllib.parse import parse_qs, urlsplit

from archive import ArchiveIndex, PROJECT
from replay import map_payload, run_detail


STATIC = Path(__file__).resolve().with_name("static")
ASSETS = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"),
          "/mtcg": ("mtcg.html", "text/html"), "/mtcg.js": ("mtcg.js", "text/javascript"),
          "/replay.js": ("replay.js", "text/javascript"), "/styles.css": ("styles.css", "text/css")}


class HistoryServer(ThreadingHTTPServer):
    def __init__(self, port, roots):
        self.index = ArchiveIndex(roots)
        self.lock = RLock()
        self.loaded = False
        self.token = token_urlsafe(24)
        super().__init__(("127.0.0.1", port), HistoryHandler)

    def catalog(self, refresh=False):
        with self.lock:
            if not self.loaded or refresh:
                self.index.scan()
                self.loaded = True
            return self.index

    @property
    def allowed_hosts(self):
        return (f"127.0.0.1:{self.server_port}", f"localhost:{self.server_port}")


class HistoryHandler(BaseHTTPRequestHandler):
    def log_request(self, code="-", size="-"):
        if str(code) not in ("200", "204"):
            super().log_request(code, size)

    def send(self, content, mime, status=200):
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; "
                         "img-src 'self' data:; object-src 'none'; frame-ancestors 'none'; base-uri 'none'")
        self.end_headers()
        self.wfile.write(content)

    def json(self, content, status=200):
        self.send(json.dumps(content, ensure_ascii=False, allow_nan=False, default=str).encode(),
                  "application/json; charset=utf-8", status)

    def host_ok(self):
        return self.headers.get("Host") in self.server.allowed_hosts

    def do_GET(self):
        if not self.host_ok():
            self.json({"error": "请从本机地址打开工具"}, 403)
            return
        route = urlsplit(self.path)
        try:
            self.get(route)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except (OSError, EOFError, ValueError, TypeError) as error:
            self.json({"error": str(error)}, 422)

    def get(self, route):
        if route.path in ASSETS:
            name, mime = ASSETS[route.path]
            self.send((STATIC / name).read_bytes(), mime + "; charset=utf-8")
            return
        if route.path == "/api/mtcg":
            archives = sorted({path for root in self.server.index.roots
                               for path in (root.parent / "experiments").glob("*/mtcg-p[0-9]*.json")})
            chosen = parse_qs(route.query).get("report", [None])[0]
            if chosen:
                archives = [p for p in archives if p.parent.name+"/"+p.stem==chosen]
            if not archives:
                self.json({"error": "所选归档目录没有 MTCG 区段实验"}, 404)
            else:
                self.json(json.loads(archives[-1].read_text()))
            return
        if route.path == "/api/index":
            refresh = parse_qs(route.query).get("refresh") == ["1"]
            index = self.server.catalog(refresh)
            self.json(dict(index.payload(), token=self.server.token))
            return
        pieces = route.path.strip("/").split("/")
        if len(pieces) == 3 and pieces[0] == "api":
            _, category, identifier = pieces
            index = self.server.catalog()
            if category in ("run", "map", "metrics"):
                run = index.runs.get(identifier)
                if run is not None:
                    if category in ("run", "metrics"):
                        self.json(run_detail(run, full=category == "run"))
                    else:
                        _, image = map_payload(run)
                        if image:
                            self.send(image, "image/png")
                        else:
                            self.json({"error": "没有归档地图"}, 404)
                    return
            if category == "batch":
                batch = next((one for one in index.batches() if one["id"] == identifier), None)
                if batch is not None:
                    self.json(dict(batch, rows={case: run_detail(index.runs[key], full=False)
                                              for case, key in batch["members"].items()}))
                    return
        self.json({"error": "未找到该记录"}, 404)

    def do_POST(self):
        if not self.host_ok() or self.headers.get("Origin") != f"http://{self.headers['Host']}" or not compare_digest(
            self.headers.get("X-CopTrans-Token", "").encode(), self.server.token.encode()
        ):
            self.json({"error": "请在本地页面内提交备注"}, 403)
            return
        parts = urlsplit(self.path).path.strip("/").split("/")
        if len(parts) != 3 or parts[:2] != ["api", "notes"]:
            self.json({"error": "未找到该记录"}, 404)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 32000:
                raise ValueError("备注内容大小无效")
            note = json.loads(self.rfile.read(length))
            title, summary = note.get("title", ""), note.get("summary", "")
            if not isinstance(title, str) or not isinstance(summary, str) or len(title) > 180 or len(summary) > 4000:
                raise ValueError("优化项目最多 180 字，改动摘要最多 4000 字")
            with self.server.lock:
                index = self.server.catalog()
                run = index.runs.get(parts[2])
                if run is None:
                    self.json({"error": "该记录已移出当前目录"}, 404)
                    return
                index.annotate(run, title.strip(), summary.strip())
                self.json({"saved": True})
        except (OSError, AttributeError, ValueError) as error:
            self.json({"error": str(error)}, 422)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", type=Path, action="append", metavar="DIRECTORY",
                     help="实验根目录，可重复使用以加载多个目录")
    cli.add_argument("--port", type=int, default=8765, help="本地端口，默认 8765")
    args = cli.parse_args()
    roots = args.root or [Path(os.environ.get("COPTRANS_RUN_ROOT") or PROJECT / "reports/runs")]
    if any(not folder.expanduser().is_dir() for folder in roots):
        cli.error("请指定存在的实验归档目录")
    try:
        with HistoryServer(args.port, roots) as server:
            print(f"CopTrans 测试历史  http://127.0.0.1:{server.server_port}", flush=True)
            for directory in server.index.roots:
                print(directory, flush=True)
            server.serve_forever()
    except KeyboardInterrupt:
        return
    except OSError as error:
        cli.error(str(error))


if __name__ == "__main__":
    main()
