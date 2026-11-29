#!/usr/bin/env python3
"""View real six-tunnel acceptance recordings on a local-only HTTP server.

Usage: python3 tools/view_tunnel_replays.py runs/six_tunnels --port 8877
The viewer uses the arena geometry embedded in each original replay and the
physical samples in trajectory.jsonl. It never reconstructs robot movement.
"""
from __future__ import annotations

import argparse
import functools
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import shutil
from urllib.parse import parse_qs, quote, urlsplit


VIEWER = Path(__file__).resolve().parent / "arena" / "replay_viewer.html"


def within(path: Path, root: Path) -> bool:
    """Resolved paths must remain in the selected suite (including symlinks)."""
    try:
        path.resolve().relative_to(root)
        return True
    except ValueError:
        return False


class Suite:
    def __init__(self, root: Path):
        self.root = root.resolve(strict=True)
        if not self.root.is_dir():
            raise ValueError("suite must be a directory")

    def cases(self) -> dict[str, Path]:
        result = {}
        for marker in sorted(self.root.rglob("case.json")):
            folder = marker.parent
            files = (marker, folder / "trajectory.jsonl", folder / "replay.json")
            if all(within(p, self.root) and p.is_file() for p in files):
                result[folder.relative_to(self.root).as_posix()] = folder
        return result

    def folder(self, case_id: str) -> Path:
        # Membership, rather than joining the request path, prevents traversal.
        try:
            return self.cases()[case_id]
        except KeyError as exc:
            raise FileNotFoundError("unknown recording") from exc

    def load(self, folder: Path, name: str):
        path = folder / name
        if not within(path, self.root):
            raise FileNotFoundError("recording escapes suite")
        return json.loads(path.read_text(encoding="utf-8"))

    def index(self):
        cases = []
        for case_id, folder in self.cases().items():
            try:
                case = self.load(folder, "case.json")
                try:
                    validation = self.load(folder, "validation.json")
                except FileNotFoundError:
                    validation = {}
                cases.append(dict(id=case_id, tunnel=case.get("tunnel_name", folder.name),
                                  index=case.get("tunnel_index"), team=case.get("team"),
                                  direction=case.get("direction"), passed=validation.get("passed"),
                                  duration=case.get("final_time_s"), error=case.get("error"),
                                  replay_url="/case/replay.json?case=" + quote(case_id, safe="")))
            except (OSError, ValueError, TypeError):
                # An unfinished worker may still be writing its case metadata.
                continue
        return dict(suite=self.root.name, cases=cases)

    def detail(self, case_id: str):
        folder = self.folder(case_id)
        case = self.load(folder, "case.json")
        try:
            validation = self.load(folder, "validation.json")
        except FileNotFoundError:
            validation = {}
        path = folder / "trajectory.jsonl"
        if not within(path, self.root):
            raise FileNotFoundError("recording escapes suite")
        rows = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]
        if not rows:
            raise ValueError("recording has no physical trajectory")
        for row in rows:
            if (not isinstance(row.get("time"), (int, float)) or not math.isfinite(row["time"])
                    or len(row.get("position", [])) != 2
                    or not all(isinstance(x, (int, float)) and math.isfinite(x) for x in row["position"])):
                raise ValueError("invalid physical trajectory sample")
        replay = self.load(folder, "replay.json")
        static = replay.get("static") or next(iter(replay.get("frames", [])), {})
        arena = static.get("arena")
        if not isinstance(arena, dict):
            raise ValueError("original replay has no immutable arena geometry")
        return dict(id=case_id, case=case, validation=validation, trajectory=rows, arena=arena,
                    metadata=replay.get("metadata", {}), map_source="original replay.json / arena",
                    replay_url="/case/replay.json?case=" + quote(case_id, safe=""))


class Handler(BaseHTTPRequestHandler):
    def __init__(self, *args, suite: Suite, **kwargs):
        self.suite = suite
        super().__init__(*args, **kwargs)

    def log_message(self, fmt, *args):
        # No browser query strings or local filesystem paths in routine logs.
        print(f"{self.client_address[0]} {fmt % args}", flush=True)

    def send_bytes(self, data: bytes, content_type: str, status=HTTPStatus.OK):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; object-src 'none'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(data)

    def send_json(self, value, status=HTTPStatus.OK):
        self.send_bytes(json.dumps(value, ensure_ascii=False, allow_nan=False,
                                   separators=(",", ":")).encode(), "application/json; charset=utf-8", status)

    def do_GET(self):
        request = urlsplit(self.path)
        # Reject web-page DNS rebinding; this service only has a loopback address.
        host = self.headers.get("Host", "").split(":", 1)[0].lower()
        if host not in ("127.0.0.1", "localhost"):
            self.send_json(dict(error="loopback host required"), HTTPStatus.FORBIDDEN)
            return
        try:
            if request.path in ("/", "/index.html"):
                self.send_bytes(VIEWER.read_bytes(), "text/html; charset=utf-8")
            elif request.path == "/api/cases":
                self.send_json(self.suite.index())
            elif request.path in ("/api/case", "/case/replay.json"):
                args = parse_qs(request.query, strict_parsing=True)
                if set(args) != {"case"} or len(args["case"]) != 1:
                    raise ValueError("one case id is required")
                case_id = args["case"][0]
                if request.path == "/api/case":
                    self.send_json(self.suite.detail(case_id))
                else:
                    path = self.suite.folder(case_id) / "replay.json"
                    if not within(path, self.suite.root):
                        raise FileNotFoundError("recording escapes suite")
                    # Open first; Content-Length describes this exact file handle.
                    with path.open("rb") as stream:
                        self.send_response(HTTPStatus.OK)
                        self.send_header("Content-Type", "application/json")
                        self.send_header("Content-Length", str(path.stat().st_size))
                        self.send_header("Content-Disposition", "attachment; filename=replay.json")
                        self.send_header("X-Content-Type-Options", "nosniff")
                        self.end_headers()
                        shutil.copyfileobj(stream, self.wfile)
            else:
                self.send_json(dict(error="not found"), HTTPStatus.NOT_FOUND)
        except (FileNotFoundError, KeyError):
            self.send_json(dict(error="recording not found"), HTTPStatus.NOT_FOUND)
        except (ValueError, TypeError):
            self.send_json(dict(error="recording is incomplete or invalid"), HTTPStatus.BAD_REQUEST)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except OSError:
            self.send_json(dict(error="recording could not be read"), HTTPStatus.INTERNAL_SERVER_ERROR)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("suite", type=Path, help="output folder from run_tunnel_suite.py")
    parser.add_argument("--port", type=int, default=8877)
    args = parser.parse_args()
    if not 0 <= args.port <= 65535:
        parser.error("port must be between 0 and 65535")
    try:
        suite = Suite(args.suite)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    server = ThreadingHTTPServer(("127.0.0.1", args.port), functools.partial(Handler, suite=suite))
    print(f"BBT tunnel replays: http://127.0.0.1:{server.server_port}/", flush=True)
    print(f"Suite: {suite.root}; {len(suite.cases())} complete recordings. Ctrl+C to stop.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
