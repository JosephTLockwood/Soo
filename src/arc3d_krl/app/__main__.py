"""Start the ARC3D app.

  python -m arc3d_krl.app            desktop window (default)
  python -m arc3d_krl.app --browser  same server, opened in the default browser
  python -m arc3d_krl.app --dev      API on 127.0.0.1:8765 with token "dev", for Vite dev
"""

from __future__ import annotations

import argparse
import secrets
import socket
import sys
import threading
import time
import webbrowser

from .. import packs
from .session import Session, default_settings_path, resource_root


def _redirect_missing_streams() -> None:
    # A windowed PyInstaller build has no console: sys.stdout/stderr are None,
    # which breaks uvicorn's logging. Send them to a log file instead.
    if sys.stdout is None or sys.stderr is None:
        log = default_settings_path().with_name("app.log")
        log.parent.mkdir(parents=True, exist_ok=True)
        stream = open(log, "a", encoding="utf-8", buffering=1)
        sys.stdout = sys.stdout or stream
        sys.stderr = sys.stderr or stream


def _static_dir():
    root = resource_root()
    for candidate in (root / "frontend_dist", root / "frontend" / "dist"):
        if (candidate / "index.html").is_file():
            return candidate
    return None


def main(argv: list[str] | None = None) -> int:
    _redirect_missing_streams()
    parser = argparse.ArgumentParser(prog="arc3d-app")
    parser.add_argument("--dev", action="store_true", help="API only on a fixed port with token 'dev'")
    parser.add_argument("--browser", action="store_true", help="open in the default browser instead of a window")
    parser.add_argument("--port", type=int, default=None)
    args = parser.parse_args(argv)

    import uvicorn

    from .desktop import WebviewDesktop
    from .server import create_app

    desktop = None if (args.dev or args.browser) else WebviewDesktop()
    token = "dev" if args.dev else secrets.token_urlsafe(24)
    session = Session(settings_path=default_settings_path(), library_dir=packs.default_library_dir())
    app = create_app(session, token, desktop, _static_dir())

    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.bind(("127.0.0.1", args.port if args.port is not None else (8765 if args.dev else 0)))
    port = sock.getsockname()[1]
    server = uvicorn.Server(uvicorn.Config(app, log_level="info" if args.dev else "warning"))
    url = f"http://127.0.0.1:{port}/?t={token}"

    if args.dev:
        print(f"ARC3D API (dev) on http://127.0.0.1:{port}  token=dev")
        server.run(sockets=[sock])
        return 0

    thread = threading.Thread(target=server.run, kwargs={"sockets": [sock]}, daemon=True)
    thread.start()
    deadline = time.monotonic() + 15
    while not server.started and thread.is_alive() and time.monotonic() < deadline:
        time.sleep(0.05)
    if not server.started:
        print("ARC3D: the local server did not start", file=sys.stderr)
        return 1

    if args.browser:
        print(f"ARC3D running at {url}  (Ctrl+C to stop)")
        webbrowser.open(url)
        try:
            thread.join()
        except KeyboardInterrupt:
            server.should_exit = True
        return 0

    import webview

    desktop.window = webview.create_window(
        "Soo",
        url,
        width=1440,
        height=900,
        min_size=(1280, 800),
        background_color="#111315",
        text_select=True,
    )
    webview.start()
    server.should_exit = True
    thread.join(timeout=5)
    return 0


if __name__ == "__main__":
    sys.exit(main())
