# Author: Adam Oubtrou
import argparse
import logging
import os
import threading
import webbrowser
from pathlib import Path
from urllib.parse import urlsplit

from flask import Flask, abort, redirect, request

import belt_control

BASE = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1", help="use 0.0.0.0 to open it to your LAN (no password!)")
    ap.add_argument("--port", type=int, default=5001)
    ap.add_argument("--demo", action="store_true", help="simulated boards, never contacts the real ESP32s")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()
    os.chdir(BASE)
    logging.getLogger("werkzeug").setLevel(logging.WARNING)

    local_only = args.host in ("127.0.0.1", "localhost", "::1")
    app = Flask(__name__)
    app.register_blueprint(belt_control.init(demo=args.demo, monitor=False))

    @app.before_request
    def guard():
        if local_only and urlsplit("//" + request.host).hostname not in ("localhost", "127.0.0.1", "::1"):
            abort(403)

    @app.route("/")
    def index():
        return redirect("/belts")

    if not local_only:
        print("WARNING: reachable from your network, and there is no login. Anyone who can open this page "
              "can change the belt speeds.")
    url = f"http://{'127.0.0.1' if args.host == '0.0.0.0' else args.host}:{args.port}/belts"
    print(f"\nBelt control running at {url}   (Ctrl+C to stop)\n")
    if not args.no_browser:
        threading.Timer(1.5, lambda: webbrowser.open(url)).start()
    app.run(host=args.host, port=args.port, threaded=True, debug=False)


if __name__ == "__main__":
    main()
