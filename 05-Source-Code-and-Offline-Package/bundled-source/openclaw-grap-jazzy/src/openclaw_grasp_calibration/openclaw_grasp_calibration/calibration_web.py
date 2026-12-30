"""Serve the local page and hand exactly one action per prompt to the workflow."""

import hmac
import json
import os
import re
import secrets
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Condition


def _load_operator_key():
    state_home = Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local" / "state")
    key_path = state_home / "openclaw-grasp" / "calibration.key"
    try:
        key = key_path.read_text(encoding="ascii")
    except FileNotFoundError:
        key_path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        with TemporaryDirectory(dir=key_path.parent) as directory:
            staged_key = Path(directory) / key_path.name
            staged_key.write_text(secrets.token_urlsafe(24), encoding="ascii")
            staged_key.chmod(0o600)
            # Publish the complete key once, even if two sessions start together.
            try:
                os.link(staged_key, key_path)
            except FileExistsError:
                pass
        key = key_path.read_text(encoding="ascii")
    if re.fullmatch(r"[A-Za-z0-9_-]{32}", key) is None:
        raise ValueError(f"Invalid calibration operator key file: {key_path}")
    return key


def valid_probe_length_mm(value):
    return type(value) in (int, float) and 0 < value <= 1000


class CalibrationWeb(ThreadingHTTPServer):
    def __init__(self, page, port=8080):
        self.operator_key = _load_operator_key()
        self._page = page
        self._changed = Condition()
        self._preview = None
        self._preview_at = 0.0
        self._frozen = None
        self._pending = None
        self._state = {"title": "Starting calibration", "actions": [], "frame": None}
        super().__init__(("0.0.0.0", port), CalibrationRequest)

    def publish(self, *, title, actions=(), frame=None, jpeg=None, **details):
        with self._changed:
            self._frozen = jpeg
            self._state = {
                "revision": secrets.token_urlsafe(16),
                "title": title,
                "actions": actions,
                "frame": frame,
                **details,
            }

    def wait_action(self, running):
        with self._changed:
            while self._pending is None:
                if not running():
                    raise KeyboardInterrupt
                self._changed.wait(0.25)
            action = self._pending
            self._pending = None
            return action

    def set_preview(self, jpeg):
        with self._changed:
            self._preview = jpeg
            self._preview_at = time.monotonic()

    def _preview_is_fresh(self):
        return self._preview is not None and time.monotonic() - self._preview_at < 2.0

    def state(self):
        with self._changed:
            return {**self._state, "preview_id": self._preview_at if self._preview_is_fresh() else None}

    def image(self, frozen_id=None):
        with self._changed:
            if frozen_id is None:
                return self._preview if self._preview_is_fresh() else None
            frame = self._state["frame"]
            return self._frozen if frame and frozen_id == frame["id"] else None

    def submit(self, command):
        with self._changed:
            state = self._state
            name = command.get("action")
            frame = state["frame"]
            if (command.get("revision") != state.get("revision")
                    or command.get("frame") != (frame["id"] if frame else None)
                    or not any(name == action["id"] for action in state["actions"])):
                return 409, "This step has changed. Use the current controls."
            if name == "select":
                x, y = command.get("x"), command.get("y")
                if (type(x) is not int or type(y) is not int
                        or not (0 <= x < frame["width"] and 0 <= y < frame["height"])):
                    return 400, "Click a pixel inside the frozen image."
            if name == "confirm_length" and not valid_probe_length_mm(command.get("tool_length_mm")):
                return 400, "Enter a value greater than 0 and at most 1000 mm."
            # Consume the prompt before acknowledging the request. Refreshes only read state.
            self._state = {**state, "actions": [], "busy": True}
            self._pending = command
            self._changed.notify()
            return 202, "Action accepted."


class CalibrationRequest(BaseHTTPRequestHandler):
    def setup(self):
        self.request.settimeout(5)
        super().setup()

    def log_message(self, _format, *_args):
        # The live preview is polled several times per second.
        pass

    def _send(self, code, content, mime):
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        self.wfile.write(content)

    def _json(self, code, value):
        self._send(code, json.dumps(value).encode(), "application/json")

    def do_GET(self):
        if self.path == "/":
            self._send(200, self.server._page, "text/html; charset=utf-8")
            return
        if self.path == "/api/state":
            self._json(200, self.server.state())
            return
        if self.path.partition("?")[0] == "/api/preview":
            image = self.server.image()
        elif self.path.startswith("/api/frozen/"):
            image = self.server.image(self.path.removeprefix("/api/frozen/"))
        else:
            image = None
        if image is None:
            self._json(404, {"message": "Image unavailable."})
        else:
            self._send(200, image, "image/jpeg")

    def do_POST(self):
        if self.path != "/api/action":
            self._json(404, {"message": "Action endpoint unavailable."})
            return
        key = self.headers.get("X-Calibration-Key", "").encode("utf-8")
        origin = self.headers.get("Origin")
        if ((origin and origin != f"http://{self.headers.get('Host')}")
                or not hmac.compare_digest(key, self.server.operator_key.encode())):
            self._json(403, {"message": "Open the full operator link from the IQ8 terminal."})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 2048:
                raise ValueError("Invalid action body length")
            command = json.loads(self.rfile.read(size))
            if not isinstance(command, dict):
                raise ValueError("Action must be a JSON object")
        except (ValueError, TimeoutError):
            self._json(400, {"message": "Invalid action request."})
            return
        code, message = self.server.submit(command)
        self._json(code, {"message": message})
