# Copyright (c) 2026 Carnegie Mellon University
# SPDX-License-Identifier: BSD-3-Clause-Clear
"""Starter HTTP server for an example two-input linear model."""

import json
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


def predict(features):
    """Replace this with your model's prediction. Load weights once at startup."""
    return 2 * features[0] - features[1] + 0.5


class Handler(BaseHTTPRequestHandler):
    def send_json(self, status, value):
        body = json.dumps(value).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/health":
            self.send_json(200, {"status": "ready"})
        else:
            self.send_json(404, {"error": "unknown route"})

    def do_POST(self):
        if self.path != "/predict":
            self.send_json(404, {"error": "unknown route"})
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 4096:
                raise ValueError
            request = json.loads(self.rfile.read(length))
            features = request["features"]
            if (not isinstance(features, list) or len(features) != 2
                    or any(type(v) not in (int, float) or not math.isfinite(v) for v in features)):
                raise ValueError
            result = predict(features)
            if not math.isfinite(result):
                raise ValueError
        except (ValueError, OverflowError, TypeError, KeyError):
            self.send_json(400, {"error": "expected two finite numbers in features"})
            return
        self.send_json(200, {"prediction": result})


if __name__ == "__main__":
    ThreadingHTTPServer(("0.0.0.0", 8000), Handler).serve_forever()
