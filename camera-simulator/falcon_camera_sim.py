#!/usr/bin/env python3
"""
Creality Falcon A1 Pro camera simulator.

- Lists all *.jpg files in the images folder next to this script (or --dir).
- GET /media/getCapturePhoto  -> returns the image the pointer is currently at
- GET /                       -> control page (modes, next/previous, thumbnails)

Modes:
  sequential : every request returns the next image (starts over at the end)
  double     : every image is returned twice, then the next one
  manual     : the pointer only moves with the buttons or a click on a thumbnail

The pointer always indicates the image that the *next* request gets.
"""
import argparse
import threading
import time
from pathlib import Path

from flask import Flask, Response, abort, jsonify, request, send_file

app = Flask(__name__)

DEFAULT_IMAGE_DIR = Path(__file__).resolve().parent / "images"

MODES = {
    "sequential": {"label": "Next image on every request", "repeat": 1},
    "double": {"label": "Every image twice, then the next", "repeat": 2},
    "manual": {"label": "Manual (next / previous)", "repeat": None},
}


class State:
    def __init__(self, directory: Path):
        self.dir = directory
        self.lock = threading.Lock()
        self.files: list[Path] = []
        self.index = 0          # pointer: next image to return
        self.hits = 0           # times the current image was returned (double mode)
        self.mode = "sequential"
        self.served_total = 0
        self.last_served = None  # index of the last returned image
        self.last_served_at = None
        self.rescan()

    def rescan(self):
        """Read the folder again. The caller must hold the lock (except in __init__)."""
        self.files = sorted(
            p for p in self.dir.iterdir()
            if p.is_file() and p.suffix.lower() in (".jpg", ".jpeg")
        )
        self.index = 0
        self.hits = 0
        self.last_served = None

    def snapshot(self):
        return {
            "files": [p.name for p in self.files],
            "index": self.index,
            "hits": self.hits,
            "mode": self.mode,
            "modes": {k: v["label"] for k, v in MODES.items()},
            "served_total": self.served_total,
            "last_served": self.last_served,
            "last_served_at": self.last_served_at,
        }


state: State = None  # set in main()


# --------------------------------------------------------------------------
# Camera endpoint
# --------------------------------------------------------------------------
def _no_cache(resp):
    resp.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
    resp.headers["Pragma"] = "no-cache"
    return resp


@app.route("/media/getCapturePhoto")
def get_capture_photo():
    with state.lock:
        if not state.files:
            abort(404, "No jpg files found")
        idx = state.index
        path = state.files[idx]

        state.served_total += 1
        state.last_served = idx
        state.last_served_at = time.time()

        repeat = MODES[state.mode]["repeat"]
        if repeat is not None:
            state.hits += 1
            if state.hits >= repeat:
                state.hits = 0
                state.index = (idx + 1) % len(state.files)

    resp = send_file(path, mimetype="image/jpeg", conditional=False, max_age=0)
    return _no_cache(resp)


# --------------------------------------------------------------------------
# Images for the thumbnails (does not touch the pointer)
# --------------------------------------------------------------------------
@app.route("/image/<int:i>")
def image(i):
    with state.lock:
        if not (0 <= i < len(state.files)):
            abort(404)
        path = state.files[i]
    return send_file(path, mimetype="image/jpeg", max_age=60)


# --------------------------------------------------------------------------
# Control API
# --------------------------------------------------------------------------
@app.route("/api/state")
def api_state():
    with state.lock:
        return _no_cache(jsonify(state.snapshot()))


@app.route("/api/mode", methods=["POST"])
def api_mode():
    mode = (request.get_json(silent=True) or {}).get("mode")
    if mode not in MODES:
        abort(400, "Unknown mode")
    with state.lock:
        state.mode = mode
        state.hits = 0
        return jsonify(state.snapshot())


@app.route("/api/next", methods=["POST"])
def api_next():
    with state.lock:
        if state.files:
            state.index = (state.index + 1) % len(state.files)
            state.hits = 0
        return jsonify(state.snapshot())


@app.route("/api/prev", methods=["POST"])
def api_prev():
    with state.lock:
        if state.files:
            state.index = (state.index - 1) % len(state.files)
            state.hits = 0
        return jsonify(state.snapshot())


@app.route("/api/select", methods=["POST"])
def api_select():
    i = (request.get_json(silent=True) or {}).get("index")
    with state.lock:
        if not isinstance(i, int) or not (0 <= i < len(state.files)):
            abort(400, "Invalid index")
        state.index = i
        state.hits = 0
        return jsonify(state.snapshot())


@app.route("/api/rescan", methods=["POST"])
def api_rescan():
    with state.lock:
        state.rescan()
        return jsonify(state.snapshot())


# --------------------------------------------------------------------------
# Control page
# --------------------------------------------------------------------------
PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Falcon camera simulator</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
  :root { color-scheme: light dark; --accent: #2b7de9; }
  body { font-family: system-ui, sans-serif; margin: 0; padding: 1.2rem; max-width: 1200px; margin-inline: auto; }
  h1 { font-size: 1.3rem; margin: 0 0 .2rem; }
  .sub { opacity: .7; margin-bottom: 1rem; font-size: .9rem; }
  .panel { border: 1px solid #8884; border-radius: 8px; padding: .8rem 1rem; margin-bottom: 1rem; }
  .modes label { display: block; padding: .25rem 0; cursor: pointer; }
  .buttons { display: flex; gap: .5rem; flex-wrap: wrap; margin-top: .6rem; }
  button { font: inherit; padding: .45rem 1rem; border-radius: 6px; border: 1px solid #8886; cursor: pointer; background: #8881; }
  button:hover { background: #8883; }
  .status { font-variant-numeric: tabular-nums; font-size: .9rem; opacity: .85; margin-top: .6rem; }
  #grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(150px, 1fr)); gap: 10px; }
  .thumb { position: relative; border: 4px solid transparent; border-radius: 6px; cursor: pointer; overflow: hidden; background: #8882; }
  .thumb img { display: block; width: 100%; aspect-ratio: 4 / 3; object-fit: cover; }
  .thumb .cap { font-size: .7rem; padding: 2px 4px; white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .thumb.active { border-color: var(--accent); box-shadow: 0 0 0 2px var(--accent) inset; }
  .thumb .badge { position: absolute; top: 4px; left: 4px; background: #000a; color: #fff; font-size: .7rem; padding: 1px 6px; border-radius: 10px; }
  .thumb .badge.next { background: var(--accent); }
  .thumb.last:not(.active) { border-color: #e9a22b; }
</style>
</head>
<body>
<h1>Falcon A1 Pro camera simulator</h1>
<div class="sub">Endpoint: <code>/media/getCapturePhoto</code></div>

<div class="panel">
  <div class="modes" id="modes"></div>
  <div class="buttons">
    <button id="prev">&laquo; Previous</button>
    <button id="next">Next &raquo;</button>
    <button id="rescan">Reload folder</button>
  </div>
  <div class="status" id="status"></div>
</div>

<div id="grid"></div>

<script>
let current = null;      // last state
let builtFor = null;     // file names the grid was built for

async function api(path, body) {
  const r = await fetch(path, {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(body || {})
  });
  if (r.ok) render(await r.json());
}

function buildModes(s) {
  const box = document.getElementById('modes');
  if (box.dataset.built) return;
  box.dataset.built = '1';
  for (const [key, label] of Object.entries(s.modes)) {
    const l = document.createElement('label');
    const r = document.createElement('input');
    r.type = 'radio'; r.name = 'mode'; r.value = key;
    r.onchange = () => api('/api/mode', {mode: key});
    l.append(r, ' ' + label);
    box.append(l);
  }
}

function buildGrid(s) {
  const grid = document.getElementById('grid');
  grid.innerHTML = '';
  s.files.forEach((name, i) => {
    const d = document.createElement('div');
    d.className = 'thumb'; d.dataset.i = i; d.title = name;
    const img = document.createElement('img');
    img.loading = 'lazy'; img.src = '/image/' + i;
    const cap = document.createElement('div');
    cap.className = 'cap'; cap.textContent = (i + 1) + '. ' + name;
    d.append(img, cap);
    d.onclick = () => api('/api/select', {index: i});
    grid.append(d);
  });
  builtFor = JSON.stringify(s.files);
}

function render(s) {
  current = s;
  buildModes(s);
  if (builtFor !== JSON.stringify(s.files)) buildGrid(s);

  document.querySelectorAll('input[name=mode]').forEach(r => r.checked = (r.value === s.mode));

  document.querySelectorAll('.thumb').forEach(d => {
    const i = Number(d.dataset.i);
    d.classList.toggle('active', i === s.index);
    d.classList.toggle('last', i === s.last_served);
    d.querySelectorAll('.badge').forEach(b => b.remove());
    if (i === s.index) {
      const b = document.createElement('span');
      b.className = 'badge next'; b.textContent = 'next';
      d.append(b);
    } else if (i === s.last_served) {
      const b = document.createElement('span');
      b.className = 'badge'; b.textContent = 'last';
      d.append(b);
    }
  });

  const ago = s.last_served_at ? ((Date.now() / 1000 - s.last_served_at).toFixed(1) + ' s ago') : '-';
  document.getElementById('status').textContent =
    s.files.length + ' images | next: ' + (s.files.length ? (s.index + 1) + ' (' + s.files[s.index] + ')' : '-') +
    (s.mode === 'double' ? ' | repeat ' + s.hits + '/2' : '') +
    ' | served: ' + s.served_total + ' | last request: ' + ago;
}

document.getElementById('next').onclick = () => api('/api/next', {});
document.getElementById('prev').onclick = () => api('/api/prev', {});
document.getElementById('rescan').onclick = () => api('/api/rescan', {});

async function poll() {
  try {
    const r = await fetch('/api/state');
    if (r.ok) render(await r.json());
  } catch (e) {}
}
poll();
setInterval(poll, 500);
</script>
</body>
</html>
"""


@app.route("/")
def index():
    return Response(PAGE, mimetype="text/html")


def main():
    global state
    ap = argparse.ArgumentParser(description="Creality Falcon A1 Pro camera simulator")
    ap.add_argument(
        "--dir",
        default=DEFAULT_IMAGE_DIR,
        help="folder with *.jpg files (default: images next to this script)",
    )
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8080)
    args = ap.parse_args()

    state = State(Path(args.dir).resolve())
    print(f"{len(state.files)} jpg files loaded from {state.dir}")
    print(f"Control: http://{args.host}:{args.port}/")
    print(f"Camera:  http://{args.host}:{args.port}/media/getCapturePhoto")
    app.run(host=args.host, port=args.port, threaded=True, debug=False)


if __name__ == "__main__":
    main()
