"""Tuning panel for the sorter.   python tune.py   (then it opens in your browser)

Edits config.json in this folder. Leave it open next to a running `python sorter.py run --port COM5`:
settings marked "live" take effect within a second, the rest on the next start. Uses only the Python
standard library. It listens on this computer only (127.0.0.1).
"""
import glob
import json
import os
import shutil
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "config.json")
PORT = 8765

try:
    sys.path.insert(0, HERE)
    from config import Config
    from dataclasses import asdict
    DEFAULTS = asdict(Config())
except Exception:                                  # still usable if config.py cannot be imported
    DEFAULTS = {}
try:
    from live import LIVE
except Exception:
    LIVE = set()

# values the parts were taught with. Changing these changes what every part measures.
TAUGHT = {"dark_ratio": 0.75, "bright_ratio": 1.22, "edge_grad": 0.02, "open_mm": 0.3, "close_mm": 1.6, "min_area_mm2": 25.0}

G_TIME, G_SPACE, G_BELT, G_SURE, G_SEAM, G_HEALTH, G_DETECT = (
    "1. Timing: when the pie turns", "2. Spacing: how close two parts may be", "3. Following the belt speed",
    "4. Strictness: how sure before sorting", "5. Belt seam", "6. Health checks", "7. Detection (locked)")


def S(key, label, group, lo, hi, step, unit, help_, kind="num", caution=""):
    return dict(key=key, label=label, group=group, min=lo, max=hi, step=step, unit=unit, help=help_, kind=kind,
                caution=caution, live=key.split(".")[0] in LIVE, locked=group == G_DETECT)


SETTINGS = [
    S("drop_distance_mm", "Drop distance", G_TIME, 150, 500, 1, "mm",
      "Belt distance from the yellow DECIDE line (10 mm inside the exit edge of the picture) to where parts leave the belt. "
      "Pie turns too late: lower it. Pie leaves before the part lands: raise it. 10 mm is about 100 ms at this belt speed."),
    S("fall_ms", "Fall time", G_TIME, 0, 400, 5, "ms",
      "Time from leaving the belt to landing in the bin. Fine adjustment on top of the drop distance: raise it if the pie turns too soon."),
    S("min_gap_ms", "Longest pie move", G_SPACE, 100, 600, 10, "ms",
      "Time the pie needs for its longest turn (4 slices). Two parts for different bins that land closer than the move between their bins both go to Rework.",
      caution="Must equal MOVE_TIME_MS in collector.ino. Change both, then upload the sketch."),
    S("scale_moves", "Short turns are quicker", G_SPACE, 0, 1, 1, "",
      "On: a 1-slice turn takes half the longest move, 2 slices 71%, 3 slices 87%. Off: every turn takes the full time.", kind="bool",
      caution="Must match the sketch on the Arduino (the current sketch scales its moves)."),
    S("extent_factor", "Landing window per part", G_SPACE, 0.1, 1.0, 0.05, "",
      "How long the pie waits on each part, as a share of the part's length. Lower lets parts be closer; too low and a long bolt is still tipping off the belt when the pie leaves."),
    S("speed_tol", "Allowance for belt speed changes", G_SPACE, 0.0, 0.15, 0.005, "",
      "Every landing window is widened by this share of the travel time, to cover speed changes after a part has left the camera. "
      "0.01 on a steady belt, 0.03 to 0.10 on one that wanders. Higher is safer but needs more room between parts."),
    S("same_slot_ok", "Close parts for the same bin are both sorted", G_SPACE, 0, 1, 1, "",
      "On: two close parts going to the same bin are both sorted. Off: they are treated like any other close pair.", kind="bool"),
    S("follow_belt", "Follow the belt speed", G_BELT, 0, 1, 1, "",
      "On: the belt speed is measured continuously and landing times of parts already on their way are corrected. Keep on while the belt speed is not steady.", kind="bool"),
    S("speed_window_s", "Speed averaging time", G_BELT, 0.5, 10, 0.5, "s",
      "Belt speed is the middle value over this many seconds. Shorter reacts faster to a speed change but jumps around more."),
    S("retime_ms", "Re-send a landing time after it moves by", G_BELT, 10, 200, 5, "ms",
      "How far a predicted landing has to shift before the collector is told again."),
    S("slip_tol", "Part speed may differ from the belt by", G_BELT, 0.02, 0.25, 0.01, "",
      "A part moving more than this much faster or slower than the belt is taken to be rolling or sliding and goes to Rework. "
      "Raise it if good parts are re-sorted as 'moving differently from the belt'."),
    S("geo_gate.1", "Size match needed to sort", G_SURE, 2.5, 4.5, 0.1, "tolerances",
      "A part is sorted only if every measurement is within this many tolerances of its taught size. Higher sorts more parts and re-sorts fewer, "
      "at more risk of a wrong bin. 3.5 is the taught setting."),
    S("geo_rival.1", "Distance from the next-closest part type", G_SURE, 3.0, 8.0, 0.1, "tolerances",
      "The part must also be at least this far from every other part type. Lower sorts more look-alikes (the two nut sizes are the closest pair) at more risk of a wrong bin."),
    S("allow_single_certain", "Let one certain model carry a part", G_SURE, 0, 1, 1, "",
      "Off (your standing decision): both models must agree. On: a part is sorted when one model is certain and the other only unsure.", kind="bool",
      caution="This relaxes the both-must-agree rule."),
    S("min_frames", "Clear views needed", G_SURE, 3, 30, 1, "frames",
      "Fewer clear views than this in the middle of the picture and the part goes to Rework."),
    S("seam_ignore", "Ignore the belt seam", G_SEAM, 0, 1, 1, "",
      "On: the seam is recognised and ignored unless a part is on it. Off: the seam's stretch of belt goes to Rework on every pass (safest).", kind="bool"),
    S("seam_extra_frac", "Seam looks bigger than usual by", G_SEAM, 0.02, 0.30, 0.01, "",
      "If the seam looks this much bigger than its usual size (plus the area below), a part is on it and that stretch goes to Rework."),
    S("seam_extra_mm2", "plus this much area", G_SEAM, 0, 60, 1, "mm2", "See the setting above."),
    S("belt_tol", "Empty-belt brightness may drift by", G_HEALTH, 0.04, 0.40, 0.01, "",
      "If the empty belt gets this much brighter or darker than the saved background, everything goes to Rework until it recovers. "
      "If it trips, the real fix is a new background in setup (b, then w)."),
    S("max_cover", "Most of the view that may be 'part'", G_HEALTH, 0.15, 0.80, 0.05, "",
      "If more than this share of the lane looks like a part, the view is treated as blocked."),
    S("dark_ratio", "Darker than belt below", G_DETECT, 0.50, 0.95, 0.01, "", "A pixel is part of something if it is this much darker than the empty belt."),
    S("bright_ratio", "Brighter than belt above", G_DETECT, 1.05, 1.60, 0.01, "", "A pixel is a glint if it is this much brighter than the empty belt."),
    S("edge_grad", "Sharp-edge threshold", G_DETECT, 0.005, 0.10, 0.001, "", "How sharp an edge must be to count. At 0.066 instead of 0.02 every part measured about 3 mm small (6 Dec)."),
    S("close_mm", "Bridge gaps up to", G_DETECT, 0.5, 3.0, 0.1, "mm", "Joins thread valleys and glint gaps into one outline."),
    S("open_mm", "Remove specks up to", G_DETECT, 0.0, 1.0, 0.1, "mm", "Removes isolated specks."),
    S("min_area_mm2", "Smallest thing that counts", G_DETECT, 5, 80, 1, "mm2", "Anything smaller is treated as dust."),
]
BY_KEY = {s["key"]: s for s in SETTINGS}

SYMPTOMS = [
    dict(title="The pie turns too late", detail="It sits on a slice after the part is already in, then the next part lands while it is still turning.",
         actions=[dict(label="Turn 100 ms earlier", changes=[["drop_distance_mm", "add", -10]]), dict(label="Turn 50 ms earlier", changes=[["drop_distance_mm", "add", -5]])]),
    dict(title="The pie turns too early", detail="It leaves a slice before the part has landed.",
         actions=[dict(label="Turn 100 ms later", changes=[["drop_distance_mm", "add", 10]]), dict(label="Turn 50 ms later", changes=[["drop_distance_mm", "add", 5]])]),
    dict(title="Timing is right for some parts and wrong for others", detail="The belt speed is changing after parts leave the camera.",
         actions=[dict(label="Allow more for speed changes", changes=[["speed_tol", "add", 0.01], ["follow_belt", "set", True]])],
         note="This widens every landing window, so parts need a little more room. The real fix is a steadier belt."),
    dict(title="Too many parts go to Rework as 'too close to another part'", detail="Parts are closer than the pie can turn between.",
         actions=[dict(label="Shorter landing window", changes=[["extent_factor", "add", -0.05]]), dict(label="Less speed allowance", changes=[["speed_tol", "add", -0.005]])],
         note="A faster pie (Longest pie move, with the same change in the Arduino sketch) or a slower belt helps most."),
    dict(title="Close parts land while the pie is mid-turn", detail="The pie is slower than the software thinks, or windows are too tight.",
         actions=[dict(label="Longer landing window", changes=[["extent_factor", "add", 0.05]]), dict(label="Allow more for speed changes", changes=[["speed_tol", "add", 0.01]])],
         note="If the Arduino has an older sketch, upload collector.ino so its move time matches 'Longest pie move'."),
    dict(title="Good parts go to Rework as 'moving differently from the belt'", detail="Usually washers sliding a little after they land on the belt.",
         actions=[dict(label="Allow more slip", changes=[["slip_tol", "add", 0.02]])]),
    dict(title="Good parts go to Rework as 'not confident enough' or 'unsure'", detail="The part is a little outside what was taught, often a pose with few examples (a nut on its side).",
         actions=[dict(label="Loosen size match by 0.2", changes=[["geo_gate.1", "add", 0.2]])],
         note="Better fix, with no added risk: teach about 20 more of that part in that pose (python sorter.py teach LABEL), then python sorter.py build."),
    dict(title="Everything suddenly goes to Rework as 'unknown'", detail="Parts are measuring wrong. Usually a detection setting or the background changed.",
         actions=[dict(label="Put detection settings back to the taught values", changes=[[k, "set", v] for k, v in TAUGHT.items()])],
         note="Then retake the background in setup with the belt empty and the seam out of view: b, then w."),
    dict(title="'View blocked' or 'lighting changed' and everything goes to Rework", detail="The empty belt no longer matches the saved background.",
         actions=[], note="Run python sorter.py setup, set exposure first, wait for an empty belt with the seam out of view, press b, then w."),
    dict(title="Parts 'hanging off the belt edge' or 'on the belt seam'", detail="The part was not fully inside the lane, or it rode on the seam.",
         actions=[], note="These are feeding problems, not settings: guide parts toward the middle of the belt. Seam parts are about 5% of a random stream."),
]

REASON_HINTS = {
    "too close to another part": "Spacing (section 2).", "touching another part": "Feeding: parts must not touch.",
    "on the belt seam": "Expected for parts that land on the seam.", "hanging off the belt edge": "Feeding: part not fully in the lane.",
    "unknown to both": "Not like anything taught. If it is most parts, see 'Everything suddenly goes to Rework'.",
    "unknown to appearance": "Looks unfamiliar. Teach more examples of that part.", "unknown to geometry": "Size is outside what was taught.",
    "not confident enough": "Strictness (section 4), or teach more examples.", "moving differently from the belt": "Slip allowance (section 3).",
    "appeared mid-belt": "Part was dropped into the view or split from a clump.", "lost from view": "Tracking lost the part.",
}

_lock = threading.Lock()
_start = None            # config as it was when the panel was opened
_backup_done = False


def read_cfg():
    with open(CONFIG) as fh:
        return json.load(fh)


def write_cfg(cfg):
    global _backup_done
    if not _backup_done:
        shutil.copyfile(CONFIG, os.path.join(HERE, "config.before_tuning_" + time.strftime("%Y%m%d_%H%M%S") + ".json"))
        _backup_done = True
    tmp = CONFIG + ".tmp"
    with open(tmp, "w") as fh:
        json.dump(cfg, fh, indent=2)
    os.replace(tmp, CONFIG)


def get(cfg, key):
    k, _, i = key.partition(".")
    v = cfg.get(k, DEFAULTS.get(k))
    return v[int(i)] if i else v


def put(cfg, key, value):
    s = BY_KEY[key]
    if s["kind"] == "bool":
        value = bool(value)
    else:
        value = float(value)
        if not (value == value) or value in (float("inf"), float("-inf")):
            raise ValueError("not a number")
        value = min(max(value, s["min"]), s["max"])
        value = round(value, 6)
        if isinstance(DEFAULTS.get(key.partition(".")[0]), int) and not isinstance(DEFAULTS.get(key.partition(".")[0]), bool):
            value = int(round(value))
    k, _, i = key.partition(".")
    if i:
        lst = list(cfg.get(k, DEFAULTS.get(k)))
        lst[int(i)] = value
        cfg[k] = lst
    else:
        cfg[k] = value


def last_run():
    runs = sorted(glob.glob(os.path.join(HERE, "runs", "*", "summary.txt")))
    if not runs:
        return None
    path = runs[-1]
    try:
        lines = open(path).read().strip().splitlines()
    except OSError:
        return None
    out = dict(name=os.path.basename(os.path.dirname(path)), head=lines[0].strip() if lines else "", reasons=[], speed=None)
    import re
    m = re.search(r"belt speed (\d+(?:\.\d+)?)", out["head"])
    if m:
        out["speed"] = float(m.group(1))
    for ln in lines[1:]:
        m = re.match(r"\s*re-sort because (.+?):\s*(\d+)", ln)
        if m:
            out["reasons"].append(dict(reason=m.group(1), n=int(m.group(2)), hint=REASON_HINTS.get(m.group(1), "")))
    return out


def state():
    cfg = read_cfg()
    vals = {s["key"]: get(cfg, s["key"]) for s in SETTINGS}
    return dict(values=vals, start={s["key"]: get(_start, s["key"]) for s in SETTINGS},
                defaults={s["key"]: get(DEFAULTS, s["key"]) if DEFAULTS else None for s in SETTINGS},
                taught=TAUGHT, lastRun=last_run(), liveReady=bool(LIVE) and "LiveConfig" in open(os.path.join(HERE, "sorter.py")).read(),
                saved=time.strftime("%H:%M:%S", time.localtime(os.path.getmtime(CONFIG))))


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/":
            self._send(200, PAGE.replace("__META__", json.dumps(dict(settings=SETTINGS, symptoms=SYMPTOMS))), "text/html")
        elif self.path == "/api/state":
            with _lock:
                self._send(200, json.dumps(state()))
        else:
            self._send(404, "{}")

    def do_POST(self):
        if self.headers.get("Host", "").split(":")[0] not in ("127.0.0.1", "localhost"):
            return self._send(403, "{}")
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0)) or 0) or b"{}")
            with _lock:
                cfg = read_cfg()
                if self.path == "/api/set":
                    for key, value in body.get("changes", {}).items():
                        if key in BY_KEY:
                            put(cfg, key, value)
                elif self.path == "/api/undo":
                    for s in SETTINGS:
                        put(cfg, s["key"], get(_start, s["key"]))
                else:
                    return self._send(404, "{}")
                write_cfg(cfg)
                self._send(200, json.dumps(state()))
        except Exception as e:
            self._send(400, json.dumps(dict(error=str(e))))


PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Sorter tuning</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
:root{--ink:#1b1f24;--mute:#5d6672;--line:#d9dee5;--bg:#f5f6f8;--card:#fff;--acc:#0b5cad;--warn:#9a5b00;--warnbg:#fff6e0;--ok:#1b6e3c;--chg:#fff3c4}
*{box-sizing:border-box} body{margin:0;font:15px/1.45 system-ui,Segoe UI,Arial,sans-serif;color:var(--ink);background:var(--bg)}
header{position:sticky;top:0;z-index:5;background:#fff;border-bottom:1px solid var(--line);padding:10px 20px;display:flex;gap:16px;align-items:center;flex-wrap:wrap}
header h1{font-size:18px;margin:0 8px 0 0} #status{color:var(--mute);font-size:13px;flex:1;min-width:220px}
button{font:inherit;border:1px solid var(--line);background:#fff;border-radius:6px;padding:6px 11px;cursor:pointer} button:hover{border-color:var(--acc)}
button.primary{background:var(--acc);border-color:var(--acc);color:#fff}
main{display:grid;grid-template-columns:minmax(320px,430px) 1fr;gap:18px;padding:18px 20px;max-width:1400px;margin:0 auto}
@media(max-width:980px){main{grid-template-columns:1fr}}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px 16px;margin-bottom:16px}
h2{font-size:15px;margin:0 0 10px;letter-spacing:.01em} .sub{color:var(--mute);font-size:13px;margin:0 0 10px}
.sym{border-top:1px solid var(--line);padding:10px 0} .sym:first-of-type{border-top:0} .sym b{display:block} .sym p{margin:2px 0 6px;color:var(--mute);font-size:13px}
.sym .acts{display:flex;gap:6px;flex-wrap:wrap} .note{font-size:13px;color:var(--warn);background:var(--warnbg);border-radius:6px;padding:5px 8px;margin-top:6px}
table{border-collapse:collapse;width:100%;font-size:13.5px} td,th{padding:4px 6px;border-bottom:1px solid var(--line);text-align:left} td.n,th.n{text-align:right}
.set{display:grid;grid-template-columns:1fr 230px 92px;gap:4px 12px;align-items:center;border-top:1px solid var(--line);padding:10px 0}
.set:first-of-type{border-top:0} .set .lab{font-weight:600} .set .help{grid-column:1/-1;color:var(--mute);font-size:13px}
.set input[type=range]{width:100%} .set input[type=number]{width:92px;font:inherit;padding:4px 6px;border:1px solid var(--line);border-radius:6px}
.set.changed{background:linear-gradient(90deg,var(--chg),transparent 60%);margin:0 -16px;padding:10px 16px}
.badge{font-size:11.5px;border-radius:99px;padding:1px 8px;margin-left:8px;font-weight:500;border:1px solid var(--line);color:var(--mute);white-space:nowrap}
.badge.live{color:var(--ok);border-color:#b9dcc6;background:#eef8f1} .was{font-size:12.5px;color:var(--mute)} .was a{color:var(--acc);cursor:pointer;text-decoration:underline}
.caution{grid-column:1/-1;font-size:13px;color:var(--warn);background:var(--warnbg);border-radius:6px;padding:5px 8px}
.locked .set{opacity:.55;pointer-events:none} .lockbar{display:flex;gap:10px;align-items:center;font-size:13px;color:var(--warn);background:var(--warnbg);border-radius:6px;padding:8px 10px;margin-bottom:6px}
.sw{display:flex;align-items:center;gap:8px;justify-self:end;grid-column:2/4} .sw input{width:20px;height:20px}
.unit{color:var(--mute);font-size:12.5px}
</style></head><body>
<header><h1>Sorter tuning</h1><span id="status">Loading…</span>
<button id="undo" title="Put every setting back to how it was when this page was opened">Undo all changes from this session</button>
<button id="refresh">Refresh last run</button></header>
<main><div>
<div class="card"><h2>What are you seeing?</h2><p class="sub">Pick the closest match. Each button changes the settings for you; run a few parts and look again.</p><div id="symptoms"></div></div>
<div class="card"><h2>How close parts can be right now</h2><p class="sub">Centre-to-centre distance two parts need when they go to different bins. Same-bin parts need none.</p>
<label class="sub">Belt speed for this estimate <input id="vbelt" type="number" value="95" min="20" max="400" step="1" style="width:70px"> mm/s</label>
<table id="spacing"></table></div>
<div class="card"><h2>Last run</h2><div id="lastrun" class="sub">No runs found yet.</div></div>
</div><div id="groups"></div></main>
<script>
const META = __META__;
let ST = null, unlocked = false, timer = null, pending = {};
const $ = (s, r = document) => r.querySelector(s);
const el = (tag, cls, html) => { const e = document.createElement(tag); if (cls) e.className = cls; if (html !== undefined) e.innerHTML = html; return e; };
const fmt = (v, step) => { if (typeof v === 'boolean') return v ? 'on' : 'off'; const d = step >= 1 ? 0 : step >= 0.1 ? 1 : step >= 0.01 ? 2 : 3; return Number(v).toFixed(d).replace(/\.?0+$/, m => m.includes('.') && d ? m.replace(/0+$/, '').replace(/\.$/, '') : m); };
async function api(path, body) { const r = await fetch(path, body ? { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) } : {}); const j = await r.json(); if (!r.ok) throw new Error(j.error || 'failed'); return j; }
function queue(key, value) { pending[key] = value; ST.values[key] = value; paint(); clearTimeout(timer); timer = setTimeout(flush, 250); }
async function flush() { const changes = pending; pending = {}; if (!Object.keys(changes).length) return;
  try { ST = await api('/api/set', { changes }); const live = Object.keys(changes).every(k => META.settings.find(s => s.key === k).live) && ST.liveReady;
    status('Saved ' + ST.saved + (live ? ' · applied to a running sorter within a second' : ' · takes effect the next time the sorter starts')); paint(); }
  catch (e) { status('Could not save: ' + e.message); } }
function status(t) { $('#status').textContent = t; }
function build() {
  const sy = $('#symptoms'); META.symptoms.forEach(s => { const d = el('div', 'sym'); d.appendChild(el('b', '', s.title)); d.appendChild(el('p', '', s.detail));
    const a = el('div', 'acts'); s.actions.forEach(act => { const b = el('button', '', act.label); b.onclick = () => { act.changes.forEach(([k, op, v]) => { const m = META.settings.find(x => x.key === k);
        let nv = op === 'add' ? Number(ST.values[k]) + v : v; if (m.kind !== 'bool') nv = Math.min(m.max, Math.max(m.min, Math.round(nv / m.step) * m.step)); pending[k] = nv; ST.values[k] = nv; });
        paint(); clearTimeout(timer); flush(); }; a.appendChild(b); }); d.appendChild(a); if (s.note) d.appendChild(el('div', 'note', s.note)); sy.appendChild(d); });
  const groups = [...new Set(META.settings.map(s => s.group))], g = $('#groups');
  groups.forEach(name => { const c = el('div', 'card'); c.appendChild(el('h2', '', name)); const locked = META.settings.find(s => s.group === name).locked;
    if (locked) { const bar = el('div', 'lockbar', 'These change how every part measures. The parts were taught with the values shown as "taught". Change them only to fix a detection problem, and expect to rebuild or re-teach afterwards. ');
      const b = el('button', '', 'Unlock'); b.onclick = () => { unlocked = !unlocked; b.textContent = unlocked ? 'Lock' : 'Unlock'; paint(); }; bar.appendChild(b); c.appendChild(bar); c.dataset.lock = '1'; }
    META.settings.filter(s => s.group === name).forEach(s => { const row = el('div', 'set'); row.dataset.key = s.key;
      const lab = el('div', 'lab', s.label + ' <span class="badge ' + (s.live ? 'live">live' : '">next start') + '</span>'); row.appendChild(lab);
      if (s.kind === 'bool') { const w = el('label', 'sw'); const i = el('input'); i.type = 'checkbox'; i.onchange = () => queue(s.key, i.checked); w.appendChild(i); w.appendChild(el('span', 'val')); row.appendChild(w); }
      else { const r = el('input'); r.type = 'range'; r.min = s.min; r.max = s.max; r.step = s.step; r.oninput = () => queue(s.key, Number(r.value)); row.appendChild(r);
        const nw = el('div'); const n = el('input'); n.type = 'number'; n.min = s.min; n.max = s.max; n.step = s.step; n.onchange = () => { if (n.value !== '') queue(s.key, Math.min(s.max, Math.max(s.min, Number(n.value)))); };
        nw.appendChild(n); nw.appendChild(el('div', 'unit', s.unit)); row.appendChild(nw); }
      row.appendChild(el('div', 'help', s.help)); row.appendChild(el('div', 'was')); if (s.caution) row.appendChild(el('div', 'caution', s.caution)); c.appendChild(row); });
    g.appendChild(c); });
  $('#undo').onclick = async () => { clearTimeout(timer); pending = {}; ST = await api('/api/undo', {}); status('Put back to how it was when this page was opened · saved ' + ST.saved); paint(); };
  $('#refresh').onclick = load; $('#vbelt').oninput = paintSpacing;
}
function paint() {
  document.querySelectorAll('.card[data-lock]').forEach(c => c.classList.toggle('locked', !unlocked));
  META.settings.forEach(s => { const row = document.querySelector('.set[data-key="' + s.key + '"]'), v = ST.values[s.key], st = ST.start[s.key];
    if (s.kind === 'bool') { $('input', row).checked = !!v; $('.val', row).textContent = v ? 'On' : 'Off'; }
    else { const r = $('input[type=range]', row), n = $('input[type=number]', row); if (document.activeElement !== r) r.value = v; if (document.activeElement !== n) n.value = fmt(v, s.step); }
    const changed = s.kind === 'bool' ? !!v !== !!st : Math.abs(v - st) > 1e-9; row.classList.toggle('changed', changed);
    const was = $('.was', row); was.innerHTML = ''; const bits = [];
    if (changed) bits.push('was ' + fmt(st, s.step) + ' when you opened this page · <a data-v="' + st + '">put back</a>');
    const t = ST.taught[s.key]; if (t !== undefined) bits.push('taught: ' + fmt(t, s.step) + (Math.abs(v - t) > 1e-9 ? ' · <a data-v="' + t + '">use taught</a>' : ''));
    was.innerHTML = bits.join(' &nbsp;|&nbsp; '); was.querySelectorAll('a').forEach(a => a.onclick = () => queue(s.key, s.kind === 'bool' ? a.dataset.v === 'true' : Number(a.dataset.v))); });
  paintSpacing();
}
function paintSpacing() { if (!ST) return; const v = Number($('#vbelt').value) || 95, c = ST.values;
  const travel = c.drop_distance_mm / v, tol = c.follow_belt ? c.speed_tol * travel * 1000 : 0;
  const half = L => c.extent_factor * (L / 2) / v * 1000 + tol, gap = n => c.scale_moves ? c.min_gap_ms * Math.sqrt(n / 4) : c.min_gap_ms;
  const rows = [['Two nuts', 12, 12], ['Nut then bolt', 12, 30], ['Two bolts', 30, 30]];
  let h = '<tr><th>Pair</th><th class="n">Neighbouring bins</th><th class="n">Opposite bins</th></tr>';
  rows.forEach(([name, a, b]) => { const cell = n => { const ms = half(a) + half(b) + gap(n), mm = ms * v / 1000; return '<td class="n">' + mm.toFixed(0) + ' mm (' + (mm / 25.4).toFixed(1) + ' in)</td>'; }; h += '<tr><td>' + name + '</td>' + cell(1) + cell(4) + '</tr>'; });
  h += '<tr><td colspan="3" class="unit">Travel from the DECIDE line to the drop: ' + travel.toFixed(1) + ' s. Each landing window is ' + (2 * half(12)).toFixed(0) + ' ms for a nut and ' + (2 * half(30)).toFixed(0) + ' ms for a bolt.</td></tr>';
  $('#spacing').innerHTML = h; }
function paintRun() { const r = ST.lastRun, box = $('#lastrun'); if (!r) { box.textContent = 'No runs found yet.'; return; }
  let h = '<div><b>' + r.name + '</b></div><div>' + r.head + '</div>'; if (r.reasons.length) { h += '<table style="margin-top:8px"><tr><th>Sent to Rework because</th><th class="n">Parts</th><th>Where to look</th></tr>';
    r.reasons.forEach(x => h += '<tr><td>' + x.reason + '</td><td class="n">' + x.n + '</td><td>' + x.hint + '</td></tr>'); h += '</table>'; } box.innerHTML = h; }
async function load() { ST = await api('/api/state'); if (ST.lastRun && ST.lastRun.speed && !load.done) { $('#vbelt').value = ST.lastRun.speed; } load.done = true; paint(); paintRun();
  status('config.json last saved ' + ST.saved + (ST.liveReady ? ' · "live" settings reach a running sorter within a second' : ' · this sorter.py has no live reload: restart the sorter after changes')); }
build(); load();
</script></body></html>"""


def main():
    global _start
    if not os.path.exists(CONFIG):
        print("config.json not found next to tune.py. Run python sorter.py setup first.")
        return
    _start = read_cfg()
    try:
        srv = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    except OSError:
        print(f"Port {PORT} is busy. The tuning panel is probably already open: http://127.0.0.1:{PORT}")
        return
    url = f"http://127.0.0.1:{PORT}"
    print(f"Sorter tuning panel: {url}   (Ctrl+C here to close it)")
    if "--no-browser" not in sys.argv:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nclosed.")


if __name__ == "__main__":
    main()
