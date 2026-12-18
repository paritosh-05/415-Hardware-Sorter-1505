"""Pick up changes to config.json while the sorter is running (used with tune.py).

Only settings that are safe to change mid-run are applied. Everything else (camera, lane, scale, slots...)
still needs a restart, and says so once.
"""
import json
import os
import time

LIVE = {
    "drop_distance_mm", "fall_ms", "extent_factor", "min_gap_ms", "scale_moves", "step_ms", "settle_ms", "same_slot_ok",
    "follow_belt", "speed_window_s", "speed_tol", "retime_ms", "slip_tol",
    "geo_gate", "geo_rival", "allow_single_certain", "min_frames", "app_k",
    "seam_ignore", "seam_extra_frac", "seam_extra_mm2", "belt_tol", "max_cover",
    "dark_ratio", "bright_ratio", "edge_grad", "open_mm", "close_mm", "min_area_mm2", "max_area_mm2", "hole_min_mm",
    "match_gate_mm", "lost_after_s",
}


class LiveConfig:
    def __init__(self, cfg, path="config.json", every_s=0.5):
        self.cfg, self.path, self.every = cfg, path, every_s
        self.t_next = 0.0
        self.mtime = self._mtime()
        self.warned = set()

    def _mtime(self):
        try:
            return os.path.getmtime(self.path)
        except OSError:
            return None

    def check(self):
        """Call once per frame. Returns the list of settings that changed (usually empty)."""
        now = time.monotonic()
        if now < self.t_next:
            return []
        self.t_next = now + self.every
        m = self._mtime()
        if m is None or m == self.mtime:
            return []
        try:
            with open(self.path) as fh:
                data = json.load(fh)
        except (OSError, ValueError):
            return []                      # file is being written: try again on the next check
        self.mtime = m
        changed = []
        for k, v in data.items():
            if not hasattr(self.cfg, k) or getattr(self.cfg, k) == v:
                continue
            if k in LIVE:
                print(f"[tune] {k}: {getattr(self.cfg, k)} -> {v}")
                setattr(self.cfg, k, v)
                changed.append(k)
            elif k not in self.warned:
                self.warned.add(k)
                print(f"[tune] {k} changed in config.json; it takes effect the next time the sorter is started.")
        return changed
