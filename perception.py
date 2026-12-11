"""Human + object recognition. RealSense (RGB-D) + YOLO. Returns positions in the ROBOT BASE frame."""
import threading, time, numpy as np
from dataclasses import dataclass, field

@dataclass
class Percept:
    human_dist: float | None = None      # metres, closest person to the end-effector
    objects: dict = field(default_factory=dict)   # class -> xyz in base frame
    stamp: float | None = None           # time.time() of the camera frame (None = no camera)

class NullPerception:
    def start(self): pass
    def latest(self, ee_pos=None): return Percept()
    def stop(self): pass

class SimPerception:
    """Scripted human walking toward the arm (for tests)."""
    def __init__(self): self.t0 = time.time()
    def start(self): self.t0 = time.time()
    def latest(self, ee_pos=None):
        t = time.time() - self.t0
        d = 2.0 if t < 3 else max(0.2, 2.0 - 0.6 * (t - 3)) if t < 6 else min(2.0, 0.2 + 0.6 * (t - 6))
        return Percept(human_dist=d, objects={"bottle": np.array([0.35, 0.1, 0.02])}, stamp=time.time())
    def stop(self): pass

class RealSensePerception:
    def __init__(self, cfg):
        import pyrealsense2 as rs
        from ultralytics import YOLO
        self.rs = rs; self.yolo = YOLO(cfg["model"]); self.cfg = cfg
        self.T = np.array(cfg["cam_to_base"], float)
        self.pipe = rs.pipeline(); c = rs.config()
        c.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        c.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        self.align = rs.align(rs.stream.color)
        self._p = Percept(); self._lock = threading.Lock(); self._run = False; self._c = c
    def start(self):
        self.pipe.start(self._c); self._run = True
        threading.Thread(target=self._loop, daemon=True).start()
    def stop(self): self._run = False; self.pipe.stop()
    def latest(self, ee_pos=None):
        with self._lock: p = self._p
        return p
    def _to_base(self, intr, u, v, z):
        pt = self.rs.rs2_deproject_pixel_to_point(intr, [u, v], z)
        return (self.T @ np.array([*pt, 1.0]))[:3]
    def _loop(self):
        while self._run:
            fr = self.align.process(self.pipe.wait_for_frames())
            col, dep = fr.get_color_frame(), fr.get_depth_frame()
            if not col or not dep: continue
            img = np.asanyarray(col.get_data()); intr = dep.profile.as_video_stream_profile().intrinsics
            res = self.yolo(img, verbose=False)[0]
            hum, objs = None, {}
            for b in res.boxes:
                name = res.names[int(b.cls)]
                x1, y1, x2, y2 = b.xyxy[0].cpu().numpy()
                u, v = int((x1 + x2) / 2), int((y1 + y2) / 2)
                # median depth of a small patch = robust to holes/noise
                patch = [dep.get_distance(u + du, v + dv) for du in (-4, 0, 4) for dv in (-4, 0, 4)]
                patch = [z for z in patch if z > 0]
                if not patch: continue
                p = self._to_base(intr, u, v, float(np.median(patch)))
                if name == self.cfg["human_class"]:
                    d = float(np.linalg.norm(p[:2]))    # horizontal distance to arm base (simple, conservative)
                    hum = d if hum is None else min(hum, d)
                elif name in self.cfg["object_classes"]: objs[name] = p
            with self._lock: self._p = Percept(hum, objs, time.time())

def make_perception(cfg, backend):
    if backend == "sim": return SimPerception() if cfg.get("enabled") else NullPerception()
    return RealSensePerception(cfg) if cfg.get("enabled") else NullPerception()
