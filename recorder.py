"""Webcam recorder with a live status overlay. Runs in its own thread; a camera problem never affects control.

    rec = Recorder("media/run.mp4", camera=0); rec.start()
    rec.status = "RUN AUTO cycle 1"      # top line, updated by the controller
    rec.event("touched -> following you")  # shown for 3 s
    rec.stop()
"""
import threading, time


class Recorder:
    def __init__(self, path, camera=0, size=(1280, 720), fps=30):
        self.path, self.camera, self.size, self.fps = path, camera, size, fps
        self.status = ""; self._events = []; self._run = False; self.frames = 0; self.error = None
        self._lock = threading.Lock(); self._t = None

    def event(self, text):
        with self._lock: self._events.append((time.time(), text)); self._events = self._events[-4:]

    def start(self):
        self._run = True; self._t = threading.Thread(target=self._loop, daemon=True); self._t.start()

    def stop(self):
        self._run = False
        if self._t: self._t.join(timeout=3)

    def _mjpeg(self, url):
        """Frames from an MJPEG HTTP stream (e.g. nwaves-cams http://127.0.0.1:8792/cam/top.mjpg): shares the camera."""
        import urllib.request, cv2, numpy as np
        s = urllib.request.urlopen(url, timeout=5); buf = b""
        while self._run:
            buf += s.read(16384)
            a = buf.find(b"\xff\xd8"); b = buf.find(b"\xff\xd9", a + 2)
            if a >= 0 and b > a:
                jpg, buf = buf[a:b + 2], buf[b + 2:]
                f = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                if f is not None: yield f
            elif len(buf) > 4_000_000: buf = buf[-200_000:]
    def _loop(self):
        if isinstance(self.camera, str) and self.camera.startswith("http"):
            return self._loop_stream()
        try:
            import cv2
            cap = cv2.VideoCapture(self.camera, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0]); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
            cap.set(cv2.CAP_PROP_FPS, self.fps)
            ok, f = cap.read()
            if not ok: raise RuntimeError(f"camera {self.camera} gives no frames (busy? another app using it?)")
            h, w = f.shape[:2]
            out = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (w, h))
            t0 = time.time(); print(f"[rec] recording {w}x{h} -> {self.path}")
            while self._run:
                ok, f = cap.read()
                if not ok: continue
                now = time.time()
                with self._lock: ev = [e for e in self._events if now - e[0] < 3.0]
                cv2.rectangle(f, (0, 0), (w, 44 + 34 * len(ev)), (0, 0, 0), -1)
                cv2.putText(f, f"{now - t0:6.1f}s  {self.status}", (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
                for k, (_, txt) in enumerate(ev):
                    cv2.putText(f, txt, (12, 70 + 34 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (80, 220, 255), 2)
                out.write(f); self.frames += 1
            out.release(); cap.release()
            print(f"[rec] saved {self.frames} frames ({self.frames / max(time.time() - t0, 1e-3):.1f} fps) -> {self.path}")
        except Exception as e:
            self.error = str(e); print(f"[rec] NOT recording: {e}  (the arm keeps running)")

    def _loop_stream(self):
        try:
            import cv2
            frames = self._mjpeg(self.camera); f = next(frames); h, w = f.shape[:2]
            out = cv2.VideoWriter(self.path, cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (w, h))
            t0 = time.time(); print(f"[rec] recording {w}x{h} from {self.camera} -> {self.path}")
            nxt = t0
            for f in frames:
                now = time.time()
                with self._lock: ev = [e for e in self._events if now - e[0] < 3.0]
                s = w / 1280.0
                cv2.rectangle(f, (0, 0), (w, int((44 + 34 * len(ev)) * s)), (0, 0, 0), -1)
                cv2.putText(f, f"{now - t0:6.1f}s  {self.status}", (8, int(32 * s)), cv2.FONT_HERSHEY_SIMPLEX, 0.9 * s, (255, 255, 255), 1)
                for k, (_, txt) in enumerate(ev):
                    cv2.putText(f, txt, (8, int((70 + 34 * k) * s)), cv2.FONT_HERSHEY_SIMPLEX, 0.85 * s, (80, 220, 255), 1)
                while nxt <= now:                        # constant frame rate in the file (repeat if the stream lags)
                    out.write(f); self.frames += 1; nxt += 1.0 / self.fps
                if not self._run: break
            out.release()
            print(f"[rec] saved {self.frames} frames -> {self.path}")
        except Exception as e:
            self.error = str(e); print(f"[rec] NOT recording: {e}  (the arm keeps running)")
