    """
SMART DRONE SIMULATOR 3D
Ó÷åáíûé âèðòóàëüíûé ñèìóëÿòîð êâàäðîêîïòåðà. ÍÅ óïðàâëÿåò ðåàëüíûì äðîíîì.

×òî âíóòðè:
  * ñîáñòâåííûé ìèíè-3D äâèæîê íà Pygame (ïåðñïåêòèâà, îòñå÷åíèå, îñâåùåíèå, òóìàí);
  * áîëüøàÿ 3D-êîìíàòà 40 x 40 x 12 ì ñ êîëîííàìè, ÿùèêàìè, ñòîëîì, ïëàòôîðìîé, îêíàìè;
  * 3D-ìîäåëü äðîíà (êîðïóñ, ëó÷è, ìîòîðû, âðàùàþùèåñÿ âèíòû, êàìåðà, ñâåòîäèîäû, òåíü);
  * ôèçèêà: íàêëîí -> óñêîðåíèå, ñîïðîòèâëåíèå, âåòåð, ñòîëêíîâåíèÿ, ïîñàäêà;
  * 4 êàìåðû: CHASE (ñçàäè), ORBIT (âîêðóã äðîíà), ROOM (îñìîòð êîìíàòû), FPV (èç äðîíà);
  * óïðàâëåíèå: ãåéìïàä, ãèðîñêîï / ñåíñîð òåëåôîíà ïî Wi-Fi, êëàâèàòóðà;
  * òðàññà èç êîëåö (gates), ìèíè-êàðòà, ãðàôèêè, çàïèñü ïîë¸òà â CSV.
"""
import math, os, csv, time, threading, socket, logging, subprocess, re, shutil, sys, atexit, urllib.request
from collections import deque
from dataclasses import dataclass, field
from flask import Flask, request, jsonify, send_from_directory
import pygame
import qrcode

# ----------------------------------------------------------------------------
# Íàñòðîéêè
# ----------------------------------------------------------------------------
HOST = "0.0.0.0"
PORT = 8765
PHONE_TIMEOUT = 1.5
BASE_DIR = os.path.dirname(os.path.abspath(__file__))

# Îñè ãåéìïàäà (ñòàíäàðòíàÿ XInput-ðàñêëàäêà). Åñëè ñòèêè ïåðåïóòàíû - ìåíÿéòå çäåñü.
AXIS_YAW, AXIS_THROTTLE, AXIS_ROLL, AXIS_PITCH = 0, 1, 2, 3
BTN_CAMERA, BTN_STAB, BTN_RESET, BTN_WIND = 3, 0, 1, 2   # Y, A, B, X
BTN_ZOOM_OUT, BTN_ZOOM_IN = 4, 5                          # LB, RB

# Ðàçìåðû êîìíàòû (ìåòðû). Íà÷àëî êîîðäèíàò - öåíòð ïîëà.
# Ñèñòåìà êîîðäèíàò: X âïðàâî, Y ââåðõ, Z âïåð¸ä.
ROOM_W, ROOM_D, ROOM_H = 40.0, 40.0, 12.0
HW, HD = ROOM_W / 2, ROOM_D / 2

DS = 1.4                       # ìàñøòàá ìîäåëè äðîíà
DRONE_R = 0.70                 # ðàäèóñ ñòîëêíîâåíèé
FLOOR_Y = 0.19                 # âûñîòà öåíòðà äðîíà, êîãäà îí ñòîèò íà ëûæàõ
G = 9.81
NEAR = 0.12                    # áëèæíÿÿ ïëîñêîñòü îòñå÷åíèÿ
SPAWN = (0.0, 1.6, -14.0)

FOG_COLOR = (14, 20, 31)

logging.getLogger("werkzeug").setLevel(logging.ERROR)

# ----------------------------------------------------------------------------
# Âåá-ñåðâåð äëÿ òåëåôîíà
# ----------------------------------------------------------------------------
app = Flask(__name__, static_folder=None)
lock = threading.Lock()


@dataclass
class Shared:
    mode: str = "GAMEPAD"
    phone_roll: float = 0.0
    phone_pitch: float = 0.0
    touch_roll: float = 0.0
    touch_pitch: float = 0.0
    touch_yaw: float = 0.0
    touch_throttle: float = 0.0
    phone_connected: bool = False
    phone_last: float = 0.0
    wind: bool = False
    stabilization: bool = True
    commands: list = field(default_factory=list)


shared = Shared()


def clamp(v, lo, hi):
    try:
        return max(lo, min(hi, float(v)))
    except (TypeError, ValueError):
        return 0.0


@app.get("/")
def phone_page():
    return send_from_directory(BASE_DIR, "phone.html")


@app.get("/api/state")
def api_state():
    with lock:
        return jsonify({
            "mode": shared.mode,
            "phone_connected": shared.phone_connected,
            "wind": shared.wind,
            "stabilization": shared.stabilization,
        })


@app.post("/api/control")
def api_control():
    data = request.get_json(silent=True) or {}
    with lock:
        shared.phone_roll = clamp(data.get("roll", 0), -1, 1)
        shared.phone_pitch = clamp(data.get("pitch", 0), -1, 1)
        shared.touch_roll = clamp(data.get("touch_roll", 0), -1, 1)
        shared.touch_pitch = clamp(data.get("touch_pitch", 0), -1, 1)
        shared.touch_yaw = clamp(data.get("touch_yaw", 0), -1, 1)
        shared.touch_throttle = clamp(data.get("throttle", 0), -1, 1)
        shared.phone_last = time.time()
        shared.phone_connected = True
    return jsonify({"ok": True})


@app.post("/api/mode")
def api_mode():
    data = request.get_json(silent=True) or {}
    mode = str(data.get("mode", "GYROSCOPE")).upper()
    if mode not in ("GYROSCOPE", "TOUCH", "PHONE"):
        return jsonify({"ok": False, "error": "invalid mode"}), 400
    with lock:
        shared.mode = mode
    return jsonify({"ok": True, "mode": mode})


@app.post("/api/command")
def api_command():
    data = request.get_json(silent=True) or {}
    cmd = str(data.get("cmd", "")).lower()
    if cmd not in ("stabilization", "wind", "reset", "camera"):
        return jsonify({"ok": False}), 400
    with lock:
        shared.commands.append(cmd)
    return jsonify({"ok": True})


def start_server():
    app.run(host=HOST, port=PORT, debug=False, use_reloader=False, threaded=True)


def local_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"
    finally:
        s.close()


# ----------------------------------------------------------------------------
# Òóííåëü Cloudflare: òåëåôîí îòêðûâàåò îáû÷íóþ https-ññûëêó ÷åðåç èíòåðíåò.
# Íå íóæíû IP-àäðåñà, îáùàÿ Wi-Fi ñåòü è íàñòðîéêà áðàíäìàóýðà.
# Íóæåí òîëüêî èíòåðíåò è íà íîóòáóêå, è íà òåëåôîíå (ëþáîé, äàæå ìîáèëüíûé).
# ----------------------------------------------------------------------------
net = {"url": None, "status": "starting..."}
CLOUDFLARED_URL = "https://github.com/cloudflare/cloudflared/releases/latest/download/cloudflared-windows-amd64.exe"


def find_cloudflared():
    exe = shutil.which("cloudflared")
    if exe:
        return exe
    if sys.platform.startswith("win"):
        path = os.path.join(BASE_DIR, "cloudflared.exe")
        if not os.path.exists(path):
            net["status"] = "downloading cloudflared (~40 MB), wait..."
            tmp = path + ".part"
            urllib.request.urlretrieve(CLOUDFLARED_URL, tmp)
            os.replace(tmp, path)
        return path
    return None


def tunnel_worker():
    try:
        exe = find_cloudflared()
        if not exe:
            net["status"] = "cloudflared not found (install it or use local Wi-Fi link)"
            return
        net["status"] = "starting tunnel..."
        flags = subprocess.CREATE_NO_WINDOW if sys.platform.startswith("win") else 0
        proc = subprocess.Popen([exe, "tunnel", "--url", f"http://127.0.0.1:{PORT}", "--no-autoupdate"],
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                encoding="utf-8", errors="replace", creationflags=flags)
        atexit.register(proc.terminate)
        pending = None
        for line in proc.stdout:
            m = re.search(r"https://[-a-z0-9]+\.trycloudflare\.com", line)
            if m:
                # àäðåñ óæå ïðèäóìàí, íî çàðàáîòàåò òîëüêî ïîñëå ðåãèñòðàöèè òóííåëÿ
                pending = m.group(0)
                net["status"] = "tunnel created, connecting (wait 10-30 s)..."
            low = line.lower()
            if pending and "registered tunnel connection" in low:
                net["url"] = pending
                net["status"] = "tunnel ready"
            elif not net["url"] and (" err " in low or "failed" in low or "error" in low):
                net["status"] = ("tunnel: " + line.strip())[-90:]
        net["status"] = "tunnel stopped"
    except Exception as e:  # íåò èíòåðíåòà, àíòèâèðóñ è ò.ï.
        net["status"] = f"tunnel failed: {e}"[:90]


def make_qr_surface(url, box_size=3, border=2):
    qr = qrcode.QRCode(version=None, error_correction=qrcode.constants.ERROR_CORRECT_M,
                       box_size=box_size, border=border)
    qr.add_data(url)
    qr.make(fit=True)
    matrix = qr.get_matrix()
    size_px = len(matrix) * box_size
    surf = pygame.Surface((size_px, size_px))
    surf.fill((255, 255, 255))
    for r, row in enumerate(matrix):
        for c, cell in enumerate(row):
            if cell:
                pygame.draw.rect(surf, (15, 23, 34), (c * box_size, r * box_size, box_size, box_size))
    return surf


# ----------------------------------------------------------------------------
# Ìàòåìàòèêà è öâåòà
# ----------------------------------------------------------------------------
def rot_vec(v, yaw, pitch, roll):
    """Ïîâîðîò âåêòîðà: ñíà÷àëà êðåí (roll), ïîòîì òàíãàæ (pitch), ïîòîì êóðñ (yaw).
    pitch > 0  - íîñ âíèç (ïîë¸ò âïåð¸ä), roll > 0 - ïðàâûé áîðò âíèç,
    yaw > 0    - ïîâîðîò íàïðàâî (ïî ÷àñîâîé ñòðåëêå ñâåðõó)."""
    x, y, z = v
    cr, sr = math.cos(roll), math.sin(roll)
    x, y = x * cr + y * sr, -x * sr + y * cr
    cp, sp = math.cos(pitch), math.sin(pitch)
    y, z = y * cp - z * sp, y * sp + z * cp
    cy, sy = math.cos(yaw), math.sin(yaw)
    x, z = x * cy + z * sy, -x * sy + z * cy
    return x, y, z


def make_matrix(yaw, pitch, roll):
    c0 = rot_vec((1, 0, 0), yaw, pitch, roll)
    c1 = rot_vec((0, 1, 0), yaw, pitch, roll)
    c2 = rot_vec((0, 0, 1), yaw, pitch, roll)
    return (c0[0], c1[0], c2[0], c0[1], c1[1], c2[1], c0[2], c1[2], c2[2])


def mat_apply(m, v):
    x, y, z = v
    return (m[0] * x + m[1] * y + m[2] * z,
            m[3] * x + m[4] * y + m[5] * z,
            m[6] * x + m[7] * y + m[8] * z)


def normalize(v):
    l = math.sqrt(v[0] ** 2 + v[1] ** 2 + v[2] ** 2) or 1.0
    return (v[0] / l, v[1] / l, v[2] / l)


LIGHT_A = normalize((-0.35, 0.85, -0.40))
LIGHT_B = normalize((0.55, 0.25, 0.60))


def light(n):
    a = n[0] * LIGHT_A[0] + n[1] * LIGHT_A[1] + n[2] * LIGHT_A[2]
    b = n[0] * LIGHT_B[0] + n[1] * LIGHT_B[1] + n[2] * LIGHT_B[2]
    return 0.52 + 0.48 * max(0.0, a) + 0.14 * max(0.0, b)


def shade(c, k):
    return (min(255, int(c[0] * k)), min(255, int(c[1] * k)), min(255, int(c[2] * k)))


def fog(c, z):
    t = (z - 14.0) / 60.0
    if t <= 0:
        return c
    if t > 0.65:
        t = 0.65
    return (int(c[0] + (FOG_COLOR[0] - c[0]) * t),
            int(c[1] + (FOG_COLOR[1] - c[1]) * t),
            int(c[2] + (FOG_COLOR[2] - c[2]) * t))


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# Ãðàíè ïàðàëëåëåïèïåäà: (íîðìàëü, èíäåêñû âåðøèí). Èíäåêñ âåðøèíû = (x>0)<<2 | (y>0)<<1 | (z>0)
BOX_FACES = [
    ((1, 0, 0), (4, 5, 7, 6)),
    ((-1, 0, 0), (0, 1, 3, 2)),
    ((0, 1, 0), (2, 3, 7, 6)),
    ((0, -1, 0), (0, 1, 5, 4)),
    ((0, 0, 1), (1, 3, 7, 5)),
    ((0, 0, -1), (0, 2, 6, 4)),
]


# ----------------------------------------------------------------------------
# Ðåíäåðåð (ïðîãðàììíàÿ 3D-ïðîåêöèÿ)
# ----------------------------------------------------------------------------
class Renderer:
    def __init__(self):
        self.surface = None
        self.W = self.H = 0
        self.pos = (0.0, 0.0, 0.0)
        self.r = (1.0, 0.0, 0.0)
        self.u = (0.0, 1.0, 0.0)
        self.f = (0.0, 0.0, 1.0)
        self.focal = 600.0

    def set_camera(self, pos, yaw, pitch, roll, fov_deg, surface):
        self.surface = surface
        self.W, self.H = surface.get_size()
        self.pos = tuple(pos)
        sy, cy = math.sin(yaw), math.cos(yaw)
        sp, cp = math.sin(pitch), math.cos(pitch)
        f = (sy * cp, -sp, cy * cp)
        r = (cy, 0.0, -sy)
        u = (sy * sp, cp, cy * sp)
        if roll:
            sr, cr = math.sin(roll), math.cos(roll)
            r, u = ((r[0] * cr - u[0] * sr, r[1] * cr - u[1] * sr, r[2] * cr - u[2] * sr),
                    (u[0] * cr + r[0] * sr, u[1] * cr + r[1] * sr, u[2] * cr + r[2] * sr))
        self.r, self.u, self.f = r, u, f
        self.focal = (self.H / 2.0) / math.tan(math.radians(fov_deg) / 2.0)

    def to_cam(self, p):
        dx = p[0] - self.pos[0]
        dy = p[1] - self.pos[1]
        dz = p[2] - self.pos[2]
        r, u, f = self.r, self.u, self.f
        return (dx * r[0] + dy * r[1] + dz * r[2],
                dx * u[0] + dy * u[1] + dz * u[2],
                dx * f[0] + dy * f[1] + dz * f[2])

    def depth(self, p):
        f = self.f
        return ((p[0] - self.pos[0]) * f[0] + (p[1] - self.pos[1]) * f[1] + (p[2] - self.pos[2]) * f[2])

    def project_cam(self, c):
        z = c[2]
        k = self.focal / z
        x = self.W * 0.5 + c[0] * k
        y = self.H * 0.5 - c[1] * k
        return (max(-30000, min(30000, x)), max(-30000, min(30000, y)))

    def _screen_poly(self, pts):
        """Ìèðîâûå òî÷êè -> ýêðàííûå òî÷êè + ñðåäíÿÿ ãëóáèíà (ñ îòñå÷åíèåì ïî áëèæíåé ïëîñêîñòè)."""
        px, py, pz = self.pos
        rx, ry, rz = self.r
        ux, uy, uz = self.u
        fx, fy, fz = self.f
        cam = []
        front = 0
        for x, y, z in pts:
            dx, dy, dz = x - px, y - py, z - pz
            zc = dx * fx + dy * fy + dz * fz
            if zc >= NEAR:
                front += 1
            cam.append((dx * rx + dy * ry + dz * rz, dx * ux + dy * uy + dz * uz, zc))
        if front == 0:
            return None, 0.0
        if front < len(cam):
            out = []
            n = len(cam)
            for i in range(n):
                a = cam[i]
                b = cam[(i + 1) % n]
                ain = a[2] >= NEAR
                bin_ = b[2] >= NEAR
                if ain:
                    out.append(a)
                if ain != bin_:
                    t = (NEAR - a[2]) / (b[2] - a[2])
                    out.append((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, NEAR))
            cam = out
            if len(cam) < 3:
                return None, 0.0
        focal = self.focal
        hw, hh = self.W * 0.5, self.H * 0.5
        sp = []
        zs = 0.0
        minx = miny = 1e9
        maxx = maxy = -1e9
        for x, y, z in cam:
            k = focal / z
            sx = hw + x * k
            sy = hh - y * k
            if sx < -30000: sx = -30000
            elif sx > 30000: sx = 30000
            if sy < -30000: sy = -30000
            elif sy > 30000: sy = 30000
            sp.append((sx, sy))
            zs += z
            if sx < minx: minx = sx
            if sx > maxx: maxx = sx
            if sy < miny: miny = sy
            if sy > maxy: maxy = sy
        if maxx < 0 or minx > self.W or maxy < 0 or miny > self.H:
            return None, 0.0
        return sp, zs / len(cam)

    def poly(self, pts, color, use_fog=True):
        sp, z = self._screen_poly(pts)
        if sp is None:
            return
        if use_fog:
            color = fog(color, z)
        pygame.draw.polygon(self.surface, color, sp)

    def alpha_poly(self, pts, color, alpha):
        sp, z = self._screen_poly(pts)
        if sp is None:
            return
        xs = [p[0] for p in sp]
        ys = [p[1] for p in sp]
        x0, y0 = int(min(xs)) - 1, int(min(ys)) - 1
        w, h = int(max(xs)) - x0 + 2, int(max(ys)) - y0 + 2
        if w <= 0 or h <= 0 or w > 900 or h > 900:
            return
        tmp = pygame.Surface((w, h), pygame.SRCALPHA)
        pygame.draw.polygon(tmp, (color[0], color[1], color[2], alpha), [(x - x0, y - y0) for x, y in sp])
        self.surface.blit(tmp, (x0, y0))

    def polyline(self, pts, color, width=2):
        prev = None
        for p in pts:
            c = self.to_cam(p)
            if c[2] < NEAR:
                prev = None
                continue
            s = self.project_cam(c)
            if prev is not None:
                pygame.draw.line(self.surface, fog(color, c[2]), prev, s, width)
            prev = s

    def ring_outline(self, pts, color):
        sp, z = self._screen_poly(pts)
        if sp is not None and len(sp) >= 3:
            pygame.draw.lines(self.surface, color, True, sp, 1)


# ----------------------------------------------------------------------------
# Îáúåêòû ñöåíû
# ----------------------------------------------------------------------------
class BoxObj:
    """Ñòàòè÷íûé ïàðàëëåëåïèïåä (ïðåïÿòñòâèå)."""

    def __init__(self, cx, cy, cz, hx, hy, hz, color):
        self.center = (cx, cy, cz)
        self.half = (hx, hy, hz)
        self.min = (cx - hx, cy - hy, cz - hz)
        self.max = (cx + hx, cy + hy, cz + hz)
        self.color = color
        self.faces = []
        for n, idx in BOX_FACES:
            pts = []
            for i in idx:
                pts.append((cx + (hx if i & 4 else -hx),
                            cy + (hy if i & 2 else -hy),
                            cz + (hz if i & 1 else -hz)))
            self.faces.append((n, pts, shade(color, light(n))))

    def render(self, r, t):
        cp = r.pos
        for n, pts, col in self.faces:
            p0 = pts[0]
            if n[0] * (cp[0] - p0[0]) + n[1] * (cp[1] - p0[1]) + n[2] * (cp[2] - p0[2]) <= 0:
                continue
            r.poly(pts, col)

    def occludes(self, cam, p, margin=0.5):
        """Ïåðåñåêàåò ëè îòðåçîê êàìåðà -> òî÷êà (ðàñøèðåííûé) ïàðàëëåëåïèïåä."""
        t0, t1 = 0.0, 1.0
        for i in range(3):
            d = p[i] - cam[i]
            lo, hi = self.min[i] - margin, self.max[i] + margin
            if abs(d) < 1e-9:
                if cam[i] < lo or cam[i] > hi:
                    return False
            else:
                a, b = (lo - cam[i]) / d, (hi - cam[i]) / d
                if a > b:
                    a, b = b, a
                t0, t1 = max(t0, a), min(t1, b)
                if t0 > t1:
                    return False
        return True


class Gate:
    """Êîëüöî-âîðîòà, ÷åðåç êîòîðîå íóæíî ïðîëåòåòü."""
    SEG = 20

    def __init__(self, cx, cy, cz, axis, radius=2.0):
        self.center = (cx, cy, cz)
        self.axis = 0 if axis == "x" else 2     # èíäåêñ îñè, ïåðïåíäèêóëÿðíîé êîëüöó
        self.radius = radius

    def ring_pt(self, rad, ang, off):
        cx, cy, cz = self.center
        a, b = math.cos(ang) * rad, math.sin(ang) * rad
        if self.axis == 2:
            return (cx + a, cy + b, cz + off)
        return (cx + off, cy + b, cz + a)

    def render(self, r, t, state):
        c = self.center
        if r.depth(c) < -self.radius * 1.2:
            return
        if state == "next":
            k = 0.75 + 0.25 * math.sin(t * 6.0)
            col = (int(70 * k), int(255 * k), int(150 * k))
        elif state == "done":
            col = (70, 120, 170)
        else:
            col = (255, 165, 60)
        R, R2, N = self.radius, self.radius - 0.30, self.SEG
        quads = []
        for i in range(N):
            a0 = 2 * math.pi * i / N
            a1 = 2 * math.pi * (i + 1) / N
            for off in (0.12, -0.12):
                quads.append(([self.ring_pt(R, a0, off), self.ring_pt(R, a1, off),
                               self.ring_pt(R2, a1, off), self.ring_pt(R2, a0, off)], shade(col, 1.0)))
            quads.append(([self.ring_pt(R, a0, 0.12), self.ring_pt(R, a1, 0.12),
                           self.ring_pt(R, a1, -0.12), self.ring_pt(R, a0, -0.12)], shade(col, 0.62)))
            quads.append(([self.ring_pt(R2, a0, 0.12), self.ring_pt(R2, a1, 0.12),
                           self.ring_pt(R2, a1, -0.12), self.ring_pt(R2, a0, -0.12)], shade(col, 0.45)))
        keyed = []
        for pts, color in quads:
            cx = sum(p[0] for p in pts) / 4
            cy = sum(p[1] for p in pts) / 4
            cz = sum(p[2] for p in pts) / 4
            keyed.append((r.depth((cx, cy, cz)), pts, color))
        keyed.sort(key=lambda q: -q[0])
        for _, pts, color in keyed:
            r.poly(pts, color)

    def occludes(self, cam, p):
        a = self.axis
        da, db = cam[a] - self.center[a], p[a] - self.center[a]
        if da * db >= 0:
            return False
        t = da / (da - db)
        q = [cam[i] + (p[i] - cam[i]) * t for i in range(3)]
        dx = q[0] - self.center[0]
        dy = q[1] - self.center[1]
        dz = q[2] - self.center[2]
        dd = dx * dx + dy * dy + dz * dz - (dx * dx if a == 0 else dz * dz)
        return dd <= (self.radius + 0.3) ** 2

    def crossed(self, prev, pos):
        a = self.axis
        da, db = prev[a] - self.center[a], pos[a] - self.center[a]
        if da * db >= 0:
            return False
        t = da / (da - db)
        q = [prev[i] + (pos[i] - prev[i]) * t for i in range(3)]
        dx = q[0] - self.center[0]
        dy = q[1] - self.center[1]
        dz = q[2] - self.center[2]
        dd = dy * dy + (dz * dz if a == 0 else dx * dx)
        return dd <= (self.radius * 0.92) ** 2


# ----------------------------------------------------------------------------
# Êîìíàòà
# ----------------------------------------------------------------------------
def build_room():
    """Âîçâðàùàåò ñïèñîê ñòàòè÷íûõ ïîëèãîíîâ (òî÷êè, öâåò): ïîë, ñòåíû, ïîòîëîê, îêíà, ñâåò, ðàçìåòêà."""
    polys = []
    T = 2.0

    # Ïîë: øàõìàòêà 2 x 2 ì
    nx, nz = int(ROOM_W / T), int(ROOM_D / T)
    for i in range(nx):
        for j in range(nz):
            x0, z0 = -HW + i * T, -HD + j * T
            col = (74, 83, 98) if (i + j) % 2 == 0 else (63, 72, 87)
            polys.append(([(x0, 0, z0), (x0 + T, 0, z0), (x0 + T, 0, z0 + T), (x0, 0, z0 + T)], col))

    # Ðàçìåòêà ïîëà: îñè, ïåðèìåòð áåçîïàñíîé çîíû, ïîñàäî÷íàÿ ïëîùàäêà
    y = 0.012
    polys.append(([(-0.07, y, -HD), (0.07, y, -HD), (0.07, y, HD), (-0.07, y, HD)], (150, 130, 60)))
    polys.append(([(-HW, y, -0.07), (HW, y, -0.07), (HW, y, 0.07), (-HW, y, 0.07)], (150, 130, 60)))
    m = 1.0
    for (a, b, c, d) in [(-HW + m, -HD + m, HW - m, -HD + m + 0.12), (-HW + m, HD - m - 0.12, HW - m, HD - m),
                         (-HW + m, -HD + m, -HW + m + 0.12, HD - m), (HW - m - 0.12, -HD + m, HW - m, HD - m)]:
        polys.append(([(a, y, b), (c, y, b), (c, y, d), (a, y, d)], (190, 160, 50)))

    px, pz = SPAWN[0], SPAWN[2]
    circle = lambda r_, yy: [(px + r_ * math.cos(2 * math.pi * k / 24), yy, pz + r_ * math.sin(2 * math.pi * k / 24))
                             for k in range(24)]
    polys.append((circle(2.4, 0.02), (235, 190, 50)))
    polys.append((circle(2.2, 0.03), (44, 50, 62)))
    for (xa, xb, za, zb) in [(-0.85, -0.6, -1.0, 1.0), (0.6, 0.85, -1.0, 1.0), (-0.85, 0.85, -0.13, 0.13)]:
        polys.append(([(px + xa, 0.04, pz + za), (px + xb, 0.04, pz + za),
                       (px + xb, 0.04, pz + zb), (px + xa, 0.04, pz + zb)], (225, 230, 238)))

    # Ïîòîëîê: ïàíåëè 4 x 4 ì
    T2 = 4.0
    for i in range(int(ROOM_W / T2)):
        for j in range(int(ROOM_D / T2)):
            x0, z0 = -HW + i * T2, -HD + j * T2
            col = (46, 52, 66) if (i + j) % 2 == 0 else (40, 46, 59)
            polys.append(([(x0, ROOM_H, z0), (x0 + T2, ROOM_H, z0), (x0 + T2, ROOM_H, z0 + T2), (x0, ROOM_H, z0 + T2)], col))
    for lx in (-12, 0, 12):
        for lz in (-12, 0, 12):
            h = ROOM_H - 0.03
            polys.append(([(lx - 2.2, h, lz - 0.6), (lx + 2.2, h, lz - 0.6), (lx + 2.2, h, lz + 0.6), (lx - 2.2, h, lz + 0.6)],
                          (246, 248, 252)))

    # Ñòåíû: ïàíåëè 4 ì ïî øèðèíå; íèæíÿÿ "ïàíåëü" âûñîòîé 1.6 ì òåìíåå
    walls = [
        # (íà÷àëî, íàïðàâëåíèå âäîëü ñòåíû, öâåò âåðõà, öâåò íèçà)
        ((-HW, -HD), (1, 0), "z-", (118, 134, 160), (84, 96, 118)),    # äàëüíÿÿ  (z = -HD)
        ((-HW, HD), (1, 0), "z+", (126, 140, 150), (90, 102, 112)),    # áëèæíÿÿ  (z = +HD)
        ((-HW, -HD), (0, 1), "x-", (140, 128, 150), (100, 90, 112)),   # ëåâàÿ   (x = -HW)
        ((HW, -HD), (0, 1), "x+", (112, 140, 150), (80, 104, 114)),    # ïðàâàÿ  (x = +HW)
    ]
    for (sx, sz), (dx, dz), tag, top, bot in walls:
        n = int((ROOM_W if dx else ROOM_D) / T2)
        for i in range(n):
            a = (sx + dx * i * T2, sz + dz * i * T2)
            b = (sx + dx * (i + 1) * T2, sz + dz * (i + 1) * T2)
            k = 1.0 if i % 2 == 0 else 0.93
            for (y0, y1, c) in ((0.0, 1.6, bot), (1.6, ROOM_H, top)):
                polys.append(([(a[0], y0, a[1]), (b[0], y0, b[1]), (b[0], y1, b[1]), (a[0], y1, a[1])], shade(c, k)))
        # öâåòíàÿ ïîëîñà-ïëèíòóñ íà âûñîòå 1.6 ì
        pa, pb = (sx, sz), (sx + dx * (ROOM_W if dx else ROOM_D), sz + dz * (ROOM_W if dx else ROOM_D))
        e = 0.015 * (1 if tag in ("z-", "x-") else -1)
        off = (0, e) if tag.startswith("z") else (e, 0)
        polys.append(([(pa[0] + off[0], 1.55, pa[1] + off[1]), (pb[0] + off[0], 1.55, pb[1] + off[1]),
                       (pb[0] + off[0], 1.75, pb[1] + off[1]), (pa[0] + off[0], 1.75, pa[1] + off[1])], (235, 170, 60)))

    # Îêíà íà ïðàâîé (x = +HW) è ëåâîé ñòåíàõ
    for xwall, sgn in ((HW, -1), (-HW, 1)):
        xo = xwall + sgn * 0.02
        for zc in (-12.0, 0.0, 12.0):
            z0, z1, y0, y1 = zc - 3.2, zc + 3.2, 3.6, 8.4
            polys.append(([(xo, y0 - 0.2, z0 - 0.2), (xo, y0 - 0.2, z1 + 0.2), (xo, y1 + 0.2, z1 + 0.2), (xo, y1 + 0.2, z0 - 0.2)], (40, 46, 58)))
            xi = xwall + sgn * 0.04
            ym = (y0 + y1) / 2
            polys.append(([(xi, y0, z0), (xi, y0, z1), (xi, ym, z1), (xi, ym, z0)], (150, 196, 235)))
            polys.append(([(xi, ym, z0), (xi, ym, z1), (xi, y1, z1), (xi, y1, z0)], (190, 222, 248)))
            xf = xwall + sgn * 0.06
            polys.append(([(xf, ym - 0.06, z0), (xf, ym - 0.06, z1), (xf, ym + 0.06, z1), (xf, ym + 0.06, z0)], (40, 46, 58)))
            polys.append(([(xf, y0, zc - 0.06), (xf, y0, zc + 0.06), (xf, y1, zc + 0.06), (xf, y1, zc - 0.06)], (40, 46, 58)))

    return polys


def build_world():
    """Ïðåïÿòñòâèÿ (òîëüêî ïàðàëëåëåïèïåäû, îíè æå ñòîëêíîâåíèÿ) è âîðîòà."""
    boxes = []
    concrete, wood, metal, red = (150, 156, 168), (176, 132, 82), (96, 110, 130), (190, 70, 64)
    # êîëîííû
    for sx in (-8.0, 8.0):
        for sz in (-8.0, 8.0):
            boxes.append(BoxObj(sx, ROOM_H / 2, sz, 0.6, ROOM_H / 2, 0.6, concrete))
            boxes.append(BoxObj(sx, 0.15, sz, 0.8, 0.15, 0.8, (120, 126, 140)))
    # ñòîïêà ÿùèêîâ
    boxes.append(BoxObj(-12, 1.0, 6, 1.0, 1.0, 1.0, wood))
    boxes.append(BoxObj(-12.3, 2.7, 6.1, 0.7, 0.7, 0.7, shade(wood, 1.1)))
    boxes.append(BoxObj(-14.5, 0.6, 4.6, 0.6, 0.6, 0.6, shade(wood, 0.9)))
    # ñòîë
    boxes.append(BoxObj(10, 1.6, -6, 2.2, 0.08, 1.1, (200, 190, 170)))
    for dx in (-1.95, 1.95):
        for dz in (-0.85, 0.85):
            boxes.append(BoxObj(10 + dx, 0.8, -6 + dz, 0.1, 0.8, 0.1, metal))
    # ñòåëëàæ ó ëåâîé ñòåíû
    for sz in (-3.0, 3.0):
        boxes.append(BoxObj(-18.9, 2.0, sz, 0.1, 2.0, 0.1, metal))
    for hy in (0.6, 1.8, 3.0, 4.0):
        boxes.append(BoxObj(-18.9, hy, 0, 0.5, 0.06, 3.1, shade(metal, 1.15)))
    # ïëàòôîðìà ñî ñòóïåíüêîé
    boxes.append(BoxObj(12, 1.25, 12, 3.0, 1.25, 3.0, (110, 128, 170)))
    boxes.append(BoxObj(12, 3.0, 12, 1.2, 0.5, 1.2, red))
    # íèçêèé áàðüåð-ñëàëîì
    boxes.append(BoxObj(-4, 1.0, -2, 0.25, 1.0, 2.0, (230, 200, 70)))
    boxes.append(BoxObj(4, 1.0, 1.5, 0.25, 1.0, 2.0, (230, 200, 70)))

    gates = [
        Gate(0, 2.6, -8, "z"),
        Gate(0, 3.4, 4, "z"),
        Gate(6, 5.0, 14, "z"),
        Gate(14, 3.4, 4, "z"),
        Gate(14, 2.6, -8, "z"),
        Gate(-10, 3.0, -4, "x"),
    ]
    return boxes, gates


# ----------------------------------------------------------------------------
# Ìîäåëü äðîíà
# ----------------------------------------------------------------------------
def _box_part(center, half, color, yaw=0.0):
    cx, cy, cz = center
    hx, hy, hz = half
    cs, sn = math.cos(yaw), math.sin(yaw)
    verts = []
    for i in range(8):
        x = (hx if i & 4 else -hx)
        y = (hy if i & 2 else -hy)
        z = (hz if i & 1 else -hz)
        verts.append(((cx + x * cs + z * sn) * DS, (cy + y) * DS, (cz - x * sn + z * cs) * DS))
    nrm = {(1, 0, 0): (cs, 0, -sn), (-1, 0, 0): (-cs, 0, sn), (0, 1, 0): (0, 1, 0),
           (0, -1, 0): (0, -1, 0), (0, 0, 1): (sn, 0, cs), (0, 0, -1): (-sn, 0, -cs)}
    faces = [(nrm[n], idx, color) for n, idx in BOX_FACES]
    return {"verts": verts, "faces": faces, "center": (cx * DS, cy * DS, cz * DS), "kind": "solid"}


def _cyl_part(cx, y0, cz, radius, height, color, n=8):
    verts = []
    for k in range(n):
        a = 2 * math.pi * k / n
        verts.append(((cx + radius * math.cos(a)) * DS, (y0 + height) * DS, (cz + radius * math.sin(a)) * DS))
    for k in range(n):
        a = 2 * math.pi * k / n
        verts.append(((cx + radius * math.cos(a)) * DS, y0 * DS, (cz + radius * math.sin(a)) * DS))
    faces = [((0, 1, 0), tuple(range(n)), color), ((0, -1, 0), tuple(range(n, 2 * n)), color)]
    for k in range(n):
        a = 2 * math.pi * (k + 0.5) / n
        faces.append(((math.cos(a), 0, math.sin(a)), (k, (k + 1) % n, n + (k + 1) % n, n + k), color))
    return {"verts": verts, "faces": faces, "center": (cx * DS, (y0 + height / 2) * DS, cz * DS), "kind": "solid"}


def build_drone_parts():
    parts = []
    body = (46, 52, 64)
    dark = (30, 34, 42)
    orange = (238, 122, 40)
    parts.append(_box_part((0, 0, 0), (0.14, 0.045, 0.22), body))
    parts.append(_box_part((0, -0.06, -0.02), (0.09, 0.03, 0.14), dark))
    parts.append(_box_part((0, 0.062, 0.02), (0.10, 0.025, 0.15), (214, 221, 232)))
    parts.append(_box_part((0, -0.005, 0.245), (0.04, 0.035, 0.03), (24, 28, 36)))
    parts.append(_box_part((0, -0.005, 0.28), (0.022, 0.022, 0.012), (60, 170, 255)))
    parts.append(_box_part((0, 0.01, -0.225), (0.06, 0.012, 0.008), (60, 230, 140)))
    # ëûæè øàññè
    for sx in (-0.16, 0.16):
        parts.append(_box_part((sx, -0.125, 0), (0.015, 0.012, 0.27), (36, 40, 50)))
        for sz in (-0.15, 0.15):
            parts.append(_box_part((sx, -0.075, sz), (0.012, 0.05, 0.012), (36, 40, 50)))
    # ëó÷è, ìîòîðû, âèíòû
    for sx, sz in ((1, 1), (-1, 1), (1, -1), (-1, -1)):
        front = sz > 0
        col = orange if front else (52, 58, 72)
        parts.append(_box_part((0.17 * sx, 0.02, 0.17 * sz), (0.03, 0.018, 0.26), col, yaw=math.atan2(sx, sz)))
        parts.append(_cyl_part(0.34 * sx, 0.0, 0.34 * sz, 0.058, 0.07, dark))
        parts.append(_cyl_part(0.34 * sx, 0.07, 0.34 * sz, 0.04, 0.025, (150, 160, 176)))
        parts.append({"kind": "prop", "motor": (0.34 * sx * DS, 0.115 * DS, 0.34 * sz * DS),
                      "center": (0.34 * sx * DS, 0.115 * DS, 0.34 * sz * DS), "dir": 1 if (sx * sz) > 0 else -1,
                      "front": front})
    return parts


class DroneModel:
    PROP_R = 0.21 * DS

    def __init__(self):
        self.parts = build_drone_parts()

    def render(self, r, pos, yaw, pitch, roll, spin):
        m = make_matrix(yaw, pitch, roll)
        px, py, pz = pos
        cp = r.pos

        def tw(v):
            return (m[0] * v[0] + m[1] * v[1] + m[2] * v[2] + px,
                    m[3] * v[0] + m[4] * v[1] + m[5] * v[2] + py,
                    m[6] * v[0] + m[7] * v[1] + m[8] * v[2] + pz)

        order = []
        for p in self.parts:
            c = tw(p["center"])
            order.append(((c[0] - cp[0]) ** 2 + (c[1] - cp[1]) ** 2 + (c[2] - cp[2]) ** 2, p))
        order.sort(key=lambda a: -a[0])

        for _, p in order:
            if p["kind"] == "solid":
                wv = [tw(v) for v in p["verts"]]
                for n, idx, col in p["faces"]:
                    nw = mat_apply(m, n)
                    p0 = wv[idx[0]]
                    if nw[0] * (cp[0] - p0[0]) + nw[1] * (cp[1] - p0[1]) + nw[2] * (cp[2] - p0[2]) <= 0:
                        continue
                    r.poly([wv[i] for i in idx], shade(col, light(nw)), use_fog=False)
            else:
                self._render_prop(r, p, tw, spin)

    def _render_prop(self, r, p, tw, spin):
        mx, my, mz = p["motor"]
        ang = spin * p["dir"] + (0.0 if p["front"] else 0.7)
        R = self.PROP_R
        disc = [tw((mx + R * math.cos(2 * math.pi * k / 14), my, mz + R * math.sin(2 * math.pi * k / 14))) for k in range(14)]
        r.alpha_poly(disc, (170, 205, 235), 46)
        for b in range(2):
            a = ang + b * math.pi
            ca, sa = math.cos(a), math.sin(a)
            wv = 0.05 * DS
            quad = [tw((mx + R * ca - wv * sa, my + 0.004, mz + R * sa + wv * ca)),
                    tw((mx + R * ca + wv * sa, my + 0.004, mz + R * sa - wv * ca)),
                    tw((mx + 0.0, my + 0.004, mz + 0.0))]
            r.poly(quad, (205, 214, 228) if p["front"] else (176, 190, 208), use_fog=False)
        r.ring_outline(disc, (120, 150, 182))


# ----------------------------------------------------------------------------
# Ôèçèêà êâàäðîêîïòåðà
# ----------------------------------------------------------------------------
class Quad:
    def __init__(self):
        self.reset()

    def reset(self):
        self.pos = list(SPAWN)
        self.vel = [0.0, 0.0, 0.0]
        self.roll = self.pitch = self.yaw = 0.0
        self.roll_rate = self.pitch_rate = self.yaw_rate = 0.0
        self.target_yaw = 0.0
        self.des_roll = self.des_pitch = 0.0
        self.spin = 0.0
        self.on_ground = False
        self.hit_flash = 0.0

    @property
    def altitude(self):
        return self.pos[1] - FLOOR_Y

    @property
    def speed(self):
        return math.sqrt(self.vel[0] ** 2 + self.vel[2] ** 2)

    def step(self, dt, cmd_roll, cmd_pitch, cmd_yaw, throttle, stab, wind, obstacles):
        """wind = (ax, az, d_roll, d_pitch). Âîçâðàùàåò ñêîðîñòü ñàìîãî ñèëüíîãî óäàðà (ì/ñ)."""
        tilt = math.radians(28)
        t_roll, t_pitch = cmd_roll * tilt, cmd_pitch * tilt
        landed = self.on_ground and throttle <= 0.05
        if landed:
            t_roll = t_pitch = 0.0
        self.des_roll = t_roll + wind[2]
        self.des_pitch = t_pitch + wind[3]

        # Óãëîâàÿ äèíàìèêà âòîðîãî ïîðÿäêà (ñî ñòàáèëèçàöèåé - ñèëüíåå äåìïôèðîâàíèå)
        k = 6.0 if stab else 2.4
        damp = 4.2 if stab else 0.9
        self.roll_rate += (k * (self.des_roll - self.roll) - damp * self.roll_rate) * dt
        self.pitch_rate += (k * (self.des_pitch - self.pitch) - damp * self.pitch_rate) * dt
        self.target_yaw += cmd_yaw * dt * 1.8
        self.yaw_rate += (3.0 * (self.target_yaw - self.yaw) - 2.5 * self.yaw_rate) * dt
        self.roll += self.roll_rate * dt
        self.pitch += self.pitch_rate * dt
        self.yaw += self.yaw_rate * dt

        # Ãîðèçîíòàëüíîå óñêîðåíèå îò íàêëîíà (â ñèñòåìå êîîðäèíàò êóðñà äðîíà)
        sy, cy = math.sin(self.yaw), math.cos(self.yaw)
        a_f = G * math.tan(max(-1.1, min(1.1, self.pitch))) * 0.9
        a_r = G * math.tan(max(-1.1, min(1.1, self.roll))) * 0.9
        ax = a_f * sy + a_r * cy + wind[0]
        az = a_f * cy - a_r * sy + wind[1]
        drag = 0.55 if stab else 0.18
        if stab:    # àâòîòîðìîæåíèå, êîãäà ñòèêè îòïóùåíû
            drag += 1.6 * (1.0 - min(1.0, math.hypot(cmd_roll, cmd_pitch) * 3.0))
        if self.on_ground:
            drag += 4.0
        self.vel[0] += (ax - drag * self.vel[0]) * dt
        self.vel[2] += (az - drag * self.vel[2]) * dt

        # Âåðòèêàëü: ñî ñòàáèëèçàöèåé - óäåðæàíèå âûñîòû, áåç íå¸ - "ñûðàÿ" òÿãà
        if stab:
            self.vel[1] += 8.0 * (throttle * 3.5 - self.vel[1]) * dt
        else:
            self.vel[1] += (throttle * 8.0 - 1.4 - 0.35 * self.vel[1]) * dt

        sp = self.speed
        if sp > 12.0:
            self.vel[0] *= 12.0 / sp
            self.vel[2] *= 12.0 / sp

        for i in range(3):
            self.pos[i] += self.vel[i] * dt

        impact = 0.0
        # Ñòåíû, ïîë, ïîòîëîê
        lim_x, lim_z = HW - DRONE_R, HD - DRONE_R
        for i, lim in ((0, lim_x), (2, lim_z)):
            if self.pos[i] > lim:
                self.pos[i] = lim
                impact = max(impact, self.vel[i]); self.vel[i] = -0.25 * abs(self.vel[i])
            elif self.pos[i] < -lim:
                self.pos[i] = -lim
                impact = max(impact, -self.vel[i]); self.vel[i] = 0.25 * abs(self.vel[i])
        ceil = ROOM_H - 0.35
        if self.pos[1] > ceil:
            self.pos[1] = ceil
            impact = max(impact, self.vel[1]); self.vel[1] = -0.2 * abs(self.vel[1])
        self.on_ground = False
        if self.pos[1] <= FLOOR_Y:
            self.pos[1] = FLOOR_Y
            if self.vel[1] < 0:
                impact = max(impact, -self.vel[1] * 0.8)
                self.vel[1] = 0.0
            self.on_ground = True

        # Ïðåïÿòñòâèÿ: ñôåðà ïðîòèâ AABB
        for b in obstacles:
            cx = min(max(self.pos[0], b.min[0]), b.max[0])
            cy_ = min(max(self.pos[1], b.min[1]), b.max[1])
            cz = min(max(self.pos[2], b.min[2]), b.max[2])
            dx, dy, dz = self.pos[0] - cx, self.pos[1] - cy_, self.pos[2] - cz
            d2 = dx * dx + dy * dy + dz * dz
            if d2 >= DRONE_R * DRONE_R:
                continue
            if d2 < 1e-9:
                n = (0.0, 1.0, 0.0); pen = DRONE_R
            else:
                d = math.sqrt(d2)
                n = (dx / d, dy / d, dz / d); pen = DRONE_R - d
            for i in range(3):
                self.pos[i] += n[i] * pen
            vn = self.vel[0] * n[0] + self.vel[1] * n[1] + self.vel[2] * n[2]
            if vn < 0:
                impact = max(impact, -vn)
                for i in range(3):
                    self.vel[i] -= 1.3 * vn * n[i]

        idle = self.on_ground and throttle <= 0.05
        self.spin += dt * (14.0 if idle else 70.0 + 30.0 * max(0.0, throttle))
        self.hit_flash = max(0.0, self.hit_flash - dt)
        if impact > 1.2:
            self.hit_flash = 0.4
        return impact


# ----------------------------------------------------------------------------
# Êàìåðà
# ----------------------------------------------------------------------------
class CameraRig:
    MODES = ["CHASE", "ORBIT", "ROOM", "FPV"]

    def __init__(self):
        self.mode = 0
        self.pos = [0.0, 3.0, -20.0]
        self.yaw, self.pitch, self.roll = 0.0, 0.2, 0.0
        self.fov = 72.0
        self.heading = 0.0
        self.focus = list(SPAWN)
        self.chase_off, self.chase_el, self.chase_dist = 0.0, 0.30, 5.5
        self.orbit_az, self.orbit_el, self.orbit_dist = 0.6, 0.35, 6.5
        self.room_az, self.room_el, self.room_dist = math.radians(38), 0.55, 30.0

    @property
    def name(self):
        return self.MODES[self.mode]

    def cycle(self):
        self.mode = (self.mode + 1) % len(self.MODES)

    def drag(self, dx, dy):
        if self.name == "CHASE":
            self.chase_off -= dx * 0.006
            self.chase_el = max(0.03, min(1.3, self.chase_el + dy * 0.004))
        elif self.name == "ORBIT":
            self.orbit_az -= dx * 0.006
            self.orbit_el = max(-0.2, min(1.45, self.orbit_el + dy * 0.005))
        elif self.name == "ROOM":
            self.room_az -= dx * 0.006
            self.room_el = max(0.05, min(1.4, self.room_el + dy * 0.005))

    def zoom(self, amount):
        f = 0.9 ** amount
        if self.name == "CHASE":
            self.chase_dist = max(2.0, min(20.0, self.chase_dist * f))
        elif self.name == "ORBIT":
            self.orbit_dist = max(2.0, min(30.0, self.orbit_dist * f))
        elif self.name == "ROOM":
            self.room_dist = max(8.0, min(60.0, self.room_dist * f))

    def update(self, dt, q):
        k = 1.0 - math.exp(-dt * 6.0)
        tgt = (q.pos[0], q.pos[1], q.pos[2])
        self.fov = 72.0
        if self.name == "CHASE":
            self.heading += wrap_pi(q.yaw - self.heading) * k
            a = self.heading + self.chase_off
            d, el = self.chase_dist, self.chase_el
            want = (tgt[0] - math.sin(a) * d * math.cos(el),
                    tgt[1] + d * math.sin(el) + 0.4,
                    tgt[2] - math.cos(a) * d * math.cos(el))
            for i in range(3):
                self.pos[i] += (want[i] - self.pos[i]) * k
            look = (tgt[0] + math.sin(a) * 1.5, tgt[1], tgt[2] + math.cos(a) * 1.5)
            self.roll = 0.0
        elif self.name == "ORBIT":
            for i in range(3):
                self.focus[i] += (tgt[i] - self.focus[i]) * k
            d, el, az = self.orbit_dist, self.orbit_el, self.orbit_az
            want = (self.focus[0] + d * math.sin(az) * math.cos(el), self.focus[1] + d * math.sin(el),
                    self.focus[2] + d * math.cos(az) * math.cos(el))
            for i in range(3):
                self.pos[i] += (want[i] - self.pos[i]) * k
            look = tuple(self.focus)
            self.roll = 0.0
        elif self.name == "ROOM":
            c = (0.0, 2.5, 0.0)
            d, el, az = self.room_dist, self.room_el, self.room_az
            want = (c[0] + d * math.sin(az) * math.cos(el), c[1] + d * math.sin(el), c[2] + d * math.cos(az) * math.cos(el))
            for i in range(3):
                self.pos[i] += (want[i] - self.pos[i]) * k
            for i in range(3):
                self.focus[i] += (tgt[i] - self.focus[i]) * k
            look = tuple(c[i] + (self.focus[i] - c[i]) * 0.75 for i in range(3))
            self.roll = 0.0
        else:  # FPV
            off = rot_vec((0, 0.07 * DS, 0.26 * DS), q.yaw, q.pitch, q.roll)
            self.pos = [tgt[0] + off[0], tgt[1] + off[1], tgt[2] + off[2]]
            self.yaw = q.yaw
            self.pitch = q.pitch - 0.42      # êàìåðà FPV ïðèïîäíÿòà, êàê íà ãîíî÷íûõ äðîíàõ
            self.roll = q.roll * 0.9
            self.fov = 100.0
            return
        # áåçîïàñíûå ãðàíèöû êàìåðû âíóòðè êîìíàòû
        self.pos[0] = max(-HW + 0.5, min(HW - 0.5, self.pos[0]))
        self.pos[2] = max(-HD + 0.5, min(HD - 0.5, self.pos[2]))
        self.pos[1] = max(0.4, min(ROOM_H - 0.4, self.pos[1]))
        dx, dy, dz = look[0] - self.pos[0], look[1] - self.pos[1], look[2] - self.pos[2]
        self.yaw = math.atan2(dx, dz)
        self.pitch = math.atan2(-dy, math.hypot(dx, dz))


# ----------------------------------------------------------------------------
# HUD
# ----------------------------------------------------------------------------
_panel_cache = {}


def panel(screen, rect, alpha=150, radius=10):
    x, y, w, h = [int(v) for v in rect]
    key = (w, h, alpha, radius)
    surf = _panel_cache.get(key)
    if surf is None:
        surf = pygame.Surface((w, h), pygame.SRCALPHA)
        pygame.draw.rect(surf, (10, 16, 26, alpha), (0, 0, w, h), border_radius=radius)
        pygame.draw.rect(surf, (70, 92, 120, min(255, alpha + 40)), (0, 0, w, h), 1, border_radius=radius)
        _panel_cache[key] = surf
    screen.blit(surf, (x, y))


def draw_text(screen, font, text, x, y, color=(220, 230, 242)):
    screen.blit(font.render(str(text), True, color), (x, y))


def draw_graph(screen, rect, values, title, color, font):
    x, y, w, h = rect
    panel(screen, rect, 140, 8)
    draw_text(screen, font, title, x + 8, y + 5, (170, 190, 210))
    mid = y + h // 2 + 8
    pygame.draw.line(screen, (64, 78, 96), (x + 8, mid), (x + w - 8, mid), 1)
    if len(values) > 1:
        mx = max(1.0, max(abs(v) for v in values))
        pts = []
        for i, v in enumerate(values):
            pts.append((int(x + 8 + i * (w - 16) / (len(values) - 1)), int(mid - (v / mx) * (h * 0.30))))
        pygame.draw.lines(screen, color, False, pts, 2)


def draw_minimap(screen, rect, boxes, gates, next_gate, q, trail, wind_on, wind_vec, small):
    x, y, s, _ = rect
    panel(screen, rect, 170, 10)
    sc = (s - 16) / ROOM_W

    def m(px, pz):
        return (x + 8 + (px + HW) * sc, y + 8 + (HD - pz) * sc)

    pygame.draw.rect(screen, (30, 40, 56), (x + 8, y + 8, ROOM_W * sc, ROOM_D * sc))
    for b in boxes:
        if b.max[1] - b.min[1] < 0.3:
            continue
        a, c = m(b.min[0], b.max[2]), m(b.max[0], b.min[2])
        pygame.draw.rect(screen, (96, 108, 128), (a[0], a[1], max(2, c[0] - a[0]), max(2, c[1] - a[1])))
    for i, g in enumerate(gates):
        cx, cz = g.center[0], g.center[2]
        if g.axis == 2:
            a, c = m(cx - g.radius, cz), m(cx + g.radius, cz)
        else:
            a, c = m(cx, cz - g.radius), m(cx, cz + g.radius)
        col = (70, 255, 150) if i == next_gate else (255, 165, 60)
        pygame.draw.line(screen, col, a, c, 3)
        draw_text(screen, small, str(i + 1), (a[0] + c[0]) / 2 + 4, (a[1] + c[1]) / 2 - 14, col)
    if len(trail) > 2:
        pts = [m(p[0], p[2]) for p in list(trail)[-150:]]
        pygame.draw.lines(screen, (80, 190, 255), False, pts, 1)
    px, py = m(q.pos[0], q.pos[2])
    d = (math.sin(q.yaw), -math.cos(q.yaw))
    n = (-d[1], d[0])
    tip = (px + d[0] * 10, py + d[1] * 10)
    l = (px - d[0] * 6 + n[0] * 6, py - d[1] * 6 + n[1] * 6)
    rr = (px - d[0] * 6 - n[0] * 6, py - d[1] * 6 - n[1] * 6)
    pygame.draw.polygon(screen, (255, 200, 70), [tip, l, rr])
    if wind_on:
        cx, cy = x + s - 30, y + 26
        pygame.draw.line(screen, (120, 220, 255), (cx, cy), (cx + wind_vec[0] * 7, cy - wind_vec[1] * 7), 2)
        draw_text(screen, small, "WIND", cx - 14, cy + 14, (120, 220, 255))


# ----------------------------------------------------------------------------
# Îòðèñîâêà 3D-ñöåíû
# ----------------------------------------------------------------------------
def render_scene(r, screen, rig, room_polys, boxes, gates, next_gate, drone_model, q, trail, t):
    r.set_camera(rig.pos, rig.yaw, rig.pitch, rig.roll, rig.fov, screen)
    screen.fill(FOG_COLOR)

    for pts, col in room_polys:
        r.poly(pts, col)

    # òåíü íà ïîëó
    alt = max(0.0, q.altitude)
    rad = DRONE_R * (0.9 + alt * 0.07)
    shadow = [(q.pos[0] + rad * math.cos(2 * math.pi * k / 14), 0.05, q.pos[2] + rad * math.sin(2 * math.pi * k / 14))
              for k in range(14)]
    r.alpha_poly(shadow, (0, 0, 0), int(max(40, 150 - alt * 14)))

    # ñëåä ïîë¸òà
    tr = list(trail)
    if len(tr) > 1:
        chunk = max(2, len(tr) // 4)
        for i, col in enumerate(((40, 100, 150), (55, 140, 200), (70, 180, 240), (110, 220, 255))):
            seg = tr[max(0, i * chunk - 1): (i + 1) * chunk + 1] if i < 3 else tr[max(0, 3 * chunk - 1):]
            r.polyline(seg, col, 2)

    # ñîðòèðîâêà îáúåêòîâ (äàëüíèå ïåðâûìè); äðîí âñòàâëÿåòñÿ ñ ó÷¸òîì ïåðåêðûòèÿ
    cp = r.pos
    objs = []
    for b in boxes:
        c = b.center
        objs.append(((c[0] - cp[0]) ** 2 + (c[1] - cp[1]) ** 2 + (c[2] - cp[2]) ** 2, b, None))
    for i, g in enumerate(gates):
        c = g.center
        state = "next" if i == next_gate else ("done" if i < next_gate else "todo")
        objs.append(((c[0] - cp[0]) ** 2 + (c[1] - cp[1]) ** 2 + (c[2] - cp[2]) ** 2, g, state))
    objs.sort(key=lambda o: -o[0])

    draw_drone = rig.name != "FPV"
    before, after = [], []
    for o in objs:
        if draw_drone and o[1].occludes(cp, q.pos):
            after.append(o)
        else:
            before.append(o)
    for _, obj, state in before:
        obj.render(r, t) if state is None else obj.render(r, t, state)
    if draw_drone:
        drone_model.render(r, q.pos, q.yaw, q.pitch, q.roll, q.spin)
    for _, obj, state in after:
        obj.render(r, t) if state is None else obj.render(r, t, state)


# ----------------------------------------------------------------------------
# Ãëàâíàÿ ïðîãðàììà
# ----------------------------------------------------------------------------
def main():
    pygame.init()
    pygame.joystick.init()
    screen = pygame.display.set_mode((1280, 800), pygame.RESIZABLE)
    pygame.display.set_caption("SMART DRONE SIMULATOR 3D - educational virtual model")
    clock = pygame.time.Clock()
    font = pygame.font.SysFont("Arial", 17)
    small = pygame.font.SysFont("Arial", 13)
    big = pygame.font.SysFont("Arial", 26, bold=True)

    threading.Thread(target=start_server, daemon=True).start()
    phone_url = f"http://{local_ip()}:{PORT}"
    threading.Thread(target=tunnel_worker, daemon=True).start()
    shown_url = phone_url
    qr_surf = make_qr_surface(shown_url, box_size=3, border=2)

    room_polys = build_room()
    boxes, gates = build_world()
    drone_model = DroneModel()
    renderer = Renderer()
    rig = CameraRig()
    q = Quad()

    mode = "GAMEPAD"
    last_phone_mode = None
    stabilization = True
    wind_on = False
    wind_phase = 0.0
    show_hud = True
    recording = False
    records, record_start, last_log = [], 0.0, 0.0
    hist_roll, hist_pitch, hist_err = deque(maxlen=150), deque(maxlen=150), deque(maxlen=150)
    trail = deque(maxlen=500)
    last_trail = tuple(q.pos)

    next_gate, gates_passed, collisions = 0, 0, 0
    lap_start, lap_time, best_lap = None, None, None
    hit_cd = 0.0
    dragging = False

    joystick = None
    status = "Connect a gamepad or open the phone link"
    try:
        if pygame.joystick.get_count():
            joystick = pygame.joystick.Joystick(0)
            joystick.init()
            status = f"Gamepad: {joystick.get_name()}"
    except pygame.error:
        joystick = None

    def do_reset():
        nonlocal next_gate, gates_passed, collisions, lap_start, lap_time
        q.reset()
        trail.clear()
        next_gate, gates_passed, collisions = 0, 0, 0
        lap_start, lap_time = None, None

    running = True
    last_time = time.time()
    t_sim = 0.0

    while running:
        now = time.time()
        dt = max(0.001, min(0.04, now - last_time))
        last_time = now
        t_sim += dt
        w, h = screen.get_size()

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                k = event.key
                if k == pygame.K_ESCAPE: running = False
                elif k == pygame.K_1: mode = "GAMEPAD"
                elif k in (pygame.K_2, pygame.K_3): mode = "PHONE"
                elif k == pygame.K_4: stabilization = not stabilization
                elif k == pygame.K_f: wind_on = not wind_on
                elif k == pygame.K_c: rig.cycle()
                elif k == pygame.K_h: show_hud = not show_hud
                elif k == pygame.K_t: trail.clear()
                elif k == pygame.K_F11: pygame.display.toggle_fullscreen()
                elif k == pygame.K_r:
                    recording = not recording
                    if recording:
                        records, record_start = [], now
                elif k == pygame.K_SPACE:
                    do_reset()
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                dragging = True
            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                dragging = False
            elif event.type == pygame.MOUSEMOTION and dragging:
                rig.drag(event.rel[0], event.rel[1])
            elif event.type == pygame.MOUSEWHEEL:
                rig.zoom(event.y)
            elif event.type == pygame.JOYBUTTONDOWN:
                if event.button == BTN_CAMERA: rig.cycle()
                elif event.button == BTN_STAB: stabilization = not stabilization
                elif event.button == BTN_RESET: do_reset()
                elif event.button == BTN_WIND: wind_on = not wind_on
            elif event.type == pygame.JOYDEVICEADDED:
                try:
                    joystick = pygame.joystick.Joystick(event.device_index)
                    joystick.init()
                    status = f"Gamepad connected: {joystick.get_name()}"
                except pygame.error:
                    pass
            elif event.type == pygame.JOYDEVICEREMOVED:
                joystick, status = None, "Gamepad disconnected"

        if net["url"] and net["url"] != shown_url:
            shown_url = net["url"]
            qr_surf = make_qr_surface(shown_url, box_size=3, border=2)

        keys = pygame.key.get_pressed()

        with lock:
            if shared.phone_connected and now - shared.phone_last > PHONE_TIMEOUT:
                shared.phone_connected = False
            phone_connected = shared.phone_connected
            phone_roll, phone_pitch = shared.phone_roll, shared.phone_pitch
            t_roll, t_pitch = shared.touch_roll, shared.touch_pitch
            t_yaw, t_thr = shared.touch_yaw, shared.touch_throttle
            phone_mode = shared.mode
            cmds = shared.commands[:]
            shared.commands.clear()
            shared.wind, shared.stabilization = wind_on, stabilization

        for c in cmds:
            if c == "stabilization": stabilization = not stabilization
            elif c == "wind": wind_on = not wind_on
            elif c == "reset": do_reset()
            elif c == "camera": rig.cycle()

        if phone_connected and phone_mode != last_phone_mode:
            mode = phone_mode
            last_phone_mode = phone_mode
        if not phone_connected:
            last_phone_mode = None

        # ---- êîìàíäû óïðàâëåíèÿ ----
        raw_roll = raw_pitch = raw_yaw = raw_thr = 0.0
        if mode == "GAMEPAD":
            if joystick and joystick.get_init():
                try:
                    n = joystick.get_numaxes()
                    ax = lambda i: joystick.get_axis(i) if i < n else 0.0
                    dz = lambda v: 0.0 if abs(v) < 0.08 else v
                    expo = lambda v: math.copysign(abs(v) ** 1.4, v)
                    raw_yaw = expo(dz(ax(AXIS_YAW)))
                    raw_thr = expo(dz(-ax(AXIS_THROTTLE)))
                    raw_roll = expo(dz(ax(AXIS_ROLL)))
                    raw_pitch = expo(dz(-ax(AXIS_PITCH)))
                    if joystick.get_numhats():
                        hx, hy = joystick.get_hat(0)
                        if rig.name == "CHASE": rig.chase_off -= hx * dt * 1.5
                        elif rig.name == "ORBIT": rig.orbit_az -= hx * dt * 1.5
                        elif rig.name == "ROOM": rig.room_az -= hx * dt * 1.5
                        if hy: rig.drag(0, -hy * dt * 150)
                    if joystick.get_numbuttons() > max(BTN_ZOOM_IN, BTN_ZOOM_OUT):
                        if joystick.get_button(BTN_ZOOM_IN): rig.zoom(dt * 12)
                        if joystick.get_button(BTN_ZOOM_OUT): rig.zoom(-dt * 12)
                except pygame.error:
                    joystick = None
        elif mode == "GYROSCOPE":
            raw_roll, raw_pitch = phone_roll, phone_pitch
            raw_yaw, raw_thr = t_yaw, t_thr
        else:  # PHONE / TOUCH: âèðòóàëüíûé ãåéìïàä è ãèðîñêîï òåëåôîíà (óæå ñëîæåíû íà òåëåôîíå)
            raw_roll, raw_pitch = t_roll, t_pitch
            raw_yaw, raw_thr = t_yaw, t_thr

        # êëàâèàòóðà ðàáîòàåò âñåãäà êàê çàïàñíîé âàðèàíò (ñóììèðóåòñÿ ñ îñòàëüíûì)
        kb = lambda a, b: (1.0 if keys[a] else 0.0) - (1.0 if keys[b] else 0.0)
        raw_roll += kb(pygame.K_RIGHT, pygame.K_LEFT)
        raw_pitch += kb(pygame.K_UP, pygame.K_DOWN)
        raw_yaw += kb(pygame.K_d, pygame.K_a)
        raw_thr += kb(pygame.K_w, pygame.K_s)

        raw_roll, raw_pitch = clamp(raw_roll, -1, 1), clamp(raw_pitch, -1, 1)
        raw_yaw, raw_thr = clamp(raw_yaw, -1, 1), clamp(raw_thr, -1, 1)

        # ---- âåòåð (âèðòóàëüíûé) ----
        wind_phase += dt
        if wind_on:
            wa = (math.sin(wind_phase * 0.37) * 1.4 + math.sin(wind_phase * 1.3) * 0.6,
                  math.cos(wind_phase * 0.29) * 1.4 + math.cos(wind_phase * 1.1) * 0.5)
            wind = (wa[0], wa[1], math.sin(wind_phase * 1.7) * 0.13, math.cos(wind_phase * 1.3) * 0.10)
        else:
            wa, wind = (0.0, 0.0), (0.0, 0.0, 0.0, 0.0)

        prev_pos = tuple(q.pos)
        impact = q.step(dt, raw_roll, raw_pitch, raw_yaw, raw_thr, stabilization, wind, boxes)
        hit_cd = max(0.0, hit_cd - dt)
        if impact > 1.2 and hit_cd == 0.0:
            collisions += 1
            hit_cd = 0.4

        # ---- âîðîòà ----
        if next_gate < len(gates) and gates[next_gate].crossed(prev_pos, q.pos):
            if lap_start is None:
                lap_start = now
            next_gate += 1
            gates_passed += 1
            if next_gate >= len(gates):
                lap_time = now - lap_start
                best_lap = lap_time if best_lap is None else min(best_lap, lap_time)
                next_gate, lap_start = 0, None
        cur_lap = (now - lap_start) if lap_start is not None else (lap_time or 0.0)

        # ---- ñëåä, ãðàôèêè, çàïèñü ----
        if math.dist(prev_pos, q.pos) > 0 and math.dist(last_trail, q.pos) > 0.25:
            trail.append(tuple(q.pos))
            last_trail = tuple(q.pos)
        err = math.degrees(math.hypot(q.des_roll - q.roll, q.des_pitch - q.pitch))
        hist_roll.append(math.degrees(q.roll)); hist_pitch.append(math.degrees(q.pitch)); hist_err.append(err)
        if recording and now - last_log > 0.05:
            records.append([now - record_start, math.degrees(q.roll), math.degrees(q.pitch), math.degrees(q.yaw),
                            math.degrees(q.des_roll), math.degrees(q.des_pitch), err,
                            q.pos[0], q.altitude, q.pos[2], q.speed, mode])
            last_log = now

        # ---- ðåíäåð ----
        rig.update(dt, q)
        render_scene(renderer, screen, rig, room_polys, boxes, gates, next_gate, drone_model, q, trail, t_sim)

        if q.hit_flash > 0:
            fl = pygame.Surface((w, h), pygame.SRCALPHA)
            fl.fill((255, 60, 40, int(110 * q.hit_flash / 0.4)))
            screen.blit(fl, (0, 0))

        if show_hud:
            draw_text(screen, big, "SMART DRONE 3D", 22, 14, (235, 243, 250))
            draw_text(screen, small, "EDUCATIONAL VIRTUAL MODEL  -  NO REAL AIRCRAFT CONTROL", 24, 46, (150, 175, 200))
            mcol = (75, 205, 160) if mode == "GAMEPAD" else (85, 175, 255)
            draw_text(screen, font, f"CONTROL: {mode}", 24, 66, mcol)
            draw_text(screen, font, f"CAMERA: {rig.name}   FPS {clock.get_fps():.0f}", 24, 88, (200, 210, 225))

            tx, ty, tw_, th_ = 16, 118, 215, 306
            panel(screen, (tx, ty, tw_, th_), 150)
            draw_text(screen, small, "LIVE TELEMETRY", tx + 14, ty + 10, (150, 175, 200))
            rows = [("ROLL", f"{math.degrees(q.roll):+.1f}°"), ("PITCH", f"{math.degrees(q.pitch):+.1f}°"),
                    ("YAW", f"{math.degrees(q.yaw) % 360:.0f}°"), ("ALTITUDE", f"{q.altitude:.2f} m"),
                    ("SPEED", f"{q.speed:.1f} m/s"), ("POSITION", f"{q.pos[0]:+.1f} / {q.pos[2]:+.1f} m"),
                    ("STABILIZATION", "ON" if stabilization else "OFF"), ("WIND", "ON" if wind_on else "OFF")]
            for i, (lab, val) in enumerate(rows):
                yy = ty + 32 + i * 33
                draw_text(screen, small, lab, tx + 14, yy, (130, 155, 180))
                vc = (225, 235, 245)
                if lab == "STABILIZATION": vc = (90, 220, 150) if stabilization else (240, 120, 100)
                draw_text(screen, font, val, tx + 14, yy + 13, vc)
            conn = "CONNECTED" if phone_connected else "WAITING"
            draw_text(screen, small, f"PHONE: {conn}", tx + 14, ty + th_ - 20, (80, 210, 150) if phone_connected else (210, 160, 90))

            gw = 280
            panel(screen, (w // 2 - gw // 2, 12, gw, 62), 150)
            draw_text(screen, font, f"GATES  {gates_passed}   NEXT: {next_gate + 1}/{len(gates)}", w // 2 - gw // 2 + 14, 18, (120, 255, 190))
            bl = f"   BEST {best_lap:.1f}s" if best_lap else ""
            draw_text(screen, small, f"LAP {cur_lap:5.1f}s{bl}   HITS {collisions}", w // 2 - gw // 2 + 14, 44, (200, 210, 225))
            if recording:
                pygame.draw.circle(screen, (235, 60, 60), (w // 2 - 40, 92), 6)
                draw_text(screen, small, "REC", w // 2 - 28, 85, (235, 120, 120))

            ms = 210
            draw_minimap(screen, (w - ms - 16, 14, ms, ms), boxes, gates, next_gate, q, trail, wind_on, wa, small)

            gwid = max(150, min(230, (w - 340) // 3))
            for i, (vals, title, col) in enumerate(((hist_roll, "ROLL", (80, 185, 255)),
                                                    (hist_pitch, "PITCH", (90, 210, 170)),
                                                    (hist_err, "STABILITY ERROR", (245, 180, 80)))):
                draw_graph(screen, (16 + i * (gwid + 8), h - 128, gwid, 74), list(vals), title, col, small)

            help_txt = ("1 Gamepad | 2 Phone | 4 Stab | F Wind | C Camera | R Rec | T Clear trail | "
                        "SPACE Reset | H HUD | F11 Fullscreen | Mouse: rotate/zoom camera | ESC")
            draw_text(screen, small, help_txt, 16, h - 44, (170, 190, 210))
            draw_text(screen, small, "Keyboard: arrows = roll/pitch, A/D = yaw, W/S = altitude   |   "
                      f"Phone: {shown_url}" + ("" if net["url"] else f"  [{net['status']}]"), 16, h - 24, (100, 170, 220))

            qx, qy = w - qr_surf.get_width() - 20, h - qr_surf.get_height() - 22
            pygame.draw.rect(screen, (255, 255, 255), (qx - 4, qy - 4, qr_surf.get_width() + 8, qr_surf.get_height() + 8), border_radius=6)
            screen.blit(qr_surf, (qx, qy))
            draw_text(screen, small, "PHONE (internet)" if net["url"] else "PHONE (wait...)", qx - 20, qy - 20, (150, 185, 215))
        else:
            draw_text(screen, small, "H - show HUD", 16, h - 24, (150, 170, 190))

        pygame.display.flip()
        clock.tick(60)

    if records:
        with open(os.path.join(BASE_DIR, "flight_log.csv"), "w", newline="", encoding="utf-8") as f:
            wr = csv.writer(f)
            wr.writerow(["time_s", "roll_deg", "pitch_deg", "yaw_deg", "target_roll_deg", "target_pitch_deg",
                         "error_deg", "x_m", "altitude_m", "z_m", "speed_mps", "mode"])
            wr.writerows(records)
    pygame.quit()


if __name__ == "__main__":
    main()

    
