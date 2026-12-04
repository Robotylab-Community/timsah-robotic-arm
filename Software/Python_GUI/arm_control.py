# RobotyLAB Control Center - 5-DOF robot kol kontrol paneli
#
# STM32 protokolu (115200, 8N1):
#   S<servo 1-6>:<aci 0-180>\n    ornek: S1:150
#   STOP\n                        acil durdurma (firmware destekliyorsa)
# Servolar: 1 Base, 2 Shoulder, 3 Elbow, 4 Wrist Pitch, 5 Wrist Roll, 6 Gripper

import math
import os
import queue
import random
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
from tkinter import ttk, messagebox

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

try:
    from PIL import Image, ImageTk, ImageEnhance
except ImportError:
    Image = ImageTk = ImageEnhance = None

BAUD_RATE = 115200
L1 = 15.0   # ust kol, cm
L2 = 15.0   # on kol, cm
L3 = 9.0    # bilek + tutucu (sadece cizim icin), cm
GRIPPER_OPEN = 180
GRIPPER_CLOSE = 0

BOOT_WAIT_S = 4.0       # acilista "> " gelmezse en fazla bu kadar bekle
PROMPT_WAIT_S = 0.08    # her komuttan sonra "> " bekleme suresi
MIN_GAP_S = 0.004

JOINTS = ["Base", "Shoulder", "Elbow", "Wrist Pitch", "Wrist Roll", "Gripper"]
JOINT_LIMITS = [(0, 180)] * 6
SHOULDER, ELBOW, WRIST, ROLL, GRIP = 1, 2, 3, 4, 5

PRESETS = {
    "Home":     [0, 35, 90, 90, 90, 50],
    "Pick Up":  [90, 50, 70, 90, 90, GRIPPER_OPEN],
    "Drop Off": [150, 35, 100, 90, 90, GRIPPER_OPEN],
    "Inspect":  [90, 30, 110, 90, 90, GRIPPER_CLOSE],
}

HERE = os.path.dirname(os.path.abspath(__file__))
THEME_FILE = os.path.join(HERE, ".arm_gui_theme")
BG_IMAGE_NAMES = ["flowers.jpg", "flowers.jpeg", "flowers.png",
                  "background.jpg", "background.jpeg", "background.png"]
FONT = "Segoe UI"

# SHELL: robotun acik renk govdesi, NAVY: koyu parcalar
THEMES = {
    "light": dict(
        IS_DARK=False,
        BG="#f1f4f9", PANEL="#e6ebf3", CARD="#ffffff", BORDER="#cfd8e6",
        TEXT="#142038", MUTED="#66728a", TRACK="#d6deeb",
        ACCENT="#2f6bff", ACCENT2="#7c4dff", GREEN="#0f9d6b", RED="#e0334c", AMBER="#d98a0b",
        ON_ACCENT="#ffffff", SHELL="#ffffff", NAVY="#16294d",
        ICON="◆", IMG_MODE="fade",
        FLOWER_BG="#e9eef7", FLOWER_SHADES=["#d3dcec", "#c4d0e6"],
        FLOWER_EDGE="#cdd7ea", FLOWER_CENTER="#ffffff",
    ),
    "dark": dict(
        IS_DARK=True,
        BG="#0c1016", PANEL="#151b24", CARD="#10151c", BORDER="#2a3342",
        TEXT="#e8eef7", MUTED="#8b98ab", TRACK="#232c3a",
        ACCENT="#5aa2ff", ACCENT2="#b794ff", GREEN="#3ddc97", RED="#ff5c75", AMBER="#f5b942",
        ON_ACCENT="#0c1016", SHELL="#e7edf6", NAVY="#28477f",
        ICON="◆", IMG_MODE="dim",
        FLOWER_BG="#090c11", FLOWER_SHADES=["#1b2330", "#222c3b"],
        FLOWER_EDGE="#1b2432", FLOWER_CENTER="#2a3342",
    ),
    "pink": dict(
        IS_DARK=False,
        BG="#fdf0f4", PANEL="#fbe3ea", CARD="#ffffff", BORDER="#f0b3c6",
        TEXT="#4a1d2e", MUTED="#9b6a7c", TRACK="#f3cdd9",
        ACCENT="#e0508a", ACCENT2="#b4509e", GREEN="#1f9d74", RED="#e11d48", AMBER="#d97706",
        ON_ACCENT="#ffffff", SHELL="#fff7fa", NAVY="#b01c63",
        ICON="✿", IMG_MODE="none",
        FLOWER_BG="#f7d3de",
        FLOWER_SHADES=["#f3b9ca", "#f6c6d4", "#eda3bb", "#f9dbe4", "#e891ad", "#fbe6ec"],
        FLOWER_EDGE="#e58aa8", FLOWER_CENTER="#fff7f9",
    ),
}
THEME_BUTTONS = [("light", "☀  Light"), ("dark", "☾  Dark"), ("pink", "✿  Pink")]

# Bu degiskenleri apply_theme() doldurur
THEME_NAME = "pink"
IS_DARK = False
BG = PANEL = CARD = BORDER = TEXT = MUTED = TRACK = ""
ACCENT = ACCENT2 = GREEN = RED = AMBER = ON_ACCENT = SHELL = NAVY = ""
ICON = IMG_MODE = FLOWER_BG = FLOWER_EDGE = FLOWER_CENTER = ""
FLOWER_SHADES = []


def apply_theme(name):
    global THEME_NAME
    THEME_NAME = name
    globals().update(THEMES[name])


def load_saved_theme():
    try:
        with open(THEME_FILE, encoding="utf-8") as f:
            name = f.read().strip()
    except (OSError, ValueError):
        return "pink"
    return name if name in THEMES else "pink"


def save_theme(name):
    try:
        with open(THEME_FILE, "w", encoding="utf-8") as f:
            f.write(name)
    except OSError:
        pass


def mix(c1, c2, t):
    """Iki hex rengi t oraninda karistirir."""
    a = [int(c1[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(c2[i:i + 2], 16) for i in (1, 3, 5)]
    return "#%02x%02x%02x" % tuple(int(x + (y - x) * t) for x, y in zip(a, b))


def clamp_angles(angles):
    return [max(lo, min(hi, float(a))) for a, (lo, hi) in zip(angles, JOINT_LIMITS)]


def build_frames(angles, last_sent):
    """Sadece degisen servolar icin komut uretir."""
    frames = []
    for i, angle in enumerate(clamp_angles(angles)):
        value = int(round(angle))
        if last_sent[i] != value:
            last_sent[i] = value
            frames.append(f"S{i + 1}:{value}\n".encode())
    return frames


class SerialLink:
    """STM32 ile haberlesme. Her komuttan sonra "> " istemi beklenir."""

    def __init__(self, port, baud, on_line, on_error):
        self.ser = serial.Serial(port, baud, timeout=0.05, write_timeout=1)
        self.on_line = on_line
        self.on_error = on_error
        self.pending = {}   # servo basina sadece son komut tutulur
        self.lock = threading.Lock()
        self.stop_req = False
        self.running = True
        self.ready = threading.Event()
        self.prompt = threading.Event()
        self.prompt.set()
        self.t0 = time.time()
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._writer, daemon=True).start()

    def send(self, frame):
        with self.lock:
            self.pending[frame[:2]] = frame

    def stop(self):
        with self.lock:
            self.pending.clear()
            self.stop_req = True

    def close(self):
        self.running = False
        try:
            self.ser.close()
        except Exception:
            pass

    def _reader(self):
        buf = b""
        try:
            while self.running:
                data = self.ser.read(128)
                if not data:
                    continue
                buf += data
                if b"> " in buf:
                    self.ready.set()
                    self.prompt.set()
                while b"\n" in buf or b"\r" in buf:
                    i = min(x for x in (buf.find(b"\n"), buf.find(b"\r")) if x >= 0)
                    line = buf[:i].decode("ascii", "replace").strip("> ").strip()
                    buf = buf[i + 1:]
                    if line:
                        self.on_line(line)
                buf = buf[-200:]
        except Exception as exc:
            if self.running:
                self.on_error(str(exc))

    def _writer(self):
        try:
            while self.running:
                # STM32 acilis hareketini bitirene kadar UART dinlemiyor
                if not self.ready.is_set():
                    if time.time() - self.t0 > BOOT_WAIT_S:
                        self.ready.set()
                    else:
                        time.sleep(0.02)
                        continue

                frame = None
                with self.lock:
                    stop = self.stop_req
                    self.stop_req = False
                    if not stop and self.pending:
                        frame = self.pending.pop(min(self.pending))

                if stop:
                    self.ser.write(b"STOP\n")
                    time.sleep(0.05)
                elif frame:
                    self.prompt.clear()
                    self.ser.write(frame)
                    self.prompt.wait(PROMPT_WAIT_S)
                    time.sleep(MIN_GAP_S)
                else:
                    time.sleep(0.005)
        except Exception as exc:
            if self.running:
                self.on_error(str(exc))


class FlatButton(tk.Canvas):
    """Yuvarlak koseli buton."""

    def __init__(self, parent, text, command, bg=None, fg=None,
                 font=(FONT, 11, "bold"), padx=18, pady=9):
        self._bg = bg or CARD
        self._fg = fg or TEXT
        self._text = text
        self._font = tkfont.Font(font=font)
        self._padx = padx
        self._bw = self._font.measure(text) + 2 * padx
        self._bh = self._font.metrics("linespace") + 2 * pady
        super().__init__(parent, width=self._bw, height=self._bh, bg=parent.cget("bg"),
                         highlightthickness=0, cursor="hand2")
        self._hover = False
        self._draw()
        self.bind("<Enter>", lambda e: self._set_hover(True))
        self.bind("<Leave>", lambda e: self._set_hover(False))
        self.bind("<Button-1>", lambda e: command())

    def set(self, text, fg):
        self._text, self._fg = text, fg
        self._bw = self._font.measure(text) + 2 * self._padx
        self.config(width=self._bw)
        self._draw()

    def _set_hover(self, value):
        self._hover = value
        self._draw()

    def _draw(self):
        self.delete("all")
        w, h, r = self._bw - 1, self._bh - 1, 12
        fill, edge = self._bg, BORDER
        if self._hover:
            fill = mix(fill, "#ffffff", 0.14) if IS_DARK else mix(fill, "#000000", 0.07)
            edge = self._fg
        points = [1 + r, 1, w - r, 1, w, 1, w, 1 + r, w, h - r, w, h,
                  w - r, h, 1 + r, h, 1, h, 1, h - r, 1, 1 + r, 1, 1]
        self.create_polygon(points, smooth=True, fill=fill, outline=edge)
        self.create_text(self._bw // 2, self._bh // 2, text=self._text,
                         fill=self._fg, font=self._font)


class PrettySlider(tk.Canvas):
    PAD = 14

    def __init__(self, parent, from_, to, variable, command, color, on_release):
        super().__init__(parent, height=30, bg=parent.cget("bg"),
                         highlightthickness=0, cursor="hand2")
        self.lo, self.hi, self.var = from_, to, variable
        self.command, self.color = command, color
        self.bind("<Configure>", lambda e: self._draw())
        self.bind("<Button-1>", self._drag)
        self.bind("<B1-Motion>", self._drag)
        self.bind("<ButtonRelease-1>", lambda e: on_release())
        self.var.trace_add("write", lambda *args: self._draw())

    def _drag(self, event):
        t = (event.x - self.PAD) / max(1, self.winfo_width() - 2 * self.PAD)
        t = max(0.0, min(1.0, t))
        value = round(self.lo + t * (self.hi - self.lo))
        self.var.set(value)
        self.command(value)

    def _draw(self):
        self.delete("all")
        w, cy = self.winfo_width(), self.winfo_height() // 2
        if w < 30:
            return
        ratio = (self.var.get() - self.lo) / max(1, self.hi - self.lo)
        x = self.PAD + ratio * (w - 2 * self.PAD)
        self.create_line(self.PAD, cy, w - self.PAD, cy, width=6, fill=TRACK, capstyle="round")
        self.create_line(self.PAD, cy, x, cy, width=6, fill=self.color, capstyle="round")
        self.create_oval(x - 10, cy - 10, x + 10, cy + 10, fill=CARD, outline=self.color, width=3)
        self.create_oval(x - 3, cy - 3, x + 3, cy + 3, fill=self.color, outline="")


def section_title(parent, text, sub=None, color=None):
    box = tk.Frame(parent, bg=CARD)
    row = tk.Frame(box, bg=CARD)
    row.pack(fill="x")
    tk.Frame(row, bg=color or ACCENT, width=5, height=22).pack(side="left", padx=(0, 10))
    tk.Label(row, text=text, bg=CARD, fg=TEXT, font=(FONT, 15, "bold")).pack(side="left")
    if sub:
        tk.Label(box, text=sub, bg=CARD, fg=MUTED, font=(FONT, 10),
                 justify="left").pack(anchor="w", pady=(6, 0))
    return box


def make_card(parent):
    return tk.Frame(parent, bg=CARD, highlightthickness=1, highlightbackground=BORDER)


def make_entry(parent, var, width=8):
    return tk.Entry(parent, textvariable=var, width=width, justify="center",
                    font=(FONT, 12, "bold"), bg=PANEL, fg=TEXT, insertbackground=TEXT,
                    relief="flat", highlightthickness=1, highlightbackground=BORDER,
                    highlightcolor=ACCENT)


def parse_number(var):
    return float(var.get().replace(",", "."))


# --- Kinematik ---

def forward_kinematics(angles):
    """Uc noktanin tabana uzakligi ve yuksekligi (cm)."""
    phi = math.radians(angles[SHOULDER] - 90)
    rel = math.radians(angles[ELBOW])
    r = L1 * math.sin(phi) + L2 * math.sin(phi + rel)
    z = L1 * math.cos(phi) + L2 * math.cos(phi + rel)
    return r, z


def forward_kinematics_3d(angles):
    r, z = forward_kinematics(angles)
    theta = math.radians(angles[0] - 90)
    return r * math.cos(theta), r * math.sin(theta), z


def inverse_kinematics(x, z):
    c = (x * x + z * z - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
    if c < -1 or c > 1:
        return None
    rel = math.acos(c)
    phi = math.atan2(x, z) - math.atan2(L2 * math.sin(rel), L1 + L2 * math.cos(rel))
    shoulder, elbow = 90 + math.degrees(phi), math.degrees(rel)
    lo, hi = JOINT_LIMITS[SHOULDER]
    if not (lo <= shoulder <= hi and 0 <= elbow <= 180):
        return None
    return shoulder, elbow


def inverse_kinematics_3d(px, py, pz):
    if px < 0:
        return None
    base = 90 + math.degrees(math.atan2(py, px))
    lo, hi = JOINT_LIMITS[0]
    if not lo <= base <= hi:
        return None
    solution = inverse_kinematics(math.hypot(px, py), pz)
    if solution is None:
        return None
    return base, solution[0], solution[1]


class HomePage(tk.Frame):
    def __init__(self, parent, app):
        super().__init__(parent, bg=BG)
        self._photo = None
        self._src = self._load_image()

        self.canvas = tk.Canvas(self, bg=BG, highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)

        self.title_box = make_card(self.canvas)
        tk.Label(self.title_box, text=f"{ICON}  RobotyLAB CONTROL CENTER  {ICON}",
                 bg=CARD, fg=TEXT, font=(FONT, 24, "bold")).pack(padx=34, pady=(16, 2))
        tk.Label(self.title_box, text="Arduino Robotic Arm 5.0  •  STM32F103  •  Python GUI",
                 bg=CARD, fg=ACCENT, font=(FONT, 11, "bold")).pack(padx=34, pady=(0, 14))

        self.cards = [
            self._menu_card("⚙", "Manual Control",
                            "Move each joint with sliders.\nGripper, Home and Stop.",
                            ACCENT, lambda: app.show("manual")),
            self._menu_card("↔", "Distance Motion",
                            "Enter a distance in cm and the\narm moves forward or back.",
                            ACCENT2, lambda: app.show("distance")),
            self._menu_card("⌖", "Position  Px Py Pz",
                            "Enter a 3D target point (cm);\nthe arm reaches it with IK.",
                            GREEN, lambda: app.show("position")),
        ]

        self.tip_box = make_card(self.canvas)
        tk.Label(self.tip_box,
                 text="Tip: connect to the controller from the top bar or use simulation mode.",
                 bg=CARD, fg=MUTED, font=(FONT, 10)).pack(padx=14, pady=5)

        self.canvas.bind("<Configure>", self._layout)

    def _load_image(self):
        for name in BG_IMAGE_NAMES:
            path = os.path.join(HERE, name)
            if not os.path.isfile(path):
                continue
            try:
                if Image is None:
                    return tk.PhotoImage(file=path)
                img = Image.open(path).convert("RGB")
                if IMG_MODE == "dim":
                    img = ImageEnhance.Brightness(img).enhance(0.42)
                elif IMG_MODE == "fade":
                    img = Image.blend(img, Image.new("RGB", img.size, "#ffffff"), 0.55)
                return img
            except Exception:
                pass
        return None

    def _cover(self, w, h):
        """Resmi pencereyi kaplayacak sekilde olcekler ve kirpar."""
        if Image is None:
            return self._src
        sw, sh = self._src.size
        k = max(w / sw, h / sh)
        nw, nh = max(1, int(sw * k)), max(1, int(sh * k))
        resample = getattr(Image, "Resampling", Image).LANCZOS
        img = self._src.resize((nw, nh), resample)
        left, top = (nw - w) // 2, (nh - h) // 2
        return ImageTk.PhotoImage(img.crop((left, top, left + w, top + h)))

    def _draw_pattern(self, w, h):
        """Arka plan resmi yoksa tema desenini cizer."""
        c = self.canvas
        c.create_rectangle(0, 0, w, h, fill=FLOWER_BG, outline="")
        if THEME_NAME == "pink":
            rnd = random.Random(7)
            for _ in range(26):
                cx, cy = rnd.randint(0, w), rnd.randint(0, h)
                r = rnd.randint(70, 170)
                color = rnd.choice(FLOWER_SHADES)
                for k in range(5):
                    a = k * 2 * math.pi / 5 + rnd.random() * 0.3
                    px, py = cx + math.cos(a) * r * 0.55, cy + math.sin(a) * r * 0.55
                    c.create_oval(px - r * 0.6, py - r * 0.6, px + r * 0.6, py + r * 0.6,
                                  fill=color, outline=FLOWER_EDGE, stipple="gray50")
                c.create_oval(cx - 6, cy - 6, cx + 6, cy + 6, fill=FLOWER_CENTER, outline="")
            return

        for cx, cy in ((w * 0.88, h * 0.18), (w * 0.10, h * 0.86)):
            for r in range(60, 420, 45):
                c.create_oval(cx - r, cy - r, cx + r, cy + r, outline=FLOWER_EDGE)
        for x in range(24, w, 30):
            for y in range(24, h, 30):
                c.create_oval(x - 1.5, y - 1.5, x + 1.5, y + 1.5,
                              fill=FLOWER_SHADES[0], outline="")

    def _layout(self, event):
        w, h = event.width, event.height
        if w < 10 or h < 10:
            return
        c = self.canvas
        c.delete("all")
        if self._src is not None:
            self._photo = self._cover(w, h)
            c.create_image(0, 0, image=self._photo, anchor="nw")
        else:
            self._draw_pattern(w, h)
        c.create_window(w // 2, 70, window=self.title_box)
        gap = min(310, max(200, (w - 40) // 3))
        for i, card in enumerate(self.cards):
            c.create_window(w // 2 + (i - 1) * gap, h // 2 + 20, window=card)
        c.create_window(w // 2, h - 24, window=self.tip_box)

    def _menu_card(self, icon, title, desc, color, command):
        card = tk.Frame(self.canvas, bg=CARD, width=285, height=270,
                        highlightthickness=2, highlightbackground=BORDER, cursor="hand2")
        card.pack_propagate(False)
        tk.Label(card, text=icon, bg=CARD, fg=color, font=(FONT, 42)).pack(pady=(26, 2))
        tk.Label(card, text=title, bg=CARD, fg=TEXT, font=(FONT, 16, "bold")).pack()
        tk.Label(card, text=desc, bg=CARD, fg=MUTED, font=(FONT, 10)).pack(pady=10)
        tk.Label(card, text="Open  →", bg=CARD, fg=color, font=(FONT, 11, "bold")).pack()

        for widget in (card, *card.winfo_children()):
            widget.bind("<Button-1>", lambda e: command())
            widget.bind("<Enter>", lambda e: card.config(highlightbackground=color))
            widget.bind("<Leave>", lambda e: card.config(highlightbackground=BORDER))
        return card


class ArmView(tk.Canvas):
    """Robot kolun yandan gorunumu."""

    S = 5.5         # piksel / cm
    WIDTH = 440
    OX = 220        # tabanin x konumu
    OY = 440        # zemin
    # parmak sekli (cm): ileri, yana
    FINGER = [(0.0, -0.2), (0.0, 1.1), (1.5, 1.3), (4.0, 1.0),
              (5.5, 0.2), (5.6, -0.4), (3.8, -0.15)]

    def __init__(self, parent):
        super().__init__(parent, bg=PANEL, highlightthickness=0, width=self.WIDTH, height=470)
        self.edge = mix(NAVY, "#000000", 0.45)
        self.shell_edge = mix(SHELL, "#000000", 0.30)
        self.shell_shade = mix(SHELL, "#000000", 0.09)

    def draw(self, angles):
        self.delete("all")
        S, ox, oy = self.S, self.OX, self.OY
        sx, sy = ox, oy - 46

        d1 = math.radians(angles[SHOULDER] - 90)
        d2 = d1 + math.radians(angles[ELBOW])
        d3 = d2 + math.radians(angles[WRIST] - 90)

        def step(p, t, length):
            return p[0] + math.sin(t) * length * S, p[1] - math.cos(t) * length * S

        p0 = (sx, sy)
        p1 = step(p0, d1, L1)
        p2 = step(p1, d2, L2)

        self._draw_ground(sy)
        self._draw_base(sy)

        self._link(p0, p1, 24, 18, NAVY, self.edge)
        self._link(p1, p2, 22, 16, SHELL, self.shell_edge)
        self._band(p1, p2, 0.70, 0.80, 21, 17, ACCENT)

        wrist = step(p2, d3, 1.8)
        self._box(wrist, d3, 3.6 * S, 3.2 * S)

        self._joint(p0, 15, 2, ACCENT)
        self._joint(p1, 14, 3, GREEN)
        self._joint(p2, 12, 4, AMBER)

        self._draw_gripper(step(p2, d3, 3.5), d3, angles[GRIP])

        tip = step(p2, d3, L3)
        self.create_oval(tip[0] - 3, tip[1] - 3, tip[0] + 3, tip[1] + 3, fill=RED, outline="")

        self._dial(75, 40, angles[0], "Base S1", ACCENT)
        self._dial(220, 40, angles[ROLL], "Roll S5", RED)
        self._dial(365, 40, angles[GRIP], "Grip S6", ACCENT2)

    def _draw_ground(self, sy):
        S, ox, oy = self.S, self.OX, self.OY
        for cm in (-20, -10, 10, 20, 30):
            self.create_line(ox + cm * S, 95, ox + cm * S, oy, fill=TRACK, dash=(2, 5))
        for cm in (10, 20, 30):
            self.create_line(15, sy - cm * S, self.WIDTH - 15, sy - cm * S,
                             fill=TRACK, dash=(2, 5))
        self.create_line(15, oy, self.WIDTH - 15, oy, fill=BORDER, width=2)
        self.create_oval(ox - 80, oy - 5, ox + 80, oy + 10, fill=TRACK, outline="")
        # arka ayaklar
        self._leg(ox - 20, oy - 8, ox - 64, oy - 17, 5)
        self._leg(ox + 20, oy - 8, ox + 64, oy - 19, 5)
        self._leg(ox - 20, oy - 7, ox - 92, oy + 2, 6)
        self._leg(ox + 20, oy - 7, ox + 92, oy - 8, 6)
        for cm in (-20, -10, 0, 10, 20, 30):
            self.create_text(ox + cm * S, oy + 24, text=str(cm), fill=MUTED, font=(FONT, 8))

    def _draw_base(self, sy):
        ox, oy = self.OX, self.OY
        self.create_oval(ox - 38, oy - 14, ox + 38, oy,
                         fill=SHELL, outline=self.shell_edge, width=2)
        self.create_rectangle(ox - 38, oy - 34, ox + 38, oy - 7, fill=SHELL, outline="")
        self.create_rectangle(ox + 14, oy - 34, ox + 38, oy - 7,
                              fill=self.shell_shade, outline="")
        for x in (ox - 38, ox + 38):
            self.create_line(x, oy - 34, x, oy - 7, fill=self.shell_edge, width=2)
        self.create_oval(ox - 38, oy - 41, ox + 38, oy - 27,
                         fill=NAVY, outline=self.edge, width=2)
        # donen kule
        self.create_rectangle(ox - 17, sy, ox + 17, oy - 34, fill=NAVY, outline="")
        self.create_rectangle(ox - 17, sy, ox - 9, oy - 34,
                              fill=mix(NAVY, "#ffffff", 0.22), outline="")
        self.create_rectangle(ox + 9, sy, ox + 17, oy - 34,
                              fill=mix(NAVY, "#000000", 0.25), outline="")
        self.create_text(ox, oy - 20, text="1", fill=SHELL, font=(FONT, 9, "bold"))
        # on ayaklar
        self._leg(ox - 28, oy - 6, ox - 54, oy + 18, 6)
        self._leg(ox + 28, oy - 6, ox + 54, oy + 18, 6)

    def _draw_gripper(self, origin, angle, grip):
        ratio = max(0.0, min(1.0, grip / GRIPPER_OPEN))
        half = 0.55 + 2.0 * ratio       # yari aciklik (cm)
        ux, uy = math.sin(angle), -math.cos(angle)
        vx, vy = math.cos(angle), math.sin(angle)

        def local(u, v):
            return (origin[0] + (ux * u + vx * v) * self.S,
                    origin[1] + (uy * u + vy * v) * self.S)

        for side in (-1, 1):
            b0 = local(0.2, side * 1.3)
            b1 = local(0.9, side * (half + 0.5))
            self.create_line(*b0, *b1, fill=self.edge, width=5, capstyle="round")
            self.create_line(*b0, *b1, fill=NAVY, width=3, capstyle="round")
            points = [local(u, side * (half + v)) for u, v in self.FINGER]
            self.create_polygon(points, fill=SHELL, outline=self.shell_edge, width=2)
            self.create_line(*local(0.6, side * (half + 0.35)), *local(4.6, side * (half + 0.2)),
                             fill=self.shell_shade, width=2)

        self._box(local(0.1, 0.0), angle, 1.4 * self.S, 3.4 * self.S)
        for side in (-1, 1):
            x, y = local(0.9, side * (half + 0.5))
            self.create_oval(x - 3.2, y - 3.2, x + 3.2, y + 3.2, fill=NAVY, outline=self.edge)
            self.create_oval(x - 1.2, y - 1.2, x + 1.2, y + 1.2, fill=SHELL, outline="")

    def _box(self, center, angle, length, width):
        cx, cy = center
        ux, uy = math.sin(angle), -math.cos(angle)
        vx, vy = math.cos(angle), math.sin(angle)
        points = []
        for a, b in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
            points += [cx + ux * length / 2 * a + vx * width / 2 * b,
                       cy + uy * length / 2 * a + vy * width / 2 * b]
        self.create_polygon(points, fill=NAVY, outline=self.edge, width=2)

    def _capsule(self, p, q, w0, w1, fill):
        dx, dy = q[0] - p[0], q[1] - p[1]
        n = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / n, dx / n
        self.create_polygon(p[0] + nx * w0 / 2, p[1] + ny * w0 / 2,
                            q[0] + nx * w1 / 2, q[1] + ny * w1 / 2,
                            q[0] - nx * w1 / 2, q[1] - ny * w1 / 2,
                            p[0] - nx * w0 / 2, p[1] - ny * w0 / 2,
                            fill=fill, outline="")
        for (x, y), w in ((p, w0), (q, w1)):
            self.create_oval(x - w / 2, y - w / 2, x + w / 2, y + w / 2, fill=fill, outline="")

    def _link(self, p, q, w0, w1, fill, edge):
        """Golge ve isik cizgili kol parcasi."""
        dx, dy = q[0] - p[0], q[1] - p[1]
        n = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / n, dx / n
        if nx + ny > 0:     # isik sol ustten geliyor
            nx, ny = -nx, -ny
        self._capsule(p, q, w0 + 3, w1 + 3, edge)
        self._capsule(p, q, w0, w1, fill)
        o0, o1 = w0 * 0.27, w1 * 0.27
        self._capsule((p[0] - nx * o0, p[1] - ny * o0), (q[0] - nx * o1, q[1] - ny * o1),
                      w0 * 0.34, w1 * 0.34, mix(fill, "#000000", 0.14))
        self._capsule((p[0] + nx * o0, p[1] + ny * o0), (q[0] + nx * o1, q[1] + ny * o1),
                      w0 * 0.14, w1 * 0.14, mix(fill, "#ffffff", 0.55))

    def _band(self, p, q, t0, t1, w0, w1, fill):
        dx, dy = q[0] - p[0], q[1] - p[1]
        n = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / n, dx / n

        def at(t):
            return p[0] + dx * t, p[1] + dy * t, (w0 + (w1 - w0) * t) / 2

        x0, y0, h0 = at(t0)
        x1, y1, h1 = at(t1)
        self.create_polygon(x0 + nx * h0, y0 + ny * h0, x1 + nx * h1, y1 + ny * h1,
                            x1 - nx * h1, y1 - ny * h1, x0 - nx * h0, y0 - ny * h0,
                            fill=fill, outline="")

    def _joint(self, p, r, num, tint):
        x, y = p

        def circle(radius, **options):
            self.create_oval(x - radius, y - radius, x + radius, y + radius, **options)

        circle(r + 2, fill=self.edge, outline=tint, width=2)
        circle(r, fill=NAVY, outline="")
        circle(r * 0.74, fill=mix(NAVY, "#ffffff", 0.18), outline="")
        circle(r * 0.52, fill=SHELL, outline=self.edge)
        self.create_text(x, y, text=str(num), fill=NAVY, font=(FONT, 8, "bold"))

    def _leg(self, rx, ry, tx, ty, half_width):
        dx, dy = tx - rx, ty - ry
        n = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / n, dx / n
        mx, my = rx + dx * 0.22, ry + dy * 0.22
        hw, hm = half_width, half_width * 0.80
        self.create_polygon(rx + nx * hw, ry + ny * hw, mx + nx * hm, my + ny * hm,
                            mx - nx * hm, my - ny * hm, rx - nx * hw, ry - ny * hw,
                            fill=SHELL, outline=self.shell_edge)
        self.create_polygon(mx + nx * hm, my + ny * hm, tx, ty, mx - nx * hm, my - ny * hm,
                            fill=NAVY, outline=self.edge)

    def _dial(self, cx, cy, deg, title, color):
        r = 26
        self.create_oval(cx - r, cy - r, cx + r, cy + r, outline=BORDER, width=2, fill=CARD)
        th = math.radians(deg - 90)
        self.create_line(cx, cy, cx + r * math.sin(th), cy - r * math.cos(th),
                         fill=color, width=3, capstyle="round")
        self.create_oval(cx - 3, cy - 3, cx + 3, cy + 3, fill=color, outline="")
        self.create_text(cx, cy + r + 12, text=f"{title} {int(round(deg))}°",
                         fill=MUTED, font=(FONT, 8))


class ArmPage(tk.Frame):
    """Kontrol sayfalarinin ortak kismi: solda ayarlar, sagda onizleme."""

    def __init__(self, parent, app):
        super().__init__(parent, bg=BG)
        self.app = app

        self.card = make_card(self)
        self.card.pack(side="left", fill="both", expand=True, padx=(0, 16), pady=10)

        right = make_card(self)
        right.pack(side="left", fill="y", pady=10)
        section_title(right, "Robot Arm Preview", color=ACCENT2).pack(
            anchor="w", padx=20, pady=(18, 0))
        self.view = ArmView(right)
        self.view.pack(padx=18, pady=12)

    def add_footer(self):
        self.status = tk.Label(self.card, bg=CARD, font=(FONT, 10), anchor="w")
        self.status.pack(fill="x", padx=24, pady=(12, 0))
        self.set_status("ready")

        buttons = tk.Frame(self.card, bg=CARD)
        buttons.pack(pady=(12, 16))
        FlatButton(buttons, "■  Emergency Stop", self.app.emergency_stop, bg=PANEL, fg=RED,
                   padx=24, pady=10).pack(side="left", padx=8)
        FlatButton(buttons, "⌂  Home Position", self.app.go_home, bg=PANEL, fg=ACCENT,
                   padx=24, pady=10).pack(side="left", padx=8)

    def set_status(self, text, color=None):
        self.status.config(text=f"●  Arm status: {text}", fg=color or MUTED)

    def refresh(self):
        self.view.draw(self.app.angles)


class ManualPage(ArmPage):
    def __init__(self, parent, app):
        super().__init__(parent, app)
        section_title(self.card, "Joint Angles").pack(anchor="w", padx=24, pady=(18, 8))
        colors = [ACCENT, ACCENT2, GREEN, AMBER, RED, TEXT]

        self.vars, self.value_labels = [], []
        for i, name in enumerate(JOINTS):
            row = tk.Frame(self.card, bg=CARD)
            row.pack(fill="x", padx=24, pady=3)
            tk.Label(row, text=f"S{i + 1}", bg=PANEL, fg=colors[i], width=3,
                     font=(FONT, 11, "bold"), pady=2).pack(side="left")
            tk.Label(row, text=name, bg=CARD, fg=TEXT, width=11, anchor="w",
                     font=(FONT, 11)).pack(side="left", padx=10)

            var = tk.DoubleVar(value=app.angles[i])
            slider = PrettySlider(row, *JOINT_LIMITS[i], var,
                                  lambda v, i=i: self._on_slide(i, v),
                                  colors[i], on_release=app.send_frame)
            slider.pack(side="left", fill="x", expand=True)

            label = tk.Label(row, bg=PANEL, fg=TEXT, width=5, font=(FONT, 11, "bold"), pady=3)
            label.pack(side="left", padx=(10, 0))
            self.vars.append(var)
            self.value_labels.append(label)

        row = self._row("Direct cmd", 12)
        self.servo_var = tk.StringVar(value="S1")
        ttk.Combobox(row, textvariable=self.servo_var, width=4, state="readonly",
                     values=[f"S{i}" for i in range(1, 7)]).pack(side="left", padx=(0, 6))
        self.angle_var = tk.StringVar(value="50")
        entry = make_entry(row, self.angle_var, width=5)
        entry.pack(side="left", padx=(0, 6), ipady=3)
        entry.bind("<Return>", lambda e: self.send_direct())
        tk.Label(row, text="°", bg=CARD, fg=MUTED, font=(FONT, 11)).pack(side="left", padx=(0, 8))
        FlatButton(row, "Send", self.send_direct, bg=PANEL, fg=ACCENT, pady=4).pack(side="left")

        row = self._row("Gripper")
        FlatButton(row, "Open", lambda: self.set_gripper(True), bg=PANEL,
                   padx=26, pady=5).pack(side="left", padx=(0, 8))
        FlatButton(row, "Close", lambda: self.set_gripper(False), bg=PANEL,
                   padx=26, pady=5).pack(side="left")

        row = self._row("Quick preset")
        for name in PRESETS:
            FlatButton(row, name, lambda n=name: self.preset(n), bg=PANEL,
                       font=(FONT, 10, "bold"), padx=10, pady=5).pack(side="left", padx=(0, 6))

        self.add_footer()
        self.refresh()

    def _row(self, title, top=10):
        row = tk.Frame(self.card, bg=CARD)
        row.pack(fill="x", padx=24, pady=(top, 0))
        tk.Label(row, text=title, bg=CARD, fg=MUTED, width=11, anchor="w",
                 font=(FONT, 10)).pack(side="left")
        return row

    def _on_slide(self, i, value):
        self.value_labels[i].config(text=f"{value}°")
        if abs(self.app.angles[i] - value) < 0.01:
            return
        self.app.stop_motion()
        angles = list(self.app.angles)
        angles[i] = value
        self.set_status("manual control")
        self.app.set_angles(angles)

    def send_direct(self):
        try:
            angle = parse_number(self.angle_var)
        except ValueError:
            self.set_status("invalid angle", RED)
            return
        index = int(self.servo_var.get()[1]) - 1
        lo, hi = JOINT_LIMITS[index]
        if not lo <= angle <= hi:
            self.set_status(f"S{index + 1} angle must be {lo}-{hi}", RED)
            return
        target = list(self.app.angles)
        target[index] = angle
        self.set_status(f"{self.servo_var.get()} → {angle:g}°")
        self.app.animate(target, 500)

    def set_gripper(self, opened):
        target = list(self.app.angles)
        target[GRIP] = GRIPPER_OPEN if opened else GRIPPER_CLOSE
        self.set_status("gripper open" if opened else "gripper closed")
        self.app.animate(target, 400)

    def preset(self, name):
        if name == "Home":
            self.app.go_home()
            return
        self.set_status(f"{name} preset selected")
        self.app.animate(PRESETS[name], 1000)

    def refresh(self):
        for var, label, angle in zip(self.vars, self.value_labels, self.app.angles):
            var.set(angle)
            label.config(text=f"{int(round(angle))}°")
        super().refresh()


class DistancePage(ArmPage):
    def __init__(self, parent, app):
        super().__init__(parent, app)
        section_title(self.card, "Distance Motion",
                      "The tip moves forward / back (away from or toward the base)\n"
                      "at constant height, using inverse kinematics.",
                      color=ACCENT2).pack(anchor="w", padx=24, pady=(18, 0))

        row = tk.Frame(self.card, bg=CARD)
        row.pack(fill="x", padx=24, pady=(22, 0))
        tk.Label(row, text="Distance", bg=CARD, fg=TEXT, font=(FONT, 11), width=10,
                 anchor="w").pack(side="left")
        self.distance_var = tk.StringVar(value="3")
        make_entry(row, self.distance_var).pack(side="left", ipady=3)
        tk.Label(row, text="cm", bg=CARD, fg=MUTED, font=(FONT, 11)).pack(side="left", padx=6)

        row = tk.Frame(self.card, bg=CARD)
        row.pack(fill="x", padx=24, pady=(12, 0))
        tk.Label(row, text="Examples", bg=CARD, fg=MUTED, font=(FONT, 10), width=10,
                 anchor="w").pack(side="left")
        for cm in (1, 2, 3, 5, 10):
            FlatButton(row, f"{cm} cm", lambda v=cm: self.distance_var.set(str(v)),
                       bg=PANEL, font=(FONT, 10, "bold"),
                       padx=10, pady=5).pack(side="left", padx=(0, 6))

        buttons = tk.Frame(self.card, bg=CARD)
        buttons.pack(pady=(18, 0))
        FlatButton(buttons, "▶  Forward", lambda: self.move(1), bg=PANEL, fg=GREEN,
                   padx=24, pady=10).pack(side="left", padx=8)
        FlatButton(buttons, "◀  Back", lambda: self.move(-1), bg=PANEL, fg=ACCENT2,
                   padx=24, pady=10).pack(side="left", padx=8)

        self.position_label = tk.Label(self.card, bg=PANEL, fg=TEXT, font=(FONT, 11),
                                       anchor="w", padx=12, pady=8)
        self.position_label.pack(fill="x", padx=24, pady=(22, 0))

        self.add_footer()
        self.refresh()

    def move(self, direction):
        try:
            distance = parse_number(self.distance_var) * direction
        except ValueError:
            self.set_status("invalid distance", RED)
            return
        r, z = forward_kinematics(self.app.angles)
        solution = inverse_kinematics(r + distance, z)
        if solution is None:
            self.set_status("target out of reach / joint limits", RED)
            return
        target = list(self.app.angles)
        target[SHOULDER], target[ELBOW] = solution
        self.set_status(f"moving {distance:+g} cm")
        self.app.animate(target, 800)

    def refresh(self):
        super().refresh()
        r, z = forward_kinematics(self.app.angles)
        self.position_label.config(text=f"Tip:  reach = {r:.1f} cm    height = {z:.1f} cm")


class PositionPage(ArmPage):
    def __init__(self, parent, app):
        super().__init__(parent, app)
        section_title(self.card, "Position  Px Py Pz",
                      "Px = forward, Py = sideways, Pz = height (cm), measured from\n"
                      "the shoulder axis. The arm reaches the point with IK.",
                      color=GREEN).pack(anchor="w", padx=24, pady=(18, 0))

        self.vars = {}
        for name, default in (("Px", "20"), ("Py", "0"), ("Pz", "10")):
            row = tk.Frame(self.card, bg=CARD)
            row.pack(fill="x", padx=24, pady=(14, 0))
            tk.Label(row, text=name, bg=CARD, fg=TEXT, font=(FONT, 11, "bold"), width=6,
                     anchor="w").pack(side="left")
            var = tk.StringVar(value=default)
            entry = make_entry(row, var)
            entry.pack(side="left", ipady=3)
            entry.bind("<Return>", lambda e: self.go())
            tk.Label(row, text="cm", bg=CARD, fg=MUTED, font=(FONT, 11)).pack(side="left", padx=6)
            self.vars[name] = var

        FlatButton(self.card, "⌖  Go to point", self.go, bg=PANEL, fg=GREEN,
                   padx=24, pady=10).pack(pady=(20, 0))

        self.position_label = tk.Label(self.card, bg=PANEL, fg=TEXT, font=(FONT, 11),
                                       anchor="w", padx=12, pady=8)
        self.position_label.pack(fill="x", padx=24, pady=(18, 0))

        self.add_footer()
        self.refresh()

    def go(self):
        try:
            px, py, pz = (parse_number(self.vars[k]) for k in ("Px", "Py", "Pz"))
        except ValueError:
            self.set_status("invalid number", RED)
            return
        solution = inverse_kinematics_3d(px, py, pz)
        if solution is None:
            self.set_status("point unreachable (range / joint limits)", RED)
            return
        target = list(self.app.angles)
        target[0], target[SHOULDER], target[ELBOW] = solution
        self.set_status(f"moving to ({px:g}, {py:g}, {pz:g})")
        self.app.animate(target, 1000)

    def refresh(self):
        super().refresh()
        px, py, pz = forward_kinematics_3d(self.app.angles)
        self.position_label.config(
            text=f"Tip:  Px = {px:.1f} cm   Py = {py:.1f} cm   Pz = {pz:.1f} cm")


class ArmControlApp(tk.Tk):
    def __init__(self):
        super().__init__()
        apply_theme(load_saved_theme())
        self.title("RobotyLAB Control Center  -  5-DOF Robotic Arm")
        self.geometry("1100x700")
        self.minsize(1040, 620)

        self.link = None
        self.rx_queue = queue.Queue()
        self.angles = clamp_angles(PRESETS["Home"])
        self.last_sent = [None] * 6
        self.current_page = "home"
        self._anim_after = None
        self._port = ""
        self._conn_text = ""
        self._fw_text = "(no connection)"

        self._build_ui()
        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(50, self._poll_rx)

    def _build_ui(self):
        """Arayuzu kurar. Tema degisince bastan cagrilir."""
        for widget in self.winfo_children():
            widget.destroy()
        self.configure(bg=BG)
        self._style()
        self._build_topbar()
        self._build_footer()

        container = tk.Frame(self, bg=BG)
        container.pack(fill="both", expand=True, padx=16, pady=4)

        self.control_pages = {
            "manual": ManualPage(container, self),
            "distance": DistancePage(container, self),
            "position": PositionPage(container, self),
        }
        self.pages = {"home": HomePage(container, self), **self.control_pages}
        for page in self.pages.values():
            page.place(relx=0, rely=0, relwidth=1, relheight=1)

        self.refresh_ports()
        self._update_conn_ui()
        self.show(self.current_page)

    def _style(self):
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("TCombobox", fieldbackground=PANEL, background=PANEL,
                        foreground=TEXT, arrowcolor=ACCENT, bordercolor=BORDER,
                        lightcolor=PANEL, darkcolor=PANEL, selectbackground=PANEL,
                        selectforeground=TEXT)
        style.map("TCombobox", fieldbackground=[("readonly", PANEL)],
                  foreground=[("readonly", TEXT)])
        self.option_add("*TCombobox*Listbox.background", PANEL)
        self.option_add("*TCombobox*Listbox.foreground", TEXT)
        self.option_add("*TCombobox*Listbox.selectBackground", ACCENT)
        self.option_add("*TCombobox*Listbox.selectForeground", ON_ACCENT)

    def _build_topbar(self):
        bar = tk.Frame(self, bg=PANEL, highlightthickness=1, highlightbackground=BORDER)
        bar.pack(fill="x", padx=16, pady=(12, 4))

        # Home butonu gizlenip gosterilince yeri degismesin diye ayri frame
        back_slot = tk.Frame(bar, bg=PANEL)
        back_slot.pack(side="left")
        self.back_btn = FlatButton(back_slot, "←  Home", lambda: self.show("home"),
                                   font=(FONT, 10, "bold"), padx=12, pady=4)

        tk.Label(bar, text="Port:", bg=PANEL, fg=TEXT, font=(FONT, 10, "bold")).pack(
            side="left", padx=(8, 4))
        self.port_var = tk.StringVar(value=self._port)
        self.port_cb = ttk.Combobox(bar, textvariable=self.port_var, width=14, state="readonly")
        self.port_cb.pack(side="left", padx=(0, 6))

        FlatButton(bar, "↻", self.refresh_ports, font=(FONT, 10, "bold"),
                   padx=10, pady=3).pack(side="left", padx=(0, 6))
        self.conn_btn = FlatButton(bar, "Connect", self.toggle_connect, fg=GREEN,
                                   font=(FONT, 10, "bold"), padx=14, pady=4)
        self.conn_btn.pack(side="left", padx=(0, 10))

        for name, label in reversed(THEME_BUTTONS):
            active = name == THEME_NAME
            FlatButton(bar, label, lambda n=name: self.set_theme(n),
                       bg=ACCENT if active else CARD,
                       fg=ON_ACCENT if active else TEXT,
                       font=(FONT, 10, "bold"), padx=12, pady=4).pack(
                side="right", padx=(0, 6), pady=8)

        self.conn_lbl = tk.Label(bar, bg=PANEL, font=(FONT, 10, "bold"))
        self.conn_lbl.pack(side="right", padx=14)

    def _build_footer(self):
        foot = tk.Frame(self, bg=PANEL, highlightthickness=1, highlightbackground=BORDER)
        foot.pack(side="bottom", fill="x", padx=16, pady=(0, 10))
        tk.Label(foot, text="STM32:", bg=PANEL, fg=ACCENT,
                 font=(FONT, 9, "bold")).pack(side="left", padx=(10, 6), pady=4)
        self.fw_lbl = tk.Label(foot, text=self._fw_text, bg=PANEL, fg=MUTED,
                               font=("Consolas", 9), anchor="w")
        self.fw_lbl.pack(side="left", fill="x", expand=True, pady=4)

    def set_theme(self, name):
        if name != THEME_NAME:
            apply_theme(name)
            save_theme(name)
            self._build_ui()

    def show(self, name):
        self.current_page = name
        self.pages[name].tkraise()
        if name == "home":
            self.back_btn.pack_forget()
        else:
            self.back_btn.pack(side="left", padx=(10, 6), pady=8)
        self._refresh_page()

    def _refresh_page(self):
        # sadece gorunen sayfa cizilir, animasyon takilmasin
        if self.current_page in self.control_pages:
            self.control_pages[self.current_page].refresh()

    # --- Seri baglanti ---

    def refresh_ports(self):
        ports = []
        if serial is not None:
            ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_cb["values"] = ports
        if self.port_var.get() not in ports:
            self.port_var.set(ports[0] if ports else "")
        self._port = self.port_var.get()

    def toggle_connect(self):
        if self.link is not None:
            self._disconnect()
            return
        if serial is None:
            messagebox.showwarning("pyserial missing",
                                   "pyserial is not installed; running in simulation mode.")
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("No port", "Select a COM port first.")
            return
        try:
            self.link = SerialLink(port, BAUD_RATE,
                                   on_line=self.rx_queue.put,
                                   on_error=lambda m: self.rx_queue.put(("__error__", m)))
        except Exception as exc:
            messagebox.showerror("Connection error", str(exc))
            return
        self._port = port
        self._conn_text = f"Connected: {port} ({BAUD_RATE})"
        self.last_sent = [None] * 6
        self._set_fw("waiting for the arm to reach its start pose...")
        self._update_conn_ui()
        self.send_frame()

    def _disconnect(self):
        if self.link is not None:
            self.link.close()
            self.link = None
        self.last_sent = [None] * 6
        self._set_fw("(no connection)")
        self._update_conn_ui()

    def _update_conn_ui(self):
        if self.link is not None:
            self.conn_btn.set("Disconnect", RED)
            self.conn_lbl.config(text=self._conn_text, fg=GREEN)
        else:
            self.conn_btn.set("Connect", GREEN)
            self.conn_lbl.config(text="Mode: Simulation", fg=MUTED)

    def _set_fw(self, text):
        self._fw_text = text
        self.fw_lbl.config(text=text)

    def _poll_rx(self):
        # seri thread'den gelen mesajlar arayuze buradan aktarilir
        while not self.rx_queue.empty():
            item = self.rx_queue.get()
            if isinstance(item, tuple):
                error = f"serial error: {item[1]}"
                self._disconnect()
                self.control_pages["manual"].set_status(error, RED)
                self._set_fw(error)
            else:
                self._set_fw(item[:120])
        self.after(50, self._poll_rx)

    def send_frame(self):
        if self.link is None:
            return
        for frame in build_frames(self.angles, self.last_sent):
            self.link.send(frame)

    # --- Hareket ---

    def set_angles(self, angles):
        self.angles = clamp_angles(angles)
        self._refresh_page()
        self.send_frame()

    def stop_motion(self):
        if self._anim_after is not None:
            self.after_cancel(self._anim_after)
            self._anim_after = None

    def animate(self, target, duration_ms):
        self.stop_motion()
        start, end = list(self.angles), clamp_angles(target)
        t0 = time.perf_counter()

        def step():
            t = min(1.0, (time.perf_counter() - t0) * 1000 / duration_ms)
            ease = 0.5 - 0.5 * math.cos(math.pi * t)
            self._anim_after = self.after(20, step) if t < 1.0 else None
            self.set_angles([a + (b - a) * ease for a, b in zip(start, end)])

        step()

    def go_home(self):
        for page in self.control_pages.values():
            page.set_status("moving to Home")
        self.animate(PRESETS["Home"], 900)

    def emergency_stop(self):
        self.stop_motion()
        if self.link is not None:
            self.link.stop()
        for page in self.control_pages.values():
            page.set_status("EMERGENCY STOP", RED)

    def _on_close(self):
        self.stop_motion()
        self._disconnect()
        self.destroy()


if __name__ == "__main__":
    ArmControlApp().mainloop()
