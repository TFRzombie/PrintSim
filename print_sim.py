#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
PrintSim - a single-file 3D print simulator for Klipper printers.
Tuned for the Elegoo Neptune 4 Max + OrcaSlicer / PrusaSlicer G-code.

What it does
  * Reads your printer settings from the G-code itself (the slicer embeds its whole
    config), from a slicer profile (.ini / Orca .json), from Klipper's printer.cfg,
    or live from the printer over the network (Moonraker, port 7125).
  * Reads the bed mesh (auto-leveling) from the printer or printer.cfg and shows how
    the first layer lands on the real bed, with Klipper's mesh fade.
  * Plays the print back layer by layer in 3D, with a time estimate that follows
    Klipper's motion planner (acceleration + square corner velocity).
  * Simulates physics: unsupported overhangs and bridges sag, heat build-up on fast
    layers makes it worse, sagged layers carry up into the next ones, corners lift
    (warping) as the part grows, and the hotend's flow limit is checked.

How to run (Windows)
  1. Install Python 3.10+ from python.org (tick "Add python.exe to PATH").
  2. Double-click this file, or drop a .gcode file onto it, or run:
         python print_sim.py  [optional.gcode]
     Once it's open you can also drag G-code (or a printer.cfg / slicer .ini) onto the window.
     The first run installs numpy, pillow and tkinterdnd2 automatically if they are missing.

Mouse: left-drag = orbit, right-drag (or shift+left) = pan, wheel = zoom.
Keys:  Up/Down = layer, Space = play/pause, Home/End = first/last layer.

Headless use (no window):
  python print_sim.py part.gcode --render out.png --mode sag --exaggerate 5 --report
"""

import sys, os, re, math, json, time, threading, subprocess, argparse, queue
import urllib.request, urllib.parse

APP_NAME = "PrintSim"
APP_VERSION = "1.2"

# pythonw.exe (no console) has no stdout/stderr: send output to a log file instead
if sys.stdout is None or sys.stderr is None:
    try:
        _log = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "printsim.log"), "a",
                    encoding="utf-8", buffering=1)
    except OSError:
        _log = open(os.devnull, "w")
    sys.stdout = sys.stdout or _log
    sys.stderr = sys.stderr or _log


# ----------------------------------------------------------------------------------------
# Dependency bootstrap (numpy + pillow). tkinter ships with the python.org installer.
# ----------------------------------------------------------------------------------------
def _bootstrap():
    missing = []
    try:
        import numpy  # noqa
    except ImportError:
        missing.append("numpy")
    try:
        import PIL  # noqa
    except ImportError:
        missing.append("pillow")
    try:
        import tkinterdnd2  # noqa  (optional: drag & drop onto the window)
    except ImportError:
        try:
            import tkinter  # noqa  only worth installing when there is a GUI
            if sys.stdout is None or os.path.basename(sys.executable).lower() == "pythonw.exe":
                raise ImportError("no console")
            print("PrintSim: installing tkinterdnd2 for drag & drop (first run only)...")
            subprocess.call([sys.executable, "-m", "pip", "install", "--user", "-q", "tkinterdnd2"])
        except Exception:
            pass
    if not missing:
        return
    print("PrintSim: installing " + ", ".join(missing) + " (first run only)...")
    try:
        subprocess.check_call([sys.executable, "-m", "pip", "install", "--user", *missing])
    except Exception as exc:
        print("Could not install automatically:", exc)
        print("Run this in a terminal, then start PrintSim again:")
        print("   " + sys.executable + " -m pip install " + " ".join(missing))
        try:
            input("Press Enter to close...")
        except Exception:
            pass
        sys.exit(1)
    import site, importlib
    try:
        site.addsitedir(site.getusersitepackages())
    except Exception:
        pass
    importlib.invalidate_caches()


_bootstrap()
import numpy as np
from PIL import Image, ImageDraw, ImageFont


# ========================================================================================
# 1. Printer profile
# ========================================================================================
MATERIALS = {
    #        ref nozzle T, glass T, rec. bed T, sag factor, warp factor, density
    "PLA":  dict(t_ref=210, tg=60,  bed=60,  sag=1.00, warp=0.25, rho=1.24),
    "PETG": dict(t_ref=240, tg=80,  bed=80,  sag=1.35, warp=0.40, rho=1.27),
    "ABS":  dict(t_ref=250, tg=105, bed=100, sag=1.20, warp=1.60, rho=1.04),
    "ASA":  dict(t_ref=255, tg=100, bed=100, sag=1.20, warp=1.30, rho=1.07),
    "TPU":  dict(t_ref=225, tg=-30, bed=50,  sag=2.00, warp=0.05, rho=1.21),
    "PA":   dict(t_ref=260, tg=70,  bed=90,  sag=1.40, warp=2.20, rho=1.14),
    "PC":   dict(t_ref=270, tg=145, bed=110, sag=1.10, warp=2.00, rho=1.20),
    "PVA":  dict(t_ref=200, tg=75,  bed=60,  sag=1.30, warp=0.40, rho=1.23),
}

BED_SURFACES = {"Textured PEI": 0.86, "Smooth PEI": 0.80, "Glass": 0.70, "Glass + glue": 0.88}


class Profile:
    """Flat key/value printer+material profile. Every value remembers where it came from."""

    DEFAULTS = {
        "printer_name": "Elegoo Neptune 4 Max (Klipper)",
        "bed_x": 420.0, "bed_y": 420.0, "max_z": 480.0,
        "nozzle": 0.4, "filament_d": 1.75,
        "max_velocity": 500.0, "max_accel": 12000.0, "square_corner_velocity": 5.0,
        "max_flow": 18.0,
        "mesh_fade_start": 1.0, "mesh_fade_end": 10.0,
        "filament_type": "PLA", "nozzle_temp": 210.0, "first_layer_temp": 215.0,
        "bed_temp": 60.0, "fan_max": 100.0, "fan_min": 100.0, "bridge_fan": 100.0,
        "disable_fan_first_layers": 1.0, "min_layer_time": 4.0,
        "filament_density": 1.24, "brim_width": 0.0,
        "layer_height": 0.2, "first_layer_height": 0.2,
        "start_gcode": "",
    }

    def __init__(self):
        self.values = {}
        self.sources = {}
        for k, v in self.DEFAULTS.items():
            self.set(k, v, "built-in N4 Max default")

    def set(self, key, value, source):
        self.values[key] = value
        self.sources[key] = source

    def get(self, key, default=None):
        return self.values.get(key, default)

    def __getitem__(self, key):
        return self.values[key]

    def material(self):
        t = str(self.values.get("filament_type", "PLA")).upper()
        for name in MATERIALS:
            if t.startswith(name):
                return name, MATERIALS[name]
        return "PLA", MATERIALS["PLA"]

    def rows(self):
        return [(k, self.values[k], self.sources.get(k, "")) for k in sorted(self.values)
                if k != "start_gcode"]


def _first(v):
    """Slicer values may be lists, 'a,b' or '50%'. Return the first plain token."""
    if isinstance(v, list):
        v = v[0] if v else ""
    v = str(v).strip().strip('"')
    if "," in v and not re.match(r"^-?\d+x", v):
        v = v.split(",")[0]
    return v


def _num(v):
    try:
        s = _first(v).rstrip("%").strip()
        return float(s)
    except (ValueError, TypeError):
        return None


def parse_kv_text(text):
    """Parse 'key = value' lines (slicer .ini or '; key = value' G-code config block)."""
    out = {}
    for line in text.splitlines():
        line = line.strip()
        if line.startswith(";"):
            line = line.lstrip(";").strip()
        if "=" not in line or line.startswith("#"):
            continue
        k, _, v = line.partition("=")
        k = k.strip()
        if not k or " " in k:
            continue
        out[k] = v.strip()
    return out


# slicer key (PrusaSlicer / OrcaSlicer / Cura-ish) -> profile key
SLICER_KEYS = [
    ("nozzle", ["nozzle_diameter"]),
    ("filament_d", ["filament_diameter"]),
    ("filament_type", ["filament_type"]),
    ("nozzle_temp", ["temperature", "nozzle_temperature"]),
    ("first_layer_temp", ["first_layer_temperature", "nozzle_temperature_initial_layer"]),
    ("bed_temp", ["bed_temperature", "textured_plate_temp", "hot_plate_temp"]),
    ("max_flow", ["max_volumetric_speed", "filament_max_volumetric_speed"]),
    ("fan_max", ["max_fan_speed", "fan_max_speed"]),
    ("fan_min", ["min_fan_speed", "fan_min_speed"]),
    ("bridge_fan", ["bridge_fan_speed", "overhang_fan_speed"]),
    ("disable_fan_first_layers", ["disable_fan_first_layers", "close_fan_the_first_x_layers"]),
    ("min_layer_time", ["slowdown_below_layer_time", "slow_down_layer_time"]),
    ("filament_density", ["filament_density"]),
    ("brim_width", ["brim_width"]),
    ("layer_height", ["layer_height"]),
    ("first_layer_height", ["first_layer_height", "initial_layer_print_height"]),
    ("max_z", ["max_print_height", "printable_height"]),
    ("max_velocity", ["machine_max_speed_x", "machine_max_feedrate_x"]),
    ("max_accel", ["machine_max_acceleration_x"]),
]


def _locked(profile, key):
    """Values read from the printer itself beat the slicer's copy of them."""
    src = profile.sources.get(key, "")
    return src.startswith("printer (") or "[" in src


def apply_slicer_config(profile, kv, source):
    n = 0
    for pkey, skeys in SLICER_KEYS:
        if _locked(profile, pkey):
            continue
        for sk in skeys:
            if sk in kv and str(kv[sk]).strip() not in ("", "nil"):
                if pkey == "filament_type":
                    profile.set(pkey, _first(kv[sk]).upper(), source)
                    n += 1
                    break
                val = _num(kv[sk])
                if val is not None:
                    if pkey in ("max_velocity", "max_accel") and val <= 0:
                        continue
                    profile.set(pkey, val, source)
                    n += 1
                    break
    # Orca picks the bed temperature by plate type
    plate = _first(kv.get("curr_bed_type", "")).lower()
    for name, key in (("textured", "textured_plate_temp"), ("cool", "cool_plate_temp"),
                      ("engineering", "eng_plate_temp"), ("high temp", "hot_plate_temp"),
                      ("smooth", "hot_plate_temp")):
        if name in plate and key in kv and _num(kv[key]):
            profile.set("bed_temp", _num(kv[key]), source + " (" + plate + ")")
    shape = kv.get("bed_shape") or kv.get("printable_area")
    if shape:
        pts = re.findall(r"(-?[\d.]+)x(-?[\d.]+)", str(shape))
        if pts and not _locked(profile, "bed_x"):
            xs = [float(a) for a, _ in pts]
            ys = [float(b) for _, b in pts]
            profile.set("bed_x", max(xs) - min(xs), source)
            profile.set("bed_y", max(ys) - min(ys), source)
            n += 1
    for k in ("start_gcode", "machine_start_gcode"):
        if k in kv:
            profile.set("start_gcode", kv[k].replace("\\n", "\n"), source)
    pn = kv.get("printer_model") or kv.get("printer_settings_id") or kv.get("printer_preset")
    if pn and _first(pn):
        profile.set("printer_name", _first(pn), source)
    return n


def load_profile_file(profile, path):
    """Load .ini / .json (Orca) / printer.cfg (Klipper). Returns (n_values, BedMesh or None)."""
    with open(path, "r", encoding="utf-8", errors="replace") as fh:
        text = fh.read()
    name = os.path.basename(path)
    if path.lower().endswith(".json"):
        try:
            data = json.loads(text)
        except json.JSONDecodeError:
            data = {}
        kv = {k: (v if not isinstance(v, list) else (v[0] if v else "")) for k, v in data.items()}
        return apply_slicer_config(profile, kv, name), None
    if "[printer]" in text or "[stepper_x]" in text or "#*# [bed_mesh" in text:
        return parse_klipper_cfg(profile, text, name)
    return apply_slicer_config(profile, parse_kv_text(text), name), None


# ========================================================================================
# 2. Bed mesh (Klipper)
# ========================================================================================
class BedMesh:
    def __init__(self, z, x0, x1, y0, y1, name="default", source=""):
        self.z = np.asarray(z, dtype=np.float64)      # rows = Y, cols = X
        self.x0, self.x1, self.y0, self.y1 = float(x0), float(x1), float(y0), float(y1)
        self.name = name
        self.source = source

    def sample(self, x, y):
        """Bilinear interpolation, clamped at the mesh edge (like Klipper)."""
        ny, nx = self.z.shape
        fx = np.clip((np.asarray(x) - self.x0) / max(1e-9, self.x1 - self.x0), 0, 1) * (nx - 1)
        fy = np.clip((np.asarray(y) - self.y0) / max(1e-9, self.y1 - self.y0), 0, 1) * (ny - 1)
        ix = np.clip(np.floor(fx).astype(int), 0, max(0, nx - 2))
        iy = np.clip(np.floor(fy).astype(int), 0, max(0, ny - 2))
        tx = fx - ix
        ty = fy - iy
        if nx == 1 or ny == 1:
            return np.full(np.shape(fx), float(self.z.mean()))
        z00 = self.z[iy, ix]; z10 = self.z[iy, ix + 1]
        z01 = self.z[iy + 1, ix]; z11 = self.z[iy + 1, ix + 1]
        return (z00 * (1 - tx) * (1 - ty) + z10 * tx * (1 - ty) + z01 * (1 - tx) * ty + z11 * tx * ty)

    def stats(self):
        return dict(min=float(self.z.min()), max=float(self.z.max()),
                    range=float(self.z.max() - self.z.min()), mean=float(self.z.mean()),
                    std=float(self.z.std()), points="%dx%d" % (self.z.shape[1], self.z.shape[0]))


def _parse_points(pts):
    if isinstance(pts, list):
        return [[float(v) for v in row] for row in pts]
    rows = []
    for line in str(pts).strip().splitlines():
        line = line.strip().strip(",")
        if line:
            rows.append([float(v) for v in line.split(",") if v.strip()])
    return rows


def parse_klipper_cfg(profile, text, source):
    n = 0
    sections = {}
    cur = None
    saved = {}
    saved_cur = None
    for raw in text.splitlines():
        if raw.startswith("#*#"):
            line = raw[3:].strip()
            m = re.match(r"\[(.+)\]", line)
            if m:
                saved_cur = m.group(1).strip()
                saved[saved_cur] = {}
                last_key = None
                continue
            if saved_cur is None:
                continue
            if "=" in line:
                k, _, v = line.partition("=")
                last_key = k.strip()
                saved[saved_cur][last_key] = v.strip()
            elif last_key:
                saved[saved_cur][last_key] += "\n" + line
            continue
        line = raw.split("#")[0].rstrip()
        if not line.strip():
            continue
        m = re.match(r"\s*\[(.+)\]", line)
        if m:
            cur = m.group(1).strip()
            sections.setdefault(cur, {})
            continue
        if cur and (":" in line or "=" in line):
            k, _, v = re.split(r"([:=])", line, maxsplit=1)
            sections[cur][k.strip()] = v.strip()
    p = sections.get("printer", {})
    for key, pk in (("max_velocity", "max_velocity"), ("max_accel", "max_accel"),
                    ("square_corner_velocity", "square_corner_velocity")):
        if _num(p.get(key)) is not None:
            profile.set(pk, _num(p[key]), source + " [printer]")
            n += 1
    for ax, pk in (("stepper_x", "bed_x"), ("stepper_y", "bed_y"), ("stepper_z", "max_z")):
        if _num(sections.get(ax, {}).get("position_max")) is not None:
            profile.set(pk, _num(sections[ax]["position_max"]), source + " [" + ax + "]")
            n += 1
    ex = sections.get("extruder", {})
    if _num(ex.get("nozzle_diameter")):
        profile.set("nozzle", _num(ex["nozzle_diameter"]), source + " [extruder]")
    if _num(ex.get("filament_diameter")):
        profile.set("filament_d", _num(ex["filament_diameter"]), source + " [extruder]")
    bm = sections.get("bed_mesh", {})
    for key, pk in (("fade_start", "mesh_fade_start"), ("fade_end", "mesh_fade_end")):
        if _num(bm.get(key)) is not None:
            profile.set(pk, _num(bm[key]), source + " [bed_mesh]")
            n += 1
    mesh = None
    for sec, vals in saved.items():
        if sec.startswith("bed_mesh") and "points" in vals:
            try:
                rows = _parse_points(vals["points"])
                mesh = BedMesh(rows, _num(vals.get("min_x")), _num(vals.get("max_x")),
                               _num(vals.get("min_y")), _num(vals.get("max_y")),
                               name=sec.replace("bed_mesh", "").strip() or "default",
                               source=source + " (saved mesh)")
                if mesh.name == "default":
                    break
            except Exception:
                mesh = None
    return n, mesh


# ========================================================================================
# 3. Live printer (Moonraker API)
# ========================================================================================
class Moonraker:
    def __init__(self, host, port=7125, api_key=""):
        host = host.strip().replace("http://", "").replace("https://", "").rstrip("/")
        if ":" in host:
            host, _, p = host.partition(":")
            port = int(p)
        self.base = "http://%s:%d" % (host, int(port))
        self.api_key = api_key.strip()

    def _get(self, path, raw=False, timeout=8):
        req = urllib.request.Request(self.base + path)
        if self.api_key:
            req.add_header("X-Api-Key", self.api_key)
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))  # printer is on the LAN
        with opener.open(req, timeout=timeout) as r:
            data = r.read()
        return data if raw else json.loads(data.decode("utf-8"))

    def fetch(self, profile):
        """Read live settings + bed mesh. Returns (summary_lines, BedMesh or None, mesh_active)."""
        q = "/printer/objects/query?toolhead&bed_mesh&configfile=settings&extruder&heater_bed"
        st = self._get(q)["result"]["status"]
        src = "printer (" + self.base + ")"
        lines = []
        th = st.get("toolhead", {})
        for key in ("max_velocity", "max_accel", "square_corner_velocity"):
            if th.get(key) is not None:
                profile.set(key, float(th[key]), src)
                lines.append("%s = %s" % (key, th[key]))
        amax = th.get("axis_maximum")
        if amax:
            profile.set("bed_x", float(amax[0]), src)
            profile.set("bed_y", float(amax[1]), src)
            profile.set("max_z", float(amax[2]), src)
        settings = st.get("configfile", {}).get("settings", {})
        bm = settings.get("bed_mesh", {})
        for key, pk in (("fade_start", "mesh_fade_start"), ("fade_end", "mesh_fade_end")):
            if bm.get(key) is not None:
                profile.set(pk, float(bm[key]), src)
                lines.append("mesh %s = %s" % (key, bm[key]))
        ex = settings.get("extruder", {})
        if ex.get("nozzle_diameter"):
            profile.set("nozzle", float(ex["nozzle_diameter"]), src)
        mesh = None
        live = st.get("bed_mesh", {})
        active = bool(live.get("profile_name"))
        mat = live.get("probed_matrix") or []
        if mat and mat[0] and live.get("mesh_min"):
            mesh = BedMesh(mat, live["mesh_min"][0], live["mesh_max"][0],
                           live["mesh_min"][1], live["mesh_max"][1],
                           name=live.get("profile_name") or "live", source=src + " live mesh")
        if mesh is None:
            profs = live.get("profiles") or {}
            for name, pr in profs.items():
                try:
                    mp = pr["mesh_params"]
                    mesh = BedMesh(pr["points"], mp["min_x"], mp["max_x"], mp["min_y"], mp["max_y"],
                                   name=name, source=src + " saved profile")
                    break
                except Exception:
                    pass
        if mesh is None:
            for sec, vals in settings.items():
                if sec.startswith("bed_mesh ") and "points" in vals:
                    try:
                        mesh = BedMesh(_parse_points(vals["points"]), vals["min_x"], vals["max_x"],
                                       vals["min_y"], vals["max_y"], name=sec[9:],
                                       source=src + " saved mesh")
                        break
                    except Exception:
                        pass
        h = st.get("extruder", {})
        b = st.get("heater_bed", {})
        lines.append("Hotend %.0f°C (target %.0f), bed %.0f°C (target %.0f)" % (
            h.get("temperature", 0), h.get("target", 0), b.get("temperature", 0), b.get("target", 0)))
        lines.append("Mesh: " + (("'%s' %s, active" % (mesh.name, mesh.stats()["points"])) if mesh and active
                                 else ("found '%s' but no profile is loaded right now" % mesh.name) if mesh
                                 else "none found"))
        return lines, mesh, active

    def list_gcodes(self):
        res = self._get("/server/files/list?root=gcodes")["result"]
        res.sort(key=lambda f: -f.get("modified", 0))
        return [f["path"] for f in res if f["path"].lower().endswith((".gcode", ".gco", ".g"))]

    def download_gcode(self, path):
        return self._get("/server/files/gcodes/" + urllib.parse.quote(path), raw=True, timeout=120)


def local_subnets():
    """The /24 networks this PC is on (e.g. ['192.168.1']). Nothing is sent to the internet."""
    import socket
    ips = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))      # picks the Wi-Fi/LAN interface; no packet is sent
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for ip in socket.gethostbyname_ex(socket.gethostname())[2]:
            ips.add(ip)
    except OSError:
        pass
    nets = []
    for ip in ips:
        if ip.startswith(("127.", "169.254.")):
            continue
        net = ip.rsplit(".", 1)[0]
        if net not in nets:
            nets.append(net)
    return nets


def discover_printers(subnets=None, port=7125, progress=None, timeout=0.4):
    """Find Klipper printers (Moonraker API) on the local network.
    Returns a list of dicts: ip, name, state, klipper version."""
    import socket
    from concurrent.futures import ThreadPoolExecutor
    subnets = subnets or local_subnets()
    hosts = ["%s.%d" % (n, i) for n in subnets for i in range(1, 255)]
    done = [0]

    def probe(ip):
        try:
            with socket.create_connection((ip, port), timeout=timeout):
                pass
        except OSError:
            return None
        finally:
            done[0] += 1
            if progress and done[0] % 16 == 0:
                progress("Searching %s for 3D printers" % ", ".join(n + ".x" for n in subnets),
                         done[0] / max(1, len(hosts)))
        info = dict(ip=ip, name=ip, state="", version="")
        try:
            mr = Moonraker(ip, port)
            r = mr._get("/printer/info", timeout=3)["result"]
            info["name"] = r.get("hostname") or ip
            info["state"] = r.get("state", "")
            info["version"] = r.get("software_version", "")
            try:
                st = mr._get("/printer/objects/query?print_stats", timeout=3)["result"]["status"]
                ps = st.get("print_stats", {})
                if ps.get("state"):
                    info["state"] = ps["state"] + ((" - " + ps["filename"]) if ps.get("filename") else "")
            except Exception:
                pass
        except Exception:
            info["name"] = ip + " (port %d open)" % port
        return info

    with ThreadPoolExecutor(max_workers=96) as ex:
        found = [r for r in ex.map(probe, hosts) if r]
    return found


# ========================================================================================
# 4. G-code parser
# ========================================================================================
FEATURES = ["outer wall", "inner wall", "overhang wall", "sparse infill", "solid infill",
            "top surface", "bottom surface", "bridge", "gap fill", "skirt/brim", "support",
            "support interface", "ironing", "start/custom", "other"]
F_IDX = {n: i for i, n in enumerate(FEATURES)}
FEATURE_COLORS = np.array([
    (255, 145, 40), (255, 215, 90), (60, 120, 255), (190, 40, 40), (160, 50, 200),
    (255, 70, 70), (130, 90, 220), (90, 160, 255), (240, 240, 240), (0, 200, 170),
    (60, 200, 60), (40, 150, 40), (255, 160, 200), (140, 140, 140), (200, 200, 200)],
    dtype=np.float32)


def classify_feature(name):
    s = name.lower().strip()
    if "overhang" in s:
        return F_IDX["overhang wall"]
    if "external perimeter" in s or "outer wall" in s or "wall-outer" in s or s == "outer":
        return F_IDX["outer wall"]
    if "perimeter" in s or "inner wall" in s or "wall-inner" in s or s == "wall":
        return F_IDX["inner wall"]
    if "bridge" in s:
        return F_IDX["bridge"]
    if "skirt" in s or "brim" in s:
        return F_IDX["skirt/brim"]
    if "interface" in s:
        return F_IDX["support interface"]
    if "support" in s:
        return F_IDX["support"]
    if "top" in s:
        return F_IDX["top surface"]
    if "bottom" in s:
        return F_IDX["bottom surface"]
    if "gap" in s:
        return F_IDX["gap fill"]
    if "iron" in s:
        return F_IDX["ironing"]
    if "solid" in s or s == "skin":
        return F_IDX["solid infill"]
    if "infill" in s or s == "fill":
        return F_IDX["sparse infill"]
    if "custom" in s or "purge" in s or "prime" in s:
        return F_IDX["start/custom"]
    return F_IDX["other"]


class Toolpath:
    """All moves as numpy arrays (one row per linear segment)."""

    def __init__(self, cols, layer_z, layer_h, meta):
        for k, v in cols.items():
            setattr(self, k, v)
        self.layer_z = layer_z
        self.layer_h = layer_h
        self.meta = meta
        self.n = len(self.x0)
        self.n_layers = len(layer_z)


_word = re.compile(r"([A-Za-z])\s*([-+]?(?:\d+\.?\d*|\.\d+))")


def parse_gcode(text, profile, progress=None):
    """Parse G-code text into a Toolpath. Handles G0-G3, G90/91, M82/83, G92, M106/107,
    M104/109, M204, SET_VELOCITY_LIMIT, M220/221 and Prusa/Orca/Cura layer + feature tags."""
    lines = text.splitlines()
    nlines = len(lines)
    fil_area = math.pi * (profile["filament_d"] / 2.0) ** 2

    X = Y = Z = 0.0
    E = 0.0
    F = 3000.0 / 60.0
    abs_xyz = True
    abs_e = False
    fan = 0.0
    temp = profile["nozzle_temp"]
    accel = min(3000.0, profile["max_accel"])
    speed_factor = 1.0
    flow_factor = 1.0
    feature = F_IDX["start/custom"]
    width_tag = 0.0
    height_tag = 0.0
    layer = -1
    layer_z = []
    layer_h = []
    have_markers = bool(re.search(r"^;\s*(LAYER_CHANGE|CHANGE_LAYER|LAYER:\d)", text, re.M))
    pending_z = None
    last_extrude_z = -1.0
    out = {k: [] for k in ("x0", "y0", "z0", "x1", "y1", "z1", "e", "f", "feat", "layer",
                           "wtag", "htag", "fan", "temp", "accel", "line")}
    a_x0, a_y0, a_z0 = out["x0"].append, out["y0"].append, out["z0"].append
    a_x1, a_y1, a_z1 = out["x1"].append, out["y1"].append, out["z1"].append
    a_e, a_f, a_ft, a_l = out["e"].append, out["f"].append, out["feat"].append, out["layer"].append
    a_w, a_h, a_fan, a_t = out["wtag"].append, out["htag"].append, out["fan"].append, out["temp"].append
    a_acc, a_ln = out["accel"].append, out["line"].append
    meta = dict(slicer="unknown", config_lines=[], mesh_cmd=False, macros=set(), dwell=0.0)
    in_cfg = False

    def emit(nx, ny, nz, de):
        a_x0(X); a_y0(Y); a_z0(Z); a_x1(nx); a_y1(ny); a_z1(nz)
        a_e(de * flow_factor); a_f(F * speed_factor); a_ft(feature); a_l(layer)
        a_w(width_tag); a_h(height_tag); a_fan(fan); a_t(temp); a_acc(accel); a_ln(ln)

    def new_layer(z=None):
        nonlocal layer
        layer += 1
        layer_z.append(z if z is not None else Z)
        layer_h.append(0.0)

    for ln in range(nlines):
        if progress and ln % 50000 == 0:
            progress("Reading G-code", ln / max(1, nlines))
        raw = lines[ln]
        if not raw:
            continue
        code, _, comment = raw.partition(";")
        if comment:
            c = comment.strip()
            if in_cfg:
                if "_config = end" in c or "CONFIG_BLOCK_END" in c:
                    in_cfg = False
                else:
                    meta["config_lines"].append(c)
            if c.startswith("LAYER_CHANGE") or c.startswith("CHANGE_LAYER") or \
                    (c.startswith("LAYER:") and not c.startswith("LAYER:-")):
                have_markers = True
                new_layer(pending_z)
                pending_z = None
            elif c.startswith("Z:") or c.startswith("Z_HEIGHT:"):
                try:
                    zz = float(c.split(":", 1)[1])
                    if layer >= 0 and layer_h[layer] == 0.0 and abs(layer_z[layer] - zz) > 1e-6:
                        layer_z[layer] = zz
                except ValueError:
                    pass
            elif c.startswith("HEIGHT:") or c.startswith("LAYER_HEIGHT:"):
                try:
                    height_tag = float(c.split(":", 1)[1])
                    if layer >= 0:
                        layer_h[layer] = height_tag
                except ValueError:
                    pass
            elif c.startswith("TYPE:") or c.startswith("FEATURE:"):
                feature = classify_feature(c.split(":", 1)[1])
            elif c.startswith("WIDTH:") or c.startswith("LINE_WIDTH:"):
                try:
                    width_tag = float(c.split(":", 1)[1])
                except ValueError:
                    pass
            elif "prusaslicer_config = begin" in c or "CONFIG_BLOCK_START" in c:
                in_cfg = True
            elif c.startswith("generated by") or c.startswith("Generated with"):
                meta["slicer"] = c
            elif "FLAVOR:" in c or "Cura" in c[:20]:
                meta["slicer"] = meta["slicer"] if meta["slicer"] != "unknown" else c
            if not code.strip():
                continue
        code = code.strip()
        if not code:
            continue
        head = code.split(None, 1)[0].upper()
        if head in ("G1", "G0", "G2", "G3"):
            nx, ny, nz, de = X, Y, Z, 0.0
            ii = jj = None
            hasE = False
            for letter, val in _word.findall(code[len(head):]):
                v = float(val)
                letter = letter.upper()
                if letter == "X":
                    nx = v if abs_xyz else X + v
                elif letter == "Y":
                    ny = v if abs_xyz else Y + v
                elif letter == "Z":
                    nz = v if abs_xyz else Z + v
                elif letter == "E":
                    hasE = True
                    if abs_e:
                        de = v - E
                        E = v
                    else:
                        de = v
                elif letter == "F":
                    F = v / 60.0
                elif letter == "I":
                    ii = v
                elif letter == "J":
                    jj = v
            if de > 0 and not have_markers and nz > last_extrude_z + 1e-4 and \
                    (nx != X or ny != Y):
                new_layer(nz)
            if de > 0 and (nx != X or ny != Y):
                last_extrude_z = nz
            if head in ("G2", "G3") and ii is not None and jj is not None:
                cx, cy = X + ii, Y + jj
                r = math.hypot(ii, jj)
                a0 = math.atan2(Y - cy, X - cx)
                a1 = math.atan2(ny - cy, nx - cx)
                sweep = a1 - a0
                if head == "G2":
                    if sweep >= -1e-9:
                        sweep -= 2 * math.pi
                else:
                    if sweep <= 1e-9:
                        sweep += 2 * math.pi
                nseg = max(2, int(abs(sweep) * r / 0.8), int(abs(sweep) / 0.2))
                sz = Z
                for k in range(1, nseg + 1):
                    t = k / nseg
                    px = cx + r * math.cos(a0 + sweep * t) if k < nseg else nx
                    py = cy + r * math.sin(a0 + sweep * t) if k < nseg else ny
                    pz = sz + (nz - sz) * t
                    emit(px, py, pz, de / nseg)
                    X, Y, Z = px, py, pz
            else:
                if nx != X or ny != Y or nz != Z or hasE:
                    emit(nx, ny, nz, de)
                X, Y, Z = nx, ny, nz
        elif head == "G90":
            abs_xyz = True
            abs_e = True if not meta.get("m83") else abs_e
        elif head == "G91":
            abs_xyz = False
        elif head == "M82":
            abs_e = True
            meta["m83"] = False
        elif head == "M83":
            abs_e = False
            meta["m83"] = True
        elif head == "G92":
            for letter, val in _word.findall(code[3:]):
                letter = letter.upper()
                if letter == "E":
                    E = float(val)
                elif letter == "X":
                    X = float(val)
                elif letter == "Y":
                    Y = float(val)
                elif letter == "Z":
                    Z = float(val)
        elif head == "G28":
            X = Y = 0.0
            Z = 0.0
        elif head == "M106":
            m = re.search(r"S\s*([\d.]+)", code[4:], re.I)
            fan = min(1.0, float(m.group(1)) / 255.0) if m else 1.0
            if m and float(m.group(1)) <= 1.0 and "." in m.group(1):
                fan = float(m.group(1))
        elif head == "M107":
            fan = 0.0
        elif head in ("M104", "M109"):
            m = re.search(r"S\s*([\d.]+)", code[4:], re.I)
            if m and float(m.group(1)) > 0:
                temp = float(m.group(1))
        elif head == "M204":
            m = re.search(r"[SP]\s*([\d.]+)", code[4:], re.I)
            if m:
                accel = min(profile["max_accel"], float(m.group(1)))
        elif head == "M220":
            m = re.search(r"S\s*([\d.]+)", code[4:], re.I)
            if m:
                speed_factor = float(m.group(1)) / 100.0
        elif head == "M221":
            m = re.search(r"S\s*([\d.]+)", code[4:], re.I)
            if m:
                flow_factor = float(m.group(1)) / 100.0
        elif head == "G4":
            m = re.search(r"([PS])\s*([\d.]+)", code[2:], re.I)
            if m:
                meta["dwell"] += float(m.group(2)) / (1000.0 if m.group(1).upper() == "P" else 1.0)
        elif head == "SET_VELOCITY_LIMIT":
            m = re.search(r"ACCEL=([\d.]+)", code, re.I)
            if m:
                accel = min(profile["max_accel"], float(m.group(1)))
        elif head == "SET_FAN_SPEED":
            m = re.search(r"SPEED=([\d.]+)", code, re.I)
            if m and "FAN=" in code.upper():
                pass
        elif head.startswith("BED_MESH"):
            meta["mesh_cmd"] = True
        elif head and head[0].isalpha() and not re.match(r"^[GMT]\d", head):
            meta["macros"].add(head)

    if progress:
        progress("Building toolpath", 1.0)
    cols = {k: np.asarray(v, dtype=np.float32) for k, v in out.items()}
    cols["feat"] = cols["feat"].astype(np.int16)
    cols["layer"] = cols["layer"].astype(np.int32)
    cols["line"] = np.asarray(out["line"], dtype=np.int64)
    if not layer_z:
        layer_z, layer_h = [0.2], [0.2]
    lz = np.asarray(layer_z, dtype=np.float32)
    lh = np.asarray(layer_h, dtype=np.float32)
    for i in range(len(lh)):
        if lh[i] <= 0:
            lh[i] = lz[i] - (lz[i - 1] if i > 0 else 0.0)
            if lh[i] <= 0:
                lh[i] = profile["layer_height"]
    tp = Toolpath(cols, lz, lh, meta)
    tp.fil_area = fil_area
    dx = tp.x1 - tp.x0
    dy = tp.y1 - tp.y0
    dz = tp.z1 - tp.z0
    tp.length = np.sqrt(dx * dx + dy * dy + dz * dz).astype(np.float32)
    tp.xy_len = np.sqrt(dx * dx + dy * dy)
    tp.extrude = (tp.e > 1e-6) & (tp.xy_len > 1e-5)
    # line height + width (from tags, else from extrusion volume)
    li = np.clip(tp.layer, 0, len(lh) - 1)
    h = np.where(tp.htag > 0, tp.htag, lh[li]).astype(np.float32)
    area = tp.e * fil_area / np.maximum(tp.xy_len, 1e-6)
    w_calc = (area - math.pi * h * h / 4.0) / np.maximum(h, 1e-3) + h
    w = np.where(tp.wtag > 0, tp.wtag, np.clip(w_calc, 0.1, 3.0)).astype(np.float32)
    tp.height = h
    tp.width = w
    # the slicer's embedded config
    if meta["config_lines"]:
        kv = parse_kv_text("\n".join(meta["config_lines"]))
        apply_slicer_config(profile, kv, "G-code config block")
    return tp


# ========================================================================================
# 5. Klipper-style motion planner (time estimate + real speeds)
# ========================================================================================
def plan_motion(tp, profile, progress=None):
    n = tp.n
    vmax_cfg = profile["max_velocity"]
    scv = profile["square_corner_velocity"]
    L = tp.length.astype(np.float64)
    vmax = np.minimum(tp.f.astype(np.float64), vmax_cfg)
    vmax = np.maximum(vmax, 0.5)
    acc = np.maximum(tp.accel.astype(np.float64), 100.0)
    moving = L > 1e-6
    ux = np.zeros(n); uy = np.zeros(n); uz = np.zeros(n)
    ux[moving] = (tp.x1 - tp.x0)[moving] / L[moving]
    uy[moving] = (tp.y1 - tp.y0)[moving] / L[moving]
    uz[moving] = (tp.z1 - tp.z0)[moving] / L[moving]
    # junction speed limit (Klipper junction deviation from square_corner_velocity)
    jv2 = np.zeros(n)
    prev = np.r_[-1, np.arange(n - 1)]
    for_j = moving & np.r_[False, moving[:-1]]
    idx = np.nonzero(for_j)[0]
    if len(idx):
        p = idx - 1
        cos_t = -(ux[idx] * ux[p] + uy[idx] * uy[p] + uz[idx] * uz[p])
        cos_t = np.clip(cos_t, -0.999999, 0.999999)
        sin_half = np.sqrt(0.5 * (1.0 - cos_t))
        a = np.minimum(acc[idx], acc[p])
        jd = scv * scv * (math.sqrt(2.0) - 1.0) / a
        r = jd * sin_half / np.maximum(1.0 - sin_half, 1e-9)
        v2 = r * a
        v2 = np.minimum(v2, np.minimum(vmax[idx] ** 2, vmax[p] ** 2))
        jv2[idx] = v2
    del prev
    # backward pass: max speed at the end of each move
    end2 = np.zeros(n)
    nxt_allowed = 0.0
    if progress:
        progress("Planning motion (Klipper lookahead)", 0.0)
    Lm = L.tolist(); am = acc.tolist(); jl = jv2.tolist(); mv = moving.tolist()
    end2l = [0.0] * n
    for i in range(n - 1, -1, -1):
        if not mv[i]:
            nxt_allowed = 0.0
            continue
        e2 = min(jl[i + 1], nxt_allowed) if i + 1 < n else 0.0
        end2l[i] = e2
        nxt_allowed = e2 + 2.0 * am[i] * Lm[i]
    # forward pass + trapezoids
    t = np.zeros(n)
    tl = [0.0] * n
    vm2 = (vmax ** 2).tolist()
    start2 = 0.0
    el = tp.e.tolist()
    fl = tp.f.tolist()
    for i in range(n):
        if not mv[i]:
            fv = fl[i] if fl[i] > 0 else 30.0
            tl[i] = abs(el[i]) / max(fv, 1.0) if el[i] else 0.0
            start2 = 0.0
            continue
        s2 = min(start2, jl[i])
        a = am[i]
        Li = Lm[i]
        e2 = min(end2l[i], s2 + 2.0 * a * Li)
        c2 = min(vm2[i], (2.0 * a * Li + s2 + e2) * 0.5)
        c2 = max(c2, s2, e2)
        vc = math.sqrt(c2)
        vs = math.sqrt(s2)
        ve = math.sqrt(e2)
        d_acc = (c2 - s2) / (2.0 * a)
        d_dec = (c2 - e2) / (2.0 * a)
        d_cru = max(0.0, Li - d_acc - d_dec)
        tl[i] = (vc - vs) / a + (vc - ve) / a + (d_cru / vc if vc > 0 else 0.0)
        start2 = e2
    t = np.asarray(tl)
    tp.duration = t.astype(np.float32)
    tp.t_start = np.r_[0.0, np.cumsum(t)[:-1]].astype(np.float64)
    tp.speed = np.where(moving, L / np.maximum(t, 1e-6), 0.0).astype(np.float32)
    tp.flow = np.where(tp.extrude, tp.e * tp.fil_area / np.maximum(t, 1e-6), 0.0).astype(np.float32)
    tp.total_time = float(t.sum() + tp.meta.get("dwell", 0.0))
    # per-layer time
    li = tp.layer
    lt = np.zeros(tp.n_layers)
    ok = li >= 0
    np.add.at(lt, li[ok], t[ok])
    tp.layer_time = lt.astype(np.float32)
    return tp


# ========================================================================================
# 6. Physics: support, sag, bridges, inheritance, warping, bed mesh
# ========================================================================================
class PhysicsOptions:
    def __init__(self):
        self.material = "auto"
        self.ambient = 22.0
        self.enclosure = False
        self.surface = "Textured PEI"
        self.mesh_mode = "auto"     # auto / applied / not applied
        self.fan_override = None    # None or 0..100
        self.z_offset_error = 0.0   # mm, + = nozzle too high


CLS_NAMES = ["supported", "partial overhang", "overhang (held by wall)", "bridge", "cantilever", "floating"]


class Simulation:
    """Samples every extrusion and computes physical deformation per sample."""

    def __init__(self, tp, profile, mesh, opts, progress=None):
        self.tp, self.profile, self.mesh, self.opts = tp, profile, mesh, opts
        self.progress = progress or (lambda *a: None)
        self.issues = []
        if opts.material == "auto":
            self.mat_name, self.mat = profile.material()
        else:
            self.mat_name, self.mat = opts.material, MATERIALS.get(opts.material, MATERIALS["PLA"])
        self._sample()
        self._mesh_effects()
        self._support_and_sag()
        self._warp_static()
        self._flow_check()
        self._config_checks()

    # ---------- sampling ----------
    def _sample(self):
        tp = self.tp
        ext = np.nonzero(tp.extrude & (tp.layer >= 0))[0]
        total = float(tp.xy_len[ext].sum()) if len(ext) else 0.0
        self.total_extrusion_len = total
        step = max(0.4, total / 1.6e6)
        self.step = step
        n_per = np.maximum(1, np.ceil(tp.xy_len[ext] / step).astype(np.int64))
        S = int(n_per.sum())
        mv = np.repeat(ext, n_per)
        start = np.repeat(np.cumsum(n_per) - n_per, n_per)
        k = np.arange(S) - start
        tt = ((k + 0.5) / np.repeat(n_per, n_per)).astype(np.float32)
        self.mv = mv
        self.x = tp.x0[mv] + tt * (tp.x1[mv] - tp.x0[mv])
        self.y = tp.y0[mv] + tt * (tp.y1[mv] - tp.y0[mv])
        self.z = tp.z0[mv] + tt * (tp.z1[mv] - tp.z0[mv])
        self.layer = tp.layer[mv]
        self.w = tp.width[mv]
        self.h = tp.height[mv]
        self.feat = tp.feat[mv]
        self.time = (tp.t_start[mv] + tt * tp.duration[mv]).astype(np.float64)
        # paths: consecutive extrusion moves that touch each other
        cont = np.zeros(len(ext), dtype=bool)
        if len(ext) > 1:
            a, b = ext[:-1], ext[1:]
            cont[1:] = (b == a + 1) & (np.abs(tp.x0[b] - tp.x1[a]) < 1e-3) & \
                       (np.abs(tp.y0[b] - tp.y1[a]) < 1e-3) & (tp.layer[b] == tp.layer[a])
        move_path = np.cumsum(~cont)
        self.path = np.repeat(move_path, n_per).astype(np.int64)
        # arc length along each path
        d = np.zeros(S, dtype=np.float32)
        if S > 1:
            d[1:] = np.hypot(np.diff(self.x), np.diff(self.y))
            d[1:][self.path[1:] != self.path[:-1]] = 0.0
        cs = np.cumsum(d, dtype=np.float64)
        first = np.r_[True, self.path[1:] != self.path[:-1]]
        base = np.maximum.accumulate(np.where(first, cs, 0.0))
        self.s = (cs - base).astype(np.float32)
        self.S = S
        # layer index ranges (samples are sorted by move order == layer order mostly)
        self.layer_order = np.argsort(self.layer, kind="stable")
        sl = self.layer[self.layer_order]
        self.layer_start = np.searchsorted(sl, np.arange(tp.n_layers + 1))
        # bounding box (model only)
        if S:
            self.bbox = (float(self.x.min()), float(self.x.max()), float(self.y.min()),
                         float(self.y.max()), 0.0, float(self.z.max()))
        else:
            self.bbox = (0, 1, 0, 1, 0, 1)
        self.droop = np.zeros(S, dtype=np.float32)
        self.cls = np.zeros(S, dtype=np.int8)
        self.ovh = np.zeros(S, dtype=np.float32)
        self.mesh_dz = np.zeros(S, dtype=np.float32)
        self.squish = np.ones(S, dtype=np.float32)
        self.adh = np.ones(S, dtype=np.float32)

    def layer_idx(self, L):
        return self.layer_order[self.layer_start[L]:self.layer_start[L + 1]]

    # ---------- bed mesh ----------
    def mesh_applied(self):
        mode = self.opts.mesh_mode
        if mode == "applied":
            return True
        if mode == "not applied":
            return False
        if getattr(self.profile, "mesh_active", None) is not None:
            return bool(self.profile.mesh_active)
        sg = (self.profile.get("start_gcode") or "").upper()
        return bool(self.tp.meta.get("mesh_cmd")) or "BED_MESH" in sg

    def mesh_factor(self, z):
        fs, fe = self.profile["mesh_fade_start"], self.profile["mesh_fade_end"]
        if fe <= fs:
            return np.ones_like(z)
        return np.clip((fe - z) / (fe - fs), 0.0, 1.0)

    def _mesh_effects(self):
        name, mat = self.mat_name, self.mat
        surf = BED_SURFACES.get(self.opts.surface, 0.85)
        base = surf + min(0.1, self.profile["brim_width"] / 50.0)
        bed = self.profile["bed_temp"]
        base -= float(np.clip((mat["bed"] - 5 - bed) / 20.0, 0, 1)) * 0.35
        base -= float(np.clip((bed - mat["bed"] - 15) / 20.0, 0, 1)) * 0.15
        self.base_adhesion = float(np.clip(base, 0.05, 0.98))
        self.adh[:] = self.base_adhesion
        if self.S == 0:
            return
        applied = self.mesh_applied()
        self.applied = applied
        if self.mesh is None:
            surf_z = np.zeros(self.S, dtype=np.float32)
        else:
            surf_z = self.mesh.sample(self.x, self.y).astype(np.float32)
            if self.mesh is not None:
                surf_z = surf_z - float(np.median(self.mesh.z))  # z=0 is set at the probe/home point
        f = self.mesh_factor(self.z) if applied else np.zeros(self.S, dtype=np.float32)
        # where the material really ends up: object sits on the true bed under compensated layers
        self.bed_under = surf_z
        self.mesh_dz = (surf_z * f).astype(np.float32)
        L0 = self.layer_idx(0) if self.tp.n_layers else np.array([], dtype=int)
        if len(L0):
            h0 = self.h[L0]
            gap = h0 + self.opts.z_offset_error - surf_z[L0] * (1.0 - f[L0])
            ratio = gap / np.maximum(h0, 1e-3)
            self.squish[L0] = ratio
            a = self.adh[L0]
            a -= np.clip(ratio - 1.25, 0, 2) * 0.9      # nozzle too high = weak first layer
            a += np.clip(0.9 - ratio, 0, 0.3) * 0.2     # extra squish = slightly better grip
            self.adh[L0] = np.clip(a, 0.02, 0.99)
            bad_hi = ratio > 1.5
            bad_lo = ratio < 0.35
            if bad_hi.any():
                k = L0[bad_hi][np.argmax(ratio[bad_hi])]
                self.issue(2, 0, "First layer too far from the bed in %.0f%% of it (up to %.2f mm gap "
                           "vs %.2f nominal). Expect poor adhesion / lifting there."
                           % (100 * bad_hi.mean(), gap[bad_hi].max(), float(h0.mean())), k)
            if bad_lo.any():
                k = L0[bad_lo][np.argmin(ratio[bad_lo])]
                self.issue(2 if (gap[bad_lo] <= 0).any() else 1, 0,
                           "Nozzle very close to the bed in %.0f%% of the first layer (min gap %.2f mm)%s."
                           % (100 * bad_lo.mean(), gap[bad_lo].min(),
                              " - it will scrape the bed" if (gap[bad_lo] <= 0).any() else ""), k)
        if self.mesh is not None:
            st = self.mesh.stats()
            msg = "Bed mesh '%s' %s: range %.3f mm (min %.3f, max %.3f). " % (
                self.mesh.name, st["points"], st["range"], st["min"], st["max"])
            if applied:
                msg += "Mesh compensation is ON; it fades out between %.1f and %.1f mm." % (
                    self.profile["mesh_fade_start"], self.profile["mesh_fade_end"])
                self.issue(0, 0, msg)
            else:
                msg += ("Mesh compensation looks OFF (no BED_MESH command in the start G-code and no "
                        "active profile reported). Switch 'Bed mesh' to 'applied' if your printer.cfg "
                        "loads it automatically.")
                self.issue(1 if st["range"] > 0.15 else 0, 0, msg)
        elif not self.tp.meta.get("mesh_cmd"):
            self.issue(0, 0, "No bed mesh loaded. Connect to the printer (Printer tab) or load printer.cfg "
                             "to simulate the real bed surface.")

    # ---------- support / overhang / bridges / sag ----------
    def _support_and_sag(self):
        tp = self.tp
        if self.S == 0 or tp.n_layers == 0:
            return
        name, mat = self.mat_name, self.mat
        x0, x1, y0, y1 = self.bbox[0] - 3, self.bbox[1] + 3, self.bbox[2] - 3, self.bbox[3] + 3
        area = (x1 - x0) * (y1 - y0)
        g = max(0.2, math.sqrt(area / 1.2e6))
        self.grid_res = g
        GX = int(math.ceil((x1 - x0) / g)) + 1
        GY = int(math.ceil((y1 - y0) / g)) + 1
        K = int(math.ceil(2.4 / g))          # overhang distances measured up to 2.4 mm
        cx = np.clip(((self.x - x0) / g).astype(np.int32), 0, GX - 1)
        cy = np.clip(((self.y - y0) / g).astype(np.int32), 0, GY - 1)
        # extra points to rasterize lines without gaps
        fan_ov = self.opts.fan_override
        fan = tp.fan[self.mv] if fan_ov is None else np.full(self.S, fan_ov / 100.0, np.float32)
        temp = tp.temp[self.mv]
        speed = tp.speed[self.mv]
        lt = tp.layer_time[np.clip(self.layer, 0, tp.n_layers - 1)]
        heat = 1.0 + 0.05 * np.clip(10.0 - lt, 0, 10)
        mult = (1.0 + 1.5 * (1.0 - fan)) * (1.0 + (temp - mat["t_ref"]) / 40.0) * heat * mat["sag"]
        mult = np.clip(mult, 0.3, 6.0).astype(np.float32)
        self.mult = mult
        prev_occ = None
        prev_droop = None
        nL = tp.n_layers
        worst_bridge = {}
        worst_cant = {}
        floating_layers = []

        def dilate(m):
            o = m.copy()
            o[1:, :] |= m[:-1, :]; o[:-1, :] |= m[1:, :]
            o[:, 1:] |= m[:, :-1]; o[:, :-1] |= m[:, 1:]
            return o

        def dilate8(m):
            o = dilate(m)
            o[1:, 1:] |= m[:-1, :-1]; o[:-1, :-1] |= m[1:, 1:]
            o[1:, :-1] |= m[:-1, 1:]; o[:-1, 1:] |= m[1:, :-1]
            return o

        for L in range(nL):
            if L % 10 == 0:
                self.progress("Simulating physics (layer %d/%d)" % (L + 1, nL), L / max(1, nL))
            idx = self.layer_idx(L)
            if len(idx) == 0:
                prev_occ = None
                continue
            idx = np.sort(idx)
            lx, ly = cx[idx], cy[idx]
            # bounding window of this + previous layer
            wx0, wx1 = int(lx.min()) - K - 2, int(lx.max()) + K + 3
            wy0, wy1 = int(ly.min()) - K - 2, int(ly.max()) + K + 3
            wx0, wy0 = max(0, wx0), max(0, wy0)
            wx1, wy1 = min(GX, wx1), min(GY, wy1)
            w = self.w[idx]
            if L == 0 or prev_occ is None:
                dist = np.zeros(len(idx), dtype=np.float32)
                inherit = np.zeros(len(idx), dtype=np.float32)
            else:
                occ, ox0, oy0, pd = prev_occ
                sub = np.zeros((wy1 - wy0, wx1 - wx0), dtype=bool)
                dsub = np.zeros_like(sub, dtype=np.float32)
                # paste previous occupancy into this window
                ax0, ay0 = max(wx0, ox0), max(wy0, oy0)
                ax1, ay1 = min(wx1, ox0 + occ.shape[1]), min(wy1, oy0 + occ.shape[0])
                if ax1 > ax0 and ay1 > ay0:
                    sub[ay0 - wy0:ay1 - wy0, ax0 - wx0:ax1 - wx0] = occ[ay0 - oy0:ay1 - oy0, ax0 - ox0:ax1 - ox0]
                    dsub[ay0 - wy0:ay1 - wy0, ax0 - wx0:ax1 - wx0] = pd[ay0 - oy0:ay1 - oy0, ax0 - ox0:ax1 - ox0]
                dmap = np.full(sub.shape, K + 1, dtype=np.int16)
                dmap[sub] = 0
                cur = sub
                for k in range(1, K + 1):
                    cur = dilate8(cur) if k % 2 else dilate(cur)
                    newly = cur & (dmap > K)
                    dmap[newly] = k
                    if cur.all():
                        break
                # one cell of slack for rasterization rounding
                dist = np.maximum(dmap[ly - wy0, lx - wx0].astype(np.float32) - 1.0, 0.0) * g
                dist[dmap[ly - wy0, lx - wx0] > K] = 99.0
                inherit = dsub[ly - wy0, lx - wx0]
            # classify
            frac = np.clip(dist / np.maximum(w, 0.1), 0, 1.0)  # 0 = on top, 0.5 = half over, 1 = off
            floating = dist >= w * 1.0
            droop = np.zeros(len(idx), dtype=np.float32)
            cls = np.zeros(len(idx), dtype=np.int8)
            m = mult[idx]
            part = (~floating) & (frac > 0.5)
            cls[part] = 1
            droop[part] = (self.h[idx][part] * 0.9 * ((frac[part] - 0.5) * 2) ** 2) * m[part]
            if floating.any():
                pth = self.path[idx]
                s = self.s[idx]
                fl = floating
                start = fl & ~np.r_[False, fl[:-1] & (pth[1:] == pth[:-1])]
                run_id = np.cumsum(start) - 1
                rid = np.where(fl, run_id, -1)
                nrun = int(start.sum())
                first = np.nonzero(start)[0]
                endm = fl & ~np.r_[fl[1:] & (pth[1:] == pth[:-1]), False]
                last = np.nonzero(endm)[0]
                anc_b = (first > 0)
                anc_b[anc_b] = (pth[first[anc_b] - 1] == pth[first[anc_b]])
                anc_a = (last < len(idx) - 1)
                anc_a[anc_a] = (pth[np.minimum(last[anc_a] + 1, len(idx) - 1)] == pth[last[anc_a]])
                s_a = np.where(anc_b, s[np.maximum(first - 1, 0)], s[first])
                s_b = np.where(anc_a, s[np.minimum(last + 1, len(idx) - 1)], s[last])
                # closed loops (perimeters): a run touching the seam is anchored on the other side
                p_first = np.r_[True, pth[1:] != pth[:-1]]
                p_last = np.r_[pth[1:] != pth[:-1], True]
                pf_idx = np.maximum.accumulate(np.where(p_first, np.arange(len(idx)), 0))
                pl_idx = np.minimum.accumulate(np.where(p_last, np.arange(len(idx)), len(idx))[::-1])[::-1]
                xs_, ys_ = self.x[idx], self.y[idx]
                gap = np.hypot(xs_[pl_idx] - xs_[pf_idx], ys_[pl_idx] - ys_[pf_idx])
                closed = (gap < 1.5 * self.step + 0.5) & (pl_idx - pf_idx > 4)
                wa = (~anc_a) & p_last[last] & closed[last] & ~fl[pf_idx[last]]
                s_b = np.where(wa, s[last] + gap[last], s_b)
                anc_a = anc_a | wa
                wb = (~anc_b) & p_first[first] & closed[first] & ~fl[pl_idx[first]]
                s_a = np.where(wb, -gap[first], s_a)
                anc_b = anc_b | wb
                fi = np.nonzero(fl)[0]
                r = rid[fi]
                Lspan = np.maximum(s_b[r] - s_a[r], self.step)
                sm = s[fi]
                both = anc_b[r] & anc_a[r]
                onlyb = anc_b[r] & ~anc_a[r]
                onlya = ~anc_b[r] & anc_a[r]
                none = ~anc_b[r] & ~anc_a[r]
                mm = m[fi]
                d_f = np.zeros(len(fi), dtype=np.float32)
                c_f = np.zeros(len(fi), dtype=np.int8)
                # bridge: parabolic sag, mid-span sag ~ 0.004 * L^1.5
                tt = np.clip((sm - s_a[r]) / Lspan, 0, 1)
                spd = np.clip((speed[idx][fi] / 30.0) ** 0.3, 0.7, 2.0)
                smid = 0.004 * Lspan ** 1.5 * mm * spd
                d_f[both] = (smid * 4 * tt * (1 - tt))[both]
                c_f[both] = 3
                # cantilever from the anchored end
                dist_b = np.maximum(sm - s_a[r], 0)
                dist_a = np.maximum(s_b[r] - sm, 0)
                d_f[onlyb] = (0.03 * dist_b ** 1.5 * mm)[onlyb]
                d_f[onlya] = (0.03 * dist_a ** 1.5 * mm)[onlya]
                c_f[onlyb | onlya] = 4
                d_f[none] = 3.0 * mm[none]
                c_f[none] = 5
                # lateral anchoring: a floating line right next to a supported line of this layer
                sup_mask = np.zeros((wy1 - wy0, wx1 - wx0), dtype=bool)
                sup = ~floating
                sup_mask[ly[sup] - wy0, lx[sup] - wx0] = True
                reach = max(1, int(round(float(np.median(w)) * 1.3 / g)))
                cur = sup_mask
                lat_ok = np.zeros(len(fi), dtype=bool)
                for k in range(reach):
                    cur = dilate8(cur)
                lat_ok = cur[ly[fi] - wy0, lx[fi] - wx0]
                lat_d = (self.h[idx][fi] * 1.4 + 0.02 * np.clip(dist[fi] - w[fi], 0, 2.4) ** 1.5) * mm
                use_lat = lat_ok & (c_f != 3) & (lat_d < d_f)
                use_lat |= lat_ok & (c_f == 3) & (Lspan < 3.0)
                d_f[use_lat] = lat_d[use_lat]
                c_f[use_lat] = 2
                droop[fi] = np.minimum(d_f, 8.0)
                cls[fi] = c_f
                # issues
                bmask = c_f == 3
                if bmask.any():
                    j = np.argmax(d_f * bmask)
                    worst_bridge[L] = (float(d_f[j]), float(Lspan[j]), idx[fi[j]])
                cmask = (c_f == 4)
                if cmask.any():
                    j = np.argmax(d_f * cmask)
                    worst_cant[L] = (float(d_f[j]), float(max(dist_a[j], dist_b[j])), idx[fi[j]])
                nfree = int((c_f == 5).sum())
                if nfree * self.step > 2.0:
                    floating_layers.append((L, nfree * self.step, idx[fi[np.argmax(c_f == 5)]]))
            total = droop + 0.55 * inherit
            total = np.minimum(total, 8.0)
            self.droop[idx] = total
            self.cls[idx] = cls
            self.ovh[idx] = frac
            # occupancy of this layer for the next one (rasterize densely)
            occ = np.zeros((wy1 - wy0, wx1 - wx0), dtype=bool)
            dmx = np.zeros(occ.shape, dtype=np.float32)
            px, py = self.x[idx], self.y[idx]
            pth = self.path[idx]
            same = np.r_[pth[1:] == pth[:-1], False]
            reps = int(max(1, math.ceil(self.step / g * 1.2)))
            for k in range(reps):
                t = k / reps
                qx = px + t * (np.r_[px[1:], px[-1:]] - px) * same
                qy = py + t * (np.r_[py[1:], py[-1:]] - py) * same
                ix = np.clip(((qx - x0) / g).astype(np.int32) - wx0, 0, occ.shape[1] - 1)
                iy = np.clip(((qy - y0) / g).astype(np.int32) - wy0, 0, occ.shape[0] - 1)
                occ[iy, ix] = True
                np.maximum.at(dmx, (iy, ix), total)
            # spread droop a little so the layer above finds it
            for _ in range(2):
                d2 = dmx.copy()
                d2[1:, :] = np.maximum(d2[1:, :], dmx[:-1, :]); d2[:-1, :] = np.maximum(d2[:-1, :], dmx[1:, :])
                d2[:, 1:] = np.maximum(d2[:, 1:], dmx[:, :-1]); d2[:, :-1] = np.maximum(d2[:, :-1], dmx[:, 1:])
                dmx = d2
            prev_occ = (occ, wx0, wy0, dmx)

        # summarize issues
        for L, (d, span, k) in sorted(worst_bridge.items(), key=lambda t: -t[1][0])[:12]:
            if d < 0.15:
                continue
            sev = 2 if d > 1.0 else 1 if d > 0.35 else 0
            self.issue(sev, L, "Bridge of %.1f mm sags about %.2f mm in the middle." % (span, d), k)
        for L, (d, dist, k) in sorted(worst_cant.items(), key=lambda t: -t[1][0])[:12]:
            if d < 0.2:
                continue
            sev = 2 if d > 1.2 else 1
            self.issue(sev, L, "Unsupported line sticks out %.1f mm with nothing under it; droops ~%.2f mm."
                       % (dist, d), k)
        for L, length, k in sorted(floating_layers, key=lambda t: -t[1])[:8]:
            self.issue(2, L, "%.0f mm of extrusion printed in mid-air with no anchor (likely spaghetti / "
                             "needs supports)." % length, k)
        part = self.cls == 1
        if part.any():
            steep = self.ovh > 0.85
            if steep.mean() > 0.002:
                Ls = np.bincount(self.layer[steep], minlength=tp.n_layers)
                L = int(np.argmax(Ls))
                self.issue(1 if self.droop[steep].max() > 0.2 else 0, L,
                           "Steep overhangs (>~65°) on %d layers; worst at layer %d (curling edges likely)."
                           % (int((Ls > 0).sum()), L + 1), int(self.layer_idx(L)[0]))
        hot = np.nonzero(tp.layer_time < max(4.0, self.profile["min_layer_time"]))[0]
        hot = hot[hot > 0]
        if len(hot):
            self.issue(1, int(hot[0]), "%d layers print in under %.0f s (heat builds up, edges soften). "
                       "Fastest: layer %d at %.1f s." % (len(hot), max(4.0, self.profile["min_layer_time"]),
                                                         int(hot[np.argmin(tp.layer_time[hot])]) + 1,
                                                         float(tp.layer_time[hot].min())))

    # ---------- warping ----------
    def _warp_static(self):
        if self.S == 0:
            self.warp_r2 = np.zeros(0, np.float32)
            return
        name = getattr(self, "mat_name", "PLA")
        mat = getattr(self, "mat", MATERIALS["PLA"])
        L0 = self.layer_idx(0)
        if len(L0) == 0:
            L0 = np.arange(min(self.S, 1000))
        cxm, cym = float(self.x[L0].mean()), float(self.y[L0].mean())
        r = np.hypot(self.x - cxm, self.y - cym)
        env = self.opts.ambient + (18.0 if self.opts.enclosure else 0.0)
        dT = min(1.6, max(0.0, mat["tg"] - env) / 35.0)
        # adhesion at each XY (from the first-layer squish) -> grid lookup
        g = 2.0
        x0, y0 = self.bbox[0] - 1, self.bbox[2] - 1
        GX = int((self.bbox[1] - x0) / g) + 3
        GY = int((self.bbox[3] - y0) / g) + 3
        A = np.full((GY, GX), self.base_adhesion, dtype=np.float32)
        ix0 = np.clip(((self.x[L0] - x0) / g).astype(int), 0, GX - 1)
        iy0 = np.clip(((self.y[L0] - y0) / g).astype(int), 0, GY - 1)
        np.minimum.at(A, (iy0, ix0), self.adh[L0])
        ix = np.clip(((self.x - x0) / g).astype(int), 0, GX - 1)
        iy = np.clip(((self.y - y0) / g).astype(int), 0, GY - 1)
        a_local = A[iy, ix]
        self.warp_coef = (mat["warp"] * dT * 1.5 * (r / 100.0) ** 2 * (1.0 - a_local)).astype(np.float32)
        H = self.bbox[5]
        lift = self.warp_lift_at(H)
        mx = float(lift.max()) if len(lift) else 0.0
        if mx > 0.05:
            k = int(np.argmax(lift))
            sev = 2 if mx > 0.6 else 1 if mx > 0.2 else 0
            self.issue(sev, 0, "Warping: corners may lift about %.2f mm by the end of the print "
                               "(%s, %s, %s, bed %.0f°C%s)." % (
                           mx, name, self.opts.surface, "enclosed" if self.opts.enclosure else
                           "open air %.0f°C" % self.opts.ambient, self.profile["bed_temp"],
                           ", brim %.0f mm" % self.profile["brim_width"] if self.profile["brim_width"] else
                           ", no brim"), k)
        self.warp_max = mx

    def warp_lift_at(self, H):
        """Corner lift for every sample once the print has reached height H."""
        if self.S == 0:
            return np.zeros(0, np.float32)
        g = 1.0 - math.exp(-max(H, 0.0) / 8.0)
        decay = np.exp(-self.z / max(2.0, 0.25 * max(H, 0.1)))
        return (self.warp_coef * g * decay).astype(np.float32)

    # ---------- flow ----------
    def _flow_check(self):
        tp = self.tp
        mf = self.profile["max_flow"]
        ex = tp.extrude & (tp.layer >= 0)
        if not ex.any():
            return
        over = ex & (tp.flow > mf * 1.02)
        self.max_flow_seen = float(tp.flow[ex].max())
        if over.any():
            frac = float(tp.length[over].sum() / max(1e-6, tp.length[ex].sum()))
            k = int(np.nonzero(over)[0][np.argmax(tp.flow[over])])
            si = int(np.searchsorted(self.mv, k)) if len(self.mv) else 0
            self.issue(2 if frac > 0.05 else 1, int(tp.layer[k]),
                       "Flow peaks at %.1f mm³/s, above the %.1f mm³/s hotend limit on %.1f%% of the "
                       "extrusion (under-extrusion / weak layers)." % (self.max_flow_seen, mf, frac * 100),
                       min(si, self.S - 1))

    def _config_checks(self):
        name, mat = self.profile.material()
        T = self.profile["nozzle_temp"]
        if abs(T - mat["t_ref"]) > 25:
            self.issue(1, 0, "Nozzle %.0f°C is unusual for %s (typical ~%d°C)." % (T, name, mat["t_ref"]))
        bed = self.profile["bed_temp"]
        if bed < mat["bed"] - 10:
            self.issue(1, 0, "Bed %.0f°C is cool for %s (typical ~%d°C): adhesion suffers." % (bed, name, mat["bed"]))
        macros = self.tp.meta.get("macros", set())
        if macros:
            self.issue(0, 0, "Printer macros used (not simulated): " + ", ".join(sorted(macros)[:8]))

    def issue(self, sev, layer, text, sample=None):
        pos = None
        if sample is not None and 0 <= int(sample) < self.S:
            s = int(sample)
            pos = (float(self.x[s]), float(self.y[s]), float(self.z[s]))
        self.issues.append(dict(sev=sev, layer=int(layer), text=text, pos=pos))

    def summary(self):
        tp = self.tp
        name, mat = self.profile.material()
        fil_mm = float(tp.e[tp.e > 0].sum())
        grams = fil_mm * tp.fil_area / 1000.0 * self.profile.get("filament_density", mat["rho"])
        return dict(time=tp.total_time, filament_m=fil_mm / 1000.0, grams=grams,
                    layers=tp.n_layers, height=float(self.bbox[5]),
                    max_flow=getattr(self, "max_flow_seen", 0.0),
                    max_droop=float(self.droop.max()) if self.S else 0.0,
                    warp=getattr(self, "warp_max", 0.0), samples=self.S)


def fmt_time(s):
    s = int(round(s))
    h, m = divmod(s, 3600)
    m, sec = divmod(m, 60)
    return "%dh %02dm" % (h, m) if h else "%dm %02ds" % (m, sec)


# ========================================================================================
# 7. Software 3D renderer (numpy point splatting + z-buffer + deferred shading)
# ========================================================================================
def make_lut():
    stops = [(0.0, (40, 60, 200)), (0.25, (30, 170, 230)), (0.5, (60, 200, 90)),
             (0.75, (250, 210, 40)), (1.0, (230, 40, 30))]
    lut = np.zeros((256, 3), dtype=np.float32)
    for i in range(256):
        t = i / 255.0
        for (t0, c0), (t1, c1) in zip(stops[:-1], stops[1:]):
            if t <= t1:
                u = (t - t0) / (t1 - t0)
                lut[i] = [c0[j] + (c1[j] - c0[j]) * u for j in range(3)]
                break
    return lut


LUT = make_lut()


def make_risk_lut():
    stops = [(0.0, (165, 170, 180)), (0.15, (150, 200, 235)), (0.4, (250, 220, 60)),
             (0.7, (250, 130, 30)), (1.0, (225, 30, 40))]
    lut = np.zeros((256, 3), dtype=np.float32)
    for i in range(256):
        t = i / 255.0
        for (t0, c0), (t1, c1) in zip(stops[:-1], stops[1:]):
            if t <= t1:
                u = (t - t0) / (t1 - t0)
                lut[i] = [c0[j] + (c1[j] - c0[j]) * u for j in range(3)]
                break
    return lut


RISK_LUT = make_risk_lut()

COLOR_MODES = ["Feature type", "Sag / droop (mm)", "Support class", "Warp lift (mm)",
               "Total deformation (mm)", "Speed (mm/s)", "Volumetric flow (mm³/s)",
               "Layer time (s)", "Fan (%)", "First-layer squish", "Print order (time)"]


class Camera:
    def __init__(self):
        self.yaw = math.radians(-35)
        self.pitch = math.radians(28)
        self.dist = 400.0
        self.target = np.array([210.0, 210.0, 20.0])
        self.fov = math.radians(35)

    def basis(self):
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        fwd = np.array([cp * sy, cp * cy, -sp])          # from eye towards target
        eye = self.target - fwd * self.dist
        right = np.cross(fwd, [0, 0, 1.0])
        nr = np.linalg.norm(right)
        right = right / nr if nr > 1e-6 else np.array([1.0, 0, 0])
        up = np.cross(right, fwd)
        return eye, right, up, fwd


class Renderer:
    def __init__(self):
        self.cam = Camera()
        self.bg_top = np.array([34, 38, 46], np.float32)
        self.bg_bot = np.array([14, 16, 20], np.float32)
        self.font = None
        try:
            self.font = ImageFont.truetype("segoeui.ttf", 13)
        except Exception:
            try:
                self.font = ImageFont.truetype("DejaVuSans.ttf", 13)
            except Exception:
                self.font = ImageFont.load_default()

    def project(self, P, W, H):
        eye, right, up, fwd = self.cam.basis()
        d = P - eye.astype(np.float32)
        xc = d @ right.astype(np.float32)
        yc = d @ up.astype(np.float32)
        zc = d @ fwd.astype(np.float32)
        f = (H / 2.0) / math.tan(self.cam.fov / 2.0)
        with np.errstate(divide="ignore", invalid="ignore"):
            sx = W / 2.0 + f * xc / zc
            sy = H / 2.0 - f * yc / zc
        return sx, sy, zc, f

    def render(self, sim, state, W, H, fast=False):
        """state: dict(layer, progress, mode, exag, mesh_exag, show_bed, show_nozzle, show_travel)"""
        W, H = int(W), int(H)
        yy = np.linspace(0, 1, H, dtype=np.float32)[:, None, None]
        img = (self.bg_top * (1 - yy) + self.bg_bot * yy) * np.ones((1, W, 1), np.float32)
        pil = Image.fromarray(img.astype(np.uint8))
        draw = ImageDraw.Draw(pil)
        prof = sim.profile
        mex = state.get("mesh_exag", 1.0)
        self._draw_bed(draw, sim, prof, W, H, mex, state.get("show_bed", True))
        img = np.asarray(pil).astype(np.float32)
        if sim.S == 0:
            return Image.fromarray(img.astype(np.uint8))
        # ---- choose visible samples ----
        L = int(state.get("layer", sim.tp.n_layers - 1))
        prog = float(state.get("progress", 1.0))
        lim = sim.layer_start[min(L, sim.tp.n_layers)]
        sel_below = sim.layer_order[:lim]
        cur = sim.layer_idx(L) if 0 <= L < sim.tp.n_layers else np.array([], dtype=np.int64)
        if len(cur) and prog < 1.0:
            tt = sim.time[cur]
            tcut = tt.min() + (tt.max() - tt.min()) * prog
            cur = cur[tt <= tcut]
        sel = np.concatenate([sel_below, cur]) if len(cur) else sel_below
        if len(sel) == 0:
            return Image.fromarray(img.astype(np.uint8))
        budget = 350_000 if fast else 2_500_000
        if len(sel) > budget:
            # keep the current layer complete, thin the rest
            keep = len(cur)
            stride = int(math.ceil((len(sel) - keep) / max(1, budget - keep)))
            sel = np.concatenate([sel_below[::stride], cur]) if keep else sel[::stride]
        # ---- deformed positions ----
        H_now = float(sim.tp.layer_z[min(max(L, 0), sim.tp.n_layers - 1)])
        exag = state.get("exag", 1.0)
        dz = -sim.droop[sel] * exag
        warp = sim.warp_lift_at(H_now)[sel] * exag
        dz = dz + warp
        dz = dz + sim.mesh_dz[sel] * mex
        P = np.stack([sim.x[sel], sim.y[sel], sim.z[sel] + dz], axis=1).astype(np.float32)
        sx, sy, zc, f = self.project(P, W, H)
        # densify when zoomed in (fill gaps between samples along each path)
        ppm = f / max(1.0, float(np.median(zc)))       # pixels per mm near the model
        spacing_px = sim.step * ppm
        k_dens = 1 if fast else int(min(6, max(1, math.ceil(spacing_px / 1.2))))
        colors = self._colors(sim, sel, state, H_now)
        if k_dens > 1:
            nxt = np.r_[sel[1:], sel[-1:]]
            same = np.r_[(sim.path[sel[1:]] == sim.path[sel[:-1]]) & (sel[1:] == sel[:-1] + 1), False]
            Pn = np.r_[P[1:], P[-1:]]
            reps = [P]
            for k in range(1, k_dens):
                t = k / k_dens
                Q = P + (Pn - P) * (t * same)[:, None]
                reps.append(Q)
            P = np.concatenate(reps)
            colors = np.tile(colors, (k_dens, 1))
            layer_par = np.tile(sim.layer[sel] & 1, k_dens)
            sx, sy, zc, f = self.project(P, W, H)
        else:
            layer_par = sim.layer[sel] & 1
        ix = np.round(sx).astype(np.int64)
        iy = np.round(sy).astype(np.int64)
        ok = (zc > 1.0) & (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
        ix, iy, zc, colors, layer_par = ix[ok], iy[ok], zc[ok], colors[ok], layer_par[ok]
        if len(ix) == 0:
            return Image.fromarray(img.astype(np.uint8))
        pix = iy * W + ix
        zbuf = np.full(W * H, np.inf, dtype=np.float32)
        np.minimum.at(zbuf, pix, zc.astype(np.float32))
        win = zc.astype(np.float32) <= zbuf[pix]
        cbuf = np.zeros((W * H, 3), dtype=np.float32)
        pbuf = np.zeros(W * H, dtype=np.float32)
        cbuf[pix[win]] = colors[win]
        pbuf[pix[win]] = layer_par[win]
        zimg = zbuf.reshape(H, W)
        cimg = cbuf.reshape(H, W, 3)
        pimg = pbuf.reshape(H, W)
        # ---- hole filling (depth-aware dilation), radius from bead width ----
        wpx = float(np.median(sim.w)) * ppm
        passes = 1 if wpx < 2.5 else 2 if wpx < 5 else 3
        tol = 1.5 * max(sim.step, float(np.median(sim.w)))
        for _ in range(passes):
            zimg, cimg, pimg = self._fill(zimg, cimg, pimg, tol)
        # ---- deferred shading from the depth buffer ----
        mask = np.isfinite(zimg)
        zf = np.where(mask, zimg, 0)
        pw = np.where(mask, zimg / f, 1.0)               # world size of one pixel
        gx = np.zeros_like(zf); gy = np.zeros_like(zf)
        gx[:, 1:-1] = (zf[:, 2:] - zf[:, :-2]) * 0.5
        gy[1:-1, :] = (zf[2:, :] - zf[:-2, :]) * 0.5
        m2 = mask.copy()
        m2[:, 1:-1] &= mask[:, 2:] & mask[:, :-2]
        m2[1:-1, :] &= mask[2:, :] & mask[:-2, :]
        lim_g = 4.0 * pw
        edge = (np.abs(gx) > lim_g) | (np.abs(gy) > lim_g) | ~m2
        gx = np.clip(gx, -lim_g, lim_g) / pw
        gy = np.clip(gy, -lim_g, lim_g) / pw
        nx_, ny_, nz_ = gx, -gy, -np.ones_like(gx)
        inv = 1.0 / np.sqrt(nx_ ** 2 + ny_ ** 2 + nz_ ** 2)
        nx_, ny_, nz_ = nx_ * inv, ny_ * inv, nz_ * inv
        light = np.array([-0.45, 0.55, -0.70])
        light /= np.linalg.norm(light)
        lam = np.clip(nx_ * light[0] + ny_ * light[1] + nz_ * light[2], 0, 1)
        shade = 0.22 + 0.88 * lam
        spec = np.clip(-nz_, 0, 1) ** 24 * 0.25
        shade = np.where(edge, shade * 0.78, shade)
        shade *= np.where(pimg > 0.5, 0.93, 1.0)        # layer lines
        out = cimg * shade[..., None] + spec[..., None] * 255
        img = np.where(mask[..., None], out, img)
        img = np.clip(img, 0, 255).astype(np.uint8)
        pil = Image.fromarray(img)
        if state.get("show_nozzle", True) and len(cur):
            j = cur[-1]
            pz = sim.z[j] + float(dz[-1]) if len(dz) else sim.z[j]
            q = np.array([[sim.x[j], sim.y[j], pz], [sim.x[j], sim.y[j], pz + 14],
                          [sim.x[j] - 5, sim.y[j], pz + 6], [sim.x[j] + 5, sim.y[j], pz + 6]], np.float32)
            qx, qy, qz, _ = self.project(q, W, H)
            if (qz > 1).all():
                d = ImageDraw.Draw(pil)
                d.polygon([(qx[0], qy[0]), (qx[2], qy[2]), (qx[1], qy[1]), (qx[3], qy[3])],
                          fill=(200, 205, 215), outline=(60, 60, 70))
        if state.get("show_travel", False):
            self._draw_travel(pil, sim, L, W, H)
        return pil

    @staticmethod
    def _fill(z, c, p, tol):
        best = z.copy(); bc = c.copy(); bp = p.copy()
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (-1, -1), (1, -1), (-1, 1)):
            zs = np.full_like(z, np.inf)
            cs = np.zeros_like(c)
            ps = np.zeros_like(p)
            ys = slice(max(dy, 0), z.shape[0] + min(dy, 0))
            yd = slice(max(-dy, 0), z.shape[0] + min(-dy, 0))
            xs = slice(max(dx, 0), z.shape[1] + min(dx, 0))
            xd = slice(max(-dx, 0), z.shape[1] + min(-dx, 0))
            zs[yd, xd] = z[ys, xs]
            cs[yd, xd] = c[ys, xs]
            ps[yd, xd] = p[ys, xs]
            take = zs < best - tol
            take |= ~np.isfinite(best) & np.isfinite(zs)
            best = np.where(take, zs, best)
            bc = np.where(take[..., None], cs, bc)
            bp = np.where(take, ps, bp)
        # only fill single pixels: a hole pixel adopts the nearest neighbour
        return best, bc, bp

    def _colors(self, sim, sel, state, H_now):
        mode = state.get("mode", COLOR_MODES[0])
        tp = sim.tp
        mv = sim.mv[sel]

        def ramp(v, lo, hi, lut=LUT):
            t = np.clip((v - lo) / max(1e-9, hi - lo), 0, 1)
            return lut[(t * 255).astype(np.int32)]

        if mode.startswith("Feature"):
            return FEATURE_COLORS[np.clip(sim.feat[sel], 0, len(FEATURE_COLORS) - 1)]
        if mode.startswith("Sag"):
            return ramp(sim.droop[sel], 0, max(0.5, state.get("range_hi", 0) or 1.0), RISK_LUT)
        if mode.startswith("Support"):
            pal = np.array([(150, 155, 165), (250, 210, 60), (90, 180, 250), (250, 130, 40),
                            (230, 60, 60), (200, 40, 220)], np.float32)
            return pal[sim.cls[sel]]
        if mode.startswith("Warp"):
            return ramp(sim.warp_lift_at(H_now)[sel], 0, max(0.2, sim.warp_max), RISK_LUT)
        if mode.startswith("Total"):
            v = sim.droop[sel] + sim.warp_lift_at(H_now)[sel] + np.abs(sim.mesh_dz[sel])
            return ramp(v, 0, 1.0, RISK_LUT)
        if mode.startswith("Speed"):
            return ramp(tp.speed[mv], 0, max(50.0, float(np.percentile(tp.speed[sim.mv], 99))))
        if mode.startswith("Volumetric"):
            return ramp(tp.flow[mv], 0, sim.profile["max_flow"])
        if mode.startswith("Layer time"):
            return ramp(-tp.layer_time[np.clip(sim.layer[sel], 0, tp.n_layers - 1)], -30, -2)
        if mode.startswith("Fan"):
            return ramp(tp.fan[mv], 0, 1)
        if mode.startswith("First"):
            v = sim.squish[sel]
            c = ramp(v, 0.3, 1.7)
            c[sim.layer[sel] > 0] = (120, 120, 125)
            return c
        if mode.startswith("Print order"):
            return ramp(sim.time[sel], 0, max(1.0, tp.total_time))
        return FEATURE_COLORS[0][None].repeat(len(sel), 0)

    def _draw_bed(self, draw, sim, prof, W, H, mex, show_mesh):
        bx, by = prof["bed_x"], prof["bed_y"]
        mesh = sim.mesh
        n = 28
        xs = np.linspace(0, bx, n + 1)
        ys = np.linspace(0, by, n + 1)
        GXp, GYp = np.meshgrid(xs, ys)
        if mesh is not None:
            Z = mesh.sample(GXp.ravel(), GYp.ravel()).reshape(GXp.shape) - float(np.median(mesh.z))
        else:
            Z = np.zeros_like(GXp)
        P = np.stack([GXp.ravel(), GYp.ravel(), (Z * mex).ravel() - 0.05], 1).astype(np.float32)
        sx, sy, zc, _ = self.project(P, W, H)
        sx = sx.reshape(GXp.shape); sy = sy.reshape(GXp.shape); zc = zc.reshape(GXp.shape)
        if mesh is not None and show_mesh:
            lo, hi = float(Z.min()), float(Z.max())
            span = max(0.05, max(abs(lo), abs(hi)))
        quads = []
        for j in range(n):
            for i in range(n):
                zq = zc[j:j + 2, i:i + 2]
                if (zq <= 1).any():
                    continue
                if mesh is not None and show_mesh:
                    v = (Z[j:j + 2, i:i + 2].mean() / span) * 0.5 + 0.5
                    col = LUT[int(np.clip(v, 0, 1) * 255)] * 0.55 + 25
                else:
                    col = np.array((52, 56, 64)) if (i // 2 + j // 2) % 2 else np.array((58, 62, 70))
                quads.append((zq.mean(), [(sx[j, i], sy[j, i]), (sx[j, i + 1], sy[j, i + 1]),
                                          (sx[j + 1, i + 1], sy[j + 1, i + 1]), (sx[j + 1, i], sy[j + 1, i])],
                              tuple(int(c) for c in col)))
        quads.sort(key=lambda q: -q[0])
        for _, poly, col in quads:
            draw.polygon(poly, fill=col)
        # grid lines every 50 mm and build volume outline
        step = 50.0
        for gx in np.arange(0, bx + 0.1, step):
            self._line3(draw, (gx, 0, 0), (gx, by, 0), W, H, (80, 86, 98))
        for gy in np.arange(0, by + 0.1, step):
            self._line3(draw, (0, gy, 0), (bx, gy, 0), W, H, (80, 86, 98))
        mz = prof["max_z"]
        c = (70, 76, 90)
        for a, b in (((0, 0, mz), (bx, 0, mz)), ((bx, 0, mz), (bx, by, mz)), ((bx, by, mz), (0, by, mz)),
                     ((0, by, mz), (0, 0, mz)), ((0, 0, 0), (0, 0, mz)), ((bx, 0, 0), (bx, 0, mz)),
                     ((bx, by, 0), (bx, by, mz)), ((0, by, 0), (0, by, mz))):
            self._line3(draw, a, b, W, H, c)
        # front marker
        self._line3(draw, (bx / 2 - 20, -6, 0), (bx / 2 + 20, -6, 0), W, H, (230, 120, 40), 3)

    def _line3(self, draw, a, b, W, H, col, width=1):
        P = np.array([a, b], np.float32)
        t = np.linspace(0, 1, 12)[:, None]
        P = P[0] + (P[1] - P[0]) * t
        sx, sy, zc, _ = self.project(P.astype(np.float32), W, H)
        pts = [(float(x), float(y)) for x, y, z in zip(sx, sy, zc) if z > 1]
        if len(pts) > 1:
            draw.line(pts, fill=col, width=width)

    def _draw_travel(self, pil, sim, L, W, H):
        tp = sim.tp
        m = (~tp.extrude) & (tp.layer == L) & (tp.xy_len > 0.5)
        idx = np.nonzero(m)[0][:4000]
        if not len(idx):
            return
        A = np.stack([tp.x0[idx], tp.y0[idx], tp.z0[idx]], 1)
        B = np.stack([tp.x1[idx], tp.y1[idx], tp.z1[idx]], 1)
        ax, ay, az, _ = self.project(A, W, H)
        bx, by, bz, _ = self.project(B, W, H)
        d = ImageDraw.Draw(pil)
        for i in range(len(idx)):
            if az[i] > 1 and bz[i] > 1:
                d.line([(ax[i], ay[i]), (bx[i], by[i])], fill=(90, 200, 255), width=1)

    def frame_model(self, sim, W=1200, H=800):
        b = sim.bbox
        self.cam.target = np.array([(b[0] + b[1]) / 2, (b[2] + b[3]) / 2, b[5] * 0.4])
        size = max(b[1] - b[0], b[3] - b[2], b[5], 20)
        self.cam.dist = size * 1.55

    def legend(self, sim, state):
        """Return list of (label, rgb) for the current color mode."""
        mode = state.get("mode", COLOR_MODES[0])
        if mode.startswith("Feature"):
            used = np.unique(sim.feat) if sim.S else []
            return [(FEATURES[i], tuple(int(c) for c in FEATURE_COLORS[i])) for i in used]
        if mode.startswith("Support"):
            pal = [(150, 155, 165), (250, 210, 60), (90, 180, 250), (250, 130, 40), (230, 60, 60), (200, 40, 220)]
            return list(zip(CLS_NAMES, pal))
        rng = {"Sag": (0, max(0.5, state.get("range_hi", 0) or 1.0)), "Warp": (0, max(0.2, sim.warp_max)),
               "Total": (0, 1.0), "Volumetric": (0, sim.profile["max_flow"]), "Fan": (0, 100),
               "Layer time": (30, 2), "First": (0.3, 1.7), "Print order": (0, sim.tp.total_time / 60)}
        if mode.startswith("Speed"):
            hi = max(50.0, float(np.percentile(sim.tp.speed[sim.mv], 99))) if sim.S else 100
            lo_hi = (0, hi)
        else:
            lo_hi = next((v for k, v in rng.items() if mode.startswith(k)), (0, 1))
        out = []
        lut = RISK_LUT if mode.startswith(("Sag", "Warp", "Total")) else LUT
        for i in range(5):
            t = i / 4
            v = lo_hi[0] + (lo_hi[1] - lo_hi[0]) * t
            out.append(("%.2f" % v if abs(lo_hi[1]) < 10 else "%.0f" % v,
                        tuple(int(c) for c in lut[int(t * 255)])))
        return out


# ========================================================================================
# 8. Bed-mesh heatmap image
# ========================================================================================
def mesh_heatmap(mesh, bed_x, bed_y, size=300):
    img = Image.new("RGB", (size, size), (30, 32, 38))
    if mesh is None:
        d = ImageDraw.Draw(img)
        d.text((size // 2 - 60, size // 2 - 8), "no bed mesh loaded", fill=(180, 180, 190))
        return img
    xs = np.linspace(0, bed_x, size)
    ys = np.linspace(bed_y, 0, size)
    GX, GY = np.meshgrid(xs, ys)
    Z = mesh.sample(GX.ravel(), GY.ravel()).reshape(GX.shape)
    zc = Z - np.median(mesh.z)
    span = max(0.05, float(np.abs(zc).max()))
    t = np.clip(zc / span * 0.5 + 0.5, 0, 1)
    arr = LUT[(t * 255).astype(np.int32)].astype(np.uint8)
    img = Image.fromarray(arr)
    d = ImageDraw.Draw(img)
    ny, nx = mesh.z.shape
    for j in range(ny):
        for i in range(nx):
            px = (mesh.x0 + (mesh.x1 - mesh.x0) * i / max(1, nx - 1)) / bed_x * size
            py = size - (mesh.y0 + (mesh.y1 - mesh.y0) * j / max(1, ny - 1)) / bed_y * size
            d.ellipse([px - 2, py - 2, px + 2, py + 2], outline=(0, 0, 0))
    d.text((4, 4), "-%.2f" % span, fill=(255, 255, 255))
    d.text((size - 44, 4), "+%.2f mm" % span, fill=(255, 255, 255))
    d.text((size // 2 - 18, size - 16), "FRONT", fill=(255, 255, 255))
    return img


# ========================================================================================
# 9. Pipeline helper
# ========================================================================================
def run_pipeline(gcode_text, profile, mesh, opts, progress=None):
    t0 = time.time()
    tp = parse_gcode(gcode_text, profile, progress)
    plan_motion(tp, profile, progress)
    sim = Simulation(tp, profile, mesh, opts, progress)
    sim.elapsed = time.time() - t0
    sim.issues.sort(key=lambda i: (-i["sev"], i["layer"]))
    return sim


def report_text(sim):
    s = sim.summary()
    name, _ = sim.profile.material()
    lines = ["%s %s report" % (APP_NAME, APP_VERSION), "=" * 40,
             "Printer:     %s" % sim.profile["printer_name"],
             "Material:    %s  nozzle %.0f°C  bed %.0f°C" % (name, sim.profile["nozzle_temp"], sim.profile["bed_temp"]),
             "Print time:  %s (Klipper-style estimate, heat-up not included)" % fmt_time(s["time"]),
             "Filament:    %.2f m  /  %.0f g" % (s["filament_m"], s["grams"]),
             "Layers:      %d  (height %.2f mm)" % (s["layers"], s["height"]),
             "Peak flow:   %.1f mm³/s  (limit %.1f)" % (s["max_flow"], sim.profile["max_flow"]),
             "Max sag:     %.2f mm" % s["max_droop"],
             "Warp lift:   %.2f mm" % s["warp"], "", "Findings:"]
    tag = {0: "info", 1: "WARN", 2: "RISK"}
    for i in sim.issues:
        lines.append("  [%s] layer %d: %s" % (tag[i["sev"]], i["layer"] + 1, i["text"]))
    if not sim.issues:
        lines.append("  none - looks clean")
    return "\n".join(lines)


# ========================================================================================
# 10. GUI (tkinter)
# ========================================================================================
def run_gui(initial_file=None):
    import tkinter as tk
    from tkinter import ttk, filedialog, messagebox, simpledialog
    from PIL import ImageTk

    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass

    dnd = None
    try:
        import site, importlib
        site.addsitedir(site.getusersitepackages())
        importlib.invalidate_caches()
        from tkinterdnd2 import TkinterDnD, DND_FILES
        root = TkinterDnD.Tk()
        dnd = DND_FILES
    except Exception:
        root = tk.Tk()
    root.title("%s %s - 3D print simulator" % (APP_NAME, APP_VERSION))
    ico = os.path.join(os.path.dirname(os.path.abspath(__file__)), "printsim.ico")
    try:
        if os.path.exists(ico):
            root.iconbitmap(default=ico)
    except Exception:
        pass
    root.geometry("1500x930")
    root.configure(bg="#1e2127")
    style = ttk.Style(root)
    try:
        style.theme_use("clam")
    except Exception:
        pass
    BG, FG, PANEL = "#1e2127", "#e6e6e6", "#262a31"
    style.configure(".", background=PANEL, foreground=FG, fieldbackground="#30353d")
    style.configure("TNotebook", background=BG)
    style.configure("TNotebook.Tab", background="#30353d", foreground=FG, padding=(10, 4))
    style.map("TNotebook.Tab", background=[("selected", "#3d6fd1")])
    style.configure("TButton", background="#3a404a", foreground=FG, padding=5)
    style.map("TButton", background=[("active", "#4a5260")])
    style.configure("Treeview", background="#2b3038", foreground=FG, fieldbackground="#2b3038", rowheight=22)
    style.configure("Treeview.Heading", background="#3a404a", foreground=FG)
    style.configure("TCheckbutton", background=PANEL, foreground=FG)
    style.configure("TLabel", background=PANEL, foreground=FG)
    style.configure("Horizontal.TScale", background=PANEL)
    style.map("TCombobox", fieldbackground=[("readonly", "#30353d")], foreground=[("readonly", FG)],
              selectbackground=[("readonly", "#30353d")], selectforeground=[("readonly", FG)])
    root.option_add("*TCombobox*Listbox.background", "#30353d")
    root.option_add("*TCombobox*Listbox.foreground", FG)

    app = dict(sim=None, text=None, profile=Profile(), mesh=None, opts=PhysicsOptions(),
               renderer=Renderer(), photo=None, drag=None, playing=False, busy=False,
               pending=None, fast=False, gcode_name="", printer=None)
    q = queue.Queue()

    # ---------- layout ----------
    main = tk.PanedWindow(root, orient="horizontal", bg=BG, sashwidth=5, bd=0)
    main.pack(fill="both", expand=True)
    issues_panel = tk.Frame(main, bg=PANEL, width=330)
    left = tk.Frame(main, bg=BG)
    right = tk.Frame(main, bg=PANEL, width=430)
    main.add(issues_panel, minsize=260, width=320)
    main.add(left, stretch="always")
    main.add(right, minsize=400, width=430)

    tk.Label(issues_panel, text="Issues", bg=PANEL, fg=FG, font=("Segoe UI", 13, "bold"),
             anchor="w").pack(fill="x", padx=10, pady=(8, 0))
    issues_count = tk.Label(issues_panel, text="Open a G-code file to check it.", bg=PANEL, fg="#9fb3d1",
                            anchor="w", justify="left", wraplength=300)
    issues_count.pack(fill="x", padx=10)
    flt = tk.Frame(issues_panel, bg=PANEL)
    flt.pack(fill="x", padx=8, pady=(4, 2))
    show_sev = {2: tk.BooleanVar(value=True), 1: tk.BooleanVar(value=True), 0: tk.BooleanVar(value=False)}
    for sev, lbl in ((2, "Risks"), (1, "Warnings"), (0, "Info")):
        ttk.Checkbutton(flt, text=lbl, variable=show_sev[sev], command=lambda: fill_issues()).pack(side="left", padx=2)
    itxt_frame = tk.Frame(issues_panel, bg=PANEL)
    itxt_frame.pack(fill="both", expand=True, padx=6, pady=4)
    issues_txt = tk.Text(itxt_frame, bg="#22262d", fg=FG, wrap="word", bd=0, highlightthickness=0,
                         font=("Segoe UI", 10), cursor="hand2", padx=8, pady=6, spacing1=2, spacing3=2)
    isb = ttk.Scrollbar(itxt_frame, orient="vertical", command=issues_txt.yview)
    issues_txt.configure(yscrollcommand=isb.set)
    isb.pack(side="right", fill="y")
    issues_txt.pack(side="left", fill="both", expand=True)
    issues_txt.tag_configure("sev2", foreground="#ff7b7b", font=("Segoe UI", 10, "bold"))
    issues_txt.tag_configure("sev1", foreground="#ffd27a", font=("Segoe UI", 10, "bold"))
    issues_txt.tag_configure("sev0", foreground="#9fb3d1", font=("Segoe UI", 10, "bold"))
    issues_txt.tag_configure("body", foreground="#d8dde6", lmargin1=8, lmargin2=8)
    issues_txt.tag_configure("sel_issue", background="#33415a")
    issues_txt.configure(state="disabled")
    tk.Label(issues_panel, text="Click an issue to fly to it. Numbered pins on the model show where each one is.",
             bg=PANEL, fg="#7d8796", anchor="w", justify="left", wraplength=300).pack(fill="x", padx=10, pady=(0, 8))

    toolbar = tk.Frame(left, bg=BG)
    toolbar.pack(fill="x", padx=6, pady=(6, 2))
    canvas = tk.Canvas(left, bg="#16181c", highlightthickness=0, cursor="fleur")
    canvas.pack(fill="both", expand=True, padx=6)
    bottom = tk.Frame(left, bg=BG)
    bottom.pack(fill="x", padx=6, pady=4)
    status = tk.Label(left, text="Open a G-code file to begin: click Open G-code, drag one onto this window, "
                      "or drop it onto print_sim.py.",
                      anchor="w", bg="#15171b", fg="#b8c0cc", padx=8)
    status.pack(fill="x")

    def tbtn(text, cmd):
        b = ttk.Button(toolbar, text=text, command=cmd)
        b.pack(side="left", padx=2)
        return b

    # layer controls
    layer_var = tk.IntVar(value=0)
    prog_var = tk.DoubleVar(value=1.0)
    tk.Label(bottom, text="Layer", bg=BG, fg=FG).grid(row=0, column=0, sticky="w")
    layer_scale = tk.Scale(bottom, from_=1, to=1, orient="horizontal", variable=layer_var, showvalue=True,
                           bg=BG, fg=FG, troughcolor="#30353d", highlightthickness=0, length=600,
                           command=lambda v: request_render())
    layer_scale.grid(row=0, column=1, sticky="we")
    tk.Label(bottom, text="Within layer", bg=BG, fg=FG).grid(row=1, column=0, sticky="w")
    prog_scale = tk.Scale(bottom, from_=0, to=1, resolution=0.005, orient="horizontal", variable=prog_var,
                          showvalue=False, bg=BG, fg=FG, troughcolor="#30353d", highlightthickness=0,
                          command=lambda v: request_render())
    prog_scale.grid(row=1, column=1, sticky="we")
    bottom.columnconfigure(1, weight=1)
    pbtns = tk.Frame(bottom, bg=BG)
    pbtns.grid(row=0, column=2, rowspan=2, padx=6)
    play_btn = ttk.Button(pbtns, text="▶ Play", width=8)
    play_btn.pack(side="left")
    speed_var = tk.StringVar(value="1 layer/frame")
    ttk.Combobox(pbtns, textvariable=speed_var, width=14, state="readonly",
                 values=["realtime x60", "realtime x300", "1 layer/frame", "5 layers/frame"]).pack(side="left", padx=4)
    info_lbl = tk.Label(bottom, text="", bg=BG, fg="#9fb3d1", anchor="w", justify="left")
    info_lbl.grid(row=2, column=0, columnspan=3, sticky="we")

    nb = ttk.Notebook(right)
    nb.pack(fill="both", expand=True, padx=4, pady=4)

    # ---------- View tab ----------
    tv = ttk.Frame(nb, padding=8)
    nb.add(tv, text="View")
    mode_var = tk.StringVar(value=COLOR_MODES[0])
    ttk.Label(tv, text="Color by").grid(row=0, column=0, sticky="w")
    cb = ttk.Combobox(tv, textvariable=mode_var, values=COLOR_MODES, state="readonly", width=28)
    cb.grid(row=0, column=1, sticky="we", pady=2)
    cb.bind("<<ComboboxSelected>>", lambda e: (draw_legend(), request_render()))
    exag_var = tk.DoubleVar(value=1.0)
    mex_var = tk.DoubleVar(value=1.0)
    ttk.Label(tv, text="Deformation exaggeration").grid(row=1, column=0, sticky="w")
    tk.Scale(tv, from_=0, to=20, resolution=0.5, orient="horizontal", variable=exag_var, bg=PANEL, fg=FG,
             highlightthickness=0, troughcolor="#30353d", command=lambda v: request_render()).grid(row=1, column=1, sticky="we")
    ttk.Label(tv, text="Bed mesh exaggeration").grid(row=2, column=0, sticky="w")
    tk.Scale(tv, from_=0, to=100, resolution=1, orient="horizontal", variable=mex_var, bg=PANEL, fg=FG,
             highlightthickness=0, troughcolor="#30353d", command=lambda v: request_render()).grid(row=2, column=1, sticky="we")
    show_bed = tk.BooleanVar(value=True)
    show_noz = tk.BooleanVar(value=True)
    show_trv = tk.BooleanVar(value=False)
    show_pins = tk.BooleanVar(value=True)
    ttk.Checkbutton(tv, text="Bed mesh heatmap on bed", variable=show_bed, command=lambda: request_render()).grid(row=3, column=0, columnspan=2, sticky="w")
    ttk.Checkbutton(tv, text="Show nozzle", variable=show_noz, command=lambda: request_render()).grid(row=4, column=0, columnspan=2, sticky="w")
    ttk.Checkbutton(tv, text="Show travel moves (current layer)", variable=show_trv, command=lambda: request_render()).grid(row=5, column=0, columnspan=2, sticky="w")
    ttk.Checkbutton(tv, text="Show issue pins on the model", variable=show_pins, command=lambda: request_render()).grid(row=6, column=0, columnspan=2, sticky="w")
    vb = ttk.Frame(tv)
    vb.grid(row=7, column=0, columnspan=2, sticky="we", pady=6)
    for i, (lbl, yaw, pitch) in enumerate((("Iso", -35, 28), ("Front", 0, 5), ("Side", -90, 5), ("Top", 0, 89),
                                           ("Below", -35, -30))):
        ttk.Button(vb, text=lbl, width=6, command=lambda y=yaw, p=pitch: set_view(y, p)).grid(row=0, column=i, padx=1)
    ttk.Button(tv, text="Fit model", command=lambda: (fit_view(), request_render())).grid(row=8, column=0, sticky="we", pady=2)
    ttk.Button(tv, text="Save screenshot…", command=lambda: save_shot()).grid(row=8, column=1, sticky="we", pady=2)
    ttk.Label(tv, text="Legend").grid(row=9, column=0, sticky="w", pady=(10, 2))
    legend_cv = tk.Canvas(tv, bg=PANEL, height=260, highlightthickness=0)
    legend_cv.grid(row=10, column=0, columnspan=2, sticky="we")
    tv.columnconfigure(1, weight=1)

    # ---------- Physics tab ----------
    tph = ttk.Frame(nb, padding=8)
    nb.add(tph, text="Physics")
    mat_var = tk.StringVar(value="auto")
    amb_var = tk.DoubleVar(value=22.0)
    enc_var = tk.BooleanVar(value=False)
    surf_var = tk.StringVar(value="Textured PEI")
    meshmode_var = tk.StringVar(value="auto")
    fan_var = tk.StringVar(value="from G-code")
    zoff_var = tk.DoubleVar(value=0.0)
    rows = [("Material", ttk.Combobox(tph, textvariable=mat_var, state="readonly",
                                      values=["auto"] + list(MATERIALS))),
            ("Room temperature °C", ttk.Spinbox(tph, from_=0, to=45, increment=1, textvariable=amb_var, width=8)),
            ("Bed surface", ttk.Combobox(tph, textvariable=surf_var, state="readonly", values=list(BED_SURFACES))),
            ("Bed mesh compensation", ttk.Combobox(tph, textvariable=meshmode_var, state="readonly",
                                                   values=["auto", "applied", "not applied"])),
            ("Part fan", ttk.Combobox(tph, textvariable=fan_var, state="readonly",
                                      values=["from G-code", "0", "25", "50", "75", "100"])),
            ("Z-offset error (mm, + = too high)", ttk.Spinbox(tph, from_=-0.3, to=0.3, increment=0.02,
                                                              textvariable=zoff_var, width=8))]
    for r, (lbl, w) in enumerate(rows):
        ttk.Label(tph, text=lbl).grid(row=r, column=0, sticky="w", pady=3)
        w.grid(row=r, column=1, sticky="we", pady=3)
    ttk.Checkbutton(tph, text="Enclosure (warmer air, less warping)", variable=enc_var).grid(row=len(rows), column=0, columnspan=2, sticky="w")
    ttk.Button(tph, text="Re-run simulation", command=lambda: start_sim()).grid(row=len(rows) + 1, column=0, columnspan=2, sticky="we", pady=8)
    ttk.Label(tph, wraplength=380, justify="left", text=(
        "How the physics works:\n"
        "• Each line is checked against the layer below. Lines hanging past the edge droop; fully unsupported "
        "runs are bridges (anchored both ends, sag ∝ span^1.5), cantilevers (one end) or floating.\n"
        "• Sag grows with less fan, hotter nozzle, short layer times (heat build-up) and the material.\n"
        "• About half of a layer's sag carries up into the next layer.\n"
        "• Warping: shrinkage pulls the corners up as the part grows; worse far from the centre, with weak "
        "first-layer adhesion (from the bed mesh), cold rooms and high-shrink materials.\n"
        "• Bed mesh: shows where the first layer is too squished or too high, with Klipper's fade.\n"
        "Numbers are engineering estimates for spotting trouble, not exact predictions.")
    ).grid(row=len(rows) + 2, column=0, columnspan=2, sticky="we")
    tph.columnconfigure(1, weight=1)

    # ---------- Printer tab ----------
    tpr = ttk.Frame(nb, padding=8)
    nb.add(tpr, text="Printer")
    conn = ttk.Frame(tpr)
    conn.pack(fill="x")
    host_var = tk.StringVar(value="")
    key_var = tk.StringVar(value="")
    ttk.Label(conn, text="Printer IP").grid(row=3, column=0, sticky="w", pady=(8, 0))
    ttk.Entry(conn, textvariable=host_var, width=22).grid(row=3, column=1, sticky="we", pady=(8, 0))
    ttk.Label(conn, text="API key (optional)").grid(row=4, column=0, sticky="w")
    ttk.Entry(conn, textvariable=key_var, width=22, show="•").grid(row=4, column=1, sticky="we")
    ttk.Button(conn, text="Find printers on my Wi-Fi…", command=lambda: find_printers_dialog()).grid(row=2, column=0, columnspan=2, sticky="we", pady=(3, 0))
    ttk.Button(conn, text="Connect to this IP + read settings & mesh", command=lambda: connect_printer()).grid(row=5, column=0, columnspan=2, sticky="we", pady=3)
    ttk.Button(conn, text="Open G-code from printer…", command=lambda: open_from_printer()).grid(row=6, column=0, columnspan=2, sticky="we")
    ttk.Button(conn, text="Load profile file (.ini / .json / printer.cfg)…", command=lambda: load_profile()).grid(row=7, column=0, columnspan=2, sticky="we", pady=3)
    conn.columnconfigure(1, weight=1)
    tree = ttk.Treeview(tpr, columns=("value", "source"), show="tree headings", height=22)
    tree.heading("#0", text="Setting")
    tree.heading("value", text="Value")
    tree.heading("source", text="From")
    tree.column("#0", width=150)
    tree.column("value", width=90)
    tree.column("source", width=170)
    tree.pack(fill="both", expand=True, pady=4)

    # ---------- Bed mesh tab ----------
    tbm = ttk.Frame(nb, padding=8)
    nb.add(tbm, text="Bed mesh")
    mesh_lbl = tk.Label(tbm, bg=PANEL)
    mesh_lbl.pack(pady=4)
    mesh_txt = tk.Label(tbm, bg=PANEL, fg=FG, justify="left", anchor="w", wraplength=390)
    mesh_txt.pack(fill="x")
    ttk.Button(tbm, text="Load mesh from printer.cfg…", command=lambda: load_profile()).pack(fill="x", pady=2)
    ttk.Button(tbm, text="Clear mesh (flat bed)", command=lambda: (app.update(mesh=None), refresh_mesh(), start_sim())).pack(fill="x")

    # ---------- Report tab ----------
    trp = ttk.Frame(nb, padding=8)
    nb.add(trp, text="Report")
    sum_lbl = tk.Label(trp, bg=PANEL, fg=FG, justify="left", anchor="w", font=("Consolas", 10))
    sum_lbl.pack(fill="x")
    ttk.Label(trp, text="The full list of issues is in the panel on the left.").pack(anchor="w", pady=(8, 4))
    ttk.Button(trp, text="Export report (.txt)…", command=lambda: export_report()).pack(fill="x")

    # ---------- helpers ----------
    def set_status(t):
        status.config(text=t)

    def refresh_tree():
        tree.delete(*tree.get_children())
        for k, v, s in app["profile"].rows():
            tree.insert("", "end", text=k, values=(("%g" % v) if isinstance(v, float) else v, s))

    def refresh_mesh():
        p = app["profile"]
        img = mesh_heatmap(app["mesh"], p["bed_x"], p["bed_y"], 300)
        app["mesh_photo"] = ImageTk.PhotoImage(img)
        mesh_lbl.config(image=app["mesh_photo"])
        m = app["mesh"]
        if m is None:
            mesh_txt.config(text="No mesh. Connect to the printer or load printer.cfg (saved #*# [bed_mesh] section).")
        else:
            st = m.stats()
            mesh_txt.config(text="Profile '%s' from %s\n%s points, X %.0f–%.0f, Y %.0f–%.0f\n"
                                 "range %.3f mm (min %+.3f / max %+.3f), std %.3f\nFade %.1f → %.1f mm" % (
                                     m.name, m.source, st["points"], m.x0, m.x1, m.y0, m.y1, st["range"],
                                     st["min"], st["max"], st["std"], p["mesh_fade_start"], p["mesh_fade_end"]))

    def current_state(fast=False):
        return dict(layer=layer_var.get() - 1, progress=prog_var.get(), mode=mode_var.get(),
                    exag=exag_var.get(), mesh_exag=mex_var.get(), show_bed=show_bed.get(),
                    show_nozzle=show_noz.get(), show_travel=show_trv.get())

    def request_render(fast=False):
        app["fast"] = app["fast"] or fast
        if app["pending"] is None:
            app["pending"] = root.after(15 if fast else 30, do_render)

    def do_render():
        app["pending"] = None
        fast = app["fast"]
        app["fast"] = False
        W, H = max(200, canvas.winfo_width()), max(200, canvas.winfo_height())
        sim = app["sim"]
        if sim is None:
            canvas.delete("all")
            canvas.create_text(W // 2, H // 2, fill="#8892a0", font=("Segoe UI", 14),
                               text="File ▸ Open G-code   (OrcaSlicer / PrusaSlicer / Cura)")
            return
        t0 = time.time()
        img = app["renderer"].render(sim, current_state(), W, H, fast=fast)
        app["photo"] = ImageTk.PhotoImage(img)
        canvas.delete("all")
        canvas.create_image(0, 0, image=app["photo"], anchor="nw")
        L = layer_var.get() - 1
        tp = sim.tp
        if 0 <= L < tp.n_layers:
            lsel = sim.layer_idx(L)
            dmax = float(sim.droop[lsel].max()) if len(lsel) else 0
            done = float(tp.t_start[tp.layer <= L].max()) if (tp.layer <= L).any() else 0
            canvas.create_text(12, 12, anchor="nw", fill="#dfe6f0", font=("Consolas", 11), text=(
                "%s\nLayer %d/%d  Z %.2f mm  h %.2f\nLayer time %.1f s   elapsed %s / %s\nMax sag this layer %.2f mm"
                % (app["gcode_name"], L + 1, tp.n_layers, tp.layer_z[L], tp.layer_h[L], tp.layer_time[L],
                   fmt_time(done), fmt_time(tp.total_time), dmax)))
        draw_markers(sim, W, H)
        canvas.create_text(W - 10, H - 10, anchor="se", fill="#6c7686", font=("Segoe UI", 9),
                           text="render %d ms" % ((time.time() - t0) * 1000))
        if not fast and app.get("drag") is None and not app["playing"]:
            pass

    SEV_COL = {0: "#6f8fbf", 1: "#e8b43a", 2: "#e5484d"}

    def visible_issues():
        sim = app["sim"]
        if sim is None:
            return []
        return [(i, it) for i, it in enumerate(sim.issues) if show_sev[it["sev"]].get()]

    def draw_markers(sim, W, H):
        if not show_pins.get():
            return
        L = layer_var.get() - 1
        items = [(i, it) for i, it in visible_issues() if it["pos"] and it["layer"] <= L]
        if not items:
            return
        P = np.array([it["pos"] for _, it in items], dtype=np.float32)
        sx, sy, zc, _ = app["renderer"].project(P, W, H)
        for (i, it), x, y, z in zip(items, sx, sy, zc):
            if z <= 1 or not (0 <= x < W and 0 <= y < H):
                continue
            col = SEV_COL[it["sev"]]
            sel = app.get("sel_issue") == i
            r = 12 if sel else 10
            tag = "pin%d" % i
            canvas.create_line(x, y, x, y - 22, fill=col, width=2, tags=(tag, "pin"))
            canvas.create_oval(x - r, y - 22 - r, x + r, y - 22 + r, fill=col,
                               outline="white" if sel else "#111", width=2, tags=(tag, "pin"))
            canvas.create_text(x, y - 22, text=str(i + 1), fill="white", font=("Segoe UI", 9, "bold"),
                               tags=(tag, "pin"))
            canvas.create_oval(x - 3, y - 3, x + 3, y + 3, fill=col, outline="", tags=(tag, "pin"))
            canvas.tag_bind(tag, "<Button-1>", lambda e, k=i: (jump_issue(k), "break")[1])

    def fill_issues():
        sim = app["sim"]
        issues_txt.configure(state="normal")
        issues_txt.delete("1.0", "end")
        if sim is None:
            issues_txt.configure(state="disabled")
            return
        n = {s_: sum(1 for it in sim.issues if it["sev"] == s_) for s_ in (0, 1, 2)}
        issues_count.config(text="%d risk%s, %d warning%s, %d note%s" % (
            n[2], "" if n[2] == 1 else "s", n[1], "" if n[1] == 1 else "s", n[0], "" if n[0] == 1 else "s"))
        label = {0: "INFO", 1: "WARNING", 2: "RISK"}
        items = visible_issues()
        if not items:
            issues_txt.insert("end", "No issues in the selected categories. " +
                              ("Looks good!" if not n[1] and not n[2] else ""), "body")
        for i, it in items:
            t = "iss%d" % i
            issues_txt.insert("end", "%d  %s  ·  layer %d%s\n" % (
                i + 1, label[it["sev"]], it["layer"] + 1,
                "  (Z %.1f mm)" % sim.tp.layer_z[min(it["layer"], sim.tp.n_layers - 1)] if sim.tp.n_layers else ""),
                ("sev%d" % it["sev"], t))
            issues_txt.insert("end", it["text"] + "\n\n", ("body", t))
            issues_txt.tag_bind(t, "<Button-1>", lambda e, k=i: jump_issue(k))
        if app.get("sel_issue") is not None:
            highlight_issue(app["sel_issue"])
        issues_txt.configure(state="disabled")

    def highlight_issue(i):
        issues_txt.tag_remove("sel_issue", "1.0", "end")
        rng = issues_txt.tag_ranges("iss%d" % i)
        if rng:
            issues_txt.tag_add("sel_issue", rng[0], rng[-1])
            issues_txt.see(rng[0])

    def jump_issue(i):
        sim = app["sim"]
        if sim is None or i >= len(sim.issues):
            return
        it = sim.issues[i]
        app["sel_issue"] = i
        highlight_issue(i)
        layer_var.set(it["layer"] + 1)
        prog_var.set(1.0)
        if it["pos"]:
            app["renderer"].cam.target = np.array(it["pos"], dtype=float)
            app["renderer"].cam.dist = min(app["renderer"].cam.dist, 160)
        low = it["text"].lower()
        if "sag" in low or "bridge" in low or "droop" in low or "overhang" in low or "mid-air" in low:
            mode_var.set(COLOR_MODES[1])
        elif "warp" in low:
            mode_var.set(COLOR_MODES[3])
        elif "flow" in low:
            mode_var.set(COLOR_MODES[6])
        elif "first layer" in low or "nozzle very close" in low:
            mode_var.set(COLOR_MODES[9])
        draw_legend()
        request_render()

    def draw_legend():
        legend_cv.delete("all")
        sim = app["sim"]
        if sim is None:
            return
        items = app["renderer"].legend(sim, current_state())
        for i, (lbl, col) in enumerate(items):
            y = 6 + i * 18
            legend_cv.create_rectangle(6, y, 22, y + 13, fill="#%02x%02x%02x" % col, outline="")
            legend_cv.create_text(30, y + 6, anchor="w", fill=FG, text=lbl, font=("Segoe UI", 9))

    def fit_view():
        if app["sim"] is not None:
            app["renderer"].frame_model(app["sim"])

    def set_view(yaw, pitch):
        app["renderer"].cam.yaw = math.radians(yaw)
        app["renderer"].cam.pitch = math.radians(pitch)
        request_render()

    # ---------- mouse ----------
    def on_press(e, kind):
        app["drag"] = (kind, e.x, e.y)

    def on_motion(e):
        d = app["drag"]
        if not d:
            return
        kind, x0, y0 = d
        if kind == "rot" and (e.state & 0x0001):
            kind = "pan"
        cam = app["renderer"].cam
        dx, dy = e.x - x0, e.y - y0
        if kind == "rot":
            cam.yaw += dx * 0.008
            cam.pitch = max(-1.5, min(1.55, cam.pitch + dy * 0.008))
        else:
            _, right, up, _ = cam.basis()
            s = cam.dist * 0.0018
            cam.target = cam.target - right * dx * s + up * dy * s
        app["drag"] = (d[0], e.x, e.y)
        request_render(fast=True)

    def on_release(e):
        app["drag"] = None
        request_render()

    def on_wheel(e):
        delta = e.delta if e.delta else (120 if e.num == 4 else -120)
        cam = app["renderer"].cam
        cam.dist *= 0.88 if delta > 0 else 1.0 / 0.88
        cam.dist = max(5, min(5000, cam.dist))
        request_render(fast=True)
        if app.get("wheel_job"):
            root.after_cancel(app["wheel_job"])
        app["wheel_job"] = root.after(250, lambda: request_render())

    canvas.bind("<ButtonPress-1>", lambda e: on_press(e, "rot"))
    canvas.bind("<ButtonPress-3>", lambda e: on_press(e, "pan"))
    canvas.bind("<ButtonPress-2>", lambda e: on_press(e, "pan"))
    canvas.bind("<B1-Motion>", on_motion)
    canvas.bind("<B2-Motion>", on_motion)
    canvas.bind("<B3-Motion>", on_motion)
    canvas.bind("<ButtonRelease-1>", on_release)
    canvas.bind("<ButtonRelease-2>", on_release)
    canvas.bind("<ButtonRelease-3>", on_release)
    canvas.bind("<MouseWheel>", on_wheel)
    canvas.bind("<Button-4>", on_wheel)
    canvas.bind("<Button-5>", on_wheel)
    canvas.bind("<Configure>", lambda e: request_render())

    def key_layer(d):
        if app["sim"] is None:
            return
        layer_var.set(max(1, min(app["sim"].tp.n_layers, layer_var.get() + d)))
        prog_var.set(1.0)
        request_render()

    root.bind("<Up>", lambda e: key_layer(1))
    root.bind("<Down>", lambda e: key_layer(-1))
    root.bind("<Prior>", lambda e: key_layer(10))
    root.bind("<Next>", lambda e: key_layer(-10))
    root.bind("<Home>", lambda e: key_layer(-10 ** 6))
    root.bind("<End>", lambda e: key_layer(10 ** 6))
    root.bind("<space>", lambda e: toggle_play())

    # ---------- playback ----------
    def toggle_play():
        if app["sim"] is None:
            return
        app["playing"] = not app["playing"]
        play_btn.config(text="⏸ Pause" if app["playing"] else "▶ Play")
        if app["playing"]:
            if layer_var.get() >= app["sim"].tp.n_layers and prog_var.get() >= 1.0:
                layer_var.set(1)
                prog_var.set(0.0)
            play_tick()

    play_btn.config(command=toggle_play)

    def play_tick():
        if not app["playing"] or app["sim"] is None:
            return
        tp = app["sim"].tp
        L = layer_var.get()
        sp = speed_var.get()
        if sp.startswith("realtime"):
            mult = 60.0 if "x60" in sp else 300.0
            lt = max(0.05, float(tp.layer_time[L - 1]))
            dp = (0.05 * mult) / lt
            p = prog_var.get() + dp
            while p >= 1.0 and L < tp.n_layers:
                p -= 1.0
                L += 1
            if p >= 1.0:
                p = 1.0
            layer_var.set(L)
            prog_var.set(min(1.0, p))
        else:
            step = 5 if sp.startswith("5") else 1
            layer_var.set(min(tp.n_layers, L + step))
            prog_var.set(1.0)
        do_render()
        if layer_var.get() >= tp.n_layers and prog_var.get() >= 1.0:
            toggle_play()
            return
        root.after(50, play_tick)

    # ---------- background jobs ----------
    def worker(fn, *args):
        def run():
            try:
                res = fn(*args)
                q.put(("done", res))
            except Exception as exc:
                import traceback
                traceback.print_exc()
                q.put(("error", "%s: %s" % (type(exc).__name__, exc)))
        app["busy"] = True
        threading.Thread(target=run, daemon=True).start()

    def progress(msg, frac):
        q.put(("progress", "%s… %d%%" % (msg, int(frac * 100))))

    def poll():
        try:
            while True:
                kind, payload = q.get_nowait()
                if kind == "progress":
                    set_status(payload)
                elif kind == "error":
                    app["busy"] = False
                    set_status("Error: " + payload)
                    messagebox.showerror(APP_NAME, payload)
                elif kind == "call":
                    payload[0](*payload[1:])
                elif kind == "done":
                    app["busy"] = False
                    cb_ = payload[0] if isinstance(payload, tuple) and callable(payload[0]) else None
                    if cb_:
                        cb_(*payload[1:])
        except queue.Empty:
            pass
        root.after(60, poll)

    def gather_opts():
        o = PhysicsOptions()
        o.material = mat_var.get()
        try:
            o.ambient = float(amb_var.get())
        except (tk.TclError, ValueError):
            pass
        o.enclosure = enc_var.get()
        o.surface = surf_var.get()
        o.mesh_mode = meshmode_var.get()
        o.fan_override = None if fan_var.get().startswith("from") else float(fan_var.get())
        try:
            o.z_offset_error = float(zoff_var.get())
        except (tk.TclError, ValueError):
            pass
        return o

    def start_sim(first=False):
        if app["text"] is None or app["busy"]:
            return
        opts = gather_opts()
        prof = app["profile"]

        def job():
            sim = run_pipeline(app["text"], prof, app["mesh"], opts, progress)
            return (sim_done, sim, first)
        set_status("Simulating…")
        worker(job)

    def sim_done(sim, first):
        keep_layer = layer_var.get() if not first else None
        app["sim"] = sim
        n = sim.tp.n_layers
        layer_scale.config(from_=1, to=max(1, n))
        layer_var.set(n if keep_layer is None else min(keep_layer, n))
        prog_var.set(1.0)
        if first:
            fit_view()
        s = sim.summary()
        set_status("%s  •  %d layers  •  %s  •  %.1f m / %.0f g filament  •  peak flow %.1f mm³/s  •  "
                   "simulated in %.1f s" % (app["gcode_name"], n, fmt_time(s["time"]), s["filament_m"],
                                             s["grams"], s["max_flow"], sim.elapsed))
        info_lbl.config(text="Max sag %.2f mm   •   warp lift %.2f mm   •   %d findings (%d risks)" % (
            s["max_droop"], s["warp"], len(sim.issues), sum(1 for i in sim.issues if i["sev"] == 2)))
        sum_lbl.config(text="\n".join(report_text(sim).splitlines()[2:11]))
        app["sel_issue"] = None
        fill_issues()
        refresh_tree()
        refresh_mesh()
        draw_legend()
        request_render()

    # ---------- file actions ----------
    def load_text(text, name):
        app["text"] = text
        app["gcode_name"] = name
        root.title("%s - %s" % (APP_NAME, name))
        app["profile"].mesh_active = getattr(app["profile"], "mesh_active", None)
        start_sim(first=True)

    def open_gcode(path=None):
        path = path or filedialog.askopenfilename(
            title="Open G-code", filetypes=[("G-code", "*.gcode *.gco *.g *.bgcode"), ("All files", "*.*")])
        if not path:
            return
        if path.lower().endswith(".bgcode"):
            messagebox.showwarning(APP_NAME, "Binary G-code (.bgcode) isn't supported. In the slicer, turn off "
                                             "'binary G-code' and export again.")
            return
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            text = fh.read()
        load_text(text, os.path.basename(path))

    def load_profile():
        path = filedialog.askopenfilename(title="Load printer / slicer profile", filetypes=[
            ("Profiles", "*.ini *.json *.cfg *.conf"), ("All files", "*.*")])
        if not path:
            return
        try:
            n, mesh = load_profile_file(app["profile"], path)
        except Exception as exc:
            messagebox.showerror(APP_NAME, "Could not read %s:\n%s" % (path, exc))
            return
        if mesh is not None:
            app["mesh"] = mesh
        refresh_tree()
        refresh_mesh()
        set_status("Loaded %d settings%s from %s" % (n, " + bed mesh" if mesh else "", os.path.basename(path)))
        start_sim()

    settings_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "printsim_settings.json")

    def load_settings():
        try:
            with open(settings_path, "r", encoding="utf-8") as fh:
                return json.load(fh)
        except Exception:
            return {}

    def save_settings(**kw):
        d = load_settings()
        d.update(kw)
        try:
            with open(settings_path, "w", encoding="utf-8") as fh:
                json.dump(d, fh, indent=1)
        except OSError:
            pass

    def find_printers_dialog():
        win = tk.Toplevel(root)
        win.title("Find 3D printers on your network")
        win.geometry("620x420")
        win.configure(bg=PANEL)
        win.transient(root)
        lbl = tk.Label(win, text="Searching your Wi-Fi network for Klipper printers…", bg=PANEL, fg=FG,
                       anchor="w", justify="left", wraplength=590)
        lbl.pack(fill="x", padx=10, pady=(10, 4))
        pb = ttk.Progressbar(win, mode="determinate", maximum=1.0)
        pb.pack(fill="x", padx=10)
        tv_ = ttk.Treeview(win, columns=("ip", "state"), show="tree headings", height=9)
        tv_.heading("#0", text="Printer")
        tv_.heading("ip", text="Address")
        tv_.heading("state", text="Status")
        tv_.column("#0", width=200)
        tv_.column("ip", width=120)
        tv_.column("state", width=250)
        tv_.pack(fill="both", expand=True, padx=10, pady=6)
        row = tk.Frame(win, bg=PANEL)
        row.pack(fill="x", padx=10, pady=(0, 10))
        manual = tk.StringVar(value=host_var.get())
        ttk.Label(row, text="Or type the IP:").pack(side="left")
        ttk.Entry(row, textvariable=manual, width=18).pack(side="left", padx=4)
        found = {}

        def do_connect(host):
            if not host:
                return
            host_var.set(host)
            win.destroy()
            connect_printer(host)

        def pick(e=None):
            sel = tv_.selection()
            if sel:
                do_connect(found[sel[0]]["ip"])
            elif manual.get().strip():
                do_connect(manual.get().strip())

        ttk.Button(row, text="Connect", command=pick).pack(side="right")
        rescan_btn = ttk.Button(row, text="Search again", command=lambda: scan())
        rescan_btn.pack(side="right", padx=4)
        tv_.bind("<Double-Button-1>", pick)

        def on_progress(msg, frac):
            if win.winfo_exists():
                lbl.config(text=msg + "…")
                pb["value"] = frac

        def on_done(results, nets):
            if not win.winfo_exists():
                return
            pb["value"] = 1.0
            rescan_btn.state(["!disabled"])
            tv_.delete(*tv_.get_children())
            found.clear()
            for r in results:
                iid = tv_.insert("", "end", text=r["name"], values=(r["ip"], r["state"] or r["version"]))
                found[iid] = r
            if results:
                lbl.config(text="Found %d printer%s on %s. Pick one and press Connect." % (
                    len(results), "" if len(results) == 1 else "s", ", ".join(n + ".x" for n in nets)))
                first = tv_.get_children()[0]
                last = load_settings().get("printer_ip")
                for iid, r in found.items():
                    if r["ip"] == last:
                        first = iid
                tv_.selection_set(first)
            else:
                lbl.config(text="No printers found on %s. Make sure the printer is on and on the same Wi-Fi, "
                                "or type its IP (Settings > Network on the printer's screen)." %
                                (", ".join(n + ".x" for n in nets) or "this network"))

        def scan():
            rescan_btn.state(["disabled"])
            pb["value"] = 0

            def run():
                nets = local_subnets()
                try:
                    res = discover_printers(nets, progress=lambda m, f: q.put(("call", (on_progress, m, f))))
                except Exception as exc:
                    res = []
                    q.put(("call", (on_progress, "Search failed: %s" % exc, 1.0)))
                q.put(("call", (on_done, res, nets)))
            threading.Thread(target=run, daemon=True).start()

        scan()

    def connect_printer(host=None):
        host = (host or host_var.get()).strip()
        if not host:
            find_printers_dialog()
            return
        host_var.set(host)
        save_settings(printer_ip=host)
        mr = Moonraker(host, api_key=key_var.get())

        def job():
            lines, mesh, active = mr.fetch(app["profile"])
            return (connected, mr, lines, mesh, active)
        set_status("Connecting to %s…" % mr.base)
        worker(job)

    def connected(mr, lines, mesh, active):
        app["printer"] = mr
        app["profile"].mesh_active = active if mesh is not None else None
        if mesh is not None:
            app["mesh"] = mesh
        refresh_tree()
        refresh_mesh()
        set_status("Connected to %s. " % mr.base + " | ".join(lines[-2:]))
        messagebox.showinfo(APP_NAME, "Read from printer:\n\n" + "\n".join(lines))
        start_sim()

    def open_from_printer():
        mr = app["printer"]
        if mr is None:
            if not host_var.get().strip():
                find_printers_dialog()
                return
            mr = Moonraker(host_var.get(), api_key=key_var.get())
            app["printer"] = mr

        def job():
            return (got_list, mr.list_gcodes())
        worker(job)

    def got_list(files):
        if not files:
            messagebox.showinfo(APP_NAME, "No G-code files on the printer.")
            return
        win = tk.Toplevel(root)
        win.title("G-code files on printer")
        win.geometry("520x420")
        lb = tk.Listbox(win)
        lb.pack(fill="both", expand=True)
        for f in files:
            lb.insert("end", f)

        def pick(e=None):
            s = lb.curselection()
            if not s:
                return
            path = files[s[0]]
            win.destroy()
            mr = app["printer"]

            def job():
                data = mr.download_gcode(path).decode("utf-8", errors="replace")
                return (load_text, data, os.path.basename(path))
            set_status("Downloading %s…" % path)
            worker(job)
        lb.bind("<Double-Button-1>", pick)
        ttk.Button(win, text="Open", command=pick).pack(fill="x")

    def save_shot():
        if app["sim"] is None:
            return
        path = filedialog.asksaveasfilename(defaultextension=".png", filetypes=[("PNG", "*.png")])
        if path:
            img = app["renderer"].render(app["sim"], current_state(), 1920, 1080)
            img.save(path)
            set_status("Saved " + path)

    def export_report():
        if app["sim"] is None:
            return
        path = filedialog.asksaveasfilename(defaultextension=".txt", filetypes=[("Text", "*.txt")])
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                fh.write(report_text(app["sim"]))
            set_status("Saved " + path)

    tbtn("📂 Open G-code", open_gcode)
    tbtn("🖨 Connect printer", lambda: (nb.select(2), find_printers_dialog()))
    tbtn("⚙ Load profile", load_profile)
    tbtn("↻ Re-simulate", lambda: start_sim())
    tk.Label(toolbar, text="  left-drag orbit • right-drag pan • wheel zoom • ↑/↓ layers • space play",
             bg=BG, fg="#7d8796").pack(side="left")

    # drag & drop G-code onto the window (tkinterdnd2, installed on first run)
    def on_drop(event):
        files = [f for f in root.tk.splitlist(event.data) if f]
        if not files:
            return
        path = files[0]
        low = path.lower()
        if low.endswith((".stl", ".3mf", ".obj", ".step", ".stp")):
            messagebox.showinfo(APP_NAME, "That's a 3D model, not G-code. Slice it in OrcaSlicer first, then "
                                          "drop the exported .gcode here.")
            return
        if low.endswith((".ini", ".json", ".cfg", ".conf")):
            try:
                n, mesh = load_profile_file(app["profile"], path)
                if mesh is not None:
                    app["mesh"] = mesh
                refresh_tree()
                refresh_mesh()
                set_status("Loaded %d settings%s from %s" % (n, " + bed mesh" if mesh else "",
                                                              os.path.basename(path)))
                start_sim()
            except Exception as exc:
                messagebox.showerror(APP_NAME, "Could not read %s:\n%s" % (path, exc))
            return
        open_gcode(path)

    if dnd is not None:
        for w in (root, canvas):
            try:
                w.drop_target_register(dnd)
                w.dnd_bind("<<Drop>>", on_drop)
            except Exception:
                pass
        app["on_drop"] = on_drop
    else:
        status.config(text="Open a G-code file to begin (Open G-code button). Drag & drop is unavailable: "
                           "run  py -m pip install tkinterdnd2  to enable it.")

    host_var.set(load_settings().get("printer_ip", ""))
    refresh_tree()
    refresh_mesh()
    root.after(60, poll)
    root.after(100, request_render)
    if initial_file:
        root.after(200, lambda: open_gcode(initial_file))
    if os.environ.get("PRINTSIM_SELFTEST_DROP") and app.get("on_drop"):   # automated testing only
        class _Ev:
            data = "{" + os.environ["PRINTSIM_SELFTEST_DROP"] + "}"
        root.after(1500, lambda: app["on_drop"](_Ev()))
    if os.environ.get("PRINTSIM_SELFTEST"):          # used for automated testing only
        def st1():
            exag_var.set(4); nb.select(4); jump_issue(0)
        def st2():
            nb.select(3); layer_var.set(1); speed_var.set("realtime x300"); toggle_play()
        def st3():
            toggle_play(); nb.select(2); key_layer(5); find_printers_dialog()
        root.after(14000, st1); root.after(20000, st2); root.after(26000, st3)
    root.mainloop()


def make_icon(path):
    """Draw the app icon (a layered print on a bed) and save it as .ico."""
    S = 256
    img = Image.new("RGBA", (S, S), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rounded_rectangle([8, 8, S - 8, S - 8], radius=48, fill=(32, 37, 46, 255))
    d.polygon([(28, 200), (128, 236), (228, 200), (128, 168)], fill=(70, 78, 92, 255))
    cols = [(255, 145, 40), (255, 170, 60), (255, 195, 80), (255, 215, 100)]
    for i in range(9):
        y = 190 - i * 15
        w = 70 - i * 3
        c = cols[i % 4]
        d.rounded_rectangle([128 - w, y - 12, 128 + w, y], radius=6, fill=c + (255,))
    d.line([(128, 40), (128, 62)], fill=(220, 225, 235, 255), width=10)
    d.polygon([(108, 62), (148, 62), (128, 86)], fill=(220, 225, 235, 255))
    img.save(path, sizes=[(16, 16), (24, 24), (32, 32), (48, 48), (64, 64), (128, 128), (256, 256)])
    return path


# ========================================================================================
# 11. Entry point
# ========================================================================================
def main():
    ap = argparse.ArgumentParser(description="PrintSim - 3D print simulator for Klipper printers")
    ap.add_argument("gcode", nargs="?", help="G-code file to open (or drop a file onto print_sim.py)")
    ap.add_argument("extra", nargs="*", help=argparse.SUPPRESS)
    ap.add_argument("--profile", action="append", default=[], help=".ini / .json / printer.cfg (repeatable)")
    ap.add_argument("--printer", help="printer IP for live settings + bed mesh (Moonraker)")
    ap.add_argument("--api-key", default="")
    ap.add_argument("--render", help="headless: write a PNG instead of opening the window")
    ap.add_argument("--mode", default="feature", help="color mode keyword (feature, sag, support, warp, speed, flow, ...)")
    ap.add_argument("--layer", type=int, default=0, help="layer to show (1-based, 0 = last)")
    ap.add_argument("--exaggerate", type=float, default=1.0)
    ap.add_argument("--mesh-exaggerate", type=float, default=1.0)
    ap.add_argument("--view", default="iso", choices=["iso", "front", "side", "top", "below"])
    ap.add_argument("--size", default="1600x1000")
    ap.add_argument("--report", action="store_true", help="print the findings report")
    ap.add_argument("--material", default="auto")
    ap.add_argument("--mesh-mode", default="auto", choices=["auto", "applied", "not applied"])
    ap.add_argument("--make-icon", help=argparse.SUPPRESS)
    args = ap.parse_args()
    if args.make_icon:
        make_icon(args.make_icon)
        return

    if not args.render and not args.report:
        run_gui(args.gcode)
        return
    if not args.gcode:
        ap.error("a G-code file is needed for --render / --report")
    prof = Profile()
    mesh = None
    for p in args.profile:
        n, m = load_profile_file(prof, p)
        mesh = m or mesh
    if args.printer:
        lines, m, active = Moonraker(args.printer, api_key=args.api_key).fetch(prof)
        prof.mesh_active = active if m else None
        mesh = m or mesh
        print("\n".join(lines))
    opts = PhysicsOptions()
    opts.material = args.material
    opts.mesh_mode = args.mesh_mode
    with open(args.gcode, "r", encoding="utf-8", errors="replace") as fh:
        text = fh.read()

    def prog(msg, frac):
        sys.stderr.write("\r%-50s %3d%%" % (msg, frac * 100))
    sim = run_pipeline(text, prof, mesh, opts, prog)
    sys.stderr.write("\rdone in %.1f s%40s\n" % (sim.elapsed, ""))
    if args.report:
        print(report_text(sim))
    if args.render:
        W, H = (int(v) for v in args.size.lower().split("x"))
        r = Renderer()
        r.frame_model(sim)
        views = {"iso": (-35, 28), "front": (0, 5), "side": (-90, 5), "top": (0, 89), "below": (-35, -30)}
        r.cam.yaw, r.cam.pitch = (math.radians(v) for v in views[args.view])
        mode = next((m for m in COLOR_MODES if m.lower().startswith(args.mode.lower())), COLOR_MODES[0])
        L = (args.layer - 1) if args.layer > 0 else sim.tp.n_layers - 1
        t0 = time.time()
        img = r.render(sim, dict(layer=L, progress=1.0, mode=mode, exag=args.exaggerate,
                                 mesh_exag=args.mesh_exaggerate, show_bed=True, show_nozzle=True), W, H)
        img.save(args.render)
        print("rendered %s in %.2f s" % (args.render, time.time() - t0))


if __name__ == "__main__":
    main()
