"""Pre-flight validation, parameter AST inspection, debug/draw helpers, and env/driver factories for session.py."""

import ast
import importlib.util
import io
import math
import os
import re
import sys
import tokenize

import carla

import carsim_remote
import chrono_local
import disturb as disturbmod
import scenario as scenariomod
from bridge import REQUIRED_EXPORTS
from carsim_local import check_carsim, mock_env, open_carsim


def _ses():
    return sys.modules.get("session")


def demo_driver(t):
    """Accelerate, then a slalom: exercises steer, roll, pitch and spin."""
    throttle = 0.6 if t < 6.0 else 0.25
    brake = 0.4 if 14.0 < t < 15.5 else 0.0
    steer_sw = 0.0 if t < 3.0 else 90.0 * math.sin(2 * math.pi * 0.25 * (t - 3.0))
    return [0.0 if brake else throttle, brake, steer_sw]


# Longest CARLA frame: PhysX substeps cover at most 10 x 0.01 s per frame.
MAX_FRAME_DT = 0.1
PARAM_NAME = re.compile(r"^[A-Z][A-Z0-9_]*$")
MAX_DEBUG = 32  # values of self.debug shown and recorded
MAX_DRAW_SEGMENTS = 5000
DRAW_LIFT_M = 0.3  # m above the reference point (ground level at the front axle): on the road, not in it
_COLOR_CACHE = {}


def controller_params(path):
    """The algorithm's tunable constants for the GUI: top-level NAME = <number, text,
    True / False> with an upper-case name, read with ast (never run), the comment at
    the end of the line as the explanation. {"params": [{"name", "value", "type",
    "comment", "line"}], "error"}."""
    try:
        with open(path, "rb") as f:
            raw = f.read(4 * 1024 * 1024)
        src = raw.decode("utf-8")
        tree = ast.parse(src, filename=path)
    except (OSError, ValueError, SyntaxError) as e:
        return {"params": [], "error": str(e)}
    comments = {}
    try:
        for tok in tokenize.generate_tokens(io.StringIO(src).readline):
            if tok.type == tokenize.COMMENT:
                comments.setdefault(tok.start[0], tok.string.lstrip("#").strip())
    except (tokenize.TokenError, IndentationError):
        pass
    out = []

    def literal(v):
        neg = isinstance(v, ast.UnaryOp) and isinstance(v.op, ast.USub)
        if neg:
            v = v.operand
        if not isinstance(v, ast.Constant) or not isinstance(v.value, (bool, int, float, str)):
            return None
        if neg:
            return None if isinstance(v.value, (bool, str)) else (-v.value,)
        return (v.value,)

    for node in tree.body:
        if not (isinstance(node, ast.Assign) and len(node.targets) == 1):
            continue
        tgt, val = node.targets[0], node.value
        if isinstance(tgt, ast.Name):
            pairs = [(tgt, val)]
        elif isinstance(tgt, ast.Tuple) and isinstance(val, ast.Tuple) and len(tgt.elts) == len(val.elts):
            pairs = list(zip(tgt.elts, val.elts))  # KP, KI = 0.08, 0.02
        else:
            continue
        for t, v in pairs:
            lit = literal(v)
            if not isinstance(t, ast.Name) or not PARAM_NAME.match(t.id) or lit is None:
                continue
            x = lit[0]
            kind = "bool" if isinstance(x, bool) else "int" if isinstance(x, int) else "float" if isinstance(x, float) else "str"
            out.append({"name": t.id, "value": x, "type": kind, "comment": comments.get(node.lineno, ""), "line": node.lineno})
    return {"params": out, "error": ""}


def params_for(d):
    """The GUI's changed constants (run.params, by algorithm file) for this run's file: {name: value}."""
    want = os.path.abspath(d["run"]["controller"]["path"])
    for k, v in (d["run"].get("params") or {}).items():
        if isinstance(v, dict) and v and os.path.abspath(k) == want:
            return dict(v)
    return {}


def apply_params(mod, overrides):
    """Set the changed constants on the loaded module (before the algorithm object is
    made): the type of the file's value kept. The lines for the output."""
    done, gone = [], []
    for name, v in overrides.items():
        if name not in vars(mod):
            gone.append(name)
            continue
        old = getattr(mod, name)
        try:
            new = bool(v) if isinstance(old, bool) else int(v) if isinstance(old, int) and float(v).is_integer() else \
                float(v) if isinstance(old, (int, float)) else str(v)
        except (TypeError, ValueError):
            gone.append(name)
            continue
        setattr(mod, name, new)
        done.append("%s = %r（文件里 %r）" % (name, new, old))
    lines = []
    if done:
        lines.append("算法参数（界面上改过的）：" + "；".join(done))
    if gone:
        lines.append("这些参数文件里已经没有了（或值不对），没有用上：" + "、".join(gone))
    return lines


def algorithm_frame_dt(path):
    """FRAME_DT = <number> at the top level of an algorithm file (read with ast,
    never run): the frame step it needs (e.g. KMPPI: its 0.05 s control
    period), else None. ValueError in plain words when it is not a number."""
    try:
        with open(path, "rb") as f:
            tree = ast.parse(f.read(4 * 1024 * 1024), filename=path)
    except (OSError, ValueError, SyntaxError):
        return None  # loading it says what is wrong
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "FRAME_DT" for t in node.targets):
            v = node.value
            if not (isinstance(v, ast.Constant) and isinstance(v.value, (int, float)) and not isinstance(v.value, bool)):
                raise ValueError("控制算法 %s 第 %d 行的 FRAME_DT 要直接写成数字（秒），例如 FRAME_DT = 0.05"
                                 % (os.path.basename(path), node.lineno))
            return float(v.value)
    return None


def check_run_config(d):
    """Refuse a run config in plain words before anything in the world changes.
    Returns notes for the output (e.g. the frame step the algorithm asks for)."""
    s = d["sync"]
    notes = []
    try:
        s["frame_dt"] = float(s["frame_dt"])
    except (TypeError, ValueError):
        raise ValueError("仿真步长不是数字：%r" % (s["frame_dt"],))
    # The control algorithm's own frame step (FRAME_DT in its file) wins over the page's.
    if d["drive"]["dynamics"] == "cosim" and d["run"]["driver"] == "custom":
        path = os.path.abspath(d["run"]["controller"]["path"])
        want = algorithm_frame_dt(path) if os.path.isfile(path) else None
        if "FRAME_DT" in params_for(d):  # changed on the page (算法参数)
            try:
                want = float(params_for(d)["FRAME_DT"])
            except (TypeError, ValueError):
                raise ValueError("算法参数 FRAME_DT 不是数字：%r" % (params_for(d)["FRAME_DT"],))
        if want is not None:
            if not 0 < want <= MAX_FRAME_DT:
                raise ValueError("控制算法 %s 的 FRAME_DT = %g s 超出范围：要大于 0、不超过 %g s"
                                 % (os.path.basename(path), want, MAX_FRAME_DT))
            if abs(want - s["frame_dt"]) > 1e-12:
                notes.append("仿真步长按控制算法 %s 里的 FRAME_DT 用 %g s（界面上设的是 %g s）"
                             % (os.path.basename(path), want, s["frame_dt"]))
            s["frame_dt"] = want
    if not 0 < s["frame_dt"] <= MAX_FRAME_DT:
        raise ValueError("仿真步长 %g s 超出范围：要大于 0、不超过 %g s（CARLA 的物理每帧最多算 %g s）"
                         % (s["frame_dt"], MAX_FRAME_DT, MAX_FRAME_DT))
    dyn = d["drive"]["dynamics"]
    dist = disturbmod.config(d)
    if dist is not None:
        if dyn == "cosim" and d["run"]["driver"] == "custom":
            disturbmod.check(d)
            notes.append("干扰已开启：" + disturbmod.describe(dist, s["frame_dt"]))
        else:
            notes.append("干扰只作用在自己的控制算法上（CarSim 联合仿真）：这次运行不用")
    if dyn == "carla":
        if d["drive"]["carla_driver"] not in ("route", "autopilot", "manual"):
            raise ValueError("未知的驾驶方式 %r（CARLA 物理下可选 route、autopilot、manual）" % d["drive"]["carla_driver"])
        check_scenario(d)
        return notes
    if dyn != "cosim":
        raise ValueError("未知的动力学 %r（可选 cosim = CarSim 联合仿真、carla = CARLA 物理）" % dyn)
    if d["run"]["driver"] not in ("custom", "demo", "route", "manual"):
        raise ValueError("未知的驾驶方式 %r（CarSim 联合仿真下可选 custom、demo、route、manual）" % d["run"]["driver"])
    missing = [n for n in REQUIRED_EXPORTS if n not in d["carsim"]["export_names"]]
    if missing:
        raise ValueError("导出变量里缺少必需的 %s（“CarSim 动力学”页）" % "、".join(missing))
    check_scenario(d)
    return notes


def check_scenario(d):
    """The 测试场景 settings in plain words (their place on the map is checked at the start)."""
    sc = d.get("scenario") or {}
    if sc.get("enabled"):
        sc["closures"] = scenariomod.check_closures(sc.get("closures"))
        sc["actors"] = scenariomod.check_actors(sc.get("actors") or [])


def debug_values(d):
    """The algorithm's self.debug -> ({name: float}, names that are not finite numbers).
    RuntimeError in plain words when it is not a dict."""
    if not isinstance(d, dict):
        raise RuntimeError("控制算法的 self.debug 应是 {名字: 数字}，例如 {\"ESS\": 16.0, \"代价\": 3.2}；现在是 %s"
                           % type(d).__name__)
    out, bad = {}, []
    for k, v in d.items():
        try:
            x = float(v)
        except (TypeError, ValueError):
            bad.append(str(k))
            continue
        if math.isfinite(x) and len(out) < MAX_DEBUG:
            out[str(k)[:40]] = x
    return out, bad


def draw_segments(lines, ref_pose):
    """control's self.draw -> ([(carla.Location a, b, thickness, carla.Color)], segments over the
    limit). lines: [{"points": [[x, y], ...] (m, ego frame: x forward, y left, origin at the
    reference point), "color": [r, g, b] (0~255, default white), "width": m (default 0.05)}, ...];
    one point only: a dot of that width (b is None). ref_pose: (x, y, z, yaw deg) of the
    reference point in CARLA's world."""
    if not isinstance(lines, (list, tuple)):
        raise RuntimeError("控制算法的 self.draw 应是一组线：[{\"points\": [[x, y], ...], \"color\": [r, g, b], \"width\": 0.05}, ...]")
    X, Y, Z, yaw = ref_pose
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    z_lift = Z + DRAW_LIFT_M
    Loc = carla.Location
    out, total = [], 0
    for i, ln in enumerate(lines, 1):
        try:
            pts = [(float(p[0]), float(p[1])) for p in ln["points"]]
            col_raw = ln.get("color", (255, 255, 255))
            col = tuple(int(max(0, min(255, v))) for v in col_raw)[:3]
            width = float(ln.get("width", 0.05))
            color = _COLOR_CACHE.get(col)
            if color is None:
                color = carla.Color(*col)
                if len(_COLOR_CACHE) < 256:
                    _COLOR_CACHE[col] = color
        except (TypeError, KeyError, IndexError, ValueError, AttributeError):
            raise RuntimeError("控制算法的 self.draw 第 %d 条线格式不对：要 {\"points\": [[x, y], ...], \"color\": [r, g, b], "
                               "\"width\": 0.05}（x 向前、y 向左，m）" % i)
        world = [Loc(X + c * x + s * y, Y + s * x - c * y, z_lift) for x, y in pts]  # y left -> CARLA y right
        for a, b in zip(world, world[1:]) if len(world) > 1 else [(world[0], None)] if world else []:
            total += 1
            if len(out) < MAX_DRAW_SEGMENTS:
                out.append((a, b, width, color))
    return out, (total if total > MAX_DRAW_SEGMENTS else 0)


def _inprocess_chrono_ok(d):
    """True when Chrono BMW can run directly in this Python (no subprocess/TCP IPC)."""
    if os.environ.get("CHRONO_FORCE_SUBPROCESS"):
        return False
    py = (d.get("carsim") or {}).get("chrono_python", "") or os.environ.get("CHRONO_PYTHON", "")
    if py:
        try:
            if os.path.realpath(py) != os.path.realpath(sys.executable):
                return False
        except OSError:
            return False
    return importlib.util.find_spec("pychrono") is not None


def check_run_files(d):
    """The files a CarSim run needs, checked before the world changes (a
    start that fails later has already respawned the ego)."""
    ses = _ses()
    _check_carsim = getattr(ses, "check_carsim", check_carsim)
    _carsim_remote = getattr(ses, "carsim_remote", carsim_remote)
    _chrono_local = getattr(ses, "chrono_local", chrono_local)
    if d["drive"]["dynamics"] != "cosim":
        return
    if d["run"]["driver"] == "custom":
        path = os.path.abspath(d["run"]["controller"]["path"])
        if not os.path.isfile(path):
            raise ValueError("控制算法文件不存在：%s" % path)
    if d["carsim"]["mock"]:
        return
    if d["carsim"].get("chrono"):  # the PyChrono BMW here: in-process when available, else local service
        if not _inprocess_chrono_ok(d):
            _chrono_local.link(d)
        return
    if d["carsim"].get("remote"):  # the .sim and python_carsim_env are on the Windows computer: its service checks them
        _carsim_remote.check(d)
    else:
        _check_carsim(d)


def make_env(d):
    """The run's CarSim: the mock, the CarSim service on the user's Windows
    computer (carsim.remote, carsim_remote.py), else CarSim on this one."""
    ses = _ses()
    _mock_env = getattr(ses, "mock_env", mock_env)
    _open_carsim = getattr(ses, "open_carsim", open_carsim)
    _check_carsim = getattr(ses, "check_carsim", check_carsim)
    _carsim_remote = getattr(ses, "carsim_remote", carsim_remote)
    _chrono_local = getattr(ses, "chrono_local", chrono_local)
    c = d["carsim"]
    if c["mock"]:
        return _mock_env(d)
    if c.get("chrono"):
        if _inprocess_chrono_ok(d):
            from chrono_bmw.chrono_carsim_env import ChronoCarSimEnv
            dur = float(d["sync"]["duration"])
            return ChronoCarSimEnv(c["export_names"], t_stop=dur + 1.0 if dur > 0 else 1e9, units=c["units"],
                                   init_speed=float(c.get("chrono_init_speed", 20.0)))
        return _carsim_remote.RemoteCarSimEnv(d, link=_chrono_local.link(d))
    if c.get("remote"):
        return _carsim_remote.RemoteCarSimEnv(d)
    return _open_carsim(*_check_carsim(d))


def make_driver(d, ex, n_imports=None, scene=None, output=None):
    ses = _ses()
    _load = getattr(ses, "load_controller", None)
    if _load is None:
        from controller_loader import load_controller as _load
    drv = d["run"]["driver"]
    if drv == "demo":
        return lambda obs, t: demo_driver(t)
    if drv == "custom":
        return _load(d, ex, n_imports, scene, output)
    raise ValueError("unknown CarSim driver '%s'" % drv)
