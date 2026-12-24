"""Dynamic loading, output capture, traceback filtering, and browsing for user control algorithms."""

import ast
import contextlib
import importlib
import importlib.util
import inspect
import os
import sys
import threading
import time
import traceback

import disturb as disturbmod
from carsim_local import find_repo
from run_checks import apply_params, debug_values, params_for
from scene import ALWAYS_OBJECT_KEYS, EGO_KEYS, LANE_KEYS, OBJECT_KEYS

_HERE = os.path.dirname(os.path.abspath(__file__))
# Python's own library: a conda / Windows install may sit inside the algorithm's
# folder (e.g. the algorithm right in the home folder).
_PYLIB = tuple({os.path.normcase(os.path.join(os.path.abspath(p), ""))
                for p in (sys.prefix, sys.base_prefix, sys.exec_prefix, sys.base_exec_prefix)})
_START_PATH = set(sys.path)  # e.g. PYTHONPATH: never taken off sys.path again
_last_folder = None  # mirrored on session._last_folder when session is loaded


def _get_last_folder():
    ses = sys.modules.get("session")
    return ses._last_folder if ses is not None and hasattr(ses, "_last_folder") else _last_folder


def _set_last_folder(val):
    global _last_folder
    _last_folder = val
    ses = sys.modules.get("session")
    if ses is not None:
        ses._last_folder = val


def _own_file(f, folder):
    """Is file f the algorithm's own code in folder or a sub-folder? Not a
    library (a venv inside it) and not one of the backend's modules (the
    algorithm may sit next to them or at the repo root)."""
    if f.startswith("<"):  # <frozen importlib._bootstrap>, <string>
        return False
    f, top = os.path.normcase(os.path.abspath(f)), os.path.normcase(os.path.join(folder, ""))
    if not f.startswith(top) or f.startswith(_PYLIB) or os.path.dirname(f) == os.path.normcase(_HERE):
        return False
    parts = f[len(top):].split(os.sep)
    return "site-packages" not in parts and "dist-packages" not in parts


def _short(f, folder):
    f = os.path.abspath(f)
    return os.path.relpath(f, folder) if f.startswith(os.path.join(folder, "")) else os.path.basename(f)


def _where(frames, path):
    """'（mpc.py 第 57 行，由 my_ctrl.py 第 12 行调用）': the innermost line in the
    algorithm's own files and, when that is a helper module, the line of the
    algorithm file that led there. frames: (file, line), outermost first."""
    folder = os.path.dirname(path)
    mine = [(f, n) for f, n in frames if os.path.abspath(f) == path or _own_file(f, folder)]
    if not mine:
        return ""
    f, n = mine[-1]
    where = "%s 第 %d 行" % (_short(f, folder), n)
    top = next((m for g, m in reversed(mine) if os.path.abspath(g) == path), None)
    if os.path.abspath(f) != path and top is not None:
        where += "，由 %s 第 %d 行调用" % (os.path.basename(path), top)
    return "（%s）" % where


def _tb(e):
    return [(f.filename, f.lineno) for f in traceback.extract_tb(e.__traceback__)]


def _user_error(what, e, path):
    """'控制算法出错：ValueError: boom（my_ctrl.py 第 12 行）': the user needs the
    lines of their own files, not the backend's."""
    msg, where = str(e), _where(_tb(e), path)
    if isinstance(e, SyntaxError) and e.lineno:  # possibly in a module the algorithm imports
        msg, where = e.msg, "（%s 第 %d 行）" % (_short(e.filename or path, os.path.dirname(path)), e.lineno)
    return "%s：%s: %s%s" % (what, type(e).__name__, msg, where)


def _own_trace(e, path):
    """The traceback of e in the algorithm's own files (and of the exceptions
    it came from), outermost first, for the 输出 page:

        出错位置（只列你的文件，外层在前）：
          my_ctrl.py 第 12 行 control：u = mpc.solve(x)
          mpc.py 第 2 行 solve：return 1.0 / x
        ZeroDivisionError: float division by zero

    Library and backend frames are left out; '' when no frame is the user's."""
    folder = os.path.dirname(path)

    def own(f):
        return os.path.abspath(f) == path or _own_file(f, folder)

    chain = [(e, "")]  # (exception, how it follows the one printed before it)
    while len(chain) < 5:
        x = chain[-1][0]
        if x.__cause__ is not None:
            nxt, how = x.__cause__, "上面的异常引起了下面的异常："
        elif x.__context__ is not None and not x.__suppress_context__:
            nxt, how = x.__context__, "处理上面的异常时又出错："
        else:
            break
        if any(nxt is c for c, _ in chain):
            break
        chain[-1] = (x, how)
        chain.append((nxt, ""))
    out = []
    for x, how in reversed(chain):  # the first cause first, like Python
        frames = [(f.filename, f.lineno, f.name, f.line) for f in traceback.extract_tb(x.__traceback__) if own(f.filename)]
        if isinstance(x, SyntaxError) and x.filename and x.lineno and own(x.filename):
            frames.append((x.filename, x.lineno, "", x.text))
        if not frames:
            continue
        if out and how:
            out.append(how)
        if len(frames) > 12:  # e.g. a RecursionError
            frames = frames[:3] + [len(frames) - 11] + frames[-8:]
        for fr in frames:
            if isinstance(fr, int):
                out.append("  ……（中间省略 %d 层）" % fr)
                continue
            f, n, name, text = fr
            out.append("  %s 第 %d 行%s：%s" % (_short(f, folder), n, " 模块顶层" if name == "<module>" else
                                                (" " + name if name else ""), (text or "").strip()[:200]))
        msg = str(x)
        out.append("%s: %s" % (type(x).__name__, msg[:500]) if msg else type(x).__name__)
    return "出错位置（只列你的文件，外层在前）：\n" + "\n".join(out) if out else ""


class _AlgoStream:
    """sys.stdout / sys.stderr while the algorithm runs (AlgoOutput): every
    write goes on to the real stream (backend.log); the algorithm thread's
    writes are also kept for the GUI. Anything else (encoding, fileno,
    isatty ...) is the real stream's. One pair for every run: a logging
    handler the algorithm made on its first run keeps writing into it."""
    real = None
    out = None  # the AlgoOutput capturing right now

    def __init__(self, i):
        self._i = i

    def write(self, s):
        if self.real is not None:
            self.real.write(s)
        out = self.out
        if out is not None and out._thread == threading.get_ident() and isinstance(s, str):
            out._feed(self._i, s)
        return len(s)

    def flush(self):
        if self.real is not None:
            self.real.flush()

    def __getattr__(self, name):
        return getattr(self.real, name)


_ALGO_STREAMS = (_AlgoStream(0), _AlgoStream(1))


class AlgoOutput:
    """What the user's algorithm prints (print(), sys.stderr, warnings) while
    it is loaded and while its control() runs, for the GUI's 输出 page, and
    the traceback of its own files when it raises. `with out:` around the
    algorithm's code swaps sys.stdout / sys.stderr for that time only, and
    keeps only the writes of the calling thread (not the backend's other
    threads); everything still reaches the real streams (backend.log). At
    most RATE lines a second are kept, then one '（省略 N 行）' line."""
    RATE = 20      # lines a second for the GUI
    PENDING = 200  # kept until take(): run_cosim.py never takes them
    MAX_LEN = 1000  # characters of one line
    clock = time.monotonic

    def __init__(self):
        self.path = ""  # the algorithm file (load_controller): the traceback shows its folder's frames
        self._part = ["", ""]  # a line not ended yet, per stream
        self._lines, self._n, self._skipped, self._window = [], 0, 0, None
        self._thread = self._saved = None

    def __enter__(self):
        self._saved = (sys.stdout, sys.stderr)
        for s, real in zip(_ALGO_STREAMS, self._saved):
            if real is not s:
                s.real = real
            s.out = self
        sys.stdout, sys.stderr = _ALGO_STREAMS
        self._thread = threading.get_ident()
        return self

    def __exit__(self, et, e, tb):
        self._thread = None
        for s in _ALGO_STREAMS:
            s.out = None
        sys.stdout, sys.stderr = self._saved
        for i, part in enumerate(self._part):  # print(..., end=""): shown now
            if part:
                self._part[i] = ""
                self._add(part)
        if e is not None and self.path:
            trace = _own_trace(e, self.path)
            if trace:
                self._lines.append(trace)  # not limited: the run stops with it
        return False

    def _feed(self, i, s):
        *done, part = (self._part[i] + s).split("\n")
        for line in done:
            self._add(line)
        self._part[i] = part[:self.MAX_LEN + 1]  # the rest of a very long line is not shown anyway

    def _add(self, line):
        now = self.clock()
        if self._window is None or now - self._window >= 1.0:
            self._roll(now)
        if self._n < self.RATE and len(self._lines) < self.PENDING:
            self._n += 1
            line = line.rstrip("\r").expandtabs(4)
            self._lines.append(line if len(line) <= self.MAX_LEN else line[:self.MAX_LEN] + " …")
        else:
            self._skipped += 1

    def _roll(self, now):
        if self._skipped and len(self._lines) < self.PENDING:
            self._lines.append("（省略 %d 行，全部输出见 backend.log）" % self._skipped)
            self._skipped = 0
        self._window, self._n = now, 0

    def take(self, end=False):
        """The lines to show since the last take; at the end of a run (end)
        also how many lines the limit left out."""
        if end or (self._skipped and self.clock() - self._window >= 1.0):
            self._roll(self.clock())  # at the end a new window: finish() gets its own 20 lines
        lines, self._lines = self._lines, []
        return lines


def _scene_miss(k, sel, rig=()):
    """Why the scene handed to control() has no key k: it is not ticked
    "给算法" on the 场景信息 page, or a ticked sensor is no enabled sensor of
    the rig (rig: the 传感器套件 sensors, if known). '' when k is no scene key."""
    sensors = sel.get("sensors") or ()
    if k == "lane" and not sel.get("lane"):
        return "“场景信息”页车道一栏没有勾选“给算法”的量"
    if k == "sensors":  # there only when a ticked sensor is an enabled one of the rig
        if not sensors:
            return "“场景信息”页没有勾选给算法的传感器"
        return "“场景信息”页勾选给算法的传感器（%s）在“传感器套件”里没有启用或已经删掉" % "、".join(sensors)
    if k in sensors:  # scene["sensors"] has every ticked sensor the rig has enabled
        return "这个传感器在“传感器套件”里没有启用或已经删掉"
    if any(s.get("name") == k for s in rig):
        return "没有在“场景信息”页给这个传感器勾选“给算法”"
    if k == "collisions" and sel.get("collision", "log") == "off":
        return "“场景信息”页碰撞选了“不检测”"
    for keys, ticked in ((EGO_KEYS, sel.get("ego") or ()), (LANE_KEYS, sel.get("lane") or ()),
                         (OBJECT_KEYS, list(ALWAYS_OBJECT_KEYS) + list(sel.get("objects") or ()))):
        if k in keys and k not in ticked:
            return "没有在“场景信息”页给它勾选“给算法”"
    return ""


def _name_clashes(path):
    """Modules of the algorithm's folder that its code imports under a name
    sys.modules already holds from another file (the backend's config.py,
    CARLA's agents package, the standard library): `import config` would
    silently return that one. Its code: the algorithm file and the files of
    the folder it imports, directly or through them (not every script lying
    in the folder). [(name, own file, the loaded file), ...]"""
    folder = os.path.dirname(path)
    taken = []
    for n in sorted(os.listdir(folder)):
        own = os.path.join(folder, n) if n.endswith(".py") else os.path.join(folder, n, "__init__.py")
        name = n[:-3] if n.endswith(".py") else n
        m = sys.modules.get(name)
        if m is None or not os.path.isfile(own):
            continue
        f = getattr(m, "__file__", None)
        if not (isinstance(f, str) and os.path.normcase(os.path.abspath(f)) == os.path.normcase(own)):
            taken.append((name, n if n.endswith(".py") else n + os.sep, f))
    if not taken:
        return []

    def files(base, name):  # module a.b.c under base: a/__init__.py, a/b/__init__.py, a/b/c.py
        out = []
        for part in name.split("."):
            base = os.path.join(base, part)
            f = next((g for g in (base + ".py", os.path.join(base, "__init__.py")) if os.path.isfile(g)), None)
            if f is None:
                break
            out.append(f)
        return out

    imported, todo, seen = set(), [path], set()
    while todo:
        f = todo.pop()
        if f in seen:
            continue
        seen.add(f)
        try:
            with open(f, "rb") as fh:
                tree = ast.parse(fh.read())
        except (OSError, SyntaxError, ValueError):
            continue  # a syntax error is reported by the import itself
        for node in ast.walk(tree):  # also imports inside functions
            mods = []
            if isinstance(node, ast.Import):
                imported.update(a.name.split(".")[0] for a in node.names)
                mods = [(folder, a.name) for a in node.names]
            elif isinstance(node, ast.ImportFrom):
                base = folder
                if node.level:  # from . import x: relative to the package of f
                    base = os.path.dirname(f)
                    for _ in range(node.level - 1):
                        base = os.path.dirname(base)
                elif node.module:
                    imported.add(node.module.split(".")[0])
                pre = node.module + "." if node.module else ""
                mods = ([(base, node.module)] if node.module else []) + \
                       [(base, pre + a.name) for a in node.names if a.name != "*"]  # a.name may be a module
            todo += [g for base, name in mods for g in files(base, name) if _own_file(g, folder)]
    return [t for t in taken if t[0] in imported]


def control_busy(driver):
    """While the user's control() (a load_controller() driver) runs: (since
    when, '（my_ctrl.py 第 42 行）' where it is now), else None. For the
    backend's "busy" heartbeat: a slow control() is not a hung CARLA."""
    running = getattr(driver, "running", None)
    if running is None:
        return None
    since, thread = running
    frame, stack = sys._current_frames().get(thread), []
    while frame is not None:
        stack.append((frame.f_code.co_filename, frame.f_lineno))
        frame = frame.f_back
    return since, _where(stack[::-1], driver.path)


def _wants_scene(fn):
    """control(exports, t, dt, scene): a 4th parameter (or *args) asks for the scene."""
    try:
        ps = list(inspect.signature(fn).parameters.values())
    except (TypeError, ValueError):
        return False
    if any(p.kind == p.VAR_POSITIONAL for p in ps):
        return True
    return len([p for p in ps if p.kind in (p.POSITIONAL_ONLY, p.POSITIONAL_OR_KEYWORD)]) >= 4


def load_controller(d, ex, n_imports=None, scene=None, output=None):
    """The user's control algorithm, loaded fresh from its file at every run
    start (edits apply on the next run). The entry is a class (instantiated,
    reset() called if present, then control() every frame) or a function:

        control(exports, t, dt) -> values for the CarSim imports, .sim order
        control(exports, t, dt, scene) -> the same, also given what is around
                                          the car (scene.py; scene() returns it)

    exports is {name: value} of every CarSim export, in CarSim units.
    finish(reason) of the instance (else of the module), if there is one,
    is the returned function's .finish: call_finish() calls it when the run
    ends. See controllers/example_controller.py. output: an AlgoOutput that
    gets what the algorithm prints (loading, reset(), every control() call,
    finish()) and its traceback. The returned driver's .ms is how long the
    last control() call took (ms).
    """
    c = d["run"]["controller"]
    path = os.path.abspath(c["path"])
    if not os.path.isfile(path):
        raise ValueError("控制算法文件不存在：%s" % path)
    # "Reloaded every run" also for the helper modules it imports from its
    # folder and sub-folders, and none of a previous algorithm folder's
    # modules (e.g. its utils.py) stays in the way.
    folder = os.path.dirname(path)
    last_folder = _get_last_folder()
    for old in {folder, last_folder} - {None}:
        for name, m in list(sys.modules.items()):
            f = getattr(m, "__file__", None)
            if isinstance(f, str) and _own_file(f, old):
                del sys.modules[name]
    # Let the algorithm import its neighbours (before anything else) and
    # python_carsim_env modules.
    if last_folder not in (None, folder) and last_folder not in _START_PATH and last_folder in sys.path:
        sys.path.remove(last_folder)
    _set_last_folder(folder)
    # (Remote: python_carsim_env is on the Windows computer, not here.)
    cs = d["carsim"]
    repo = None if cs.get("remote") else find_repo(cs.get("repo_path"), cs.get("sim_path"))
    if repo and repo not in sys.path:
        sys.path.insert(0, repo)
    if folder in sys.path:
        sys.path.remove(folder)
    sys.path.insert(0, folder)
    importlib.invalidate_caches()  # files added since the last run
    clash = _name_clashes(path)
    if clash:
        name, own, other = clash[0]
        raise RuntimeError("你的 %s 和后端已经加载的同名模块（%s）冲突：import %s 拿到的是那个模块，不是你的文件。"
                           "请把 %s 改个名字（import 语句一起改）" % (own, other or "Python 内置模块", name, own))
    spec = importlib.util.spec_from_file_location("user_controller", path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["user_controller"] = mod  # dataclasses & co. look the module up here
    entry = c.get("entry") or "Controller"
    cap = contextlib.nullcontext() if output is None else output
    if output is not None:
        output.path = path
    inst = None
    try:
        with cap:
            spec.loader.exec_module(mod)
            for line in apply_params(mod, params_for(d)):  # 算法参数 changed on the page
                print(line)
            obj = getattr(mod, entry, None)
            if obj is None:
                found = ["%s（%s）" % (n, "类" if isinstance(v, type) else "函数") for n, v in vars(mod).items()
                         if not n.startswith("_") and (n == "control" and callable(v) or
                                                       isinstance(v, type) and callable(getattr(v, "control", None)))]
                raise ValueError("%s 里没有找到 %s；%s" % (
                    os.path.basename(path), entry, "找到了：%s——把“入口”改成其中一个" % "、".join(found) if found
                    else "“入口”要填带 control() 方法的类名，或 control(exports, t, dt) 这样的函数名"))
            if isinstance(obj, type):
                inst = obj = obj()
                if hasattr(obj, "reset"):
                    obj.reset()
                obj = obj.control
            # A class: its finish method; a function entry: the module's finish().
            fin = getattr(inst, "finish", None) if inst is not None else getattr(mod, "finish", None)
    except SystemExit as e:  # e.g. argparse at module level: must not end the backend
        raise RuntimeError("控制算法 %s 在加载时调用了 sys.exit（常见原因：模块顶层用了 argparse）：%s%s"
                           % (os.path.basename(path), e, _where(_tb(e), path)))
    except ValueError as e:
        if "没有找到" in str(e):
            raise
        raise RuntimeError(_user_error("加载控制算法出错", e, path)) from e
    except Exception as e:
        raise RuntimeError(_user_error("加载控制算法出错", e, path)) from e
    dt = d["sync"]["frame_dt"]
    names = list(ex.index)
    with_scene = _wants_scene(obj)
    dist = disturbmod.config(d)
    dist = disturbmod.Disturb(dist, dt) if dist is not None else None  # 干扰: between the run and the algorithm

    def control(obs, t):
        exports = {n: ex.raw(obs, n) for n in names}
        control.running = (time.time(), threading.get_ident())  # for control_busy()
        try:
            sc = scene() if scene and with_scene else None
            if dist is not None:
                exports, sc = dist.sense(exports, sc)
            args = (exports, t, dt, sc) if with_scene else (exports, t, dt)
            with cap:
                t0 = time.perf_counter()
                out = obj(*args)
                control.ms = (time.perf_counter() - t0) * 1000.0  # the algorithm's own time (GUI: 算法耗时)
            # Lines to show in CARLA (self.draw, or a module-level draw for a function
            # entry): taken once, in the ego frame of this call (Session.step draws them).
            holder = inst if inst is not None else mod
            lines = getattr(holder, "draw", None)
            if lines is not None:
                control.draw = lines
                setattr(holder, "draw", None)
            # Values to plot and record (self.debug, or a module-level debug): the latest, kept.
            dbg = getattr(holder, "debug", None)
            if dbg is not None:
                control.debug, bad = debug_values(dbg)
                control.debug_bad.update(bad)
            # Optional structured VLA + Safety Shield HUD state for the GUI viewport overlay.
            vla = getattr(holder, "vla_hud", None)
            if isinstance(vla, dict):
                control.vla_hud = dict(vla)
        except KeyError as e:
            k = e.args[0] if len(e.args) == 1 and isinstance(e.args[0], str) else None
            no_export = "导出变量里没有 %r（导出变量在“CarSim 动力学”页设置，现有：%s）" % (
                k, "、".join(names[:12]) + (" ..." if len(names) > 12 else ""))
            why = _scene_miss(k, d.get("scene") or {}, (d.get("rig") or {}).get("sensors") or ()) \
                if with_scene and k is not None else ""
            if why:  # scene objects / lane only have the keys ticked for the algorithm
                hint = "——场景里没有 %r：%s" % (k, why)
                if k in EGO_KEYS and k not in exports:  # could also be meant as a CarSim export
                    hint += "；" + no_export
            else:
                hint = "——" + no_export if k is not None and k not in exports else ""
            raise RuntimeError(_user_error("控制算法出错", e, path) + hint) from e
        except SystemExit as e:  # sys.exit() / argparse in control(): must not end the backend
            raise RuntimeError("控制算法在 control() 里调用了 sys.exit(%s)%s"
                               % ("" if e.code is None else repr(e.code), _where(_tb(e), path))) from e
        except Exception as e:
            raise RuntimeError(_user_error("控制算法出错", e, path)) from e
        finally:
            control.running = None
        n = n_imports() if n_imports else None
        want = "按 .sim 里导入变量的顺序返回 %s 个数，例如 [油门, 制动, 方向盘角]" % (n or "若干")
        if out is None:
            raise RuntimeError("控制算法的 control() 返回了 None（是不是忘了 return？）；应%s" % want)
        if isinstance(out, (dict, str, bytes)):
            raise RuntimeError("控制算法的 control() 返回了 %s；应%s" % (type(out).__name__, want))
        try:
            vals = [float(v) for v in out]
        except (TypeError, ValueError):
            raise RuntimeError("控制算法的 control() 返回值不是一组数字：%s；应%s" % (repr(out)[:80], want))
        if n and len(vals) != n:
            # CarSim would silently fill missing imports with 0 (e.g. no steering).
            raise RuntimeError("控制算法返回了 %d 个值，但 .sim 里有 %d 个导入变量；应%s" % (len(vals), n, want))
        return dist.act(vals) if dist is not None else vals

    if callable(fin) and output is not None:
        user_finish = fin

        def fin(reason):  # what finish() prints, and its traceback, to the output like control()'s
            with cap:
                user_finish(reason)

    control.path, control.running, control.ms, control.draw = path, None, None, None
    control.debug, control.debug_bad = None, set()
    control.vla_hud = None
    control.disturb = dist
    control.finish = fin if callable(fin) else None
    return control


def controller_entries(path):
    """(first line of the docstring, entries, error) of an algorithm file, read
    with ast, never run: the entries are its classes with a control() method
    and a control() function, in file order."""
    try:
        with open(path, "rb") as f:
            tree = ast.parse(f.read(4 * 1024 * 1024), filename=path)
    except SyntaxError as e:
        return "", [], "第 %s 行有语法错误：%s" % (e.lineno, e.msg)
    except (OSError, ValueError) as e:  # unreadable, NUL bytes
        return "", [], str(e)
    doc = (ast.get_docstring(tree) or "").strip().splitlines()
    entries = []
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and any(
                isinstance(b, (ast.FunctionDef, ast.AsyncFunctionDef)) and b.name == "control" for b in node.body):
            entries.append(node.name)
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name == "control":
            entries.append("control")
    return (doc[0].strip() if doc else ""), entries, ""


def browse_controllers(path="", base=None):
    """The GUI's “浏览…” for the control algorithm (a GUI on another computer
    cannot open a dialog here): the folder path (or a file's folder) with its
    sub-folders and .py files. Relative paths from base (the bridge directory,
    where runs resolve them); empty, or not there: base/controllers. Each file
    comes with the path to write into the config (relative inside base, "/"
    separators, else absolute) and controller_entries()."""
    base = os.path.abspath(base or os.getcwd())

    def shown(p):
        rel = os.path.relpath(p, base)
        return p if rel == ".." or rel.startswith(".." + os.sep) else rel.replace(os.sep, "/")

    home = os.path.join(base, "controllers")
    target = os.path.abspath(os.path.join(base, path)) if path else home
    note = ""
    if os.path.isfile(target):
        target = os.path.dirname(target)
    elif not os.path.isdir(target):
        note = "%s 不存在，显示的是 %s" % (path, shown(home) if os.path.isdir(home) else base)
        target = home if os.path.isdir(home) else base
    try:
        names = sorted(os.listdir(target), key=str.lower)
    except OSError as e:
        raise RuntimeError("打不开文件夹 %s：%s" % (target, e.strerror or e))
    dirs, files = [], []
    for n in names:
        p = os.path.join(target, n)
        if n.startswith(".") or n == "__pycache__":
            continue
        if os.path.isdir(p):
            dirs.append(n)
        elif n.endswith(".py") and os.path.isfile(p) and len(files) < 300:
            doc, entries, err = controller_entries(p)
            files.append({"name": n, "path": shown(p), "doc": doc, "entries": entries, "error": err})
    parent = os.path.dirname(target)
    return {"folder": target, "shown": shown(target) if target != base else ".", "base": base,
            "parent": parent if parent != target else None, "dirs": dirs[:300], "files": files, "note": note}


def call_finish(driver, reason):
    """The algorithm's finish(reason), once, when the run ends. Its error is
    returned for the output, never raised: the run is over and everything
    after it must still close. [] without a finish()."""
    fin = getattr(driver, "finish", None)
    if fin is None:
        return []
    driver.finish = None
    if getattr(driver, "running", None) is not None:
        # control() has not returned (another thread: the backend exiting):
        # the algorithm's code is not called twice at the same time.
        return ["控制算法的 control() 没有返回，没有调用 finish()"]
    driver.running = (time.time(), threading.get_ident())  # for control_busy(): a slow finish() is the algorithm's
    try:
        fin(reason)
    except (Exception, SystemExit) as e:  # sys.exit() in finish() must not end the backend either
        return [_user_error("控制算法的 finish() 出错", e, driver.path)]
    except KeyboardInterrupt:  # Ctrl+C again on the command line: the rest of the run's end still runs
        return ["控制算法的 finish() 被 Ctrl+C 中断"]
    finally:
        driver.running = None
    return []
