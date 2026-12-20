"""Run record directory creation, run.json serialization, and end-of-run summary helpers for session.py."""

import json
import os
import shutil
import sys
import time

import criteria as criteriamod
import disturb as disturbmod
import settings as st
from run_checks import params_for
from scene import kpi_text


def _ses_time():
    ses = sys.modules.get("session")
    return getattr(ses, "time", time)


def run_dir(log_path, stem):
    """A new folder for one run's record, <record dir>/<YYYYmmdd_HHMMSS>_<stem>,
    and the base name of its CSV files: "log" (log.csv, log_objects.csv,
    log_lane.csv). An older config's file name (cosim_log.csv) gives the
    record dir (its folder) and the base name (cosim_log)."""
    root, base = log_path, "log"
    if log_path.lower().endswith(".csv"):
        root, base = os.path.dirname(log_path), os.path.splitext(os.path.basename(log_path))[0]
    root = os.path.abspath(root or ".")
    if os.path.isfile(root):
        raise ValueError("运行记录目录 %s 是一个文件，不是目录（“驾驶模式”页）" % root)
    os.makedirs(root, exist_ok=True)
    name, n = _ses_time().strftime("%Y%m%d_%H%M%S") + "_" + stem, 1
    while True:  # two runs in the same second: _2, _3 ...
        path = os.path.join(root, name if n == 1 else "%s_%d" % (name, n))
        try:
            os.mkdir(path)
            return path, base
        except FileExistsError:
            n += 1


def _controller_file(d):
    """The algorithm file of a run (None when no algorithm of the user's drives)."""
    if d["drive"]["dynamics"] == "cosim" and d["run"]["driver"] == "custom":
        return os.path.abspath(d["run"]["controller"]["path"])
    return None


def _run_stem(d):
    """What drove the run, for its record folder: the algorithm file's name, else the driver."""
    ctrl = _controller_file(d)
    if ctrl:
        return os.path.splitext(os.path.basename(ctrl))[0]
    return d["run"]["driver"] if d["drive"]["dynamics"] == "cosim" else "carla_" + d["drive"]["carla_driver"]


def _units(d):
    """The CarSim export units the scene and the figures use."""
    return {**st.default_dict()["carsim"]["units"], **(d["carsim"].get("units") or {})}


def _write_json(path, obj):
    with open(path, "w", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=2, default=str)


def _run_json(ses, end=None, reason=None):
    """run.json: where and how the run went (end / reason None while it runs)."""
    d, kpi = ses.d, ses.kpi
    cosim = d["drive"]["dynamics"] == "cosim"
    sim = None
    if cosim and not d["carsim"]["mock"] and not d["carsim"].get("chrono"):  # remote: as its CarSim service found it
        sim = getattr(ses.env, "sim_path", None) if d["carsim"].get("remote") else os.path.abspath(d["carsim"]["sim_path"])
    name = getattr(getattr(ses.scene, "map", None), "name", None)
    return {"map": name.split("/")[-1] if isinstance(name, str) else None,
            "spawn_index": d["carla"]["spawn_index"],
            "traffic_seed": (getattr(ses, "run_meta", None) or {}).get("traffic_seed"),  # None: no traffic
            # world.fixed: the map, weather and traffic were rebuilt from the config before the run
            "world": d.get("world") if (d.get("world") or {}).get("fixed") else None,
            # 测试场景: the closures placed for this run and how many props each got (None: off)
            "scenario": (getattr(ses, "run_meta", None) or {}).get("scenario"),
            "dynamics": d["drive"]["dynamics"],
            "driver": d["run"]["driver"] if cosim else d["drive"]["carla_driver"],
            "controller": _controller_file(d),
            "params": params_for(d) or None,  # 算法参数 changed on the page (the file's copy has the old ones)
            # The modified CARLA's external-dynamics interface, else the stock-CARLA fallback.
            "external_api": bool(getattr(getattr(ses, "sync", None), "external_api", False)),
            "carsim_sim": sim,
            "carsim_mock": cosim and bool(d["carsim"]["mock"]),
            "carsim_chrono": cosim and not d["carsim"]["mock"] and bool(d["carsim"].get("chrono")),
            "t_start": kpi.t_start if kpi else None, "t_end": kpi.t_end if kpi else None,
            "end": end, "end_reason": reason,
            "kpi": kpi.result() if kpi and kpi.samples else None,
            # 通过标准 (criteria.py): at the end of the run
            "verdict": criteriamod.verdict(kpi.result() if kpi and kpi.samples else None, end, d.get("criteria"))
            if end is not None and kpi is not None else None,
            "units": _units(d),
            "disturb": disturbmod.config(d) if cosim and d["run"]["driver"] == "custom" else None,
            "no_render": bool(d["sync"].get("no_render"))}


def _record_start(ses):
    """What a run record keeps besides the CSV files: the run's config, a
    copy of the algorithm file it loaded and run.json (completed at the end)."""
    folder = ses.record_dir
    _write_json(os.path.join(folder, "config.json"), ses.d)
    ctrl = _controller_file(ses.d)
    if ctrl and os.path.isfile(ctrl):
        shutil.copy2(ctrl, folder)
    _write_json(os.path.join(folder, "run.json"), _run_json(ses))


def end_words(ses, end):
    """Why a run ended when the caller gives no reason (the command line)."""
    if end == "finished":
        if ses.end_reason:
            return ses.end_reason
        if getattr(ses, "n_frames", 0) > 0 and ses.frame >= ses.n_frames:
            return "达到设定的运行时长 %.0f s" % ses.d["sync"]["duration"]
        return "CarSim 到达 .sim 里设定的结束时间" if ses.d["drive"]["dynamics"] == "cosim" else "运行结束"
    return "运行出错" if end == "error" else "运行被停止"


def end_run(ses, end, reason, errors=()):
    """At the end of a run: run.json in its record folder (how it ended, the
    key figures). Returns what the output shows: {"record_dir", "errors",
    and "kpi" / "kpi_text" once there was a sample}."""
    out = {"record_dir": ses.record_dir, "errors": list(errors)}
    try:
        if ses.kpi is not None and ses.kpi.samples:
            out["kpi"] = ses.kpi.result()
            out["kpi_text"] = kpi_text(out["kpi"], _units(ses.d)["angle"])
        if ses.kpi is not None:  # 通过标准 (a run that measured its key figures)
            out["verdict"] = criteriamod.verdict(out.get("kpi"), end, ses.d.get("criteria"))
        if ses.record_dir:
            _write_json(os.path.join(ses.record_dir, "run.json"), _run_json(ses, end, reason))
    except Exception as e:  # e.g. the drive went away: the run is over anyway
        out["errors"].append("运行记录的 run.json 没能写入：%s: %s" % (type(e).__name__, e))
    return out
