"""Live views, dataset browsing/export, rig helpers, runs/batch/templates, and file-thread IO commands for Backend."""

import base64
import math
import os
import shutil
import sys

import carla
import numpy as np

import batch_report
import collector as coll
import dataset as dsmod
import rig as rigmod
import runs as runsmod
import settings as st
import simcheck
import templates
import vehicle_ident
from backend_protocol import listeners
from bridge import anchor_frame, front_axle_local
from session import browse_controllers, controller_params
from views import encode_jpeg


def _bs():
    return sys.modules.get("backend_server") or sys.modules.get("__main__")


class _IoMixin:
    # ------------------------------------------------------------ live view
    def cmd_views_set(self, views):
        """Stream several sensors on the ego to the GUI at once (see views.py)."""
        w = self._need_world()
        if not self._alive(self.ego):
            raise RuntimeError("请先生成主车")
        return self.views.set(w, self.ego, list(views))

    def cmd_view_stop(self):
        self.views.stop()
        return True

    # ------------------------------------------------------------ datasets
    def _session(self, root):
        _dsmod = getattr(_bs(), "dsmod", dsmod)
        if self._ds is None or self._ds.root != os.path.abspath(root):
            self._ds = _dsmod.Session(root)
        return self._ds

    def cmd_dataset_list(self, out_dir="datasets"):
        return getattr(_bs(), "dsmod", dsmod).list_sessions(out_dir)

    def cmd_dataset_info(self, root):
        self._ds = None  # re-read: the session may have grown
        return self._session(root).summary()

    def cmd_dataset_frame(self, root, frame, sensor, max_w=960, boxes=True):
        _dsmod = getattr(_bs(), "dsmod", dsmod)
        img, info = _dsmod.render_frame(self._session(root), int(frame), sensor, int(max_w), bool(boxes))
        info.update({"w": int(img.shape[1]), "h": int(img.shape[0]), "sensor": sensor, "frame": int(frame)})
        if self.views.jpeg:  # a GUI at the other end of an SSH tunnel
            info["jpeg"] = encode_jpeg(img)
        else:
            info["rgb"] = base64.b64encode(np.ascontiguousarray(img).tobytes()).decode("ascii")
        return info

    def cmd_dataset_export(self, root, format="kitti", out="", camera=None, lidar=None, min_lidar_pts=1):
        if format not in ("kitti", "nuscenes"):
            raise ValueError("未知格式 %s" % format)
        out = out or os.path.abspath(root).rstrip("/") + "_" + format
        return dict(self.exporter.start(root, format, out, camera=camera, lidar=lidar, min_lidar_pts=min_lidar_pts), out=out)

    def cmd_dataset_delete(self, root):
        _dsmod = getattr(_bs(), "dsmod", dsmod)
        root = os.path.abspath(root)
        if not (os.path.isfile(os.path.join(root, "calib.json")) and os.path.isfile(os.path.join(root, "meta.json"))):
            raise RuntimeError("不是采集生成的数据集目录，拒绝删除：%s" % root)
        # (A collector stopping on the worker still writes its last frames.)
        if any(c is not None and os.path.abspath(getattr(c, "root", "")) == root
               for c in (self.collector, self._stopping_collector)):
            raise RuntimeError("这个数据集正在采集中")
        if self.exporter.busy() and self.exporter.root == root:
            raise RuntimeError("这个数据集正在导出，等导出结束再删除")
        size = _dsmod.dir_size(root)
        shutil.rmtree(root)
        if self._ds is not None and self._ds.root == root:
            self._ds = None
        self._log("已删除数据集 %s（%.1f MB）" % (root, size / 1e6))
        return {"deleted": root, "size_mb": size / 1e6}

    # ------------------------------------------------------------- rigs & tools
    def cmd_rig_presets(self):
        _rig = getattr(_bs(), "rigmod", rigmod)
        return [{"id": k, "name": v} for k, v in _rig.PRESETS.items()]

    def cmd_rig_build(self, preset, blueprint="", reference_point="front_axle"):
        """A preset fitted to the vehicle, in CarSim's vehicle frame."""
        _rig = getattr(_bs(), "rigmod", rigmod)
        spec = None
        if blueprint and self.world is not None:
            spec = self.spec_cache.get(blueprint) or self.cmd_vehicle_specs([blueprint]).get(blueprint)
        return _rig.build_preset(preset, spec, reference_point)

    def cmd_rig_to_carsim(self, sensors, blueprint="", reference_point="front_axle"):
        """Mounts of an older config (CARLA frame: car centre, y right) in CarSim's
        vehicle frame, with the measured front axle of the vehicle."""
        _rig = getattr(_bs(), "rigmod", rigmod)
        spec = None
        if blueprint and self.world is not None:
            spec = self.spec_cache.get(blueprint) or self.cmd_vehicle_specs([blueprint]).get(blueprint)
        ref = _rig.preset_reference(spec, reference_point)
        return [_rig.to_carsim(s, ref) for s in sensors]

    def cmd_rig_estimate(self, sensors, collect=None, frame_dt=0.1):
        _coll = getattr(_bs(), "coll", coll)
        _rig = getattr(_bs(), "rigmod", rigmod)
        cfg = dict(st.default_dict()["collect"])
        cfg.update(collect or {})
        cfg["frame_dt"] = float(frame_dt)
        cfg["capture_every"] = st.sample_every({"collect": cfg, "sync": {"frame_dt": frame_dt}})
        c = _coll.DataCollector(None, None, sensors, cfg)
        est = c.estimate()
        est["per_sensor"] = [{"name": s["name"], "mb_per_frame": _rig.bytes_per_frame(s, cfg["image_format"], cfg["frame_dt"]) / 1e6}
                             for s in c.sensor_cfgs]
        est["disk"] = _coll.disk_info(cfg["out_dir"])
        return est

    def cmd_disk_info(self, path="."):
        return getattr(_bs(), "coll", coll).disk_info(path)

    def cmd_path_status(self, paths=()):
        """The GUI's check or cross under a path field, for files on this
        machine when the GUI runs on another one (remote_backend): relative
        paths resolve like a run's (from the bridge directory, the working directory)."""
        out = {}
        for p in paths:
            r = os.path.abspath(p) if p else ""
            out[p] = {"resolved": r, "exists": os.path.exists(r), "is_file": os.path.isfile(r)}
        return out

    def cmd_controller_params(self, path):
        """The algorithm file's tunable constants (session.controller_params: read, never run)."""
        return controller_params(os.path.abspath(path))

    def cmd_batch_summary(self, dir, items):
        """批量测试: the batch's report (report.csv, report.md in its dir) from its runs' run.json."""
        return batch_report.summarize(dir, items)

    def cmd_replay_pose(self, folder, t):
        """运行对比's 在 CARLA 里看这一刻: the ego placed where a recorded run had it at time t
        (the run's CarSim frame at its spawn point, as the run itself did; physics off)."""
        if self.cosim_state in ("running", "paused"):
            raise RuntimeError("仿真运行中不能回放：先停止运行")
        w = self._need_world()
        _carla = getattr(_bs(), "carla", carla)
        cache = self._replay_cache.get(folder)
        if cache is None:
            track = runsmod.ego_track(folder)
            cmap = w.get_map()
            now = cmap.name.split("/")[-1]
            if track["map"] and track["map"] != now:
                raise RuntimeError("这次运行在地图 %s 上，当前是 %s：先在“地图与天气”页加载 %s" % (track["map"], now, track["map"]))
            pts = cmap.get_spawn_points()
            anchor = anchor_frame(cmap, pts[int(track["spawn_index"] or 0) % len(pts)])
            cache = self._replay_cache[folder] = (track, anchor)
            if len(self._replay_cache) > 4:
                self._replay_cache.pop(next(iter(self._replay_cache)))
        track, anchor = cache
        if not self._alive(self.ego):
            raise RuntimeError("还没有主车：先在“车辆与视角”页生成主车，再回放")
        t, X, Y, Z, yaw = runsmod.pose_at(track, float(t))
        R = anchor.R
        ref = np.asarray(anchor.origin) + R @ np.array([X, -Y, Z])       # the reference point, CARLA world
        anchor_yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        yaw_c = anchor_yaw - yaw                                          # CarSim yaw (left +) -> CARLA
        if self._replay_ref is None or self._replay_ref[0] != self.ego.id:
            self._replay_ref = (self.ego.id, front_axle_local(self.ego))
            self.ego.set_simulate_physics(False)  # held where it is put (the next run respawns the ego)
        loc = self._replay_ref[1]
        c, s = math.cos(math.radians(yaw_c)), math.sin(math.radians(yaw_c))
        centre = ref - np.array([c * loc[0] - s * loc[1], s * loc[0] + c * loc[1], loc[2]])
        self.ego.set_transform(_carla.Transform(_carla.Location(*map(float, centre)), _carla.Rotation(yaw=float(yaw_c))))
        return {"t": t}

    def cmd_runs_list(self, path=""):
        """The run records in a record dir (relative: the bridge dir), newest first (runs.list_runs)."""
        return runsmod.list_runs(path or "runs")

    def cmd_carla_port_ready(self, host="localhost", port=2000):
        """批量测试 after CARLA went away: is something listening on its port again? From the
        kernel's socket table (never by connecting: CARLA 0.9.16 crashes after a few hundred
        connections that close right away). {"listening": True / False, None = can't tell (another host)}."""
        if host not in ("localhost", "127.0.0.1", "::1"):
            return {"listening": None}
        _listeners = getattr(_bs(), "listeners", listeners)
        owners = _listeners(int(port), netstat=True)
        return {"listening": None if owners is None else bool(owners)}

    def cmd_check_sim(self, config=None):
        """检查 .sim: CarSim (or its stand-in) started once, its settings against the page's (simcheck.py)."""
        if self.cosim_state in ("running", "paused"):
            raise RuntimeError("仿真运行中不能检查：先停止运行")
        return simcheck.check(st.load_dict(None, config or {}))

    def cmd_templates_list(self):
        """文件 → 从模板新建: the templates (templates.py)."""
        return templates.listing()

    def cmd_template_config(self, id, current=None):
        """A template's config, this machine's settings of current (the open config) kept."""
        return templates.config(id, current)

    def cmd_vehicle_identify(self, folder, m, I, a, b, save_path=""):
        """车辆参数辨识 (vehicle_ident.py) from a run's record; save_path: also written as a KMPPI
        vehicle file (relative: to this folder)."""
        res = vehicle_ident.identify(folder, m, I, a, b)
        if save_path:
            res["saved"] = vehicle_ident.save(save_path, folder, m, I, a, b, res)
        return res

    def cmd_run_output(self, folder):
        """A run's 输出 (output.txt in its record folder) for the 运行对比 page."""
        return runsmod.run_output(folder)

    def cmd_run_series(self, folder, max_points=2000):
        """One run's time series for the GUI's comparison (runs.run_series)."""
        return runsmod.run_series(folder, int(max_points))

    def cmd_controller_browse(self, path=""):
        """The GUI's “浏览…” for the control algorithm when it runs on another
        computer (remote_backend): this machine's folders and .py files, each
        file with its entries and docstring (never run). See session.browse_controllers."""
        return browse_controllers(path)
