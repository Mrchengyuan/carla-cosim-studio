"""One co-simulation run, stepped frame by frame.

Shared by run_cosim.py (CLI loop) and backend_server.py (GUI backend), so
both run exactly the same code path.
"""

import importlib.util  # noqa: F401
import math
import os
import shutil
import sys
import time

import carla

import carsim_remote  # noqa: F401
import chrono_local  # noqa: F401
import criteria as criteriamod  # noqa: F401
import disturb as disturbmod  # noqa: F401
import rig as rigmod
import scenario as scenariomod  # noqa: F401
import settings as st
from bridge import REQUIRED_EXPORTS, CarlaVehicleSync, ExportCheck, front_axle_local  # noqa: F401
# CarSim on this computer, shared with the CarSim service (remote mode). Called
# through this module's names: the tests replace them here.
from carsim_local import (_VS_API, RemoteCarSimError, _carsim_module, _reset_failed, _vs_error,  # noqa: F401
                          check_carsim, find_repo, mock_env, open_carsim, reset_env)
from collector import DISK_RESERVE_GB
from controller_loader import (AlgoOutput, _AlgoStream, _HERE, _PYLIB, _START_PATH, _name_clashes,  # noqa: F401
                               _own_file, _own_trace, _scene_miss, _short, _tb, _user_error, _wants_scene, _where,
                               browse_controllers, call_finish, control_busy, controller_entries, load_controller)
from drivers import ManualDriver, RouteFollower
from run_checks import (DRAW_LIFT_M, MAX_DEBUG, MAX_DRAW_SEGMENTS, MAX_FRAME_DT, PARAM_NAME,  # noqa: F401
                        _inprocess_chrono_ok, algorithm_frame_dt, apply_params, check_run_config, check_run_files,
                        check_scenario, controller_params, debug_values, demo_driver, draw_segments, make_driver,
                        make_env, params_for)
from run_record import (_controller_file, _record_start, _run_json, _run_stem, _units, _write_json,  # noqa: F401
                        end_run, end_words, run_dir)
from scene import (ALWAYS_OBJECT_KEYS, EGO_KEYS, LANE_KEYS, OBJECT_KEYS, Recorder, RunKpi, SceneProvider,  # noqa: F401
                   gui_view, kpi_text)

_last_folder = None  # the algorithm folder of the previous load (synced by controller_loader)

# An IMU for the algorithm or the dataset on stock CARLA (compatibility mode).
IMU_STOCK_WARNING = ("原版 CARLA（兼容模式）下 IMU 的陀螺仪 gyro 读数恒为 0（车是按 CarSim 的位姿直接摆放的，没有物理角速度），"
                     "加速度计 accel 是摆放位置的差分、噪声较大；算法需要角速度、加速度时请用 CarSim 的导出变量 "
                     "AVx / AVy / AVz、Ax / Ay，要真实的 IMU 读数请用改版 CARLA")


def start_scene(ses, anchor, ref_local=None, t=0.0, ego_velocity=None):
    """The SceneProvider and the run record of a session, then the run's first
    tick: step 0 (time t) is the first scene the algorithm gets and the first
    sample of the records. The rig sensors run when the algorithm asked for
    some of them or data is being collected (one set for both). Returns the
    telemetry fields of step 0 (scene_step)."""
    d = ses.d
    rp = d["sync"]["reference_point"]
    if ref_local is None:
        ref_local = front_axle_local(ses.vehicle) if rp == "front_axle" else [float(v) for v in rp]
    ref = [float(v) for v in ref_local]
    rig = d["rig"]["sensors"] or rigmod.build_preset(d["rig"]["preset"], rigmod.spec_of(ses.vehicle), ref)
    if d["rig"]["sensors"] and d["rig"].get("frame") == "carla":  # an older config: car centre, y right
        rig = [rigmod.to_carsim(s, ref) for s in rig]
    rig = [c for c in rig if c.get("enabled", True)]
    wanted = set(d["scene"].get("sensors") or [])
    sensors = rig if d["collect"].get("enabled") else [c for c in rig if c["name"] in wanted]
    sp = SceneProvider(ses.world, ses.vehicle, d, anchor, ref_local, sensors)
    try:
        sp.start()
    except BaseException:
        sp.stop()
        raise
    ses.scene = sp
    ses._sample_every = st.sample_every(d)
    ses.kpi = RunKpi(ses._sample_every * float(d["sync"]["frame_dt"]), d["scene"].get("collision", "log") != "off",
                     _units(d)["angle"], _units(d)["speed"])
    if d["run"]["log_path"]:
        # Every run a folder of its own: the CSV files, config.json, the algorithm file, run.json.
        ses.record_dir, base = run_dir(d["run"]["log_path"], _run_stem(d))
        try:
            ses.recorder = Recorder(Recorder.run_paths(os.path.join(ses.record_dir, base + ".csv")), sp.s,
                                    ses.export_names(), ses.n_actions(), min_free_gb=DISK_RESERVE_GB)
            _record_start(ses)
        except BaseException:
            if ses.recorder is not None:
                ses.recorder.close()
                ses.recorder = None
            shutil.rmtree(ses.record_dir, ignore_errors=True)  # made just now, for this run
            ses.record_dir = None
            raise
    # Sensors spawned before a tick deliver that frame: the first scene has their data.
    return scene_step(ses, world_tick(ses), t, ego_velocity)


def world_tick(ses):
    """world.tick(), the 测试场景's moving actors placed for that frame first (ses.pre_tick)."""
    hook = getattr(ses, "pre_tick", None)
    if hook is not None:
        hook()
    return ses.world.tick()


def scene_step(ses, world_frame, t, ego_velocity=None, emit_gui=True):
    """After a tick: update the scene, record a sample, handle contacts.
    Samples are every N run steps from step 0 (t0, t0 + N dt, ...), like
    CarSim's output interval; world_frame is CARLA's own counter (not tied to
    the run) and only names them. Returns telemetry fields."""
    # The moving actors' real velocities (placed each frame: stock CARLA reads 0 for them).
    ses.scene.velocity_overrides = getattr(ses, "velocity_overrides", None) or {}
    scene = ses.scene.update(world_frame, t, ego_velocity)
    every = getattr(ses, "_sample_every", None) or st.sample_every(ses.d)
    warning = ""
    sample = ses.frame % every == 0  # the data collector samples the same steps
    exports = ses.exports() if sample else None
    if ses.recorder is not None and sample:
        dbg = getattr(ses, "last_debug", None)
        ses.recorder.write(ses.scene.record_view(), exports, ses.last_action, dbg)
        if ses.recorder.debug_new - getattr(ses, "_debug_new_told", set()):
            ses._debug_new_told = set(ses.recorder.debug_new)
            warning = "控制算法 self.debug 里后来才有的 %s 不写进 log_debug.csv（列在第一次给出时定下）" % "、".join(
                sorted(ses.recorder.debug_new))
        if ses.recorder.stopped:  # the disk is (nearly) full: the run goes on without its record
            warning, ses.recorder = ses.recorder.stopped, None
    new = [c for c in scene["collisions"] if c["new"]]
    policy = ses.d["scene"].get("collision", "log")
    if policy == "off":
        new = []
    elif new and policy == "stop" and not ses.end_reason:
        c = new[0]
        ses.end_reason = "碰撞：撞到 %s（id %s）" % (c["model"], c["id"])
    kpi = getattr(ses, "kpi", None)
    if kpi is not None:
        kpi.step(t, new)
        if sample:
            kpi.sample(scene, exports)
    if emit_gui:
        gv = gui_view(scene, ses.scene._ego_box)
        if policy == "off":
            gv["collisions"] = []  # not checked: nothing to show either
        out = {"scene": gv, "collisions": new}
        ex_tel = exports if exports is not None else ses.exports()
        if ex_tel:
            out["exports"] = {k: float(v) for k, v in ex_tel.items()
                              if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)}
    else:
        out = {"collisions": new}
    if warning:
        out["warning"] = warning  # for the log, once
    return out


class WallClock:
    """Wall time of a run without its pauses, for the real-time factor."""

    def __init__(self):
        self._t0, self._paused_at = time.perf_counter(), None

    def pause(self):
        if self._paused_at is None:
            self._paused_at = time.perf_counter()

    def resume(self):
        if self._paused_at is not None:
            self._t0 += time.perf_counter() - self._paused_at
            self._paused_at = None

    def elapsed(self):
        return (time.perf_counter() if self._paused_at is None else self._paused_at) - self._t0


class CoSimSession:
    """Lock-step CarSim + CARLA run for one already-spawned vehicle."""

    def __init__(self, world, vehicle, anchor, d):
        self.world, self.vehicle, self.anchor, self.d = world, vehicle, anchor, d
        self.env = self.sync = self.driver = None
        self.recorder = self.record_dir = self.kpi = None
        self.run_meta = {}       # for run.json: {"traffic_seed"} (the backend)
        self._original_settings = None
        self.frame = 0
        self.done = False
        self.scene = None
        self.end_reason = ""
        self.last_action = None  # what control() returned last (CarSim imports)
        self.state = None        # the SyncedState of the current step
        self.algo_out = AlgoOutput()  # what the user's algorithm prints, for the GUI
        # How long the user's control() took: calls, sum, longest and its t (ms, s).
        self.ctrl_n, self.ctrl_ms_sum, self.ctrl_ms_max, self.ctrl_ms_max_t = 0, 0.0, 0.0, 0.0
        self._draw_ver = 0
        self._paint_ver = -1
        self._paint_age = 0

    # --------------------------------------------------------------- lifecycle
    def start(self):
        d, w = self.d, self.world
        # CarSim first: its t_step sets the frame period everything below uses.
        self.env = make_env(d)
        self.obs = reset_env(self.env)
        # The .sim defines how many exports / imports there are, in which order.
        n_exp, n_imp = self.env.config.get("n_export"), self.env.config.get("n_import")
        names = d["carsim"]["export_names"]
        if n_exp and len(names) != int(n_exp):
            raise RuntimeError("导出变量个数不一致：界面里列了 %d 个，.sim 里有 %d 个。顺序和个数必须与 .sim 的导出变量一致"
                               "（“CarSim 动力学”页），否则位姿会用错变量" % (len(names), int(n_exp)))
        if d["run"]["driver"] != "custom" and n_imp and int(n_imp) != 3:
            raise RuntimeError("测试用驾驶方式只给 3 个导入变量（油门、制动、方向盘角），.sim 里有 %d 个；"
                               "请用你自己的控制算法按 .sim 的导入顺序返回" % int(n_imp))
        self._check_exports(self.obs, at_start=True)
        t_step = float(self.env.config["t_step"])
        if not t_step > 0:
            raise RuntimeError("CarSim 给出的 t_step = %r，无法运行" % t_step)
        frame_dt = d["sync"]["frame_dt"]
        self.inner = max(1, int(round(frame_dt / t_step)))
        # Never past CARLA's longest frame (run_cosim and the backend refuse a longer frame_dt first).
        self.inner = min(self.inner, max(1, int((MAX_FRAME_DT + 1e-9) / t_step)))
        if abs(self.inner * t_step - frame_dt) > 1e-9:
            # CarSim advances whole t_steps: CARLA's frame, the controller's dt
            # and the frame count all use that period, so the clocks agree.
            frame_dt = d["sync"]["frame_dt"] = round(self.inner * t_step, 12)
        self._original_settings = w.get_settings()
        s = w.get_settings()
        s.synchronous_mode = True
        s.fixed_delta_seconds = frame_dt
        w.apply_settings(s)

        ext = d["sync"]["use_external_api"]
        self.sync = CarlaVehicleSync(
            w, self.vehicle, self.anchor,
            use_external_api=None if ext == "auto" else bool(ext),
            settings=st.to_bridge_cfg(d))
        drv = d["run"]["driver"]
        self.command_driver = None
        self._speed = 0.0
        if drv in ("route", "manual"):
            dr = d["drive"]
            if drv == "manual":  # the route is planned below, from CarSim's t0 pose
                self.command_driver = ManualDriver()
            sw_max = float(d["sync"]["steering_wheel_max_deg"])
            scale = float(dr.get("brake_scale", 1.0))
            self.driver = lambda obs, t: self.command_driver.step(
                self.vehicle, self._speed, frame_dt).to_carsim(sw_max, scale)
        else:
            self.driver = make_driver(d, self.sync.ex, lambda: self.env.config.get("n_import"),
                                      lambda: self.scene.view(), self.algo_out)
        folder = os.path.dirname(getattr(self.driver, "path", ""))
        if folder:  # make_env put python_carsim_env first: the algorithm's own modules go before it again
            if folder in sys.path:
                sys.path.remove(folder)
            sys.path.insert(0, folder)
        # CarSim's origin is the spawn point: a .sim that starts elsewhere (e.g.
        # at a road station) puts the car that far from the spawn point.
        ex = self.sync.ex
        x0, y0, yaw0 = ex.raw(self.obs, "Xo"), ex.raw(self.obs, "Yo"), ex.angle(self.obs, "Yaw")
        self.warnings = []
        dist, dyaw = math.hypot(x0, y0), abs((yaw0 + 180.0) % 360.0 - 180.0)
        off = (["车会从离出生点 %.1f m 的地方出发" % dist] if dist > 5.0 else []) + \
              (["车头方向与出生点方向差 %.0f°" % dyaw] if dyaw > 10.0 else [])
        if off:
            self.warnings.append("CarSim 的初始位姿不在原点（Xo = %.1f m，Yo = %.1f m，Yaw = %.1f°）：CarSim 原点放在出生点上、"
                                 "x 轴沿出生点方向，%s。想从出生点沿出生点方向出发，把 .sim 里的初始位置和航向设为 0，"
                                 "或换一个出生点" % (x0, y0, yaw0, "，".join(off)))
        # Put the car at CarSim's t0 pose (relative to its origin, the spawn
        # point) before the first control() call, so its scene shows the real start.
        self.state = self.sync.sync(self.obs, self.env.t_current, frame_dt)
        t0 = self.env.t_current
        tel0 = start_scene(self, self.anchor, self.sync.ref_local, t0, self.state.velocity)
        if not self.sync.external_api and any(c.get("type") == "imu" for c in getattr(self.scene, "sensor_cfgs", ())):
            # Stock CARLA: the car is placed with physics off, CARLA's IMU has no angular velocity.
            self.warnings.append(IMU_STOCK_WARNING)
        if drv == "route":  # from where the car is now (CarSim's t0 pose), not from the spawn point
            dest = int(d["drive"].get("destination_index", -1))
            pts = w.get_map().get_spawn_points()
            self.command_driver = RouteFollower(
                w, self.vehicle, d["drive"]["target_speed_kmh"],
                destination=pts[dest].location if 0 <= dest < len(pts) else None)
        # duration <= 0: run until stopped (or until CarSim reaches t_stop).
        self.n_frames = max(1, int(round(d["sync"]["duration"] / frame_dt))) if d["sync"]["duration"] > 0 else 0
        self._t0 = self.env.t_current  # t_start of the .sim, not always 0
        # Only the count is known to match the .sim: warn when the values do
        # not look like the named variables (now, and once the car moves).
        # Height mode "ground" puts the car on the CARLA road: Zo is not checked.
        bb = self.vehicle.bounding_box
        z0 = float(self.sync.ref_local[2]) - (bb.location.z - bb.extent.z)
        self.export_check = ExportCheck(self.sync.ex, self.sync.wheel_radius_m,
                                        None if d["sync"]["z_mode"] == "ground" else z0)
        self.warnings += self.export_check(self.obs)
        self.clock = WallClock()
        self.done = bool(self.end_reason)  # e.g. touching something at t0 with "stop on collision": no step past it
        return {"external_api": self.sync.external_api, "server_api": self.sync.server_api,
                "reference_point": [round(float(x), 3) for x in self.sync.ref_local],
                "t_step": t_step, "inner_steps": self.inner, "frame_dt": frame_dt,
                "t_stop": float(self.env.config.get("t_stop") or 0.0), "mock": bool(d["carsim"]["mock"]),
                "chrono": not d["carsim"]["mock"] and bool(d["carsim"].get("chrono")),
                "warnings": self.warnings, "t": t0, "collisions": tel0["collisions"], "warning": tel0.get("warning", ""),
                "record_dir": self.record_dir}

    def stop(self, release_vehicle=True, end="stopped", reason=""):
        """Best effort: one failing step (CarSim or CARLA gone) must not skip the rest.
        end: "finished" / "stopped" / "error", reason: why (end_words() when
        not given). The algorithm's finish(reason) comes last, before the
        record's files close: a slow finish() cut short (the GUI closed) must
        not cost the record (on disk, run.json complete) or leave the CARLA
        side running. Returns end_run()."""
        def step(fn):
            try:
                fn()
            except Exception as e:
                print("CoSimSession.stop: %s" % e, flush=True)

        reason = reason or end_words(self, end)
        if self.recorder is not None:
            step(self.recorder.flush)
        out = end_run(self, end, reason)
        if self.env is not None:
            step(self.env.close)
        if self.scene is not None:
            step(self.scene.stop)
        if release_vehicle and self.sync is not None:
            step(self.sync.release)
        if self._original_settings is not None:
            orig, self._original_settings = self._original_settings, None
            step(lambda: self.world.apply_settings(orig))
        try:
            out["errors"][:0] = call_finish(self.driver, reason)
        finally:
            if self.recorder is not None:
                step(self.recorder.close)
                self.recorder = None
        return out

    # -------------------------------------------------------------------- step
    def step(self, emit_gui=True):
        """Advance one CARLA frame. Returns a telemetry dict."""
        env, frame_dt = self.env, self.d["sync"]["frame_dt"]
        action = self.driver(self.obs, env.t_current)
        ms = getattr(self.driver, "ms", None)  # the user's control() only, not the test drivers
        if ms is not None:
            self.ctrl_n += 1
            self.ctrl_ms_sum += ms
            if ms >= self.ctrl_ms_max:
                self.ctrl_ms_max, self.ctrl_ms_max_t = ms, env.t_current
        if not all(math.isfinite(a) for a in action):
            raise RuntimeError("控制算法输出了无效数值（NaN / 无穷大）：%s" % list(action))
        self.last_action = [float(a) for a in action]
        draw_warn = self._take_draw()
        self.last_debug = getattr(self.driver, "debug", None)
        self.last_vla = getattr(self.driver, "vla_hud", None)
        bad = getattr(self.driver, "debug_bad", set()) - getattr(self, "_debug_told", set())
        if bad:
            self._debug_told = getattr(self, "_debug_told", set()) | bad
            draw_warn = draw_warn + ["控制算法 self.debug 里的 %s 不是数字：不画、不记录" % "、".join(sorted(bad))]
        draw_tel, self._draw_tel = getattr(self, "_draw_tel", None), None
        prev, t_prev = self.obs, env.t_current
        self.obs, _, done, info = env.control_step(action, self.inner)
        # A non-zero return without a model stop is an error, with or without a message.
        if info.get("error") or (info.get("return_code") and "end_reason" not in info):
            raise RuntimeError("CarSim 报错（t = %.2f s）：%s" % (env.t_current, info.get("error") or "求解器没有给出错误信息"))
        self._check_exports(self.obs)
        if done and info.get("end_reason") and not self.end_reason:
            # CarSim also returns "stop" at TSTOP: only earlier is a stop of the model's own.
            t_stop, t_step = float(env.config.get("t_stop") or 0.0), float(env.config["t_step"])
            if not t_stop > 0 or env.t_current < t_stop - 1.5 * t_step:
                self.end_reason = "CarSim 模型请求停止（.sim 里的事件 / 停止条件），t = %.2f s，.sim 结束时间 %.2f s" % (
                    env.t_current, t_stop)
        warnings = []
        if not self.export_check.done and env.t_current - self._t0 >= 1.0:
            warnings = self.export_check(self.obs, prev, env.t_current - t_prev)
        state = self.state = self.sync.sync(self.obs, env.t_current, frame_dt)
        draw_n = self._paint(frame_dt)
        world_frame = world_tick(self)
        self.frame += 1
        # CarSim's velocity: the original CARLA reports 0 for the teleported car.
        scene_tel = scene_step(self, world_frame, env.t_current, state.velocity, emit_gui=emit_gui)
        v = state.velocity
        self._speed = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)

        # Reuse the exact transform pushed to CARLA (saves one get_transform RPC per frame).
        snap = getattr(state, "transform", None)
        if snap is None or not hasattr(snap, "location"):
            snap = self.vehicle.get_transform()
        self.done = bool(done) or (self.n_frames > 0 and self.frame >= self.n_frames) or bool(self.end_reason)
        if self.done and not emit_gui and "scene" not in scene_tel and self.scene is not None and self.scene.latest is not None:
            gv = gui_view(self.scene.latest, self.scene._ego_box)
            if self.d["scene"].get("collision", "log") == "off":
                gv["collisions"] = []
            scene_tel["scene"] = gv
        wall = self.clock.elapsed()
        return {**scene_tel,
                "t": env.t_current,
                "frame": self.frame,
                "n_frames": self.n_frames,
                "rt_factor": (env.t_current - self._t0) / wall if wall > 0 else 0.0,
                "speed_kmh": self._speed * 3.6,
                "location": [snap.location.x, snap.location.y, snap.location.z],
                "rotation": [snap.rotation.pitch, snap.rotation.yaw, snap.rotation.roll],
                "wheel_steer": list(state.wheel_steer),
                "wheel_rotation": list(state.wheel_rotation),
                "wheel_suspension_mm": [x * 1000.0 for x in state.wheel_suspension],
                "action": list(self.last_action),
                **({"ctrl_ms": ms, "ctrl_ms_max": self.ctrl_ms_max} if ms is not None else {}),
                **({"draw_n": draw_n} if draw_n else {}),
                **({"draw": draw_tel} if draw_tel is not None else {}),
                **({"debug": self.last_debug} if self.last_debug else {}),
                **({"vla": self.last_vla} if emit_gui and isinstance(self.last_vla, dict) else {}),
                "warnings": warnings + draw_warn,
                "world_frame": world_frame,
                "dynamics": "CarSim",
                "done": self.done,
                }

    def _take_draw(self):
        """The algorithm's new lines (control.draw), to CARLA world segments in
        the ego frame it computed them in: kept and drawn every frame until
        the next ones. Warnings for the output, once each."""
        new = getattr(self.driver, "draw", None)
        if new is None:
            return []
        self.driver.draw = None
        warn = []
        if self.d["collect"].get("enabled"):
            if not getattr(self, "_draw_told", False):
                self._draw_told = True
                warn.append("采集数据时不画控制算法的线（self.draw）：相机会把它们拍进图像")
            self._draw_segs = []
            self._draw_ver = getattr(self, "_draw_ver", 0) + 1
            return warn
        self._draw_segs, cut = draw_segments(new, self.scene.ref_pose)
        self._draw_ver = getattr(self, "_draw_ver", 0) + 1
        # The same lines for the GUI's 轨迹 tab, in the ego frame: sent once, with this step's telemetry.
        self._draw_tel = [{"points": [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in ln["points"]],
                           "color": [int(max(0, min(255, v))) for v in ln.get("color", (255, 255, 255))][:3],
                           "width": float(ln.get("width", 0.05))} for ln in new]
        if cut and not getattr(self, "_draw_cut_told", False):
            self._draw_cut_told = True
            warn.append("控制算法要画的线段太多（%d 段），只画前 %d 段" % (cut, MAX_DRAW_SEGMENTS))
        return warn

    def _paint(self, frame_dt):
        """Draws the kept segments for CARLA (unchanged segments refresh every 2 frames
        with 2.5*frame_dt lifetime to halve 3D debug RPCs without flicker)."""
        segs = getattr(self, "_draw_segs", None)
        if not segs:
            return 0
        ver = getattr(self, "_draw_ver", 0)
        if ver == getattr(self, "_paint_ver", -1) and getattr(self, "_paint_age", 0) < 1:
            self._paint_age += 1
            return len(segs)
        self._paint_ver, self._paint_age = ver, 0
        dbg, life = self.world.debug, 2.5 * frame_dt
        for a, b, w, c in segs:
            if b is None:  # a single point: a dot
                dbg.draw_point(a, size=w, color=c, life_time=life)
            else:
                dbg.draw_line(a, b, thickness=w, color=c, life_time=life)
        return len(segs)

    def _check_exports(self, obs, at_start=False):
        """Never hand NaN / inf to CARLA as a pose; stop with a clear reason."""
        bad = [n for n, v in zip(self.d["carsim"]["export_names"], obs) if not math.isfinite(float(v))]
        if bad and at_start:
            raise RuntimeError("CarSim 的初始状态里有无效数值（NaN / 无穷大）：%s。检查 .sim 的初始条件，"
                               "以及导出变量的顺序是否与 .sim 一致" % ", ".join(bad[:6]))
        if bad:
            raise RuntimeError("CarSim 输出了无效数值（NaN / 无穷大），仿真已停止：%s" % ", ".join(bad[:6]))

    def export_names(self):
        return list(self.d["carsim"]["export_names"])

    def exports(self):
        """CarSim exports of the current step, CarSim units."""
        ex = self.sync.ex
        return {n: ex.raw(self.obs, n) for n in ex.index}

    def n_actions(self):
        """How many values control() returns (the .sim's imports)."""
        return int(self.env.config.get("n_import") or 0)

    def ego_motion(self):
        """CarSim's velocity for ego/<frame>.json (CARLA world frame, m/s and
        deg/s, like get_velocity()): stock CARLA reads 0 for the teleported car."""
        v, w = self.state.velocity, self.state.angular_velocity
        return {"velocity": [v.x, v.y, v.z], "angular_velocity": [w.x, w.y, w.z]}


class CarlaDriveSession:
    """Same interface as CoSimSession, but CARLA PhysX drives the vehicle."""

    def __init__(self, world, vehicle, d, traffic_manager, anchor=None):
        self.world, self.vehicle, self.d, self.tm = world, vehicle, d, traffic_manager
        self.anchor = anchor  # the spawn point: CarSim's origin, also without CarSim
        self.frame = 0
        self.done = False
        self.command_driver = None
        self._original_settings = None
        self.scene = self.recorder = self.record_dir = self.kpi = None
        self.run_meta = {}       # for run.json: {"traffic_seed"} (the backend)
        self.end_reason = ""
        self.last_action = None  # no CarSim imports with CARLA dynamics

    def start(self):
        d, w = self.d, self.world
        dt = d["sync"]["frame_dt"]
        self._original_settings = w.get_settings()
        s = w.get_settings()
        s.synchronous_mode, s.fixed_delta_seconds = True, dt
        w.apply_settings(s)
        if self.tm is not None:  # only the autopilot needs the traffic manager
            self.tm.set_synchronous_mode(True)
        # Front wheel angles for the telemetry are computed the way PhysX does
        # (steer x max angle x speed curve for the inner wheel, Ackermann for
        # the outer one), not read with get_wheel_steer_angle(): that call
        # waits for the server holding the GIL (original carla package), which
        # deadlocks with the sensor callbacks of large live views.
        pc = self.vehicle.get_physics_control()
        self._steer_geo = None
        if len(pc.wheels) >= 4:
            inv = self.vehicle.get_transform().get_inverse_matrix()
            pos = [[sum(inv[r][k] * p[k] for k in range(4)) for r in range(2)]
                   for p in ([w.position.x / 100.0, w.position.y / 100.0, w.position.z / 100.0, 1.0] for w in pc.wheels[:4])]
            wheelbase = (pos[0][0] + pos[1][0]) / 2 - (pos[2][0] + pos[3][0]) / 2
            track = abs(pos[1][1] - pos[0][1])
            curve = sorted((p.x, p.y) for p in pc.steering_curve) or [(0.0, 1.0)]
            self._steer_geo = (pc.wheels[0].max_steer_angle, curve, wheelbase, track)
        tel0 = start_scene(self, self.anchor)  # t = 0, before any driver acts
        dr = d["drive"]
        self.mode = dr["carla_driver"]
        if self.mode == "autopilot":
            self.vehicle.set_autopilot(True, self.tm.get_port())
            self.tm.vehicle_percentage_speed_difference(self.vehicle, float(dr.get("tm_speed_diff_pct", 0.0)))
            self.tm.ignore_lights_percentage(self.vehicle, 100.0 if dr.get("tm_ignore_lights") else 0.0)
        elif self.mode == "route":
            dest = int(dr.get("destination_index", -1))
            pts = w.get_map().get_spawn_points()
            self.command_driver = RouteFollower(w, self.vehicle, dr["target_speed_kmh"],
                                                destination=pts[dest].location if 0 <= dest < len(pts) else None)
        else:
            self.command_driver = ManualDriver()
        self.n_frames = max(1, int(round(d["sync"]["duration"] / dt))) if d["sync"]["duration"] > 0 else 0
        self.clock = WallClock()
        self.done = bool(self.end_reason)  # step 0 already ended the run (collision stop)
        return {"external_api": False, "server_api": None, "reference_point": [0, 0, 0], "t_step": dt, "inner_steps": 1,
                "frame_dt": dt, "dynamics": "CARLA", "t": 0.0, "collisions": tel0["collisions"],
                "warning": tel0.get("warning", ""), "record_dir": self.record_dir}

    def _wheel_angles(self, steer, speed_kmh):
        """[FL, FR] steer angle, deg, + = right (as get_wheel_steer_angle)."""
        if self._steer_geo is None or abs(steer) < 1e-4:
            return [0.0, 0.0]
        max_deg, curve, wheelbase, track = self._steer_geo
        k = curve[-1][1]
        for (x0, y0), (x1, y1) in zip(curve, curve[1:]):
            if speed_kmh <= x1:
                k = y0 + (y1 - y0) * max(0.0, speed_kmh - x0) / max(1e-6, x1 - x0)
                break
        if speed_kmh <= curve[0][0]:
            k = curve[0][1]
        inner = min(abs(steer), 1.0) * max_deg * k
        outer = math.degrees(math.atan(wheelbase / (wheelbase / math.tan(math.radians(inner)) + track))) \
            if wheelbase > 0 and inner > 1e-3 else inner
        # Turning right: the right wheel is the inner one.
        return [outer, inner] if steer > 0 else [-inner, -outer]

    def stop(self, release_vehicle=True, end="stopped", reason=""):
        """Best effort like CoSimSession.stop (CARLA may be gone): run.json is
        completed anyway. end / reason as there; returns end_run()."""
        def step(fn):
            try:
                fn()
            except Exception as e:
                print("CarlaDriveSession.stop: %s" % e, flush=True)

        try:
            if getattr(self, "mode", None) == "autopilot":  # start() may have failed before setting it
                self.vehicle.set_autopilot(False, self.tm.get_port())
        except RuntimeError:
            pass
        if self.scene is not None:
            step(self.scene.stop)
        if self.recorder is not None:
            step(self.recorder.close)
            self.recorder = None
        if self._original_settings is not None:
            orig, self._original_settings = self._original_settings, None
            step(lambda: self.world.apply_settings(orig))
        return end_run(self, end, reason or end_words(self, end))

    def step(self, emit_gui=True):
        dt = self.d["sync"]["frame_dt"]
        v = self.vehicle.get_velocity()
        speed = math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
        if self.command_driver is not None:
            self.vehicle.apply_control(self.command_driver.step(self.vehicle, speed, dt).to_carla())
        world_frame = world_tick(self)
        self.frame += 1
        t = self.frame * dt
        scene_tel = scene_step(self, world_frame, t, emit_gui=emit_gui)
        snap = self.world.get_snapshot() if hasattr(self.world, "get_snapshot") else None
        es = snap.find(self.vehicle.id) if (snap is not None and hasattr(snap, "find")) else None
        tf = es.get_transform() if es is not None else self.vehicle.get_transform()
        c = self.vehicle.get_control()
        steer = self._wheel_angles(c.steer, speed * 3.6)
        self.done = (self.n_frames > 0 and self.frame >= self.n_frames) or bool(self.end_reason)
        if self.done and not emit_gui and "scene" not in scene_tel and self.scene is not None and self.scene.latest is not None:
            gv = gui_view(self.scene.latest, self.scene._ego_box)
            if self.d["scene"].get("collision", "log") == "off":
                gv["collisions"] = []
            scene_tel["scene"] = gv
        wall = self.clock.elapsed()
        red = False
        if emit_gui or self.done:
            try:
                red = self.vehicle.is_at_traffic_light() and \
                    self.vehicle.get_traffic_light_state() == carla.TrafficLightState.Red
            except RuntimeError:
                red = False
        return {**scene_tel, "t": t, "frame": self.frame, "n_frames": self.n_frames, "at_red_light": red,
                "rt_factor": t / wall if wall > 0 else 0.0, "speed_kmh": speed * 3.6,
                "location": [tf.location.x, tf.location.y, tf.location.z],
                "rotation": [tf.rotation.pitch, tf.rotation.yaw, tf.rotation.roll],
                "wheel_steer": steer + [0.0, 0.0], "wheel_rotation": [], "wheel_suspension_mm": [],
                "action": [c.throttle, c.brake, c.steer], "world_frame": world_frame,
                "dynamics": "CARLA", "done": self.done}

    def export_names(self):
        return []

    def exports(self):
        return {}

    def n_actions(self):
        return 0
