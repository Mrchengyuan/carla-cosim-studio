"""Co-simulation lifecycle, run output logging, world fixture, and stepping for Backend."""

import os
import sys
import time
import traceback

import carla

import collector as coll
import criteria
import rig as rigmod
import scenario as scenariomod
import settings as st
from backend_protocol import no_render_blocked
from scene import gui_view
from session import AlgoOutput, CarlaDriveSession, CoSimSession, check_run_config, check_run_files


def _bs():
    return sys.modules.get("backend_server") or sys.modules.get("__main__")


class _CoSimMixin:
    def _log(self, msg, level="info"):
        self.emit({"event": "log", "level": level, "msg": msg})
        self._run_out_add(msg, level)

    _OUT_TAGS = {"warn": "[警告] ", "error": "[错误] ", "algo": "[算法] "}

    def _close_run_out_fp(self):
        fp = getattr(self, "_run_out_fp", None)
        if fp is not None:
            self._run_out_fp = None
            try:
                fp.close()
            except OSError:
                pass

    def _run_out_add(self, msg, level="info", folder=None):
        """A line of the running run's 输出 into <record folder>/output.txt (kept in memory
        until the folder is there; folder: the run's, when the session no longer has it)."""
        if self._run_out is None:
            return
        line = "%s %s%s" % (time.strftime("%H:%M:%S"), self._OUT_TAGS.get(level, ""),
                            str(msg).rstrip("\n").replace("\n", "\n    "))  # a traceback: indented under its line
        with self._run_out_lock:
            out = self._run_out
            if out is None:
                return
            if isinstance(out, list):
                out.append(line)
                del out[:-5000]
                folder = folder or getattr(self.session, "record_dir", None)
                if not (folder and os.path.isdir(folder)):
                    return
                self._run_out, lines = os.path.join(folder, "output.txt"), out
            else:
                lines = [line]
            try:
                fp = getattr(self, "_run_out_fp", None)
                if fp is None or fp.closed or getattr(fp, "name", None) != self._run_out:
                    self._close_run_out_fp()
                    fp = self._run_out_fp = open(self._run_out, "a", encoding="utf-8")
                fp.write("".join(x + "\n" for x in lines))
                fp.flush()
            except OSError:
                self._close_run_out_fp()  # (a full disk: the run record says so itself)

    def _algo_output(self, ses=None, end=False):
        """What the user's algorithm printed, and its traceback, to the 输出
        page (level "algo"); backend.log has all of it already."""
        out = getattr(self.session if ses is None else ses, "algo_out", None)
        for line in out.take(end) if isinstance(out, AlgoOutput) else ():
            self._log(line, "algo")

    def _set_cosim_state(self, s, detail=""):
        self.cosim_state, self.cosim_detail = s, detail
        self.emit({"event": "cosim_state", "state": s, "detail": detail})

    def _carsim_service_changed(self, s):
        """Remote mode: the CarSim service on the Windows computer connected or went away."""
        self.emit(dict(s, event="carsim_service"))  # the GUI's status line, without CARLA
        if s["connected"]:
            self._log("Windows 上的 CarSim 服务已连上（%s）" % s["host"])
        else:
            self._log("Windows 上的 CarSim 服务断开了", "warn")

    # ---------------------------------------------------------------- cosim
    def cmd_default_config(self):
        return st.default_dict()

    def _fix_world(self, d):
        """world.fixed: the map, weather and traffic of the config before the run (the same
        surroundings every time); what was done, for the output."""
        wd = d.get("world") or {}
        if not wd.get("fixed"):
            return None
        want = str(wd.get("map") or "")
        now = self._need_world().get_map().name.split("/")[-1]
        done = []
        if want and want != now:
            self._log("按配置加载地图 %s（现在是 %s）…" % (want, now))
            self.cmd_load_map(want)
            done.append("地图 %s" % want)
        if wd.get("weather"):
            self.cmd_set_weather(params=wd["weather"])
            done.append("天气")
        # The traffic: cleared now, spawned once the world is synchronous (_fix_world_traffic):
        # spawned in an asynchronous world it would drive on for however long the start takes.
        self.cmd_clear_traffic()
        return done

    def _fix_world_traffic(self, d, done):
        """world.fixed: the traffic of the config, in the run's synchronous world (from its first
        frame every step is a tick of the backend: the same positions every run)."""
        tr = (d.get("world") or {}).get("traffic") or {}
        nv, nw, seed = int(tr.get("vehicles") or 0), int(tr.get("walkers") or 0), int(tr.get("seed") or 0)
        if nv or nw:
            got = self.cmd_spawn_traffic(vehicles=nv, walkers=nw, seed=seed)
            done.append("交通流 %d 辆车、%d 个行人（种子 %d）" % (got["vehicles"], got["walkers"], seed))
        else:
            done.append("没有交通流")
        self._log("按配置重建世界：%s" % "，".join(done))

    def cmd_cosim_start(self, config=None):
        """Start a run: CarSim or CARLA dynamics, any driver, optional collection."""
        bs = _bs()
        _rig = getattr(bs, "rigmod", rigmod)
        _coll = getattr(bs, "coll", coll)
        _scn = getattr(bs, "scenariomod", scenariomod)
        _check_files = getattr(bs, "check_run_files", check_run_files)
        _CoSimSession = getattr(bs, "CoSimSession", CoSimSession)
        _CarlaDriveSession = getattr(bs, "CarlaDriveSession", CarlaDriveSession)
        _tb = getattr(bs, "traceback", traceback)

        w = self._need_world()
        if self.cosim_state in ("running", "paused"):
            raise RuntimeError("已经有仿真在运行")
        d = st.load_dict(None, config or {})
        with self._run_out_lock:
            self._close_run_out_fp()
            self._run_out = []  # this run's 输出, for output.txt in its record folder
        for note in check_run_config(d):
            self._log(note)
        if d["sync"].get("no_render"):  # CARLA renders nothing during the run: faster
            why = no_render_blocked(d)
            if why:
                d["sync"]["no_render"] = False
                self._log("这次运行没有关闭渲染：%s" % why, "warn")
            else:
                self._log("这次运行关闭了 CARLA 渲染（更快）：运行中实时画面不更新")
        world_done = self._fix_world(d)  # world.fixed: the map and weather of the config first (traffic: below)
        w = self._need_world()  # (another map: another world)
        c = d["carla"]
        col_cfg = dict(d["collect"])
        col_cfg["frame_dt"] = d["sync"]["frame_dt"]
        col_cfg["capture_every"] = d["collect"]["capture_every"] = st.sample_every(d)
        col_cfg["units"] = d["carsim"]["units"]  # radar speeds / angles are saved in CarSim's units
        rp = d["sync"]["reference_point"]
        # Sizes only (for the estimate); the mounts are fixed after the spawn below.
        sensors = d["rig"]["sensors"] or _rig.build_preset(d["rig"]["preset"], self.spec_cache.get(c["vehicle"]), rp)
        if col_cfg["enabled"]:
            # Validate limits / disk space before touching the world.
            est = _coll.DataCollector(w, None, sensors, col_cfg).estimate()
            di = _coll.disk_info(col_cfg["out_dir"])
            if est["total_gb"] is None:
                raise RuntimeError("数据采集必须设置停止条件（帧数、时长或容量上限）")
            if di["free_gb"] is None:
                raise RuntimeError(di["error"])
            if est["total_gb"] > di["free_gb"] - _coll.DISK_RESERVE_GB:
                raise RuntimeError("预计需要 %.1f GB，磁盘只剩 %.1f GB" % (est["total_gb"], di["free_gb"]))
        _check_files(d)  # controller, .sim, python_carsim_env, CarSim solver
        # 测试场景: planned on the map now (a lane that is not there refuses the run
        # before anything changes), placed once the ego stands at the spawn point.
        scenario_plan = actor_plan = None
        sc = d["scenario"]
        if sc.get("enabled") and (sc.get("closures") or sc.get("actors")):
            pts = w.get_map().get_spawn_points()
            if not pts:
                raise RuntimeError("当前地图没有出生点")
            spawn_tf = pts[int(c["spawn_index"]) % len(pts)]
            if sc.get("closures"):
                scenario_plan = _scn.layout(w.get_map(), spawn_tf, sc["closures"])
            if sc.get("actors"):  # 动态目标: their roads worked out now, placed with the closures
                actor_plan = _scn.plan_actors(w.get_map(), spawn_tf, sc["actors"])
        # Every run starts with a fresh ego at the chosen spawn point, like a
        # CarSim run starts from its initial conditions. A teleported vehicle
        # keeps stale traffic-manager state (autopilot then brakes forever),
        # so respawn instead, and bring back the user's views.
        view_specs = self.views.specs()
        color = self.ego.attributes.get("color", "") if self._alive(self.ego) else ""
        old = (self.ego.type_id, self.ego.get_transform(), self.anchor) if self._alive(self.ego) else None
        prev_ego = self.ego
        try:
            self.cmd_spawn_ego(c["vehicle"], c["spawn_index"], color)
        except Exception:
            # The run did not start: put the previous ego back where it was, with
            # its views, so a failed start costs the user nothing.
            # (Nothing to do when the request was refused before the ego was touched.)
            if old is not None and not (self.ego is prev_ego and self._alive(prev_ego)):
                try:
                    self._restore_ego(old, color, view_specs)
                except Exception:
                    _tb.print_exc()  # report the original error, not this one
            raise
        try:
            if view_specs:
                self.cmd_views_set(view_specs)
            # Presets and older configs (CARLA frame) relative to this car's
            # measured reference point: the one the sensors are mounted on.
            ego_spec = _rig.spec_of(self.ego)
            ref = _rig.preset_reference(ego_spec, rp)
            if not d["rig"]["sensors"]:
                sensors = _rig.build_preset(d["rig"]["preset"], ego_spec, ref)
            elif d["rig"].get("frame") == "carla":
                sensors = [_rig.to_carsim(s, ref) for s in d["rig"]["sensors"]]
            d["rig"]["frame"] = "carsim"
            d["rig"]["sensors"] = sensors  # the scene's sensors for the algorithm are the same rig
        except BaseException:
            # Respawning already removed the previous ego and its attachments.
            # A failed attachment must restore them before returning an error.
            if old is not None:
                self._try(lambda: self._restore_ego(old, color, view_specs))
            else:
                self._try(self.cmd_destroy_ego)
            raise
        # The last run's cones go (and any a killed backend left: each run has exactly its
        # own); this run's are placed before the world settles (there at t0).
        self._try(lambda: self._clear_scenario(everywhere=True))
        if scenario_plan is not None:
            items, summary = scenario_plan
            self.scenario_ids = _scn.spawn(self.client, w, items)
            if len(self.scenario_ids) < len(items):
                self._log("测试场景：%d 个锥桶 / 护栏中有 %d 个没能放下（那里被别的物体占着）"
                          % (len(items), len(items) - len(self.scenario_ids)), "warn")
            self._log("测试场景：%s" % "；".join(
                "第 %d 处，出生点前方 %g m，%s，渐变段 %g m + 封闭 %g m，%d 个%s" % (
                    c["number"], c["distance_m"], _scn.lane_name(c["lane"]), c["taper_m"], c["length_m"],
                    c["props"], _scn.KIND_NAMES[c["kind"]]) for c in summary))
            if "static" not in (d["scene"].get("object_types") or []):
                self._log("测试场景的锥桶 / 护栏不会交给控制算法：“场景信息”页障碍物没有勾选“施工锥桶 / 护栏”", "warn")
        movers = None
        if actor_plan:
            movers = _scn.Movers(self.client, w, actor_plan, self.ego)
            self.scenario_ids += movers.ids
            placed = movers.summary()
            self._log("测试场景动态目标：%s" % "；".join(
                "第 %d 个%s，出生点前方 %g m%s，%g km/h%s" % (
                    a["number"], a["name"], a["distance_m"],
                    "，" + _scn.lane_name(a["lane"]) if a["type"] in ("slow_car", "cut_in") else "", a["speed_kmh"],
                    "" if a["placed"] else "（没能放下：那里被别的物体占着）") for a in placed))
        self._unsent_tel = None
        self._pre_cosim_settings = w.get_settings()
        try:
            # Settle under PhysX so the bridge reads a resting vehicle.
            s = w.get_settings()
            s.synchronous_mode, s.fixed_delta_seconds = True, d["sync"]["frame_dt"]
            if d["sync"].get("no_render"):
                s.no_rendering_mode = True  # (the settings from before the run come back at its end)
            w.apply_settings(s)
            self._tm_sync(True)
            if world_done is not None:
                self._fix_world_traffic(d, world_done)
            # The traffic lights start their cycle again with every run, like
            # the ego, instead of wherever the time before the run left them.
            w.reset_all_traffic_lights()
            for _ in range(20):
                w.tick()
            cosim = d["drive"]["dynamics"] == "cosim"
            autopilot = not cosim and d["drive"]["carla_driver"] == "autopilot"
            self.session = _CoSimSession(w, self.ego, self.anchor, d) if cosim else \
                _CarlaDriveSession(w, self.ego, d, self._need_tm() if autopilot else None, self.anchor)
            # For the run record (run.json): the seed of the traffic around the car, if there is any.
            self.session.run_meta = {"traffic_seed": self.traffic_seed if self.traffic["vehicles"] or
                                     self.traffic["walkers"] else None,
                                     "scenario": None if scenario_plan is None and movers is None else
                                     {"closures": scenario_plan[1] if scenario_plan else [],
                                      "placed": len(self.scenario_ids) - (len(movers.ids) if movers else 0),
                                      "actors": movers.summary() if movers else []}}
            if movers is not None:  # moved before every tick of the run, from its first
                ses = self.session

                def _step_movers():
                    st_obj = getattr(ses, "state", None)
                    tf = getattr(st_obj, "transform", None) if st_obj is not None else None
                    movers.step(ses.d["sync"]["frame_dt"], ego_loc=tf.location if tf is not None else None)

                ses.pre_tick = _step_movers
                ses.velocity_overrides = movers.velocities
        except BaseException:
            # Never leave the world in sync mode with nobody ticking it.
            pre, self._pre_cosim_settings = self._pre_cosim_settings, None
            self._try(lambda: w.apply_settings(pre))
            self._try(lambda: self._tm_sync(pre.synchronous_mode))
            raise
        req_dt = d["sync"]["frame_dt"]
        try:
            info = self.session.start()
            self._algo_output()  # what the algorithm printed while loading
            # The session aligned frame_dt to CarSim's t_step: collect on that clock.
            col_cfg["frame_dt"] = d["sync"]["frame_dt"]
            col_cfg["capture_every"] = d["collect"]["capture_every"] = st.sample_every(d)
            if col_cfg["enabled"]:
                ses, sc = self.session, self.session.scene
                self.collector = _coll.DataCollector(w, self.ego, sensors, col_cfg,
                                                     emit=lambda msg: self.emit(msg),  # the GUI connected now
                                                     # stock CARLA reads 0 for the teleported car
                                                     extra_state=ses.ego_motion if cosim else None,
                                                     shared=sc if sc is not None and sc.sensor_cfgs else None,
                                                     scene=sc, exports=ses.exports, ref_local=sc.ref_local,
                                                     export_names=ses.export_names(),
                                                     action=lambda: ses.last_action, n_actions=ses.n_actions())
                info["collect"] = self.collector.start()
                self.collector.on_tick(sc.frame, 0)  # step 0 (t0): the first sample, like the run record
                self._log("数据采集开始：%d 个传感器 → %s（预计 %.1f MB/s）" % (
                    len(self.collector.sensor_cfgs), info["collect"]["root"], info["collect"]["estimate"]["mb_per_s"]))
        except BaseException as e:  # SystemExit from a user controller included
            self._stop_cosim_if_running("error", str(e) or type(e).__name__)  # the banner says why
            raise
        col = self.collector
        # Step 0 can already end the run (a collision with "stop", collect.max_frames = 1):
        # finish below instead of running one more step.
        ended = self.session.done or (col is not None and col.done)
        if not ended:
            self._set_cosim_state("running")
        if info.get("server_api") is not None:
            self.server_api = info["server_api"]
        if cosim:
            self._log("联合仿真开始%s：%s，参考点 %s，每帧 %d 个 CarSim 步，驾驶：%s" % (
                "（模拟 CarSim）" if info["mock"] else "（Chrono 宝马 E90 代替 CarSim）" if info.get("chrono") else "",
                "改版 CARLA 接口" if info["external_api"] else "原版兼容模式",
                info["reference_point"], info["inner_steps"], d["run"]["driver"]))
            if abs(info["frame_dt"] - req_dt) > 1e-9:
                period, every = float(d["collect"].get("sample_period") or 0.0), col_cfg["capture_every"]
                self._log("仿真步长已对齐到 CarSim t_step（%g s）的整数倍：%g s → %g s%s" % (
                    info["t_step"], req_dt, info["frame_dt"],
                    "；采样周期 %g s → %g s（每 %d 帧）" % (period, every * info["frame_dt"], every)
                    if period > 0 and abs(every * info["frame_dt"] - period) > 1e-9 else ""), "warn")
            if not info["mock"] and not info.get("chrono") and info["t_stop"] > 0:
                self._log("这次运行最晚在 CarSim 的结束时间 t = %.1f s 停止（.sim 里设定）" % info["t_stop"])
            for msg in info.get("warnings", []):
                self._log(msg, "warn")
        else:
            self._log("仿真开始：CARLA 物理，驾驶：%s" % d["drive"]["carla_driver"])
        for hit in info.get("collisions", []):  # touching at the start: counted once, here
            self._log("碰撞：撞到 %s（id %s），t = %.2f s" % (hit["model"], hit["id"], info["t"]), "warn")
        warning = info.pop("warning", "")
        if warning:  # the run record stopped at step 0 (disk full): for the log, once
            self._log(warning, "warn")
        if ended:
            if col is not None and col.done:
                self._log("数据采集结束：%s，共 %d 帧，%.1f MB" % (col.stop_reason, col.frames, col.bytes / 1e6))
            reason = self.session.end_reason or "数据采集%s" % col.stop_reason
            self._log("运行结束（%s）：%.1f s" % (reason, info["t"]))
            self._stop_cosim_if_running("finished", reason)
        return info

    def _restore_ego(self, old, color, view_specs):
        """Put the previous ego (type, transform, anchor) back with its views."""
        w = self.world
        if self._alive(self.ego):  # spawned, then something after the spawn failed
            self._try(self.cmd_destroy_ego)
        self.ego = None
        bp = w.get_blueprint_library().find(old[0])
        bp.set_attribute("role_name", "hero")
        if color and bp.has_attribute("color"):
            bp.set_attribute("color", color)
        tf = old[1]
        for _ in range(5):
            # The destroyed ego only leaves the physics scene on the next frame.
            self._tick_or_wait(1)
            tf.location.z += 0.1
            self.ego = w.try_spawn_actor(bp, tf)
            if self.ego is not None:
                break
        if self.ego is None:  # is_alive can lag one frame behind the spawn, so test for None
            return
        self.anchor = old[2]
        self._tick_or_wait(1)
        if view_specs:
            self.cmd_views_set(view_specs)

    def cmd_manual_control(self, throttle=0.0, brake=0.0, steer=0.0):
        drv = getattr(self.session, "command_driver", None) if self.session else None
        if drv is None or not hasattr(drv, "set"):
            return False
        drv.set(float(throttle), float(brake), float(steer), time.time())
        return True

    def _pause_clock(self, paused):
        """The real-time factor counts running time only."""
        clock = getattr(self.session, "clock", None)
        if clock is not None:
            clock.pause() if paused else clock.resume()

    def cmd_cosim_pause(self):
        if self.cosim_state == "running":
            self._set_cosim_state("paused")
            self._pause_clock(True)
            # Telemetry goes out every 2nd frame: send the frame we stopped on,
            # so the GUI shows exactly the paused state (and a step is +1).
            if self._unsent_tel is not None:
                tel = self._unsent_tel
                if "scene" not in tel and self.session is not None and getattr(self.session, "scene", None) is not None and self.session.scene.latest is not None:
                    gv = gui_view(self.session.scene.latest, self.session.scene._ego_box)
                    if self.session.d["scene"].get("collision", "log") == "off":
                        gv["collisions"] = []
                    tel["scene"] = gv
                self.emit({"event": "telemetry", "data": tel})
                self._unsent_tel = None
        return self.cosim_state

    def cmd_cosim_resume(self):
        if self.cosim_state == "paused":
            self._set_cosim_state("running")
            self._pause_clock(False)
        return self.cosim_state

    def cmd_cosim_step(self):
        """Single frame while paused."""
        if self.cosim_state != "paused":
            raise RuntimeError("仅在暂停时可单步")
        self._pause_clock(False)  # the step's own time counts, the pause does not
        self._cosim_frame(always_emit=True)
        self._pause_clock(True)
        return True

    def cmd_cosim_stop(self):
        self._stop_cosim_if_running("stopped")
        # Always report the state, so a GUI that is out of sync (e.g. after a
        # backend restart) stops showing "running".
        if self.cosim_state in ("running", "paused"):
            self._set_cosim_state("stopped")
        else:  # the same state again, with its reason (e.g. why the run ended)
            self._set_cosim_state(self.cosim_state, getattr(self, "cosim_detail", ""))
        return True

    def _stop_cosim_if_running(self, final="stopped", detail=""):
        """Best effort: every step runs even if an earlier one fails (CARLA may be
        gone), and afterwards there is no session and the state is `final`."""
        col, self.collector = self.collector, None
        if col is not None:
            # Until its last frames are on disk, dataset_delete (another thread)
            # must not take the directory away.
            self._stopping_collector = col
            self._try(col.stop)
            self._stopping_collector = None
        ses, self.session = self.session, None
        self._unsent_tel = None
        if ses is None:
            with self._run_out_lock:
                self._close_run_out_fp()
            if self.cosim_state in ("running", "paused"):
                self._set_cosim_state(final, detail)
            return
        record_dir = getattr(ses, "record_dir", None)  # (the session forgets it when it stops)
        self._algo_output(ses, end=True)
        n = getattr(ses, "ctrl_n", 0)
        if isinstance(n, int) and n > 0:  # the user's control() ran
            self._log("算法耗时：control() 调用 %d 次，平均 %.2f ms，最长 %.2f ms（t = %.2f s）；仿真步长 %g ms" % (
                n, ses.ctrl_ms_sum / n, ses.ctrl_ms_max, ses.ctrl_ms_max_t, ses.d["sync"]["frame_dt"] * 1000.0))
        # The algorithm's finish(), the run record's run.json: they get how and why the run ended.
        summary = {}
        self.ending = ses  # a slow finish() is the algorithm's, not a hung CARLA (the heartbeat)
        own = self.task is None  # CARLA or the ego lost (no request running): the heartbeat needs a task
        if own:
            self.task = ("结束运行", time.time())
        self._try(lambda: summary.update(ses.stop(release_vehicle=True, end=final, reason=detail) or {}))
        if own:
            self.task = None
        self.ending = None
        self._algo_output(ses, end=True)  # what finish() printed, and where it failed, before its error
        for msg in summary.get("errors", []):  # e.g. an error in the algorithm's finish()
            self._log(msg, "warn")
        if summary.get("record_dir"):
            self._log("运行记录：%s" % summary["record_dir"])
        if summary.get("kpi_text"):
            self._log("运行指标：%s" % summary["kpi_text"])
        if summary.get("verdict"):
            self._log(criteria.text(summary["verdict"]), "info" if summary["verdict"]["passed"] else "warn")
        self._run_out_add("运行结束（%s）%s" % ({"finished": "完成", "stopped": "停止", "error": "出错"}.get(final, final),
                                            "：" + detail if detail else ""), folder=record_dir)
        with self._run_out_lock:
            self._close_run_out_fp()
            self._run_out = None
        # Back to what the user had before co-sim (usually async), so the
        # world does not stay frozen in sync mode with nobody ticking.
        pre, self._pre_cosim_settings = getattr(self, "_pre_cosim_settings", None), None
        if pre is not None:
            self._try(lambda: self.world.apply_settings(pre))
        self._try(lambda: self._tm_sync(self.world.get_settings().synchronous_mode))
        self._try(self._park_ego)
        if self._pending_walkers:  # spawned while paused: no next frame of the run starts them
            pending, self._pending_walkers = self._pending_walkers, []
            self._try(lambda: self._tick_or_wait(1) and self._start_walkers(pending))
        self._set_cosim_state(final, detail)

    def _park_ego(self):
        """Stop means stop, like the end of a CarSim run: without this the car
        keeps the last throttle (route / manual / autopilot) or the CarSim
        velocity handed over to PhysX, and drives or rolls on."""
        if not self._alive(self.ego):
            return
        _carla = getattr(_bs(), "carla", carla)
        try:
            if self.tm is not None:
                self.ego.set_autopilot(False, self.tm.get_port())
            self.ego_autopilot = False
            self.ego.apply_control(_carla.VehicleControl(throttle=0.0, steer=0.0, brake=1.0))
            self.ego.set_target_velocity(_carla.Vector3D())
            self.ego.set_target_angular_velocity(_carla.Vector3D())
        except RuntimeError:
            pass

    def _cosim_frame(self, always_emit=False):
        if self.session is None:  # state says running but the run is gone
            self._stop_cosim_if_running("error", "仿真会话已丢失")
            return
        _tb = getattr(_bs(), "traceback", traceback)
        try:
            ses = self.session
            next_fr = getattr(ses, "frame", 0) + 1
            n_fr = getattr(ses, "n_frames", 0)
            will_emit = always_emit or (next_fr % 2 == 0) or (n_fr > 0 and next_fr >= n_fr)
            if isinstance(ses, (CoSimSession, CarlaDriveSession)):
                tel = ses.step(emit_gui=will_emit)
            else:
                tel = ses.step()
            self._algo_output()
            warning = tel.pop("warning", "")
            if warning:  # e.g. the run record stopped: disk full
                self._log(warning, "warn")
            if self._pending_walkers:
                pending, self._pending_walkers = self._pending_walkers, []
                self._start_walkers(pending)
            for hit in tel.get("collisions", []):
                self._log("碰撞：撞到 %s（id %s），t = %.2f s" % (hit["model"], hit["id"], tel["t"]), "warn")
            for msg in tel.pop("warnings", []):  # the log has them; not for the telemetry
                self._log(msg, "warn")
            if self.collector is not None:
                self.collector.on_tick(tel["world_frame"], tel["frame"])
                if self.collector.done:
                    self._log("数据采集结束：%s，共 %d 帧，%.1f MB" % (
                        self.collector.stop_reason, self.collector.frames, self.collector.bytes / 1e6))
                    tel["done"] = True
        except (Exception, SystemExit) as e:  # SystemExit: e.g. argparse in a user controller
            _tb.print_exc()
            self._algo_output()  # what the algorithm printed, and where it failed, before the error
            if "time-out" in str(e):
                self._check_carla(now=True)
                if self.world is None:
                    return
            if self._ego_gone(e):
                # The modified CARLA refuses the pose of a car that is gone right
                # away: report that, not the RPC error it causes.
                self._lose_ego()
                return
            self._log("仿真出错：%s" % (e or e.__class__.__name__), "error")
            self._stop_cosim_if_running("error", str(e))
            return
        ego_tf = getattr(getattr(self.session, "state", None), "transform", None)
        self._try(lambda: self._update_spectator(ego_tf) if ego_tf is not None else self._update_spectator())
        # Every 2nd frame is enough for the GUI, but a single step must show; the algorithm's
        # new lines (self.draw) of a frame not sent go with the next one.
        if "draw" not in tel and self._unsent_tel is not None and "draw" in self._unsent_tel:
            tel["draw"] = self._unsent_tel["draw"]
        if always_emit or tel["frame"] % 2 == 0 or tel["done"]:
            if "scene" not in tel and getattr(self.session, "scene", None) is not None and self.session.scene.latest is not None:
                gv = gui_view(self.session.scene.latest, self.session.scene._ego_box)
                if self.session.d["scene"].get("collision", "log") == "off":
                    gv["collisions"] = []
                tel["scene"] = gv
            self.emit({"event": "telemetry", "data": tel})
            self._unsent_tel = None
        else:
            self._unsent_tel = tel
        if tel["done"]:
            # Tell the GUI exactly why the run ended.
            ses = self.session
            if ses.end_reason:
                reason = ses.end_reason
            elif self.collector is not None and self.collector.done:
                reason = "数据采集%s" % self.collector.stop_reason
            elif ses.n_frames > 0 and ses.frame >= ses.n_frames:
                reason = "达到设定的运行时长 %.0f s" % tel["t"]
            else:
                reason = "CarSim 到达 .sim 里设定的结束时间"
            self._log("运行结束（%s）：%.1f s，%.2f 倍实时" % (reason, tel["t"], tel["rt_factor"]))
            self._stop_cosim_if_running("finished", reason)
