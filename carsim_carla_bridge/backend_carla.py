"""CARLA connection, world/map/weather, ego/traffic/spectator, and recorder commands for Backend."""

import os
import random
import re
import sys
import time
import traceback

import carla

import carsim_remote
import scenario as scenariomod
from backend_protocol import PROTOCOL, listeners

WEATHER_PRESETS = [n for n in dir(carla.WeatherParameters)
                   if n[0].isupper() and isinstance(getattr(carla.WeatherParameters, n), carla.WeatherParameters)]
WEATHER_FIELDS = ["cloudiness", "precipitation", "precipitation_deposits", "wind_intensity",
                  "sun_azimuth_angle", "sun_altitude_angle", "fog_density", "fog_distance",
                  "wetness", "fog_falloff", "scattering_intensity", "mie_scattering_scale",
                  "rayleigh_scattering_scale", "dust_storm"]
# No car of the background traffic drives this fast (180 km/h): one that does
# was thrown by a collision or is falling out of the world.
RUNAWAY_SPEED = 50.0
PROBE_ROLE = "cosim_probe"  # cars vehicle_specs spawns to measure a vehicle model


def _bs():
    return sys.modules.get("backend_server") or sys.modules.get("__main__")


class _CarlaMixin:
    # ------------------------------------------------------------ utilities
    def _need_world(self):
        if self.world is None:
            raise RuntimeError("未连接 CARLA，请先连接")
        return self.world

    def _alive(self, actor):
        try:
            return actor is not None and actor.is_alive
        except RuntimeError:
            return False

    def _carla_listening(self, now=False, record=True):
        """Does the CARLA server still listen? Never by connecting to it:
        CARLA 0.9.16 crashes ("close: Bad file descriptor") after a few hundred
        connections that close right away. Local Linux: the kernel's socket
        table; local Windows: netstat, only right after a call timed out (and
        from the heartbeat thread, see _carla_listening_now);
        another host: a call that timed out is taken as the answer (None: can't tell).
        The listening socket (Linux: inode, Windows: process id) seen right after
        connecting is remembered: another one on the port later is not our
        CARLA (it was restarted, or another program took the port). Only the
        worker records it (record=False: the heartbeat thread)."""
        host, port = self.carla_addr
        if host not in ("localhost", "127.0.0.1", "::1"):
            return None if not now else False
        if not getattr(self, "_proc_sees_carla", True):
            return None
        _listeners = getattr(_bs(), "listeners", listeners)
        owners = _listeners(port, netstat=now)
        return None if owners is None else self._same_listener(owners, record)

    def _same_listener(self, owners, record=True):
        """Listening on our port, by the listener seen when we connected?"""
        if not owners:
            return False
        known = getattr(self, "_carla_listener", None)
        if known is None:  # right after connecting: that is our CARLA
            if not record:  # the heartbeat, while the worker connects: can't tell
                return None
            self._carla_listener = set(owners)
            return True
        return bool(owners & known)

    def _carla_listening_now(self, record=True):
        """_carla_listening with the slow look too (netstat on Windows), for
        the heartbeat thread (record=False) and before a reconnect; None for
        another host, where only a call that timed out tells."""
        addr, known = self.carla_addr, getattr(self, "_carla_listener", None)
        if addr is None:
            return None
        _os = getattr(_bs(), "os", os)
        listening = self._carla_listening(now=_os.name == "nt" and addr[0] in ("localhost", "127.0.0.1", "::1"),
                                          record=record)
        if not record and (self.carla_addr != addr or getattr(self, "_carla_listener", None) is not known):
            return None  # the worker connected meanwhile: that look was about the old CARLA
        return listening

    def _check_carla(self, now=False):
        """Every 2 s (or right after a CARLA call timed out, or when the
        heartbeat saw no CARLA): is the server still there? Once it is gone
        (closed, crashed) every call would wait for the client time-out (20 s)
        and the GUI would crawl: stop using it instead."""
        if self.world is None or self.carla_addr is None:
            return
        hint, self._gone_hint = self._gone_hint, False
        if not now and not hint and time.time() - self._alive_check < 2.0:
            return
        self._alive_check = time.time()
        listening = self._carla_listening(now) if now or not hint else self._carla_listening_now()
        if listening is not False:
            if getattr(self, "_fast_timeout", False):  # set while CARLA seemed gone
                self._fast_timeout = False
                self._try(lambda: self.client.set_timeout(20.0))
            return
        why = "CARLA 服务器已退出或连不上（%s:%d）" % self.carla_addr
        self.emit({"event": "carla_lost", "reason": why})  # first: the GUI stops asking about that world
        self._forget_carla(why)
        self._log(why + "。重新启动 CARLA 后点“连接”", "error")

    def _forget_carla(self, why):
        """Stop using a CARLA server that is gone, without waiting for it: the
        run ends with `why`, and nothing of its world is kept (its actor ids
        would name other actors in the next world)."""
        self._try(lambda: self.client.set_timeout(0.5))  # the cleanup below must not wait
        self._pending_walkers = []
        self._try(lambda: self._stop_cosim_if_running("error", why))
        self._try(lambda: self.views.stop())
        self.recording = None  # went with that CARLA (or is out of reach)
        self.traffic = {"vehicles": [], "walkers": [], "controllers": []}
        self.ego = self.anchor = self._probe = self.replay_before = None
        self._spectator = None
        self.ego_autopilot = False
        # Let go of the old connection entirely: its streaming thread reconnects
        # by itself once a new CARLA listens on the same port, and a stale
        # client (or traffic manager) then trips over the new server.
        self._release_tm()
        # Parts of it may live on anyway (e.g. sensor streams): with the original
        # carla package a call of theirs timing out on a CARLA just restarting
        # ends this process, so give them time again.
        self._try(lambda: self.client.set_timeout(60.0))
        self.world = self.client = None

    def _need_tm(self):
        """The traffic manager, started on first use (traffic, autopilot). It runs
        a thread inside this process that queries CARLA all the time, and in
        CARLA 0.9.16 that thread takes the whole process down when CARLA stops
        answering (the modified carla package fixes that): no traffic, no
        traffic manager."""
        if self.tm is None:
            # One traffic manager port per CARLA server (2000 -> 8000, 3000 -> 9000):
            # with one shared port, a second backend on the other CARLA cannot start its own.
            port = self.carla_addr[1] + 6000 if self.carla_addr else 8000
            self.tm = self.client.get_trafficmanager(port if port < 65536 else 8000)
            self.tm.set_synchronous_mode(self.world.get_settings().synchronous_mode)
        return self.tm

    def _release_tm(self):
        if self.tm is not None:
            tm, self.tm = self.tm, None
            self._try(tm.shut_down)

    def _tm_sync(self, on):
        if self.tm is not None:
            self.tm.set_synchronous_mode(bool(on))

    def _check_ego(self):
        """is_alive only knows about actors this client destroyed. CARLA removes
        a car that fell out of the world (driven off the map) by itself, and
        another client can destroy it too; is_alive then stays True and runs,
        views and sensors carry on with a car that is gone. The world snapshot
        does know: the ego counts as lost once 3 different frames lack it."""
        if self.ego is None or self.world is None:
            return
        try:
            snap = self.world.get_snapshot()
        except RuntimeError:
            return
        if self._ego_missing[0] != self.ego.id:
            self._ego_missing = (self.ego.id, set())
        if snap.find(self.ego.id) is not None:
            self._ego_missing[1].clear()
            return
        self._ego_missing[1].add(snap.frame)
        if len(self._ego_missing[1]) >= 3 and not self._follow_next_replay_hero(snap):
            self._lose_ego()

    def _follow_next_replay_hero(self, snap):
        """A recording holds every ego of that time (a run respawns it): the
        replay removes one and spawns the next. Keep the views on the current one."""
        if self.replay_before is None:
            return False
        hero = next((a for a in self.world.get_actors().filter("vehicle.*")
                     if a.id not in self.replay_before and a.id != self.ego.id
                     and a.attributes.get("role_name") == "hero" and snap.find(a.id) is not None), None)
        if hero is None:
            return False
        view_specs = self.views.specs()
        self._try(self._drop_ego_refs)
        self.ego = hero
        if view_specs:
            self._try(lambda: self.cmd_views_set(view_specs))
        self.emit({"event": "ego_changed", "id": hero.id})
        return True

    def _ego_gone(self, err=None):
        """The ego is not in the latest world snapshot (see _check_ego), or the
        error of a call says so: the modified CARLA refuses the pose of a car
        that is gone before a new snapshot shows it."""
        if self.ego is None:
            return False
        if err is not None and "could not be found" in str(err) and "Actor Id: %d" % self.ego.id in str(err):
            return True
        try:
            return self.world.get_snapshot().find(self.ego.id) is None
        except RuntimeError:
            return False

    def _lose_ego(self):
        why = "主车已不在 CARLA 里：可能开出了地图边界、掉出了世界（CARLA 会删除掉出世界的车），或被其他程序删除"
        running = self.cosim_state in ("running", "paused")
        # Tell the GUI first (it would otherwise reopen the views of the old
        # ego once they close), then forget the car, so everything below sees
        # "no ego".
        self.emit({"event": "ego_lost", "reason": why})
        self._try(self._drop_ego_refs)
        if running:
            self._stop_cosim_if_running("error", why)
        else:
            self._log(why + "。请重新生成主车", "warn")

    def _check_traffic(self):
        """A traffic car thrown by a collision or falling out of the world gets an
        absurd speed, and the traffic manager of CARLA 0.9.16 then loops forever
        (its path horizon grows with speed, beyond the size of the map); in
        synchronous mode world.tick() never returns. Our CARLA patch bounds that
        loop; with an unpatched carla package, take such a car out early."""
        if not self.traffic["vehicles"] or self.world is None:
            return
        try:
            snap = self.world.get_snapshot()
        except RuntimeError:
            return
        bad = []
        limit2 = RUNAWAY_SPEED ** 2
        for a in self.traffic["vehicles"]:
            sa = snap.find(a.id)
            if sa is not None:
                v = sa.get_velocity()
                if v.x * v.x + v.y * v.y + v.z * v.z > limit2:
                    bad.append(a)
        if not bad:
            return
        port = self._need_tm().get_port()
        _carla = getattr(_bs(), "carla", carla)
        self._try(lambda: self.client.apply_batch(
            [_carla.command.SetAutopilot(a.id, False, port) for a in bad] +
            [_carla.command.DestroyActor(a.id) for a in bad]))
        ids = {a.id for a in bad}
        self.traffic["vehicles"] = [a for a in self.traffic["vehicles"] if a.id not in ids]
        self._log("移除了 %d 辆被撞飞或掉出世界的交通车（速度超过 %.0f km/h）" % (len(bad), RUNAWAY_SPEED * 3.6), "warn")

    @staticmethod
    def _try(fn):
        """Run one cleanup step; a failure (e.g. CARLA gone) must not stop the next."""
        try:
            fn()
        except Exception:
            getattr(_bs(), "traceback", traceback).print_exc()

    def _teardown(self):
        """Remove everything this backend put into the world (run, views,
        traffic, ego) and stop its CARLA recording, best effort: used before
        reconnecting and on exit."""
        self._try(lambda: self._stop_cosim_if_running("stopped"))
        self._try(lambda: self._probe.destroy() if self._probe is not None else None)
        self._try(self._clear_replay)
        self._try(self.views.stop)
        if self.recording:
            # The recorder runs inside CARLA: left alone it writes on until CARLA exits.
            self._try(self.cmd_stop_recorder)
            self.recording = None
        self._try(self.cmd_clear_traffic)
        self._try(self._clear_scenario)
        self._try(lambda: self.ego.destroy() if self._alive(self.ego) else None)
        self.ego = self.anchor = self._spectator = None
        self.ego_autopilot = False

    def _clear_scenario(self, everywhere=False):
        """Remove the 测试场景 props of the last run; everywhere: also any other
        in the world (a backend that crashed or was killed leaves its own)."""
        _scn = getattr(_bs(), "scenariomod", scenariomod)
        ids, self.scenario_ids = self.scenario_ids, []
        if everywhere and self.world is not None:
            ids = sorted(set(ids) | {a.id for a in _scn.leftovers(self.world)})
        if ids and self.world is not None:
            _scn.remove(self.client, ids)

    def _run_active(self):
        return self.session is not None and self.cosim_state in ("running", "paused")

    def _tick_or_wait(self, n=1):
        """Let the world advance n frames. False when a run is active: only the
        run may tick then (an extra tick would move CARLA a frame ahead of
        CarSim); what waited for the tick happens with the run's next frame."""
        w = self._need_world()
        for _ in range(n):
            if w.get_settings().synchronous_mode:
                if self._run_active():
                    return False
                w.tick()
            else:
                w.wait_for_tick(5.0)
        return True

    # --------------------------------------------------------------- server
    def cmd_ping(self):
        return "pong"

    def cmd_carsim_service(self):
        """Remote mode: is the CarSim service on the Windows computer connected (CARLA or not)."""
        return getattr(_bs(), "carsim_remote", carsim_remote).SERVICE.status()

    def cmd_hello(self, jpeg=False, binary_frames=False):
        # A GUI at the other end of an SSH tunnel (its remote_backend setting)
        # asks for its live views as JPEG instead of raw RGB; newer GUIs also
        # opt into zero-base64 binary frame packets ('B' header).
        self.views.jpeg = bool(jpeg)
        self.views.binary = bool(binary_frames)
        return {"protocol": getattr(_bs(), "PROTOCOL", PROTOCOL)}

    def cmd_connect(self, host="localhost", port=2000, timeout=20.0, recover=False):
        # This backend kept the world ticking itself: sync mode is no sign of a
        # frozen world then.
        bs = _bs()
        _carla = getattr(bs, "carla", carla)
        _os = getattr(bs, "os", os)
        we_ticked = False
        if self.world is not None:
            if self._carla_listening_now() is False:
                # The old CARLA is gone (closed, crashed, restarted) and nothing
                # noticed yet: cleaning up would wait for the time-out at every call.
                self._forget_carla("CARLA 服务器已退出")
                self._log("之前连接的 CARLA 服务器已经退出，不再清理它的世界")
            else:
                we_ticked = self.idle_tick
                # Reconnecting: take our ego, sensors, views and traffic out of the
                # old world first, or they stay behind as orphans. A short time-out:
                # a CARLA on another host may have died without anyone noticing.
                self._try(lambda: self.client.set_timeout(3.0))
                self._teardown()
                self._try(lambda: self.client.set_timeout(20.0))
        self._release_tm()
        self.world = None  # until the new connection works: never half old, half new
        self._spectator = None
        self._fast_timeout = self._gone_hint = False  # about the old connection
        self.client = _carla.Client(host, int(port))
        self.client.set_timeout(float(timeout))
        self.carla_addr = (host, int(port))
        try:
            world = self.client.get_world()
        except Exception:
            self.client = None
            raise
        # Docker / WSL2 setups can hide a live CARLA from /proc/net/tcp (or
        # netstat): then only time-outs tell that it is gone. (Before self.world
        # is set: from then on the heartbeat thread looks at the port too.)
        self._proc_sees_carla = True
        self._carla_listener = None  # the next look at the port records this CARLA's socket
        self._proc_sees_carla = self._carla_listening(now=_os.name == "nt") is not False
        self.world = world
        s = self.world.get_settings()
        if s.synchronous_mode and not we_ticked:
            # A backend killed during a run leaves the world in synchronous mode
            # with nobody ticking it: frozen. Give a client that does tick it a
            # moment; if none does, go back to asynchronous.
            try:
                self.world.wait_for_tick(2.0)
            except RuntimeError:
                s.synchronous_mode, s.fixed_delta_seconds = False, None
                self.world.apply_settings(s)
                self._log("CARLA 停在同步模式、没有程序在推进（上一次后端没有正常退出），已切回异步模式", "warn")
        if recover:
            self._remove_leftovers()
        self._release_tm()
        self.ego = None
        # A new connection: an "error" / "finished" of an earlier run is not about it.
        self.cosim_state, self.cosim_detail = "stopped", ""
        sv, cv = self.client.get_server_version(), self.client.get_client_version()
        # Does the server have the external-dynamics API? A server built from
        # the same tree as the patched client has; a plain release (e.g.
        # "0.9.16") has not; otherwise the first co-sim run finds out.
        self.server_api = None
        if hasattr(_carla.Vehicle, "apply_external_state"):
            self.server_api = True if sv == cv else False if re.fullmatch(r"\d+\.\d+\.\d+", sv) else None
        info = self.cmd_world_info()
        info.update({
            "server_version": sv,
            "client_version": cv,
            "external_api_client": hasattr(_carla.Vehicle, "apply_external_state"),
        })
        self._log("已连接 %s:%s，地图 %s" % (host, port, info["map"]))
        return info

    def _remove_leftovers(self):
        """After the GUI restarted a hung or crashed backend, which could not clean
        up: remove what it left in the world (the CARLA server started for this
        program is used by it alone): the ego (role hero), the traffic (role
        autopilot), pedestrians with their AI controllers, and sensors; and it
        stops a CARLA recording that would otherwise go on until CARLA exits."""
        _scn = getattr(_bs(), "scenariomod", scenariomod)
        _carla = getattr(_bs(), "carla", carla)
        self.world.wait_for_tick(5.0)
        self._try(self.client.stop_recorder)  # nothing happens when none is running
        acts = [a for a in self.world.get_actors()
                if (a.type_id.startswith("vehicle.") and a.attributes.get("role_name") in ("hero", "autopilot", PROBE_ROLE,
                                                                                            _scn.ROLE))
                or a.type_id.startswith(("walker.pedestrian.", "controller.ai.walker", "sensor."))
                or (a.type_id.startswith("static.prop.") and a.attributes.get("role_name") == _scn.ROLE)]
        for a in acts:
            if a.type_id.startswith("controller."):
                self._try(a.stop)
        if acts:
            self.client.apply_batch_sync([_carla.command.DestroyActor(a.id) for a in acts], False)
            self._log("已清理上一次后端留在 CARLA 里的 %d 个对象（主车、交通、行人、传感器、测试场景的锥桶 / 护栏）" % len(acts), "warn")

    def _scenario_start(self, cmap):
        """scenario.find_start of this map, once per map; None when it fails (world_info
        must not fail over it)."""
        if self._scn_start is None or self._scn_start[0] != cmap.name:
            try:
                start = getattr(_bs(), "scenariomod", scenariomod).find_start(cmap)
            except Exception:
                getattr(_bs(), "traceback", traceback).print_exc()
                start = None
            self._scn_start = (cmap.name, start)
        return self._scn_start[1]

    def cmd_world_info(self):
        w = self._need_world()
        s = w.get_settings()
        cmap = w.get_map()
        return {
            "map": cmap.name.split("/")[-1],
            "synchronous": s.synchronous_mode,
            "frame_dt": s.fixed_delta_seconds or 0.0,
            "no_rendering": s.no_rendering_mode,
            "weather": self._weather_dict(w.get_weather()),
            "n_actors": len(w.get_actors()),
            "ego_id": self.ego.id if self._alive(self.ego) else 0,
            "spectator_mode": self.spectator_mode,
            "cosim_state": self.cosim_state,
            "idle_tick": self.idle_tick,
            "ego_autopilot": self.ego_autopilot and self._alive(self.ego),
            "external_api_server": getattr(self, "server_api", None),
            "recording": self.recording or "",
            # Remote mode (carsim.remote): the CarSim service on the Windows computer.
            "carsim_service": getattr(_bs(), "carsim_remote", carsim_remote).SERVICE.status(),
            # 测试场景: the start its presets are made for (Town04: the highway), None if the map has none.
            "scenario_start": self._scenario_start(cmap),
        }

    # ---------------------------------------------------------------- world
    def cmd_list_maps(self):
        self._need_world()
        # AnnotationColorLandscape is an internal map of CARLA (no roads): loading it fails.
        return sorted({m.split("/")[-1] for m in self.client.get_available_maps()} - {"AnnotationColorLandscape"})

    def _switch_world(self, load):
        self._need_world()
        self._stop_cosim_if_running()
        self.cmd_clear_traffic()
        ego = self.ego
        self._drop_ego_refs()
        # Not left to the new map: if loading fails, the car stays behind in
        # the old one, untracked, and blocks its spawn point.
        self._try(lambda: ego.destroy() if self._alive(ego) else None)
        self.replay_before = None  # its actors go with the old world
        self.scenario_ids = []     # so do the 测试场景 props
        self._spectator = None
        # The traffic manager runs inside this process and keeps its vehicle
        # registry across a world change; load_world() then segfaults in
        # libcarla. Shut it down first (a fresh one starts when needed).
        self._release_tm()
        self.client.set_timeout(180.0)
        try:
            self.world = load()
        except Exception:
            # The server may have switched after all (a time-out, "failed to
            # connect to newly created map"): the old world then fails every
            # call ("expired episode"). Follow the map the server is on now.
            self.client.set_timeout(20.0)
            self._try(lambda: setattr(self, "world", self.client.get_world()))
            self._log("换地图没有成功，后端改用 CARLA 当前的地图", "warn")
            raise
        finally:
            self.client.set_timeout(20.0)
        if self.recording:  # CARLA ends a recording together with its world
            self.recording = None
            self._log("换地图结束了 CARLA 录制", "warn")
        # (The run was stopped above.) An "error" / "finished" of it is not about this map.
        self.cosim_state, self.cosim_detail = "stopped", ""
        return self.cmd_world_info()

    def cmd_load_map(self, name):
        self._log("正在加载地图 %s ..." % name)
        return self._switch_world(lambda: self.client.load_world(name))

    def cmd_reload_world(self):
        return self._switch_world(lambda: self.client.reload_world())

    def cmd_world_settings(self, synchronous=None, frame_dt=None, no_rendering=None, idle_tick=None):
        w = self._need_world()
        if self.cosim_state in ("running", "paused"):
            # The run owns synchronous mode and the time step; changing them
            # now would silently break the lock-step with CarSim.
            raise RuntimeError("仿真运行中不能改仿真设置，请先停止运行")
        s = w.get_settings()
        if synchronous is not None:
            s.synchronous_mode = bool(synchronous)
            self._tm_sync(synchronous)
        if frame_dt is not None:
            s.fixed_delta_seconds = float(frame_dt) if frame_dt else None
            if frame_dt:
                self.frame_dt = float(frame_dt)
        if no_rendering is not None:
            s.no_rendering_mode = bool(no_rendering)
        w.apply_settings(s)
        if idle_tick is not None:
            self.idle_tick = bool(idle_tick)
        return self.cmd_world_info()

    @staticmethod
    def _weather_dict(wp):
        return {f: getattr(wp, f) for f in WEATHER_FIELDS if hasattr(wp, f)}

    def cmd_list_weathers(self):
        return WEATHER_PRESETS

    def cmd_set_weather(self, preset=None, params=None):
        w = self._need_world()
        _carla = getattr(_bs(), "carla", carla)
        wp = getattr(_carla.WeatherParameters, preset) if preset else w.get_weather()
        for k, v in (params or {}).items():
            if k in WEATHER_FIELDS:
                setattr(wp, k, float(v))
        w.set_weather(wp)
        # get_weather() only reflects the change after the next server frame.
        return self._weather_dict(wp)

    # ------------------------------------------------------------- vehicles
    def cmd_list_vehicles(self):
        bl = self._need_world().get_blueprint_library().filter("vehicle.*")
        out = []

        def attr(bp, name, default=""):
            # Bool attributes (e.g. has_dynamic_doors) refuse as_str(); only
            # read the string/int ones the GUI shows.
            try:
                return bp.get_attribute(name).as_str() if bp.has_attribute(name) else default
            except RuntimeError:
                return default

        for bp in sorted(bl, key=lambda b: b.id):
            out.append({"id": bp.id, "wheels": int(attr(bp, "number_of_wheels", "4") or 4),
                        "base_type": attr(bp, "base_type"), "generation": attr(bp, "generation"),
                        "colors": bp.get_attribute("color").recommended_values if bp.has_attribute("color") else [],
                        "spec": self.spec_cache.get(bp.id)})
        return out

    def cmd_vehicle_specs(self, ids=None):
        """Spawn each vehicle once far from the road to read wheel geometry."""
        w = self._need_world()
        _carla = getattr(_bs(), "carla", carla)
        bl = w.get_blueprint_library()
        ids = ids or [b.id for b in bl.filter("vehicle.*")]
        spots = w.get_map().get_spawn_points()
        base = _carla.Transform(_carla.Location(spots[0].location.x, spots[0].location.y, 500.0))
        # A measurement cut short (backend killed or closed meanwhile) leaves its
        # probe car up there, which then blocks that spot for good.
        stale = [a.id for a in w.get_actors().filter("vehicle.*") if a.attributes.get("role_name") == PROBE_ROLE]
        if stale:
            self.client.apply_batch_sync([_carla.command.DestroyActor(i) for i in stale], False)
        result, failed = {}, []
        for k, vid in enumerate(ids):
            if vid in self.spec_cache:
                result[vid] = self.spec_cache[vid]
                continue
            self.emit({"event": "progress", "task": "vehicle_specs", "done": k, "total": len(ids), "item": vid})
            tf = _carla.Transform(_carla.Location(base.location.x + 20.0 * k, base.location.y, 500.0))
            try:
                bp = bl.find(vid)
            except IndexError:  # not in this CARLA (e.g. a config from another build): measure the rest
                failed.append(vid)
                continue
            bp.set_attribute("role_name", PROBE_ROLE)
            actor = self._probe = w.try_spawn_actor(bp, tf)
            if actor is None:
                failed.append(vid)
                continue
            try:
                # Read before turning physics off: CARLA 0.9.16 then reads the wheel
                # list of multi-wheel vehicles (trucks, buses) out of bounds, which
                # crashes development builds such as the modified CARLA.
                pc = actor.get_physics_control()
                actor.set_simulate_physics(False)
                # The probe stands where it was spawned (physics off, never
                # ticked). Not actor.get_transform(): in synchronous mode the
                # client has no snapshot of the new actor yet and returns zeros,
                # which would leave the wheel positions in world coordinates.
                inv = tf.get_inverse_matrix()
                local = []
                for wh in pc.wheels:
                    p = [wh.position.x / 100.0, wh.position.y / 100.0, wh.position.z / 100.0, 1.0]
                    local.append([sum(inv[r][c] * p[c] for c in range(4)) for r in range(3)])
                bb = actor.bounding_box
                spec = {"wheel_radius_m": [round(wh.radius / 100.0, 3) for wh in pc.wheels],
                        "max_steer_deg": [round(wh.max_steer_angle, 1) for wh in pc.wheels],
                        "mass_kg": round(pc.mass, 1),
                        "length_m": round(2 * bb.extent.x, 3), "width_m": round(2 * bb.extent.y, 3),
                        "height_m": round(2 * bb.extent.z, 3)}
                if len(local) >= 4:
                    spec["wheelbase_m"] = round((local[0][0] + local[1][0]) / 2 - (local[2][0] + local[3][0]) / 2, 3)
                    spec["track_m"] = round(abs(local[1][1] - local[0][1]), 3)
                    spec["front_axle_x_m"] = round((local[0][0] + local[1][0]) / 2, 3)
                    spec["front_axle_z_m"] = round(bb.location.z - bb.extent.z, 3)  # ground, as bridge.front_axle_local
                self.spec_cache[vid] = result[vid] = spec
            finally:
                self._probe = None
                actor.destroy()
        self.emit({"event": "progress", "task": "vehicle_specs", "done": len(ids), "total": len(ids), "item": ""})
        if failed:
            self._log("以下车型无法测量（这个 CARLA 里没有，或生成失败）：%s" % "、".join(failed), "warn")
        return result

    def cmd_list_spawn_points(self):
        pts = self._need_world().get_map().get_spawn_points()
        return [{"index": i, "x": round(p.location.x, 2), "y": round(p.location.y, 2),
                 "z": round(p.location.z, 2), "yaw": round(p.rotation.yaw, 1)} for i, p in enumerate(pts)]

    def _drop_ego_refs(self):
        self.cmd_view_stop()
        self.ego = None
        self.anchor = None
        self.ego_autopilot = False

    def cmd_spawn_ego(self, blueprint="vehicle.tesla.model3", spawn_index=0, color=""):
        w = self._need_world()
        # Validate before destroying the current ego, so a bad request loses nothing.
        bp = next((b for b in w.get_blueprint_library() if b.id == blueprint), None)
        if bp is None:
            raise RuntimeError("这个 CARLA 里没有车型 %s，请在“车辆与视角”页重新选择" % blueprint)
        pts = w.get_map().get_spawn_points()
        if not pts:
            raise RuntimeError("当前地图没有出生点")
        self._stop_cosim_if_running()
        self.cmd_destroy_ego()
        self._clear_replay()
        bp.set_attribute("role_name", "hero")
        if color and bp.has_attribute("color"):
            bp.set_attribute("color", color)
        spawn_index = int(spawn_index) % len(pts)
        self.anchor = pts[spawn_index]
        self.ego = w.try_spawn_actor(bp, self.anchor)
        for _ in range(5):
            # Traffic keeps moving: the next car may roll into the spot just
            # freed, so clear it again before each attempt. A destroyed car
            # leaves the physics scene with the next frame.
            if self.ego is not None or not self._clear_spawn_point(self.anchor, spawn_index):
                break
            self._tick_or_wait(1)
            self.ego = w.try_spawn_actor(bp, self.anchor)
        if self.ego is None:
            self.anchor = None
            raise RuntimeError("出生点 %d 被其他车辆或物体占用，无法生成主车：换一个出生点，或先在“交通流”页清除交通" % spawn_index)
        self._tick_or_wait(1)
        self._log("已生成主车 %s (id %d) 于 spawn point %d" % (blueprint, self.ego.id, spawn_index))
        return {"id": self.ego.id, "spawn_index": spawn_index}

    def _clear_spawn_point(self, tf, spawn_index, radius=8.0):
        """Traffic drives around: one of our cars may just be standing on the
        ego's spawn point, and the run could not start. The ego has priority:
        replace such cars by new ones on spawn points further away (a car
        teleported instead keeps stale traffic-manager state)."""
        _carla = getattr(_bs(), "carla", carla)
        near = [a for a in self.traffic["vehicles"] if a.get_location().distance(tf.location) < radius]
        if not near:
            return False
        w = self.world
        ids = {a.id for a in near}
        blueprints = [w.get_blueprint_library().find(a.type_id) for a in near]
        port = self._need_tm().get_port()
        self.client.apply_batch_sync([_carla.command.SetAutopilot(i, False, port) for i in ids] +
                                     [_carla.command.DestroyActor(i) for i in ids], False)
        self.traffic["vehicles"] = [a for a in self.traffic["vehicles"] if a.id not in ids]
        free = [p for p in w.get_map().get_spawn_points() if p.location.distance(tf.location) > 40.0]
        random.Random(self.traffic_seed).shuffle(free)  # same seed, same new places
        for bp in blueprints:
            bp.set_attribute("role_name", "autopilot")
            for p in free:
                a = w.try_spawn_actor(bp, p)
                if a is not None:
                    free.remove(p)
                    a.set_autopilot(True, port)
                    self.traffic["vehicles"].append(a)
                    break
        self._log("出生点 %d 上停着 %d 辆交通车，已把它挪到别处" % (spawn_index, len(ids)))
        return True

    def _clear_replay(self):
        """The replayer leaves every actor it spawned in the world: remove them
        (everything new since the replay started that is not ours)."""
        if self.replay_before is None or self.world is None:
            return
        _carla = getattr(_bs(), "carla", carla)
        before, self.replay_before = self.replay_before, None
        self._try(lambda: self.client.stop_replayer(True))
        ours = {a.id for a in self.traffic["vehicles"] + self.traffic["walkers"] + self.traffic["controllers"]}
        ours |= {v["actor"].id for v in self.views.views.values()}
        if self._alive(self.ego):
            ours.add(self.ego.id)
        acts = [a for a in self.world.get_actors() if a.id not in before and a.id not in ours
                and a.type_id.split(".")[0] in ("vehicle", "walker", "controller", "sensor")]
        for a in acts:
            if a.type_id.startswith("controller."):
                self._try(a.stop)
        if acts:
            self.client.apply_batch_sync([_carla.command.DestroyActor(a.id) for a in acts], False)
            self._log("已清除回放留下的 %d 个对象" % len(acts))

    def cmd_destroy_ego(self):
        self._stop_cosim_if_running()
        self.cmd_view_stop()
        if self._alive(self.ego):
            self.ego.destroy()
        self.ego = None
        self.ego_autopilot = False
        return True

    def cmd_ego_autopilot(self, enabled=True):
        if not self._alive(self.ego):
            raise RuntimeError("没有主车")
        if self.cosim_state in ("running", "paused"):
            raise RuntimeError("仿真运行中，主车由当前驾驶方式控制")
        if enabled or self.tm is not None:
            self.ego.set_autopilot(bool(enabled), self._need_tm().get_port())
        self.ego_autopilot = bool(enabled)
        return True

    # ------------------------------------------------------------ spectator
    def cmd_spectator(self, mode="follow"):
        self.spectator_mode = mode
        self._update_spectator()
        return mode

    def _update_spectator(self, tf=None):
        if self.world is None or self.spectator_mode == "free" or not self._alive(self.ego):
            return
        _carla = getattr(_bs(), "carla", carla)
        t = tf if tf is not None else self.ego.get_transform()
        f = t.get_forward_vector()
        if self.spectator_mode == "follow":
            loc = t.location - _carla.Location(f.x * 8.0, f.y * 8.0, -3.5)
            rot = _carla.Rotation(pitch=-15.0, yaw=t.rotation.yaw)
        elif self.spectator_mode == "top":
            loc = t.location + _carla.Location(z=40.0)
            rot = _carla.Rotation(pitch=-90.0, yaw=t.rotation.yaw)
        else:  # "side"
            r = t.get_right_vector()
            loc = t.location + _carla.Location(-r.x * 6.0, -r.y * 6.0, 1.5)
            rot = _carla.Rotation(pitch=-5.0, yaw=t.rotation.yaw + 90.0)
        spec = getattr(self, "_spectator", None)
        if spec is None:
            spec = self._spectator = self.world.get_spectator()
        spec.set_transform(_carla.Transform(loc, rot))

    # -------------------------------------------------------------- traffic
    def cmd_spawn_traffic(self, vehicles=20, walkers=10, seed=0, safe=True):
        w = self._need_world()
        _carla = getattr(_bs(), "carla", carla)
        self._clear_replay()
        self.traffic_seed = int(seed)
        rng = random.Random(self.traffic_seed)
        bl = w.get_blueprint_library()
        vbps = [b for b in bl.filter("vehicle.*") if not safe or
                (b.has_attribute("base_type") and b.get_attribute("base_type").as_str() == "car")]
        pts = w.get_map().get_spawn_points()
        rng.shuffle(pts)
        ego_loc = self.ego.get_location() if self._alive(self.ego) else None
        tm_port = self._need_tm().get_port()
        # Everything random in the traffic follows the seed too: the traffic
        # manager's choices (route at junctions, lane changes; setting its seed
        # also resets the traffic lights, so not in the middle of a run) and
        # the pedestrians' spawn points, destinations and road crossings.
        if not self._run_active():
            self.tm.set_random_device_seed(self.traffic_seed % 2 ** 32)
        w.set_pedestrians_seed(self.traffic_seed % 2 ** 32)
        n = 0
        for p in pts:
            if n >= int(vehicles):
                break
            if ego_loc is not None and p.location.distance(ego_loc) < 10.0:
                continue
            bp = rng.choice(vbps)
            if bp.has_attribute("color"):
                bp.set_attribute("color", rng.choice(bp.get_attribute("color").recommended_values))
            bp.set_attribute("role_name", "autopilot")
            a = w.try_spawn_actor(bp, p)
            if a is not None:
                a.set_autopilot(True, tm_port)
                self.traffic["vehicles"].append(a)
                n += 1
        # Walkers: spawn bodies, then AI controllers, then start them.
        wbps = bl.filter("walker.pedestrian.*")
        ctrl_bp = bl.find("controller.ai.walker")
        m = 0
        for _ in range(int(walkers) * 3):
            if m >= int(walkers):
                break
            loc = w.get_random_location_from_navigation()
            if loc is None:
                continue
            bp = rng.choice(wbps)
            if bp.has_attribute("is_invincible"):
                bp.set_attribute("is_invincible", "false")
            body = w.try_spawn_actor(bp, _carla.Transform(loc + _carla.Location(z=1.0)))
            if body is None:
                continue
            ctrl = w.try_spawn_actor(ctrl_bp, _carla.Transform(), body)
            if ctrl is None:
                body.destroy()
                continue
            self.traffic["walkers"].append(body)
            self.traffic["controllers"].append(ctrl)
            m += 1
        # Walker controllers start once their bodies are in the world (next frame).
        new = [(c, 1.0 + rng.random()) for c in self.traffic["controllers"][len(self.traffic["controllers"]) - m:]]
        if self._tick_or_wait(1):
            self._start_walkers(new)
        else:
            self._pending_walkers += new  # during a run: after the run's next frame
        self._log("已生成交通：车辆 %d，行人 %d" % (n, m))
        return {"vehicles": len(self.traffic["vehicles"]), "walkers": len(self.traffic["walkers"])}

    def _start_walkers(self, ctrls):
        w = self.world
        for c, speed in ctrls:
            try:
                c.start()
                c.go_to_location(w.get_random_location_from_navigation())
                c.set_max_speed(speed)
            except RuntimeError:
                pass

    def cmd_clear_traffic(self):
        if self.world is None:
            return True
        _carla = getattr(_bs(), "carla", carla)
        try:
            for c in self.traffic["controllers"]:
                try:
                    c.stop()
                except RuntimeError:
                    pass
            ids = [a.id for k in ("controllers", "walkers", "vehicles") for a in self.traffic[k]]
            if ids:
                # During a run the run's next frame applies it (no extra tick).
                self.client.apply_batch_sync([_carla.command.DestroyActor(i) for i in ids],
                                             self.world.get_settings().synchronous_mode and not self._run_active())
        finally:
            # Forgotten even when CARLA did not answer: destroyed later, these ids
            # could name other actors (e.g. a new ego) in a new world.
            self.traffic = {"vehicles": [], "walkers": [], "controllers": []}
            self._pending_walkers = []
        if not self.ego_autopilot and self.cosim_state not in ("running", "paused"):
            self._release_tm()  # nothing left for it to drive (see _need_tm)
        return True

    # ------------------------------------------------------------- recorder
    def cmd_start_recorder(self, filename="cosim_record.log", additional_data=True):
        self._need_world()
        path = self.client.start_recorder(os.path.abspath(filename), bool(additional_data))
        # CARLA ends a recording in progress first, and answers "" when it
        # cannot create the file (it writes it itself, on its own machine).
        self.recording = path or None
        if not path:
            raise RuntimeError("CARLA 无法创建录制文件 %s：文件夹不存在或没有写权限" % os.path.abspath(filename))
        self._log("开始录制：%s" % filename)
        return path

    def cmd_stop_recorder(self):
        self._need_world()
        self.client.stop_recorder()
        self.recording = None
        self._log("录制已停止")
        return True

    def cmd_replay(self, filename, start=0.0, duration=0.0, follow_id=0):
        w = self._need_world()
        if not os.path.isfile(filename):
            raise RuntimeError("找不到录制文件 %s" % filename)
        self._stop_cosim_if_running()
        # The replayer spawns every recorded vehicle and pedestrian again, the
        # ego and our traffic included: with ours still there the copies overlap
        # them and are thrown around. Clear the stage, then show the recorded
        # ego in the viewport.
        view_specs = self.views.specs()
        self._clear_replay()
        self.cmd_clear_traffic()
        self.cmd_destroy_ego()
        self._tick_or_wait(1)
        if self.recording:  # CARLA ends a recording in progress when a replay starts
            self.recording = None
            self._log("回放会结束正在进行的录制，录制已停止", "warn")
        self.replay_before = {a.id for a in w.get_actors()}
        try:
            info = self.client.replay_file(os.path.abspath(filename), float(start), float(duration), int(follow_id))
        except Exception:
            self.replay_before = None  # nothing to clear later: it never started
            raise
        hero = None
        for _ in range(40):
            self._tick_or_wait(1)
            hero = next((a for a in w.get_actors().filter("vehicle.*")
                         if a.id not in self.replay_before and a.attributes.get("role_name") == "hero"), None)
            if hero is not None:
                self.ego, self.anchor = hero, None
                if view_specs:
                    self._try(lambda: self.cmd_views_set(view_specs))
                break
        self._log("回放开始：当前的主车和交通已清除" + ("，画面跟随录像里的主车" if hero is not None else "（录像里没有主车）"))
        return info

    def cmd_recorder_info(self, filename):
        self._need_world()
        return self.client.show_recorder_file_info(os.path.abspath(filename), False)[:20000]

    # --------------------------------------------------------------- actors
    def cmd_list_actors(self, filter="*"):
        w = self._need_world()
        snap = w.get_snapshot() if hasattr(w, "get_snapshot") else None
        ego_id = self.ego.id if self._alive(self.ego) else None
        out = []
        for a in w.get_actors().filter(filter):
            if a.type_id.startswith(("spectator", "traffic.")):
                continue
            sa = snap.find(a.id) if (snap is not None and hasattr(snap, "find")) else None
            l = sa.get_transform().location if sa is not None else a.get_location()
            out.append({"id": a.id, "type_id": a.type_id, "role": a.attributes.get("role_name", ""),
                        "x": round(l.x, 1), "y": round(l.y, 1), "z": round(l.z, 1),
                        "ego": ego_id is not None and a.id == ego_id})
        return out

    def cmd_destroy_actor(self, id):
        a = self._need_world().get_actor(int(id))
        if a is None:
            return False
        if self._alive(self.ego) and a.id == self.ego.id:
            return self.cmd_destroy_ego()
        if a.type_id.startswith("sensor.") and self._alive(self.ego) and a.parent is not None and a.parent.id == self.ego.id:
            # The live views and the run's sensors (scene, collection): without
            # one, the run would wait for its data every frame.
            raise RuntimeError("这是主车上的实时画面或当前运行用的传感器，不能单独删除：关闭画面或停止运行时会自动删除")
        doomed = [a]
        if a.type_id.startswith("walker."):  # with its AI controller, which would stay behind
            doomed = [c for c in self.world.get_actors().filter("controller.ai.walker")
                      if c.parent is not None and c.parent.id == a.id] + doomed
        ids = {x.id for x in doomed}
        tracked = any(x.id in ids for k in self.traffic for x in self.traffic[k])
        for k in self.traffic:  # traffic ids are destroyed again later (clear_traffic)
            self.traffic[k] = [x for x in self.traffic[k] if x.id not in ids]
        self._pending_walkers = [(c, s) for c, s in self._pending_walkers if c.id not in ids]
        for x in doomed[:-1]:
            self._try(x.stop)
            self._try(x.destroy)
        if a.type_id.startswith("controller."):
            self._try(a.stop)
        done = a.destroy()
        if tracked:  # part of the traffic: what is left of it, as spawn_traffic tells (the GUI shows the count)
            return {"vehicles": len(self.traffic["vehicles"]), "walkers": len(self.traffic["walkers"])}
        return done
