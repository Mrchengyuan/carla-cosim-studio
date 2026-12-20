"""GUI backend: exposes CARLA operations and CarSim co-simulation over TCP.

Protocol: newline-delimited JSON (UTF-8) on localhost (plus opt-in binary
frame packets starting with 0x42 'B' when negotiated via hello).
  request : {"id": 1, "cmd": "load_map", "args": {"name": "Town03"}}
  response: {"id": 1, "ok": true, "result": ...}  or  {"id": 1, "ok": false, "error": "..."}
  event   : {"event": "telemetry" | "log" | "cosim_state" | "progress", ...}

All CARLA calls run on one worker thread; the socket thread only queues
requests and writes replies, so a slow map load never blocks the connection.
Commands that only touch files (IO_CMDS) have a thread of their own.

    python backend_server.py --port 57100 [--carsim-port 57121]

Remote mode (carsim.remote): the CarSim service on the user's Windows computer
connects to --carsim-port (127.0.0.1) and runs CarSim there (carsim_remote.py).
Only the remote session's backend gives it: by default nothing listens for it.
"""

import argparse
import faulthandler  # noqa: F401
import os
import queue
import subprocess  # noqa: F401
import sys
import threading
import time
import traceback

import carla  # noqa: F401
import numpy as np  # noqa: F401

import batch_report  # noqa: F401
import carsim_remote  # noqa: F401
import chrono_local  # noqa: F401
import collector as coll  # noqa: F401
import criteria  # noqa: F401
import dataset as dsmod
import rig as rigmod  # noqa: F401
import runs as runsmod  # noqa: F401
import scenario as scenariomod  # noqa: F401
import settings as st  # noqa: F401
import simcheck  # noqa: F401
import templates  # noqa: F401
import vehicle_ident  # noqa: F401
from backend_carla import PROBE_ROLE, RUNAWAY_SPEED, WEATHER_FIELDS, WEATHER_PRESETS, _CarlaMixin  # noqa: F401
from backend_cosim import _CoSimMixin
from backend_io import _IoMixin
from backend_protocol import (BINARY_FRAME_MAGIC, CAMERA_TYPES, IO_CMDS, PROTOCOL, _socket_thread_request,  # noqa: F401
                              listeners, no_render_blocked, pack_binary_frame, serve, serve_clients)
from bridge import anchor_frame, front_axle_local  # noqa: F401
from carsim_local import json_safe as _json_safe  # noqa: F401
from session import (AlgoOutput, CarlaDriveSession, CoSimSession, browse_controllers, check_run_config,  # noqa: F401
                     check_run_files, control_busy, controller_params)
from views import ViewStreamer, encode_jpeg  # noqa: F401


class Backend(_CarlaMixin, _CoSimMixin, _IoMixin):
    def __init__(self):
        self.client = self.world = None
        self.tm = None
        self.ego = None
        self.anchor = None
        self.session = None
        self.scenario_ids = []  # 测试场景 props of the last run (removed when the next one starts)
        self._replay_cache = {}  # 运行对比 replay: folder -> (ego track, anchor frame)
        self._replay_ref = None  # (ego id, its reference point in its own frame)
        # The 输出 of a run, also into its record folder (output.txt): a list of lines until the
        # folder exists, then the file's path; None between runs.
        self._run_out = None
        self._run_out_fp = None
        self._run_out_lock = threading.Lock()
        self._scn_start = None  # (map name, scenario.find_start of it)
        self._spectator = None  # cached spectator actor for current world
        self.ending = None         # the session in stop(), for the heartbeat: the algorithm's finish()
        self.cosim_state = "stopped"
        self.spectator_mode = "free"
        self.recording = None      # file of the CARLA recording we started (the recorder runs inside CARLA)
        self.traffic = {"vehicles": [], "walkers": [], "controllers": []}
        self.traffic_seed = 0      # seed of the last spawn_traffic (also for cars moved off the ego's spawn point)
        self.idle_tick = False     # tick the world ourselves when sync mode is on and idle
        self.frame_dt = 0.05
        self.spec_cache = {}
        self.replay_before = None  # ids in the world before a replay started (its actors are the rest)
        self._probe = None         # the car vehicle_specs is measuring right now
        self.emit = lambda msg: None
        self.emit_binary = None
        self.views = ViewStreamer(
            lambda msg: self.emit(msg),
            lambda *a: self.emit_binary(*a) if self.emit_binary is not None else None,
        )  # live views of the GUI viewport
        self.collector = None
        self._stopping_collector = None  # still writing its last frames (see _stop_cosim_if_running)
        self._pending_walkers = []  # walker controllers to start after the run's next frame
        self._unsent_tel = None    # last telemetry frame not sent to the GUI yet
        self._ego_missing = (0, set())  # (ego id, world frames whose snapshot lacks it)
        self._run_check_t = 0.0    # throttle _check_ego/_check_traffic during active runs
        self.task = None           # (what the worker is doing, since when), for the "busy" heartbeat
        self.ego_autopilot = False  # the ego is driven by the traffic manager outside of a run
        self.carla_addr = None     # (host, port) of the CARLA server we are connected to
        self._alive_check = 0.0    # when we last checked that CARLA still listens
        self._gone_hint = False    # the heartbeat saw no CARLA listening (Windows): check at once
        self._ds = None            # dataset.Session being browsed
        self.exporter = dsmod.Exporter(lambda msg: self.emit(msg))
        self.requests = queue.Queue()
        self.io_requests = queue.Queue()  # IO_CMDS, see run_io_worker

    # ------------------------------------------------------------ shutdown
    def cleanup(self):
        """Leave the CARLA world as we found it: no ego, sensors, traffic."""
        if getattr(self, "_cleaned", False) or self.world is None:
            return
        self._cleaned = True
        self._teardown()
        with self._run_out_lock:
            self._close_run_out_fp()
        if self.idle_tick:
            # This backend kept a synchronous world going: nobody ticks it after
            # us. Hand it back asynchronous, not frozen (the next backend would
            # otherwise take it for one that did not exit cleanly).
            def to_async():
                s = self.world.get_settings()
                if s.synchronous_mode:
                    s.synchronous_mode, s.fixed_delta_seconds = False, None
                    self.world.apply_settings(s)
            self._try(to_async)

    def cmd_shutdown(self):
        threading.Timer(5.0, lambda: os._exit(0)).start()  # even if the cleanup hangs
        self.cleanup()
        threading.Timer(0.2, lambda: os._exit(0)).start()
        return True

    def exit_now(self, limit=5.0):
        """Clean the world up and exit, but never hang on the way out: a stuck
        CARLA call (e.g. a looping traffic manager) would keep the process, and
        the GUI waiting for it, alive forever."""
        t0 = time.time()
        # All CARLA calls belong to the worker: stop it taking work (queued
        # requests are dropped; a run start or traffic spawn after the cleanup
        # would leave actors behind) and let it finish the current one.
        self.exiting = True
        while True:
            try:
                self.requests.get_nowait()
            except queue.Empty:
                break
        while self.task is not None and time.time() - t0 < 2.0:
            time.sleep(0.05)
        t = threading.Thread(target=self.cleanup, daemon=True)
        t.start()
        t.join(limit)
        print("exit: cleanup %s after %.1f s" % ("done" if not t.is_alive() else "NOT finished", time.time() - t0), flush=True)
        os._exit(0)

    # ----------------------------------------------------------- dispatcher
    def handle(self, req):
        fn = getattr(self, "cmd_" + str(req.get("cmd")), None)
        if fn is None:
            raise RuntimeError("未知命令 %s" % req.get("cmd"))
        return fn(**(req.get("args") or {}))

    def submit(self, req, reply):
        (self.io_requests if req.get("cmd") in IO_CMDS else self.requests).put((req, reply))

    def run_io_worker(self):
        """Serves IO_CMDS beside the worker: they never touch CARLA."""
        while True:
            req, reply = self.io_requests.get()
            try:
                reply({"id": req.get("id"), "ok": True, "result": self.handle(req)})
            except BaseException as e:  # this thread must not die either
                traceback.print_exc()
                reply({"id": req.get("id"), "ok": False, "error": str(e) or e.__class__.__name__})

    def heartbeat_step(self, last_look=0.0):
        """Once a second, from its own thread: tell the GUI what the worker is
        busy with, so a CARLA call that never returns shows up as such instead
        of as a silently frozen GUI. Returns when it last looked for CARLA."""
        task = self.task
        if task is not None and time.time() - task[1] >= 2.0:
            # A CARLA call that waits because CARLA is gone: say so now, and
            # let the calls after it give up quickly.
            gone = self.world is not None and self._carla_listening_now(record=False) is False
            if gone:
                self._fast_timeout = True
                self._try(lambda: self.client.set_timeout(0.5))
            ev = {"event": "busy", "task": task[0], "seconds": round(time.time() - task[1], 1), "carla_gone": gone}
            ses = self.session
            ctl = control_busy(getattr(ses or self.ending, "driver", None))
            if ctl is not None:  # the user's control() / finish() has not returned: not a CARLA problem
                ev.update(task="control" if ses is not None else "finish",
                          seconds=round(time.time() - ctl[0], 1), where=ctl[1])
            self.emit(ev)
        elif os.name == "nt" and self.world is not None and time.time() - last_look >= 5.0:
            # The worker's check every 2 s cannot run netstat (too slow between
            # a run's frames): look here, and have the worker check at once.
            last_look = time.time()
            if self._carla_listening_now(record=False) is False:
                self._gone_hint = True
        return last_look

    def run_worker(self):
        """The one thread that touches CARLA. It must never die: an uncaught
        error here would leave the GUI waiting forever for replies."""
        while True:
            try:
                self._worker_iteration()
            except BaseException as e:
                traceback.print_exc()
                self.task = None
                self._try(lambda: self._stop_cosim_if_running("error", "后端内部错误：%s: %s" % (type(e).__name__, e)))
                time.sleep(0.1)

    def _worker_iteration(self):
        if getattr(self, "exiting", False):  # exit_now() is cleaning up
            time.sleep(0.05)
            return
        self._check_carla()
        if self.cosim_state == "running":
            # During active runs, _cosim_frame catches a vanished ego directly;
            # throttle background snapshot health checks to twice per second.
            now = time.monotonic()
            if now - self._run_check_t >= 0.5:
                self._run_check_t = now
                self._check_ego()
                self._check_traffic()
            self.task = ("仿真步进", time.time())
            self._cosim_frame()
            self.task = None
            timeout = 0.0
        else:
            self._check_ego()
            self._check_traffic()
            active_idle = self.world is not None and (
                self.idle_tick or bool(self.traffic["walkers"]) or self.spectator_mode != "free"
            )
            timeout = 0.05 if active_idle else 0.15
        # Serve every queued request between frames.
        while True:
            try:
                req, reply = self.requests.get(timeout=timeout)
            except queue.Empty:
                break
            timeout = 0.0
            self.task = (str(req.get("cmd")), time.time())
            try:
                reply({"id": req.get("id"), "ok": True, "result": self.handle(req)})
            except BaseException as e:  # report every failure to the GUI (SystemExit too)
                traceback.print_exc()
                reply({"id": req.get("id"), "ok": False, "error": str(e) or e.__class__.__name__})
                if "time-out" in str(e):
                    self._check_carla(now=True)
            finally:
                self.task = None
        if self.cosim_state != "running" and self.world is not None:
            try:
                # Not while paused: a paused run keeps the world where it is
                # (and its collector would pile up sensor data meanwhile).
                sync = self.world.get_settings().synchronous_mode
                if self.idle_tick and self.cosim_state != "paused" and sync:
                    self.task = ("空闲时推进世界", time.time())
                    try:
                        self.world.tick()
                    finally:
                        self.task = None
                    time.sleep(self.frame_dt)
                elif self.traffic["walkers"] and self.cosim_state != "paused" and not sync:
                    # CARLA moves pedestrians in the client that spawned them, on its
                    # world.tick() / wait_for_tick(): with an asynchronous world
                    # nothing else here calls them, and the pedestrians stand still.
                    self.world.wait_for_tick(2.0)
                self._update_spectator()
            except RuntimeError as e:
                if "time-out" in str(e):
                    self._check_carla(now=True)


if __name__ == "__main__":
    sys.modules.setdefault("backend_server", sys.modules[__name__])
    # print() in the user's control() also goes to backend.log. On Windows a
    # redirected stdout uses the ANSI code page (cp936), where printing e.g.
    # "✓" raises inside control() and stops the run.
    for stream in (sys.stdout, sys.stderr):
        if stream is not None and hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="backslashreplace")
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=57100)
    ap.add_argument("--exit-with-client", action="store_true",
                    help="clean up and exit when the client disconnects")
    ap.add_argument("--carsim-port", type=int, default=0,
                    help="where the CarSim service connects in remote mode (127.0.0.1, e.g. 57121); "
                         "0 (default) = nowhere")
    a = ap.parse_args()
    serve(a.port, a.exit_with_client, a.carsim_port)
