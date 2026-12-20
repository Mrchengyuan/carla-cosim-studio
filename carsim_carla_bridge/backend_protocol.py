"""TCP wire protocol (JSON lines + opt-in binary frame packets), port probe, and client server."""

import atexit
import faulthandler
import json
import os
import signal
import socket
import struct
import subprocess
import sys
import threading
import time

import carsim_remote
import chrono_local
import rig as rigmod
from carsim_local import json_safe as _json_safe

# Commands that never touch CARLA (dataset browsing / export / deletion, disk
# space, estimates): served by their own thread, so a dataset playback or
# deleting a large dataset never holds up a run's frames on the worker.
IO_CMDS = {"dataset_list", "dataset_info", "dataset_frame", "dataset_export", "dataset_delete",
           "disk_info", "rig_estimate", "path_status", "carsim_service", "controller_browse",
           "runs_list", "run_series", "controller_params", "batch_summary", "vehicle_identify",
           "templates_list", "template_config", "run_output",
           "carla_port_ready"}

# What "hello" reports; the GUI (kBackendProtocol in cosim_gui/src/app.cpp) warns
# when it was built for another one. Raise both together whenever a command,
# event or config field the GUI relies on changes.
PROTOCOL = 4
CAMERA_TYPES = ("rgb", "depth", "semantic", "instance")

# Binary live-view frame packet (opt-in via hello(binary_frames=True)):
#   byte 0:      0x42 ('B') -- never collides with JSON '{' (0x7B)
#   byte 1:      flags (bit 0: 1=JPEG, 0=raw RGB24)
#   bytes 2..3:  uint16 LE view_id_len
#   bytes 4..5:  uint16 LE width
#   bytes 6..7:  uint16 LE height
#   bytes 8..15: uint64 LE frame_no
#   bytes 16..19: uint32 LE payload_len
#   followed by view_id (UTF-8) + raw RGB24 or JPEG payload bytes.
BINARY_FRAME_MAGIC = 0x42
_BIN_HEADER = struct.Struct("<BBHHHQI")


def _bs():
    return sys.modules.get("backend_server") or sys.modules.get("__main__")


def pack_binary_frame(view_id, w, h, frame_no, is_jpeg, payload):
    """Pack one live-view frame into the 20-byte-header binary wire format."""
    vid_b = str(view_id).encode("utf-8")
    flags = 1 if is_jpeg else 0
    hdr = _BIN_HEADER.pack(BINARY_FRAME_MAGIC, flags, len(vid_b), int(w), int(h), int(frame_no), len(payload))
    return hdr + vid_b + payload


def no_render_blocked(d):
    """Why a run cannot go without rendering ("" = it can): cameras need CARLA to render."""
    bs = _bs()
    _rig = getattr(bs, "rigmod", rigmod)
    if (d.get("collect") or {}).get("enabled"):
        return "要采集数据（相机需要渲染）"
    wanted = set((d.get("scene") or {}).get("sensors") or ())
    if not wanted:
        return ""
    rig = (d.get("rig") or {}).get("sensors") or []
    if not rig:
        try:
            rig = _rig.build_preset((d.get("rig") or {}).get("preset") or "front_camera", None)
        except Exception:  # noqa: BLE001
            rig = []
    cams = sorted(s.get("name") for s in rig if s.get("name") in wanted and s.get("type") in CAMERA_TYPES)
    return "算法要用相机 %s（相机需要渲染）" % "、".join(cams) if cams else ""


def listeners(port, netstat=True):
    """The sockets listening on a local TCP port: Linux inodes (/proc/net/tcp), Windows process
    ids (netstat; only with netstat=True: it is slow); an empty set: nothing; None: can't tell."""
    bs = _bs()
    _os = getattr(bs, "os", os)
    _sub = getattr(bs, "subprocess", subprocess)
    if _os.path.exists("/proc/net/tcp"):
        want = ":%04X" % port
        owners = set()
        for table in ("/proc/net/tcp", "/proc/net/tcp6"):
            try:
                with open(table) as f:
                    for line in f.readlines()[1:]:
                        cols = line.split()
                        if cols[1].endswith(want) and cols[3] == "0A":  # 0A = LISTEN
                            owners.add(cols[9])  # socket inode
            except (OSError, IndexError):
                pass
        return owners
    if _os.name == "nt" and netstat:
        try:
            out = _sub.run(["netstat", "-ano", "-p", "TCP"], capture_output=True, text=True, timeout=10).stdout
        except (OSError, subprocess.SubprocessError):
            return None
        # The state column is localized (e.g. "ABHÖREN"); a listening socket is
        # the one without a foreign address.
        owners = set()
        for line in out.splitlines():
            cols = line.split()
            if len(cols) >= 3 and cols[1].endswith(":%d" % port) and cols[2] in ("0.0.0.0:0", "[::]:0", "*:*"):
                owners.add(cols[-1])  # process id
        return owners
    return None


def _socket_thread_request(req, send):
    """Requests the socket thread answers itself, since the worker may be the
    thread that hangs: "dump_stacks" prints every thread's stack into the log
    (the GUI sends it before restarting a backend where there is no SIGUSR1,
    i.e. on Windows); "restart_backend" does the same and then exits with code
    3 (a GUI whose backend runs on a server, remote_backend: the session script
    there starts a new one). False: a request for the worker."""
    bs = _bs()
    _fh = getattr(bs, "faulthandler", faulthandler)
    _os = getattr(bs, "os", os)
    cmd = req.get("cmd")
    if cmd not in ("dump_stacks", "restart_backend"):
        return False
    _fh.dump_traceback(all_threads=True)
    send({"id": req.get("id"), "ok": True, "result": True})
    if cmd == "restart_backend":
        print("restart_backend: exiting with code 3", flush=True)
        _os._exit(3)
    return True


def serve_clients(srv, backend, exit_with_client=False):
    """One GUI at a time: a second one is told so and let go (it would
    otherwise wait for replies forever)."""
    in_use = threading.Lock()
    leaving = threading.Event()  # the GUI has gone and this backend exits with it
    parked = []
    # Back in Python every 0.5 s: on Windows a blocking accept() holds off the
    # Ctrl+C handler until the next client connects.
    srv.settimeout(0.5)

    def serve_client(conn):
        try:
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        lock = threading.Lock()

        def send(msg, conn=conn, lock=lock):
            try:
                text = json.dumps(msg, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
            except (ValueError, TypeError):
                # NaN / inf (e.g. a diverging CarSim) are not valid JSON and the GUI
                # would drop the whole message: send them as null instead.
                text = json.dumps(_json_safe(msg), ensure_ascii=False, allow_nan=False, separators=(",", ":"))
            data = (text + "\n").encode("utf-8")
            with lock:
                try:
                    conn.sendall(data)
                except OSError:
                    pass

        def send_binary(view_id, w, h, frame_no, is_jpeg, payload, conn=conn, lock=lock):
            pkt = pack_binary_frame(view_id, w, h, frame_no, is_jpeg, payload)
            with lock:
                try:
                    conn.sendall(pkt)
                except OSError:
                    pass

        backend.emit = send
        backend.emit_binary = send_binary
        buf = bytearray()
        try:
            while True:
                chunk = conn.recv(65536)
                if not chunk:
                    break
                buf.extend(chunk)
                while True:
                    nl = buf.find(b"\n")
                    if nl < 0:
                        break
                    line = bytes(buf[:nl])
                    del buf[:nl + 1]
                    if not line.strip():
                        continue
                    try:
                        req = json.loads(line.decode("utf-8"))
                    except ValueError as e:  # one bad line must not end the backend
                        send({"event": "log", "level": "error", "msg": "后端收到无法解析的请求：%s" % e})
                        continue
                    if not isinstance(req, dict):
                        send({"event": "log", "level": "error", "msg": "后端收到的请求不是 JSON 对象，已忽略"})
                        continue
                    bs = _bs()
                    st_req = getattr(bs, "_socket_thread_request", _socket_thread_request)
                    if st_req(req, send):
                        continue
                    backend.submit(req, send)
        except OSError:
            pass
        finally:
            backend.emit = lambda msg: None
            backend.emit_binary = None
            if hasattr(backend, "views"):
                backend.views.binary = False
            if exit_with_client:
                leaving.set()  # before the close: a GUI that reconnects at once is not turned away
            conn.close()
            if exit_with_client:
                # Started by the GUI: when it disconnects (closed, crashed, killed),
                # clean CARLA up and quit instead of lingering as an orphan.
                print("GUI disconnected, cleaning up and exiting", flush=True)
                backend.exit_now()
            in_use.release()

    while True:
        try:
            conn, _ = srv.accept()
        except socket.timeout:
            continue
        conn.settimeout(None)
        if not in_use.acquire(blocking=False):
            if leaving.is_set() or getattr(backend, "exiting", False) or getattr(backend, "_cleaned", False):
                # On the way out (the GUI closed and opened again right away):
                # left waiting, it is dropped when this process ends, and the
                # GUI then connects to the backend it started.
                parked.append(conn)
                continue
            msg = {"event": "log", "level": "error", "rejected": True,
                   "msg": "这个后端（端口 %d）已被另一个界面窗口使用，请关闭这个窗口" % srv.getsockname()[1]}
            try:
                conn.sendall((json.dumps(msg, ensure_ascii=False) + "\n").encode("utf-8"))
            except OSError:
                pass
            conn.close()
            continue
        threading.Thread(target=serve_client, args=(conn,), daemon=True).start()


def serve(port, exit_with_client=False, carsim_port=0):
    bs = _bs()
    BackendCls = bs.Backend
    _serve_clients = getattr(bs, "serve_clients", serve_clients)
    # A crash inside the carla library (a C++ thread) leaves no Python error:
    # print every thread's stack into the log instead. SIGUSR1 prints them for
    # a backend that hangs (the GUI sends it before restarting one; on Windows
    # a "dump_stacks" request, see _socket_thread_request).
    faulthandler.enable(all_threads=True)
    if hasattr(signal, "SIGUSR1"):
        faulthandler.register(signal.SIGUSR1, all_threads=True)
    backend = BackendCls()
    atexit.register(backend.cleanup)
    atexit.register(chrono_local.stop)  # the Chrono BMW's service process, if one was started
    signal.signal(signal.SIGTERM, lambda *_: backend.exit_now())
    # Ctrl+C in the terminal of a backend started by hand: the same bounded
    # clean exit, never a cleanup on this thread racing the worker.
    signal.signal(signal.SIGINT, lambda *_: backend.exit_now())
    threading.Thread(target=backend.run_worker, daemon=True).start()
    threading.Thread(target=backend.run_io_worker, daemon=True).start()

    def heartbeat():
        last_look = 0.0
        while True:
            time.sleep(1.0)
            last_look = backend.heartbeat_step(last_look)

    threading.Thread(target=heartbeat, daemon=True).start()
    if carsim_port:  # remote mode: where the CarSim service connects (carsim_remote.py)
        carsim_remote.SERVICE.on_change = backend._carsim_service_changed
        carsim_remote.SERVICE.listen(carsim_port)
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    if os.name == "nt":  # there SO_REUSEADDR lets a second backend listen on the same port
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
    else:
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    for attempt in range(50):
        try:
            srv.bind(("127.0.0.1", port))
            break
        except OSError:
            # The previous backend may still be cleaning up (GUI closed and
            # opened again right away): give it a few seconds.
            if attempt == 49:
                raise
            time.sleep(0.2)
    srv.listen(1)
    print("backend listening on 127.0.0.1:%d" % port, flush=True)
    _serve_clients(srv, backend, exit_with_client)
