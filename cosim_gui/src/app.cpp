#include "imgui_internal.h"
#include "view_modes.h"
#include "app.h"

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <limits>

#include "config_file.h"
#include "imgui.h"
#include "jpeg_decode.h"
#include "ui_kit.h"

#if defined(_WIN32)
#include <windows.h>
#endif
#include <GLFW/glfw3.h>

namespace fs = std::filesystem;

// --------------------------------------------------------------------------
// shared helpers
// --------------------------------------------------------------------------
namespace appui {

static int StrResizeCb(ImGuiInputTextCallbackData* d) {
  if (d->EventFlag == ImGuiInputTextFlags_CallbackResize) {
    auto* s = static_cast<std::string*>(d->UserData);
    s->resize(static_cast<size_t>(d->BufTextLen));
    d->Buf = &(*s)[0];
  }
  return 0;
}

bool InputStr(const char* label, std::string& s, int flags) {
  if (s.capacity() == 0) s.reserve(16);
  return ImGui::InputText(label, &s[0], s.capacity() + 1, flags | ImGuiInputTextFlags_CallbackResize,
                          StrResizeCb, &s);
}

bool InputStrMultiline(const char* label, std::string& s, float w, float h) {
  if (s.capacity() == 0) s.reserve(16);
  return ImGui::InputTextMultiline(label, &s[0], s.capacity() + 1, ImVec2(w, h),
                                   ImGuiInputTextFlags_CallbackResize, StrResizeCb, &s);
}

bool ComboStr(const char* label, std::string& value, const std::vector<std::string>& items,
              const std::vector<std::string>* shown) {
  bool changed = false;
  size_t cur = static_cast<size_t>(std::find(items.begin(), items.end(), value) - items.begin());
  const char* preview = cur < items.size() ? (shown ? (*shown)[cur].c_str() : items[cur].c_str()) : value.c_str();
  // Tour click targets: "combo:<label without ##>" and, while open, "combo:<label>:<item>".
  const bool rec = ui::RecordingTargets();
  const std::string target = rec ? (std::string("combo:") + (std::string(label).rfind("##", 0) == 0 ? label + 2 : label)) : std::string();
  if (ImGui::BeginCombo(label, preview)) {
    for (size_t i = 0; i < items.size(); ++i) {
      const bool sel = (i == cur);
      if (ImGui::Selectable(shown ? (*shown)[i].c_str() : items[i].c_str(), sel)) {
        value = items[i];
        changed = true;
      }
      if (rec) ui::RecordTarget(target + ":" + items[i]);
      if (sel) ImGui::SetItemDefaultFocus();
    }
    ImGui::EndCombo();
  } else if (rec) {
    ui::RecordTarget(target);  // (while open, the last item is the popup)
  }
  return changed;
}

std::string Fmt(const char* fmt, ...) {
  char buf[1024];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  return buf;
}

}  // namespace appui

using appui::Fmt;

namespace {

std::string NowStr() {
  std::time_t t = std::time(nullptr);
  char buf[16];
  std::strftime(buf, sizeof(buf), "%H:%M:%S", std::localtime(&t));
  return buf;
}

bool Base64Decode(const std::string& in, std::vector<unsigned char>& out) {
  static int T[256];
  static bool init = false;
  if (!init) {
    for (int& t : T) t = -1;
    const char* a = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    for (int i = 0; i < 64; ++i) T[static_cast<unsigned char>(a[i])] = i;
    init = true;
  }
  out.clear();
  out.reserve(in.size() * 3 / 4);
  int val = 0, bits = -8;
  for (unsigned char c : in) {
    if (T[c] < 0) {
      if (c == '=') break;
      continue;
    }
    val = (val << 6) + T[c];
    bits += 6;
    if (bits >= 0) {
      out.push_back(static_cast<unsigned char>((val >> bits) & 0xFF));
      bits -= 8;
    }
  }
  return true;
}

// A live view frame's pixels (RGB, w x h): raw "rgb", or "jpeg" from a backend
// on a server (a remote GUI's hello asks for it). False: nothing to show.
// Uses zero-copy const string refs into the JSON object (no megabyte string copy).
bool FramePixels(const json& ev, std::vector<unsigned char>& px, int& w, int& h) {
  auto jit = ev.find("jpeg");
  if (jit != ev.end() && jit->is_string()) {
    std::vector<unsigned char> jpg;
    Base64Decode(jit->get_ref<const std::string&>(), jpg);
    return DecodeJpeg(jpg, px, w, h);
  }
  auto rit = ev.find("rgb");
  if (rit == ev.end() || !rit->is_string()) return false;
  Base64Decode(rit->get_ref<const std::string&>(), px);
  w = ev.value("w", 0);
  h = ev.value("h", 0);
  return w > 0 && h > 0 && static_cast<int>(px.size()) >= w * h * 3;
}

// Banner and log line of a run stopped by an error (cosim_state "error").
std::string RunErrorNote(const std::string& why) { return "运行出错已停止：" + why + "（详情见底部“输出”）"; }

// PROTOCOL of backend_server.py this GUI was built for (its "hello"): raise both
// together whenever a command, event or config field the GUI relies on changes.
constexpr int kBackendProtocol = 4;

const char* const kStoppingBackend = "正在停止后端（清理 CARLA 中的主车、传感器和交通）...";

const json kEmptyArray = json::array();
const json kEmptyObject = json::object();

const json& RefArr(const json& obj, const char* key) {
  auto it = obj.find(key);
  return (it != obj.end() && it->is_array()) ? *it : kEmptyArray;
}

const json& RefObj(const json& obj, const char* key) {
  auto it = obj.find(key);
  return (it != obj.end() && it->is_object()) ? *it : kEmptyObject;
}

}  // namespace

bool appui::Base64(const std::string& in, std::vector<unsigned char>& out) { return Base64Decode(in, out); }
bool appui::FramePixels(const json& ev, std::vector<unsigned char>& px, int& w, int& h) { return ::FramePixels(ev, px, w, h); }

// --------------------------------------------------------------------------
// lifecycle
// --------------------------------------------------------------------------
App::App() {
  // Minimal config so panels can render before the backend sends defaults.
  cfg_ = {{"carla", {{"vehicle", "vehicle.tesla.model3"}, {"spawn_index", 0}}}};
  saved_cfg_ = cfg_;
}

App::~App() {
  if (be_.Connected() && !Remote()) {  // (a backend on a server is stopped there)
    be_.Request("shutdown", json::object(), nullptr);
    for (int i = 0; i < 30 && plat::IsAlive(backend_proc_); ++i) glfwWaitEventsTimeout(0.1);
  }
  be_.SetWakeCallback(nullptr);
  be_.Disconnect();
  if (backend_proc_.valid()) plat::Kill(backend_proc_);
  // Release OpenGL textures while the GLFW context is still current.
  auto del_tex = [](unsigned int& t) {
    if (t) {
      GLuint id = t;
      glDeleteTextures(1, &id);
      t = 0;
    }
  };
  del_tex(view_tex_);
  for (int i = 1; i < 4; ++i) del_tex(panes_[i].tex);
  for (auto& p : ds_panes_) del_tex(p.tex);
  if (!layout_ini_.empty() && ImGui::GetCurrentContext()) {
    ImGui::SaveIniSettingsToDisk(layout_ini_.c_str());
    ImGui::GetIO().IniFilename = nullptr;
  }
  delete tour_;
}

void App::Init(int argc, char** argv) {
  plat::NetInit();
  const std::string exe_dir = plat::ExecutableDir();
  prefs_path_ = (fs::u8path(exe_dir) / "cosim_studio_prefs.json").u8string();

  std::string backend_dir;
  for (const char* rel : {"carsim_carla_bridge", "../carsim_carla_bridge", "../../carsim_carla_bridge",
                          "../../../carsim_carla_bridge"}) {
    fs::path p = fs::u8path(exe_dir) / rel / "backend_server.py";
    if (plat::FileExists(p.u8string())) {
      backend_dir = fs::weakly_canonical(p.parent_path()).u8string();
      break;
    }
  }
#ifdef _WIN32
  const char* py = "python";
#else
  const char* py = "python3";
#endif
  prefs_ = {{"python", py}, {"backend_dir", backend_dir}, {"backend_port", 57100},
            {"auto_start_backend", true}, {"remote_backend", false}, {"carla_host", "localhost"}, {"carla_port", 2000},
            {"last_config", ""}, {"dark_theme", true}, {"ui_scale", 1.0}};
  std::ifstream pf(fs::u8path(prefs_path_));
  if (pf) {
    json saved = json::parse(pf, nullptr, false);
    // A hand-edited value of the wrong type (e.g. "backend_port": "57100")
    // would throw on every start: keep the default for it.
    if (saved.is_object())
      for (auto& kv : saved.items()) {
        const json& def = prefs_.contains(kv.key()) ? prefs_[kv.key()] : json();
        if (def.is_null() || (def.is_number() && kv.value().is_number()) ||
            (def.is_string() && kv.value().is_string()) || (def.is_boolean() && kv.value().is_boolean()))
          prefs_[kv.key()] = kv.value();
      }
  }
  prefs_file_ = prefs_;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&](std::string& dst) { if (i + 1 < argc) dst = argv[++i]; };
    std::string v;
    if (a == "--tour") next(tour_dir_);
    else if (a == "--hero") { next(tour_dir_); hero_spawns_ = hero_spawns_.empty() ? "3" : hero_spawns_; }
    else if (a == "--hero-spawns") next(hero_spawns_);
    else if (a == "--python") {
      next(v);
      // A relative path to a Python (not just "python3") means: from here. The
      // backend is started in the bridge directory, where it would not resolve.
      if (v.find_first_of("/\\") != std::string::npos && !fs::u8path(v).is_absolute())
        v = fs::absolute(fs::u8path(v)).u8string();
      prefs_["python"] = prefs_cli_["python"] = v;
    }
    else if (a == "--backend-dir") { next(v); prefs_["backend_dir"] = prefs_cli_["backend_dir"] = fs::absolute(fs::u8path(v)).u8string(); }
    else if (a == "--carla-port") { next(v); prefs_["carla_port"] = prefs_cli_["carla_port"] = std::atoi(v.c_str()); }
    else if (a == "--font") next(font_path_);
    else if (a == "--config") {
      next(v);
      // Like --python: from here (a path typed in the GUI is from the bridge directory).
      if (!v.empty() && !fs::u8path(v).is_absolute()) v = fs::absolute(fs::u8path(v)).lexically_normal().u8string();
      prefs_["last_config"] = prefs_cli_["last_config"] = v;
    }
    else if (a == "--light") prefs_["dark_theme"] = prefs_cli_["dark_theme"] = false;
    else if (a == "--auto-connect") auto_connect_ = true;
    else if (a == "--size" || a == "--scale") next(v);  // handled in main.cpp
  }
  dark_ = prefs_.value("dark_theme", true);
  ui_scale_ = std::clamp(prefs_.value("ui_scale", 1.0f), 0.85f, 1.4f);
  if (tour_dir_.empty()) {
    if (prefs_.contains("plot_mode") && prefs_["plot_mode"].is_number_integer())
      plot_mode_ = std::clamp(prefs_["plot_mode"].get<int>(), 0, 1);
    if (prefs_.contains("plot_cols") && prefs_["plot_cols"].is_number_integer())
      plot_cols_ = std::clamp(prefs_["plot_cols"].get<int>(), 0, 3);
    if (prefs_.contains("custom_plots") && prefs_["custom_plots"].is_array() && !prefs_["custom_plots"].empty()) {
      std::vector<CustomPlotCfg> loaded;
      for (const json& item : prefs_["custom_plots"]) {
        if (!item.is_object() || loaded.size() >= 8) continue;
        CustomPlotCfg cfg;
        cfg.x_id = item.value("x", std::string("t"));
        cfg.y_ids.clear();
        if (item.contains("y") && item["y"].is_array())
          for (const json& yv : item["y"])
            if (yv.is_string() && !yv.get<std::string>().empty()) cfg.y_ids.push_back(yv.get<std::string>());
        if (cfg.y_ids.empty()) cfg.y_ids.push_back("speed");
        cfg.equal_aspect = item.value("equal", false);
        cfg.auto_fit = item.value("autofit", true);
        cfg.shaded = item.value("shaded", true);
        loaded.push_back(std::move(cfg));
      }
      if (!loaded.empty()) custom_plots_ = std::move(loaded);
    }
  }

  std::string last = prefs_.value("last_config", std::string());
  if (!last.empty()) {
    if (plat::FileExists(UserPath(last))) LoadConfig(last);
    else Log("上次用的配置文件不见了：" + UserPath(last) + "，这次用默认设置", "warn");
  }
  if (prefs_.value("auto_start_backend", true)) StartBackend();
  if (!tour_dir_.empty()) {
    ui::SetRecordTargets(true);
    if (hero_spawns_.empty()) BuildTour(); else BuildHeroTour();
  } else {
    ui::SetRecordTargets(false);
    // The panel layout, next to the prefs (a tour always starts from the default one).
    layout_ini_ = (fs::u8path(prefs_path_).parent_path() / "cosim_studio_layout.ini").u8string();
    ImGui::GetIO().IniFilename = layout_ini_.c_str();
  }
}

void App::SavePrefs() {
  if (!tour_dir_.empty()) return;  // a scripted tour never changes the user's settings
  prefs_["dark_theme"] = dark_;
  prefs_["ui_scale"] = ui_scale_;
  prefs_["plot_mode"] = plot_mode_;
  prefs_["plot_cols"] = plot_cols_;
  json cp = json::array();
  for (const auto& c : custom_plots_) {
    cp.push_back({{"x", c.x_id}, {"y", c.y_ids}, {"equal", c.equal_aspect},
                  {"autofit", c.auto_fit}, {"shaded", c.shaded}});
  }
  prefs_["custom_plots"] = std::move(cp);
  // What the launcher passed (e.g. port 3000 for the modified CARLA, --light,
  // --config) is for this session only, unless the user changed it on the page.
  json out = prefs_;
  if (prefs_cli_.is_object())
    for (auto& kv : prefs_cli_.items())
      if (out.value(kv.key(), json()) == kv.value()) {
        if (prefs_file_.contains(kv.key())) out[kv.key()] = prefs_file_[kv.key()];
        else out.erase(kv.key());
      }
  std::string err;
  if (!cfgfile::WriteFileReplace(prefs_path_, out.dump(2, ' ', false, json::error_handler_t::replace), err))
    Log("无法保存界面设置到 " + prefs_path_ + "：" + err, "warn");
}

void App::Log(const std::string& msg, const std::string& level) {
  const bool algo = level == "algo";
  const bool multiline = msg.find('\n') != std::string::npos;
  log_.push_back({level, NowStr(), msg, multiline});
  if (algo) ++log_count_algo_;
  else ++log_count_other_;
  if (level == "warn") ++log_count_warn_;
  else if (level == "error") {
    ++log_count_err_;
    ++log_errors_;
  }
  // The control algorithm's print() output (level "algo") keeps 800 lines of
  // its own: it never pushes the backend's messages out.
  int& bucket = algo ? log_count_algo_ : log_count_other_;
  if (bucket > 800) {
    auto it = std::find_if(log_.begin(), log_.end(), [algo](const LogLine& l) { return (l.level == "algo") == algo; });
    if (it != log_.end()) {
      if (it->level == "warn") --log_count_warn_;
      else if (it->level == "error") --log_count_err_;
      --bucket;
      log_.erase(it);
    }
  }
  log_scroll_ = true;
  if (!tour_dir_.empty()) std::printf("[%s] %s\n", level.c_str(), msg.c_str());
}

void App::ClearLog() {
  log_.clear();
  log_errors_ = 0;
  log_count_warn_ = log_count_err_ = log_count_algo_ = log_count_other_ = 0;
}

void App::Call(const std::string& cmd, json args, std::function<void(const json&)> on_ok,
               const std::string& busy_text) {
  if (!busy_text.empty()) busy_ = busy_text;
  const bool clears_busy = !busy_text.empty();
  be_.Request(cmd, std::move(args), [this, on_ok, clears_busy](bool ok, const json& r, const std::string& err) {
    if (clears_busy) busy_.clear();
    if (!ok) {
      Log(err, "error");
      return;
    }
    if (on_ok) on_ok(r);
  });
}

const json* App::SelectedVehicleSpec() const {
  if (vehicle_sel_ < 0 || vehicle_sel_ >= static_cast<int>(vehicles_.size())) return nullptr;
  const json& v = vehicles_[static_cast<size_t>(vehicle_sel_)];
  return v.contains("spec") && v["spec"].is_object() ? &v["spec"] : nullptr;
}

bool App::ConfigDirty() const {
  if (cfg_dirty_frame_ != frame_) {
    cfg_dirty_val_ = (cfg_ != saved_cfg_);
    cfg_dirty_frame_ = frame_;
  }
  return cfg_dirty_val_;
}

bool App::IsIdle() const {
  if (tour_ || !click_target_.empty() || !shot_name_.empty()) return false;
  if (Running() || starting_ || batch_running_ || ds_play_ || compare_play_) return false;
  if (!busy_.empty() || stop_since_ >= 0 || active_frames_ > 0) return false;
  if (const_cast<BackendClient&>(be_).PendingCount() > 0) return false;
  return true;
}

void App::PollBackend() {
  const bool got_msg = be_.Poll([this](const json& ev) { OnEvent(ev); });
  const bool got_bin = be_.PollFrames(rx_frames_);
  if (got_bin) {
    for (auto& bf : rx_frames_) {
      if (!view_on_) continue;
      if (bf.view.size() == 2 && bf.view[0] == 'p' && bf.view[1] >= '1' && bf.view[1] <= '3') {
        ViewPane& pane = panes_[bf.view[1] - '0'];
        pane.px = std::move(bf.rgb);
        pane.w = bf.w;
        pane.h = bf.h;
        pane.dirty = true;
        ++pane.frames;
      } else {
        view_pixels_ = std::move(bf.rgb);
        view_w_ = bf.w;
        view_h_ = bf.h;
        view_dirty_ = true;
        ++view_frames_;
      }
    }
  }
  if (got_msg || got_bin) active_frames_ = std::max(active_frames_, 6);
}

void App::TickMinimized() {
  ++frame_;
  PollBackend();
  StopBackendPoll();
  DatasetTick();
  BatchTick();
}

// --------------------------------------------------------------------------
// backend / connection
// --------------------------------------------------------------------------
void App::StartBackend() {
  if (Remote() || plat::IsAlive(backend_proc_)) return;  // remote: the server starts it
  stop_since_ = -1;  // the old one is gone: nothing left to wait for
  if (backend_proc_.valid()) plat::Kill(backend_proc_, true);  // gone already: just release it
  backend_rejected_ = false;
  if (!backend_problem_.empty()) {
    // Started by hand after a crash or hang: clear what the old one left in CARLA.
    backend_problem_.clear();
    recover_connect_ = true;
  }
  std::string dir = prefs_.value("backend_dir", std::string());
  std::string script = (fs::u8path(dir) / "backend_server.py").u8string();
  if (dir.empty() || !plat::FileExists(script)) {
    Log("找不到 backend_server.py，请在“连接”页设置桥接目录", "error");
    return;
  }
  std::string log_path = (fs::u8path(dir) / "backend.log").u8string();
  // Keep the log of the previous backend: after a crash it holds the reason.
  std::error_code ec;
  if (fs::exists(fs::u8path(log_path), ec)) fs::rename(fs::u8path(log_path), fs::u8path(dir) / "backend.prev.log", ec);
  std::string err;
  if (!plat::Spawn({prefs_.value("python", std::string("python")), "-u", "backend_server.py", "--port",
                    std::to_string(prefs_.value("backend_port", 57100)), "--exit-with-client"},
                   dir, log_path, backend_proc_, err)) {
    Log("启动后端失败：" + err, "error");
    return;
  }
  Log("后端已启动");
}

void App::StopBackend() {
  if (Remote()) return;  // on the server: stopped there when the SSH session ends
  if (stop_since_ >= 0) return;  // already stopping
  // The backend cleans CARLA up and exits by itself; the window keeps drawing
  // meanwhile (StopBackendPoll ends it if it does not).
  stop_asked_ = be_.Connected();
  if (stop_asked_) be_.Request("shutdown", json::object(), nullptr);
  stop_termed_ = false;
  stop_since_ = ImGui::GetTime();
  busy_ = kStoppingBackend;
}

// Done once the backend has exited (one started elsewhere: once it closed the
// connection). Asked over the connection it has 3 s; then (at once when it
// could not be asked) SIGTERM, which cleans up too (POSIX; Windows has none);
// 5 s later it is killed.
void App::StopBackendPoll() {
  if (stop_since_ < 0) return;
  const double waited = ImGui::GetTime() - stop_since_, term_at = stop_asked_ ? 3.0 : 0.0;
  const bool gone = backend_proc_.valid() ? !plat::IsAlive(backend_proc_) : !be_.Connected();
  if (!gone && waited < term_at + 5.0) {
    if (waited >= term_at && !stop_termed_) {
      stop_termed_ = true;
      plat::Terminate(backend_proc_);
    }
    busy_ = kStoppingBackend;  // (the connection it closes clears it)
    return;
  }
  stop_since_ = -1;
  be_.Disconnect();
  if (backend_proc_.valid()) plat::Kill(backend_proc_, true);  // gone already, or it had its time
  OnEvent({{"event", "disconnected"}, {"quiet", true}});  // nothing of that backend's state is valid
  if (gone) Log("后端已停止，CARLA 中的主车、传感器和交通已清理");
  else Log("后端没有按时退出，已强制结束（CARLA 中可能还留有它的主车、传感器或交通）", "warn");
}

bool App::WantsQuit() {
  if (!quit_) return false;
  if (stop_since_ < 0 && (be_.Connected() || plat::IsAlive(backend_proc_))) StopBackend();
  return stop_since_ < 0;
}

void App::RestartBackend() {
  // A hung backend cannot clean up: have it print every thread's stack into
  // its log (kept as backend.prev.log), stop it hard, start a fresh one and
  // reconnect, removing what the old one left in CARLA.
  if (Remote()) {
    // On the server: asked over the connection, it writes the stacks into its
    // log and exits; the session script there starts a fresh one, which the
    // GUI reconnects to (see FrameBody).
    if (be_.Connected()) be_.Request("restart_backend", json::object(), nullptr);
    for (int i = 0; i < 20 && be_.Connected(); ++i) glfwWaitEventsTimeout(0.1);
  } else if (plat::IsAlive(backend_proc_)) {
    // Windows has no SIGUSR1: there the backend's socket thread prints them
    // on a "dump_stacks" line (the worker, which may be what hangs, is not needed).
    if (!plat::DumpStacks(backend_proc_) && be_.Connected()) be_.Request("dump_stacks", json::object(), nullptr);
    for (int i = 0; i < 5; ++i) glfwWaitEventsTimeout(0.1);
  }
  stop_since_ = -1;  // (a 停止后端 still waiting: this ends it)
  be_.Disconnect();
  plat::Kill(backend_proc_, true);
  OnEvent({{"event", "disconnected"}, {"quiet", true}});  // same reset as a lost connection
  backend_problem_.clear();
  Log("正在重启后端 ...", "warn");
  StartBackend();
  recover_connect_ = true;
}

void App::ConnectBackend(bool quiet) {
  std::string err;
  // A quiet retry while the backend starts: a short time-out (a backend
  // listening on this machine answers at once); on Windows every refused try
  // would otherwise stall the window for all of it.
  if (!be_.Connect("127.0.0.1", prefs_.value("backend_port", 57100), err, quiet ? 50 : 300)) {
    if (!quiet) Log(err, "error");
    return;
  }
  // Remote: the SSH tunnel accepts the connection even while no backend listens
  // on the server (and closes it again): it counts once the backend answers
  // hello, which also asks for binary live view frames (and JPEG when remote).
  const bool remote = Remote();
  hello_ok_ = false;
  if (!remote) Log("已连接后端");
  // A git pull updates the Python side at once, this program only when it is
  // rebuilt: say so instead of misbehaving silently.
  json hello_args = {{"binary_frames", true}};
  if (remote) hello_args["jpeg"] = true;
  be_.Request("hello", std::move(hello_args), [this, remote](bool ok, const json& r, const std::string& err) {
    if (ok) hello_ok_ = true;
    if (ok && remote) {
      Log("已连接后端");
      LoadBackendDefaults();
      be_.Request("carsim_service", json::object(), [this](bool ok2, const json& s, const std::string&) {
        if (ok2) carsim_service_ = s;
      });
    }
    // A lost connection fails it too; only an old backend does not know the command.
    if (!ok && err.find("未知命令") == std::string::npos) return;
    const int theirs = ok && r.is_object() && r.contains("protocol") && r["protocol"].is_number_integer()
                           ? r["protocol"].get<int>() : 0;
    if (theirs != kBackendProtocol)
      Log(Fmt("界面与后端的版本不一致（界面 %d，后端 %d）：请重新编译 CoSim Studio，或把桥接目录更新到与界面相同的版本",
              kBackendProtocol, theirs), "error");
  });
  if (!remote) LoadBackendDefaults();
}

void App::LoadBackendDefaults() {
  // Always start from the backend's full defaults and lay what we already have
  // (e.g. a loaded, possibly partial config file) on top, so every section the
  // pages read exists.
  Call("default_config", json::object(), [this](const json& r) {
    json cur = cfg_.is_object() ? cfg_ : json::object();
    const bool clean = !ConfigDirty();
    cfg_defaults_ = r;
    cfg_ = r;
    cfg_.merge_patch(cur);
    ConformConfig();
    if (clean) saved_cfg_ = cfg_;  // filling in the defaults is no change of the user's
    InvalidateDirtyCache();
    RefreshDisk();
  });
  Call("rig_presets", json::object(), [this](const json& r) { rig_presets_ = r; });
}

void App::ConnectCarla(bool recover) {
  if (!be_.Connected()) ConnectBackend();
  json args = {{"host", prefs_.value("carla_host", std::string("localhost"))},
               {"port", prefs_.value("carla_port", 2000)}, {"recover", recover}};
  Call("connect", args, [this](const json& r) {
    carla_connected_ = true;
    rig_converting_ = false;  // an old rig whose conversion failed: try again with this connection
    server_info_ = r;
    run_note_.clear();  // it was about the previous connection (e.g. "CARLA 服务器已退出")
    SetWorld(r);
    if (r.contains("cosim_state") && r["cosim_state"].is_string()) run_state_ = r["cosim_state"].get<std::string>();
    map_choice_ = r.value("map", std::string());
    SavePrefs();
    RefreshAfterMapChange();
    Call("list_maps", json::object(), [this](const json& m) { maps_ = m.get<std::vector<std::string>>(); });
    Call("list_weathers", json::object(), [this](const json& w) { weathers_ = w.get<std::vector<std::string>>(); });
    RefreshVehicles();
  }, "正在连接 CARLA ...");
}

void App::SetWorld(const json& r) {
  // The "run ended, ego parked" banner is about that ego: drop it once the
  // ego is gone or replaced (map switched, ego deleted or respawned).
  if (run_note_ego_ < 0 && r.is_object()) run_note_ego_ = r.value("ego_id", 0);  // a failed start: its ego
  if (!Running() && r.is_object() && r.value("ego_id", 0) != run_note_ego_) run_note_.clear();
  world_ = r.is_object() ? r : json::object();
  // Off after a run (the ego is respawned, then parked) or for a new ego: the backend knows.
  if (world_.contains("ego_autopilot") && world_["ego_autopilot"].is_boolean()) autopilot_ = world_["ego_autopilot"].get<bool>();
  // The backend tracks CARLA's recorder (it stops it on exit, reconnect, map change and replay).
  recording_ = world_.contains("recording") && world_["recording"].is_string() &&
               !world_["recording"].get<std::string>().empty();
}

void App::RefreshWorld() {
  Call("world_info", json::object(), [this](const json& r) {
    SetWorld(r);
    // The backend's run state is authoritative (e.g. after a reconnect).
    if (r.contains("cosim_state") && r["cosim_state"].is_string()) run_state_ = r["cosim_state"].get<std::string>();
    if (!weather_dirty_) weather_edit_ = r.value("weather", json::object());  // slider changes not applied yet stay
  });
}

void App::RefreshAfterMapChange() {
  traffic_count_ = json::object();  // the backend removed its traffic (connect, map change)
  RefreshWorld();
  RefreshSpawnPoints();
  RefreshActors();
  view_on_ = false;
}

void App::RefreshDisk() {
  if (!be_.Connected()) return;  // the config pages stay open without a backend
  std::string dir = cfg_.contains("collect") ? cfg_["collect"].value("out_dir", std::string("datasets"))
                                             : std::string(".");
  Call("disk_info", {{"path", dir}}, [this](const json& r) { disk_ = r; });
}

void App::LoadMap(const std::string& name, std::function<void()> then) {
  busy_ = "正在加载地图 " + name + " ...";
  be_.Request("load_map", {{"name", name}}, [this, then](bool ok, const json& r, const std::string& err) {
    busy_.clear();
    if (!ok) {
      Log(err, "error");
      // The backend removed the ego and the traffic before loading, and may
      // have followed CARLA to the map it is on now.
      if (carla_connected_) RefreshAfterMapChange();
      return;
    }
    SetWorld(r);
    map_choice_ = r.value("map", std::string());
    Log("地图已切换为 " + r.value("map", std::string()));
    RefreshAfterMapChange();
    if (then) then();
  });
}

void App::ApplyWeatherPreset(const std::string& preset) {
  Call("set_weather", {{"preset", preset}}, [this, preset](const json& r) {
    weather_edit_ = r;
    weather_dirty_ = false;
    Log("天气：" + preset);
  });
}

void App::ApplyWeatherParams() {
  Call("set_weather", {{"params", weather_edit_}}, [this](const json& r) {
    weather_edit_ = r;
    weather_dirty_ = false;
    Log("天气参数已应用");
  });
}

void App::ApplyWorldSettings() {
  const json& w = world_edit_.is_object() ? world_edit_ : world_;
  json a = {{"synchronous", w.value("synchronous", false)},
            {"frame_dt", w.value("frame_dt", 0.0)},
            {"no_rendering", w.value("no_rendering", false)},
            {"idle_tick", w.value("idle_tick", false)}};
  Call("world_settings", a, [this](const json& r) {
    SetWorld(r);
    world_edit_ = json();
    Log("仿真设置已应用");
  });
}

void App::RefreshVehicles() {
  Call("list_vehicles", json::object(), [this](const json& r) {
    vehicles_ = r;
    const std::string want = cfg_["carla"].value("vehicle", std::string());
    vehicle_sel_ = -1;  // the old index may be another model in this list
    for (size_t i = 0; i < vehicles_.size(); ++i)
      if (vehicles_[i].value("id", std::string()) == want) vehicle_sel_ = static_cast<int>(i);
    if (vehicle_sel_ < 0 && !want.empty() && !vehicles_.empty())
      Log("这个 CARLA 里没有配置中的车型 " + want + "，请在“车辆与视角”页重新选择", "warn");
  });
}

void App::FetchVehicleSpecs(bool all) {
  json args = json::object();
  if (!all) {
    json ids = json::array();
    const std::string cur = cfg_["carla"].value("vehicle", std::string("vehicle.tesla.model3"));
    for (const std::string& id : {cur, std::string("vehicle.audi.tt"), std::string("vehicle.lincoln.mkz_2020"),
                                  std::string("vehicle.mercedes.coupe_2020"), std::string("vehicle.nissan.patrol_2021")})
      ids.push_back(id);
    args["ids"] = ids;
  }
  Call("vehicle_specs", args, [this](const json&) {
    RefreshVehicles();
    Log("车型尺寸已测量");
  }, "正在测量车型尺寸 ...");
}

void App::RefreshSpawnPoints() {
  Call("list_spawn_points", json::object(), [this](const json& r) {
    spawn_points_ = r;
    spawn_xs_.clear();
    spawn_ys_.clear();
    spawn_x0_ = spawn_y0_ = 1e30f;
    spawn_x1_ = spawn_y1_ = -1e30f;
    if (spawn_points_.is_array()) {
      spawn_xs_.reserve(spawn_points_.size());
      spawn_ys_.reserve(spawn_points_.size());
      for (const json& s : spawn_points_) {
        const float x = s.value("x", 0.0f), y = s.value("y", 0.0f);
        spawn_xs_.push_back(x);
        spawn_ys_.push_back(y);
        spawn_x0_ = std::min(spawn_x0_, x);
        spawn_x1_ = std::max(spawn_x1_, x);
        spawn_y0_ = std::min(spawn_y0_, y);
        spawn_y1_ = std::max(spawn_y1_, y);
      }
    }
  });
}

void App::SpawnEgo() {
  if (vehicle_sel_ < 0 || vehicle_sel_ >= static_cast<int>(vehicles_.size())) {
    Log("请先在车型列表里选择一款车", "warn");
    return;
  }
  std::string bp = vehicles_[static_cast<size_t>(vehicle_sel_)]["id"];
  cfg_["carla"]["vehicle"] = bp;
  std::string color;
  if (ego_custom_color_)
    color = Fmt("%d,%d,%d", static_cast<int>(ego_color_[0] * 255), static_cast<int>(ego_color_[1] * 255),
                static_cast<int>(ego_color_[2] * 255));
  json a = {{"blueprint", bp}, {"spawn_index", cfg_["carla"].value("spawn_index", 0)}, {"color", color}};
  Call("spawn_ego", a, [this](const json&) {
    autopilot_ = false;
    RefreshWorld();
    RefreshActors();
    if (view_on_) StartView();
  }, "正在生成主车 ...");
}

void App::DestroyEgo() {
  Call("destroy_ego", json::object(), [this](const json&) {
    view_on_ = false;
    RefreshWorld();
    RefreshActors();
  });
}

void App::SetSpectator(const std::string& mode) {
  Call("spectator", {{"mode", mode}}, [this](const json& r) { world_["spectator_mode"] = r; });
}

void App::SpawnTraffic() {
  json a = {{"vehicles", traffic_vehicles_}, {"walkers", traffic_walkers_}, {"seed", traffic_seed_},
            {"safe", traffic_safe_}};
  Call("spawn_traffic", a, [this](const json& r) {
    traffic_count_ = r;
    RefreshActors();
  }, "正在生成交通 ...");
}

void App::ClearTraffic() {
  Call("clear_traffic", json::object(), [this](const json&) {
    traffic_count_ = json::object();
    RefreshActors();
    Log("交通已清除");
  });
}

void App::RefreshActors() {
  Call("list_actors", {{"filter", actor_filter_.empty() ? "*" : actor_filter_}},
       [this](const json& r) { actors_ = r; });
}

void App::StartRun(const json& over, std::function<void(bool, const json&, const std::string&)> done) {
  if (vehicle_sel_ >= 0 && vehicle_sel_ < static_cast<int>(vehicles_.size()))
    cfg_["carla"]["vehicle"] = vehicles_[static_cast<size_t>(vehicle_sel_)]["id"];
  cfgfile::SyncRunDriver(cfg_);
  // The scene tab shows this run's data in the units it was started with.
  const json units = cfg_.contains("carsim") ? cfg_["carsim"].value("units", json::object()) : json::object();
  busy_ = "正在启动 ...";
  starting_ = true;
  // Remote: real CarSim runs in the CarSim service on this computer, not beside the backend.
  json run_cfg = cfg_;
  if (over.is_object()) run_cfg.merge_patch(over);  // 批量测试: this item's settings
  if (Remote() && run_cfg.contains("carsim") && !run_cfg["carsim"].value("mock", false) &&
      !run_cfg["carsim"].value("chrono", false))  // the Chrono BMW runs beside the backend
    run_cfg["carsim"]["remote"] = true;
  be_.Request("cosim_start", {{"config", run_cfg}}, [this, units, done](bool ok, const json& r, const std::string& err) {
    busy_.clear();
    starting_ = false;
    if (done) done(ok, r, err);
    if (!ok) {
      // The run did not start (e.g. an error in the control algorithm): say
      // why on the viewport and show the output.
      run_note_level_ = "error";
      run_note_ = "运行没有启动：" + err;
      Log(run_note_, "error");
      run_note_ego_ = -1;  // about the ego the failed start leaves (it respawns it), see SetWorld
      log_open_ = true;
      dock_tab_select_ = 2;
      if (carla_connected_) RefreshWorld();
      return;
    }
    // Only once the run has started: a refused start (e.g. a typo in the
    // controller) keeps the last run's curves, trail and scene to compare with.
    for (auto* h : {&h_t_, &h_speed_, &h_steer_fl_, &h_steer_fr_, &h_rt_, &h_thr_, &h_brk_, &h_u3_,
                    &h_x_, &h_y_, &h_z_, &h_yaw_, &h_pitch_, &h_roll_, &h_lane_off_, &h_lane_hdg_, &h_ctrl_ms_})
      h->clear();
    h_exports_.clear();
    h_dbg_.clear();
    for (auto& h : h_susp_) h.clear();
    trail_x_.clear();
    trail_y_.clear();
    last_tel_ = json::object();
    last_scene_ = json();
    last_vla_ = json::object();
    draw_ = json::array();
    scene_hover_.clear();
    // Step 0's collect_stats arrives before this reply: keep this run's, drop the last run's.
    const std::string root = r.is_object() && r.contains("collect") && r["collect"].is_object()
                                 ? r["collect"].value("root", std::string())
                                 : std::string();
    if (root.empty() || collect_stats_.value("root", std::string()) != root) collect_stats_ = json::object();
    run_info_ = r.is_object() ? r : json::object();
    run_info_["units"] = units;
    RefreshWorld();
  });
}

void App::RunCommand(const std::string& cmd) { Call(cmd, json::object(), nullptr); }

void App::StartView(const json& mount, float fov) {
  if (!mount.is_null()) {
    view_rig_mount_ = mount;
    view_rig_fov_ = fov;
  } else {
    view_rig_sensor_.clear();
    view_rig_mount_ = json();
  }
  SendViews();
}

// A rig sensor's mount for a view: CarSim's vehicle frame relative to the
// reference point, or, until it is converted, an older config's CARLA mount
// (relative to the car, y right), which the backend takes as it is.
json App::RigMount(const json& s) const {
  json m = {{"x", s.value("x", 0.0)}, {"y", s.value("y", 0.0)}, {"z", s.value("z", 0.0)}, {"pitch", s.value("pitch", 0.0)},
            {"yaw", s.value("yaw", 0.0)}, {"roll", s.value("roll", 0.0)}};
  if (RigLegacy()) return m;
  m["frame"] = "carsim";
  m["ref"] = cfg_.contains("sync") ? cfg_["sync"].value("reference_point", json("front_axle")) : json("front_axle");
  return m;
}

// Source id -> backend view spec ({kind, mode | mount, attrs}).
json App::PaneSpec(const std::string& source, int w, int h) const {
  const bool bev = source == "lidar" || source == "radar";
  json v = {{"width", bev ? std::min(w, h) : w}, {"height", bev ? std::min(w, h) : h}, {"fps", 10}};
  if (source.rfind("cam:", 0) == 0) {
    v["kind"] = "rgb";
    v["mode"] = source.substr(4);
  } else if (source == "semantic" || source == "depth" || source == "instance") {
    v["kind"] = source;
    v["mode"] = "hood";
  } else if (bev) {
    v["kind"] = source;
  } else if (source.rfind("rig:", 0) == 0) {
    const std::string name = source.substr(4);
    for (const json& s : const_cast<App*>(this)->RigSensors()) {
      if (s.value("name", std::string()) != name) continue;
      const std::string t = s.value("type", std::string());
      if (t != "rgb" && t != "depth" && t != "semantic" && t != "instance" && t != "lidar" && t != "radar")
        return json();  // e.g. an IMU: nothing to show as an image
      v["kind"] = t;
      v["mount"] = RigMount(s);
      v["attrs"] = s.value("attributes", json::object());
      if (t == "lidar" || t == "radar") v["width"] = v["height"] = std::min(w, h);
      return v;
    }
    return json();  // sensor no longer in the rig
  } else {
    return json();
  }
  return v;
}

std::vector<std::pair<std::string, std::string>> App::ViewSources() {
  std::vector<std::pair<std::string, std::string>> out;
  for (const ViewModeDef& m : kViewModes) out.push_back({std::string("cam:") + m.id, std::string("相机 · ") + m.name});
  for (const auto& e : std::vector<std::pair<std::string, std::string>>{
           {"semantic", "语义分割（前视）"}, {"depth", "深度（前视）"}, {"instance", "实例分割（前视）"},
           {"lidar", "激光雷达点云（俯视）"}, {"radar", "毫米波雷达（俯视）"}})
    out.push_back(e);
  static const char* kTypes[][2] = {{"rgb", "相机"}, {"depth", "深度"}, {"semantic", "语义"}, {"instance", "实例"},
                                    {"lidar", "激光雷达"}, {"radar", "毫米波雷达"}};
  for (const json& s : RigSensors()) {
    const std::string t = s.value("type", std::string());
    for (const auto& k : kTypes)
      if (t == k[0]) out.push_back({"rig:" + s.value("name", std::string()), Fmt("套件 · %s（%s）", s.value("name", std::string()).c_str(), k[1])});
  }
  return out;
}

std::string App::ViewSourceLabel(const std::string& source) {
  if (source.rfind("cam:", 0) == 0) {
    const char* id = source.c_str() + 4;
    for (const ViewModeDef& m : kViewModes)
      if (std::string(m.id) == id) return std::string("相机 · ") + m.name;
  } else if (source == "semantic") return "语义分割（前视）";
  else if (source == "depth") return "深度（前视）";
  else if (source == "instance") return "实例分割（前视）";
  else if (source == "lidar") return "激光雷达点云（俯视）";
  else if (source == "radar") return "毫米波雷达（俯视）";
  else if (source.rfind("rig:", 0) == 0) {
    const std::string name = source.substr(4);
    static const char* kTypes[][2] = {{"rgb", "相机"}, {"depth", "深度"}, {"semantic", "语义"}, {"instance", "实例"},
                                      {"lidar", "激光雷达"}, {"radar", "毫米波雷达"}};
    for (const json& s : RigSensors()) {
      if (s.value("name", std::string()) != name) continue;
      const std::string t = s.value("type", std::string());
      for (const auto& k : kTypes)
        if (t == k[0]) return Fmt("套件 · %s（%s）", name.c_str(), k[1]);
    }
  }
  return source;
}

void App::SendViews() {
  static const int kRes[][2] = {{480, 270}, {640, 360}, {960, 540}, {1280, 720}};
  // Main pane at the chosen resolution in single / 1+3 layouts; everything
  // smaller when four panes share the viewport.
  const int mw = view_layout_ == 2 ? 640 : kRes[view_res_][0], mh = view_layout_ == 2 ? 360 : kRes[view_res_][1];
  const int sw = view_layout_ == 2 ? 640 : 480, sh = view_layout_ == 2 ? 360 : 270;
  json main = {{"id", "p0"}, {"kind", "rgb"}, {"mode", view_mode_}, {"width", mw}, {"height", mh}, {"fps", 15}};
  if (!view_rig_mount_.is_null()) {
    main["mount"] = view_rig_mount_;
    main["attrs"] = {{"fov", view_rig_fov_}};
  }
  json views = json::array({main});
  const int n = view_layout_ == 0 ? 1 : 4;
  for (int i = 1; i < n; ++i) {
    json v = PaneSpec(panes_[i].source, sw, sh);
    if (v.is_null()) continue;
    v["id"] = Fmt("p%d", i);
    views.push_back(v);
    panes_[i].frames = 0;
  }
  // view_on_ follows the "views_active" event, which comes before this reply:
  // setting it here would reopen views the user closed while the call was running.
  ++views_pending_;
  be_.Request("views_set", {{"views", views}}, [this](bool ok, const json&, const std::string& err) {
    --views_pending_;
    if (!ok) Log(err, "error");
  });
}

static void UploadRgb(unsigned int& tex, int& tex_w, int& tex_h, int w, int h, const std::vector<unsigned char>& px) {
  if (w <= 0 || h <= 0 || px.size() < static_cast<size_t>(w) * static_cast<size_t>(h) * 3u) return;
  if (!tex) {
    GLuint t = 0;
    glGenTextures(1, &t);
    tex = t;
    tex_w = tex_h = 0;
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, 0x812F);  // GL_CLAMP_TO_EDGE
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, 0x812F);
  } else {
    glBindTexture(GL_TEXTURE_2D, tex);
  }
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  if (tex_w == w && tex_h == h) {
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
  } else {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, w, h, 0, GL_RGB, GL_UNSIGNED_BYTE, px.data());
    tex_w = w;
    tex_h = h;
  }
}

void App::UploadViewTexture() {
  if (view_dirty_) {
    view_dirty_ = false;
    UploadRgb(view_tex_, view_tex_w_, view_tex_h_, view_w_, view_h_, view_pixels_);
  }
  for (int i = 1; i < 4; ++i) {
    if (!panes_[i].dirty) continue;
    panes_[i].dirty = false;
    UploadRgb(panes_[i].tex, panes_[i].tex_w, panes_[i].tex_h, panes_[i].w, panes_[i].h, panes_[i].px);
  }
  for (auto& p : ds_panes_) {
    if (!p.dirty) continue;
    p.dirty = false;
    UploadRgb(p.tex, p.tex_w, p.tex_h, p.w, p.h, p.px);
  }
}

// Keyboard driving: W/S or arrow keys = throttle / brake, A/D = steer. Inputs
// ramp like a real pedal and wheel instead of jumping to full scale.
void App::UpdateKeyboardDriving() {
  if (!cfg_.contains("drive") || run_state_ != "running") return;
  const json& dr = cfg_["drive"];
  const bool cosim = dr.value("dynamics", std::string()) == "cosim";
  const bool manual = cosim ? dr.value("cosim_driver", std::string()) == "manual"
                            : dr.value("carla_driver", std::string()) == "manual";
  if (!manual) return;
  ImGuiIO& io = ImGui::GetIO();
  const float dt = io.DeltaTime;
  const bool typing = io.WantTextInput;
  auto down = [&](ImGuiKey a, ImGuiKey b) { return !typing && (ImGui::IsKeyDown(a) || ImGui::IsKeyDown(b)); };
  const bool up = down(ImGuiKey_W, ImGuiKey_UpArrow), dn = down(ImGuiKey_S, ImGuiKey_DownArrow);
  const bool lf = down(ImGuiKey_A, ImGuiKey_LeftArrow), rt = down(ImGuiKey_D, ImGuiKey_RightArrow);
  auto ramp = [dt](float& v, float target, float rate) {
    v += std::max(-rate * dt, std::min(rate * dt, target - v));
  };
  ramp(kb_throttle_, up ? 1.0f : 0.0f, up ? 1.5f : 4.0f);
  ramp(kb_brake_, dn ? 1.0f : 0.0f, dn ? 3.0f : 5.0f);
  ramp(kb_steer_, lf ? -1.0f : (rt ? 1.0f : 0.0f), (lf || rt) ? 1.2f : 2.5f);
  const double now = ImGui::GetTime();
  if (now - kb_last_send_ > 0.05) {
    kb_last_send_ = now;
    be_.Request("manual_control", {{"throttle", kb_throttle_}, {"brake", kb_brake_}, {"steer", kb_steer_}}, nullptr);
  }
}

std::string App::UserPath(const std::string& path) const {
  const std::string dir = prefs_.value("backend_dir", std::string());
  if (path.empty() || dir.empty() || fs::u8path(path).is_absolute()) return path;
  return (fs::u8path(dir) / fs::u8path(path)).lexically_normal().u8string();
}

void App::ConformConfig() {
  if (const int fixed = cfgfile::ConformConfig(cfg_, cfg_defaults_))
    Log(Fmt("配置里有 %d 个值的类型不对（多半是手改过），已改正：写成文字的数字换成数字，其余换成默认值", fixed), "warn");
}

void App::LoadConfig(const std::string& user_path) {
  const std::string path = UserPath(user_path);
  std::ifstream f(fs::u8path(path));
  json j = f ? json::parse(f, nullptr, false) : json();
  if (!j.is_object()) {
    Log("无法读取配置：" + path, "error");
    return;
  }
  // Configs from before rigs were in CarSim's vehicle frame (sensors, no
  // "frame"): mark them; the backend converts them with the measured vehicle
  // once CARLA is connected (see Frame()), the same way as for a run or the
  // command line (settings.load_dict). A rig without sensors has nothing to convert.
  if (j.contains("rig") && j["rig"].is_object() && !j["rig"].contains("frame") && j["rig"].contains("sensors") &&
      j["rig"]["sensors"].is_array() && !j["rig"]["sensors"].empty())
    j["rig"]["frame"] = "carla";
  // Like settings.load_dict (run_cosim.py): the file over the defaults, not
  // over the config loaded before. (Without the defaults yet, ConnectBackend
  // lays them under.)
  cfg_ = cfgfile::FileOverDefaults(cfg_defaults_, cfg_, j);
  rig_converting_ = false;  // a conversion that failed for the previous config: try this one
  ConformConfig();
  saved_cfg_ = cfg_;
  InvalidateDirtyCache();
  if (carla_connected_) RefreshVehicles();  // a run uses the selected vehicle: select the file's
  cfg_path_ = path;
  prefs_["last_config"] = path;
  AddRecent(path);
  SavePrefs();
  Log("已载入配置 " + path);
}

void App::AddRecent(const std::string& path) {
  json list = json::array({path});
  for (const json& p : prefs_.value("recent_configs", json::array()))
    if (p.is_string() && p.get<std::string>() != path && list.size() < 8) list.push_back(p);
  prefs_["recent_configs"] = list;
}

void App::ApplyTemplate(const std::string& id) {
  json t;
  for (const json& x : templates_.is_array() ? templates_ : json::array())
    if (x.value("id", std::string()) == id) t = x;
  Call("template_config", {{"id", id}, {"current", cfg_}}, [this, t, id](const json& r) {
    cfg_ = r;
    ConformConfig();
    // Its own file next to the open one (never over an existing file): saved with Ctrl+S / 保存.
    std::string name = id + ".json";
    for (int k = 2; fs::exists(fs::u8path(UserPath(name))); ++k) name = id + Fmt("_%d.json", k);
    cfg_path_ = name;
    saved_cfg_ = json::object();  // not saved yet
    InvalidateDirtyCache();
    Log("已按模板“" + t.value("name", id) + "”新建（CARLA 车型、CarSim 路径等本机设置保留），保存时写到 " + UserPath(name));
    if (t.value("town04_start", false)) {
      if (carla_connected_) UseTown04Start();
      else Log("连接 CARLA 后在“测试场景”页点“切到 Town04 高速起点”", "warn");
    }
  });
}

void App::SaveConfig(const std::string& user_path) {
  const std::string path = UserPath(user_path);
  cfgfile::ForSave(cfg_, prefs_.value("carla_host", std::string("localhost")), prefs_.value("carla_port", 2000));
  std::string err;
  if (!cfgfile::WriteFileReplace(path, cfg_.dump(2, ' ', false, json::error_handler_t::replace), err)) {
    Log("无法写入 " + path + "：" + err, "error");
    return;
  }
  cfg_path_ = path;
  saved_cfg_ = cfg_;
  InvalidateDirtyCache();
  prefs_["last_config"] = path;
  AddRecent(path);
  SavePrefs();
  Log("配置已保存到 " + path);
}

// --------------------------------------------------------------------------
// events pushed by the backend
// --------------------------------------------------------------------------
void App::OnEvent(const json& ev) {
  const std::string type = ev.value("event", std::string());
  if (type == "log") {
    Log(ev.value("msg", std::string()), ev.value("level", std::string("info")));
    if (ev.value("rejected", false)) backend_rejected_ = true;  // it closes the connection now
  } else if (type == "cosim_state") {
    run_state_ = ev.value("state", std::string());
    // Say clearly why a run ended on its own; a parked car otherwise looks stuck.
    if (run_state_ == "finished" || run_state_ == "error") {
      const double dur = cfg_.contains("sync") ? cfg_["sync"].value("duration", 0.0) : 0.0;
      const double t = last_tel_.value("t", 0.0);
      if (run_state_ == "error" && starting_) {
        return;  // a failed start: the cosim_start reply says why ("运行没有启动")
      } else if (run_state_ == "error") {
        run_note_level_ = "error";
        run_note_ = RunErrorNote(ev.value("detail", std::string()));
      } else if (!ev.value("detail", std::string()).empty()) {
        const std::string why = ev.value("detail", std::string());
        run_note_level_ = "warn";
        run_note_ = "运行已结束：" + why + "，主车已停车。";
        if (why.rfind("达到设定的运行时长", 0) == 0) run_note_ += "要一直运行，把“驾驶模式 → 运行时长”设为 0。";
      } else if (dur > 0 && t >= dur - 0.25) {
        run_note_level_ = "warn";
        run_note_ = Fmt("运行已结束：达到设定的运行时长 %.0f s，主车已停车。要一直运行，把“驾驶模式 → 运行时长”设为 0。", dur);
      } else {
        run_note_level_ = "warn";
        run_note_ = "运行已结束（CarSim 到达结束时间或采集达到上限），主车已停车。";
      }
      run_note_ego_ = world_.value("ego_id", 0);
      Log(run_note_, run_note_level_);
    } else {
      run_note_.clear();
    }
    if (!Running()) {
      // The car is parked now: clear the live readouts so the viewport HUD
      // does not keep showing the last speed (the plots keep the history).
      last_tel_ = json::object();
      if (carla_connected_) {  // not after "carla_lost": that world is gone
        RefreshWorld();
        RefreshDisk();
      }
      if (panel_ == kPanelDataset && be_.Connected()) DatasetRefresh();  // a collection may have added a session
      kb_throttle_ = kb_brake_ = kb_steer_ = 0;
    }
  } else if (type == "telemetry") {
    last_tel_ = ev.value("data", json::object());
    if (last_tel_.contains("draw")) {  // new lines of the algorithm (self.draw): kept until the next ones
      if (last_tel_["draw"].is_array()) draw_ = std::move(last_tel_["draw"]);
      last_tel_.erase("draw");
    }
    if (last_tel_.contains("scene")) {  // big: keep it out of the per-frame readouts
      if (last_tel_["scene"].is_object()) last_scene_ = std::move(last_tel_["scene"]);
      last_tel_.erase("scene");
    }
    if (last_tel_.contains("vla")) {
      if (last_tel_["vla"].is_object()) last_vla_ = std::move(last_tel_["vla"]);
      last_tel_.erase("vla");
    }
    // Defence in depth: a number the backend could not send (NaN) arrives as
    // null; the readers below expect numbers.
    for (auto& kv : last_tel_.items()) {
      if (kv.value().is_null()) kv.value() = 0.0;
      if (kv.value().is_array())
        for (auto& e : kv.value()) if (e.is_null()) e = 0.0;
    }
    const json& d = last_tel_;
    const float nan_f = std::numeric_limits<float>::quiet_NaN();
    h_t_.push(d.value("t", 0.0f), kHist);
    const json& loc = RefArr(d, "location");
    const json& rot = RefArr(d, "rotation");
    if (loc.size() >= 2) {
      trail_x_.push(static_cast<float>(appui::NumAt(loc, 0)), 6000);
      trail_y_.push(static_cast<float>(appui::NumAt(loc, 1)), 6000);
    }
    // Prefer CarSim global ego pose (origin = spawn point, y left) when scene carries it.
    const json& eg = last_scene_.is_object() ? RefObj(last_scene_, "ego") : kEmptyObject;
    auto eg_or = [&](const char* k, float fallback) {
      auto it = eg.find(k);
      return it != eg.end() && it->is_number() ? it->get<float>() : fallback;
    };
    h_x_.push(eg_or("X", loc.size() > 0 ? static_cast<float>(appui::NumAt(loc, 0)) : nan_f), kHist);
    h_y_.push(eg_or("Y", loc.size() > 1 ? static_cast<float>(appui::NumAt(loc, 1)) : nan_f), kHist);
    h_z_.push(eg_or("Z", loc.size() > 2 ? static_cast<float>(appui::NumAt(loc, 2)) : nan_f), kHist);
    h_yaw_.push(eg_or("Yaw", rot.size() > 1 ? static_cast<float>(appui::NumAt(rot, 1)) : nan_f), kHist);
    h_pitch_.push(eg_or("Pitch", rot.size() > 0 ? static_cast<float>(appui::NumAt(rot, 0)) : nan_f), kHist);
    h_roll_.push(eg_or("Roll", rot.size() > 2 ? static_cast<float>(appui::NumAt(rot, 2)) : nan_f), kHist);
    const json& ln = last_scene_.is_object() ? RefObj(last_scene_, "lane") : kEmptyObject;
    auto ln_num = [&](const char* k) {
      auto it = ln.find(k);
      return it != ln.end() && it->is_number() ? it->get<float>() : nan_f;
    };
    h_lane_off_.push(ln_num("offset"), kHist);
    h_lane_hdg_.push(ln_num("heading_err"), kHist);
    auto cms = d.find("ctrl_ms");
    h_ctrl_ms_.push(cms != d.end() && cms->is_number() ? cms->get<float>() : nan_f, kHist);
    h_speed_.push(d.value("speed_kmh", 0.0f), kHist);
    h_rt_.push(d.value("rt_factor", 0.0f), kHist);
    // The telemetry has CARLA's wheel angles (+ = right): shown + = left like CarSim's Steer_L1 / Steer_R1.
    const json& st = RefArr(d, "wheel_steer");
    h_steer_fl_.push(st.size() > 0 ? -static_cast<float>(appui::NumAt(st, 0)) : 0.0f, kHist);
    h_steer_fr_.push(st.size() > 1 ? -static_cast<float>(appui::NumAt(st, 1)) : 0.0f, kHist);
    const json& su = RefArr(d, "wheel_suspension_mm");
    for (size_t i = 0; i < 4; ++i) h_susp_[i].push(su.size() > i ? static_cast<float>(appui::NumAt(su, i)) : 0.0f, kHist);
    const json& a = RefArr(d, "action");
    h_thr_.push(a.size() > 0 ? static_cast<float>(appui::NumAt(a, 0)) : 0.0f, kHist);
    h_brk_.push(a.size() > 1 ? static_cast<float>(appui::NumAt(a, 1)) : 0.0f, kHist);
    h_u3_.push(a.size() > 2 ? static_cast<float>(appui::NumAt(a, 2)) : 0.0f, kHist);
    // CarSim export variables (Vx, Vy, Ax, Ay, AVz, Beta, ...) for custom X-Y plotting.
    const json& ex = RefObj(d, "exports");
    if (!ex.empty())
      for (const auto& kv : ex.items())
        if (kv.value().is_number() && h_exports_.size() < 64 &&
            std::none_of(h_exports_.begin(), h_exports_.end(), [&](const auto& sr) { return sr.first == kv.key(); }))
          h_exports_.push_back({kv.key(), SlidingVec(h_t_.size() - 1, nan_f)});
    for (auto& sr : h_exports_) {
      auto eit = ex.find(sr.first);
      const bool has = eit != ex.end() && eit->is_number();
      sr.second.push(has ? eit->get<float>() : nan_f, kHist);
    }
    // The algorithm's self.debug: a series per name (a new name starts with NaN before it; not given: NaN).
    const json& dbg = RefObj(d, "debug");
    if (!dbg.empty())
      for (const auto& kv : dbg.items())
        if (h_dbg_.size() < 32 &&
            std::none_of(h_dbg_.begin(), h_dbg_.end(), [&](const auto& sr) { return sr.first == kv.key(); }))
          h_dbg_.push_back({kv.key(), SlidingVec(h_t_.size() - 1, nan_f)});
    for (auto& sr : h_dbg_) {
      auto dit = dbg.find(sr.first);
      const bool has = dit != dbg.end() && dit->is_number();
      sr.second.push(has ? dit->get<float>() : nan_f, kHist);
    }
    // In .sim import order: only the default 3 are known to be [油门, 制动, 方向盘角].
    n_imports_ = static_cast<int>(a.size());
    imports_named_ = d.value("dynamics", std::string()) != "CarSim" || n_imports_ == 3;
  } else if (type == "collect_stats") {
    collect_stats_ = ev;
  } else if (type == "frame") {
    const std::string vid = ev.value("view", std::string("p0"));
    if (vid.size() == 2 && vid[1] >= '1' && vid[1] <= '3') {
      ViewPane& pane = panes_[vid[1] - '0'];
      if (view_on_ && FramePixels(ev, pane.px, pane.w, pane.h)) {
        pane.dirty = true;
        ++pane.frames;
      }
    } else if (view_on_ && FramePixels(ev, view_pixels_, view_w_, view_h_)) {
      view_dirty_ = true;
      ++view_frames_;
    }
  } else if (type == "progress") {
    const int done = ev.value("done", 0), total = ev.value("total", 1);
    if (done < total) busy_ = Fmt("正在测量车型尺寸 %d/%d", done + 1, total);
  } else if (type == "busy") {
    busy_task_ = ev.value("task", std::string());
    busy_secs_ = ev.value("seconds", 0.0);
    busy_carla_gone_ = ev.value("carla_gone", false);
    busy_where_ = ev.value("where", std::string());
    busy_seen_ = ImGui::GetTime();
  } else if (type == "carla_lost") {
    // The CARLA server is gone: nothing of that world exists any more.
    carla_connected_ = false;
    view_on_ = false;
    recording_ = false;  // the recorder runs inside CARLA
    world_ = json::object();
    world_edit_ = json();
    weather_dirty_ = false;
    last_tel_ = json::object();
    run_note_level_ = "error";
    run_note_ego_ = 0;
    run_note_ = ev.value("reason", std::string()) + "。重新启动 CARLA 后点“连接”。";
  } else if (type == "ego_changed") {
    RefreshWorld();  // a replay moved on to the next recorded ego
  } else if (type == "ego_lost") {
    // CARLA removed the ego by itself (e.g. it fell off the map): say so, and
    // keep saying it until there is a new ego.
    world_["ego_id"] = 0;
    run_note_ego_ = 0;
    if (run_note_.empty()) {
      run_note_level_ = "warn";
      run_note_ = ev.value("reason", std::string()) + "。请重新生成主车。";
    }
  } else if (type == "views_active") {
    // The backend says which live views exist (e.g. none after a failed respawn).
    view_on_ = !ev.value("ids", json::array()).empty();
    view_frames_ = 0;  // a new set of views: count its own frames
  } else if (type == "export_progress") {
    ds_export_done_ = ev.value("done", 0);
    ds_export_total_ = ev.value("total", 0);
  } else if (type == "export_done") {
    ds_exporting_ = false;
    ds_export_result_ = ev;
    if (ev.value("ok", false)) {
      const json res = ev.value("result", json::object());  // (const json: never operator[] a missing key)
      Log(Fmt("导出完成：%s", res.value("out", std::string()).c_str()));
      if (res.contains("warning")) Log(res.value("warning", std::string()), "warn");
    } else {
      Log("导出失败：" + ev.value("error", std::string()), "error");
    }
  } else if (type == "carsim_service") {
    carsim_service_ = ev;
  } else if (type == "disconnected") {
    carsim_service_ = json::object();
    starting_ = false;
    // Nothing the backend owned is valid any more: never stay "running" or busy.
    carla_connected_ = false;
    if (Running()) run_state_ = "error";
    world_ = json::object();
    traffic_count_ = json::object();
    busy_.clear();
    rig_converting_ = false;
    view_on_ = false;
    recording_ = false;  // a backend that exits stops it; the next connect reports the state
    ds_play_ = false;
    ds_pending_ = 0;
    ds_dirty_ = false;
    ds_exporting_ = false;
    ds_sessions_ = json();  // listed again by the next backend
    disk_ = json::object();  // that backend's free space
    world_edit_ = json();
    weather_dirty_ = false;
    last_tel_ = json::object();
    busy_task_.clear();
    // (Not the one 停止后端 ended; remote: nor a tunnel with no backend behind it yet.)
    if (!ev.contains("quiet") && stop_since_ < 0 && (hello_ok_ || !Remote())) Log("与后端的连接断开了", "error");
    hello_ok_ = false;
  }
}
