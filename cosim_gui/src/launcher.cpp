// Remote launcher: lifecycle, logging, process orchestration, and state machine.
#include "launcher.h"
#include "launcher_internal.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <thread>

#include "platform.h"
#include "ui_kit.h"

namespace fs = std::filesystem;
using namespace launcher_detail;

// ============================================================================
// lifecycle
// ============================================================================
Launcher::Launcher() { t0_ = phase_t_ = start_t_ = Clock::now(); }

Launcher::~Launcher() {
  // The job objects / process groups end everything anyway; do it in order.
  if (gui_proc_ && gui_proc_->Running()) {
    gui_proc_->RequestClose();
    for (int i = 0; i < 30 && gui_proc_->Running(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (service_proc_) service_proc_->Kill();
  if (ssh_) {
    ssh_->CloseStdin();
    for (int i = 0; i < 30 && ssh_->Running(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    ssh_->Kill();
  }
  if (gui_proc_) gui_proc_->Kill();
  if (probe_) probe_->Kill();
  if (pip_) pip_->Kill();
  if (!tour_dir_.empty()) WriteState();
  if (log_fp_) {
    std::fclose(log_fp_);
    log_fp_ = nullptr;
  }
}

void Launcher::Init(const std::vector<std::string>& args) {
  plat::NetInit();
  dir_ = plat::ExecutableDir();
  const fs::path d = fs::u8path(dir_);
  ssh_dir_ = U8(d / "ssh");
  key_ = U8(d / "ssh" / "remote_key");
  known_ = U8(d / "ssh" / "known_hosts");
  service_ = U8(d / "service" / "carsim_service.py");
#ifdef _WIN32
  gui_exe_ = U8(d / "carla_cosim_studio.exe");
  const std::string local_app = EnvDir(L"LOCALAPPDATA");
  fs::path st = fs::u8path(local_app.empty() ? dir_ : local_app) / "carla_cosim_studio";
  // The children print UTF-8 (the CarSim service reads these too).
  SetEnvironmentVariableW(L"PYTHONIOENCODING", L"utf-8");
  SetEnvironmentVariableW(L"PYTHONUNBUFFERED", L"1");
#else
  gui_exe_ = U8(d / "carla_cosim_studio");
  const char* xdg = std::getenv("XDG_CACHE_HOME");
  const char* home = std::getenv("HOME");
  fs::path st = (xdg && *xdg ? fs::path(xdg) : fs::path(home ? home : "/tmp") / ".cache") / "carla_cosim_studio";
  setenv("PYTHONIOENCODING", "utf-8", 1);
  setenv("PYTHONUNBUFFERED", "1", 1);
#endif
  settings_path_ = U8(d / "remote_launcher.json");
  notes_ = U8(d / u8"使用说明.txt");
  std::error_code ec;
  fs::create_directories(st, ec);
  state_dir_ = U8(st);
  log_path_ = U8(st / "remote_launch.log");
  fs::rename(fs::u8path(log_path_), fs::u8path(log_path_ + ".prev"), ec);
  if (log_fp_) std::fclose(log_fp_);
  log_fp_ = OpenFile(log_path_, "ab");

  std::string script = "main";
  for (size_t i = 1; i < args.size(); ++i) {
    const std::string& a = args[i];
    auto next = [&](std::string& v) {
      if (i + 1 < args.size()) v = args[++i];
    };
    std::string v;
    if (a == "--tour") next(tour_dir_);
    else if (a == "--tour-script") next(script);
    else if (a == "--gui-arg") { next(v); gui_extra_.push_back(v); }
    else if (a == "--no-auto-start") auto_start_ = false;
    else if (a == "--local-ports") {  // tests on the server itself: its own ports are taken
      next(v);
      std::sscanf(v.c_str(), "%d,%d", &local_gui_port_, &local_carsim_port_);
    }
  }
  ui::SetRecordTargets(!tour_dir_.empty());
  LoadSettings();
  checks_.resize(5);
  checks_[kFiles].name = "启动包文件";
  checks_[kSsh].name = "SSH 客户端";
  checks_[kPython].name = "Python";
  checks_[kNumpy].name = "numpy";
  checks_[kPorts].name = "本机端口";
  Log(kLauncher, kInfo, "启动器目录：" + dir_);
  if (!tour_dir_.empty()) BuildTour(script);
  StartChecks();
}

bool Launcher::ThemeChanged() {
  const bool c = theme_changed_;
  theme_changed_ = false;
  return c;
}

int Launcher::TakeWindowRequest() {
  const int r = window_request_;
  window_request_ = 0;
  return r;
}

std::string Launcher::WindowTitle() const {
  switch (phase_) {
    case Phase::Ready: return "远程仿真 · 就绪";
    case Phase::Connecting:
    case Phase::Starting: return "远程仿真 · 正在启动";
    case Phase::Failed: return "远程仿真 · 出错";
    default: return "远程仿真启动器";
  }
}

bool Launcher::Animating() const {
  return phase_ == Phase::Checking || phase_ == Phase::Connecting || phase_ == Phase::Starting ||
         phase_ == Phase::Stopping || pip_ != nullptr || reconnect_pending_ || !tour_dir_.empty() ||
         (phase_ == Phase::Ready && gui_.st == St::Busy);
}

bool Launcher::Running() const {
  return phase_ == Phase::Connecting || phase_ == Phase::Starting || phase_ == Phase::Ready ||
         phase_ == Phase::Stopping;
}

double Launcher::Since(Clock::time_point t) const {
  return std::chrono::duration<double>(Clock::now() - t).count();
}

void Launcher::SetPhase(Phase p) {
  phase_ = p;
  phase_t_ = Clock::now();
}

void Launcher::Log(int src, int lvl, const std::string& text) {
  log_.push_back({NowText(), src, lvl, text});
  if (log_.size() > 4000) log_.erase(log_.begin(), log_.begin() + 1000);
  static const char* kSrc[] = {"启动器", "云端", "CarSim", "界面"};
  static const char* kLvl[] = {"", "", "[警告] ", "[错误] "};
  if (!log_fp_ && !log_path_.empty()) log_fp_ = OpenFile(log_path_, "ab");
  if (log_fp_) {
    std::fprintf(log_fp_, "%s %s  %s%s\n", log_.back().time.c_str(), kSrc[src], kLvl[lvl], text.c_str());
    std::fflush(log_fp_);
  }
}

// ============================================================================
// start / stop
// ============================================================================
void Launcher::Start() {
  if (Running()) return;
  CheckPorts();  // an old tunnel may have come up since the check
  if (checks_[kPorts].st != St::Ok) {
    Log(kLauncher, kErr, "本机端口" + checks_[kPorts].detail);
    SetPhase(Phase::Idle);
    return;
  }
  fail_title_ = fail_hint_ = stop_note_ = ssh_error_ = server_name_ = "";
  cloud_ = {St::Busy, "正在连接…"};
  svc_ = {St::Idle, "等待云端连接"};
  gui_ = {St::Idle, "等待云端就绪"};
  tunnel_up_ = server_ready_ = ready_once_ = reconnect_pending_ = service_started_ = false;
  reconnects_ = 0;
  start_t_ = Clock::now();
  PrepareKey();
  Log(kLauncher, kInfo, "连接云端服务器 " + user_ + "@" + host_ + "（端口 " + std::to_string(port_) + "）…");
  SetPhase(Phase::Connecting);
  StartSsh();
}

void Launcher::StartSsh() {
  ssh_ = std::make_unique<plat::Child>();
  tunnel_up_ = false;
  ssh_error_.clear();
  ssh_fatal_ = false;
  const std::string gl = std::to_string(local_gui_port_), cl = std::to_string(local_carsim_port_);
  // -F none: nothing from the user's own .ssh\config. The key and known_hosts by
  // relative names (cwd = their folder, see PrepareKey): UserKnownHostsFile splits at spaces.
  std::vector<std::string> argv = {ssh_exe_, "-F", "none", "-i", "remote_key", "-p", std::to_string(port_),
                                   "-o", "UserKnownHostsFile=known_hosts", "-o", "StrictHostKeyChecking=yes",
                                   "-o", "BatchMode=yes", "-o", "IdentitiesOnly=yes",
                                   "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=3",
                                   "-o", "ExitOnForwardFailure=yes", "-o", "ConnectTimeout=20",
                                   "-o", "LogLevel=ERROR", "-T",
                                   "-L", gl + ":127.0.0.1:57120", "-L", cl + ":127.0.0.1:57121",
                                   user_ + "@" + host_};
  std::string err;
  next_probe_t_ = Clock::now() + std::chrono::seconds(2);
  if (!ssh_->Start(argv, ssh_cwd_, true, err)) {
    ssh_.reset();
    Fail("没能启动 SSH", err);
  }
}

void Launcher::RunService() {
  service_started_ = true;
  service_proc_ = std::make_unique<plat::Child>();
  std::vector<std::string> argv = py_argv_;
  for (const std::string& a : {std::string("-u"), std::string("carsim_service.py"), std::string("--port"),
                               std::to_string(local_carsim_port_)})
    argv.push_back(a);
  std::string err;
  if (!service_proc_->Start(argv, U8(fs::u8path(dir_) / "service"), true, err)) {
    service_proc_.reset();
    svc_ = {St::Fail, "没能启动：" + err};
    Log(kService, kErr, "没能启动 CarSim 服务：" + err);
    return;
  }
  svc_ = {St::Busy, "正在连接云端…"};
  Log(kService, kInfo, "CarSim 服务已启动（" + (py_argv_.size() > 1 ? "py -3" : py_exe_) + "）");
}

void Launcher::StartGui() {
  gui_proc_ = std::make_unique<plat::Child>();
  std::vector<std::string> argv = {gui_exe_, "--auto-connect"};
  argv.insert(argv.end(), gui_extra_.begin(), gui_extra_.end());
  std::string err;
  // Its output into the log: normally only errors (e.g. no OpenGL 3 on an old graphics driver).
  if (!gui_proc_->Start(argv, dir_, true, err)) {
    gui_proc_.reset();
    gui_ = {St::Fail, "没能打开：" + err};
    Log(kGui, kErr, "没能打开仿真界面：" + err);
    return;
  }
  gui_ = {St::Busy, "正在打开…"};
  Log(kGui, kInfo, "打开仿真界面");
}

void Launcher::Stop(const std::string& why, bool gui_closed) {
  if (!Running() || phase_ == Phase::Stopping) return;
  stop_note_ = why;
  stopping_gui_closed_ = gui_closed;
  Log(kLauncher, kInfo, why + "：断开云端连接…");
  if (service_proc_) service_proc_->Kill();
  if (gui_proc_ && gui_proc_->Running()) gui_proc_->RequestClose();
  if (ssh_) ssh_->CloseStdin();  // the server's session ends in order and stops the backend
  reconnect_pending_ = false;
  stop_deadline_ = Clock::now() + std::chrono::seconds(4);
  SetPhase(Phase::Stopping);
}

void Launcher::Fail(const std::string& title, const std::string& hint) {
  fail_title_ = title;
  fail_hint_ = hint;
  Log(kLauncher, kErr, title + (hint.empty() ? "" : "：" + hint));
  if (service_proc_) service_proc_->Kill();
  if (ssh_) {
    ssh_->CloseStdin();
    ssh_->Kill();
  }
  if (cloud_.st == St::Busy) cloud_.st = St::Fail;
  if (svc_.st == St::Busy || svc_.st == St::Ok) svc_ = {St::Idle, "已停止"};
  SetPhase(Phase::Failed);
  window_request_ = 2;
}

// ============================================================================
// per frame
// ============================================================================
void Launcher::OnCloudLine(const std::string& line) {
  const bool error = StartsWith(line, "[错误]");  // the server's own: e.g. its CARLA port is taken
  bool fatal = false;
  const std::string hint = SshHint(line, &fatal);
  // The first lasting reason stays (ssh follows a bad key file with "Permission denied").
  if ((error || !hint.empty()) && !ssh_fatal_) {
    ssh_error_ = error ? line.substr(std::string("[错误]").size()) : hint;
    ssh_fatal_ = error || fatal;
  }
  Log(kCloud, error || !hint.empty() ? kErr : kInfo, line);
  if (StartsWith(line, "已连上云端服务器")) {
    tunnel_up_ = true;
    const size_t a = line.find("（"), b = line.rfind("）");
    if (a != std::string::npos && b != std::string::npos && b > a) server_name_ = line.substr(a + 3, b - a - 3);
  }
  if (line == "就绪") {
    if (reconnects_ > 0) Log(kLauncher, kOk, "已重新连上云端（重连 " + std::to_string(reconnects_) + " 次）");
    server_ready_ = ready_once_ = true;
    reconnects_ = 0;
  } else if (Contains(line, "正在启动 CARLA")) {
    cloud_.detail = "正在启动 CARLA（首次约 1 分钟）";
  } else if (Contains(line, "已等待")) {
    // keeps the detail, the banner shows the time
  } else if (line == "CARLA 已就绪") {
    cloud_.detail = "CARLA 已就绪，正在启动后端";
  } else if (line == "后端已就绪") {
    cloud_.detail = "就绪";
  } else if (Contains(line, "后端正在重启")) {
    cloud_ = {St::Busy, "后端正在重启"};
  } else if (StartsWith(line, "后端已退出")) {
    cloud_ = {St::Warn, "后端退出了，正在重新启动"};
  } else if (Contains(line, "上一次的连接")) {
    cloud_.detail = "结束云端上一次的连接";
  }
}

void Launcher::OnServiceLine(const std::string& line) {
  int lvl = kInfo;
  if (StartsWith(line, "已连上云端")) {
    svc_ = {St::Ok, "已连上云端，等待运行"};
    lvl = kOk;
  } else if (StartsWith(line, "运行开始")) {
    svc_ = {St::Ok, "运行中"};
  } else if (line == "运行结束") {
    svc_ = {St::Ok, "已连上云端，等待运行"};
  } else if (StartsWith(line, "正在连接云端")) {
    svc_ = {St::Busy, "正在连接云端…"};
  } else if (StartsWith(line, "连接断开")) {
    svc_ = {St::Busy, "连接断开，正在重连…"};
    lvl = kWarn;
  } else if (StartsWith(line, "另一个 CarSim 服务")) {
    svc_ = {St::Fail, "另一台电脑的 CarSim 服务连上了云端"};
    lvl = kErr;
  } else if (!StartsWith(line, "已退出")) {
    lvl = kWarn;  // CarSim's own errors (the .sim, the solver) come as plain lines
  }
  Log(kService, lvl, line);
}

void Launcher::OnGuiLine(const std::string& line) {
  if (StartsWith(line, "fonts: ")) return;  // which font files it found: nothing for the user
  const bool err = StartsWith(line, "[error]") || StartsWith(line, "GLFW") || Contains(line, "error:");
  const bool warn = StartsWith(line, "[warn]") || StartsWith(line, "warning");
  Log(kGui, err ? kErr : warn ? kWarn : kInfo, line);
}

void Launcher::Update() {
  ++frame_;
  // numpy install
  if (pip_) {
    for (auto& l : pip_->TakeLines()) Log(kLauncher, kInfo, "pip: " + l);
    if (!pip_->Running()) {
      for (auto& l : pip_->TakeLines()) Log(kLauncher, kInfo, "pip: " + l);
      const int rc = pip_->ExitCode();
      pip_.reset();
      Log(kLauncher, rc == 0 ? kOk : kErr, rc == 0 ? "numpy 安装完成" : "numpy 安装失败（pip 退出码 " + std::to_string(rc) + "），原因见上面 pip 的输出");
      StartChecks();
    }
  }
  if (phase_ == Phase::Checking) {
    UpdateChecks();
    return;
  }

  // ---- children's output ----
  if (ssh_) for (auto& l : ssh_->TakeLines()) OnCloudLine(l);
  if (service_proc_) for (auto& l : service_proc_->TakeLines()) OnServiceLine(l);
  if (gui_proc_) for (auto& l : gui_proc_->TakeLines()) OnGuiLine(l);

  if (phase_ == Phase::Stopping) {
    const bool ssh_alive = ssh_ && ssh_->Running();
    const bool gui_alive = gui_proc_ && gui_proc_->Running();
    if ((!ssh_alive && !gui_alive) || Clock::now() > stop_deadline_) {
      if (ssh_) {
        for (auto& l : ssh_->TakeLines()) OnCloudLine(l);
        ssh_->Kill();
      }
      if (gui_proc_) {
        gui_proc_->Kill();
        for (auto& l : gui_proc_->TakeLines()) OnGuiLine(l);
      }
      ssh_.reset();
      service_proc_.reset();
      gui_proc_.reset();
      cloud_ = {St::Idle, "已断开"};
      svc_ = {St::Idle, "已停止"};
      gui_ = {St::Idle, stopping_gui_closed_ ? "已关闭" : "已关闭"};
      Log(kLauncher, kOk, "已断开云端连接（共运行 " + Elapsed(Since(start_t_)) + "）");
      SetPhase(Phase::Stopped);
      window_request_ = 2;
    }
    return;
  }
  // The GUI closed while nothing runs (e.g. after a failure): forget it, "重试" opens a new one.
  if (!Running() && gui_proc_ && !gui_proc_->Running()) {
    gui_proc_->Kill();
    for (auto& l : gui_proc_->TakeLines()) OnGuiLine(l);
    gui_proc_.reset();
    gui_ = {St::Idle, "已关闭"};
    Log(kGui, kInfo, "仿真界面已关闭");
  }
  if (!Running()) return;

  // ---- ssh ----
  if (reconnect_pending_) {
    if (Clock::now() >= reconnect_at_) {
      reconnect_pending_ = false;
      Log(kLauncher, kInfo, "重新连接云端（第 " + std::to_string(reconnects_) + " 次）…");
      StartSsh();
    }
  } else if (ssh_ && !ssh_->Running()) {
    for (auto& l : ssh_->TakeLines()) OnCloudLine(l);
    const int rc = ssh_->ExitCode();
    ssh_.reset();
    const bool had_tunnel = tunnel_up_;
    tunnel_up_ = server_ready_ = false;
    Log(kCloud, kWarn, "与云端的连接断开了（ssh 退出码 " + std::to_string(rc) + "）");
    // Connected before (a network hiccup, the server's session replaced...): again,
    // a few times. Never connected: the reason is permanent until fixed (key, network).
    if ((had_tunnel || ready_once_) && !ssh_fatal_ && reconnects_ < kMaxReconnects) {
      static const int kDelay[kMaxReconnects] = {3, 5, 10, 20, 30};  // s: about a minute in all
      reconnect_pending_ = true;
      reconnect_at_ = Clock::now() + std::chrono::seconds(kDelay[reconnects_]);
      ++reconnects_;
      cloud_ = {St::Warn, "连接断了，正在重连（第 " + std::to_string(reconnects_) + " 次）"};
      if (phase_ == Phase::Ready) gui_.detail = "已打开（等待云端重新连上）";
      return;
    }
    Fail(had_tunnel ? "与云端的连接断开了" : "没能连上云端服务器",
         !ssh_error_.empty() ? ssh_error_
                             : "网络不稳定或云服务器没有响应。检查网络后点“重试”；运行日志里有云端的提示。");
    return;
  }

  // Tunnel up: the server's first line; a probe of the local port as a fallback.
  if (!tunnel_up_ && ssh_ && Clock::now() >= next_probe_t_) {
    next_probe_t_ = Clock::now() + std::chrono::seconds(2);
    std::string err;
    plat::Socket s = plat::TcpConnect("127.0.0.1", local_gui_port_, err, 150);
    if (s != plat::kInvalidSocket) {
      plat::CloseSocket(s);
      tunnel_up_ = true;
    }
  }
  if (phase_ == Phase::Connecting) {
    if (tunnel_up_) {
      Log(kLauncher, kOk, "已连上云端" + (server_name_.empty() ? "" : "（" + server_name_ + "）"));
      cloud_ = {St::Busy, cloud_.detail == "正在连接…" ? "正在启动云端程序" : cloud_.detail};
      SetPhase(Phase::Starting);
    } else if (Since(phase_t_) > kConnectTimeout) {
      Fail("没能连上云端服务器", ssh_error_.empty() ? "90 秒内没有连上：检查网络；云服务器可能已关机或已到期。" : ssh_error_);
      return;
    }
  }
  if (phase_ == Phase::Starting || phase_ == Phase::Ready) {
    // Once per start: after a crash it waits for the button (the reason, e.g. the .sim, stays until fixed).
    if (tunnel_up_ && !service_proc_ && !service_started_) RunService();
    if (server_ready_ && cloud_.st != St::Ok) cloud_ = {St::Ok, "就绪" + (server_name_.empty() ? "" : "（" + server_name_ + "）")};
  }
  if (phase_ == Phase::Starting) {
    if (server_ready_) {
      Log(kLauncher, kOk, "云端就绪（用时 " + Elapsed(Since(start_t_)) + "）");
      SetPhase(Phase::Ready);
      if (!gui_proc_) StartGui();
    } else if (Since(phase_t_) > kReadyTimeout && !reconnect_pending_) {
      Fail("云端一直没有就绪", "7 分钟内云端没有准备好（CARLA 或后端没有启动成功）。运行日志里有云端的提示；可以点“重试”，还不行请联系管理员。");
      return;
    }
  }

  // ---- CarSim service ----
  if (service_proc_ && !service_proc_->Running()) {
    for (auto& l : service_proc_->TakeLines()) OnServiceLine(l);
    const int rc = service_proc_->ExitCode();
    service_proc_.reset();
    if (svc_.st != St::Fail) svc_ = {St::Fail, "已退出（退出码 " + std::to_string(rc) + "）"};
    Log(kService, kErr, "CarSim 服务退出了（退出码 " + std::to_string(rc) + "），原因见上面的输出");
  }

  // ---- GUI ----
  if (gui_proc_) {
    if (gui_proc_->Running()) {
      if (gui_.st == St::Busy && Since(phase_t_) > 2.0) gui_ = {St::Ok, "已打开"};  // (it opens in front)
    } else {
      const int rc = gui_proc_->ExitCode();
      gui_proc_->Kill();  // joins its output
      for (auto& l : gui_proc_->TakeLines()) OnGuiLine(l);
      gui_proc_.reset();
      gui_ = {rc == 0 ? St::Idle : St::Warn, rc == 0 ? "已关闭" : "异常退出（退出码 " + std::to_string(rc) + "）"};
      Log(kGui, rc == 0 ? kInfo : kWarn, rc == 0 ? "仿真界面已关闭" : "仿真界面异常退出（退出码 " + std::to_string(rc) + "）");
      Stop("仿真界面已关闭", true);
    }
  }
}

void Launcher::AskQuit() {
  if (Running() && phase_ != Phase::Stopping) ask_quit_ = true;
  else quit_ = true;
}
