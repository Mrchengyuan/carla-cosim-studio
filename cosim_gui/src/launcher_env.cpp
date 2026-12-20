// Remote launcher: settings persistence, environment checks, SSH key
// permissions, and numpy installation.
#include "launcher.h"
#include "launcher_internal.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "json.hpp"
#include "platform.h"

#ifdef _WIN32
#include <aclapi.h>
#include <iphlpapi.h>
#include <sddl.h>
#else
#include <sys/stat.h>
#endif

namespace fs = std::filesystem;
using json = nlohmann::json;
using namespace launcher_detail;

// ============================================================================
// settings
// ============================================================================
void Launcher::LoadSettings() {
  json j;
  std::ifstream f(fs::u8path(settings_path_));
  if (f) {
    try {
      f >> j;
    } catch (const std::exception&) {
      Log(kLauncher, kWarn, "remote_launcher.json 读不出来，已忽略");
      j = json::object();
    }
  }
  if (!j.is_object()) j = json::object();
  host_ = j.value("host", std::string());
  user_ = j.value("user", std::string());
  port_ = j.value("port", 0);
  python_setting_ = j.value("python", std::string());
  dark_ = j.value("dark_theme", true);
}

void Launcher::SaveSettings() {
  json j;
  std::ifstream in(fs::u8path(settings_path_));
  if (in) {
    try {
      in >> j;
    } catch (const std::exception&) {
      j = json::object();
    }
  }
  if (!j.is_object()) j = json::object();
  j["python"] = python_setting_;
  j["dark_theme"] = dark_;
  std::ofstream out(fs::u8path(settings_path_));
  if (out) out << j.dump(2) << "\n";
  else Log(kLauncher, kWarn, "设置没能保存（" + settings_path_ + " 不可写）");
}

// ============================================================================
// environment checks
// ============================================================================
void Launcher::StartChecks() {
  SetPhase(Phase::Checking);
  checks_ok_ = false;
  for (auto& c : checks_) {
    c.st = St::Busy;
    c.detail.clear();
    c.hint.clear();
  }
  Log(kLauncher, kInfo, "检查这台电脑的环境…");
  CheckFiles();
  CheckSsh();
  CheckPorts();
  StartPythonProbe();
}

void Launcher::CheckFiles() {
  Check& c = checks_[kFiles];
  std::vector<std::string> missing;
  for (const auto& p : {key_, known_, service_, gui_exe_})
    if (!plat::FileExists(p)) missing.push_back(U8(fs::relative(fs::u8path(p), fs::u8path(dir_))));
  if (host_.empty() || user_.empty() || port_ <= 0) missing.push_back("remote_launcher.json（服务器地址）");
  if (missing.empty()) {
    c.st = St::Ok;
    c.detail = "完整";
    return;
  }
  c.st = St::Fail;
  std::string list;
  for (const auto& m : missing) list += (list.empty() ? "" : "、") + m;
  c.detail = "缺少 " + list;
  c.hint = "启动包没有完整解压：把整个压缩包解压（右键 → 全部解压缩），再运行解压出来的“启动远程仿真”。";
}

void Launcher::CheckSsh() {
  Check& c = checks_[kSsh];
#ifdef _WIN32
  std::vector<std::string> cands;
  const std::string root = EnvDir(L"SystemRoot");
  if (!root.empty()) {
    cands.push_back(root + "\\System32\\OpenSSH\\ssh.exe");
    cands.push_back(root + "\\Sysnative\\OpenSSH\\ssh.exe");
  }
  cands.push_back(SearchExe(L"ssh.exe"));
  ssh_exe_.clear();
  for (const auto& p : cands)
    if (!p.empty() && plat::FileExists(p)) {
      ssh_exe_ = p;
      break;
    }
#else
  ssh_exe_ = SearchExe("ssh");
#endif
  if (!ssh_exe_.empty()) {
    c.st = St::Ok;
    c.detail = ssh_exe_;
  } else {
    c.st = St::Fail;
    c.detail = "没有找到 ssh.exe";
    c.hint = "Windows 自带的“OpenSSH 客户端”没有安装：打开 设置 → 应用 → 可选功能 → 添加功能，安装“OpenSSH 客户端”，然后点“重新检查”。";
  }
}

std::string Launcher::PortOwner(int port, long* pid) {
  *pid = 0;
#ifdef _WIN32
  ULONG size = 0;
  GetExtendedTcpTable(nullptr, &size, FALSE, AF_INET, TCP_TABLE_OWNER_PID_LISTENER, 0);
  std::vector<unsigned char> buf(size + 1024);
  size = static_cast<ULONG>(buf.size());
  if (GetExtendedTcpTable(buf.data(), &size, FALSE, AF_INET, TCP_TABLE_OWNER_PID_LISTENER, 0) != NO_ERROR) return "";
  auto* t = reinterpret_cast<MIB_TCPTABLE_OWNER_PID*>(buf.data());
  for (DWORD i = 0; i < t->dwNumEntries; ++i) {
    if (ntohs(static_cast<u_short>(t->table[i].dwLocalPort)) != port) continue;
    *pid = static_cast<long>(t->table[i].dwOwningPid);
    if (*pid <= 0) return "";  // unknown (Wine does not say)
    std::string name = "PID " + std::to_string(*pid);
    if (HANDLE h = OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, t->table[i].dwOwningPid)) {
      wchar_t path[MAX_PATH];
      DWORD n = MAX_PATH;
      if (QueryFullProcessImageNameW(h, 0, path, &n)) name = U8(fs::path(path).filename());
      CloseHandle(h);
    }
    return name;
  }
  return "";
#else
  const std::string cmd = "ss -ltnpH 'sport = :" + std::to_string(port) + "' 2>/dev/null";
  FILE* f = popen(cmd.c_str(), "r");
  if (!f) return "";
  char line[1024];
  std::string out;
  while (std::fgets(line, sizeof line, f)) out += line;
  pclose(f);
  const size_t q = out.find("((\"");
  if (q == std::string::npos) return out.empty() ? "" : "其他程序";
  const size_t e = out.find('"', q + 3);
  const size_t pp = out.find("pid=", q);
  if (pp != std::string::npos) *pid = std::atol(out.c_str() + pp + 4);
  return out.substr(q + 3, e == std::string::npos ? std::string::npos : e - q - 3);
#endif
}

void Launcher::CheckPorts() {
  Check& c = checks_[kPorts];
  busy_pids_.clear();
  std::string busy;
  for (int port : {local_gui_port_, local_carsim_port_}) {
    std::string err;
    plat::Socket s = plat::TcpConnect("127.0.0.1", port, err, 200);
    if (s == plat::kInvalidSocket) continue;
    plat::CloseSocket(s);
    long pid = 0;
    const std::string owner = PortOwner(port, &pid);
    busy += (busy.empty() ? "" : "，") + std::to_string(port) + (owner.empty() ? "" : "（" + owner + "）");
    std::string low = owner;
    std::transform(low.begin(), low.end(), low.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    if (pid > 0 && (low == "ssh" || low == "ssh.exe")) busy_pids_.push_back(pid);
  }
  const std::string ports = std::to_string(local_gui_port_) + " / " + std::to_string(local_carsim_port_);
  if (busy.empty()) {
    c.st = St::Ok;
    c.detail = ports + " 空闲";
  } else {
    c.st = St::Fail;
    c.detail = "被占用：" + busy;
    c.hint = busy_pids_.empty()
                 ? "有其他程序占用了连接云端要用的端口。关掉它（或重启电脑）后点“重新检查”。"
                 : "上一次的云端连接（ssh）还开着，占用了这些端口。点“结束旧连接”即可。";
  }
}

void Launcher::StartPythonProbe() {
  py_candidates_.clear();
  py_try_ = 0;
  py_argv_.clear();
  py_version_ = py_bits_ = py_exe_ = numpy_version_ = "";
  checks_[kPython].st = checks_[kNumpy].st = St::Busy;
  checks_[kPython].detail = "正在查找…";
  checks_[kNumpy].detail = "";
  if (!python_setting_.empty()) {
    py_candidates_.push_back({python_setting_});
  } else {
#ifdef _WIN32
    const std::string py = SearchExe(L"py.exe");
    if (!py.empty()) py_candidates_.push_back({py, "-3"});
    const std::string python = SearchExe(L"python.exe");
    if (!python.empty()) py_candidates_.push_back({python});
#else
    for (const char* n : {"python3", "python"}) {
      const std::string p = SearchExe(n);
      if (!p.empty()) py_candidates_.push_back({p});
    }
#endif
  }
  probe_.reset();
  while (py_try_ < py_candidates_.size()) {
    probe_out_.clear();
    probe_ = std::make_unique<plat::Child>();
    std::vector<std::string> argv = py_candidates_[py_try_];
    argv.push_back("-c");
    argv.push_back(kPyProbe);
    std::string err;
    probe_t_ = Clock::now();
    if (probe_->Start(argv, dir_, true, err)) return;
    Log(kLauncher, kWarn, err);
    probe_.reset();
    ++py_try_;
  }
}

void Launcher::UpdateChecks() {
  if (probe_) {
    for (auto& l : probe_->TakeLines()) probe_out_.push_back(l);
    const bool running = probe_->Running();
    if (running && Since(probe_t_) < 30.0) return;
    if (running) {
      Log(kLauncher, kWarn, "Python 30 秒内没有响应：" + py_candidates_[py_try_][0]);
      probe_->Kill();
    }
    for (auto& l : probe_->TakeLines()) probe_out_.push_back(l);
    for (const auto& l : probe_out_) {
      std::istringstream ss(l);
      std::string tag;
      ss >> tag;
      if (tag == "COSIM_PY") {
        ss >> py_version_ >> py_bits_;
        std::getline(ss, py_exe_);
        py_exe_.erase(0, py_exe_.find_first_not_of(' '));
        py_argv_ = py_candidates_[py_try_];
      } else if (tag == "COSIM_NUMPY") {
        ss >> numpy_version_;
      }
    }
    probe_.reset();
    if (py_argv_.empty()) {
      // This one does not run (e.g. the Microsoft Store placeholder "python.exe"): the next.
      std::string why = probe_out_.empty() ? "" : "：" + probe_out_.back();
      Log(kLauncher, kInfo, "不能用的 Python：" + py_candidates_[py_try_][0] + why);
      while (++py_try_ < py_candidates_.size()) {
        probe_out_.clear();
        probe_ = std::make_unique<plat::Child>();
        std::vector<std::string> argv = py_candidates_[py_try_];
        argv.push_back("-c");
        argv.push_back(kPyProbe);
        std::string err;
        probe_t_ = Clock::now();
        if (probe_->Start(argv, dir_, true, err)) return;
        Log(kLauncher, kWarn, err);
        probe_.reset();
      }
    }
  }
  FinishChecks();
}

void Launcher::FinishChecks() {
  Check& py = checks_[kPython];
  Check& np = checks_[kNumpy];
  if (py_argv_.empty()) {
    py.st = St::Fail;
    np.st = St::Idle;
    np.detail = "（需要先有 Python）";
    if (!python_setting_.empty()) {
      py.detail = "指定的 Python 不能运行：" + python_setting_;
      py.hint = "在右边“Python”里重新选择 python.exe，或改回“自动查找”。";
    } else {
      py.detail = "没有找到 Python";
      py.hint = "需要 64 位 Python 3.8 或更新版本（CarSim 服务用它）。从 python.org 下载安装，安装时勾选"
                "“Add python.exe to PATH”，装好后点“重新检查”；已经装了的，在右边“Python”里选择它的 python.exe。";
    }
  } else {
    py.detail = "Python " + py_version_ + "（" + py_bits_ + " 位）  " + py_exe_;
    if (py_bits_ != "64") {
      py.st = St::Fail;
      py.hint = "这是 32 位 Python，CarSim 的求解器是 64 位的：请安装 64 位 Python，或在右边选择 64 位的 python.exe。";
    } else {
      py.st = St::Ok;
    }
    if (numpy_version_.empty()) {
      np.st = St::Fail;
      np.detail = "没有安装";
      np.hint = "CarSim 服务需要 numpy：点“安装 numpy”自动安装（需要联网，约 1 分钟）。";
    } else {
      np.st = St::Ok;
      np.detail = "numpy " + numpy_version_;
    }
  }
  checks_ok_ = std::all_of(checks_.begin(), checks_.end(), [](const Check& c) { return c.st == St::Ok; });
  if (checks_ok_) {
    Log(kLauncher, kOk, "环境检查通过（" + checks_[kPython].detail + "，" + np.detail + "）");
  } else {
    for (const auto& c : checks_)
      if (c.st == St::Fail) Log(kLauncher, kErr, c.name + "：" + c.detail);
  }
  SetPhase(Phase::Idle);
  if (checks_ok_ && auto_start_) Start();
  auto_start_ = false;
}

void Launcher::PrepareKey() {
  // OpenSSH refuses a key others can read. The package's folder may not allow
  // that (an exFAT USB stick has no permissions at all, a folder others share):
  // the key and known_hosts go to this user's own folder (%LOCALAPPDATA% on NTFS),
  // copied again at every start (a new package brings a new key).
  ssh_cwd_ = ssh_dir_;
#ifdef _WIN32
  if (UnderWine()) return;
#endif
  const fs::path d = fs::u8path(state_dir_) / "ssh";
  std::error_code ec;
  fs::create_directories(d, ec);
  for (const char* f : {"remote_key", "known_hosts"}) {
    fs::remove(d / f, ec);
    if (!fs::copy_file(fs::u8path(ssh_dir_) / f, d / f, ec)) {
      Log(kLauncher, kWarn, "没能把钥匙复制到 " + U8(d) + "（" + ec.message() + "），直接用启动包里的");
      FixKey(key_);
      return;
    }
  }
  ssh_cwd_ = U8(d);
  FixKey(U8(d / "remote_key"));
}

void Launcher::FixKey(const std::string& key) {
  // Only this user may read it: a protected DACL with one entry (like icacls /inheritance:r /grant:r).
#ifdef _WIN32
  HANDLE tok = nullptr;
  if (!OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &tok)) return;
  DWORD n = 0;
  GetTokenInformation(tok, TokenUser, nullptr, 0, &n);
  std::vector<unsigned char> buf(n);
  bool ok = false;
  if (GetTokenInformation(tok, TokenUser, buf.data(), n, &n)) {
    PSID sid = reinterpret_cast<TOKEN_USER*>(buf.data())->User.Sid;
    EXPLICIT_ACCESSW ea{};
    ea.grfAccessPermissions = GENERIC_READ | GENERIC_WRITE | DELETE | READ_CONTROL | WRITE_DAC;
    ea.grfAccessMode = SET_ACCESS;
    ea.grfInheritance = NO_INHERITANCE;
    ea.Trustee.TrusteeForm = TRUSTEE_IS_SID;
    ea.Trustee.TrusteeType = TRUSTEE_IS_USER;
    ea.Trustee.ptstrName = reinterpret_cast<LPWSTR>(sid);
    PACL acl = nullptr;
    if (SetEntriesInAclW(1, &ea, nullptr, &acl) == ERROR_SUCCESS) {
      std::wstring path = W(key);
      ok = SetNamedSecurityInfoW(&path[0], SE_FILE_OBJECT,
                                 DACL_SECURITY_INFORMATION | PROTECTED_DACL_SECURITY_INFORMATION, nullptr, nullptr,
                                 acl, nullptr) == ERROR_SUCCESS;
      LocalFree(acl);
    }
  }
  CloseHandle(tok);
  if (!ok) Log(kLauncher, kWarn, "没能收紧钥匙文件的权限；如果连接时提示 bad permissions，把启动包解压到自己的文件夹里再运行");
#else
  if (chmod(key.c_str(), 0600) != 0) Log(kLauncher, kWarn, "chmod 600 失败：" + key);
#endif
}

void Launcher::InstallNumpy() {
  if (py_argv_.empty() || pip_) return;
  std::vector<std::string> argv = py_argv_;
  for (const char* a : {"-m", "pip", "install", "--disable-pip-version-check", "-i",
                        "https://pypi.tuna.tsinghua.edu.cn/simple", "numpy"})
    argv.push_back(a);
  pip_ = std::make_unique<plat::Child>();
  std::string err;
  if (!pip_->Start(argv, dir_, true, err)) {
    Log(kLauncher, kErr, "没能运行 pip：" + err);
    pip_.reset();
    return;
  }
  checks_[kNumpy].st = St::Busy;
  checks_[kNumpy].detail = "正在安装…";
  Log(kLauncher, kInfo, "安装 numpy（清华镜像）…");
}
