// Shared constants and helpers internal to the remote launcher implementation.
#pragma once

#ifdef _WIN32
#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0601
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#else
#include <unistd.h>
#endif

#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <sstream>
#include <string>

namespace launcher_detail {

inline constexpr const char* kDocUrl =
    "https://github.com/Mrchengyuan/carla-cosim-studio/blob/main/docs/%E8%BF%9C%E7%A8%8B%E4%BD%BF%E7%94%A8%E6%8C%87%E5%8D%97.md";
inline constexpr const char* kPythonUrl = "https://www.python.org/downloads/windows/";
// Python version, pointer size, program, then numpy's version (a separate line:
// without numpy the first line still comes).
inline constexpr const char* kPyProbe =
    "import sys,struct;print('COSIM_PY',sys.version.split()[0],struct.calcsize('P')*8,sys.executable,flush=True);"
    "import numpy;print('COSIM_NUMPY',numpy.__version__,flush=True)";
inline constexpr double kConnectTimeout = 90.0;  // s: ssh up to "connected"
inline constexpr double kReadyTimeout = 420.0;   // s: connected to "就绪" (CARLA's first start is about 1 min)
inline constexpr int kMaxReconnects = 5;

enum Check { kFiles, kSsh, kPython, kNumpy, kPorts };

inline std::string U8(const std::filesystem::path& p) { return p.u8string(); }

inline bool StartsWith(const std::string& s, const char* prefix) { return s.rfind(prefix, 0) == 0; }
inline bool Contains(const std::string& s, const char* part) { return s.find(part) != std::string::npos; }

// fopen with a UTF-8 path (on Windows fopen takes the ANSI code page: a Chinese user name breaks it).
inline FILE* OpenFile(const std::string& path, const char* mode) {
#ifdef _WIN32
  std::wstring wp, wm;
  const int n = MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, nullptr, 0);
  if (n > 1) {
    wp.resize(static_cast<size_t>(n));
    MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, &wp[0], n);
    wp.resize(static_cast<size_t>(n - 1));
  }
  for (const char* c = mode; *c; ++c) wm.push_back(static_cast<wchar_t>(*c));
  return _wfopen(wp.c_str(), wm.c_str());
#else
  return std::fopen(path.c_str(), mode);
#endif
}

inline std::string NowText() {
  std::time_t t = std::time(nullptr);
  char buf[16];
  std::strftime(buf, sizeof buf, "%H:%M:%S", std::localtime(&t));
  return buf;
}

inline std::string Elapsed(double s) {
  const int n = static_cast<int>(s);
  char buf[32];
  if (n < 60) std::snprintf(buf, sizeof buf, "%d 秒", n);
  else if (n < 3600) std::snprintf(buf, sizeof buf, "%d 分 %02d 秒", n / 60, n % 60);
  else std::snprintf(buf, sizeof buf, "%d 小时 %02d 分", n / 3600, (n / 60) % 60);
  return buf;
}

#ifdef _WIN32
inline std::wstring W(const std::string& s) {
  if (s.empty()) return L"";
  int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, nullptr, 0);
  std::wstring w(static_cast<size_t>(n), L'\0');
  MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, &w[0], n);
  w.resize(static_cast<size_t>(n - 1));
  return w;
}

inline std::string N(const wchar_t* w) {
  int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
  std::string s(static_cast<size_t>(n > 0 ? n - 1 : 0), '\0');
  if (n > 1) WideCharToMultiByte(CP_UTF8, 0, w, -1, &s[0], n, nullptr, nullptr);
  return s;
}

inline std::string SearchExe(const wchar_t* name) {
  wchar_t buf[MAX_PATH];
  const DWORD n = SearchPathW(nullptr, name, nullptr, MAX_PATH, buf, nullptr);
  return n > 0 && n < MAX_PATH ? N(buf) : "";
}

inline std::string EnvDir(const wchar_t* var) {
  wchar_t buf[MAX_PATH];
  const DWORD n = GetEnvironmentVariableW(var, buf, MAX_PATH);
  return n > 0 && n < MAX_PATH ? N(buf) : "";
}

// Wine keeps no Windows permissions on its Linux files (it derives them from the
// mode bits, and setting a DACL makes the file 0777): the key is left as it is there.
inline bool UnderWine() {
  HMODULE nt = GetModuleHandleW(L"ntdll.dll");
  return nt && GetProcAddress(nt, "wine_get_version") != nullptr;
}
#else
inline std::string SearchExe(const char* name) {
  const char* path = std::getenv("PATH");
  std::stringstream ss(path ? path : "/usr/bin:/bin");
  std::string d;
  while (std::getline(ss, d, ':')) {
    const std::string p = (d.empty() ? "." : d) + "/" + name;
    if (access(p.c_str(), X_OK) == 0) return p;
  }
  return "";
}
#endif

// What an ssh / server line means for the user (empty: nothing to add).
// *fatal: it stays so until someone changes something (the key, the port, the
// server): no reconnecting; otherwise (the network) reconnecting may help.
inline std::string SshHint(const std::string& l, bool* fatal) {
  *fatal = true;
  if (Contains(l, "Permission denied"))
    return "云服务器没有接受启动包里的钥匙：钥匙和服务器不匹配（服务器可能重装或换过）。请向管理员要一个新的启动包。";
  if (Contains(l, "Host key verification failed") || Contains(l, "REMOTE HOST IDENTIFICATION HAS CHANGED") ||
      Contains(l, "No ED25519 host key is known") || Contains(l, "host key is known"))
    return "服务器的身份和启动包里记录的不一致（服务器可能重装或换过）。为了安全没有连接，请向管理员要一个新的启动包。";
  if (Contains(l, "UNPROTECTED PRIVATE KEY") || Contains(l, "bad permissions"))
    return "钥匙文件的权限太宽，SSH 拒绝使用。把启动包解压到自己的文件夹（例如桌面或“文档”）里再运行。";
  if (Contains(l, "Address already in use") || Contains(l, "cannot listen to port") ||
      Contains(l, "Could not request local forwarding"))
    return "这台电脑上的端口 57120 / 57121 被占用：可能还有上一次的连接没关。关掉其他启动器窗口后点“重新检查”；还不行就重启电脑。";
  *fatal = false;
  if (Contains(l, "Could not resolve hostname") || Contains(l, "Name or service not known") ||
      Contains(l, "No such host"))
    return "找不到服务器地址：检查这台电脑能否上网（例如打开一个网页试试）。";
  if (Contains(l, "timed out") || Contains(l, "Operation timed out"))
    return "连不上服务器（超时）：检查网络；云服务器可能已关机或已到期。";
  if (Contains(l, "Connection refused"))
    return "服务器拒绝连接：云服务器可能刚重启、SSH 还没起来，或端口变了。稍等一会儿再试；一直不行请联系管理员。";
  if (Contains(l, "Network is unreachable") || Contains(l, "No route to host"))
    return "网络不通：检查这台电脑的网络连接。";
  if (Contains(l, "not responding") || Contains(l, "Broken pipe"))
    return "云服务器没有响应（网络中断了一会儿？）。";
  if (Contains(l, "closed by") || Contains(l, "Connection reset"))
    return "连接被中断了（网络问题，或云服务器重启了）。";
  return "";
}

}  // namespace launcher_detail
