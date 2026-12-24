// Shared panel helpers plus Connect, Drive, and Live View pages.
#include <algorithm>
#include <cfloat>
#include <cstdint>
#include <filesystem>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "app.h"
#include "imgui.h"
#include "panel_helpers.h"
#include "ui_kit.h"
#include "view_modes.h"

using appui::ComboStr;
using appui::Fmt;
using appui::InputStr;

namespace panel_ui {

bool EditDouble(json& obj, const char* key, double step, const char* fmt, double lo, double hi) {
  double v = obj.value(key, 0.0);
  if (ImGui::InputDouble(Fmt("##%s", key).c_str(), &v, step, step * 10, fmt)) {
    obj[key] = std::max(lo, std::min(hi, v));
    return true;
  }
  return false;
}

bool EditString(json& obj, const char* key) {
  std::string v = obj.value(key, std::string());
  if (InputStr(Fmt("##%s", key).c_str(), v)) {
    obj[key] = v;
    return true;
  }
  return false;
}

// A path field with a “浏览…” button (the system's dialog; target: its tour
// click name). err: why there was no dialog.
bool EditPath(json& obj, const char* key, bool folder, const char* title, const char* target, std::string& err) {
  const float bw = ImGui::GetFrameHeight() + ImGui::GetStyle().FramePadding.x * 2;
  ImGui::SetNextItemWidth(std::max(ImGui::GetFontSize() * 6, ImGui::GetContentRegionAvail().x - bw - ImGui::GetStyle().ItemSpacing.x));
  bool changed = EditString(obj, key);
  ImGui::SameLine();
  const bool click = ui::IconButton(ICON_FA_FOLDER_OPEN, folder ? "浏览…（选择文件夹）" : "浏览…（选择文件）", target);
  ui::RecordTarget(target);
  if (click) {
    std::string picked;
    if (folder ? plat::PickFolder(title, picked, err) : plat::PickFile(title, "sim", picked, err)) {
      obj[key] = picked;
      changed = true;
    }
  }
  return changed;
}

// python_carsim_env as the CarSim service / backend finds it (carsim_local.find_repo):
// the given folder when it has carsim_env.py, else the .sim's folder or one
// above it that has. "" when none; checked at most once a second.
std::string FindCarsimRepo(const std::string& repo, const std::string& sim) {
  namespace fs = std::filesystem;
  static std::map<std::string, std::pair<std::string, double>> cache;
  if (cache.size() > 64) cache.clear();
  const std::string key = repo + "\n" + sim;
  const double now = ImGui::GetTime();
  auto it = cache.find(key);
  if (it != cache.end() && now - it->second.second <= 1.0) return it->second.first;
  std::error_code ec;
  std::string found;
  if (!repo.empty() && fs::is_regular_file(fs::u8path(repo) / "carsim_env.py", ec)) {
    found = repo;
  } else if (!sim.empty()) {
    for (fs::path d = fs::u8path(sim).parent_path(); !d.empty(); d = d.parent_path()) {
      if (fs::is_regular_file(d / "carsim_env.py", ec)) {
        found = d.u8string();
        break;
      }
      if (d.parent_path() == d) break;
    }
  }
  cache.insert_or_assign(key, std::make_pair(found, now));
  return found;
}

// Under a path field the run needs: the path the backend will use (relative
// paths are taken from its folder, see App::UserPath) with a check or a cross,
// so a typo or an empty field shows before “运行”. need: the file that must be
// inside that directory.
void PathStatus(const std::string& resolved, const char* need) {
  namespace fs = std::filesystem;
  bool ok = false;
  if (!resolved.empty()) {
    const std::string probe = need ? (fs::u8path(resolved) / need).u8string() : resolved;
    static std::map<std::string, std::pair<bool, double>> cache;  // look at the disk once a second, not every frame
    if (cache.size() > 64) cache.clear();
    const double now = ImGui::GetTime();
    auto it = cache.find(probe);
    if (it == cache.end() || now - it->second.second > 1.0) {
      std::error_code ec;
      it = cache.insert_or_assign(probe, std::make_pair(fs::is_regular_file(fs::u8path(probe), ec), now)).first;
    }
    ok = it->second.first;
  }
  PathMark(ok, resolved, need);
}

// The check or cross line under a path field (ok: the file is there).
void PathMark(bool ok, const std::string& resolved, const char* need) {
  const ui::Palette& p = ui::Colors();
  ImGui::SetCursorPosX(ui::LabelWidth());
  ImGui::TextColored(ok ? p.success : p.danger, "%s", ok ? ICON_FA_CIRCLE_CHECK : ICON_FA_CIRCLE_XMARK);
  ImGui::SameLine();
  ImGui::PushStyleColor(ImGuiCol_Text, ok ? p.text_dim : p.danger);
  if (ok) ImGui::TextWrapped("%s", resolved.c_str());
  else if (resolved.empty()) ImGui::TextWrapped("未设置");
  else if (need) ImGui::TextWrapped("%s 里没有 %s", resolved.c_str(), need);
  else ImGui::TextWrapped("找不到：%s", resolved.c_str());
  ImGui::PopStyleColor();
}

// Radio option row used for mode choices (dynamics / driver): radio mark,
// icon, bold title and a wrapped description with comfortable padding.
bool ChoiceCard(const char* id, const char* icon, const char* title, const char* desc, bool selected, float w) {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const float sc = ui::Scale();
  ImGui::PushID(id);
  ImVec2 pos = ImGui::GetCursorScreenPos();
  // The description wraps cleanly inside the right margin (never clips against the border).
  const float text_x = fs * 3.65f;
  const float right_pad = fs * 1.0f;
  const float desc_size = fs * 0.88f;
  const float wrap = std::max(fs * 4.0f, w - text_x - right_pad);
  const float desc_h = ImGui::GetFont()->CalcTextSizeA(desc_size, FLT_MAX, wrap, desc).y;
  const float h = std::max(fs * 3.1f, fs * 1.95f + desc_h + fs * 0.45f);
  const bool clicked = ImGui::InvisibleButton("##c", ImVec2(w, h));
  const bool hov = ImGui::IsItemHovered();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float rad = 6.0f * sc;
  const ImVec4 bg = selected ? ui::WithAlpha(p.accent, ui::IsDark() ? 0.16f : 0.08f)
                  : hov ? ui::WithAlpha(p.text, ui::IsDark() ? 0.05f : 0.035f) : p.field;
  dl->AddRectFilled(pos, ImVec2(pos.x + w, pos.y + h), ImGui::GetColorU32(bg), rad);
  if (selected) {
    dl->AddRectFilled(ImVec2(pos.x + 1.0f, pos.y + 5.0f * sc),
                      ImVec2(pos.x + 1.0f + 3.0f * sc, pos.y + h - 5.0f * sc),
                      ImGui::GetColorU32(p.accent), 1.5f * sc);
  }
  dl->AddRect(pos, ImVec2(pos.x + w, pos.y + h),
              ImGui::GetColorU32(selected ? p.accent : (hov ? ui::WithAlpha(p.accent, 0.45f) : p.card_border)),
              rad, 0, selected ? 1.4f : 1.0f);
  const ImVec2 rc(pos.x + fs * 1.15f, pos.y + h * 0.5f);
  dl->AddCircle(rc, fs * 0.42f, ImGui::GetColorU32(selected ? p.accent : p.text_dim), 24, 1.4f);
  if (selected) dl->AddCircleFilled(rc, fs * 0.22f, ImGui::GetColorU32(p.accent), 24);
  dl->AddText(ImVec2(pos.x + fs * 2.15f, pos.y + fs * 0.52f), ImGui::GetColorU32(selected ? p.accent : p.text_dim), icon);
  ImFont* bold = ui::GetFonts().bold ? ui::GetFonts().bold : ImGui::GetFont();
  dl->AddText(bold, fs, ImVec2(pos.x + text_x, pos.y + fs * 0.52f), ImGui::GetColorU32(p.text), title);
  dl->AddText(ImGui::GetFont(), desc_size, ImVec2(pos.x + text_x, pos.y + fs * 1.65f), ImGui::GetColorU32(p.text_dim),
              desc, nullptr, wrap);
  ImGui::PopID();
  return clicked;
}

void KeyCap(const char* k, bool down) {
  const ui::Palette& p = ui::Colors();
  const float s = ImGui::GetFontSize() * 2.0f;
  ImVec2 pos = ImGui::GetCursorScreenPos();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  ImVec4 bg = down ? p.accent : p.card;
  dl->AddRectFilled(pos, ImVec2(pos.x + s, pos.y + s), ImGui::GetColorU32(bg), 5.0f);
  dl->AddRect(pos, ImVec2(pos.x + s, pos.y + s), ImGui::GetColorU32(p.card_border), 5.0f);
  ImVec2 ts = ImGui::CalcTextSize(k);
  dl->AddText(ImVec2(pos.x + (s - ts.x) * 0.5f, pos.y + (s - ts.y) * 0.5f),
              ImGui::GetColorU32(down ? ImVec4(1, 1, 1, 1) : p.text), k);
  ImGui::Dummy(ImVec2(s, s));
}

bool InList(const json& arr, const std::string& k) {
  if (!arr.is_array()) return false;
  for (const json& v : arr)
    if (v.is_string() && v.get<std::string>() == k) return true;
  return false;
}

void SetInList(json& arr, const std::string& k, bool on) {
  if (!arr.is_array()) arr = json::array();
  json out = json::array();
  for (const json& v : arr)
    if (!(v.is_string() && v.get<std::string>() == k)) out.push_back(v);
  if (on) out.push_back(k);
  arr = std::move(out);
}

}  // namespace panel_ui

using panel_ui::ChoiceCard;
using panel_ui::EditDouble;
using panel_ui::EditString;
using panel_ui::KeyCap;
using panel_ui::PathMark;
using panel_ui::PathStatus;

// PathStatus for a file the backend reads (the control algorithm). With the
// backend on a server (remote) it is checked there: "path_status", at most once
// a second, relative paths from the bridge directory on the server.
void App::BackendPathStatus(const std::string& path) {
  if (!Remote()) {
    PathStatus(UserPath(path));
    return;
  }
  if (server_paths_.size() > 64) server_paths_ = json::object();
  json& e = server_paths_[path];
  if (!e.is_object()) e = json::object();  // a path seen for the first time (value() throws on null)
  const double now = ImGui::GetTime();
  if (!path.empty() && be_.Connected() && !e.value("pending", false) && now - e.value("asked", -10.0) > 1.0) {
    e["pending"] = true;
    e["asked"] = now;
    be_.Request("path_status", {{"paths", json::array({path})}}, [this, path](bool ok, const json& r, const std::string&) {
      json& st = server_paths_[path];
      st["pending"] = false;
      if (ok && r.is_object() && r.contains(path) && r[path].is_object()) st["status"] = r[path];
    });
  }
  if (!path.empty() && !e.contains("status")) {  // not answered yet: no mark
    ImGui::SetCursorPosX(ui::LabelWidth());
    ImGui::TextDisabled("%s", path.c_str());
    return;
  }
  const json st = e.value("status", json::object());
  PathMark(st.value("is_file", false), path.empty() ? path : st.value("resolved", path));
}

// --------------------------------------------------------------------------
void App::DrawViewImage(float max_w, float max_h) {
  if (!view_tex_ || view_w_ <= 0 || view_h_ <= 0) {
    ImGui::TextDisabled("等待画面 ...");
    return;
  }
  const float w = static_cast<float>(view_w_), h = static_cast<float>(view_h_);
  const float s = std::min(max_w / w, max_h / h);
  ImGui::Image(static_cast<ImTextureID>(static_cast<intptr_t>(view_tex_)), ImVec2(w * s, h * s));
}

// --------------------------------------------------------------------------
void App::DrawPanelConnect() {
  const ui::Palette& p = ui::Colors();
  ui::BeginCard(ICON_FA_SERVER, "CARLA 服务器");
  std::string host = prefs_.value("carla_host", std::string("localhost"));
  ui::Row("主机地址");
  if (InputStr("##host", host)) prefs_["carla_host"] = host;
  int cport = prefs_.value("carla_port", 2000);
  ui::Row("RPC 端口", "原版 CARLA 默认 2000；服务器上的改版 CARLA 用的是 3000", ImGui::GetFontSize() * 8);
  if (ImGui::InputInt("##cport", &cport)) prefs_["carla_port"] = cport;
  ImGui::Dummy(ImVec2(0, 2));
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
  ImGui::BeginDisabled(!be_.Connected() || !busy_.empty() || Running());  // reconnecting ends the run's world
  if (ui::Button(ICON_FA_PLUG, carla_connected_ ? "重新连接" : "连接 CARLA", ui::Kind::Primary)) ConnectCarla();
  ImGui::EndDisabled();
  if (carla_connected_) {
    ImGui::Separator();
    ui::Row("服务器版本");
    ImGui::TextUnformatted(server_info_.value("server_version", std::string()).c_str());
    ui::Row("客户端版本");
    ImGui::TextUnformatted(server_info_.value("client_version", std::string()).c_str());
    ui::Row("当前地图");
    ImGui::TextUnformatted(world_.value("map", std::string()).c_str());
    ui::Row("外部动力学接口", "改版 CARLA 一帧一次下发完整状态，速度 / IMU 读数真实，悬架同步可用");
    // The client may be the patched one while the server is the original:
    // the server side is only known after the first co-sim run.
    const json srv = world_.contains("external_api_server") ? world_["external_api_server"] : json();
    if (!server_info_.value("external_api_client", false))
      ui::Pill(ICON_FA_TRIANGLE_EXCLAMATION " 原版 CARLA：兼容模式", p.warning);
    else if (srv.is_boolean() && !srv.get<bool>())
      ui::Pill(ICON_FA_TRIANGLE_EXCLAMATION " 服务器是原版 CARLA：兼容模式", p.warning);
    else if (srv.is_boolean())
      ui::Pill(ICON_FA_CIRCLE_CHECK " 改版 CARLA：可用", p.success);
    else
      ui::Pill(ICON_FA_CIRCLE_INFO " 改版客户端：服务器是否改版在第一次运行时确认", p.accent);
  }
  ui::EndCard();

  ui::BeginCard(ICON_FA_TERMINAL, "Python 后端");
  // Remote: the backend runs on the server; nothing to start or stop here.
  const bool remote = Remote();
  if (remote) {
    ui::DimWrapped("远程模式：后端、CARLA 和控制算法在云端服务器上运行，界面经启动器（启动远程仿真.exe）建立的 SSH 隧道连接下面的本机端口，断开后自动重连。");
  } else {
    std::string py = prefs_.value("python", std::string());
    ui::Row("Python 解释器", "装有 carla 包的 Python（Windows 上一般是 python 或虚拟环境里的 python.exe）");
    if (InputStr("##py", py)) prefs_["python"] = py;
    std::string dir = prefs_.value("backend_dir", std::string());
    ui::Row("桥接目录", "carsim_carla_bridge 目录，里面有 backend_server.py");
    if (InputStr("##dir", dir)) prefs_["backend_dir"] = dir;
  }
  int port = prefs_.value("backend_port", 57100);
  ui::Row("后端端口", nullptr, ImGui::GetFontSize() * 8);
  if (ImGui::InputInt("##bport", &port)) prefs_["backend_port"] = port;
  if (!remote) {
    bool autostart = prefs_.value("auto_start_backend", true);
    ui::Row("自动启动");
    if (ImGui::Checkbox("##auto", &autostart)) prefs_["auto_start_backend"] = autostart;
  }
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
  if (!remote) {
    const bool alive = plat::IsAlive(backend_proc_);
    ImGui::BeginDisabled(alive);
    if (ui::Button(ICON_FA_PLAY, "启动后端")) StartBackend();
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(!alive && !be_.Connected());
    if (ui::Button(ICON_FA_STOP, "停止后端")) StopBackend();
    ImGui::EndDisabled();
    ImGui::SameLine();
  }
  if (ui::Button(ICON_FA_FLOPPY_DISK, "保存设置")) SavePrefs();
  ui::EndCard();
}

// --------------------------------------------------------------------------
void App::DrawPanelDrive() {
  if (!cfg_.contains("drive")) { ImGui::TextDisabled("等待后端返回配置 ..."); return; }
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  json& dr = cfg_["drive"];
  if (!dr.contains("cosim_driver")) dr["cosim_driver"] = cfg_["run"].value("driver", std::string("custom"));
  const bool cosim = dr.value("dynamics", std::string("cosim")) == "cosim";

  ui::BeginCard(ICON_FA_GEARS, "车辆动力学由谁计算");
  const float w2 = ImGui::GetContentRegionAvail().x;
  ImGui::BeginDisabled(Running());
  if (ChoiceCard("dyn_cosim", ICON_FA_GEARS, "CarSim 联合仿真", "你的控制算法控制 CarSim 的车，CarSim 计算动力学；CARLA 照 CarSim 的结果摆放车辆，负责场景、传感器和画面。", cosim, w2))
    dr["dynamics"] = "cosim";
  if (ChoiceCard("dyn_carla", ICON_FA_CAR, "CARLA 物理", "CARLA 自带 PhysX 车辆物理，不需要 CarSim。适合大规模数据采集、感知算法。", !cosim, w2))
    dr["dynamics"] = "carla";
  ImGui::EndDisabled();
  ui::EndCard();

  struct D { const char* id; const char* icon; const char* title; const char* desc; };
  const std::string key = cosim ? "cosim_driver" : "carla_driver";
  std::string cur = dr.value(key, std::string(cosim ? "custom" : "route"));
  const float w3 = ImGui::GetContentRegionAvail().x;
  auto cards = [&](const D* list, int n) {
    ImGui::BeginDisabled(Running());
    for (int i = 0; i < n; ++i) {
      if (ChoiceCard(list[i].id, list[i].icon, list[i].title, list[i].desc, cur == list[i].id, w3)) dr[key] = cur = list[i].id;
    }
    ImGui::EndDisabled();
  };

  if (cosim) {
    ui::BeginCard(ICON_FA_CODE, "控制算法");
    ImGui::BeginDisabled(Running());
    if (ChoiceCard("custom", ICON_FA_CODE, "我的控制算法", "每帧把 CarSim 的导出变量交给你的 Python 算法，算出的油门、制动、方向盘送回 CarSim（REPLACE 导入）。",
                   cur == "custom", ImGui::GetContentRegionAvail().x))
      dr[key] = cur = "custom";
    ImGui::EndDisabled();
    if (cur == "custom") {
      json& ctl = cfg_["run"]["controller"];
      ImGui::Dummy(ImVec2(0, fs * 0.2f));
      ImGui::BeginDisabled(Running());  // a run keeps the algorithm it started with
      ui::Row("算法文件 .py", "相对路径以 carsim_carla_bridge 目录为准（远程模式：云服务器上的）。点右边的文件夹图标“浏览…”"
              "选择文件，入口会自动填好。每次点“运行”都会重新加载，改完代码直接再点运行", fs * 30);
      EditAlgoPath(ctl);
      BackendPathStatus(ctl.value("path", std::string()));
      ui::Row("入口", "文件里的类名（带 control 方法）或函数名", fs * 8);
      EditString(ctl, "entry");
      {
        struct QuickAlgo { std::string label, path, entry, tip; };
        static std::vector<QuickAlgo> algos;
        static double algos_at = -10.0;
        static bool algos_remote = false;
        const double now = ImGui::GetTime();
        if (algos.empty() || algos_remote != Remote() || now - algos_at > 2.0) {
          algos_at = now;
          algos_remote = Remote();
          algos.clear();
          namespace fs = std::filesystem;
          static const struct { const char* label; const char* path; const char* entry; const char* tip; } kPreset[] = {
              {"路径跟踪", "controllers/path_follower.py", "Controller", "沿车道中心线巡航与路径跟踪（基础示例）"},
              {"避障换道", "controllers/lane_change_avoid.py", "Controller", "结合车道与障碍物信息的自动避障换道"},
              {"跟车停让", "controllers/scene_controller.py", "Controller", "沿车道跟车、遇前车或红灯自动停车"},
              {"KMPPI", "controllers/kmppi/controller.py", "Controller", "基于动力学前向滚动采样的 KMPPI 控制器"},
              {"世界模型", "controllers/kmppi_learned/controller.py", "Controller", "带在线残差学习的 KMPPI 控制器"},
              {"多拓扑 NMPC", "controllers/topo_nmpc/controller.py", "Controller", "多同伦拓扑候选路径 + 非线性 MPC 避障"},
              {"VLA + 安全盾", "controllers/vla_shield/controller.py", "Controller", "异步双频视觉-语言-动作（VLA/VLM）+ CBF/摩擦圆物理安全盾"},
          };
          std::error_code ec;
          std::set<std::string> seen;
          for (const auto& k : kPreset) {
            if (Remote() || fs::is_regular_file(fs::u8path(UserPath(k.path)), ec)) {
              algos.push_back({k.label, k.path, k.entry, k.tip});
              seen.insert(k.path);
            }
          }
          // Auto-discover any extra controllers/<subdir>/controller.py on disk.
          if (!Remote()) {
            const fs::path cdir = fs::u8path(UserPath("controllers"));
            if (fs::is_directory(cdir, ec)) {
              std::vector<std::string> extras;
              for (const auto& de : fs::directory_iterator(cdir, ec)) {
                if (!de.is_directory(ec)) continue;
                const std::string sub = de.path().filename().u8string();
                if (sub.empty() || sub[0] == '_' || sub == "examples") continue;
                const std::string rel = "controllers/" + sub + "/controller.py";
                if (!seen.count(rel) && fs::is_regular_file(de.path() / "controller.py", ec))
                  extras.push_back(sub);
              }
              std::sort(extras.begin(), extras.end());
              for (const std::string& sub : extras) {
                const std::string rel = "controllers/" + sub + "/controller.py";
                algos.push_back({sub, rel, "Controller", rel});
              }
            }
          }
        }
        if (!algos.empty()) {
          ui::Row("快捷选用", "点击一键填入内置或自定义控制算法路径与入口，并自动加载可调参数");
          const std::string cur_path = ctl.value("path", std::string());
          const float start_x = ui::LabelWidth();
          const float max_x = ImGui::GetWindowPos().x + ImGui::GetWindowContentRegionMax().x;
          ImGui::BeginGroup();
          for (size_t i = 0; i < algos.size(); ++i) {
            const auto& qa = algos[i];
            const float cw = ImGui::GetFont()->CalcTextSizeA(fs * 0.88f, 1e9f, 0, qa.label.c_str()).x + fs * 1.4f;
            if (i > 0) {
              if (ImGui::GetItemRectMax().x + fs * 0.35f + cw > max_x) {
                ImGui::SetCursorPosX(start_x);
              } else {
                ImGui::SameLine(0, fs * 0.35f);
              }
            }
            const bool active = cur_path == qa.path;
            ImGui::PushID(static_cast<int>(i));
            if (ui::Chip(qa.label.c_str(), active, p.accent, qa.tip.c_str())) {
              ctl["path"] = qa.path;
              ctl["entry"] = qa.entry;
              algo_params_path_.clear();
            }
            ImGui::PopID();
          }
          ImGui::EndGroup();
        }
      }
      ImGui::EndDisabled();
      DrawAlgoBrowser(ctl);
      DrawAlgoParams(ctl);
      DrawDisturb();
      ui::DimWrapped("接口：control(exports, t, dt) -> [油门, 制动, 方向盘角]，exports 按变量名取 CarSim 导出变量；"
                     "使用周围目标与车道时写为 control(exports, t, dt, scene)（详见“场景信息”页）。");
      ui::DimWrapped("更多教学示例见 controllers/examples/（《控制算法编写指南》的 5 个例子）、controllers/example_controller.py。");
    }
    ImGui::Dummy(ImVec2(0, fs * 0.3f));
    if (ui::FoldHeader(ICON_FA_FLASK, "测试用驾驶方式（还没有算法时，用来检查联合仿真链路）", false, cur != "custom")) {
      static const D kTest[] = {
          {"demo", ICON_FA_WAVE_SQUARE, "演示（开环）", "固定的加速 + 蛇形 + 制动，看 CARLA 的车是否跟着 CarSim 动。"},
          {"route", ICON_FA_ROUTE, "路线跟随", "程序在 CARLA 路网上规划路线，算出油门、方向盘送给 CarSim。"},
          {"manual", ICON_FA_KEYBOARD, "键盘驾驶", "W/S 油门刹车，A/D 转向，手动开 CarSim 的车。"}};
      cards(kTest, 3);
    }
  } else {
    ui::BeginCard(ICON_FA_ROBOT, "驾驶方式");
    static const D kCarla[] = {
        {"route", ICON_FA_ROUTE, "路线跟随", "在路网上规划路线，自动转向、控速，走完一段自动换下一个目的地。"},
        {"autopilot", ICON_FA_TRAFFIC_LIGHT, "CARLA 自动驾驶", "交通管理器驾驶：遵守信号灯、跟车、变道。"},
        {"manual", ICON_FA_KEYBOARD, "键盘驾驶", "W/S 油门刹车，A/D 转向，在界面里直接开。"}};
    cards(kCarla, 3);
  }
  ImGui::Dummy(ImVec2(0, fs * 0.3f));
  ImGui::BeginDisabled(Running());
  if (cur == "route") {
    float v = dr.value("target_speed_kmh", 40.0f);
    ui::Row("目标车速 km/h");
    if (ImGui::SliderFloat("##tspeed", &v, 5, 120, "%.0f")) dr["target_speed_kmh"] = v;
    int dest = dr.value("destination_index", -1);
    ui::Row("目的地出生点", "-1 = 随机选择远处目的地，走完自动换下一个", fs * 8);
    if (ImGui::InputInt("##dest", &dest)) dr["destination_index"] = std::max(-1, dest);
  } else if (cur == "autopilot") {
    float d = dr.value("tm_speed_diff_pct", 0.0f);
    ui::Row("相对限速 %", "负数 = 比限速快，正数 = 比限速慢");
    if (ImGui::SliderFloat("##tmsd", &d, -50, 80, "%.0f %%")) dr["tm_speed_diff_pct"] = d;
    bool ign = dr.value("tm_ignore_lights", false);
    ui::Row("忽略红绿灯");
    if (ImGui::Checkbox("##ign", &ign)) dr["tm_ignore_lights"] = ign;
  }
  if (cosim && (cur == "route" || cur == "manual")) {
    float b = dr.value("brake_scale", 1.0f);
    ui::Row("制动输入比例", "0..1 的制动指令乘以这个系数再送给 CarSim（例如 CarSim 用制动压力 MPa 时设为 10）", fs * 8);
    if (ImGui::InputFloat("##bscale", &b, 0.5f, 1.0f, "%.2f")) dr["brake_scale"] = std::max(0.0f, b);
  }
  ImGui::EndDisabled();
  ui::EndCard();

  if (cur == "manual") {
    ui::BeginCard(ICON_FA_KEYBOARD, "键盘驾驶");
    const bool live = run_state_ == "running";
    ImGui::TextColored(live ? p.success : p.text_dim, "%s", live ? "正在键盘驾驶：直接按键即可（输入框获得焦点时不响应）"
                                                                 : "点顶部“运行”后，用下面的按键驾驶");
    ImGui::BeginGroup();
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + fs * 2.4f);
    KeyCap("W", live && (ImGui::IsKeyDown(ImGuiKey_W) || ImGui::IsKeyDown(ImGuiKey_UpArrow)));
    KeyCap("A", live && (ImGui::IsKeyDown(ImGuiKey_A) || ImGui::IsKeyDown(ImGuiKey_LeftArrow)));
    ImGui::SameLine(0, fs * 0.4f);
    KeyCap("S", live && (ImGui::IsKeyDown(ImGuiKey_S) || ImGui::IsKeyDown(ImGuiKey_DownArrow)));
    ImGui::SameLine(0, fs * 0.4f);
    KeyCap("D", live && (ImGui::IsKeyDown(ImGuiKey_D) || ImGui::IsKeyDown(ImGuiKey_RightArrow)));
    ImGui::EndGroup();
    ImGui::SameLine(0, fs * 2);
    ImGui::BeginGroup();
    ImGui::TextColored(p.text_dim, "W / ↑  油门");
    ImGui::TextColored(p.text_dim, "S / ↓  制动");
    ImGui::TextColored(p.text_dim, "A D / ← →  转向");
    ImGui::TextColored(p.text_dim, "输入会平滑变化，像真实的踏板和方向盘");
    // kb_steer_ is CARLA's steer (+ = right): shown + = left like CarSim.
    ImGui::Text("油门 %.2f   制动 %.2f   转向 %+.2f（左为正）", kb_throttle_, kb_brake_, 0.0f - kb_steer_);
    ImGui::EndGroup();
    ui::EndCard();
  }

  ui::BeginCard(ICON_FA_CLOCK, "运行设置");
  ImGui::BeginDisabled(Running());  // the running session keeps the config it started with
  ui::Row("仿真步长 s", "CARLA 每帧的仿真时间，最大 0.1 s。CarSim 每帧内部积分 步长 / t_step 步；"
                        "不是 t_step 的整数倍时，运行时自动对齐到最近的整数倍。控制算法文件里写了 FRAME_DT（例如 KMPPI 的 0.05）时，"
                        "运行用它，输出窗口会说明", fs * 8);
  EditDouble(cfg_["sync"], "frame_dt", 0.005, "%.3f", 0.001, 0.1);
  ui::Row("运行时长 s", "0 = 直到点“停止”，或 CarSim 到达 .sim 的结束时间（默认）。设了时长，到时会自动结束并停车", fs * 8);
  EditDouble(cfg_["sync"], "duration", 1.0, "%.1f", 0.0, 1e6);
  ui::RecordTarget("run:duration+", ImVec2(ImGui::GetItemRectMax().x - ImGui::GetFrameHeight(), ImGui::GetItemRectMin().y),
                   ImGui::GetItemRectMax());  // its "+" button
  ui::Row("运行时关闭渲染", "运行时 CARLA 不渲染画面，只算物理：约快 2.5 倍（实测路线跟随 30 s：16 s → 6.5 s）。运行中实时画面不更新；要采集数据或算法要用相机传感器时自动不关（输出窗口会说明）。运行结束后恢复原来的设置");
  bool nr = cfg_["sync"].value("no_render", false);
  if (ImGui::Checkbox("##run_norender", &nr)) cfg_["sync"]["no_render"] = nr;
  if (run_info_.contains("t_stop") && !run_info_.value("mock", true))
    ui::DimWrapped("上次运行：CarSim 结束时间 t = %.1f s，仿真步长 %g s（%d × t_step %g s）", run_info_.value("t_stop", 0.0),
                   run_info_.value("frame_dt", 0.0), run_info_.value("inner_steps", 0), run_info_.value("t_step", 0.0));
  ui::Row("运行记录目录", "每次运行在这里新建一个文件夹（时间_算法文件名），不覆盖以前的记录："
                          "log.csv（每个采样时刻的自车状态、CarSim 导出变量和控制算法的输出 u1 … un）、log_objects.csv（障碍物）、"
                          "log_lane.csv（车道）、config.json（这次的配置）、算法文件的副本、run.json（地图、出生点、结束原因、运行指标）。"
                          "记录哪些量在“场景信息”页勾选，采样周期在“数据采集”页设置；空 = 不记录。"
                          "旧配置里的 cosim_log.csv：文件夹建在它所在的目录，文件名沿用 cosim_log。磁盘剩余不到 10 GB 时停止写记录");
  EditString(cfg_["run"], "log_path");
  if (run_info_.contains("record_dir") && run_info_["record_dir"].is_string())
    ui::DimWrapped("最近一次运行的记录：%s（运行指标在“输出”页和 run.json 里）",
                   run_info_["record_dir"].get<std::string>().c_str());
  ImGui::EndDisabled();
  ui::EndCard();
}

// --------------------------------------------------------------------------
void App::DrawPanelView() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  ui::BeginCard(ICON_FA_VIDEO, "主车相机画面");
  ui::Row("视角", "前、后、左、右、俯视、斜上方六个方向，加车头和前轮特写；视口左上角的按钮也能切换");
  for (int i = 0; i < kViewModeCount; ++i) {
    const ViewModeDef& m = kViewModes[i];
    if (i % 4) ImGui::SameLine();
    else if (i) ImGui::SetCursorPosX(ui::LabelWidth());
    if (ImGui::RadioButton(m.name, view_rig_sensor_.empty() && view_mode_ == m.id)) {
      view_mode_ = m.id;
      if (view_on_) StartView();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", m.tip);
  }
  // Preview any camera of the current rig through its exact mount.
  std::vector<std::string> cams;
  for (const json& s : RigSensors())
    if (s.value("type", std::string()) == "rgb") cams.push_back(s.value("name", std::string()));
  if (!cams.empty()) {
    ui::Row("套件相机", "用传感器套件里相机的实际安装位置和视场角预览");
    std::string pick = view_rig_sensor_.empty() ? std::string("（选择）") : view_rig_sensor_;
    if (ComboStr("##rigcam", pick, cams)) {
      for (const json& s : RigSensors())
        if (s.value("name", std::string()) == pick) {
          view_rig_sensor_ = pick;
          const json attrs = s.value("attributes", json::object());
          StartView(RigMount(s), attrs.is_object() ? attrs.value("fov", 90.0f) : 90.0f);
          view_rig_sensor_ = pick;
        }
    }
  }
  const char* res[] = {"480×270", "640×360", "960×540", "1280×720"};
  ui::Row("分辨率", nullptr, fs * 8);
  if (ImGui::Combo("##res", &view_res_, res, 4) && view_on_) SendViews();
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
  ImGui::BeginDisabled(world_.value("ego_id", 0) == 0);
  if (!view_on_) {
    if (ui::Button(ICON_FA_PLAY, "打开画面", ui::Kind::Primary)) {
      view_auto_ = true;
      StartView();
    }
  } else if (ui::Button(ICON_FA_STOP, "关闭画面")) {
    // Like the viewport's ×: it stays closed, also for the next run's new ego.
    Call("view_stop", json::object(), nullptr);
    view_on_ = false;
    view_auto_ = false;
  }
  ui::RecordTarget("view:page_toggle");
  ImGui::EndDisabled();
  if (world_.value("ego_id", 0) == 0) { ImGui::SameLine(); ImGui::TextColored(p.text_dim, "先在“车辆与视角”页生成主车"); }
  if (view_on_) { ImGui::SameLine(); ImGui::TextColored(p.text_dim, "%d×%d · 已接收 %d 帧", view_w_, view_h_, view_frames_); }
  ImGui::TextColored(p.text_dim, ICON_FA_CIRCLE_INFO "  画面显示在中间的视口里；视口左上角也可以直接切换视角和布局。");
  ui::EndCard();

  ui::BeginCard(ICON_FA_TABLE_CELLS_LARGE, "多视图");
  const char* layouts[] = {"单画面", "1 大 + 3 小", "2 × 2"};
  ui::Row("布局", "多个视图同时显示：相机、语义分割、深度、实例分割、激光雷达点云、毫米波雷达，或传感器套件里的任意传感器");
  for (int i = 0; i < 3; ++i) {
    if (i) ImGui::SameLine();
    if (ImGui::RadioButton(layouts[i], view_layout_ == i) && view_layout_ != i) {
      view_layout_ = i;
      if (view_on_) SendViews();
    }
  }
  if (view_layout_ > 0) {
    const auto sources = ViewSources();
    std::vector<std::string> ids, labels;
    for (const auto& src : sources) { ids.push_back(src.first); labels.push_back(src.second); }
    for (int i = 1; i < 4; ++i) {
      ui::Row(Fmt("视图 %d", i).c_str(), nullptr, fs * 16);
      std::string v = panes_[i].source;
      if (ComboStr(Fmt("##pane%d", i).c_str(), v, ids, &labels)) {
        panes_[i].source = v;
        if (view_on_) SendViews();
      }
      if (view_on_ && panes_[i].frames > 0) {
        ImGui::SameLine();
        ImGui::TextColored(p.text_dim, "%d×%d", panes_[i].w, panes_[i].h);
      }
    }
    ImGui::TextColored(p.text_dim, ICON_FA_CIRCLE_INFO "  前视的语义 / 深度 / 实例用车头相机位置；选“套件 · …”则用传感器套件里的实际安装位置和参数。");
    ImGui::TextColored(p.text_dim, ICON_FA_CIRCLE_INFO "  视图越多，服务器渲染和传输越重；2 × 2 时每个视图 640×360。");
  }
  ui::EndCard();
}
