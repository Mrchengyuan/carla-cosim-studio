// Algorithm browser/params/disturbance, Test Scenario, and Scene Info panels.
#include <algorithm>
#include <cfloat>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "app.h"
#include "imgui.h"
#include "panel_helpers.h"
#include "ui_kit.h"

using appui::Fmt;
using panel_ui::ChoiceCard;
using panel_ui::EditString;
using panel_ui::InList;
using panel_ui::SetInList;

// --------------------------------------------------------------------------
// What the control algorithm gets each frame besides the CarSim exports, and
// what the records keep: the selected keys only (docs/场景与数据接口.md).
namespace {

struct KeyDef {
  const char* key;
  const char* desc;
};

const KeyDef kEgoKeys[] = {
    {"X", "位置 X（= CarSim Xo）"}, {"Y", "位置 Y（= Yo，左为正）"}, {"Z", "位置 Z"}, {"Yaw", "航向角"},
    {"Vx_global", "全局速度 x 分量"}, {"Vy_global", "全局速度 y 分量"}, {"Speed", "车速"},
    {"length", "车长"}, {"width", "车宽"}, {"height", "车高"}};
const KeyDef kObjectKeys[] = {
    {"parked", "是否地图里的停放车辆"}, {"model", "具体车型 / 行人模型"},
    {"length", "长"}, {"width", "宽"}, {"height", "高"},
    {"X", "全局位置 X"}, {"Y", "全局位置 Y"}, {"Z", "全局位置 Z"}, {"Yaw", "全局航向角"},
    {"Vx_global", "全局速度 x 分量"}, {"Vy_global", "全局速度 y 分量"}, {"Speed", "目标自身速度"},
    {"rel_x", "相对位置 x（前为正）"}, {"rel_y", "相对位置 y（左为正）"}, {"rel_yaw", "相对航向"},
    {"rel_vx", "相对速度 x（前方目标为负 = 在靠近）"}, {"rel_vy", "相对速度 y"},
    {"dist", "中心距离"}, {"gap", "包围盒间距（接触为 0）"}};
const KeyDef kLaneKeys[] = {
    {"width", "车道宽度"}, {"offset", "偏离车道中心（左为正）"}, {"heading_err", "航向偏差（左为正）"},
    {"curvature", "当前位置曲率"}, {"center_rel", "前方中心线点（自车坐标系）"},
    {"center_global", "前方中心线点（全局坐标系）"}, {"center_curvature", "中心线各点曲率"},
    {"left_marking", "左车道线类型"}, {"right_marking", "右车道线类型"},
    {"left_lane", "左侧相邻车道"}, {"right_lane", "右侧相邻车道"}, {"speed_limit", "限速"},
    {"in_junction", "是否在路口内"}, {"junction_dist", "到下一个路口的距离"},
    {"light_state", "前方红绿灯状态"}, {"light_dist", "到红绿灯停止线的距离"}};

// A group of keys, one row each: name, meaning, and two checkboxes: handed to
// the algorithm (algo) and kept in the records (rec). "全选" / "全不选" per column.
void KeyChecklist(const char* id, json& algo, json& rec, const KeyDef* defs, size_t n) {
  ImGui::PushID(id);
  auto bulk = [&](const char* label, json& arr, bool on) {
    if (ImGui::SmallButton(label)) for (size_t i = 0; i < n; ++i) SetInList(arr, defs[i].key, on);
  };
  ImGui::TextColored(ui::Colors().text_dim, "给算法");
  ImGui::SameLine();
  bulk("全选##a", algo, true);
  ImGui::SameLine();
  bulk("全不选##a", algo, false);
  ImGui::SameLine(0, ImGui::GetFontSize() * 1.5f);
  ImGui::TextColored(ui::Colors().text_dim, "记录");
  ImGui::SameLine();
  bulk("全选##r", rec, true);
  ImGui::SameLine();
  bulk("全不选##r", rec, false);
  if (ImGui::BeginTable("keys", 4, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH)) {
    ImGui::TableSetupColumn("变量", 0, 1.2f);
    ImGui::TableSetupColumn("含义", 0, 2.6f);
    ImGui::TableSetupColumn("给算法", ImGuiTableColumnFlags_WidthFixed);
    ImGui::TableSetupColumn("记录", ImGuiTableColumnFlags_WidthFixed);
    ImGui::TableHeadersRow();
    for (size_t i = 0; i < n; ++i) {
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      ImGui::TextUnformatted(defs[i].key);
      ImGui::TableSetColumnIndex(1);
      ImGui::TextColored(ui::Colors().text_dim, "%s", defs[i].desc);
      ImGui::PushID(static_cast<int>(i));
      ImGui::TableSetColumnIndex(2);
      bool on = InList(algo, defs[i].key);
      if (ImGui::Checkbox("##a", &on)) SetInList(algo, defs[i].key, on);
      ui::RecordTarget(std::string("key:") + id + ":" + defs[i].key);
      ImGui::TableSetColumnIndex(3);
      bool r = InList(rec, defs[i].key);
      if (ImGui::Checkbox("##r", &r)) SetInList(rec, defs[i].key, r);
      ui::RecordTarget(std::string("rec:") + id + ":" + defs[i].key);
      ImGui::PopID();
    }
    ImGui::EndTable();
  }
  ImGui::PopID();
}

// 控制算法 “浏览…”: the system's dialog when the backend runs on this computer; with
// the backend on a server (remote) that dialog cannot see its files, so a list of the
// server's folders and .py files (controller_browse). Either way the backend reads the
// file's entries (never runs it) and they fill “入口”.
std::string PreferEntry(const json& entries, const std::string& cur) {
  if (!entries.is_array() || entries.empty()) return cur;
  for (const json& e : entries)
    if (e == cur) return cur;
  for (const json& e : entries)
    if (e == "Controller") return "Controller";
  return entries[0].get<std::string>();
}

json Closure(double dist, int lane, double taper, double length, const char* kind) {
  return {{"distance_m", dist}, {"lane", lane}, {"taper_m", taper}, {"length_m", length}, {"kind", kind}};
}

json Actor(const char* type, double dist, int lane, double kmh, double trigger, double param) {
  return {{"type", type}, {"distance_m", dist}, {"lane", lane}, {"speed_kmh", kmh}, {"trigger_m", trigger}, {"param", param}};
}

}  // namespace

// 算法参数: the upper-case constants at the top of the algorithm file (NAME = number / text /
// True / False, the comment at the end of the line as the explanation), read by the backend
// without running the file. Changed values go in run.params[<file>] and are set on the loaded
// module before the algorithm object is made (session.apply_params); the file is not changed.
void App::DrawDisturb() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  if (!cfg_["run"].contains("disturb") || !cfg_["run"]["disturb"].is_object()) cfg_["run"]["disturb"] = json::object();
  json& x = cfg_["run"]["disturb"];
  if (!x.contains("noise") || !x["noise"].is_object()) x["noise"] = json::object();
  ImGui::Dummy(ImVec2(0, fs * 0.2f));
  ui::SectionCaption("干扰（检验算法的鲁棒性）");
  ImGui::BeginDisabled(Running());
  bool on = x.value("enabled", false);
  if (ImGui::Checkbox("开启干扰##disturb", &on)) x["enabled"] = on;
  ui::RecordTarget("disturb:on");
  ImGui::SameLine();
  ui::DimWrapped("只作用在你的算法看到的和发出的东西上：运行记录（log.csv）记的还是 CarSim 的真值，run.json 记下这次的干扰设置。");
  if (on) {
    const json& u = cfg_["carsim"].value("units", json::object());
    const double spd = u.value("speed", std::string("km/h")) == "km/h" ? 1.0 : 1.0 / 3.6;
    const double ang = u.value("angle", std::string("deg")) == "deg" ? 1.0 : 3.14159265358979 / 180.0;
    const double rate = u.value("rate", std::string("deg/s")) == "deg/s" ? 1.0 : 3.14159265358979 / 180.0;
    if (ui::Button(ICON_FA_WAND_MAGIC_SPARKLES, "典型设置")) {
      x["act_delay"] = 0.1;
      x["sense_delay"] = 0.05;
      x["lane_dropout"] = 0.05;
      x["noise"] = {{"Vx", 0.5 * spd}, {"Vy", 0.2 * spd}, {"AVz", 0.3 * rate}, {"Yaw", 0.2 * ang}};
    }
    ui::RecordTarget("disturb:preset");
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("执行器延迟 0.1 s、测量延迟 0.05 s、车道信息丢失 5%%，Vx / Vy / AVz / Yaw 加上常见传感器量级的噪声");
    auto num = [&](const char* key, const char* name, const char* tip, double lo, double hi, double step, const char* fmt) {
      ui::Row(name, tip, fs * 8);
      double v = x.value(key, 0.0);
      if (ImGui::InputDouble(Fmt("##dist_%s", key).c_str(), &v, step, step * 10, fmt)) x[key] = std::clamp(v, lo, hi);
    };
    num("act_delay", "执行器延迟 s", "算法的输出晚这么久才到 CarSim（按帧取整，最长 1 s）", 0.0, 1.0, 0.01, "%.3f");
    num("sense_delay", "测量延迟 s", "算法拿到的导出变量和场景是这么久以前的（按帧取整，最长 1 s）", 0.0, 1.0, 0.01, "%.3f");
    ui::Row("车道信息丢失 %", "每帧以这个概率拿不到车道信息（scene[\"lane\"] 为 None，像没识别到车道线）", fs * 8);
    float pct = static_cast<float>(x.value("lane_dropout", 0.0) * 100.0);
    if (ImGui::SliderFloat("##dist_drop", &pct, 0.0f, 100.0f, "%.0f %%")) x["lane_dropout"] = pct / 100.0;
    ui::Row("随机种子", "同样的设置和种子，每次运行的噪声和丢失都一样", fs * 8);
    int seed = x.value("seed", 0);
    if (ImGui::InputInt("##dist_seed", &seed)) x["seed"] = std::max(0, seed);
    ImGui::TextColored(p.text_dim, "导出变量的噪声（高斯，标准差；单位同导出变量，见“CarSim 动力学”页）");
    json& noise = x["noise"];
    std::vector<std::string> names;
    for (const json& n : cfg_["carsim"].value("export_names", json::array()))
      if (n.is_string()) names.push_back(n.get<std::string>());
    std::string drop;
    json renamed;
    int i = 0;
    for (auto it = noise.begin(); it != noise.end(); ++it, ++i) {
      ImGui::PushID(i);
      std::string name = it.key();
      ImGui::SetNextItemWidth(fs * 9);
      if (appui::ComboStr("##n", name, names) && name != it.key() && !noise.contains(name)) renamed = {it.key(), name};
      ImGui::SameLine();
      double sd = it.value().is_number() ? it.value().get<double>() : 0.0;
      ImGui::SetNextItemWidth(fs * 8);
      if (ImGui::InputDouble("##sd", &sd, 0.0, 0.0, "± %g")) it.value() = std::max(0.0, sd);
      ImGui::SameLine();
      if (ui::IconButton(ICON_FA_XMARK, "去掉", "dist_del")) drop = it.key();
      ImGui::PopID();
    }
    if (renamed.is_array()) {
      noise[renamed[1].get<std::string>()] = noise[renamed[0].get<std::string>()];
      noise.erase(renamed[0].get<std::string>());
    }
    if (!drop.empty()) noise.erase(drop);
    if (ui::Button(ICON_FA_PLUS, "添加噪声")) {
      for (const char* want : {"Vx", "Vy", "AVz", "Yaw", "Xo", "Yo"})
        if (!noise.contains(want) && std::find(names.begin(), names.end(), want) != names.end()) { noise[want] = 0.0; break; }
    }
  }
  ImGui::EndDisabled();
}

void App::DrawAlgoParams(const json& ctl) {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const std::string path = ctl.value("path", std::string());
  auto fetch = [this, path] {
    algo_params_path_ = path;
    algo_params_pending_ = true;
    be_.Request("controller_params", {{"path", path}}, [this, path](bool ok, const json& r, const std::string& err) {
      algo_params_pending_ = false;
      if (path != algo_params_path_) return;  // another file was picked meanwhile
      algo_params_ = ok ? r : json{{"params", json::array()}, {"error", err}};
      ++algo_params_ver_;
    });
  };
  if (!path.empty() && path != algo_params_path_ && be_.Connected() && !algo_params_pending_) fetch();
  ImGui::Dummy(ImVec2(0, fs * 0.2f));
  ui::SectionCaption("算法参数（文件开头的大写常数）");
  ImGui::SameLine();
  if (ui::IconButton(ICON_FA_ROTATE_RIGHT, "重新读取（改了文件以后）", "params_refresh") && be_.Connected()) fetch();
  ui::RecordTarget("params:refresh");
  const json list = algo_params_.value("params", json::array());
  const std::string err = algo_params_.value("error", std::string());
  if (!err.empty()) {
    ImGui::TextColored(p.text_dim, "读不了这个文件：%s", err.c_str());
    return;
  }
  if (list.empty()) {
    ui::DimWrapped("这个文件开头没有大写的常数（例如 TARGET_KMH = 40.0  # km/h，目标车速）；有的话会列在这里，可以直接改。");
    return;
  }
  if (!cfg_["run"].contains("params") || !cfg_["run"]["params"].is_object()) cfg_["run"]["params"] = json::object();
  json& all = cfg_["run"]["params"];
  if (!all.contains(path) || !all[path].is_object()) all[path] = json::object();
  json& over = all[path];
  ImGui::BeginDisabled(Running());
  if (ImGui::BeginTable("##params", 3, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
    ImGui::TableSetupColumn("名称", ImGuiTableColumnFlags_WidthFixed, fs * 10.0f);
    ImGui::TableSetupColumn("值", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, fs * 1.8f);
    int i = 0;
    for (const json& prm : list) {
      const std::string name = prm.value("name", std::string()), type = prm.value("type", std::string());
      const json file_v = prm.value("value", json());
      const bool changed = over.contains(name);
      ImGui::PushID(i++);
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      if (changed) ImGui::TextColored(p.accent, "%s", name.c_str());
      else ImGui::TextUnformatted(name.c_str());
      ui::RecordTarget("params:" + name);
      if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s\n文件里：%s（第 %d 行）", prm.value("comment", std::string()).c_str(), file_v.dump().c_str(),
                          prm.value("line", 0));
      ImGui::TableNextColumn();
      ImGui::SetNextItemWidth(-FLT_MIN);
      json cur = changed ? over[name] : file_v;
      bool edited = false;
      if (type == "bool") {
        bool b = cur.is_boolean() ? cur.get<bool>() : false;
        if (ImGui::Checkbox("##v", &b)) { cur = b; edited = true; }
      } else if (type == "int") {
        int v = cur.is_number() ? cur.get<int>() : 0;
        if (ImGui::InputInt("##v", &v, 0, 0)) { cur = v; edited = true; }
      } else if (type == "float") {
        double v = cur.is_number() ? cur.get<double>() : 0.0;
        if (ImGui::InputDouble("##v", &v, 0.0, 0.0, "%g")) { cur = v; edited = true; }
      } else {
        char buf[256];
        std::snprintf(buf, sizeof(buf), "%s", cur.is_string() ? cur.get<std::string>().c_str() : "");
        if (ImGui::InputText("##v", buf, sizeof(buf))) { cur = std::string(buf); edited = true; }
      }
      if (ImGui::IsItemHovered() && !prm.value("comment", std::string()).empty())
        ImGui::SetTooltip("%s", prm.value("comment", std::string()).c_str());
      if (edited) {
        if (cur == file_v) over.erase(name);
        else over[name] = cur;
      }
      ImGui::TableNextColumn();
      if (changed && ui::IconButton(ICON_FA_ROTATE_LEFT, "恢复文件里的值", "undo")) over.erase(name);
      ImGui::PopID();
    }
    ImGui::EndTable();
  }
  // Values changed for names the file no longer has.
  std::vector<std::string> stale;
  for (const auto& kv : over.items())
    if (std::none_of(list.begin(), list.end(), [&](const json& x) { return x.value("name", std::string()) == kv.key(); }))
      stale.push_back(kv.key());
  for (const auto& n : stale) over.erase(n);
  if (!over.empty()) {
    if (ui::Button(ICON_FA_ROTATE_LEFT, Fmt("全部恢复（%d 个改过）", static_cast<int>(over.size())).c_str())) over = json::object();
    ui::RecordTarget("params:reset");
  }
  ImGui::EndDisabled();
  ui::DimWrapped("改过的值（蓝色）在每次运行加载算法后生效：写回模块里的同名常数，输出窗口列出这次改了哪些，run.json 里也记下；"
                 "文件本身不改。算法要在运行时（reset、control 里）读这些常数，改动才起作用。");
}

void App::EditAlgoPath(json& ctl) {
  const float bw = ImGui::GetFrameHeight() + ImGui::GetStyle().FramePadding.x * 2;
  ImGui::SetNextItemWidth(std::max(ImGui::GetFontSize() * 6, ImGui::GetContentRegionAvail().x - bw - ImGui::GetStyle().ItemSpacing.x));
  EditString(ctl, "path");
  ImGui::SameLine();
  const bool click = ui::IconButton(ICON_FA_FOLDER_OPEN, Remote() ? "浏览…（云服务器上的算法文件）" : "浏览…（选择 .py 文件）",
                                    "algo:browse");
  ui::RecordTarget("algo:browse");
  if (!click) return;
  if (Remote()) {
    algo_browser_open_ = true;
    algo_sel_ = json();
    algo_browse_ = json::object();
    AlgoBrowse(ctl.value("path", std::string()));
    return;
  }
  std::string picked, err;
  if (!plat::PickFile("选择控制算法（.py 文件）", "py", picked, err)) {
    if (!err.empty()) Log(err, "warn");
    return;
  }
  ctl["path"] = picked;
  // The backend writes it the config's way (relative inside the bridge folder) and reads the entries.
  be_.Request("controller_browse", {{"path", picked}}, [this, picked](bool ok, const json& r, const std::string&) {
    json& c = cfg_["run"]["controller"];
    if (!ok || !r.is_object() || Running() || c.value("path", std::string()) != picked) return;
    const std::string name = std::filesystem::u8path(picked).filename().u8string();
    for (const json& f : r.value("files", json::array()))
      if (f.value("name", std::string()) == name) {
        c["path"] = f.value("path", picked);
        c["entry"] = PreferEntry(f.value("entries", json::array()), c.value("entry", std::string("Controller")));
      }
  });
}

void App::AlgoBrowse(const std::string& path) {
  algo_browse_pending_ = true;
  algo_browse_err_.clear();
  be_.Request("controller_browse", {{"path", path}}, [this](bool ok, const json& r, const std::string& err) {
    algo_browse_pending_ = false;
    if (ok && r.is_object()) {
      algo_browse_ = r;
    } else {
      algo_browse_err_ = err.find("未知命令") != std::string::npos
                             ? "云服务器上的后端版本较旧，不能浏览：请更新服务器上的仓库，或直接输入路径"
                             : (err.empty() ? std::string("没能读取这个文件夹") : err);
    }
  });
}

void App::DrawAlgoBrowser(json& ctl) {
  const char* kTitle = "选择控制算法（云服务器上的文件）";
  if (algo_browser_open_) {
    ImGui::OpenPopup(kTitle);
    algo_browser_open_ = false;
  }
  ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
  if (!ImGui::BeginPopupModal(kTitle, nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return;
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const json& b = algo_browse_;
  const std::string folder = b.value("folder", std::string());
  ui::DimWrapped("云服务器上的文件夹和 .py 文件。点文件夹进入，点文件选中（双击直接选定），入口自动填好。");
  // Up, controllers, where we are.
  const bool top = !b.contains("parent") || b["parent"].is_null();
  ImGui::BeginDisabled(algo_browse_pending_ || top);
  if (ui::Button(ICON_FA_ARROW_UP, "上一级")) {
    algo_sel_ = json();
    AlgoBrowse(b["parent"].get<std::string>());
  }
  ImGui::EndDisabled();
  ui::RecordTarget("algo:up");
  ImGui::SameLine();
  ImGui::BeginDisabled(algo_browse_pending_);
  if (ui::Button(ICON_FA_HOUSE, "controllers")) {
    algo_sel_ = json();
    AlgoBrowse("controllers");
  }
  ImGui::EndDisabled();
  ui::RecordTarget("algo:home");
  ImGui::SameLine();
  ImGui::AlignTextToFramePadding();
  ImGui::TextColored(p.accent, ICON_FA_FOLDER_OPEN);
  ImGui::SameLine();
  ImGui::TextUnformatted(folder.empty() ? "…" : b.value("shown", folder).c_str());
  if (!b.value("note", std::string()).empty()) ImGui::TextColored(p.warning, "%s", b.value("note", std::string()).c_str());

  // The folder's sub-folders and .py files.
  const float w = fs * 46, row1 = fs * 1.7f, row2 = fs * 2.7f;
  ImGui::BeginChild("##algo_list", ImVec2(w, fs * 20), ImGuiChildFlags_Borders);
  ImDrawList* dl = ImGui::GetWindowDrawList();
  bool choose = false;
  if (!algo_browse_err_.empty()) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextColored(p.danger, "%s", algo_browse_err_.c_str());
    ImGui::PopTextWrapPos();
  } else if (folder.empty()) {
    ImGui::TextDisabled("正在读取 ...");
  } else {
    for (const json& d : b.value("dirs", json::array())) {
      const std::string name = d.get<std::string>();
      ImGui::PushID(("d:" + name).c_str());
      if (ImGui::Selectable("##dir", false, 0, ImVec2(0, row1)) && !algo_browse_pending_) {
        algo_sel_ = json();
        AlgoBrowse(folder + "/" + name);
      }
      ui::RecordTarget("algo:dir:" + name);
      const ImVec2 a = ImGui::GetItemRectMin();
      dl->AddText(ImVec2(a.x + fs * 0.4f, a.y + (row1 - fs) * 0.5f), ImGui::GetColorU32(p.warning), ICON_FA_FOLDER);
      dl->AddText(ImVec2(a.x + fs * 2.0f, a.y + (row1 - fs) * 0.5f), ImGui::GetColorU32(p.text), name.c_str());
      ImGui::PopID();
    }
    const json files = b.value("files", json::array());
    for (const json& f : files) {
      const std::string name = f.value("name", std::string()), path = f.value("path", std::string());
      const json entries = f.value("entries", json::array());
      const std::string err = f.value("error", std::string()), doc = f.value("doc", std::string());
      ImGui::PushID(("f:" + name).c_str());
      const bool sel = algo_sel_.is_object() && algo_sel_.value("path", std::string()) == path;
      if (ImGui::Selectable("##file", sel, ImGuiSelectableFlags_AllowDoubleClick, ImVec2(0, row2))) {
        algo_sel_ = f;
        algo_sel_entry_ = PreferEntry(entries, ctl.value("entry", std::string("Controller")));
        if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) choose = true;
      }
      ui::RecordTarget("algo:file:" + name);
      const ImVec2 a = ImGui::GetItemRectMin(), z = ImGui::GetItemRectMax();
      dl->PushClipRect(a, z, true);
      dl->AddText(ImVec2(a.x + fs * 0.4f, a.y + fs * 0.25f), ImGui::GetColorU32(p.accent), ICON_FA_FILE_CODE);
      dl->AddText(ImVec2(a.x + fs * 2.0f, a.y + fs * 0.25f), ImGui::GetColorU32(p.text), name.c_str());
      std::string tag;
      for (const json& e : entries) tag += (tag.empty() ? "入口 " : "、") + e.get<std::string>();
      if (!tag.empty()) {
        const float tw = ImGui::CalcTextSize(tag.c_str()).x;
        dl->AddText(ImVec2(z.x - tw - fs * 0.6f, a.y + fs * 0.25f), ImGui::GetColorU32(p.success), tag.c_str());
      }
      const std::string line2 = !err.empty() ? err : !doc.empty() ? doc : entries.empty() ? "（没有找到带 control() 的类或 control 函数）" : "";
      dl->AddText(ImGui::GetFont(), fs * 0.9f, ImVec2(a.x + fs * 2.0f, a.y + fs * 1.35f),
                  ImGui::GetColorU32(!err.empty() ? p.danger : p.text_dim), line2.c_str());
      dl->PopClipRect();
      ImGui::PopID();
    }
    if (files.empty() && b.value("dirs", json::array()).empty()) ImGui::TextDisabled("这个文件夹是空的");
    else if (files.empty()) ImGui::TextDisabled("这个文件夹里没有 .py 文件");
  }
  ImGui::EndChild();

  // The file picked, its entry.
  if (algo_sel_.is_object()) {
    const json entries = algo_sel_.value("entries", json::array());
    ImGui::Text("已选：%s", algo_sel_.value("path", std::string()).c_str());
    if (!algo_sel_.value("error", std::string()).empty()) {
      ImGui::TextColored(p.danger, "这个文件现在读不了（运行时会报同样的错误），仍可以选");
    } else if (entries.empty()) {
      ImGui::TextColored(p.warning, "没有找到带 control() 的类或 control 函数：“入口”保持 %s", ctl.value("entry", std::string()).c_str());
    } else if (entries.size() > 1) {
      ImGui::AlignTextToFramePadding();
      ImGui::TextUnformatted("入口：");
      ImGui::SameLine();
      ImGui::SetNextItemWidth(fs * 12);
      if (ImGui::BeginCombo("##algo_entry", algo_sel_entry_.c_str())) {
        for (const json& e : entries) {
          const std::string n = e.get<std::string>();
          if (ImGui::Selectable(n.c_str(), n == algo_sel_entry_)) algo_sel_entry_ = n;
        }
        ImGui::EndCombo();
      }
    } else {
      ImGui::Text("入口：%s", algo_sel_entry_.c_str());
    }
  } else {
    ImGui::TextDisabled("还没有选中文件");
  }
  const ImVec2 bsize(fs * 7, 0);
  ImGui::BeginDisabled(!algo_sel_.is_object());
  if (ui::Button(ICON_FA_CHECK, "选择", ui::Kind::Primary, bsize)) choose = true;
  ImGui::EndDisabled();
  ui::RecordTarget("algo:choose");
  ImGui::SameLine();
  if (ui::Button("", "取消", ui::Kind::Secondary, bsize) || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
  ui::RecordTarget("algo:cancel");
  if (choose && algo_sel_.is_object()) {
    ctl["path"] = algo_sel_.value("path", std::string());
    if (!algo_sel_.value("entries", json::array()).empty()) ctl["entry"] = algo_sel_entry_;
    ImGui::CloseCurrentPopup();
  }
  ImGui::EndPopup();
}

// --------------------------------------------------------------------------
// 测试场景: lane closures with cones or barriers, placed by the backend at a run's
// start along the road from the spawn point (scenario.py). Presets for the Town04
// highway start (spawn point 41: four lanes one way, the car in the second from
// the left, about 850 m without a junction ahead), each value editable.
void App::UseScenarioStart() {
  const json st = world_.value("scenario_start", json());
  if (!st.is_object()) {
    Log("测试场景：地图 " + world_.value("map", std::string()) + " 上没有找到单向 4 车道、车在左数第 2 条的出生点", "warn");
    return;
  }
  cfg_["carla"]["spawn_index"] = st.value("index", 0);
  Log(Fmt("测试场景：出生点设为 %d（单向 4 车道，车在左数第 2 条，前方约 %d m 没有路口）", st.value("index", 0),
          st.value("free_m", 0)));
}

void App::UseTown04Start() {
  if (world_.value("scenario_start", json()).is_object()) UseScenarioStart();
  else LoadMap("Town04_Opt", [this] { UseScenarioStart(); });  // the map's start is known once it is loaded
}

const std::vector<TestScenePreset>& TestScenePresets() {
  static const std::vector<TestScenePreset> kPresets = {
      {"scn:preset:0", "封闭本车道（锥桶）", "前方 250 m 起封闭车所在的车道，要向左或向右换道绕开",
       json::array({Closure(250, 0, 40, 100, "cones")})},
      {"scn:preset:1", "封闭左侧车道（护栏）", "前方 250 m 起用护栏封闭左边一条车道：车道本身不用让，考验不误判",
       json::array({Closure(250, -1, 30, 120, "barrier")})},
      {"scn:preset:2", "连续两处封道", "250 m 处封闭本车道，550 m 处封闭左侧车道：往左绕开的要再换回来",
       json::array({Closure(250, 0, 40, 80, "cones"), Closure(550, -1, 40, 80, "cones")})},
      {"scn:preset:3", "只剩一条车道", "300 m 处封闭本车道和右边两条，只剩最左一条能走：要连续向左并线",
       json::array({Closure(300, 0, 40, 100, "cones"), Closure(300, 1, 40, 100, "cones"), Closure(300, 2, 40, 100, "cones")})},
  };
  return kPresets;
}

const std::vector<TestScenePreset>& TestActorPresets() {
  static const std::vector<TestScenePreset> kActors = {
      {"scn:actor:0", "前车慢行", "前方 80 m 本车道一辆车以 40 km/h 匀速行驶：跟车或超车", json::array({Actor("slow_car", 80, 0, 40, 0, 0)})},
      {"scn:actor:1", "前车急刹", "前方 60 m 一辆车以 60 km/h 行驶，你跟近到 40 m 时以 6 m/s² 刹停：紧急制动",
       json::array({Actor("lead_brake", 60, 0, 60, 40, 6)})},
      {"scn:actor:2", "旁车切入", "左侧车道前方 40 m 一辆车以 50 km/h 行驶，你靠近到 25 m 时用 2.5 s 并进你的车道",
       json::array({Actor("cut_in", 40, -1, 50, 25, 2.5)})},
      {"scn:actor:3", "行人横穿", "前方 120 m 路右侧有行人，你靠近到 45 m 时以 5 km/h 横穿你的车道",
       json::array({Actor("pedestrian", 120, 1, 5, 45, 0)})},
  };
  return kActors;
}

void App::DrawPanelTestScene() {
  if (!cfg_.contains("scenario") || !cfg_["scenario"].is_object()) {
    ImGui::TextDisabled("等待后端返回配置 ...");
    return;
  }
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  json& sc = cfg_["scenario"];
  if (!sc.contains("closures") || !sc["closures"].is_array()) sc["closures"] = json::array();
  json& list = sc["closures"];
  ImGui::BeginDisabled(Running());  // a run keeps the scenario it started with

  ui::BeginCard(ICON_FA_MAP, "地图和起点");
  // The backend finds the start on the map (scenario.find_start): its spawn point
  // number differs between CARLA builds (Town04: 41 in the release, 39 built from source).
  const std::string map = world_.value("map", std::string());
  const int spawn = cfg_.contains("carla") ? cfg_["carla"].value("spawn_index", 0) : 0;
  const json start = world_.value("scenario_start", json());
  const bool has_start = start.is_object();
  const int start_index = has_start ? start.value("index", -1) : -1;
  auto use_start = [this] { UseScenarioStart(); };
  if (has_start && spawn == start_index) {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextColored(p.success, ICON_FA_CIRCLE_CHECK "  %s，出生点 %d：单向 4 车道，车在左数第 2 条，前方约 %d m 没有路口",
                       map.c_str(), spawn, start.value("free_m", 0));
    ImGui::PopTextWrapPos();
    ui::RecordTarget("scn:start_ok");
  } else {
    ImGui::PushTextWrapPos(0.0f);
    if (has_start)
      ImGui::TextColored(p.warning, ICON_FA_TRIANGLE_EXCLAMATION "  预设按单向 4 车道、车在左数第 2 条的起点设计：这张地图（%s）上是出生点 %d"
                         "（前方约 %d m 没有路口），现在是出生点 %d", map.c_str(), start_index, start.value("free_m", 0), spawn);
    else
      ImGui::TextColored(p.warning, ICON_FA_TRIANGLE_EXCLAMATION "  预设按 Town04 高速的起点设计（单向 4 车道，车在左数第 2 条，前方约 850 m 没有路口）。"
                         "现在：%s", map.empty() ? "未连接 CARLA" : ("地图 " + map + " 上没有这样的出生点").c_str());
    ImGui::PopTextWrapPos();
    ImGui::BeginDisabled(!carla_connected_ || !busy_.empty());
    if (has_start ? ui::Button(ICON_FA_LOCATION_DOT, Fmt("用出生点 %d 作起点", start_index).c_str(), ui::Kind::Primary)
                  : ui::Button(ICON_FA_ROAD, "切到 Town04 高速起点", ui::Kind::Primary)) {
      if (has_start)
        use_start();
      else
        LoadMap("Town04_Opt", use_start);  // the map's start is known once it is loaded
    }
    ImGui::EndDisabled();
    ui::RecordTarget("scn:town04");
    ui::DimWrapped("在别的地图、别的出生点也能用：距离和车道都相对出生点算，只是那里要有对应的车道和足够长的路。");
  }
  ui::EndCard();

  ui::BeginCard(ICON_FA_ROAD_BARRIER, "施工封道");
  bool on = sc.value("enabled", false);
  if (ImGui::Checkbox("运行时摆放封道", &on)) sc["enabled"] = on;
  ui::RecordTarget("scn:enabled");
  ui::DimWrapped("点“运行”时按下表摆好锥桶或护栏，下一次运行开始时清掉重摆，所以每次运行的场景都一样。");
  ImGui::Dummy(ImVec2(0, fs * 0.2f));
  ui::SectionCaption("预设（点一下替换下表）");
  const auto& kPresets = TestScenePresets();
  static const char* kLanes[] = {"左侧第 3 条", "左侧第 2 条", "左侧第 1 条", "本车道", "右侧第 1 条", "右侧第 2 条", "右侧第 3 条"};
  for (size_t i = 0; i < kPresets.size(); ++i) {
    if (i) ImGui::SameLine();
    if (ui::Button("", kPresets[i].name)) {
      list = kPresets[i].closures;
      sc["enabled"] = true;
    }
    ui::RecordTarget(kPresets[i].id);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", kPresets[i].tip);
  }
  ImGui::Dummy(ImVec2(0, fs * 0.2f));
  ui::SectionCaption("封道（距离从出生点沿道路算；车道相对出生时所在的车道）");
  int remove = -1;
  // Stretched to the panel's width (fixed widths pushed 类型 and the delete button out of a narrow panel).
  if (ImGui::BeginTable("##closures", 7, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
    ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, fs * 1.2f);
    ImGui::TableSetupColumn("距离 m", ImGuiTableColumnFlags_WidthStretch, 5.0f);
    ImGui::TableSetupColumn("车道", ImGuiTableColumnFlags_WidthStretch, 7.0f);
    ImGui::TableSetupColumn("渐变段 m", ImGuiTableColumnFlags_WidthStretch, 5.0f);
    ImGui::TableSetupColumn("封闭长度 m", ImGuiTableColumnFlags_WidthStretch, 5.5f);
    ImGui::TableSetupColumn("类型", ImGuiTableColumnFlags_WidthStretch, 4.5f);
    ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, fs * 1.8f);
    ImGui::TableHeadersRow();
    for (size_t i = 0; i < list.size(); ++i) {
      json& c = list[i];
      if (!c.is_object()) c = Closure(250, 0, 40, 100, "cones");
      ImGui::PushID(static_cast<int>(i));
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      ImGui::Text("%d", static_cast<int>(i + 1));
      auto num = [&](const char* id, const char* key, double lo, double hi) {
        ImGui::TableNextColumn();
        double v = c.value(key, 0.0);
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::InputDouble(id, &v, 0.0, 0.0, "%.0f")) c[key] = std::max(lo, std::min(hi, v));
      };
      num("##dist", "distance_m", 1, 5000);
      ImGui::TableNextColumn();
      int lane = std::max(-3, std::min(3, c.value("lane", 0)));
      int idx = lane + 3;
      ImGui::SetNextItemWidth(-FLT_MIN);
      if (ImGui::Combo("##lane", &idx, kLanes, 7)) c["lane"] = idx - 3;
      num("##taper", "taper_m", 0, 300);
      num("##len", "length_m", 1, 3000);
      ImGui::TableNextColumn();
      int kind = c.value("kind", std::string("cones")) == "barrier" ? 1 : 0;
      static const char* kKinds[] = {"锥桶", "护栏"};
      ImGui::SetNextItemWidth(-FLT_MIN);
      if (ImGui::Combo("##kind", &kind, kKinds, 2)) c["kind"] = kind ? "barrier" : "cones";
      ImGui::TableNextColumn();
      if (ui::IconButton(ICON_FA_TRASH_CAN, "删除这一处", "del")) remove = static_cast<int>(i);
      ui::RecordTarget("scn:del:" + std::to_string(i));
      ImGui::PopID();
    }
    ImGui::EndTable();
  }
  if (remove >= 0) list.erase(list.begin() + remove);
  if (list.empty()) ImGui::TextDisabled("还没有封道：点上面的预设，或点“添加一处封道”");
  if (ui::Button(ICON_FA_PLUS, "添加一处封道")) {
    double next = 250;
    for (const json& c : list)
      if (c.is_object()) next = std::max(next, c.value("distance_m", 0.0) + c.value("taper_m", 0.0) + c.value("length_m", 0.0) + 100);
    list.push_back(Closure(next, 0, 40, 100, "cones"));
    sc["enabled"] = true;
  }
  ui::RecordTarget("scn:add");
  ui::DimWrapped("一处封道 = 渐变段（锥桶 / 护栏斜着把车道收窄：本车道和右侧的从右往左，左侧的从左往右）+ 封闭段（两侧有车道的边各摆一排）"
                 "+ 渐变段后面一块箭头导向牌。锥桶渐变段每 3 m 一个、封闭段每 6 m 一个；护栏首尾相接。");
  ui::EndCard();

  // 动态目标: moving actors placed every frame along the lanes (scenario.py Movers).
  ui::BeginCard(ICON_FA_CAR_SIDE, "动态目标");
  if (!sc.contains("actors") || !sc["actors"].is_array()) sc["actors"] = json::array();
  json& actors = sc["actors"];
  ui::SectionCaption("预设（点一下替换下表）");
  const auto& aps = TestActorPresets();
  for (size_t i = 0; i < aps.size(); ++i) {
    if (i) ImGui::SameLine();
    if (ui::Button("", aps[i].name)) {
      actors = aps[i].closures;
      sc["enabled"] = true;
    }
    ui::RecordTarget(aps[i].id);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", aps[i].tip);
  }
  static const char* kTypes[] = {"slow_car", "lead_brake", "cut_in", "pedestrian"};
  static const char* kTypeNames[] = {"前车慢行", "前车急刹", "旁车切入", "行人横穿"};
  int remove_a = -1;
  // Fixed column widths, scrolled sideways in a narrow panel (a height for its rows: see 批量测试).
  const float actors_h = ImGui::GetFrameHeightWithSpacing() * (std::min<size_t>(actors.size(), 8) + 1.3f) + ImGui::GetStyle().ScrollbarSize;
  if (!actors.empty() &&
      ImGui::BeginTable("##actors", 8, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit |
                                           ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY, ImVec2(0, actors_h))) {
    ImGui::TableSetupScrollFreeze(1, 1);
    ImGui::TableSetupColumn("#", ImGuiTableColumnFlags_WidthFixed, fs * 1.5f);
    ImGui::TableSetupColumn("类型", ImGuiTableColumnFlags_WidthFixed, fs * 5.5f);
    ImGui::TableSetupColumn("距离 m", ImGuiTableColumnFlags_WidthFixed, fs * 4.0f);
    ImGui::TableSetupColumn("车道", ImGuiTableColumnFlags_WidthFixed, fs * 6.5f);
    ImGui::TableSetupColumn("km/h", ImGuiTableColumnFlags_WidthFixed, fs * 3.5f);
    ImGui::TableSetupColumn("触发 m", ImGuiTableColumnFlags_WidthFixed, fs * 3.5f);
    ImGui::TableSetupColumn("参数", ImGuiTableColumnFlags_WidthFixed, fs * 3.5f);
    ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, fs * 1.8f);
    ImGui::TableHeadersRow();
    for (size_t i = 0; i < actors.size(); ++i) {
      json& a = actors[i];
      if (!a.is_object()) a = Actor("slow_car", 80, 0, 40, 0, 0);
      ImGui::PushID(static_cast<int>(1000 + i));
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::AlignTextToFramePadding();
      ImGui::Text("%d", static_cast<int>(i + 1));
      ImGui::TableNextColumn();
      int ti = 0;
      for (int k = 0; k < 4; ++k) if (a.value("type", std::string()) == kTypes[k]) ti = k;
      ImGui::SetNextItemWidth(-FLT_MIN);
      if (ImGui::Combo("##type", &ti, kTypeNames, 4)) a["type"] = kTypes[ti];
      auto num = [&](const char* id, const char* key, double lo, double hi, const char* fmt) {
        ImGui::TableNextColumn();
        double v = a.value(key, 0.0);
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::InputDouble(id, &v, 0.0, 0.0, fmt)) a[key] = std::max(lo, std::min(hi, v));
      };
      num("##dist", "distance_m", 1, 5000, "%.0f");
      ImGui::TableNextColumn();
      if (ti == 1) {  // brakes ahead of the ego: its lane
        ImGui::TextDisabled("本车道");
      } else {
        int lane = std::max(-3, std::min(3, a.value("lane", 0)));
        int idx = lane + 3;
        ImGui::SetNextItemWidth(-FLT_MIN);
        if (ImGui::Combo("##lane", &idx, kLanes, 7)) a["lane"] = idx - 3;
        if (ti == 3 && ImGui::IsItemHovered()) ImGui::SetTooltip("行人从这一侧出发（本车道和右侧 = 从右，左侧 = 从左）");
      }
      num("##kmh", "speed_kmh", 0, 200, "%.0f");
      if (ti == 0) { ImGui::TableNextColumn(); ImGui::TextDisabled("—"); }
      else num("##trig", "trigger_m", 0, 500, "%.0f");
      if (ti == 1 || ti == 2) {
        num("##param", "param", 0.1, 20, "%.1f");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", ti == 1 ? "减速度 m/s²" : "切入用时 s");
      } else {
        ImGui::TableNextColumn();
        ImGui::TextDisabled("—");
      }
      ImGui::TableNextColumn();
      if (ui::IconButton(ICON_FA_TRASH_CAN, "删除这一个", "adel")) remove_a = static_cast<int>(i);
      ui::RecordTarget("scn:adel:" + std::to_string(i));
      ImGui::PopID();
    }
    ImGui::EndTable();
  }
  if (remove_a >= 0) actors.erase(actors.begin() + remove_a);
  if (ui::Button(ICON_FA_PLUS, "添加一个动态目标")) {
    actors.push_back(Actor("slow_car", 80, 0, 40, 0, 0));
    sc["enabled"] = true;
  }
  ui::RecordTarget("scn:aadd");
  ui::DimWrapped("距离从出生点沿道路算；触发 = 你的车离它这么近时开始动作。前车急刹的参数是减速度（m/s²），旁车切入的参数是切入用时（s），"
                 "它从选定的相邻车道并进你出生时的车道。它们每帧按车道精确摆放，每次运行完全一样，在算法里就是 scene[\"objects\"] 里的车和行人"
                 "（速度是真实值），撞上照常判碰撞。“运行时摆放封道”同时控制它们。");
  ui::EndCard();

  ui::BeginCard(ICON_FA_CODE, "在控制算法里");
  const json types = cfg_.contains("scene") ? cfg_["scene"].value("object_types", json::array()) : json::array();
  bool gets = false;
  for (const json& t : types) gets = gets || t == "static";
  if (!gets) {
    ImGui::TextColored(p.warning, ICON_FA_TRIANGLE_EXCLAMATION "  “场景信息”页障碍物没有勾选“施工锥桶 / 护栏”：算法收不到它们");
    if (ui::Button(ICON_FA_CHECK, "勾选")) cfg_["scene"]["object_types"].push_back("static");
    ui::RecordTarget("scn:types");
  }
  ui::DimWrapped("锥桶、护栏和导向牌作为 type = \"static\" 的目标出现在 scene[\"objects\"] 里（按距离从近到远），和车辆一样有 rel_x、rel_y（自车坐标，左为正）、"
                 "length、width 和 gap（到自车包围盒的最近距离）。撞上会按“场景信息”页的碰撞设置记录或停止运行；run.json 里记下这次摆了哪些封道。");
  ui::EndCard();
  ImGui::EndDisabled();
}

void App::DrawPanelScene() {
  if (!cfg_.contains("scene")) { ImGui::TextDisabled("等待后端返回配置 ..."); return; }
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  json& sc = cfg_["scene"];
  if (!sc.contains("record") || !sc["record"].is_object()) sc["record"] = json::object();
  json& rec = sc["record"];
  for (const char* k : {"ego", "objects", "lane"})
    if (!rec.contains(k) || !rec[k].is_array()) rec[k] = json::array();
  const json units = cfg_.contains("carsim") ? cfg_["carsim"].value("units", json::object()) : json::object();
  const std::string su = units.value("speed", std::string("km/h")), au = units.value("angle", std::string("deg"));

  ui::BeginCard(ICON_FA_CIRCLE_INFO, "说明");
  ui::DimWrapped("每个量有两个勾选框：“给算法”= 每帧交给控制算法 control(exports, t, dt, scene)；“记录”= 写进运行记录和数据采集。没勾的量就没有。"
                 "坐标系、单位一律按 CarSim：全局坐标系原点在出生点，自车坐标系原点在 CarSim 参考点，x 向前、y 向左（左为正）；"
                 "速度 %s、角度 %s（跟随“CarSim 动力学”页的导出单位），长度 m。每个量的定义见 docs/场景与数据接口.md。",
                 su.c_str(), au.c_str());
  ui::EndCard();

  ImGui::BeginDisabled(Running());
  ui::BeginCard(ICON_FA_CAR, "障碍物（自车 50 m 内，由近到远）");
  json& types = sc["object_types"];
  static const KeyDef kTypes[] = {{"vehicle", "行驶的车辆"}, {"walker", "行人"}, {"parked", "地图里的停放车辆"},
                                  {"static", "施工锥桶 / 护栏（测试场景）"}};
  for (const auto& t : kTypes) {
    bool on = InList(types, t.key);
    if (ImGui::Checkbox(t.desc, &on)) SetInList(types, t.key, on);
    ImGui::SameLine(0, fs * 1.2f);
  }
  ImGui::NewLine();
  ui::DimWrapped("每个障碍物始终带 id（整次运行不变）和 type（vehicle / walker / static：测试场景的锥桶、护栏、导向牌）。");
  KeyChecklist("objects", sc["objects"], rec["objects"], kObjectKeys, sizeof(kObjectKeys) / sizeof(kObjectKeys[0]));
  ui::EndCard();

  ui::BeginCard(ICON_FA_ROAD, "车道（一列全不选 = 那一方没有车道信息）");
  KeyChecklist("lane", sc["lane"], rec["lane"], kLaneKeys, sizeof(kLaneKeys) / sizeof(kLaneKeys[0]));
  ui::EndCard();

  ui::BeginCard(ICON_FA_CAR_SIDE, "自车");
  KeyChecklist("ego", sc["ego"], rec["ego"], kEgoKeys, sizeof(kEgoKeys) / sizeof(kEgoKeys[0]));
  ui::EndCard();

  ui::BeginCard(ICON_FA_SATELLITE_DISH, "传感器数据（给算法）");
  const json& rig = RigSensors();
  if (rig.empty()) ui::DimWrapped("“传感器套件”里还没有传感器。");
  for (const json& s : rig) {
    const std::string name = s.value("name", std::string());
    const bool enabled = s.value("enabled", true);
    bool on = enabled && InList(sc["sensors"], name);
    ImGui::PushID(static_cast<int>(&s - &rig[0]));  // names may repeat while being edited
    ImGui::BeginDisabled(!enabled);
    if (ImGui::Checkbox(name.c_str(), &on)) SetInList(sc["sensors"], name, on);
    ImGui::EndDisabled();
    ImGui::PopID();
    ImGui::SameLine();
    ImGui::TextColored(p.text_dim, "%s%s", s.value("type", std::string()).c_str(), enabled ? "" : "（套件里已停用）");
  }
  ui::DimWrapped("勾选的传感器每帧以 numpy 数组给算法（每帧要等数据，会变慢）。数据采集时“传感器套件”里启用的传感器全部保存。");
  ui::EndCard();

  ui::BeginCard(ICON_FA_LIST, "记录哪些 CarSim 导出变量");
  bool all = sc.value("exports_all", true);
  if (ImGui::Checkbox("全部导出变量", &all)) sc["exports_all"] = all;
  if (!all && cfg_.contains("carsim")) {
    const json names = cfg_["carsim"].value("export_names", json::array());
    if (ImGui::BeginTable("exps", 4, ImGuiTableFlags_SizingStretchSame)) {
      for (const json& n : names) {
        if (!n.is_string()) continue;
        ImGui::TableNextColumn();
        const std::string k = n.get<std::string>();
        bool on = InList(sc["exports"], k);
        ImGui::PushID(static_cast<int>(&n - &names[0]));
        if (ImGui::Checkbox(k.c_str(), &on)) SetInList(sc["exports"], k, on);
        ImGui::PopID();
      }
      ImGui::EndTable();
    }
  }
  ui::DimWrapped("只影响运行记录和数据采集；控制算法的 exports 始终是全部导出变量。");
  ui::EndCard();

  ui::BeginCard(ICON_FA_CAR_BURST, "碰撞");
  ui::DimWrapped("联合仿真时车的位置由 CarSim 决定，CARLA 里撞上东西车也不会停，会直接穿过去。"
                 "这里用包围盒判断自车是否碰到了车辆、行人或停放车辆。");
  const std::string col = sc.value("collision", std::string("log"));
  const float w = ImGui::GetContentRegionAvail().x;
  if (ChoiceCard("col_stop", ICON_FA_CIRCLE_STOP, "停止运行", "一碰到就结束这次运行，提示撞到了什么、在第几秒。", col == "stop", w))
    sc["collision"] = "stop";
  if (ChoiceCard("col_log", ICON_FA_LIST, "记录并继续", "在输出里记下每次碰撞，运行照常进行。", col == "log", w))
    sc["collision"] = "log";
  if (ChoiceCard("col_off", ICON_FA_BAN, "不检测", "不判断碰撞。", col == "off", w))
    sc["collision"] = "off";
  ui::EndCard();
  ImGui::EndDisabled();

  ui::BeginCard(ICON_FA_CODE, "在控制算法里使用");
  static const char* kCode =
      "def control(self, exports, t, dt, scene):\n"
      "    for o in scene[\"objects\"]:        # 由近到远\n"
      "        o[\"rel_x\"], o[\"rel_y\"]        # 相对位置 m（前、左为正）\n"
      "        o[\"rel_vx\"], o[\"gap\"]         # 相对速度、包围盒间距\n"
      "    lane = scene.get(\"lane\")         # 勾选了车道量时才有\n"
      "    ego = scene[\"ego\"]               # ego[\"X\"] = CarSim 的 Xo\n"
      "    return [油门, 制动, 方向盘角]";
  ImGui::PushStyleColor(ImGuiCol_ChildBg, p.field);
  ImGui::BeginChild("scene_code", ImVec2(0, ImGui::GetTextLineHeight() * 7.6f + fs), ImGuiChildFlags_Borders);
  ImGui::TextUnformatted(kCode);  // (the mono font has no Chinese glyphs)
  ImGui::EndChild();
  ImGui::PopStyleColor();
  ui::DimWrapped("完整示例：controllers/scene_controller.py（沿车道行驶，前方有车或行人就跟车、停车）。"
                 "运行时底部“场景”标签显示算法这一帧收到的障碍物。");
  if (ui::Button(ICON_FA_CUBES, "打开“场景”标签")) {
    log_open_ = true;
    dock_tab_select_ = 3;
  }
  ui::EndCard();
}
