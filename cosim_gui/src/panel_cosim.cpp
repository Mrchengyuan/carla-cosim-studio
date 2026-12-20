// CarSim Co-Sim, Data Collection, and Recorder panels.
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "app.h"
#include "imgui.h"
#include "panel_helpers.h"
#include "ui_kit.h"

using appui::ComboStr;
using appui::Fmt;
using appui::InputStr;
using panel_ui::EditDouble;
using panel_ui::EditPath;
using panel_ui::EditString;
using panel_ui::FindCarsimRepo;
using panel_ui::PathMark;
using panel_ui::PathStatus;

// --------------------------------------------------------------------------
void App::DrawPanelCoSim() {
  if (!cfg_.contains("carsim")) { ImGui::TextDisabled("等待后端返回配置 ..."); return; }
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  json& cs = cfg_["carsim"];
  json& sy = cfg_["sync"];
  static const std::vector<std::string> kRequired = {"Xo", "Yo", "Zo", "Yaw", "Pitch", "Roll", "Steer_L1", "Steer_R1"};
  static const std::vector<std::string> kRecommended = {
      "Vx", "Vy", "AVx", "AVy", "AVz", "Steer_SW", "Steer_L2", "Steer_R2", "AVy_L1", "AVy_R1",
      "AVy_L2", "AVy_R2", "Throttle", "GearStat", "Jnc_L1", "Jnc_R1", "Jnc_L2", "Jnc_R2"};

  if (!(cfg_.contains("drive") && cfg_["drive"].value("dynamics", std::string("cosim")) == "cosim")) {
    ImGui::TextColored(p.warning, ICON_FA_CIRCLE_INFO "  当前在“驾驶模式”页选择的是 CARLA 物理，这里的设置只在 CarSim 联合仿真下生效。");
    ImGui::Dummy(ImVec2(0, 4));
  }

  // The running session keeps the config it started with (the scene tab
  // shows its units from run_info_): nothing to edit here during a run.
  ImGui::BeginDisabled(Running());
  ui::BeginCard(ICON_FA_FOLDER_OPEN, "CarSim 模型");
  bool mock = cs.value("mock", false);
  ui::Row("模拟 CarSim", "不需要 CarSim 许可证，用一个简单车辆模型代替，用来测试整条链路");
  if (ImGui::Checkbox("##mock", &mock)) {
    cs["mock"] = mock;
    if (mock) cs["chrono"] = false;
  }
  ui::RecordTarget("cosim:mock");
  if (mock) {
    ui::Row("初始车速 m/s", "模拟 CarSim 在 t = 0 时的车速（像 .sim 里的初始车速）；0 = 从静止起步");
    EditDouble(cs, "mock_init_speed", 1.0, "%.1f", 0.0, 60.0);
    ui::RecordTarget("cosim:mock_speed");
  }
  // The PyChrono BMW E90 on the backend's machine (chrono_local.py): the backend starts it.
  bool chrono = !mock && cs.value("chrono", false);
  ui::Row("Chrono 宝马（服务器）", "没有 CarSim 时，用后端所在电脑上的 PyChrono 宝马 E90 多体整车模型代替："
                                  "后端自己在 conda 环境 chrono 里启动它。导入量是 [纵向加速度 m/s², 前轮转角 rad]（配 KMPPI 算法）");
  if (ImGui::Checkbox("##chrono", &chrono)) {
    cs["chrono"] = chrono;
    if (chrono) cs["mock"] = mock = false;
  }
  ui::RecordTarget("cosim:chrono");
  if (chrono) {
    ui::Row("初始车速 m/s", "Chrono 宝马起步时的车速（先直线稳定 1 s，再从出生点开始）");
    EditDouble(cs, "chrono_init_speed", 1.0, "%.1f", 0.0, 60.0);
    ui::RecordTarget("cosim:chrono_speed");
  }
  const bool other_model = mock || chrono;  // no CarSim: no .sim, no python_carsim_env
  // Remote: real CarSim runs in the CarSim service on this computer, connected to
  // the server's backend; the two paths below are this computer's (checked here).
  const bool service = Remote() && !other_model;
  if (service) {
    const json& svc = carsim_service_;
    const bool up = svc.is_object() && svc.value("connected", false);
    ImGui::PushStyleColor(ImGuiCol_Text, up ? p.success : p.danger);
    if (up)
      ImGui::TextWrapped(ICON_FA_CIRCLE_CHECK "  Windows 上的 CarSim 服务：已连接（%s）", svc.value("host", std::string()).c_str());
    else
      ImGui::TextWrapped(ICON_FA_CIRCLE_XMARK "  Windows 上的 CarSim 服务：未连接 — 请看启动器里“CarSim 服务”一步的状态");
    ImGui::PopStyleColor();
    ui::RecordTarget("cosim:service");
  }
  auto here = [&] {
    if (!service) return;
    ImGui::SetCursorPosX(ui::LabelWidth());
    ImGui::TextColored(p.text_dim, "（这台 Windows 电脑上的路径）");
  };
  ImGui::BeginDisabled(other_model);
  std::string pick_err;
  ui::Row(".sim 文件");
  EditPath(cs, "sim_path", false, "选择 CarSim 的 .sim 文件", "pick:sim", pick_err);
  here();
  const std::string sim_res = UserPath(cs.value("sim_path", std::string()));
  if (!other_model) PathStatus(sim_res);
  ui::Row("python_carsim_env 目录", "一般不用填：.sim 在 python_carsim_env 文件夹（或它的子文件夹）里时会自动找到");
  EditPath(cs, "repo_path", true, "选择 python_carsim_env 文件夹", "pick:repo", pick_err);
  here();
  if (!other_model) {
    const std::string repo_res = UserPath(cs.value("repo_path", std::string()));
    const std::string found = FindCarsimRepo(repo_res, sim_res);
    if (!found.empty() && found != repo_res) {  // not the given folder: found from the .sim
      PathMark(true, found);
      ImGui::SetCursorPosX(ui::LabelWidth());
      ImGui::TextColored(p.text_dim, "（自动找到：.sim 所在的文件夹或它的上层）");
      ui::RecordTarget("cosim:repo_auto");
    } else {
      PathStatus(repo_res, "carsim_env.py");
    }
  }
  if (!pick_err.empty()) Log(pick_err, "warn");
  ImGui::EndDisabled();
  // 检查 .sim: CarSim started once (as a run would), its settings against this page's.
  ImGui::Dummy(ImVec2(0, fs * 0.2f));
  ImGui::BeginDisabled(Running() || !be_.Connected() || simcheck_pending_);
  if (ui::Button(ICON_FA_LIST_CHECK, simcheck_pending_ ? "检查中…" : "检查 .sim")) {
    simcheck_pending_ = true;
    simcheck_ = json();
    be_.Request("check_sim", {{"config", cfg_}}, [this](bool ok, const json& r, const std::string& err) {
      simcheck_pending_ = false;
      simcheck_ = ok ? r : json{{"items", json::array({{{"level", "error"}, {"text", err}}})}, {"ok", false}};
      if (ok) Log(r.value("ok", false) ? "检查 .sim：没有发现问题" : "检查 .sim：有问题，见“CarSim 动力学”页", r.value("ok", false) ? "info" : "warn");
    });
  }
  ui::RecordTarget("cosim:simcheck");
  ImGui::EndDisabled();
  ImGui::SameLine();
  ui::DimWrapped("运行前把 CarSim（或模拟 CarSim、Chrono 宝马）试启动一次，核对导出 / 导入变量个数、t_step、结束时间、"
                 "初始车速和 t = 0 的导出变量。不需要 CARLA。");
  if (simcheck_.is_object()) {
    for (const json& it : simcheck_.value("items", json::array())) {
      const std::string lv = it.value("level", std::string());
      const ImVec4 col = lv == "error" ? p.danger : lv == "warn" ? p.warning : p.success;
      const char* icon = lv == "error" ? ICON_FA_CIRCLE_XMARK : lv == "warn" ? ICON_FA_TRIANGLE_EXCLAMATION : ICON_FA_CIRCLE_CHECK;
      ImGui::PushTextWrapPos(0.0f);
      ImGui::TextColored(col, "%s  %s", icon, it.value("text", std::string()).c_str());
      ImGui::PopTextWrapPos();
    }
    ui::RecordTarget("cosim:simcheck_result");
  }
  ui::EndCard();

  ui::BeginCard(ICON_FA_LIST, "导出变量（顺序必须与 .sim 一致）");
  json& names = cs["export_names"];
  std::vector<std::string> missing;
  for (const auto& r : kRequired) {
    bool found = false;
    for (const auto& nm : names) found |= nm.get<std::string>() == r;
    if (!found) missing.push_back(r);
  }
  if (missing.empty()) {
    ui::Pill(Fmt(ICON_FA_CIRCLE_CHECK " 必需变量齐全 · 共 %d 个", static_cast<int>(names.size())).c_str(), p.success);
  } else {
    std::string m;
    for (const auto& x : missing) m += x + " ";
    ui::Pill((ICON_FA_TRIANGLE_EXCLAMATION " 缺少：" + m).c_str(), p.danger);
  }
  // Editor beside the list when there is room, below it in a narrow panel.
  const bool narrow = ImGui::GetContentRegionAvail().x < fs * 38;
  ImGui::BeginChild("exports", ImVec2(narrow ? 0.0f : fs * 19, fs * 15), ImGuiChildFlags_Borders);
  int mv_from = -1, mv_to = -1, erase = -1;
  for (int i = 0; i < static_cast<int>(names.size()); ++i) {
    const std::string nm = names[static_cast<size_t>(i)];
    const bool req = std::find(kRequired.begin(), kRequired.end(), nm) != kRequired.end();
    ImGui::AlignTextToFramePadding();
    ImGui::TextColored(p.text_dim, "%2d", i);
    ImGui::SameLine();
    if (req) ImGui::TextColored(p.accent, "%s", nm.c_str()); else ImGui::TextUnformatted(nm.c_str());
    ImGui::SameLine(fs * 11.5f);
    if (ui::IconButton(ICON_FA_ARROW_UP, "上移", Fmt("u%d", i).c_str()) && i > 0) { mv_from = i; mv_to = i - 1; }
    ImGui::SameLine(0, 0);
    if (ui::IconButton(ICON_FA_ARROW_DOWN, "下移", Fmt("d%d", i).c_str()) && i + 1 < static_cast<int>(names.size())) { mv_from = i; mv_to = i + 1; }
    ImGui::SameLine(0, 0);
    if (ui::IconButton(ICON_FA_XMARK, "删除", Fmt("x%d", i).c_str())) erase = i;
  }
  if (mv_from >= 0) std::swap(names[static_cast<size_t>(mv_from)], names[static_cast<size_t>(mv_to)]);
  if (erase >= 0) names.erase(names.begin() + erase);
  ImGui::EndChild();
  if (!narrow) ImGui::SameLine();
  ImGui::BeginGroup();
  ImGui::SetNextItemWidth(fs * 9);
  InputStr("##newexp", new_export_);
  ImGui::SameLine();
  if (ui::Button(ICON_FA_PLUS, "添加") && !new_export_.empty()) { names.push_back(new_export_); new_export_.clear(); }
  ImGui::TextColored(p.text_dim, "从 CarSim 复制导出列表粘贴到这里：");
  appui::InputStrMultiline("##paste", paste_exports_, fs * 16, fs * 4);
  if (ui::Button(ICON_FA_PASTE, "用粘贴内容替换")) {
    json out = json::array();
    std::string cur;
    for (char c : paste_exports_ + " ") {
      if (c == ' ' || c == '\n' || c == '\r' || c == ',' || c == '\t' || c == ';') {
        if (!cur.empty()) out.push_back(cur);
        cur.clear();
      } else {
        cur += c;
      }
    }
    if (!out.empty()) names = out;
  }
  if (ui::Button(ICON_FA_WAND_MAGIC_SPARKLES, "补全推荐变量")) {
    for (const auto& r : kRecommended) {
      bool found = false;
      for (const auto& nm : names) found |= nm.get<std::string>() == r;
      if (!found) names.push_back(r);
    }
  }
  ImGui::SameLine();
  ui::HelpMarker("追加的变量也要在 CarSim 的 Export 列表里按同样顺序加上。蓝色 = 必需变量");
  ImGui::EndGroup();
  ui::EndCard();

  ui::BeginCard(ICON_FA_RULER, "单位与坐标");
  json& u = cs["units"];
  struct U { const char* key; const char* name; std::vector<std::string> opts; };
  const U kU[] = {{"angle", "角度", {"deg", "rad"}}, {"speed", "速度", {"km/h", "m/s"}}, {"rate", "角速度", {"deg/s", "rad/s"}},
                  {"wheel_spin", "车轮转速", {"rpm", "rad/s"}}, {"jounce", "悬架行程", {"mm", "m"}}};
  for (const auto& x : kU) {
    std::string v = u.value(x.key, x.opts[0]);
    ui::Row(x.name, nullptr, fs * 8);
    if (ComboStr(Fmt("##u%s", x.key).c_str(), v, x.opts)) u[x.key] = v;
  }
  std::string zm = sy.value("z_mode", std::string("carsim"));
  const std::vector<std::string> zmodes = {"carsim", "ground"}, znames = {"使用 CarSim 高度", "贴合 CARLA 路面"};
  ui::Row("高度模式", "CarSim 路面与 CARLA 地图高度不一致时选“贴合 CARLA 路面”", fs * 12);
  if (ComboStr("##zmode", zm, zmodes, &znames)) sy["z_mode"] = zm;
  // A reference point is "front_axle" or [x, y, z]; anything else counts as front axle.
  const json& rp = sy["reference_point"];
  const bool rp_ok = rp.is_array() && rp.size() >= 3 && rp[0].is_number() && rp[1].is_number() && rp[2].is_number();
  bool front_axle = !rp_ok;
  ui::Row("参考点在前轴中心", "CarSim 的 Xo/Yo/Zo 默认是前轴中心地面处；不是的话取消勾选并填写位置。"
                              "传感器安装位置和场景信息都相对这个点，改了参考点，传感器在车上的实际位置也会跟着移动");
  if (ImGui::Checkbox("##refpt", &front_axle)) {
    const json* spec = SelectedVehicleSpec();
    sy["reference_point"] = front_axle ? json("front_axle")
                                       : json::array({spec ? spec->value("front_axle_x_m", 1.4) : 1.4, 0.0,
                                                      spec ? spec->value("front_axle_z_m", 0.0) : 0.0});
  }
  if (!front_axle) {
    // Stored in the CARLA vehicle frame (y right); shown with y left like everything else.
    float pt[3] = {rp_ok ? static_cast<float>(appui::NumAt(rp, 0)) : 1.4f, rp_ok ? -static_cast<float>(appui::NumAt(rp, 1)) : 0.0f,
                   rp_ok ? static_cast<float>(appui::NumAt(rp, 2)) : 0.0f};
    ui::Row("参考点 x/y/z m", "相对车身中心的地面：x 向前、y 向左、z 向上", fs * 14);
    if (ImGui::InputFloat3("##refxyz", pt, "%.3f")) sy["reference_point"] = {pt[0], -pt[1], pt[2]};
  }
  const json& ea = sy["use_external_api"];
  std::string ext = ea.is_boolean() ? (ea.get<bool>() ? "on" : "off") : std::string("auto");
  const std::vector<std::string> exts = {"auto", "on", "off"}, extn = {"自动", "强制改版接口", "强制原版兼容"};
  ui::Row("CARLA 接口", nullptr, fs * 12);
  if (ComboStr("##ext", ext, exts, &extn)) sy["use_external_api"] = ext == "auto" ? json("auto") : json(ext == "on");
  ui::Row("方向盘满量程 °", "方向盘转这么多度对应 CARLA 的 steer = ±1", fs * 8);
  EditDouble(sy, "steering_wheel_max_deg", 10, "%.0f", 1, 3600);
  ui::EndCard();
  ImGui::EndDisabled();

  ui::BeginCard(ICON_FA_FLOPPY_DISK, "配置文件");
  static std::string path, shown_cfg;
  if (path.empty() || shown_cfg != cfg_path_) {  // follow Ctrl+S / loads
    path = cfg_path_.empty() ? std::string("cosim_config.json") : cfg_path_;
    shown_cfg = cfg_path_;
  }
  ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - fs * 16);
  InputStr("##cfgpath", path);
  ImGui::SameLine();
  ImGui::BeginDisabled(Running());
  if (ui::Button(ICON_FA_FOLDER_OPEN, "载入")) LoadConfig(path);
  ImGui::EndDisabled();
  ImGui::SameLine();
  if (ui::Button(ICON_FA_FLOPPY_DISK, "保存")) SaveConfig(path);
  ImGui::SameLine();
  ImGui::BeginDisabled(Running());
  if (ui::Button(ICON_FA_ROTATE_LEFT, "默认")) reset_ask_ = true;  // resets every page: asks first
  ui::RecordTarget("cfg:default");
  ImGui::EndDisabled();
  const json recent = prefs_.value("recent_configs", json::array());
  if (!recent.empty()) {
    namespace fs = std::filesystem;
    ui::SectionCaption("最近打开");
    ImGui::BeginDisabled(Running());
    for (size_t i = 0; i < recent.size() && i < 5; ++i) {
      const std::string r = recent[i].is_string() ? recent[i].get<std::string>() : std::string();
      const bool cur = r == cfg_path_;
      if (ImGui::Selectable(Fmt("%s  %s##recent%d", cur ? ICON_FA_CIRCLE_CHECK : ICON_FA_FILE,
                                fs::u8path(r).filename().u8string().c_str(), static_cast<int>(i)).c_str(), false)) {
        if (fs::exists(fs::u8path(UserPath(r)))) {
          path = r;
          LoadConfig(r);
        } else {
          Log("配置文件不在了，已从“最近打开”里去掉：" + r, "warn");
          json keep = json::array();
          for (const json& x : recent) if (x != recent[i]) keep.push_back(x);
          prefs_["recent_configs"] = keep;
          SavePrefs();
        }
      }
      ui::RecordTarget(Fmt("cfg:recent:%d", static_cast<int>(i)));
      if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", UserPath(r).c_str());
    }
    ImGui::EndDisabled();
  }
  ui::DimWrapped("新建工程：菜单“文件 → 从模板新建”。同一个 JSON 也能给命令行和强化学习训练用：python run_cosim.py --config <文件>");
  ui::EndCard();
}

// --------------------------------------------------------------------------
void App::DrawPanelCollect() {
  if (!cfg_.contains("collect")) { ImGui::TextDisabled("等待后端返回配置 ..."); return; }
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  json& c = cfg_["collect"];

  ui::BeginCard(ICON_FA_DATABASE, "数据采集");
  bool en = c.value("enabled", false);
  ui::Row("运行时采集数据", "打开后，点顶部“运行”会同时按“传感器套件”页的配置同步采集");
  ImGui::BeginDisabled(Running());
  if (ImGui::Checkbox("##en", &en)) {
    c["enabled"] = en;
    // Sampling every 0.02 s would mean 5x the data of a typical 10 Hz dataset.
    // The simulation step (= control period) stays as it is.
    const double dt = std::max(1e-3, cfg_["sync"].value("frame_dt", 0.02));
    const double period = c.value("sample_period", 0.0) > 0 ? c.value("sample_period", 0.0) : c.value("capture_every", 1) * dt;
    if (en && period < 0.05 - 1e-9) {
      c["capture_every"] = std::max(1, static_cast<int>(std::lround(0.1 / dt)));
      c["sample_period"] = c.value("capture_every", 1) * dt;
      Log(Fmt("采集已开启：采样周期设为 %.2f s（常见数据集约 10 Hz），仿真步长不变，可在下面修改",
              c.value("sample_period", 0.0)), "warn");
    }
    RefreshDisk();
  }
  ImGui::EndDisabled();
  ImGui::SameLine();
  ui::Pill(en ? "开启" : "关闭", en ? p.success : p.text_dim);
  ImGui::BeginDisabled(Running());  // the running collection keeps the settings it started with
  ui::Row("输出目录");
  if (EditString(c, "out_dir")) RefreshDisk();
  ui::Row("场景名称", "空 = 按时间自动命名，例如 session_20260925_143000");
  EditString(c, "session");
  ImGui::EndDisabled();
  ui::EndCard();

  ImGui::BeginDisabled(Running());
  ui::BeginCard(ICON_FA_SLIDERS, "采集内容与格式");
  // Stored in seconds: changing the simulation step keeps the sampling period.
  // 0 = every capture_every frames (every frame by default), whatever the step.
  const double dt = std::max(1e-3, cfg_["sync"].value("frame_dt", 0.02));
  const double sp = c.value("sample_period", 0.0);
  int every = sp > 0 ? std::max(1, static_cast<int>(std::lround(sp / dt))) : std::max(1, c.value("capture_every", 1));
  float period = static_cast<float>(every * dt);
  ui::Row("采样周期 s", "所有数据（传感器、CarSim 变量、障碍物、车道）在同一帧同时采样。取仿真步长的整数倍，"
                       "不能比仿真步长短；运行记录也用这个周期。控制算法仍然每帧调用", fs * 8);
  if (ImGui::InputFloat("##period", &period, static_cast<float>(dt), static_cast<float>(dt * 5), "%.3f")) {
    every = std::max(1, static_cast<int>(std::lround(period / dt)));
    c["sample_period"] = every * dt;
    c["capture_every"] = every;
  }
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
  ImGui::TextColored(p.text_dim, "= 每 %d 帧一次，%.1f Hz（仿真步长 %.3f s，在“驾驶模式”页设置）", every, 1.0 / (every * dt), dt);
  if (sp > 0 && std::fabs(every * dt - sp) > 1e-6) {
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
    if (sp < dt)
      ImGui::TextColored(p.warning, ICON_FA_TRIANGLE_EXCLAMATION "  设定 %.3f s 比仿真步长短，实际每帧采样（%.3f s）", sp, dt);
    else
      ImGui::TextColored(p.warning, ICON_FA_TRIANGLE_EXCLAMATION "  设定 %.3f s 不是仿真步长的整数倍，实际按 %.3f s 采样", sp, every * dt);
  }
  if (1.0 / (every * dt) > 20.5) {
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
    ImGui::TextColored(p.warning, ICON_FA_TRIANGLE_EXCLAMATION "  %.0f Hz 数据量很大；KITTI / nuScenes 等数据集一般用 10 Hz", 1.0 / (every * dt));
  }
  std::string imf = c.value("image_format", std::string("jpg"));
  const std::vector<std::string> imfs = {"jpg", "png"}, imfn = {"JPG（小，约 1/4 大小）", "PNG（无损）"};
  ui::Row("RGB 图像格式", "语义、实例图始终是无损 PNG；深度是以米为单位的 .npy", fs * 14);
  if (ComboStr("##imf", imf, imfs, &imfn)) c["image_format"] = imf;
  if (imf == "jpg") {
    int q = c.value("jpg_quality", 90);
    ui::Row("JPG 质量", nullptr, fs * 10);
    if (ImGui::SliderInt("##q", &q, 50, 100)) c["jpg_quality"] = q;
  }
  std::string pcf = c.value("pointcloud_format", std::string("bin"));
  const std::vector<std::string> pcfs = {"bin", "npy"}, pcfn = {".bin（KITTI 格式 float32 x,y,z,强度）", ".npy（NumPy）"};
  ui::Row("点云格式", nullptr, fs * 16);
  if (ComboStr("##pcf", pcf, pcfs, &pcfn)) c["pointcloud_format"] = pcf;
  bool labels = c.value("labels", true);
  ui::Row("真值标注", "每帧保存周围车辆和行人的 3D 框（CARLA 坐标，导出 KITTI / nuScenes 用）、类别、ID、速度");
  if (ImGui::Checkbox("##labels", &labels)) c["labels"] = labels;
  if (labels) {
    ImGui::SameLine();
    float r = c.value("label_radius", 80.0f);
    ImGui::SetNextItemWidth(fs * 8);
    if (ImGui::SliderFloat("范围 m", &r, 20, 200, "%.0f")) c["label_radius"] = r;
  }
  ui::EndCard();

  ui::BeginCard(ICON_FA_TRIANGLE_EXCLAMATION, "停止条件（至少设置一项，防止写满磁盘）");
  int mf = c.value("max_frames", 100);
  ui::Row("最多帧数", "0 = 不限", fs * 8);
  if (ImGui::InputInt("##mf", &mf, 10, 100)) c["max_frames"] = std::max(0, mf);
  float ms = c.value("max_seconds", 0.0f);
  ui::Row("最长时间 s", "0 = 不限（真实时间）", fs * 8);
  if (ImGui::InputFloat("##ms", &ms, 10, 60, "%.0f")) c["max_seconds"] = std::max(0.0f, ms);
  float mg = c.value("max_gb", 2.0f);
  ui::Row("最大容量 GB", "0 = 不限。磁盘剩余少于 10 GB 时也会自动停止", fs * 8);
  if (ImGui::InputFloat("##mg", &mg, 0.5f, 5.0f, "%.1f")) c["max_gb"] = std::max(0.0f, mg);
  if (mf == 0 && ms <= 0 && mg <= 0) ImGui::TextColored(p.danger, ICON_FA_TRIANGLE_EXCLAMATION "  没有任何停止条件，后端会拒绝开始采集");
  ui::EndCard();
  ImGui::EndDisabled();

  DrawRigEstimate(false);

  ui::BeginCard(ICON_FA_FOLDER_OPEN, "输出结构");
  const std::string root = c.value("out_dir", std::string("datasets")) + "/" +
                           (c.value("session", std::string()).empty() ? std::string("session_日期_时间") : c.value("session", std::string()));
  ImGui::TextColored(p.accent, ICON_FA_FOLDER_OPEN " %s/", root.c_str());
  const json& sensors = RigSensors();
  auto line = [&](const char* icon, const std::string& name, const char* note) {
    ImGui::TextColored(p.text_dim, "    %s", icon);
    ImGui::SameLine();
    ImGui::TextUnformatted(name.c_str());
    ImGui::SameLine(fs * 16);
    ui::DimWrapped("%s", note);  // long notes wrap under themselves instead of running off the panel
  };
  line(ICON_FA_FILE_CODE, "meta.json", "地图、天气、套件、采集设置");
  line(ICON_FA_FILE_CODE, "calib.json", "每个传感器的外参（传感器→车辆 4×4）与相机内参 K");
  for (const json& s : sensors) {
    if (!s.value("enabled", true)) continue;
    const std::string t = s.value("type", std::string());
    const char* note = t == "rgb" ? (imf == "jpg" ? "000123.jpg" : "000123.png")
                     : t == "lidar" ? (pcf == "bin" ? "000123.bin" : "000123.npy")
                     : t == "radar" ? "000123.csv" : (t == "imu" || t == "gnss") ? "写入 frames/*.json（CarSim 坐标）和 ego/*.json"
                     : t == "depth" ? "000123.npy  米" : "000123.png";
    line(t == "lidar" ? ICON_FA_CIRCLE_NODES : t == "radar" ? ICON_FA_WIFI : ICON_FA_CAMERA, s.value("name", std::string()) + "/", note);
  }
  line(ICON_FA_FILE_CODE, "frames/", "000123.json  同一帧的 CarSim 导出变量、自车、障碍物、车道（“场景信息”页勾选的量）、"
                            "控制输出 action、IMU / GNSS（CarSim 坐标和单位）");
  line(ICON_FA_TABLE, "frames.csv", "每个采样帧一行：自车状态 + CarSim 导出变量 + u1 … un");
  line(ICON_FA_TABLE, "objects.csv", "每个采样帧的每个障碍物一行");
  line(ICON_FA_TABLE, "lane.csv", "每个采样帧一行：车道信息（勾选了车道量时）");
  if (labels) line(ICON_FA_TAGS, "labels/", "000123.json  3D 框（CARLA 坐标，导出 KITTI / nuScenes 用）");
  line(ICON_FA_CAR, "ego/", "000123.json  CARLA 坐标下的位姿、速度、IMU / GNSS（导出用）");
  ui::EndCard();
}

// --------------------------------------------------------------------------
void App::DrawPanelRecorder() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  ui::BeginCard(ICON_FA_CIRCLE_DOT, "录制");
  ui::DimWrapped("CARLA 录制器记录整个场景（所有车辆、行人、信号灯），可以之后换一套传感器重新回放采集。");
  ui::Row("文件", "保存在 CARLA 服务器所在机器上");
  InputStr("##rec", rec_file_);
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
  ImGui::BeginDisabled(recording_);
  if (ui::Button(ICON_FA_CIRCLE_DOT, "开始录制", ui::Kind::Danger))
    Call("start_recorder", {{"filename", rec_file_}}, [this](const json&) { recording_ = true; });
  ImGui::EndDisabled();
  ImGui::SameLine();
  ImGui::BeginDisabled(!recording_);
  if (ui::Button(ICON_FA_STOP, "停止录制")) Call("stop_recorder", json::object(), [this](const json&) { recording_ = false; });
  ImGui::EndDisabled();
  if (recording_) { ImGui::SameLine(); ui::Pill(ICON_FA_CIRCLE " 录制中", p.danger); }
  ui::EndCard();

  ui::BeginCard(ICON_FA_FILM, "回放");
  ui::Row("起始时间 s", nullptr, fs * 8);
  ImGui::InputFloat("##rs", &replay_start_, 0, 0, "%.1f");
  ui::Row("时长 s", "0 = 全部", fs * 8);
  ImGui::InputFloat("##rd", &replay_duration_, 0, 0, "%.1f");
  ui::Row("相机跟随 ID", "0 = 不跟随", fs * 8);
  ImGui::InputInt("##rf", &replay_follow_, 0);
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
  ImGui::BeginDisabled(Running());  // a replay would end the run and remove its car and traffic
  if (ui::Button(ICON_FA_PLAY, "回放", ui::Kind::Primary))
    Call("replay", {{"filename", rec_file_}, {"start", replay_start_}, {"duration", replay_duration_}, {"follow_id", replay_follow_}},
         [this](const json& r) {
           Log("回放：" + r.get<std::string>().substr(0, 200));
           RefreshWorld();  // the viewport follows the recorded ego
         });
  ImGui::EndDisabled();
  ImGui::SameLine();
  if (ui::Button(ICON_FA_CIRCLE_INFO, "文件信息"))
    Call("recorder_info", {{"filename", rec_file_}}, [this](const json& r) { rec_info_ = r.get<std::string>(); });
  if (!rec_info_.empty()) {
    ImGui::BeginChild("recinfo", ImVec2(0, fs * 14), ImGuiChildFlags_Borders);
    ImGui::TextUnformatted(rec_info_.c_str());
    ImGui::EndChild();
  }
  ui::EndCard();
}
