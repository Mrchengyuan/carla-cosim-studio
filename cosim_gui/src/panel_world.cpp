// World, Traffic, Actors, and Vehicle panels.
#include <algorithm>
#include <cmath>
#include <string>

#include "app.h"
#include "imgui.h"
#include "implot.h"
#include "ui_kit.h"

using appui::ComboStr;
using appui::Fmt;
using appui::InputStr;

// --------------------------------------------------------------------------
// 固定世界: the config's world block (map, weather, traffic with its seed), rebuilt by the backend
// before every run when on (backend _fix_world): the same surroundings whenever the config runs.
void App::DrawWorldFixed() {
  const ui::Palette& p = ui::Colors();
  if (!cfg_.contains("world") || !cfg_["world"].is_object()) return;  // (a backend that does not have it)
  json& wd = cfg_["world"];
  ui::BeginCard(ICON_FA_LOCK, "固定世界（每次运行都一样）");
  bool on = wd.value("fixed", false);
  ImGui::BeginDisabled(Running());
  if (ImGui::Checkbox("每次运行前按配置重建世界", &on)) wd["fixed"] = on;
  ui::RecordTarget("world:fixed");
  const json tr = wd.value("traffic", json::object());
  const std::string map = wd.value("map", std::string());
  ImGui::TextColored(p.text_dim, "配置里：地图 %s，天气 %s，交通流 %d 辆车、%d 个行人，种子 %d", map.empty() ? "（不换）" : map.c_str(),
                     wd.value("weather", json::object()).empty() ? "（不改）" : "已记下", tr.value("vehicles", 0), tr.value("walkers", 0),
                     tr.value("seed", 0));
  ImGui::BeginDisabled(!carla_connected_);
  if (ui::Button(ICON_FA_CAMERA, "记下当前世界")) {
    wd["map"] = world_.value("map", std::string());
    wd["weather"] = world_.value("weather", json::object());
    wd["traffic"] = {{"vehicles", traffic_count_.value("vehicles", 0)}, {"walkers", traffic_count_.value("walkers", 0)},
                     {"seed", traffic_seed_}};
    wd["fixed"] = true;
    Log("已把当前的地图、天气和交通流（数量、种子）记进配置：每次运行前按它重建");
  }
  ui::RecordTarget("world:capture");
  ImGui::EndDisabled();
  ImGui::EndDisabled();
  ui::DimWrapped("打开后，每次点“运行”都先：地图不对就加载配置里的地图，设好配置里的天气，清掉交通流再按同一个种子重新生成同样数量的车和行人。"
                 "这样同一个配置文件无论什么时候运行，周围的环境都一样（CARLA 同步模式下，交通按种子走同样的路线）。“记下当前世界”把现在的地图、"
                 "天气和“交通流”页生成的交通（数量和种子）一次写进配置；记得保存配置。");
  ui::EndCard();
}

void App::DrawPanelWorld() {
  const float fs = ImGui::GetFontSize();
  DrawWorldFixed();
  ui::BeginCard(ICON_FA_MAP, "地图");
  ui::Row("地图", "切换地图会清除主车、交通和传感器；带 _Opt 的是分层地图");
  ComboStr("##map", map_choice_, maps_);
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
  ImGui::BeginDisabled(!busy_.empty() || map_choice_.empty() || Running());
  if (ui::Button(ICON_FA_FOLDER_OPEN, "加载地图", ui::Kind::Primary)) LoadMap(map_choice_);
  ImGui::SameLine();
  if (ui::Button(ICON_FA_ROTATE, "重载当前地图")) {
    busy_ = "正在重载地图 ...";
    be_.Request("reload_world", json::object(), [this](bool ok, const json& r, const std::string& err) {
      busy_.clear();
      if (ok) {
        SetWorld(r);
      } else {
        Log(err, "error");
        if (!carla_connected_) return;  // (the ego and the traffic are gone all the same)
      }
      RefreshAfterMapChange();
    });
  }
  ImGui::EndDisabled();
  ui::EndCard();

  ui::BeginCard(ICON_FA_CLOUD_SUN, "天气与光照");
  struct Q { const char* preset; const char* name; };
  static const Q kQuick[] = {{"ClearNoon", "晴天正午"}, {"CloudyNoon", "多云"}, {"WetNoon", "湿滑路面"},
                             {"HardRainNoon", "大雨"}, {"ClearSunset", "日落"}, {"ClearNight", "夜晚"},
                             {"SoftRainNight", "雨夜"}, {"MidRainSunset", "黄昏中雨"}};
  ui::Row("快速预设");
  ImGui::BeginGroup();
  const float qw = std::min(fs * 5.5f, (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x * 3) / 4);
  for (int i = 0; i < 8; ++i) {
    if (i % 4) ImGui::SameLine();
    if (ImGui::Button(kQuick[i].name, ImVec2(qw, 0))) ApplyWeatherPreset(kQuick[i].preset);
  }
  ImGui::EndGroup();
  ui::Row("全部预设");
  ImGui::SetNextItemWidth(std::min(fs * 26, ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize("应用").x -
                                                ImGui::GetStyle().FramePadding.x * 2 - ImGui::GetStyle().ItemSpacing.x));
  ComboStr("##weather", weather_choice_, weathers_);
  ImGui::SameLine();
  if (ImGui::Button("应用")) ApplyWeatherPreset(weather_choice_);
  if (weather_edit_.empty()) weather_edit_ = world_.value("weather", json::object());
  struct W { const char* key; const char* name; float lo, hi; };
  static const W kW[] = {{"sun_altitude_angle", "太阳高度角 °", -90, 90}, {"sun_azimuth_angle", "太阳方位角 °", 0, 360},
                         {"cloudiness", "云量 %", 0, 100}, {"precipitation", "降雨 %", 0, 100},
                         {"precipitation_deposits", "积水 %", 0, 100}, {"wetness", "路面湿度 %", 0, 100},
                         {"wind_intensity", "风力 %", 0, 100}, {"fog_density", "雾浓度 %", 0, 100},
                         {"fog_distance", "雾起始距离 m", 0, 200}};
  for (const auto& w : kW) {
    float v = weather_edit_.value(w.key, 0.0f);
    ui::Row(w.name);
    if (ImGui::SliderFloat(Fmt("##%s", w.key).c_str(), &v, w.lo, w.hi, "%.1f")) {
      weather_edit_[w.key] = v;
      weather_dirty_ = true;
    }
  }
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
  if (ui::Button(ICON_FA_WAND_MAGIC_SPARKLES, "应用天气参数", ui::Kind::Primary)) ApplyWeatherParams();
  ui::EndCard();

  ui::BeginCard(ICON_FA_SLIDERS, "仿真设置");
  // Changes wait in world_edit_ until 应用: the server's state, read again on
  // every spawn or run end, must not undo them.
  const json& cur = world_edit_.is_object() ? world_edit_ : world_;
  json ws = {{"synchronous", cur.value("synchronous", false)}, {"frame_dt", cur.value("frame_dt", 0.0)},
             {"no_rendering", cur.value("no_rendering", false)}, {"idle_tick", cur.value("idle_tick", false)}};
  bool changed = false;
  bool sync = ws["synchronous"].get<bool>();
  ui::Row("同步模式", "同步模式下服务器每次 tick 才前进一帧；运行仿真时会自动切换为同步，结束后恢复");
  if (ImGui::Checkbox("##sync", &sync)) { ws["synchronous"] = sync; changed = true; }
  double dt = ws["frame_dt"].get<double>();
  ui::Row("空闲时固定步长 s", "不运行仿真时服务器每帧的仿真时间，0 表示可变步长。运行仿真用“驾驶模式 → 仿真步长”，结束后恢复这里的设置", fs * 8);
  if (ImGui::InputDouble("##dt", &dt, 0.005, 0.01, "%.3f")) { ws["frame_dt"] = std::max(0.0, dt); changed = true; }
  bool norender = ws["no_rendering"].get<bool>();
  ui::Row("关闭渲染", "只算物理、不渲染画面，适合只要车辆动力学或加速训练；相机传感器此时没有图像");
  if (ImGui::Checkbox("##norender", &norender)) { ws["no_rendering"] = norender; changed = true; }
  bool idle = ws["idle_tick"].get<bool>();
  ui::Row("空闲时持续推进", "同步模式且没有仿真在运行时，由后端按固定步长持续 tick，否则服务器画面会停住");
  if (ImGui::Checkbox("##idle", &idle)) { ws["idle_tick"] = idle; changed = true; }
  if (changed) world_edit_ = ws;
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
  if (ui::Button(ICON_FA_CIRCLE_CHECK, "应用", ui::Kind::Primary)) ApplyWorldSettings();
  ImGui::SameLine();
  if (ui::Button(ICON_FA_ROTATE, "刷新")) {
    world_edit_ = json();  // (drops the changes not applied, weather too)
    weather_dirty_ = false;
    RefreshWorld();
  }
  ui::EndCard();
}

// --------------------------------------------------------------------------
void App::DrawPanelTraffic() {
  const ui::Palette& p = ui::Colors();
  ui::BeginCard(ICON_FA_TRAFFIC_LIGHT, "背景交通流");
  ui::DimWrapped("由 CARLA 交通管理器控制：遵守信号灯、会让行，行人在人行道上随机走动。");
  ui::Row("车辆数");
  ImGui::SliderInt("##tv", &traffic_vehicles_, 0, 150);
  ui::Row("行人数");
  ImGui::SliderInt("##tw", &traffic_walkers_, 0, 150);
  ui::Row("随机种子", "同一种子 + 同一地图 + 同一主车位置 = 同样的车辆和行人布置。交通生成后就开始走动，"
                      "点“运行”时交通走到了哪里还取决于生成后世界推进了多久", ImGui::GetFontSize() * 8);
  ImGui::InputInt("##seed", &traffic_seed_);
  ui::Row("只生成小汽车", "不生成摩托车、自行车和卡车");
  ImGui::Checkbox("##safe", &traffic_safe_);
  ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
  ImGui::BeginDisabled(!busy_.empty());
  if (ui::Button(ICON_FA_PLUS, "生成交通", ui::Kind::Primary)) SpawnTraffic();
  ImGui::SameLine();
  if (ui::Button(ICON_FA_TRASH, "清除交通")) ClearTraffic();
  ImGui::EndDisabled();
  if (!traffic_count_.empty()) {
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::LabelWidth());
    ui::Pill(Fmt(ICON_FA_CAR " %d 辆车   " ICON_FA_PERSON_WALKING " %d 个行人", traffic_count_.value("vehicles", 0),
                 traffic_count_.value("walkers", 0)).c_str(), p.accent);
  }
  ui::EndCard();
}

// --------------------------------------------------------------------------
void App::DrawPanelActors() {
  const ui::Palette& p = ui::Colors();
  ui::BeginCard(ICON_FA_LAYER_GROUP, "场景对象");
  ImGui::SetNextItemWidth(ImGui::GetFontSize() * 12);
  InputStr("##filter", actor_filter_);
  ImGui::SameLine();
  if (ui::Button(ICON_FA_ROTATE, "刷新")) RefreshActors();
  ImGui::SameLine();
  for (const char* f : {"*", "vehicle.*", "walker.*", "sensor.*"}) {
    if (ImGui::SmallButton(f)) { actor_filter_ = f; RefreshActors(); }
    ImGui::SameLine();
  }
  ImGui::NewLine();
  ImGui::TextColored(p.text_dim, "共 %d 个对象", static_cast<int>(actors_.size()));
  if (ImGui::BeginTable("actors", 6, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollY |
                                         ImGuiTableFlags_SizingStretchProp, ImVec2(0, ImGui::GetFontSize() * 26))) {
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("ID");
    ImGui::TableSetupColumn("类型", ImGuiTableColumnFlags_WidthStretch, 3.0f);
    ImGui::TableSetupColumn("角色");
    ImGui::TableSetupColumn("CARLA 地图坐标 (m)", ImGuiTableColumnFlags_WidthStretch, 2.0f);
    ImGui::TableSetupColumn("");
    ImGui::TableSetupColumn("");
    ImGui::TableHeadersRow();
    int destroy = -1;
    for (const json& a : actors_) {
      ImGui::TableNextRow();
      const int id = a.value("id", 0);
      const std::string t = a.value("type_id", std::string());
      const char* icon = t.rfind("vehicle.", 0) == 0 ? ICON_FA_CAR : t.rfind("walker.", 0) == 0 ? ICON_FA_PERSON_WALKING
                       : t.rfind("sensor.", 0) == 0 ? ICON_FA_SATELLITE_DISH : ICON_FA_CIRCLE_DOT;
      ImGui::TableSetColumnIndex(0); ImGui::Text("%d", id);
      ImGui::TableSetColumnIndex(1); ImGui::TextColored(p.text_dim, "%s", icon); ImGui::SameLine(); ImGui::TextUnformatted(t.c_str());
      ImGui::TableSetColumnIndex(2); ImGui::TextUnformatted(a.value("role", std::string()).c_str());
      ImGui::TableSetColumnIndex(3); ImGui::Text("%.1f, %.1f, %.1f", a.value("x", 0.0), a.value("y", 0.0), a.value("z", 0.0));
      ImGui::TableSetColumnIndex(4); if (a.value("ego", false)) ui::Pill("主车", p.success);
      ImGui::TableSetColumnIndex(5);
      if (ui::IconButton(ICON_FA_TRASH, "删除", Fmt("del%d", id).c_str())) destroy = id;
    }
    ImGui::EndTable();
    if (destroy >= 0)
      Call("destroy_actor", {{"id", destroy}}, [this](const json& r) {
        if (r.is_object()) traffic_count_ = r;  // a traffic car or pedestrian: the traffic left
        RefreshActors();
        RefreshWorld();
      });
  }
  ui::EndCard();
}

// --------------------------------------------------------------------------
void App::DrawPanelVehicle() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  ui::BeginCard(ICON_FA_CAR_SIDE, "车型");
  ImGui::SetNextItemWidth(fs * 12);
  InputStr("##vf", vehicle_filter_);
  if (vehicle_filter_.empty()) {
    ImGui::SameLine(fs * 1.2f);
    ImGui::TextColored(p.text_dim, "搜索车型 ...");
  }
  ImGui::SameLine(fs * 13.5f);
  if (ui::Button(ICON_FA_ROTATE, "刷新")) RefreshVehicles();
  ImGui::SameLine();
  ImGui::BeginDisabled(!busy_.empty());
  if (ui::Button(ICON_FA_RULER, "测量全部车型尺寸")) FetchVehicleSpecs(true);
  ImGui::EndDisabled();
  ImGui::SameLine();
  ui::HelpMarker("逐个在高空临时生成一次，测量轮胎半径、轴距、轮距、质量。用来挑选和 CarSim 模型尺寸接近的车型");
  if (ImGui::BeginTable("vehicles", 8, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollY |
                                           ImGuiTableFlags_SizingStretchProp, ImVec2(0, fs * 13))) {
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("蓝图", ImGuiTableColumnFlags_WidthStretch, 3.0f);
    ImGui::TableSetupColumn("类型");
    ImGui::TableSetupColumn("轮胎半径 m");
    ImGui::TableSetupColumn("轴距 m");
    ImGui::TableSetupColumn("轮距 m");
    ImGui::TableSetupColumn("长 × 宽 × 高 m", ImGuiTableColumnFlags_WidthStretch, 2.0f);
    ImGui::TableSetupColumn("质量 kg");
    ImGui::TableSetupColumn("最大转角 °");
    ImGui::TableHeadersRow();
    for (int i = 0; i < static_cast<int>(vehicles_.size()); ++i) {
      const json& v = vehicles_[static_cast<size_t>(i)];
      const std::string id = v.value("id", std::string());
      if (!vehicle_filter_.empty() && id.find(vehicle_filter_) == std::string::npos) continue;
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      if (ImGui::Selectable(id.c_str(), vehicle_sel_ == i, ImGuiSelectableFlags_SpanAllColumns)) {
        vehicle_sel_ = i;
        cfg_["carla"]["vehicle"] = id;
      }
      ImGui::TableSetColumnIndex(1); ImGui::TextColored(p.text_dim, "%s", v.value("base_type", std::string()).c_str());
      if (v.contains("spec") && v["spec"].is_object()) {
        const json& s = v["spec"];
        const json wr = s.value("wheel_radius_m", json::array()), ms = s.value("max_steer_deg", json::array());
        ImGui::TableSetColumnIndex(2); ImGui::Text("%.3f", wr.empty() ? 0.0 : appui::NumAt(wr, 0));
        ImGui::TableSetColumnIndex(3); ImGui::Text("%.3f", s.value("wheelbase_m", 0.0));
        ImGui::TableSetColumnIndex(4); ImGui::Text("%.3f", s.value("track_m", 0.0));
        ImGui::TableSetColumnIndex(5); ImGui::Text("%.2f × %.2f × %.2f", s.value("length_m", 0.0), s.value("width_m", 0.0), s.value("height_m", 0.0));
        ImGui::TableSetColumnIndex(6); ImGui::Text("%.0f", s.value("mass_kg", 0.0));
        ImGui::TableSetColumnIndex(7); ImGui::Text("%.0f", ms.empty() ? 0.0 : appui::NumAt(ms, 0));
      } else {
        for (int c = 2; c < 8; ++c) { ImGui::TableSetColumnIndex(c); ImGui::TextColored(p.text_dim, "-"); }
      }
    }
    ImGui::EndTable();
  }
  ui::EndCard();

  ui::BeginCard(ICON_FA_LOCATION_DOT, "出生点（也是 CarSim 坐标原点）");
  const int n = static_cast<int>(spawn_xs_.size());
  int sp = cfg_["carla"].value("spawn_index", 0);
  const float map_w = ImGui::GetContentRegionAvail().x * 0.55f;
  ImGui::BeginGroup();
  if (n && ImPlot::BeginPlot("##spawnmap", ImVec2(map_w, fs * 16), ImPlotFlags_Equal | ImPlotFlags_NoMenus | ImPlotFlags_NoLegend)) {
    ImPlot::SetupAxes("x (m)", "y (m)", ImPlotAxisFlags_None, ImPlotAxisFlags_Invert);
    ImPlotSpec all;
    all.Marker = ImPlotMarker_Circle;
    all.MarkerSize = 2.5f;
    all.MarkerFillColor = ImVec4(0.55f, 0.6f, 0.7f, 0.8f);
    all.MarkerLineColor = ImVec4(0, 0, 0, 0);
    ImPlot::PlotScatter("出生点", spawn_xs_.data(), spawn_ys_.data(), n, all);
    if (sp >= 0 && sp < n) {
      ImPlotSpec s;
      s.Marker = ImPlotMarker_Diamond;
      s.MarkerSize = 7.0f;
      s.MarkerFillColor = p.accent;
      s.MarkerLineColor = ImVec4(1, 1, 1, 1);
      s.LineWeight = 1.5f;
      ImPlot::PlotScatter("选中", &spawn_xs_[static_cast<size_t>(sp)], &spawn_ys_[static_cast<size_t>(sp)], 1, s);
    }
    if (!last_tel_.empty() && Running()) {
      float ex = static_cast<float>(appui::NumAt(last_tel_["location"], 0)), ey = static_cast<float>(appui::NumAt(last_tel_["location"], 1));
      ImPlotSpec s;
      s.Marker = ImPlotMarker_Square;
      s.MarkerSize = 6.0f;
      s.MarkerFillColor = p.success;
      s.MarkerLineColor = ImVec4(1, 1, 1, 1);
      ImPlot::PlotScatter("主车", &ex, &ey, 1, s);
    }
    if (ImPlot::IsPlotHovered() && ImGui::IsMouseClicked(0)) {
      ImPlotPoint m = ImPlot::GetPlotMousePos();
      double best = 1e18;
      for (int i = 0; i < n; ++i) {
        const double d = std::hypot(spawn_xs_[static_cast<size_t>(i)] - m.x, spawn_ys_[static_cast<size_t>(i)] - m.y);
        if (d < best) { best = d; sp = i; }
      }
      cfg_["carla"]["spawn_index"] = sp;
    }
    ImPlot::EndPlot();
  }
  ImGui::EndGroup();
  ImGui::SameLine();
  ImGui::BeginGroup();
  ImGui::TextColored(p.text_dim, "点击地图选择出生点");
  ImGui::SetNextItemWidth(fs * 8);
  if (ImGui::InputInt("编号", &sp)) cfg_["carla"]["spawn_index"] = std::max(0, std::min(sp, std::max(0, n - 1)));
  sp = cfg_["carla"].value("spawn_index", 0);
  if (sp >= 0 && sp < static_cast<int>(spawn_points_.size())) {
    const json& q = spawn_points_[static_cast<size_t>(sp)];
    ImGui::TextColored(p.text_dim, "CARLA 地图坐标（y 向右，航向顺时针）");
    ImGui::Text("x %.1f   y %.1f   z %.1f", q.value("x", 0.0), q.value("y", 0.0), q.value("z", 0.0));
    ImGui::Text("航向 %.0f°   （共 %d 个）", q.value("yaw", 0.0), n);
  }
  ImGui::Dummy(ImVec2(0, fs * 0.5f));
  ImGui::Checkbox("自定义车身颜色", &ego_custom_color_);
  if (ego_custom_color_) {
    ImGui::SetNextItemWidth(fs * 10);
    ImGui::ColorEdit3("##color", ego_color_, ImGuiColorEditFlags_NoInputs);
  }
  const std::string sel = vehicle_sel_ >= 0 && vehicle_sel_ < static_cast<int>(vehicles_.size())
                              ? vehicles_[static_cast<size_t>(vehicle_sel_)].value("id", std::string()) : std::string("（未选择）");
  ImGui::TextColored(p.text_dim, "车型：%s", sel.c_str());
  ImGui::BeginDisabled(!busy_.empty() || Running());
  if (ui::Button(ICON_FA_PLUS, world_.value("ego_id", 0) ? "更换主车" : "生成主车", ui::Kind::Primary)) SpawnEgo();
  ImGui::SameLine();
  if (ui::Button(ICON_FA_TRASH, "删除主车")) DestroyEgo();
  ImGui::EndDisabled();
  if (world_.value("ego_id", 0)) {
    ImGui::BeginDisabled(Running());
    if (ImGui::Checkbox("用 CARLA 自动驾驶试开", &autopilot_)) Call("ego_autopilot", {{"enabled", autopilot_}}, nullptr);
    ImGui::EndDisabled();
  }
  ImGui::EndGroup();
  ui::EndCard();

  ui::BeginCard(ICON_FA_EYE, "服务器观察视角");
  const std::string mode = world_.value("spectator_mode", std::string("free"));
  const char* modes[] = {"free", "follow", "top", "side"};
  const char* names[] = {"自由", "跟车", "俯视", "侧面"};
  for (int i = 0; i < 4; ++i) {
    if (i) ImGui::SameLine();
    if (ImGui::RadioButton(names[i], mode == modes[i])) SetSpectator(modes[i]);
  }
  ImGui::SameLine();
  ui::HelpMarker("控制 CARLA 服务器窗口的观察相机。服务器离屏运行时，请用“实时画面”页在界面里看");
  ui::EndCard();
}
