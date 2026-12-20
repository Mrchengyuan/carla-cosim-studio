// Window shell in the style of vehicle-simulation tools (CarMaker, VTD):
// menu bar and toolbar on top, project tree on the left, the live 3D view in
// the centre with instrument / minimap overlays, a tabbed dock below it
// (plots, vehicle state, output), the properties of the selected page on the
// right, status bar at the bottom. Every divider can be dragged.
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include "app.h"
#include "imgui.h"
#include "imgui_internal.h"
#include "implot.h"
#include "implot_internal.h"
#include "ui_kit.h"

using appui::Fmt;

namespace {

struct NavItem {
  int panel;
  const char* icon;
  const char* name;
  const char* desc;
};
struct NavGroup {
  const char* caption;
  const char* icon;
  std::vector<NavItem> items;
};

const std::vector<NavGroup>& Nav() {
  static const std::vector<NavGroup> g = {
      {"开始", ICON_FA_HOUSE, {{kPanelConnect, ICON_FA_PLUG, "连接", "连接 CARLA 服务器，管理 Python 后端进程。"}}},
      {"场景", ICON_FA_EARTH_ASIA,
       {{kPanelWorld, ICON_FA_MAP, "地图与天气", "切换地图，设置天气、光照和仿真参数。"},
        {kPanelTraffic, ICON_FA_TRAFFIC_LIGHT, "交通流", "生成由交通管理器控制的背景车辆和行人。"},
        {kPanelActors, ICON_FA_LAYER_GROUP, "场景对象", "查看和删除场景里的全部对象。"}}},
      {"车辆", ICON_FA_CAR,
       {{kPanelVehicle, ICON_FA_CAR_SIDE, "车辆与视角", "选择车型和出生点，生成主车，设置服务器观察视角。"},
        {kPanelRig, ICON_FA_SATELLITE_DISH, "传感器套件", "配置相机、激光雷达、毫米波雷达的数量、参数和安装位置。"}}},
      {"仿真", ICON_FA_GEARS,
       {{kPanelDrive, ICON_FA_ROBOT, "驾驶模式", "选择动力学来源和控制算法，设置运行参数。"},
        {kPanelCoSim, ICON_FA_GEARS, "CarSim 动力学", "CarSim 模型、导出变量、单位和坐标对齐。"},
        {kPanelScene, ICON_FA_CUBES, "场景信息", "每帧交给控制算法的周围目标（车、行人、障碍物）、前方车道和传感器数据；碰撞时怎么处理。"},
        {kPanelTestScene, ICON_FA_ROAD_BARRIER, "测试场景",
         "高速施工封道和动态目标（前车慢行 / 急刹、旁车切入、行人横穿）：相对出生点摆放，每次运行都一样，用来测试避障算法。"},
        {kPanelBatch, ICON_FA_LIST_CHECK, "批量测试",
         "一次选好几个场景、出生点和参数值，自动一个接一个运行，最后给出每一项的指标、是否通过和一份报告。"}}},
      {"数据", ICON_FA_DATABASE,
       {{kPanelCollect, ICON_FA_DATABASE, "数据采集", "同步采集传感器数据、真值标注和车辆状态。"},
        {kPanelRecorder, ICON_FA_FILM, "录制与回放", "用 CARLA 录制器记录整个场景并回放。"},
        {kPanelView, ICON_FA_VIDEO, "实时画面", "中间视口的相机设置：视角、套件相机、分辨率。"},
        {kPanelDataset, ICON_FA_FOLDER_OPEN, "数据浏览", "逐帧查看已采集的数据和真值框，导出为 KITTI / nuScenes，删除不需要的数据集。"},
        {kPanelRuns, ICON_FA_CODE_COMPARE, "运行对比", "列出每次运行的记录，勾选几次并排比较指标，在“对比”面板叠画轨迹和曲线。"}}},
  };
  return g;
}

std::string ShortName(const std::string& s) {
  const size_t k = s.find_last_of("/.");
  return k == std::string::npos ? s : s.substr(k + 1);
}

// Toolbar tab that jumps to a page; pad: space left and right of the label.
bool ToolTab(const char* label, bool active, float height, float pad) {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const float sc = ui::Scale();
  const bool disabled = (ImGui::GetCurrentContext()->CurrentItemFlags & ImGuiItemFlags_Disabled) != 0;
  const ImVec2 ts = ImGui::CalcTextSize(label);
  const ImVec2 size(ts.x + pad * 2.0f, height);
  const ImVec2 pos = ImGui::GetCursorScreenPos();
  const bool clicked = ImGui::InvisibleButton(label, size);
  ui::RecordTarget(std::string("tab:") + label);
  const bool hov = ImGui::IsItemHovered();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float rad = 5.0f * sc;
  if (active) {
    dl->AddRectFilled(pos, ImVec2(pos.x + size.x, pos.y + size.y),
                      ImGui::GetColorU32(ui::WithAlpha(p.accent, ui::IsDark() ? 0.18f : 0.11f)), rad);
    dl->AddRectFilled(ImVec2(pos.x + fs * 0.4f, pos.y + size.y - 2.5f * sc),
                      ImVec2(pos.x + size.x - fs * 0.4f, pos.y + size.y),
                      ImGui::GetColorU32(p.accent), 1.5f * sc);
  } else if (hov && !disabled) {
    dl->AddRectFilled(pos, ImVec2(pos.x + size.x, pos.y + size.y), ImGui::GetColorU32(ImGuiCol_ButtonHovered), rad);
  }
  dl->AddText(ImVec2(pos.x + pad, pos.y + (height - fs) * 0.5f),
              ImGui::GetColorU32(disabled ? ui::WithAlpha(p.text_dim, 0.5f) : (active ? p.text : p.text_dim)), label);
  return clicked && !disabled;
}

}  // namespace

// --------------------------------------------------------------------------
void App::Frame() {
  ++frame_;
  PollBackend();
  {
    const ImGuiIO& io = ImGui::GetIO();
    if (io.MouseDelta.x != 0.0f || io.MouseDelta.y != 0.0f || io.MouseWheel != 0.0f || io.MouseWheelH != 0.0f ||
        io.WantTextInput || ImGui::IsAnyMouseDown() || ImGui::IsAnyItemActive() || io.InputQueueCharacters.Size > 0)
      active_frames_ = 12;
    else if (active_frames_ > 0)
      --active_frames_;
  }
  // A value of a type the pages do not expect (e.g. a sensor attribute a
  // hand-edited config wrote as text) must not end the program, and with it
  // the backend and any run: unwind ImGui to here, skip the rest of this
  // frame and say once what it was.
  auto guarded = [this](void (App::*draw)()) {
    ImGuiErrorRecoveryState state;
    ImGui::ErrorRecoveryStoreState(&state);
    try {
      (this->*draw)();
    } catch (const json::exception& e) {
      ImGuiIO& io = ImGui::GetIO();
      const bool asserts = io.ConfigErrorRecoveryEnableAssert, tooltip = io.ConfigErrorRecoveryEnableTooltip;
      io.ConfigErrorRecoveryEnableAssert = io.ConfigErrorRecoveryEnableTooltip = false;
      ImGui::ErrorRecoveryTryToRecoverState(&state);
      io.ConfigErrorRecoveryEnableAssert = asserts;
      io.ConfigErrorRecoveryEnableTooltip = tooltip;
      // ImPlot's own state: a plot cut short would make the next BeginPlot fail.
      ImPlotContext& gp = *ImPlot::GetCurrentContext();
      if (gp.CurrentPlot) {
        if (gp.CurrentItems == &gp.CurrentPlot->Items) gp.CurrentItems = nullptr;
        ImPlot::ResetCtxForNextPlot(&gp);
      }
      if (draw_error_ != e.what()) {
        draw_error_ = e.what();
        Log("界面有一部分没能显示（多半是配置里某个值的类型不对）：" + draw_error_, "error");
      }
    }
  };
  guarded(&App::FrameBody);
  // Outside the main window, after it: a bad value that cuts every frame short
  // must not keep the unsaved-changes question from opening (closing the
  // window would then do nothing).
  guarded(&App::DrawConfirmDialogs);
}

void App::FrameBody() {
  StopBackendPoll();
  const double now = ImGui::GetTime();
  // (Remote: the backend on the server, through the SSH tunnel, whenever it is not connected.)
  if (!be_.Connected() && (plat::IsAlive(backend_proc_) || Remote()) && !backend_rejected_ && tour_dir_.empty() &&
      stop_since_ < 0 && now - last_reconnect_try_ >= 0.5) {
    last_reconnect_try_ = now;
    ConnectBackend(true);
  }
  if (tour_) TourTick();
  // Desktop launcher: connect to CARLA as soon as the backend answers.
  if (auto_connect_ && be_.Connected() && busy_.empty() && be_.PendingCount() == 0) {
    auto_connect_ = false;
    ConnectCarla();
  }
  // An old config's sensor mounts (CARLA frame): converted by the backend.
  // A failed conversion is not retried every frame: rig_converting_ stays set
  // until the next CARLA connection or config load; the rig editor says the
  // mounts are unconverted meanwhile.
  if (carla_connected_ && !rig_converting_ && busy_.empty() && be_.PendingCount() == 0 && !Running() && RigLegacy()) {
    rig_converting_ = true;
    busy_ = "正在换算旧配置的传感器安装位置 ...";
    const json sent = RigSensors();
    be_.Request("rig_to_carsim", {{"sensors", sent}, {"blueprint", cfg_["carla"].value("vehicle", std::string())},
                                  {"reference_point", cfg_["sync"].value("reference_point", json("front_axle"))}},
                [this, sent](bool ok, const json& r, const std::string& err) {
                  busy_.clear();
                  if (!ok) {
                    Log("旧配置的传感器安装位置没能换算为 CarSim 车身坐标系：" + err + "；重新连接 CARLA 或重新载入配置时会再试", "error");
                    return;
                  }
                  rig_converting_ = false;
                  if (!RigLegacy() || RigSensors() != sent) return;  // another config was loaded meanwhile
                  RigSensors() = r;
                  cfg_["rig"]["frame"] = "carsim";
                  RefreshVehicles();  // the vehicle may have been measured
                  Log("配置里的传感器安装位置是旧格式，已按这台车的前轴位置换算为 CarSim 车身坐标系（原点在参考点，y 向左）；请检查后保存", "warn");
                });
  }
  if (recover_connect_ && be_.Connected() && busy_.empty() && be_.PendingCount() == 0) {
    recover_connect_ = false;
    ConnectCarla(true);
  }
  // A backend that hangs (a CARLA call that never returns) or died: say so,
  // with a way out, instead of a GUI that silently stops updating.
  if (!busy_task_.empty() && now - busy_seen_ > 3.0) busy_task_.clear();  // finished since
  if (!busy_task_.empty()) {
    const bool in_finish = busy_task_ == "finish";  // the algorithm's finish(reason) at the end of a run
    const bool in_control = busy_task_ == "control" || in_finish;  // the user's code has not returned
    const bool frame_task = busy_task_ == "control" || busy_task_ == "仿真步进" || busy_task_ == "空闲时推进世界";
    const double limit = frame_task ? 15 : (busy_task_ == "load_map" || busy_task_ == "reload_world") ? 300
                       : busy_task_ == "vehicle_specs" ? 900 : 90;
    if (busy_carla_gone_ && !in_control)  // not stuck: waiting for a server that has gone, it gives up soon
      backend_problem_ = Fmt("后端卡住了：CARLA 服务器已退出，正在结束“%s”（最多约半分钟）……", busy_task_.c_str());
    else if (busy_secs_ > limit && in_control)
      backend_problem_ = Fmt("后端卡住了：控制算法 %s 已经 %.0f 秒没有返回%s。", in_finish ? "finish()" : "control()",
                             busy_secs_, busy_where_.c_str());
    else if (busy_secs_ > limit)
      backend_problem_ = Fmt("后端卡住了：“%s”已经 %.0f 秒没有完成，多半是 CARLA 的客户端库卡死了。",
                             busy_task_.c_str(), busy_secs_);
  } else if (backend_problem_.rfind("后端卡住了", 0) == 0) {
    backend_problem_.clear();  // it went on after all
  }
  if (backend_proc_.valid() && !be_.Connected() && !plat::IsAlive(backend_proc_) && backend_problem_.empty() &&
      stop_since_ < 0) {
    // (Not probing CARLA's port here: CARLA 0.9.16 can crash on connections
    // that close right away. With the original carla package the backend
    // dies when CARLA does, hence the hint.)
    backend_problem_ = "后端进程意外退出（" + plat::ExitDescription(backend_proc_) +
                       "）。如果 CARLA 也退出了，先重新启动 CARLA。出错记录在桥接目录的 backend.log，重启后保存为 backend.prev.log。";
  }
  // The centre viewport shows the ego camera as soon as there is an ego (unless in Plot-Only mode).
  const int ego = world_.value("ego_id", 0);
  if (view_auto_ && !plot_only_ && carla_connected_ && ego && ego != view_auto_ego_ && !view_on_ && busy_.empty() && tour_dir_.empty()) {
    view_auto_ego_ = ego;
    StartView();
  }
  static int last_panel = -1;
  if (panel_ != last_panel) {
    if (panel_ == kPanelCollect || panel_ == kPanelRig) RefreshDisk();
    if (panel_ == kPanelDataset && be_.Connected()) DatasetRefresh();  // a new collection, another output directory
    last_panel = panel_;
  }
  DatasetTick();
  BatchTick();
  UploadViewTexture();
  UpdateKeyboardDriving();
  HandleShortcuts();
  if (carla_connected_ && !Running() && now - last_disk_refresh_ >= 10.0) {
    last_disk_refresh_ = now;
    RefreshDisk();
  }

  const ImGuiViewport* vp = ImGui::GetMainViewport();
  ImGui::SetNextWindowPos(vp->WorkPos);
  ImGui::SetNextWindowSize(vp->WorkSize);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
  ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
  ImGui::Begin("##root", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_MenuBar |
                                      ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus);
  ImGui::PopStyleVar(2);

  DrawMenuBar();
  const float gap_y = ImGui::GetStyle().ItemSpacing.y;
  DrawToolbar();
  const float fs = ImGui::GetFontSize();
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, 0));
  ImGui::SetCursorPosY(ImGui::GetCursorPosY() - gap_y);
  const float status_h = ImGui::GetFrameHeight() + 2.0f;
  const float total_h = ImGui::GetContentRegionAvail().y - status_h;
  const float total_w = ImGui::GetContentRegionAvail().x;
  // The dock space between the toolbar and the status bar: the panels are windows docked in it.
  const ImGuiID dock_id = ImGui::GetID("##maindock");
  dock_id_ = dock_id;
  if (!layout_checked_) {  // no saved layout (first start, a tour): the default one
    layout_checked_ = true;
    ImGuiDockNode* node = ImGui::DockBuilderGetNode(dock_id);
    if (node == nullptr || (node->IsLeafNode() && node->Windows.Size == 0)) layout_reset_ = true;
  }
  if (layout_reset_ && total_w > fs * 40.0f && total_h > fs * 20.0f) {
    layout_reset_ = false;
    BuildDefaultLayout(dock_id, ImVec2(total_w, total_h), fs);
  }
  ImGui::DockSpace(dock_id, ImVec2(total_w, total_h), ImGuiDockNodeFlags_None);
  DrawStatusBar();
  ImGui::PopStyleVar();
  DrawAbout();
  ImGui::End();
  DrawPanels(fs);
  DrawRunOutput();
}

// The default layout: 工程 left, 属性 right, 画面 in the middle, the five
// bottom panels stacked as tabs under it (the sizes of the old fixed layout).
void App::BuildDefaultLayout(unsigned int dock_id, ImVec2 size, float fs) {
  ImGui::DockBuilderRemoveNode(dock_id);
  ImGui::DockBuilderAddNode(dock_id, ImGuiDockNodeFlags_DockSpace);
  ImGui::DockBuilderSetNodeSize(dock_id, size);
  ImGuiID rest = 0, center = 0;
  const ImGuiID left = ImGui::DockBuilderSplitNode(dock_id, ImGuiDir_Left, std::min(0.25f, fs * 13.0f / size.x), nullptr, &rest);
  const ImGuiID right = ImGui::DockBuilderSplitNode(rest, ImGuiDir_Right, std::min(0.5f, fs * 34.0f / (size.x - fs * 13.0f)),
                                                    nullptr, &center);
  const ImGuiID bottom = ImGui::DockBuilderSplitNode(center, ImGuiDir_Down, std::min(0.7f, fs * 15.0f / size.y), nullptr, &center);
  ImGui::DockBuilderDockWindow("###nav", left);
  ImGui::DockBuilderDockWindow("###props", right);
  ImGui::DockBuilderDockWindow("###viewport", center);
  for (const char* w : {"###plots", "###vstate", "###scene", "###draw", "###log", "###compare"}) ImGui::DockBuilderDockWindow(w, bottom);
  ImGui::DockBuilderFinish(dock_id);
  nav_open_ = view_open_ = monitor_open_ = log_open_ = true;
  for (bool& b : bottom_open_) b = true;
}

// The panels: one window each (docked, stacked as tabs, floating or closed).
void App::DrawPanels(float fs) {
  const ui::Palette& p = ui::Colors();
  // A window with its background and padding; its dock tab is a click target (tour).
  auto panel = [&](const char* name, bool* open, const ImVec4& bg, ImVec2 pad, ImGuiWindowFlags flags,
                   const char* target, bool focus) -> bool {
    ImGui::PushStyleColor(ImGuiCol_WindowBg, bg);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, pad);
    if (focus) ImGui::SetNextWindowFocus();
    const bool shown = ImGui::Begin(name, open, flags);
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
    ImGuiWindow* w = ImGui::GetCurrentWindow();
    if (w->DockIsActive && target) ui::RecordTarget(target, w->DC.DockTabItemRect.Min, w->DC.DockTabItemRect.Max);
    return shown;
  };
  const ImVec2 no_pad(0, 0);
  if (nav_open_) {
    if (panel(ICON_FA_FOLDER_TREE "  工程###nav", &nav_open_, p.panel, no_pad, 0, "dock:nav", false)) DrawNav();
    ImGui::End();
  }
  if (plot_only_) {
    bool keep_plot_only = true;
    if (panel(ICON_FA_CHART_LINE "  曲线（纯曲线模式）###viewport", &keep_plot_only, p.panel,
              ImVec2(fs * 0.5f, fs * 0.3f), ImGuiWindowFlags_NoScrollbar, "dock:viewport", plot_only_focus_)) {
      ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(7 * ui::Scale(), 6 * ui::Scale()));
      DrawPlots();
      ImGui::PopStyleVar();
    }
    ImGui::End();
    plot_only_focus_ = false;
    if (!keep_plot_only) SetPlotOnly(false);
  } else if (view_open_) {
    if (panel(ICON_FA_VIDEO "  画面###viewport", &view_open_, p.bg, no_pad,
              ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse, "dock:viewport", false)) {
      const ImVec2 av = ImGui::GetContentRegionAvail();
      DrawViewport(std::max(10.0f, av.x), std::max(10.0f, av.y));
    }
    ImGui::End();
  }
  // Bottom panels (Ctrl+L shows / hides all five). dock_tab_select_: bring one to the front.
  if (dock_tab_select_ == 0 && plot_only_) {
    plot_only_focus_ = true;
  } else if (dock_tab_select_ >= 0 && dock_tab_select_ < 5) {
    log_open_ = true;
    bottom_open_[dock_tab_select_] = true;
  }
  if (log_open_) {
    const int errors = log_count_err_, warns = log_count_warn_, algos = log_count_algo_;
    const int n_hits = last_scene_.is_object() && last_scene_.contains("collisions") && last_scene_["collisions"].is_array()
                         ? static_cast<int>(last_scene_["collisions"].size()) : 0;
    const std::string out_label = errors ? Fmt(ICON_FA_TERMINAL "  输出  (%d 错误)###log", errors) : std::string(ICON_FA_TERMINAL "  输出###log");
    const std::string scene_label = n_hits ? std::string(ICON_FA_CUBES "  场景  (碰撞)###scene") : std::string(ICON_FA_CUBES "  场景###scene");
    const ImVec2 pad(fs * 0.5f, fs * 0.3f);
    struct B { int i; std::string name; const char* target; };
    const B bs[] = {{0, ICON_FA_CHART_LINE "  曲线###plots", "dock:plots"}, {1, ICON_FA_GAUGE_HIGH "  车辆状态###vstate", "dock:vstate"},
                    {3, scene_label, "dock:scene"}, {4, ICON_FA_ROUTE "  轨迹###draw", "dock:draw"}, {2, out_label, "dock:log"}};
    for (const B& b : bs) {
      if (!bottom_open_[b.i] || (plot_only_ && b.i == 0)) continue;
      const bool shown = panel(b.name.c_str(), &bottom_open_[b.i], p.panel, pad, ImGuiWindowFlags_NoScrollbar, b.target,
                               dock_tab_select_ == b.i);
      if (shown) {
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(7 * ui::Scale(), 6 * ui::Scale()));
        switch (b.i) {
          case 0: DrawPlots(); break;
          case 1: DrawVehicleState(); break;
          case 3: DrawSceneTab(); break;
          case 4: DrawDrawTab(); break;
          case 2: log_errors_ = 0; DrawLogList(warns, errors, algos); break;
          default: break;
        }
        ImGui::PopStyleVar();
      }
      ImGui::End();
    }
    // All visible bottom tabs closed one by one: the group is hidden (Ctrl+L brings them back).
    if ((!bottom_open_[0] || plot_only_) && !bottom_open_[1] && !bottom_open_[2] && !bottom_open_[3] && !bottom_open_[4]) {
      log_open_ = false;
      for (bool& b : bottom_open_) b = true;
    }
  }
  dock_tab_select_ = -1;
  if (compare_open_) {
    if (panel(ICON_FA_CODE_COMPARE "  对比###compare", &compare_open_, p.panel, ImVec2(fs * 0.5f, fs * 0.3f),
              ImGuiWindowFlags_NoScrollbar, "dock:compare", compare_focus_)) {
      ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(7 * ui::Scale(), 6 * ui::Scale()));
      DrawCompare();
      ImGui::PopStyleVar();
    }
    compare_focus_ = false;
    ImGui::End();
  }
  if (monitor_open_) {
    if (panel(ICON_FA_SLIDERS "  属性###props", &monitor_open_, p.bg, no_pad, 0, "dock:props", false)) DrawProperties();
    ImGui::End();
  }
}

// --------------------------------------------------------------------------
void App::SetPlotOnly(bool on) {
  if (plot_only_ == on) return;
  plot_only_ = on;
  if (on) {
    plot_only_had_view_ = view_on_;
    plot_only_had_log_ = log_open_;
    plot_only_had_compare_ = compare_open_;
    if (view_on_) {
      Call("view_stop", json::object(), nullptr);
      view_on_ = false;
      view_auto_ = false;
    }
    view_open_ = false;
    // Collapse the bottom dock so CentralNode ("###viewport") expands to 100% height for full-screen plots.
    log_open_ = false;
    compare_open_ = false;
    plot_only_focus_ = true;
  } else {
    view_open_ = true;
    log_open_ = plot_only_had_log_;
    compare_open_ = plot_only_had_compare_;
    if (plot_only_had_view_ && carla_connected_ && world_.value("ego_id", 0) != 0 && !view_on_) {
      view_auto_ = true;
      StartView();
    }
    plot_only_had_view_ = false;
  }
}

void App::HandleShortcuts() {
  const ImGuiIO& io = ImGui::GetIO();
  // Also while a text field has focus (text fields use neither chord): Ctrl+S
  // right after typing a path must save it.
  if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_S, false))
    SaveConfig(cfg_path_.empty() ? std::string("cosim_config.json") : cfg_path_);
  if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_L, false)) log_open_ = !log_open_;
  if (io.WantTextInput) return;
  if (ImGui::IsKeyPressed(ImGuiKey_F9, false)) SetPlotOnly(!plot_only_);
  const bool can_run = !Running() && carla_connected_ && busy_.empty();
  if (ImGui::IsKeyPressed(ImGuiKey_F5, false)) {
    if (io.KeyShift) {
      if (Running()) RunCommand("cosim_stop");
    } else if (run_state_ == "paused") {
      RunCommand("cosim_resume");
    } else if (can_run) {
      StartRun();
    }
  }
  if (ImGui::IsKeyPressed(ImGuiKey_F6, false) && run_state_ == "running") RunCommand("cosim_pause");
  if (ImGui::IsKeyPressed(ImGuiKey_F10, false) && run_state_ == "paused") RunCommand("cosim_step");
}

// --------------------------------------------------------------------------
void App::DrawRecentMenu() {
  namespace fs = std::filesystem;
  const json recent = prefs_.value("recent_configs", json::array());
  if (!ImGui::BeginMenu(ICON_FA_CLOCK_ROTATE_LEFT "  最近打开", !recent.empty() && !Running())) return;
  for (const json& r : recent) {
    if (!r.is_string()) continue;
    const std::string path = r.get<std::string>();
    if (ImGui::MenuItem(fs::u8path(path).filename().u8string().c_str(), nullptr, path == cfg_path_)) {
      if (fs::exists(fs::u8path(UserPath(path)))) {
        LoadConfig(path);
      } else {
        Log("配置文件不在了，已从“最近打开”里去掉：" + path, "warn");
        json keep = json::array();
        for (const json& x : recent) if (x != r) keep.push_back(x);
        prefs_["recent_configs"] = keep;
        SavePrefs();
        break;
      }
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", UserPath(path).c_str());
  }
  ImGui::Separator();
  if (ImGui::MenuItem("清空列表")) {
    prefs_["recent_configs"] = json::array();
    SavePrefs();
  }
  ImGui::EndMenu();
}

void App::DrawMenuBar() {
  if (!ImGui::BeginMenuBar()) return;
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8, 6));
  const std::string cfg = cfg_path_.empty() ? std::string("cosim_config.json") : cfg_path_;
  if (ImGui::BeginMenu("文件")) {
    if (ImGui::MenuItem(ICON_FA_FLOPPY_DISK "  保存配置", "Ctrl+S")) SaveConfig(cfg);
    if (ImGui::MenuItem(ICON_FA_FOLDER_OPEN "  配置文件 ...")) { panel_ = kPanelCoSim; monitor_open_ = true; }
    DrawRecentMenu();
    if (ImGui::BeginMenu(ICON_FA_FILE_CIRCLE_PLUS "  从模板新建", be_.Connected() && !Running())) {
      if (!templates_.is_array() && !templates_pending_) {
        templates_pending_ = true;
        be_.Request("templates_list", json::object(), [this](bool ok, const json& r, const std::string& err) {
          templates_pending_ = false;
          if (ok) templates_ = r;
          else Log("读不到工程模板：" + err, "warn");
        });
      }
      if (!templates_.is_array()) ImGui::TextDisabled("读取中 ...");
      for (const json& t : templates_.is_array() ? templates_ : json::array()) {
        if (ImGui::MenuItem(t.value("name", std::string()).c_str())) template_ask_ = t.value("id", std::string());
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", t.value("desc", std::string()).c_str());
      }
      ImGui::EndMenu();
    }
    ImGui::Separator();
    if (ImGui::MenuItem(ICON_FA_POWER_OFF "  退出")) AskQuit();
    ui::RecordTarget("menu:退出");
    ImGui::EndMenu();
  } else {
    ui::RecordTarget("menu:文件");  // (while open, the menu is the current window)
  }
  if (ImGui::BeginMenu("仿真")) {
    const bool can_run = !Running() && carla_connected_ && busy_.empty();
    if (ImGui::MenuItem(ICON_FA_PLAY "  运行", "F5", false, can_run)) StartRun();
    if (ImGui::MenuItem(ICON_FA_PAUSE "  暂停", "F6", false, run_state_ == "running")) RunCommand("cosim_pause");
    if (ImGui::MenuItem(ICON_FA_PLAY "  继续", "F5", false, run_state_ == "paused")) RunCommand("cosim_resume");
    if (ImGui::MenuItem(ICON_FA_FORWARD_STEP "  单步", "F10", false, run_state_ == "paused")) RunCommand("cosim_step");
    if (ImGui::MenuItem(ICON_FA_STOP "  停止", "Shift+F5", false, Running())) RunCommand("cosim_stop");
    ImGui::Separator();
    if (ImGui::MenuItem(ICON_FA_PLUG "  连接 CARLA", nullptr, false, be_.Connected() && busy_.empty() && !Running())) ConnectCarla();
    ImGui::EndMenu();
  }
  const bool view_menu = ImGui::BeginMenu("视图");
  if (!view_menu) ui::RecordTarget("menu:视图");
  if (view_menu) {
    ImGui::MenuItem(ICON_FA_FOLDER_TREE "  工程", nullptr, &nav_open_);
    bool show_view = view_open_ && !plot_only_;
    if (ImGui::MenuItem(ICON_FA_VIDEO "  画面", nullptr, &show_view)) {
      if (plot_only_) SetPlotOnly(false);
      else view_open_ = show_view;
    }
    ImGui::MenuItem(ICON_FA_SLIDERS "  属性面板", nullptr, &monitor_open_);
    ImGui::MenuItem(ICON_FA_CODE_COMPARE "  运行对比图", nullptr, &compare_open_);
    ImGui::MenuItem(ICON_FA_TABLE_COLUMNS "  底部面板（曲线 / 状态 / 场景 / 轨迹 / 输出）", "Ctrl+L", &log_open_);
    if (ImGui::MenuItem(ICON_FA_CHART_AREA "  纯曲线模式（隐藏画面）", "F9", plot_only_)) SetPlotOnly(!plot_only_);
    if (ImGui::BeginMenu(ICON_FA_LAYER_GROUP "  底部面板的页签")) {
      static const char* kNames[] = {"曲线", "车辆状态", "输出", "场景", "轨迹"};
      for (int i : {0, 1, 3, 4, 2})
        if (ImGui::MenuItem(kNames[i], nullptr, log_open_ && bottom_open_[i])) {
          if (log_open_ && bottom_open_[i]) bottom_open_[i] = false;
          else dock_tab_select_ = i;
        }
      ImGui::EndMenu();
    }
    if (ImGui::MenuItem(ICON_FA_TABLE_CELLS_LARGE "  恢复默认布局")) {
      if (plot_only_) SetPlotOnly(false);
      layout_reset_ = true;
    }
    ui::RecordTarget("menu:layout_reset");
    if (ImGui::MenuItem(ICON_FA_VIDEO "  实时画面", nullptr, view_on_, world_.value("ego_id", 0) != 0)) {
      if (view_on_) { Call("view_stop", json::object(), nullptr); view_on_ = false; view_auto_ = false; }
      else { view_auto_ = true; StartView(); }
    }
    ImGui::Separator();
    if (ImGui::MenuItem(ICON_FA_MOON "  深色主题", nullptr, dark_) && !dark_) { dark_ = true; theme_changed_ = true; SavePrefs(); }
    if (ImGui::MenuItem(ICON_FA_SUN "  浅色主题", nullptr, !dark_) && dark_) { dark_ = false; theme_changed_ = true; SavePrefs(); }
    if (ImGui::BeginMenu(ICON_FA_MAGNIFYING_GLASS_PLUS "  界面缩放")) {
      static const float kScales[] = {0.90f, 1.00f, 1.15f, 1.30f};
      static const char* kLabels[] = {"90%（紧凑）", "100%（默认）", "115%（舒适）", "130%（大字）"};
      for (int i = 0; i < 4; ++i) {
        if (ImGui::MenuItem(kLabels[i], nullptr, std::fabs(ui_scale_ - kScales[i]) < 0.02f)) {
          ui_scale_ = kScales[i];
          scale_changed_ = true;
          SavePrefs();
        }
      }
      ImGui::EndMenu();
    }
    ImGui::EndMenu();
  }
  if (ImGui::BeginMenu("转到")) {
    for (const auto& g : Nav())
      for (const auto& it : g.items)
        if (ImGui::MenuItem(Fmt("%s  %s", it.icon, it.name).c_str(), nullptr, panel_ == it.panel, PageEnabled(it.panel))) {
          panel_ = it.panel;
          monitor_open_ = true;
        }
    ImGui::EndMenu();
  }
  if (ImGui::BeginMenu("帮助")) {
    if (ImGui::MenuItem(ICON_FA_CIRCLE_INFO "  关于与快捷键")) about_open_ = true;
    ImGui::EndMenu();
  }
  ImGui::PopStyleVar();
  ImGui::EndMenuBar();
}

void App::DrawAbout() {
  if (about_open_) {
    ImGui::OpenPopup("关于 CARLA CoSim Studio");
    about_open_ = false;
  }
  const ImVec2 c = ImGui::GetMainViewport()->GetCenter();
  ImGui::SetNextWindowPos(c, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(16, 14));
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8, 6));
  if (ImGui::BeginPopupModal("关于 CARLA CoSim Studio", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
    const ui::Palette& p = ui::Colors();
    if (ui::GetFonts().title) ImGui::PushFont(ui::GetFonts().title);
    ImGui::TextColored(p.accent, ICON_FA_CAR);
    ImGui::SameLine();
    ImGui::TextUnformatted("CARLA CoSim Studio");
    if (ui::GetFonts().title) ImGui::PopFont();
    ImGui::TextColored(p.text_dim, "CARLA 0.9.16 场景仿真 + CarSim 车辆动力学联合仿真平台");
    ImGui::Separator();
    if (ImGui::BeginTable("keys", 2, ImGuiTableFlags_SizingFixedFit)) {
      static const char* kKeys[][2] = {{"F5", "运行 / 继续"}, {"F6", "暂停"}, {"F10", "单步（暂停时）"},
                                       {"Shift+F5", "停止"}, {"F9", "纯曲线模式（隐藏 / 恢复 3D 画面）"},
                                       {"Ctrl+S", "保存配置"}, {"Ctrl+L", "显示 / 隐藏底部面板"},
                                       {"W A S D", "键盘驾驶"}};
      for (const auto& k : kKeys) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextColored(p.accent, "%s", k[0]);
        ImGui::TableSetColumnIndex(1);
        ImGui::TextUnformatted(k[1]);
      }
      ImGui::EndTable();
    }
    ImGui::Separator();
    if (ui::Button("", "关闭", ui::Kind::Primary, ImVec2(ImGui::GetFontSize() * 6, 0))) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
  }
  ImGui::PopStyleVar(2);
}

void App::AskQuit() {
  if (ConfigDirty()) quit_ask_ = true;
  else quit_ = true;
}

std::string App::WindowTitle() const { return ConfigDirty() ? "CARLA CoSim Studio *" : "CARLA CoSim Studio"; }

// Confirmations: leaving with unsaved config changes (文件 → 退出, closing
// the window) and "默认" on the CarSim page, which resets every page.
void App::DrawConfirmDialogs() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  static bool save_failed = false;
  if (quit_ask_) {
    ImGui::OpenPopup("未保存的配置");
    quit_ask_ = save_failed = false;
  }
  if (reset_ask_) {
    ImGui::OpenPopup("恢复默认配置");
    reset_ask_ = false;
  }
  static std::string tpl_id;
  if (!template_ask_.empty()) {
    tpl_id = template_ask_;
    template_ask_.clear();
    ImGui::OpenPopup("从模板新建");
  }
  const ImVec2 c = ImGui::GetMainViewport()->GetCenter();
  const ImVec2 bsize(fs * 7, 0);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(16, 14));
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8, 6));
  ImGui::SetNextWindowPos(c, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
  if (ImGui::BeginPopupModal("未保存的配置", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
    const std::string cfg = cfg_path_.empty() ? std::string("cosim_config.json") : cfg_path_;
    ImGui::TextUnformatted("配置有未保存的更改，退出前要保存吗？");
    ImGui::TextColored(p.text_dim, "保存到 %s", UserPath(cfg).c_str());
    if (save_failed) {
      ImGui::TextColored(p.danger, ICON_FA_TRIANGLE_EXCLAMATION "  保存失败，原因见底部“输出”");
      ui::RecordTarget("quit:save_failed");
    }
    if (ui::Button(ICON_FA_FLOPPY_DISK, "保存并退出", ui::Kind::Primary, bsize)) {
      SaveConfig(cfg);
      save_failed = ConfigDirty();
      if (!save_failed) {
        quit_ = true;
        ImGui::CloseCurrentPopup();
      }
    }
    ui::RecordTarget("quit:save");
    ImGui::SameLine();
    if (ui::Button("", "不保存", ui::Kind::Danger, bsize)) {
      quit_ = true;
      ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ui::Button("", "取消", ui::Kind::Secondary, bsize)) ImGui::CloseCurrentPopup();
    ui::RecordTarget("quit:cancel");
    ImGui::EndPopup();
  }
  ImGui::SetNextWindowPos(c, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
  if (ImGui::BeginPopupModal("恢复默认配置", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
    ImGui::TextUnformatted("所有页面的设置都恢复为默认值：");
    ImGui::TextUnformatted("驾驶模式、控制算法文件、传感器套件、场景信息、数据采集和 CarSim。");
    ImGui::TextColored(p.text_dim, "车型和出生点保留。配置文件不会改动，点“保存”后才写入。");
    ImGui::BeginDisabled(Running());
    if (ui::Button(ICON_FA_ROTATE_LEFT, "恢复默认", ui::Kind::Danger, bsize)) {
      Call("default_config", json::object(), [this](const json& r) {
        json carla = cfg_["carla"];
        cfg_ = r;
        cfg_["carla"].update(carla);
        ConformConfig();
        InvalidateDirtyCache();
        Log("已恢复默认配置（车型和出生点保留），点“保存”才会写入配置文件");
      });
      ImGui::CloseCurrentPopup();
    }
    ui::RecordTarget("reset:ok");
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ui::Button("", "取消", ui::Kind::Secondary, bsize)) ImGui::CloseCurrentPopup();
    ui::RecordTarget("reset:cancel");
    ImGui::EndPopup();
  }
  ImGui::SetNextWindowPos(c, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
  if (ImGui::BeginPopupModal("从模板新建", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
    json t;
    for (const json& x : templates_.is_array() ? templates_ : json::array())
      if (x.value("id", std::string()) == tpl_id) t = x;
    ImGui::TextUnformatted(t.value("name", tpl_id).c_str());
    ImGui::PushTextWrapPos(fs * 32);
    ImGui::TextColored(p.text_dim, "%s", t.value("desc", std::string()).c_str());
    ImGui::TextColored(p.text_dim, "CARLA 车型、出生点、CarSim 路径和导出变量保留；存成新的配置文件，当前的文件不动。");
    if (ConfigDirty()) ImGui::TextColored(p.warning, ICON_FA_TRIANGLE_EXCLAMATION "  当前配置有未保存的更改，新建后就丢了（先按 Ctrl+S 保存）");
    ImGui::PopTextWrapPos();
    ImGui::BeginDisabled(Running() || !t.is_object());
    if (ui::Button(ICON_FA_FILE_CIRCLE_PLUS, "新建", ui::Kind::Primary, bsize)) {
      ApplyTemplate(tpl_id);
      ImGui::CloseCurrentPopup();
    }
    ui::RecordTarget("tpl:ok");
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ui::Button("", "取消", ui::Kind::Secondary, bsize)) ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
  }
  ImGui::PopStyleVar(2);
}

// --------------------------------------------------------------------------
void App::DrawToolbar() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const float sc = ui::Scale();
  const float h = fs * 2.65f;
  const float bh = fs * 1.95f;
  ImGui::PushStyleColor(ImGuiCol_ChildBg, p.chrome);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(fs * 0.55f, (h - bh) * 0.5f));
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(4 * sc, 0));
  ImGui::BeginChild("toolbar", ImVec2(0, h), ImGuiChildFlags_AlwaysUseWindowPadding,
                    ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
  {
    const ImVec2 wp = ImGui::GetWindowPos();
    ImGui::GetWindowDrawList()->AddLine(ImVec2(wp.x, wp.y + h - 1), ImVec2(wp.x + ImGui::GetWindowWidth(), wp.y + h - 1),
                                        ImGui::GetColorU32(p.card_border));
  }

  const bool active = Running();
  ImGui::BeginDisabled(active || !carla_connected_ || !busy_.empty());
  if (ui::ToolButton(ICON_FA_PLAY, "运行", p.success, "开始仿真 (F5)", bh, true)) StartRun();
  ImGui::EndDisabled();
  ImGui::SameLine();
  if (run_state_ == "paused") {
    if (ui::ToolButton(ICON_FA_PLAY, "继续", p.success, "继续 (F5)", bh, true)) RunCommand("cosim_resume");
  } else {
    ImGui::BeginDisabled(run_state_ != "running");
    if (ui::ToolButton(ICON_FA_PAUSE, "暂停", p.warning, "暂停 (F6)", bh)) RunCommand("cosim_pause");
    ImGui::EndDisabled();
  }
  ImGui::SameLine();
  ImGui::BeginDisabled(run_state_ != "paused");
  if (ui::ToolButton(ICON_FA_FORWARD_STEP, "单步", p.accent, "暂停时前进一帧 (F10)", bh)) RunCommand("cosim_step");
  ImGui::EndDisabled();
  ImGui::SameLine();
  ImGui::BeginDisabled(!active);
  if (ui::ToolButton(ICON_FA_STOP, "停止", p.danger, "停止仿真，主车停住 (Shift+F5)", bh, true)) RunCommand("cosim_stop");
  ImGui::EndDisabled();
  ui::ToolSeparator(bh);
  ImGui::BeginDisabled(!be_.Connected() || !busy_.empty() || active);
  if (ui::ToolButton(ICON_FA_PLUG, carla_connected_ ? "重连" : "连接", p.accent, "连接 CARLA 服务器", bh)) ConnectCarla();
  ImGui::EndDisabled();
  ImGui::SameLine();
  // "*": changes that are not in the config file yet.
  const bool dirty = ConfigDirty();
  if (ui::ToolButton(ICON_FA_FLOPPY_DISK, dirty ? "保存*" : "保存", dirty ? p.warning : p.text_dim, "保存当前配置 (Ctrl+S)", bh))
    SaveConfig(cfg_path_.empty() ? std::string("cosim_config.json") : cfg_path_);
  ImGui::SameLine();
  if (ui::ToolButton(plot_only_ ? ICON_FA_VIDEO : ICON_FA_CHART_AREA, plot_only_ ? "恢复画面" : "纯曲线", p.accent,
                     plot_only_ ? "退出纯曲线模式，恢复 3D 视口画面 (F9)" : "隐藏并暂停 3D 画面，曲线工作台铺满中央区域 (F9)", bh,
                     plot_only_)) {
    SetPlotOnly(!plot_only_);
  }
  ui::RecordTarget("toolbar:plot_only");
  ui::ToolSeparator(bh);

  // Workflow tabs: jump straight to the page of each step ("场景": what the
  // control algorithm gets, like the dock's 场景 tab).
  struct T { const char* label; int panel; };
  static const T kTabs[] = {{"地图", kPanelWorld}, {"车辆", kPanelVehicle}, {"传感器", kPanelRig}, {"驾驶", kPanelDrive},
                            {"CarSim", kPanelCoSim}, {"场景", kPanelScene}, {"采集", kPanelCollect}};
  // Mock CarSim is a toy model: say so where the run is watched, not only on its page.
  const bool mock = cfg_.contains("carsim") && cfg_["carsim"].value("mock", false) && cfg_.contains("drive") &&
                    cfg_["drive"].value("dynamics", std::string("cosim")) == "cosim";
  const char* kMock = "模拟 CarSim";
  const float mock_tw = ImGui::GetFont()->CalcTextSizeA(fs * 0.82f, 1e9f, 0, kMock).x;
  // The backend (CARLA, the control algorithm) runs on a server: say so too.
  const bool remote = Remote();
  const char* kRemote = "远程";
  const float remote_tw = ImGui::GetFont()->CalcTextSizeA(fs * 0.82f, 1e9f, 0, kRemote).x;
  const float theme_gap = fs * 0.45f;
  const float theme_w = bh + theme_gap;
  const float box_w = fs * 29.5f + (mock ? mock_tw + fs * 1.6f : 0.0f) + (remote ? remote_tw + fs * 1.6f : 0.0f);
  const float right = ImGui::GetWindowContentRegionMax().x;
  const float clock_right = right - theme_w;
  // Narrow windows (1280 px): tighter tabs, so the readout box on the right keeps its room.
  float labels_w = 0;
  for (const T& t : kTabs) labels_w += ImGui::CalcTextSize(t.label).x + ImGui::GetStyle().ItemSpacing.x;
  const float room = clock_right - ImGui::GetCursorPosX() - fs - box_w;
  const float tab_pad = std::max(fs * 0.28f, std::min(fs * 0.72f, (room - labels_w) / (2.0f * IM_ARRAYSIZE(kTabs))));
  for (int i = 0; i < IM_ARRAYSIZE(kTabs); ++i) {
    if (i) ImGui::SameLine();
    ImGui::BeginDisabled(!PageEnabled(kTabs[i].panel));
    if (ToolTab(kTabs[i].label, panel_ == kTabs[i].panel, bh, tab_pad)) {
      panel_ = kTabs[i].panel;
      monitor_open_ = true;
    }
    ImGui::EndDisabled();
  }

  // Right: simulation clock, like an instrument panel, plus a 1-click theme switch.
  const bool have = !last_tel_.empty() && Running();
  ImFont* mono = ui::GetFonts().mono ? ui::GetFonts().mono : ImGui::GetFont();
  ImGui::SameLine(std::max(ImGui::GetCursorPosX() + fs * 0.7f, clock_right - box_w));
  const ImVec2 bp = ImGui::GetCursorScreenPos();
  const float bw = std::max(fs * 10.0f, ImGui::GetWindowPos().x + clock_right - bp.x);
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float brad = 6.0f * sc;
  dl->AddRectFilled(bp, ImVec2(bp.x + bw, bp.y + bh), ImGui::GetColorU32(p.field), brad);
  dl->AddRect(bp, ImVec2(bp.x + bw, bp.y + bh), ImGui::GetColorU32(p.card_border), brad);
  const ImVec4 st_col = run_state_ == "running" ? p.success : run_state_ == "paused" ? p.warning
                      : run_state_ == "error" ? p.danger : p.text_dim;
  const char* st = run_state_ == "running" ? "运行中" : run_state_ == "paused" ? "已暂停"
                 : run_state_ == "finished" ? "已完成" : run_state_ == "error" ? "出错" : "空闲";
  const float cy = bp.y + bh * 0.5f;
  const bool blink = run_state_ != "running" || (frame_ / 30) % 2 == 0;
  if (run_state_ == "running") {
    dl->AddCircleFilled(ImVec2(bp.x + fs * 0.85f, cy), fs * 0.44f,
                        ImGui::GetColorU32(ui::WithAlpha(st_col, blink ? 0.22f : 0.08f)));
  }
  dl->AddCircleFilled(ImVec2(bp.x + fs * 0.85f, cy), fs * 0.24f, ImGui::GetColorU32(ui::WithAlpha(st_col, blink ? 1.0f : 0.40f)));
  dl->AddText(ImVec2(bp.x + fs * 1.38f, cy - fs * 0.5f), ImGui::GetColorU32(st_col), st);
  // Fixed-width fields: caption on the left, value right-aligned, unit after it.
  float x = bp.x + fs * 5.2f;
  auto field = [&](const char* label, const std::string& value, const char* unit, float w) {
    const float ls = fs * 0.82f;
    dl->AddLine(ImVec2(x - fs * 0.5f, bp.y + bh * 0.22f), ImVec2(x - fs * 0.5f, bp.y + bh * 0.78f), ImGui::GetColorU32(p.card_border));
    dl->AddText(ImGui::GetFont(), ls, ImVec2(x, cy - ls * 0.5f), ImGui::GetColorU32(p.text_dim), label);
    const float uw = ImGui::GetFont()->CalcTextSizeA(ls, 1e9f, 0, unit).x;
    const float vw = mono->CalcTextSizeA(mono->FontSize, 1e9f, 0, value.c_str()).x;
    const float right_x = x + w - fs * 0.9f;
    dl->AddText(mono, mono->FontSize, ImVec2(right_x - uw - fs * 0.3f - vw, cy - mono->FontSize * 0.5f),
                ImGui::GetColorU32(have ? p.text : p.text_dim), value.c_str());
    dl->AddText(ImGui::GetFont(), ls, ImVec2(right_x - uw, cy - ls * 0.5f), ImGui::GetColorU32(p.text_dim), unit);
    x += w;
  };
  const int nf = last_tel_.value("n_frames", 0);
  // The run ends at the set duration or, with real CarSim, at the .sim's
  // t_stop, whichever comes first.
  const double t_end = run_info_.value("mock", true) ? 0.0 : run_info_.value("t_stop", 0.0);
  double dur = nf > 0 ? nf * run_info_.value("frame_dt", cfg_["sync"].value("frame_dt", 0.02)) : 0.0;
  if (t_end > 0) dur = dur > 0 ? std::min(dur, t_end) : t_end;
  field("时间", have ? Fmt("%.2f", last_tel_.value("t", 0.0)) : std::string("-"), "s", fs * 8.0f);
  field("车速", have ? Fmt("%.1f", last_tel_.value("speed_kmh", 0.0)) : std::string("-"), "km/h", fs * 9.0f);
  field("实时", have ? Fmt("%.2f", last_tel_.value("rt_factor", 0.0)) : std::string("-"), "x", fs * 6.8f);
  // Tags after the readouts: capsule-rounded tinted frame, a tooltip on hover.
  auto tag = [&](const char* id, const char* text, float tw, const ImVec4& col, const char* tip) {
    const float ls = fs * 0.82f;
    const ImVec2 a(x - fs * 0.1f, cy - ls * 0.5f - fs * 0.22f), b(a.x + tw + fs, cy + ls * 0.5f + fs * 0.22f);
    const float tr = (b.y - a.y) * 0.5f;
    dl->AddRectFilled(a, b, ImGui::GetColorU32(ui::WithAlpha(col, ui::IsDark() ? 0.16f : 0.11f)), tr);
    dl->AddRect(a, b, ImGui::GetColorU32(ui::WithAlpha(col, 0.52f)), tr);
    dl->AddText(ImGui::GetFont(), ls, ImVec2(a.x + fs * 0.5f, cy - ls * 0.5f), ImGui::GetColorU32(col), text);
    ui::RecordTarget(id, a, b);
    if (ImGui::IsMouseHoveringRect(a, b)) ImGui::SetTooltip("%s", tip);
    x += tw + fs * 1.6f;
  };
  if (mock)
    tag("toolbar:mock", kMock, mock_tw, p.warning, "用的是内置的简单车辆模型，不是 CarSim。在“CarSim 动力学”页取消“模拟 CarSim”即用真实 CarSim");
  if (remote)
    tag("toolbar:remote", kRemote, remote_tw, p.accent,
        "后端、CARLA 和你的控制算法在云端服务器上运行，界面经 SSH 隧道连接；真实 CarSim 在这台电脑上的 CarSim 服务里运行");
  if (have && dur > 0) {
    const float frac = static_cast<float>(std::min(1.0, last_tel_.value("t", 0.0) / dur));
    dl->AddRectFilled(ImVec2(bp.x + 2, bp.y + bh - 3.0f * sc), ImVec2(bp.x + 2 + (bw - 4) * frac, bp.y + bh - 1),
                      ImGui::GetColorU32(p.accent), 1.5f * sc);
  }
  ImGui::Dummy(ImVec2(bw, bh));

  // 1-click Dark / Light theme toggle button.
  ImGui::SameLine(0, theme_gap);
  const ImVec2 tp = ImGui::GetCursorScreenPos();
  if (ImGui::InvisibleButton("##theme_toggle", ImVec2(bh, bh))) {
    dark_ = !dark_;
    theme_changed_ = true;
    SavePrefs();
  }
  ui::RecordTarget("toolbar:theme");
  const bool thov = ImGui::IsItemHovered();
  const bool tact = ImGui::IsItemActive();
  const ImVec2 te(tp.x + bh, tp.y + bh);
  dl->AddRectFilled(tp, te, ImGui::GetColorU32(tact ? ImGuiCol_ButtonActive : thov ? ImGuiCol_ButtonHovered : ImGuiCol_FrameBg), brad);
  dl->AddRect(tp, te, ImGui::GetColorU32(thov ? ui::WithAlpha(p.accent, 0.55f) : p.card_border), brad);
  const char* ticon = dark_ ? ICON_FA_SUN : ICON_FA_MOON;
  const ImVec2 tis = ImGui::CalcTextSize(ticon);
  dl->AddText(ImVec2(tp.x + (bh - tis.x) * 0.5f, tp.y + (bh - tis.y) * 0.5f),
              ImGui::GetColorU32(dark_ ? p.warning : p.accent), ticon);
  if (thov) ImGui::SetTooltip("%s", dark_ ? "切换为浅色主题" : "切换为深色主题");

  ImGui::EndChild();
  ImGui::PopStyleVar(2);
  ImGui::PopStyleColor();
}

// --------------------------------------------------------------------------
// The config pages are for preparing a run (controller, .sim, exports, rig,
// collection) and need only the backend's defaults; 数据浏览 reads the files
// through the backend; the rest act on the CARLA world.
bool App::PageEnabled(int panel) const {
  switch (panel) {
    case kPanelConnect: return true;
    case kPanelRig: case kPanelDrive: case kPanelCoSim: case kPanelScene: case kPanelTestScene: case kPanelCollect: case kPanelBatch:
      return cfg_defaults_.is_object() || carla_connected_;
    case kPanelDataset: case kPanelRuns: return be_.Connected();
    default: return carla_connected_;
  }
}

void App::DrawNav() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const float sc = ui::Scale();
  const float row_h = fs * 1.92f;
  const float grp_h = fs * 1.80f;
  const float pad_x = fs * 0.38f;
  const float rad = 5.0f * sc;
  ImDrawList* dl = ImGui::GetWindowDrawList();
  ImFont* bold = ui::GetFonts().bold ? ui::GetFonts().bold : ImGui::GetFont();
  const bool cosim = cfg_.contains("drive") && cfg_["drive"].value("dynamics", std::string("cosim")) == "cosim";
  auto badge = [&](int panel) -> std::string {
    switch (panel) {
      case kPanelConnect: return carla_connected_ ? "已连接" : "未连接";
      case kPanelWorld: return carla_connected_ ? ShortName(world_.value("map", std::string())) : "";
      case kPanelVehicle: return cfg_.contains("carla") ? ShortName(cfg_["carla"].value("vehicle", std::string())) : "";
      case kPanelRig: return Fmt("%d", static_cast<int>(RigSensors().size()));
      case kPanelDrive: return cosim ? "CarSim" : "CARLA";
      case kPanelCoSim:
        if (!cosim || !cfg_.contains("carsim")) return "";
        return cfg_["carsim"].value("mock", false) ? "模拟" : cfg_["carsim"].value("chrono", false) ? "Chrono" : "";
      case kPanelScene: {
        const std::string c = cfg_.contains("scene") ? cfg_["scene"].value("collision", std::string("log")) : "";
        return c == "stop" ? "撞停" : c == "log" ? "记录" : c == "off" ? "" : "";
      }
      case kPanelCollect: return cfg_.contains("collect") && cfg_["collect"].value("enabled", false) ? "开" : "关";
      case kPanelTestScene: {
        const json sc_cfg = cfg_.value("scenario", json::object());
        const size_t n = sc_cfg.value("closures", json::array()).size() + sc_cfg.value("actors", json::array()).size();
        return sc_cfg.value("enabled", false) && n ? Fmt("%d 个", static_cast<int>(n)) : "关";
      }
      case kPanelRecorder: return recording_ ? "REC" : "";
      case kPanelRuns: return runs_sel_.empty() ? "" : Fmt("%d 次", static_cast<int>(runs_sel_.size()));
      case kPanelBatch: return batch_running_ ? Fmt("%d/%d", batch_i_ + 1, static_cast<int>(batch_items_.size())) : "";
      case kPanelView: return view_on_ ? "开" : "";
      default: return "";
    }
  };
  ImGui::Dummy(ImVec2(0, 3 * sc));
  int gi = 0;
  for (const auto& g : Nav()) {
    if (gi > 0) ImGui::Dummy(ImVec2(0, 3 * sc));
    bool& collapsed = nav_collapsed_[gi++];
    ImGui::PushID(g.caption);
    ImVec2 pos = ImGui::GetCursorScreenPos();
    const float w = ImGui::GetContentRegionAvail().x;
    if (ImGui::InvisibleButton("##grp", ImVec2(w, grp_h))) collapsed = !collapsed;
    if (ImGui::IsItemHovered())
      dl->AddRectFilled(ImVec2(pos.x + pad_x, pos.y + 1), ImVec2(pos.x + w - pad_x, pos.y + grp_h - 1),
                        ImGui::GetColorU32(ui::WithAlpha(p.text, ui::IsDark() ? 0.045f : 0.035f)), rad);
    const float ty = pos.y + (grp_h - fs) * 0.5f;
    dl->AddText(ImGui::GetFont(), fs * 0.70f, ImVec2(pos.x + fs * 0.7f, ty + fs * 0.15f), ImGui::GetColorU32(p.text_dim),
                collapsed ? ICON_FA_CHEVRON_RIGHT : ICON_FA_CHEVRON_DOWN);
    dl->AddText(ImVec2(pos.x + fs * 1.55f, ty), ImGui::GetColorU32(p.text_dim), g.icon);
    dl->AddText(bold, fs * 0.94f, ImVec2(pos.x + fs * 3.0f, ty + fs * 0.03f), ImGui::GetColorU32(p.text_dim), g.caption);
    if (!collapsed) {
      for (const auto& it : g.items) {
        const bool disabled = !PageEnabled(it.panel);
        const bool sel = panel_ == it.panel;
        ImGui::PushID(it.panel);
        pos = ImGui::GetCursorScreenPos();
        ImGui::BeginDisabled(disabled);
        if (ImGui::InvisibleButton("##nav", ImVec2(w, row_h))) {
          panel_ = it.panel;
          monitor_open_ = true;
        }
        ui::RecordTarget(std::string("nav:") + it.name);
        const bool hov = ImGui::IsItemHovered();
        ImGui::EndDisabled();
        const ImVec2 pill_a(pos.x + pad_x, pos.y + 1.5f * sc);
        const ImVec2 pill_b(pos.x + w - pad_x, pos.y + row_h - 1.5f * sc);
        if (sel) {
          dl->AddRectFilled(pill_a, pill_b, ImGui::GetColorU32(ui::WithAlpha(p.accent, ui::IsDark() ? 0.22f : 0.12f)), rad);
          dl->AddRectFilled(ImVec2(pill_a.x + 1.0f, pill_a.y + 4.0f * sc),
                            ImVec2(pill_a.x + 1.0f + 3.0f * sc, pill_b.y - 4.0f * sc),
                            ImGui::GetColorU32(p.accent), 1.5f * sc);
        } else if (hov && !disabled) {
          dl->AddRectFilled(pill_a, pill_b, ImGui::GetColorU32(ui::WithAlpha(p.text, ui::IsDark() ? 0.055f : 0.045f)), rad);
        }
        dl->AddLine(ImVec2(pos.x + fs * 1.85f, pos.y), ImVec2(pos.x + fs * 1.85f, pos.y + row_h),
                    ImGui::GetColorU32(ui::WithAlpha(p.text_dim, 0.18f)));
        const float iy = pos.y + (row_h - fs) * 0.5f;
        dl->AddText(ImVec2(pos.x + fs * 2.5f, iy),
                    ImGui::GetColorU32(disabled ? ui::WithAlpha(p.text_dim, 0.45f) : (sel ? p.accent : p.text_dim)), it.icon);
        dl->AddText(sel ? bold : ImGui::GetFont(), fs, ImVec2(pos.x + fs * 3.95f, iy),
                    ImGui::GetColorU32(disabled ? ui::WithAlpha(p.text_dim, 0.55f) : p.text), it.name);
        const std::string b = badge(it.panel);
        if (!b.empty() && !disabled) {
          const float bs = fs * 0.78f;
          const float btw = ImGui::GetFont()->CalcTextSizeA(bs, 1e9f, 0, b.c_str()).x;
          const float bpad_x = fs * 0.42f;
          const float chip_w = btw + bpad_x * 2.0f;
          const float chip_h = bs + fs * 0.34f;
          const float nx = pos.x + fs * 3.95f + ImGui::CalcTextSize(it.name).x + fs * 0.45f;
          const float bx = std::max(nx, pos.x + w - pad_x - chip_w - fs * 0.28f);
          if (bx + chip_w < pos.x + w - pad_x + 1.0f) {
            const ImVec4 bc = it.panel == kPanelConnect ? (carla_connected_ ? p.success : p.danger)
                            : it.panel == kPanelRecorder ? p.danger
                            : it.panel == kPanelCoSim ? p.warning
                            : (it.panel == kPanelCollect && b == "开") || (it.panel == kPanelView && b == "开") ? p.success
                            : it.panel == kPanelBatch ? p.accent
                            : p.text_dim;
            const ImVec2 ca(bx, pos.y + (row_h - chip_h) * 0.5f);
            const ImVec2 cb(bx + chip_w, ca.y + chip_h);
            const float cr = chip_h * 0.5f;
            dl->AddRectFilled(ca, cb, ImGui::GetColorU32(ui::WithAlpha(bc, ui::IsDark() ? 0.14f : 0.10f)), cr);
            dl->AddRect(ca, cb, ImGui::GetColorU32(ui::WithAlpha(bc, ui::IsDark() ? 0.34f : 0.28f)), cr);
            dl->AddText(ImGui::GetFont(), bs, ImVec2(ca.x + bpad_x, ca.y + (chip_h - bs) * 0.5f),
                        ImGui::GetColorU32(bc), b.c_str());
          }
        }
        ImGui::PopID();
      }
    }
    ImGui::PopID();
  }
}

// --------------------------------------------------------------------------
void App::DrawProperties() {
  const float fs = ImGui::GetFontSize();
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(fs * 0.8f, fs * 0.6f));
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(7 * ui::Scale(), 6 * ui::Scale()));
  ImGui::BeginChild("props_body", ImVec2(0, 0), ImGuiChildFlags_AlwaysUseWindowPadding);
  for (const auto& g : Nav())
    for (const auto& it : g.items)
      if (it.panel == panel_) ui::PageHeader(g.caption, it.icon, it.name, it.desc);
  switch (panel_) {
    case kPanelConnect: DrawPanelConnect(); break;
    case kPanelWorld: DrawPanelWorld(); break;
    case kPanelTraffic: DrawPanelTraffic(); break;
    case kPanelActors: DrawPanelActors(); break;
    case kPanelVehicle: DrawPanelVehicle(); break;
    case kPanelRig: DrawPanelRig(); break;
    case kPanelDrive: DrawPanelDrive(); break;
    case kPanelScene: DrawPanelScene(); break;
    case kPanelTestScene: DrawPanelTestScene(); break;
    case kPanelCoSim: DrawPanelCoSim(); break;
    case kPanelCollect: DrawPanelCollect(); break;
    case kPanelRecorder: DrawPanelRecorder(); break;
    case kPanelView: DrawPanelView(); break;
    case kPanelDataset: DrawPanelDataset(); break;
    case kPanelRuns: DrawPanelRuns(); break;
    case kPanelBatch: DrawPanelBatch(); break;
    default: break;
  }
  if (props_scroll_end_) {
    ImGui::SetScrollHereY(1.0f);
    props_scroll_end_ = false;
  }
  ImGui::EndChild();
  ImGui::PopStyleVar(2);
}

// --------------------------------------------------------------------------
void App::DrawStatusBar() {
  const ui::Palette& p = ui::Colors();
  const bool running = run_state_ == "running";
  // Like an IDE in debug mode: the status bar turns accent-coloured while a run is active.
  const ImVec4 bg = running ? ui::WithAlpha(p.accent, 0.9f) : p.chrome;
  const ImVec4 dim = running ? ImVec4(1, 1, 1, 0.85f) : p.text_dim;
  ImGui::PushStyleColor(ImGuiCol_ChildBg, bg);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(ImGui::GetFontSize() * 0.6f, 1));
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(6, 0));
  ImGui::BeginChild("status", ImVec2(0, 0), ImGuiChildFlags_AlwaysUseWindowPadding, ImGuiWindowFlags_NoScrollbar);
  {
    const ImVec2 wp = ImGui::GetWindowPos();
    ImGui::GetWindowDrawList()->AddLine(wp, ImVec2(wp.x + ImGui::GetWindowWidth(), wp.y), ImGui::GetColorU32(p.card_border));
  }
  ImGui::AlignTextToFramePadding();
  auto sep = [&]() {
    ImGui::SameLine(0, 10);
    const ImVec2 q = ImGui::GetCursorScreenPos();
    const float h = ImGui::GetFrameHeight();
    ImGui::GetWindowDrawList()->AddLine(ImVec2(q.x, q.y + h * 0.25f), ImVec2(q.x, q.y + h * 0.75f),
                                        ImGui::GetColorU32(ui::WithAlpha(dim, 0.35f)));
    ImGui::Dummy(ImVec2(1, h));
    ImGui::SameLine(0, 10);
  };
  const bool be = be_.Connected();
  ui::StatusDot(be ? p.success : (plat::IsAlive(backend_proc_) || Remote() ? p.warning : p.danger));
  ImGui::SameLine(0, 2);
  ImGui::TextColored(dim, "后端 %s", be ? "已连接" : Remote() ? "连接中" : (plat::IsAlive(backend_proc_) ? "启动中" : "未运行"));
  sep();
  ui::StatusDot(carla_connected_ ? p.success : p.danger);
  ImGui::SameLine(0, 2);
  if (carla_connected_)
    ImGui::TextColored(dim, "CARLA %s  ·  %s", server_info_.value("server_version", std::string()).c_str(),
                       world_.value("map", std::string()).c_str());
  else
    ImGui::TextColored(dim, "CARLA 未连接");
  if (world_.value("ego_id", 0)) {
    sep();
    ImGui::TextColored(dim, "%s 主车 #%d", ICON_FA_CAR, world_.value("ego_id", 0));
  }
  if (disk_.contains("free_gb") && disk_["free_gb"].is_number()) {  // null: that drive does not exist
    sep();
    const double free_gb = disk_["free_gb"].get<double>();
    ImGui::TextColored(free_gb < 20 && !running ? p.warning : dim, "%s 磁盘剩余 %.0f GB", ICON_FA_HARD_DRIVE, free_gb);
  }
  if (!busy_.empty()) {
    sep();
    const char* spin = "|/-\\";
    ImGui::TextColored(running ? dim : p.warning, "%c %s", spin[(frame_ / 8) % 4], busy_.c_str());
  }
  const float right = ImGui::GetWindowContentRegionMax().x;
  ImGui::SameLine(right - ImGui::GetFontSize() * 9.0f);
  std::string label = log_errors_ ? Fmt(ICON_FA_TRIANGLE_EXCLAMATION " %d 个错误", log_errors_) : std::string(ICON_FA_TERMINAL " 输出");
  ImGui::PushStyleColor(ImGuiCol_Text, log_errors_ ? (running ? ImVec4(1, 1, 1, 1) : p.danger) : dim);
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
  ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0, 0, 0, 0));
  if (ImGui::SmallButton(label.c_str())) {
    log_open_ = true;
    dock_tab_select_ = 2;
    log_errors_ = 0;
  }
  ImGui::PopStyleColor(3);
  ImGui::SameLine();
  ImGui::TextColored(dim, "%.0f fps", ImGui::GetIO().Framerate);
  ImGui::EndChild();
  ImGui::PopStyleVar(2);
  ImGui::PopStyleColor();
}
