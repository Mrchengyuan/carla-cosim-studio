// --tour and --hero: scripted walk through every panel, driving real mouse
// events and saving screenshots for automated GUI verification.
#include "imgui_internal.h"
#include "app.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>

#include "imgui.h"
#include "ui_kit.h"

#if defined(_WIN32)
#include <windows.h>
#endif
#include <GLFW/glfw3.h>

namespace fs = std::filesystem;
using appui::Fmt;

namespace {
// The tour's made-up runs: CarSim exports (Vx, Vy at the front axle, AVz, Steer_L1, Steer_R1 in km/h, deg,
// deg/s) of a slow cornering of KMPPI's 3DOF model with both tire scales 1.0 (the Chrono BMW's m, a, b):
// what 车辆参数辨识 should find again.
std::string TourCornering(double t, int k) {
  const double m = 1910.0, a = 1.371, b = 1.386, L = a + b, vx = 20.0, B = 19.4, C = 1.3, E = -1.0;
  const double D = 0.95 * m * 9.81 / 4.0;
  auto pac = [&](double al) { const double Ba = B * al; return D * std::sin(C * std::atan(Ba - E * (Ba - std::atan(Ba)))); };
  auto inv = [&](double f) {  // the slip angle of a wheel force (bisection, below the peak)
    double lo = -0.15, hi = 0.15;
    for (int i = 0; i < 60; ++i) { const double mid = 0.5 * (lo + hi); (pac(mid) < f ? lo : hi) = mid; }
    return 0.5 * (lo + hi);
  };
  const double r = 0.12 + (0.06 + 0.02 * k) * std::sin(0.3 * t);
  const double ar = inv(m * vx * r * a / L / 2.0);
  const double vy = b * r - vx * std::tan(ar);
  double delta = 0.0;
  for (int i = 0; i < 4; ++i) delta = inv(m * vx * r * b / (L * std::cos(delta)) / 2.0) + std::atan2(vy + a * r, vx);
  const double deg = 180.0 / 3.14159265358979323846;
  return Fmt("%.6f,%.6f,%.6f,%.6f,%.6f", vx * 3.6, (vy + a * r) * 3.6, r * deg, delta * deg, delta * deg);
}
}  // namespace

void App::BuildTour() {
  fs::create_directories(fs::u8path(tour_dir_));
  auto idle = [this] { return busy_.empty() && be_.PendingCount() == 0; };
  const std::string ds = (fs::u8path(tour_dir_) / "tour_dataset").u8string();
  const fs::path dir = fs::absolute(fs::u8path(tour_dir_));  // the backend resolves relative paths in its own folder
  const std::string cfg_file = (dir / "tour_config.json").u8string(), bad_ctrl = (dir / "tour_bad_controller.py").u8string();
  const std::string print_ctrl = (dir / "tour_print_controller.py").u8string();
  static const std::string kPrinted = "tour: control() 第 3 次调用";
  auto printed = [this] {  // the last line of the algorithm's own output is the one the tour controller printed
    const auto l = std::find_if(log_.rbegin(), log_.rend(), [](const LogLine& x) { return x.level == "algo"; });
    return l != log_.rend() && l->text == kPrinted;
  };
  tour_ = new std::vector<TourStep>{
      // (Remote prefs: the backend on the server, started there; through a tunnel it is there once it answers.)
      {kPanelConnect, [this] { ConnectBackend(); }, [this] { return be_.Connected() && (hello_ok_ || !Remote()); }, ""},
      {kPanelConnect, [this] { ConnectCarla(); }, [this, idle] { return carla_connected_ && idle(); }, "01_connect"},
      {kPanelWorld, [] {}, idle, "02_world"},
      // 固定世界: 记下当前世界 by a click fills the config's world block from this world; then as it was.
      {kPanelWorld, [this] { tour_kept_["world"] = cfg_["world"]; click_target_ = "world:capture"; }, [this] {
         return click_target_.empty() && cfg_["world"].value("fixed", false) &&
                cfg_["world"].value("map", std::string()) == world_.value("map", std::string()) &&
                cfg_["world"].value("weather", json::object()) == world_.value("weather", json::object());
       }, "02b_world_fixed"},
      {kPanelWorld, [this] { cfg_["world"] = tour_kept_["world"]; }, [this] { return cfg_["world"] == tour_kept_["world"]; }, ""},
      {kPanelVehicle, [this] { FetchVehicleSpecs(false); }, idle, ""},
      {kPanelVehicle, [this] {
         for (size_t i = 0; i < vehicles_.size(); ++i)
           if (vehicles_[i]["id"] == "vehicle.tesla.model3") vehicle_sel_ = static_cast<int>(i);
         cfg_["carla"]["spawn_index"] = 3;
         SpawnEgo();
       }, [this, idle] { return idle() && world_.value("ego_id", 0) != 0; }, ""},
      {kPanelVehicle, [this] { SetSpectator("follow"); }, idle, "03_vehicle"},
      {kPanelRig, [this] { LoadRigPreset("nuscenes"); }, [this, idle] { return idle() && RigSensors().size() == 12; }, ""},
      {kPanelRig, [this] { rig_sel_ = 0; }, idle, "04_rig_nuscenes"},
      {kPanelView, [this] { view_mode_ = "wheel"; view_res_ = 2; StartView(); },
       [this, idle] { return idle() && view_frames_ > 5; }, "05_view_wheel"},
      // Multi-view, driven by real clicks: 2x2, change a pane's source, 1+3, back to single.
      {kPanelView, [this] { click_target_ = "layout:2"; },
       [this, idle] { return idle() && view_layout_ == 2 && panes_[1].frames > 3 && panes_[2].frames > 3 && panes_[3].frames > 3; },
       "05b_multiview_2x2"},
      {kPanelView, [this] { click_target_ = "pane:1"; }, [] { return true; }, ""},
      {kPanelView, [this] { click_target_ = "src:radar"; },
       [this, idle] { return idle() && panes_[1].source == "radar" && panes_[1].frames > 3; }, ""},
      {kPanelView, [this] { click_target_ = "layout:1"; },
       [this, idle] { return idle() && view_layout_ == 1 && panes_[3].frames > 3; }, "05c_multiview_1p3"},
      {kPanelView, [this] { click_target_ = "layout:0"; }, [this, idle] { return idle() && view_layout_ == 0; }, ""},
      // A rig camera picked on this page: its mount goes out in CarSim's vehicle frame (RigMount).
      {kPanelView, [this] { click_target_ = "combo:rigcam"; }, [] { return ui::TargetShown("combo:rigcam:cam_front_left"); }, ""},
      {kPanelView, [this] { click_target_ = "combo:rigcam:cam_front_left"; }, [this, idle] {
         return idle() && view_rig_sensor_ == "cam_front_left" && view_rig_mount_.is_object() &&
                view_rig_mount_.value("frame", std::string()) == "carsim" && view_rig_mount_.contains("ref") &&
                views_pending_ == 0 && view_frames_ > 3;
       }, "05d_rig_camera"},
      {kPanelView, [this] { click_target_ = "view:wheel"; },
       [this, idle] { return idle() && view_rig_sensor_.empty() && view_mode_ == "wheel" && views_pending_ == 0 && view_frames_ > 3; }, ""},
      // The six directions: the four new ones by clicks on the viewport's bar, pictures of each.
      {kPanelView, [this] { click_target_ = "view:front"; },
       [this, idle] { return idle() && view_mode_ == "front" && views_pending_ == 0 && view_frames_ > 3; }, "05e_view_front"},
      {kPanelView, [this] { click_target_ = "view:left"; },
       [this, idle] { return idle() && view_mode_ == "left" && views_pending_ == 0 && view_frames_ > 3; }, "05f_view_left"},
      {kPanelView, [this] { click_target_ = "view:right"; },
       [this, idle] { return idle() && view_mode_ == "right" && views_pending_ == 0 && view_frames_ > 3; }, "05g_view_right"},
      {kPanelView, [this] { click_target_ = "view:iso"; },
       [this, idle] { return idle() && view_mode_ == "iso" && views_pending_ == 0 && view_frames_ > 3; }, "05h_view_iso"},
      {kPanelView, [this] { click_target_ = "view:wheel"; },
       [this, idle] { return idle() && view_mode_ == "wheel" && views_pending_ == 0 && view_frames_ > 3; }, ""},
      // The Chrono BMW in place of CarSim, by clicks: ticking it unticks 模拟 CarSim and shows its speed; back.
      {kPanelCoSim, [this] { tour_kept_["carsim"] = cfg_["carsim"]; cfg_["carsim"]["mock"] = true; cfg_["carsim"]["chrono"] = false; },
       [] { return ui::TargetShown("cosim:chrono"); }, ""},
      {kPanelCoSim, [this] { click_target_ = "cosim:chrono"; }, [this] {
         return click_target_.empty() && cfg_["carsim"].value("chrono", false) && !cfg_["carsim"].value("mock", true) &&
                ui::TargetShown("cosim:chrono_speed");
       }, "08e_chrono"},
      {kPanelCoSim, [this] { click_target_ = "cosim:mock"; }, [this] {
         return click_target_.empty() && cfg_["carsim"].value("mock", false) && !cfg_["carsim"].value("chrono", true) &&
                !ui::TargetShown("cosim:chrono_speed");
       }, ""},
      {kPanelCoSim, [this] { cfg_["carsim"] = tour_kept_["carsim"]; }, [this] { return cfg_["carsim"] == tour_kept_["carsim"]; }, ""},
      {kPanelTraffic, [this] { traffic_vehicles_ = 12; traffic_walkers_ = 8; SpawnTraffic(); }, idle, "06_traffic"},
      {kPanelDrive, [this] {
         cfg_["drive"]["dynamics"] = "cosim";
         cfg_["drive"]["cosim_driver"] = "custom";
         cfg_["drive"]["target_speed_kmh"] = 35.0;
         cfg_["run"]["controller"]["path"] = "controllers/scene_controller.py";
         cfg_["run"]["controller"]["entry"] = "Controller";
       }, idle, "07_drive"},
      {kPanelScene, [this] { cfg_["scene"]["collision"] = "log"; }, idle, "07b_scene_config"},
      {kPanelScene, [this] {
         // The clicks below tick these: start from unticked whatever the config said.
         for (auto [arr, key] : {std::pair<json*, const char*>{&cfg_["scene"]["objects"], "Speed"},
                                 {&cfg_["scene"]["record"]["objects"], "model"}}) {
           json keep = json::array();
           for (const json& k : *arr) if (k != key) keep.push_back(k);
           *arr = keep;
         }
         click_target_ = "key:objects:Speed";
       }, [this] {
         for (const json& k : cfg_["scene"]["objects"]) if (k == "Speed") return true;
         return false;
       }, ""},
      {kPanelScene, [this] { click_target_ = "rec:objects:model"; }, [this] {
         for (const json& k : cfg_["scene"]["record"]["objects"]) if (k == "model") return true;
         return false;
       }, ""},
      {kPanelCoSim, [this] {
         cfg_["carsim"]["mock"] = true;
         cfg_["sync"]["duration"] = 0.0;  // stopped below with the toolbar button
         cfg_["run"]["log_path"] = "";
       }, idle, "08_cosim_config"},
      // 检查 .sim (the mock here): CarSim started once, what it gives against the page, by a click.
      {kPanelCoSim, [this] { click_target_ = "cosim:simcheck"; }, [this] {
         return click_target_.empty() && !simcheck_pending_ && simcheck_.value("ok", false) &&
                ui::TargetShown("cosim:simcheck_result");
       }, "08g_simcheck"},
      // “浏览…” for the .sim and the python_carsim_env folder (the system dialog answers with a test path);
      // an empty python_carsim_env folder is found from the .sim's folder.
      {kPanelCoSim, [this] {
         tour_kept_["carsim"] = cfg_["carsim"];
         const fs::path dir = fs::u8path(tour_dir_) / "tour_carsim_env";
         fs::create_directories(dir / "sim");
         std::ofstream(dir / "carsim_env.py") << "# tour\n";
         std::ofstream(dir / "sim" / "simfile.sim") << "VEHICLE_CODE tour\n";
         cfg_["carsim"]["mock"] = false;
         cfg_["carsim"]["repo_path"] = "";
         plat::SetTestPick((dir / "sim" / "simfile.sim").u8string());
         click_target_ = "pick:sim";
       }, [this] {
         return click_target_.empty() && cfg_["carsim"].value("sim_path", std::string()) ==
                (fs::u8path(tour_dir_) / "tour_carsim_env" / "sim" / "simfile.sim").u8string() && ui::TargetShown("cosim:repo_auto");
       }, "08a_repo_auto"},
      {kPanelCoSim, [this] {
         plat::SetTestPick((fs::u8path(tour_dir_) / "tour_carsim_env").u8string());
         click_target_ = "pick:repo";
       }, [this] {
         return click_target_.empty() && cfg_["carsim"].value("repo_path", std::string()) ==
                (fs::u8path(tour_dir_) / "tour_carsim_env").u8string() && !ui::TargetShown("cosim:repo_auto");
       }, ""},
      {kPanelCoSim, [this] {
         plat::SetTestPick("");
         cfg_["carsim"] = tour_kept_["carsim"];
       }, [this] { return cfg_["carsim"] == tour_kept_["carsim"]; }, ""},
      // "默认" asks first: 取消 keeps the config, 恢复默认 resets it (vehicle and spawn point kept); then put it back.
      {kPanelCoSim, [this] { tour_kept_["cfg"] = cfg_; click_target_ = "cfg:default"; },
       [this] { return ui::TargetShown("reset:cancel") && cfg_ == tour_kept_["cfg"]; }, "08b_reset_ask"},
      {kPanelCoSim, [this] { click_target_ = "reset:cancel"; },
       [this, idle] { return idle() && click_target_.empty() && !ui::TargetShown("reset:cancel") && cfg_ == tour_kept_["cfg"]; }, ""},
      {kPanelCoSim, [this] { click_target_ = "cfg:default"; }, [] { return ui::TargetShown("reset:ok"); }, ""},
      {kPanelCoSim, [this] { click_target_ = "reset:ok"; }, [this, idle] {
         return idle() && !ui::TargetShown("reset:ok") && !cfg_["carsim"].value("mock", true) &&
                cfg_["run"]["controller"] == cfg_defaults_["run"]["controller"] &&
                cfg_["carla"]["spawn_index"] == tour_kept_["cfg"]["carla"]["spawn_index"];
       }, "08c_reset_done"},
      {kPanelCoSim, [this] { cfg_ = tour_kept_["cfg"]; }, [this] { return cfg_ == tour_kept_["cfg"] && ui::TargetShown("保存*"); }, ""},
      // Unsaved changes: "保存*" saves (into the tour folder) and loses its "*", a change brings it back and
      // 文件 → 退出 asks; 保存并退出 that cannot save keeps the dialog open, 取消 closes it.
      {kPanelCoSim, [this, cfg_file] {
         tour_kept_["path"] = cfg_path_;
         tour_kept_["last_config"] = prefs_.value("last_config", std::string());
         cfg_path_ = cfg_file;
         click_target_ = "保存*";
       }, [this, cfg_file] {
         return !ConfigDirty() && ui::TargetShown("保存") && !ui::TargetShown("保存*") && fs::exists(fs::u8path(cfg_file));
       }, ""},
      {kPanelCoSim, [this] { click_target_ = "cosim:mock"; },
       [this] { return !cfg_["carsim"].value("mock", true) && ConfigDirty() && ui::TargetShown("保存*"); }, "08d_unsaved"},
      {kPanelCoSim, [this] { click_target_ = "menu:文件"; }, [] { return ui::TargetShown("menu:退出"); }, ""},
      {kPanelCoSim, [this] { if (ConfigDirty()) click_target_ = "menu:退出"; },  // (with nothing to save it quits)
       [this] { return !quit_ && !ui::TargetShown("menu:退出") && ui::TargetShown("quit:cancel"); }, "08e_quit_ask"},
      {kPanelCoSim, [this, dir] { cfg_path_ = (dir / "missing" / "tour_config.json").u8string(); click_target_ = "quit:save"; },
       [this] { return !quit_ && ConfigDirty() && ui::TargetShown("quit:save_failed") && ui::TargetShown("quit:cancel"); },
       "08f_quit_save_failed"},
      {kPanelCoSim, [this] { click_target_ = "quit:cancel"; }, [this] {
         return !quit_ && click_target_.empty() && !ui::TargetShown("quit:cancel") && ConfigDirty() && ui::TargetShown("保存*");
       }, ""},
      {kPanelCoSim, [this] {
         cfg_path_ = tour_kept_["path"].get<std::string>();
         prefs_["last_config"] = tour_kept_["last_config"];
         SavePrefs();
         click_target_ = "cosim:mock";
       }, [this] { return cfg_["carsim"].value("mock", false) && !ConfigDirty() && ui::TargetShown("保存"); }, ""},
      {kPanelCollect, [this, ds] {
         cfg_["collect"]["enabled"] = false;
         cfg_["collect"]["out_dir"] = ds;
       }, idle, "09_collect_config"},
      // Listed now, empty: the session collected below must show up later without 刷新.
      {kPanelDataset, [] {}, [this, idle] { return idle() && ds_sessions_.is_array() && ds_sessions_.empty(); }, ""},
      {kPanelView, [this] {
         view_mode_ = "chase";
         view_res_ = 2;
         view_layout_ = 1;
         panes_[1].source = "semantic";
         panes_[2].source = "lidar";
         panes_[3].source = "depth";
         StartView();
       }, idle, ""},
      // From here the toolbar and viewport are driven by real mouse clicks.
      {kPanelView, [this] { click_target_ = "运行"; },
       [this] { return run_state_ == "running" && last_tel_.value("t", 0.0) > 5.0; }, "10_running_view"},
      {kPanelScene, [this] { click_target_ = "dock:scene"; },
       [this] { return run_state_ == "running" && last_tel_.value("t", 0.0) > 6.0 && last_scene_.is_object(); }, "10b_running_scene"},
      {kPanelScene, [this] { click_target_ = "scene:moving_only"; },
       [this] { return scene_moving_only_ && last_tel_.value("t", 0.0) > 6.5; }, "10c_scene_moving_only"},
      {kPanelScene, [this] { click_target_ = "dock:vstate"; },
       [this] { return Running() && click_target_.empty() && ui::TargetShown("vstate:pose"); }, "10d_vehicle_state"},
      {kPanelDrive, [] {}, [this] { return run_state_ == "running" && last_tel_.value("t", 0.0) > 7.0; }, "11_running_drive"},
      // A run keeps the config it started with: clicks on its settings change nothing, "默认" opens no dialog.
      {kPanelDrive, [this] { click_target_ = "run:duration+"; }, [this] {
         return Running() && click_target_.empty() && ui::TargetShown("run:duration+") && cfg_["sync"].value("duration", -1.0) == 0.0;
       }, ""},
      {kPanelCoSim, [this] { click_target_ = "cosim:mock"; }, [this] {
         return Running() && click_target_.empty() && ui::TargetShown("cosim:mock") && cfg_["carsim"].value("mock", false);
       }, "11a_running_locked"},
      {kPanelCoSim, [this] { click_target_ = "cfg:default"; }, [this] {
         return Running() && click_target_.empty() && ui::TargetShown("cfg:default") && !ui::TargetShown("reset:cancel");
       }, ""},
      {kPanelDrive, [this] { click_target_ = "暂停"; }, [this] { return run_state_ == "paused"; }, ""},
      {kPanelDrive, [this] { tour_mark_ = last_tel_.value("frame", 0); click_target_ = "单步"; },
       [this] { return run_state_ == "paused" && last_tel_.value("frame", 0) == tour_mark_ + 1; }, ""},
      {kPanelDrive, [this] { click_target_ = "继续"; }, [this] { return run_state_ == "running"; }, ""},
      {kPanelDrive, [this] { click_target_ = "停止"; },
       [this] { return run_state_ == "stopped" && last_tel_.empty(); }, "11b_stopped"},
      // A start that fails (the algorithm raises NameError on import): the banner says why, the output tab opens.
      {kPanelDrive, [this, bad_ctrl] {
         std::ofstream(fs::u8path(bad_ctrl)) << "x = undefined_name\n";
         cfg_["run"]["controller"]["path"] = bad_ctrl;
         log_open_ = false;
       }, idle, ""},
      {kPanelDrive, [this] { click_target_ = "运行"; }, [this, idle] {
         return idle() && !Running() && run_note_.rfind("运行没有启动：", 0) == 0 && run_note_.find("NameError") != std::string::npos &&
                ui::TargetShown("log:filter0");
       }, "11c_start_failed"},
      // What the algorithm prints goes to the 输出 page: the 算法 filter shows it, and only it.
      {kPanelDrive, [this, print_ctrl] {
         std::ofstream(fs::u8path(print_ctrl)) << "print('tour: 算法已加载')\nN = [0]\ndraw = None\nSPEED = 3.0  # 测试参数\n\n\ndef control(exports, t, dt):\n"
                                                  "    global draw, debug\n    N[0] += 1\n    if N[0] == 2:\n        print('tour: SPEED = %s' % SPEED)\n"
                                                  "    if N[0] == 3:\n        print('" << kPrinted << "')\n"
                                                  "    debug = {'N': N[0], 't x 2': t * 2}\n"
                                                  "    draw = [{'points': [[0, 0], [10, 0.3], [20, 1.0]], 'color': [255, 60, 40], 'width': 0.1},\n"
                                                  "            {'points': [[0, 0], [10, -0.2], [20, -0.6]], 'color': [60, 90, 255]},\n"
                                                  "            {'points': [[20, 1.0]], 'color': [255, 215, 0], 'width': 0.12}]\n"
                                                  "    return [0.0, 0.0, 0.0]\n";
         cfg_["run"]["controller"]["path"] = print_ctrl;
         cfg_["run"]["controller"]["entry"] = "control";
         // 算法参数: SPEED changed on the page (as a typed value), the run gets 4.0.
         cfg_["run"]["params"] = {{print_ctrl, {{"SPEED", 4.0}}}};
       }, [this] { return ui::TargetShown("params:SPEED") && ui::TargetShown("params:reset"); }, "07c_algo_params"},
      {kPanelDrive, [this] {
         tour_kept_["disturb"] = cfg_["run"].value("disturb", json::object());
         cfg_["run"]["disturb"]["enabled"] = false;
         props_scroll_end_ = true;
         click_target_ = "disturb:on"; }, [this] { return click_target_.empty() && cfg_["run"]["disturb"].value("enabled", false); }, ""},
      {kPanelDrive, [this] { click_target_ = "disturb:preset"; }, [this] {
         const json& x = cfg_["run"]["disturb"];
         return click_target_.empty() && x.value("act_delay", 0.0) == 0.1 && x.value("noise", json::object()).size() == 4;
       }, "07c2_disturb"},
      {kPanelDrive, [this] { cfg_["run"]["disturb"] = tour_kept_["disturb"]; }, [this] {
         return cfg_["run"]["disturb"] == tour_kept_["disturb"]; }, ""},
      {kPanelDrive, [this] { click_target_ = "运行"; }, [this, printed] {
         auto has = [this](const std::string& t) {
           return std::any_of(log_.begin(), log_.end(), [&](const LogLine& l) { return l.text.find(t) != std::string::npos; });
         };
         return run_state_ == "running" && last_tel_.contains("ctrl_ms") && printed() && has("tour: SPEED = 4.0") &&
                has("算法参数（界面上改过的）：SPEED = 4.0（文件里 3.0）");
       }, ""},
      {kPanelDrive, [this] { click_target_ = "log:filter3"; }, [this, printed] {
         return log_filter_ == 3 && printed() && ui::TargetShown("log:algo_last") && !ui::TargetShown("log:other");
       }, "11d_algo_output"},
      {kPanelDrive, [this] { click_target_ = "log:filter0"; }, [this] { return log_filter_ == 0; }, ""},
      // self.debug: the 曲线 panel's second row, a plot per value.
      {kPanelDrive, [this] { click_target_ = "dock:plots"; }, [this] {
         return Running() && h_dbg_.size() == 2 && h_dbg_[0].first == "N" && ui::TargetShown("plots:debug");
       }, "11e0_algo_debug"},
      {kPanelDrive, [this] { click_target_ = "dock:draw"; }, [this] {
         return Running() && draw_.size() == 3 && ui::TargetShown("draw:lines");
       }, "11e_algo_draw"},
      // Docking by real mouse drags: the 轨迹 tab out into the middle of the viewport: a floating window.
      {kPanelDrive, [this] {
         const ImGuiViewport* v = ImGui::GetMainViewport();
         drag_to_ = ImVec2(v->WorkPos.x + v->WorkSize.x * 0.45f, v->WorkPos.y + v->WorkSize.y * 0.35f);
         click_target_ = "dock:draw";
       }, [this] {
         // Out of the main dock space: floating (on its own, or in a floating dock node of its own).
         ImGuiWindow* w = ImGui::FindWindowByName("###draw");
         const bool out = w != nullptr && (w->DockNode == nullptr || ImGui::DockNodeGetRootNode(w->DockNode)->ID != dock_id_);
         return click_target_.empty() && out && w->WasActive && ui::TargetShown("draw:lines");  // (Active is cleared at each frame start)
       }, "11f_panel_floating"},
      {kPanelDrive, [this] { click_target_ = "menu:视图"; }, [] { return ui::TargetShown("menu:layout_reset"); }, ""},
      {kPanelDrive, [this] { click_target_ = "menu:layout_reset"; }, [this] {
         ImGuiWindow* w = ImGui::FindWindowByName("###draw");
         ImGuiWindow* l = ImGui::FindWindowByName("###log");
         return click_target_.empty() && w != nullptr && l != nullptr && w->DockIsActive && w->DockNode == l->DockNode;
       }, "11g_layout_reset"},
      {kPanelDrive, [this] { click_target_ = "dock:log"; }, [this] { return ui::TargetShown("log:filter0"); }, ""},
      {kPanelDrive, [this] { cfg_["run"]["controller"]["entry"] = "Controller"; click_target_ = "停止"; },
       [this] { return run_state_ == "stopped" && last_tel_.empty(); }, ""},
      {kPanelDrive, [this] { click_target_ = "params:reset"; }, [this, print_ctrl] {
         return cfg_["run"]["params"].value(print_ctrl, json::object()).empty() && !ui::TargetShown("params:reset");
       }, ""},
      {kPanelDrive, [this] { cfg_["run"]["controller"]["path"] = "controllers/scene_controller.py"; click_target_ = "dock:scene"; },
       [this] { return ui::TargetShown("scene:moving_only") && !ui::TargetShown("log:filter0"); }, ""},
      {kPanelDrive, [this] { click_target_ = "view:wheel"; },
       [this] { return view_on_ && view_mode_ == "wheel" && busy_.empty() && views_pending_ == 0 && view_frames_ > 3; }, ""},
      {kPanelDrive, [this] { click_target_ = "view:close"; }, [this] { return !view_on_; }, ""},
      {kPanelDrive, [this] { click_target_ = "viewport:action"; }, [this] { return view_on_; }, ""},
      // The 实时画面 page's button closes the view like the viewport's ×: it does not reopen by itself.
      {kPanelView, [this] { click_target_ = "view:page_toggle"; }, [this] { return !view_on_ && !view_auto_; }, ""},
      {kPanelView, [this] { click_target_ = "view:page_toggle"; }, [this] { return view_on_ && view_auto_; }, ""},
      {-1, [this] { click_target_ = "tab:场景"; }, [this] { return panel_ == kPanelScene; }, ""},
      {-1, [this] { click_target_ = "nav:数据采集"; }, [this] { return panel_ == kPanelCollect; }, ""},
      // Tiny capture (3 frames of a single small camera) to show live stats;
      // the tour output folder is deleted by the caller afterwards.
      {kPanelCollect, [this] {
         cfg_["drive"]["dynamics"] = "carla";
         cfg_["drive"]["carla_driver"] = "autopilot";
         cfg_["drive"]["tm_ignore_lights"] = true;
         cfg_["sync"]["frame_dt"] = 0.1;
         cfg_["sync"]["duration"] = 0.0;
         cfg_["rig"]["sensors"] = json::array({
             {{"name", "cam_front"}, {"type", "rgb"}, {"x", 0.1}, {"y", 0.0}, {"z", 1.6}, {"roll", 0.0}, {"pitch", 0.0}, {"yaw", 0.0},
              {"attributes", {{"image_size_x", 640}, {"image_size_y", 360}, {"fov", 90.0}}}, {"enabled", true}},
             {{"name", "lidar_top"}, {"type", "lidar"}, {"x", -1.4}, {"y", 0.0}, {"z", 1.9}, {"roll", 0.0}, {"pitch", 0.0}, {"yaw", 0.0},
              {"attributes", {{"channels", 16}, {"range", 50.0}, {"points_per_second", 100000}}}, {"enabled", true}}});
         cfg_["collect"]["session"] = "tour";
         cfg_["collect"]["enabled"] = true;
         cfg_["collect"]["max_frames"] = 3;
         cfg_["collect"]["max_gb"] = 0.1;
         StartRun();
       }, [this] {
         return !Running() && collect_stats_.value("frames", 0) >= 3 && run_note_.find("数据采集") != std::string::npos;
       }, "12_collect_done"},
      // Dataset browser and export, by clicks.
      {kPanelDataset, [this] { cfg_["collect"]["enabled"] = false; },
       [this, idle] { return idle() && ds_sessions_.is_array() && !ds_sessions_.empty(); }, ""},
      {kPanelDataset, [this] { click_target_ = "ds:session:tour"; },
       [this, idle] { return idle() && !ds_root_.empty() && ds_pending_ == 0 && ds_panes_[0].frames > 0 && ds_panes_[1].frames > 0; }, ""},
      {kPanelDataset, [this] { click_target_ = "ds:next"; }, [this, idle] { return idle() && ds_idx_ == 1 && ds_pending_ == 0; }, ""},
      {kPanelDataset, [this] { click_target_ = "ds:play"; },
       [this, idle] { return idle() && !ds_play_ && ds_idx_ == DatasetFrameCount() - 1 && ds_pending_ == 0; }, "12b_dataset_browser"},
      {kPanelDataset, [this] { ds_fmt_ = 0; props_scroll_end_ = true; }, [] { return true; }, ""},
      {kPanelDataset, [this] { click_target_ = "ds:export"; },
       [this, idle] { return idle() && !ds_exporting_ && ds_export_result_.value("ok", false); }, "12c_dataset_export"},
      // 运行对比: two made-up run records in the tour's folder, both picked by clicks, the key figures
      // side by side, the 对比 panel's plots.
      {kPanelRuns, [this, dir] {
         const fs::path root = dir / "tour_runs";
         for (int k = 0; k < 2; ++k) {
           const fs::path f = root / (k ? "20260101_120030_algo_b" : "20260101_120000_algo_a");
           fs::create_directories(f);
           std::ofstream(f / "run.json") << "{\"map\": \"Town04\", \"controller\": \"algo_" << (k ? "b" : "a")
                                         << ".py\", \"dynamics\": \"cosim\", \"carsim_mock\": true, \"t_start\": 0.0, \"t_end\": 9.9, "
                                         << "\"end\": \"finished\", \"kpi\": {\"lane_offset_rms\": " << (k ? 0.12 : 0.05)
                                         << ", \"collisions\": 0, \"distance\": " << (k ? 180 : 200) << ", \"ttc_min\": " << (k ? 1.4 : 3.1)
                                         << "}, \"units\": {}, \"verdict\": {\"passed\": " << (k ? "false" : "true")
                                         << ", \"fails\": [" << (k ? "\"最小碰撞时间 TTC 1.4 s < 2 s\"" : "") << "]}}";
           std::ofstream(f / "output.txt") << "12:00:00 联合仿真开始（模拟 CarSim）\n12:00:00 [算法] 算法启动了\n"
                                           << "12:00:05 [警告] 前方 30 m 有障碍物\n12:00:09 [算法] 结束：偏差 0.05 m\n"
                                           << "12:00:10 运行指标：车道偏移 RMS 0.05 m\n12:00:10 运行结束（完成）\n";
           std::ofstream m(f / "log.csv"), l(f / "log_lane.csv"), d(f / "log_debug.csv");
           m << "t,frame,ego_X,ego_Y,ego_Speed,u1,u2,u3,Vx,Vy,AVz,Steer_L1,Steer_R1\n";
           l << "t,frame,offset,heading_err\n";
           d << "t,frame,cost\n";
           for (int i = 0; i < 100; ++i) {
             const double t = i * 0.1;
             m << t << "," << i << "," << 20 * t << "," << (k ? 0.3 : 0.1) * std::sin(t) << "," << 72 - k * 5 * std::sin(t) << ","
               << 0.2 << ",0," << 5 * std::sin(t + k) << "," << TourCornering(t, k) << "\n";
             l << t << "," << i << "," << (k ? 0.12 : 0.05) * std::sin(2 * t) << ",0\n";
             d << t << "," << i << "," << 100 - 8 * t + k * 5 << "\n";
           }
         }
         runs_path_ = root.u8string();
         runs_list_ = json::object();
         click_target_ = "runs:refresh";
       }, [this] { return runs_list_.value("runs", json::array()).size() == 2; }, ""},
      {kPanelRuns, [this] { click_target_ = "runs:sel:0"; }, [this] { return runs_sel_.size() == 1; }, ""},
      {kPanelRuns, [this] { click_target_ = "runs:sel:1"; }, [this] {
         return runs_sel_.size() == 2 && runs_series_.size() >= 2 && runs_pending_ == 0 && ui::TargetShown("runs:kpi");
       }, "12d_runs_kpi"},
      {kPanelRuns, [this] { click_target_ = "runs:open"; }, [this] {
         return compare_open_ && ui::TargetShown("compare:plots") && compare_dbg_ == "cost";
       }, "12e_runs_compare"},
      {kPanelRuns, [this] { compare_t_ = 0.0; compare_speed_ = 4.0f; click_target_ = "compare:play"; },
       [this] { return compare_t_ > 3.0 && ui::TargetShown("compare:time"); }, "12e2_runs_timeline"},
      {kPanelRuns, [this] { compare_play_ = false; click_target_ = "compare:carla"; }, [this] {
         // The made-up runs have no yaw in their record: refused in plain words, switched off again.
         return !compare_carla_ && std::any_of(log_.begin(), log_.end(), [](const LogLine& l) {
           return l.text.find("在 CARLA 里回放：") != std::string::npos;
         });
       }, ""},
      // A 的输出 (output.txt of run A) in its window by a click; closed again.
      {kPanelRuns, [this] { click_target_ = "runs:output"; }, [this] {
         return run_out_open_ && !run_out_pending_ && run_out_.value("lines", 0) == 6 && ui::TargetShown("runs:output_text");
       }, "12e25_runs_output"},
      {kPanelRuns, [this] { run_out_open_ = false; }, [] { return !ui::TargetShown("runs:output_text"); }, ""},
      // 车辆参数辨识 on run A (made-up cornering with tire scales 1.0): found again; saved in the tour's folder.
      {kPanelRuns, [this] { props_scroll_end_ = true; }, [] { return ui::TargetShown("ident:run"); }, ""},
      {kPanelRuns, [this, dir] {
         tour_kept_["ident"] = cfg_["ident"];
         cfg_["ident"] = {{"m", 1910.0}, {"I", 3482.0}, {"a", 1.371}, {"b", 1.386}, {"path", (dir / "tour_vehicle.json").u8string()}};
         click_target_ = "ident:run"; }, [this] {
         return !ident_pending_ && ident_result_.is_object() && std::fabs(ident_result_.value("front_lateral_scale", 0.0) - 1.0) < 0.05 &&
                std::fabs(ident_result_.value("rear_lateral_scale", 0.0) - 1.0) < 0.05 && ui::TargetShown("ident:result");
       }, ""},
      {kPanelRuns, [this] { props_scroll_end_ = true; }, [] { return ui::TargetShown("ident:save"); }, "12e3_runs_ident"},
      {kPanelRuns, [this] { click_target_ = "ident:save"; }, [this, dir] {
         return !ident_pending_ && ident_result_.contains("saved") && fs::exists(dir / "tour_vehicle.json") &&
                std::any_of(log_.begin(), log_.end(), [](const LogLine& l) { return l.text.find("车辆参数已保存到") != std::string::npos; });
       }, ""},
      {kPanelRuns, [this] { cfg_["ident"] = tour_kept_["ident"]; }, [this] { return cfg_["ident"] == tour_kept_["ident"]; }, ""},
      {kPanelRuns, [this] { compare_open_ = false; runs_sel_.clear(); }, [this] { return !ui::TargetShown("compare:plots"); }, ""},
      // 通过标准: TTC ≥ checked by a click (2 s); then as it was.
      {kPanelBatch, [this] {
         tour_kept_["criteria"] = cfg_["criteria"];
         cfg_["criteria"]["limits"]["ttc_min"] = json();
         click_target_ = "crit:ttc_min"; }, [this] {
         return click_target_.empty() && cfg_["criteria"]["limits"].value("ttc_min", 0.0) == 2.0;
       }, "12f0_criteria"},
      {kPanelBatch, [this] { cfg_["criteria"] = tour_kept_["criteria"]; }, [this] { return cfg_["criteria"] == tour_kept_["criteria"]; }, ""},
      // 批量测试: 不开封道 and (a click) 封闭本车道 at the current spawn point, 2 s each; the report.
      {kPanelBatch, [this, dir] {
         cfg_["run"]["log_path"] = (dir / "tour_batch_runs").u8string();  // the batch folder in the tour's, not runs/
         batch_duration_ = 2.0; batch_spawns_.clear(); batch_param_.clear(); click_target_ = "batch:scn:1"; },
       [this] { return batch_scn_[0] && batch_scn_[1] && ui::TargetShown("batch:start"); }, ""},
      {kPanelBatch, [this] { tour_kept_["no_render"] = cfg_["sync"].value("no_render", false); cfg_["sync"]["no_render"] = false;
                             click_target_ = "batch:norender"; },
       [this] { return click_target_.empty() && cfg_["sync"].value("no_render", false); }, ""},
      {kPanelBatch, [this] { click_target_ = "batch:start"; }, [this] {
         return !batch_running_ && batch_results_.size() == 2 && batch_report_.value("rows", json::array()).size() == 2 &&
                ui::TargetShown("batch:report") && std::count_if(log_.begin(), log_.end(), [](const LogLine& l) {
                  return l.text.find("这次运行关闭了 CARLA 渲染") != std::string::npos; }) >= 2;
       }, "12f_batch"},
      {kPanelBatch, [this] { cfg_["sync"]["no_render"] = tour_kept_["no_render"]; }, [] { return true; }, ""},
      {kPanelBatch, [this] {}, [this, dir] { return batch_dir_.rfind((dir / "tour_batch_runs").u8string(), 0) == 0; }, ""},
      {kPanelBatch, [this] { props_scroll_end_ = true; }, [] { return ui::TargetShown("batch:open_runs"); }, ""},
      {-1, [this] { click_target_ = "batch:open_runs"; }, [this] {  // (-1: the click changes the page)
         // The batch's folder in 运行对比: its runs (the ones that started) listed.
         return panel_ == kPanelRuns && runs_path_ == batch_report_.value("dir", std::string()) && runs_list_.contains("runs");
       }, ""},
      {kPanelActors, [this] { ClearTraffic(); RefreshActors(); }, idle, "13_actors"},
      {kPanelRecorder, [] {}, idle, "14_recorder"},
      // 文件 → 从模板新建 (KMPPI on the Chrono BMW): its dialog, 新建 by a click: the template's config in a new
      // file, the Town04 start; 最近打开 (the 配置文件 card) by a click loads the tour's config back; then as it was.
      {kPanelTestScene, [this] {
         tour_kept_["cfg"] = cfg_;
         tour_kept_["cfg_path"] = cfg_path_;
         tour_kept_["saved_cfg"] = saved_cfg_;
         Call("templates_list", json::object(), [this](const json& r) { templates_ = r; template_ask_ = "kmppi_chrono"; });
       }, [] { return ui::TargetShown("tpl:ok"); }, "14a_template_ask"},
      {kPanelTestScene, [this] { click_target_ = "tpl:ok"; }, [this, idle] {
         const json st = world_.value("scenario_start", json());
         return idle() && cfg_["run"]["controller"].value("path", std::string()) == "controllers/kmppi/controller.py" &&
                cfg_["carsim"].value("chrono", false) && world_.value("map", "") == "Town04_Opt" && st.is_object() &&
                cfg_["carla"]["spawn_index"] == st["index"] && ConfigDirty() && cfg_path_.rfind("kmppi_chrono", 0) == 0 &&
                ui::TargetShown("scn:start_ok");
       }, "14a2_template_new"},
      {kPanelCoSim, [this] { props_scroll_end_ = true; }, [this, cfg_file] {
         const json rec = prefs_.value("recent_configs", json::array());
         return !rec.empty() && rec[0] == cfg_file && ui::TargetShown("cfg:recent:0");
       }, "14a3_recent"},
      {kPanelCoSim, [this] { click_target_ = "cfg:recent:0"; }, [this, cfg_file] {
         return cfg_path_ == cfg_file && !ConfigDirty() &&
                cfg_["run"]["controller"].value("path", std::string()) != "controllers/kmppi/controller.py";
       }, ""},
      {kPanelCoSim, [this] {
         cfg_ = tour_kept_["cfg"];
         cfg_path_ = tour_kept_["cfg_path"].get<std::string>();
         saved_cfg_ = tour_kept_["saved_cfg"];
         InvalidateDirtyCache();
       }, [this] { return cfg_ == tour_kept_["cfg"]; }, ""},
      {kPanelTestScene, [this] { tour_kept_["spawn"] = cfg_["carla"]["spawn_index"]; click_target_ = "scn:town04"; },
       [this, idle] {
         const json st = world_.value("scenario_start", json());
         return idle() && world_.value("map", "") == "Town04_Opt" && st.is_object() &&
                cfg_["carla"]["spawn_index"] == st["index"] && ui::TargetShown("scn:start_ok");
       }, "14b_test_scene_town04"},
      {kPanelTestScene, [this] { cfg_["carla"]["spawn_index"] = tour_kept_["spawn"]; }, idle, ""},
      {kPanelWorld, [this] { LoadMap("Town03"); }, [this, idle] { return idle() && world_.value("map", "") == "Town03" && run_note_.empty(); },
       "15_map_town03"},  // the "ego parked" banner of the last run is gone with the ego
      {kPanelWorld, [this] { dark_ = false; theme_changed_ = true; }, idle, "16_light_theme"},
      {kPanelWorld, [this] { dark_ = true; theme_changed_ = true; LoadMap("Town10HD_Opt"); },
       [this, idle] { return idle() && world_.value("map", "") == "Town10HD_Opt"; }, ""},
  };
  // Remote prefs: the toolbar's "远程" badge and, for real CarSim, the CarSim service's
  // status on the CarSim page (by a click on its tab; no service needed: "未连接").
  if (Remote()) {
    tour_->push_back({kPanelWorld, [this] { tour_kept_["mock"] = cfg_["carsim"]["mock"]; cfg_["carsim"]["mock"] = false; },
                      idle, ""});
    tour_->push_back({-1, [this] { click_target_ = "tab:CarSim"; }, [this] {
                        return panel_ == kPanelCoSim && click_target_.empty() && ui::TargetShown("toolbar:remote") &&
                               ui::TargetShown("cosim:service");
                      }, "17_remote"});
    tour_->push_back({kPanelCoSim, [this] { cfg_["carsim"]["mock"] = tour_kept_["mock"]; }, idle, ""});
  }
  // 测试场景: a preset fills the table, a closure is added and deleted with real clicks.
  {
    std::vector<TourStep> scn = {
        {kPanelTestScene, [this] { tour_kept_["scenario"] = cfg_["scenario"]; click_target_ = "scn:preset:3"; },
         [this] { return cfg_["scenario"].value("enabled", false) && cfg_["scenario"]["closures"].size() == 3; }, ""},
        {kPanelTestScene, [this] { click_target_ = "scn:add"; },
         [this] { return cfg_["scenario"]["closures"].size() == 4 &&
                         cfg_["scenario"]["closures"][3].value("distance_m", 0.0) == 540.0; }, "07d_test_scene"},
        {kPanelTestScene, [this] { click_target_ = "scn:del:3"; },
         [this] { return cfg_["scenario"]["closures"].size() == 3; }, ""},
        {kPanelTestScene, [this] { click_target_ = "scn:actor:2"; }, [this] {
           const json a = cfg_["scenario"].value("actors", json::array());
           return a.size() == 1 && a[0].value("type", std::string()) == "cut_in" && ui::TargetShown("scn:adel:0");
         }, "07e_test_scene_actors"},
        {kPanelTestScene, [this] { cfg_["scenario"] = tour_kept_["scenario"]; },
         [this] { return cfg_["scenario"] == tour_kept_["scenario"]; }, ""},
    };
    auto at = std::find_if(tour_->begin(), tour_->end(), [](const TourStep& t) { return t.shot == "07b_scene_config"; });
    if (at != tour_->end()) tour_->insert(at + 1, scn.begin(), scn.end());
  }
  // “浏览…” for the algorithm file: the system's dialog (answering with a test path) when the backend is
  // here; with it on a server a list of the server's files, clicked through (up, into controllers and
  // examples, a file, 选择). Either way the entry comes from the file: ex4_function.py has control().
  {
    auto picked = [this] {
      const json& c = cfg_["run"]["controller"];
      return c.value("path", std::string()) == "controllers/examples/ex4_function.py" &&
             c.value("entry", std::string()) == "control";
    };
    std::vector<TourStep> algo;
    if (Remote()) {
      algo = {
          {kPanelDrive, [this] { tour_kept_["controller"] = cfg_["run"]["controller"]; click_target_ = "algo:browse"; },
           [] { return ui::TargetShown("algo:dir:examples"); }, ""},
          {kPanelDrive, [this] { click_target_ = "algo:up"; }, [] { return ui::TargetShown("algo:dir:controllers"); }, ""},
          {kPanelDrive, [this] { click_target_ = "algo:dir:controllers"; }, [] { return ui::TargetShown("algo:dir:examples"); }, ""},
          {kPanelDrive, [this] { click_target_ = "algo:dir:examples"; },
           [] { return ui::TargetShown("algo:file:ex4_function.py"); }, ""},
          {kPanelDrive, [this] { click_target_ = "algo:file:ex4_function.py"; },
           [this] { return algo_sel_.is_object() && algo_sel_.value("name", std::string()) == "ex4_function.py"; },
           "07a_algo_browser"},
          {kPanelDrive, [this] { click_target_ = "algo:choose"; },
           [this, picked] { return picked() && !ui::TargetShown("algo:choose"); }, ""},
      };
    } else {
      algo = {{kPanelDrive, [this] {
                 tour_kept_["controller"] = cfg_["run"]["controller"];
                 plat::SetTestPick(UserPath("controllers/examples/ex4_function.py"));
                 click_target_ = "algo:browse";
               }, [picked] { return picked(); }, "07a_algo_pick"}};
    }
    algo.push_back({kPanelDrive, [this] {
                      plat::SetTestPick("");
                      cfg_["run"]["controller"] = tour_kept_["controller"];
                    }, [this] { return cfg_["run"]["controller"] == tour_kept_["controller"]; }, ""});
    auto at = std::find_if(tour_->begin(), tour_->end(), [](const TourStep& t) { return t.shot == "07_drive"; });
    if (at != tour_->end()) tour_->insert(at + 1, algo.begin(), algo.end());
  }
  if (std::getenv("CC_TOUR_CRASH")) {
    tour_->push_back({kPanelBatch, [this, dir] {
                        cfg_["run"]["log_path"] = (dir / "tour_crash_runs").u8string();
                        cfg_["carla"]["spawn_index"] = 3;
                        for (bool& b : batch_scn_) b = false;
                        batch_scn_[0] = true;
                        batch_duration_ = 40.0; batch_spawns_.clear(); batch_param_.clear();
                        click_target_ = "batch:start"; },
                      [this] { return batch_running_ && Running() && last_tel_.value("t", 0.0) > 3.0; }, ""});
    tour_->push_back({kPanelBatch, [dir] { std::ofstream(dir / "kill_carla") << "now\n"; },
                      [this] { return batch_lost_ && !carla_connected_ && ui::TargetShown("batch:lost"); }, "18_batch_carla_lost"});
    tour_->push_back({kPanelBatch, [] {}, [this] {
                        return !batch_running_ && batch_results_.size() == 2 && batch_results_[0].value("detail", std::string()).rfind("CARLA 断开", 0) == 0 &&
                               batch_results_[1].value("state", std::string()) == "finished" && batch_report_.value("rows", json::array()).size() == 2;
                      }, "18b_batch_recovered"});
  }
}

// A CarSim co-simulation (mock CarSim, route following on the road) with
// traffic and the 1+3 multi-view, run from several spawn points; screenshots
// at a few moments of each run to pick a README cover from.
void App::BuildHeroTour() {
  fs::create_directories(fs::u8path(tour_dir_));
  auto idle = [this] { return busy_.empty() && be_.PendingCount() == 0; };
  const bool keep = prefs_cli_.contains("last_config");  // --config: keep that run's settings
  tour_ = new std::vector<TourStep>{
      {kPanelConnect, [this] { ConnectBackend(); }, [this] { return be_.Connected(); }, ""},
      {kPanelConnect, [this] { ConnectCarla(); }, [this, idle] { return carla_connected_ && idle(); }, ""},
      {kPanelWorld, [this] { ApplyWeatherPreset("ClearNoon"); }, idle, ""},
      {kPanelVehicle, [this] {
         for (size_t i = 0; i < vehicles_.size(); ++i)
           if (vehicles_[i]["id"] == "vehicle.tesla.model3") vehicle_sel_ = static_cast<int>(i);
         SpawnEgo();
       }, [this, idle] { return idle() && world_.value("ego_id", 0) != 0; }, ""},
      {kPanelTraffic, [this, keep] { if (!keep) { traffic_vehicles_ = 40; traffic_walkers_ = 20; SpawnTraffic(); } }, idle, ""},
      {kPanelView, [this, keep] {
         if (!keep) {  // --config given: its algorithm, CarSim and run settings (e.g. KMPPI on the Chrono BMW)
           cfg_["drive"]["dynamics"] = "cosim";
           cfg_["drive"]["cosim_driver"] = "route";
           cfg_["drive"]["target_speed_kmh"] = 35.0;
           cfg_["carsim"]["mock"] = true;
           cfg_["sync"]["duration"] = 0.0;
           cfg_["sync"]["frame_dt"] = 0.05;
         }
         cfg_["run"]["log_path"] = "";
         cfg_["collect"]["enabled"] = false;
         if (keep) dock_tab_select_ = 4;  // the 轨迹 tab: the algorithm's lines
         view_mode_ = "chase";
         view_res_ = 3;
         view_layout_ = 1;
         panes_[1].source = "semantic";
         panes_[2].source = "lidar";
         panes_[3].source = "depth";
         StartView();
       }, [this, idle] { return idle() && view_frames_ > 5; }, ""},
  };
  std::string list = hero_spawns_;
  for (size_t pos = 0; pos <= list.size();) {
    const size_t comma = std::min(list.find(',', pos), list.size());
    const int sp = std::atoi(list.substr(pos, comma - pos).c_str());
    pos = comma + 1;
    tour_->push_back({kPanelView, [this, sp, keep] { if (keep) dock_tab_select_ = 4; cfg_["carla"]["spawn_index"] = sp; StartRun(); },
                      [this] { return run_state_ == "running" && last_tel_.value("t", 0.0) > 4.0; }, ""});
    for (int t : {7, 10, 13, 16})
      tour_->push_back({kPanelView, [] {},
                        [this, t] { return run_state_ == "running" && last_tel_.value("t", 0.0) > t && panes_[1].frames > 3; },
                        Fmt("hero_s%03d_t%02d", sp, t)});
    tour_->push_back({kPanelView, [this] { RunCommand("cosim_stop"); }, [this] { return !Running(); }, ""});
  }
}

void App::TourTick() {
  static bool started = false;
  static int since_ready = 0, frames_in_step = 0;
  if (tour_i_ >= tour_->size()) {
    if (++tour_wait_ > 30 && !quit_) {  // (the backend then stops while frames go on)
      Log("TOUR DONE");
      quit_ = true;
    }
    return;
  }
  TourStep& s = (*tour_)[tour_i_];
  if (s.panel >= 0) panel_ = s.panel;  // < 0: a click step that changes the page itself
  if (!started) {
    if (tour_i_ == 0 && frame_ % 20 != 0) return;
    s.action();
    started = true;
    since_ready = frames_in_step = 0;
    return;
  }
  ++frames_in_step;
  if (tour_i_ == 0 && !be_.Connected() && frames_in_step % 30 == 0) s.action();
  if (s.ready()) {
    if (++since_ready == 20) {
      if (!s.shot.empty()) shot_name_ = s.shot;
      Log("TOUR step " + std::to_string(tour_i_) + " ok" + (s.shot.empty() ? "" : " -> " + s.shot));
      ++tour_i_;
      started = false;
    }
  } else if (frames_in_step > 60 * 240) {
    Log("TOUR step " + std::to_string(tour_i_) + " TIMEOUT (click " + (click_target_.empty() ? "-" : click_target_) +
        ", busy " + (busy_.empty() ? "-" : busy_) + ", run " + run_state_ + ", view " + (view_on_ ? "on" : "off") + ")", "error");
    shot_name_ = (s.shot.empty() ? "step" + std::to_string(tour_i_) : s.shot) + "_TIMEOUT";
    ++tour_i_;
    started = false;
  }
}

void App::TourClick() {
  ui::SetTourTarget(click_target_);
  if (click_target_.empty()) return;
  ImGuiIO& dio = ImGui::GetIO();
  if (drag_to_.x >= 0 && drag_from_.x >= 0) {
    // A drag: pressed on the target (a dock tab), moved to drag_to_ over 30 frames, held, released
    // there. The tab moves with the mouse (it may stop being a target): from where it started.
    const int ph = click_phase_++;
    const float k = std::clamp((ph - 4) / 30.0f, 0.0f, 1.0f);
    dio.AddMousePosEvent(drag_from_.x + (drag_to_.x - drag_from_.x) * k, drag_from_.y + (drag_to_.y - drag_from_.y) * k);
    if (ph == 2) dio.AddMouseButtonEvent(ImGuiMouseButton_Left, true);
    if (ph == 44) dio.AddMouseButtonEvent(ImGuiMouseButton_Left, false);
    if (ph == 48) {
      dio.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
      click_target_.clear();
      drag_to_ = drag_from_ = ImVec2(-1.0f, -1.0f);
      click_phase_ = 0;
    }
    return;
  }
  ImVec2 c;
  if (!ui::FindTarget(click_target_, &c)) {
    if (++click_phase_ > 120) {
      Log("TOUR click target missing: " + click_target_, "error");
      click_target_.clear();
      click_phase_ = 0;
    }
    return;
  }
  // A target still moving (its panel scrolling it into view) would get the press in one
  // place and the release in another, which ImGui does not count as a click: wait until it holds still.
  if (click_phase_ <= 2 && drag_to_.x < 0 && (c.x != click_last_.x || c.y != click_last_.y)) click_phase_ = 0;
  click_last_ = c;
  if (drag_to_.x >= 0) {  // a drag starts here
    drag_from_ = c;
    dio.AddMousePosEvent(c.x, c.y);
    click_phase_ = 1;
    return;
  }
  ImGuiIO& io = ImGui::GetIO();
  // Every frame: with the window focused (e.g. on Windows) the GLFW backend
  // reports the real cursor each frame, which would move the press elsewhere.
  if (click_phase_ < 6) io.AddMousePosEvent(c.x, c.y);
  switch (click_phase_++) {
    case 2: io.AddMouseButtonEvent(ImGuiMouseButton_Left, true); break;
    case 4: io.AddMouseButtonEvent(ImGuiMouseButton_Left, false); break;
    case 6: io.AddMousePosEvent(-FLT_MAX, -FLT_MAX); click_target_.clear(); click_phase_ = 0; break;
    default: break;
  }
}

void App::AfterRender(int fb_w, int fb_h) {
  if (shot_name_.empty()) return;
  std::vector<unsigned char> px(static_cast<size_t>(fb_w) * static_cast<size_t>(fb_h) * 3);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadPixels(0, 0, fb_w, fb_h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
  std::string path = (fs::u8path(tour_dir_) / (shot_name_ + ".ppm")).u8string();
  if (FILE* f = std::fopen(path.c_str(), "wb")) {
    std::fprintf(f, "P6\n%d %d\n255\n", fb_w, fb_h);
    for (int y = fb_h - 1; y >= 0; --y)
      std::fwrite(&px[static_cast<size_t>(y) * static_cast<size_t>(fb_w) * 3], 1, static_cast<size_t>(fb_w) * 3, f);
    std::fclose(f);
  }
  shot_name_.clear();
}
