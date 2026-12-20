// Remote launcher: --tour scripted real-click self-test, screenshots, and state dump.
#include "launcher.h"
#include "launcher_internal.h"

#include <cfloat>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <vector>

#include "imgui.h"
#include "json.hpp"
#include "ui_kit.h"

#include <GLFW/glfw3.h>

namespace fs = std::filesystem;
using json = nlohmann::json;
using namespace launcher_detail;

void Launcher::BuildTour(const std::string& script) {
  std::error_code ec;
  fs::create_directories(fs::u8path(tour_dir_), ec);
  auto settled = [this] { return phase_ != Phase::Checking && !pip_; };
  auto click = [this](const char* t) { return [this, t] { click_target_ = t; }; };
  auto none = [] {};
  if (script == "main") {
    // Auto start; ready; the GUI (its own --tour through --gui-arg, or the stop button) ends
    // it; start again; ready; the close button asks; close everything.
    tour_ = {
        {none, [this] { return phase_ == Phase::Starting || phase_ == Phase::Ready || phase_ == Phase::Failed; }, "01_starting"},
        {none, [this] { return (phase_ == Phase::Ready && gui_.st == St::Ok) || phase_ == Phase::Failed; }, "02_ready"},
        {[this] { if (gui_extra_.empty()) click_target_ = "banner:stop"; },
         [this] { return gui_extra_.empty() ? ask_stop_ || phase_ == Phase::Stopped : phase_ == Phase::Stopped; }, "03_stop_or_gui_closed"},
        {[this] { if (phase_ != Phase::Stopped) click_target_ = "modal:stop"; },
         [this] { return phase_ == Phase::Stopped || phase_ == Phase::Failed; }, "04_stopped"},
        {[this] { gui_extra_.clear(); click_target_ = "banner:start"; },
         [this] { return (phase_ == Phase::Ready && gui_.st == St::Ok) || phase_ == Phase::Failed; }, "05_ready_again"},
        {[this] { AskQuit(); }, [this] { return ask_quit_; }, "06_quit_asks"},
        {click("modal:quit"), [this] { return quit_; }, ""},
    };
  } else if (script == "snap") {
    // One look at the state it settles in (checks, or a failure), then quit.
    tour_ = {{none, [this, settled] { return settled() && phase_ != Phase::Connecting && phase_ != Phase::Starting && phase_ != Phase::Stopping; }, "snap"},
             {[this] { quit_ = true; }, [] { return true; }, ""}};
  } else if (script == "light") {
    tour_ = {{none, settled, ""},
             {click("hdr:theme"), [this] { return !dark_; }, "light"},
             {click("hdr:theme"), [this] { return dark_; }, ""},
             {[this] { quit_ = true; }, [] { return true; }, ""}};
  } else if (script == "numpy") {
    // No numpy: the button installs it, the checks run again.
    tour_ = {{none, settled, "numpy_missing"},
             {click("check:numpy"), [this] { return pip_ != nullptr; }, "numpy_installing"},
             {none, [this, settled] { return settled() && checks_[kNumpy].st != St::Busy; }, "numpy_done"},
             {[this] { quit_ = true; }, [] { return true; }, ""}};
  } else if (script == "oldtunnel") {
    tour_ = {{none, settled, "port_busy"},
             {click("check:kill_old"), [this] { return phase_ == Phase::Checking || checks_[kPorts].st == St::Ok; }, ""},
             {none, settled, "port_free"},
             {[this] { quit_ = true; }, [] { return true; }, ""}};
  } else if (script == "pick") {
    // "选择…" with a test path (plat::SetTestPick), then back to automatic.
    tour_ = {{none, settled, ""},
             {click("set:py_pick"), [this] { return !python_setting_.empty(); }, ""},
             {none, settled, "picked"},
             {click("set:py_auto"), [this] { return python_setting_.empty(); }, ""},
             {none, settled, "auto_again"},
             {[this] { quit_ = true; }, [] { return true; }, ""}};
  } else if (script == "reconnect") {
    // Ready; the ssh process dies (the test kills it): reconnects by itself, ready again.
    tour_ = {{none, [this] { return (phase_ == Phase::Ready && gui_.st == St::Ok) || phase_ == Phase::Failed; }, "r1_ready"},
             {none, [this] { return reconnects_ > 0 || phase_ == Phase::Failed; }, "r2_reconnecting"},
             {none, [this] { return (phase_ == Phase::Ready && server_ready_ && cloud_.st == St::Ok) || phase_ == Phase::Failed; }, "r3_back"},
             {click("banner:stop"), [this] { return ask_stop_; }, ""},
             {click("modal:stop"), [this] { return phase_ == Phase::Stopped; }, "r4_stopped"},
             {[this] { quit_ = true; }, [] { return true; }, ""}};
  }
}

void Launcher::TourTick() {
  if (tour_dir_.empty() || tour_i_ >= tour_.size()) return;
  TourStep& st = tour_[tour_i_];
  if (!tour_started_) {
    if (frame_ < 10) return;
    st.action();
    tour_started_ = true;
    tour_since_ready_ = tour_frames_ = 0;
    return;
  }
  ++tour_frames_;
  if (st.ready()) {
    if (++tour_since_ready_ == 12) {
      if (!st.shot.empty()) shot_name_ = st.shot;
      Log(kLauncher, kInfo, "TOUR step " + std::to_string(tour_i_) + " ok" + (st.shot.empty() ? "" : " -> " + st.shot));
      ++tour_i_;
      tour_started_ = false;
    }
  } else if (tour_frames_ > 60 * 600) {
    Log(kLauncher, kErr, "TOUR step " + std::to_string(tour_i_) + " TIMEOUT");
    shot_name_ = (st.shot.empty() ? "step" + std::to_string(tour_i_) : st.shot) + "_TIMEOUT";
    ++tour_i_;
    tour_started_ = false;
  }
}

void Launcher::BeforeNewFrame() {
  ui::SetTourTarget(click_target_);
  if (click_target_.empty()) return;
  ImVec2 c;
  if (!ui::FindTarget(click_target_, &c) || !ui::TargetShown(click_target_)) {
    if (++click_phase_ > 600) {
      Log(kLauncher, kErr, "TOUR click target missing: " + click_target_);
      click_target_.clear();
      click_phase_ = 0;
    }
    return;
  }
  if (click_phase_ > 6) click_phase_ = 0;  // (counted frames while waiting for the target)
  if (click_phase_ <= 2 && (c.x != click_last_x_ || c.y != click_last_y_)) click_phase_ = 0;
  click_last_x_ = c.x;
  click_last_y_ = c.y;
  ImGuiIO& io = ImGui::GetIO();
  if (click_phase_ < 6) io.AddMousePosEvent(c.x, c.y);
  switch (click_phase_++) {
    case 2: io.AddMouseButtonEvent(ImGuiMouseButton_Left, true); break;
    case 4: io.AddMouseButtonEvent(ImGuiMouseButton_Left, false); break;
    case 6:
      io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
      Log(kLauncher, kInfo, "TOUR clicked " + click_target_);
      click_target_.clear();
      click_phase_ = 0;
      break;
    default: break;
  }
}

void Launcher::AfterRender(int fb_w, int fb_h) {
  if (shot_name_.empty()) return;
  std::vector<unsigned char> px(static_cast<size_t>(fb_w) * static_cast<size_t>(fb_h) * 3);
  glPixelStorei(GL_PACK_ALIGNMENT, 1);
  glReadPixels(0, 0, fb_w, fb_h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
  const std::string path = U8(fs::u8path(tour_dir_) / (shot_name_ + ".ppm"));
  if (FILE* f = OpenFile(path, "wb")) {
    std::fprintf(f, "P6\n%d %d\n255\n", fb_w, fb_h);
    for (int y = fb_h - 1; y >= 0; --y)
      std::fwrite(&px[static_cast<size_t>(y) * static_cast<size_t>(fb_w) * 3], 1, static_cast<size_t>(fb_w) * 3, f);
    std::fclose(f);
  }
  shot_name_.clear();
}

void Launcher::WriteState() {
  static const char* kSt[] = {"idle", "busy", "ok", "warn", "fail"};
  static const char* kPhase[] = {"checking", "idle", "connecting", "starting", "ready", "stopping", "stopped", "failed"};
  json j;
  j["phase"] = kPhase[static_cast<int>(phase_)];
  j["fail"] = {{"title", fail_title_}, {"hint", fail_hint_}};
  for (const auto& c : checks_) j["checks"].push_back({{"name", c.name}, {"st", kSt[static_cast<int>(c.st)]}, {"detail", c.detail}, {"hint", c.hint}});
  j["python_argv"] = py_argv_;
  j["python_setting"] = python_setting_;
  j["reconnects"] = reconnects_;
  j["tour_steps_done"] = tour_i_;
  j["tour_steps"] = tour_.size();
  for (const auto& l : log_) j["log"].push_back({{"src", l.src}, {"lvl", l.lvl}, {"text", l.text}});
  std::ofstream f(fs::u8path(tour_dir_) / "launcher_state.json");
  f << j.dump(1) << "\n";
}
