// Bottom dock panels: live telemetry plots, vehicle state instruments,
// algorithm trajectory view (self.draw), surrounding scene (BEV + table)
// and filtered output log.
#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "app.h"
#include "imgui.h"
#include "implot.h"
#include "ui_kit.h"

using appui::Fmt;

namespace {

const ImVec4 kHudDim(0.92f, 0.93f, 0.95f, 0.55f);

int InputStrHintCb(ImGuiInputTextCallbackData* d) {
  if (d->EventFlag == ImGuiInputTextFlags_CallbackResize) {
    auto* s = static_cast<std::string*>(d->UserData);
    s->resize(static_cast<size_t>(d->BufTextLen));
    d->Buf = &(*s)[0];
  }
  return 0;
}

bool InputStrHint(const char* label, const char* hint, std::string& s) {
  if (s.capacity() == 0) s.reserve(32);
  return ImGui::InputTextWithHint(label, hint, &s[0], s.capacity() + 1,
                                  ImGuiInputTextFlags_CallbackResize, InputStrHintCb, &s);
}

bool ContainsIcase(const std::string& hay, const std::string& needle) {
  if (needle.empty()) return true;
  auto it = std::search(hay.begin(), hay.end(), needle.begin(), needle.end(), [](unsigned char a, unsigned char b) {
    return std::tolower(a) == std::tolower(b);
  });
  return it != hay.end();
}

void ControlBar(const char* label, float v, float lo, float hi, const ImVec4& col, bool centered) {
  const float fs = ImGui::GetFontSize();
  ImGui::PushStyleColor(ImGuiCol_Text, ui::Colors().text_dim);
  ImGui::TextUnformatted(label);
  ImGui::PopStyleColor();
  ImGui::SameLine(fs * 3.0f);
  ImVec2 p = ImGui::GetCursorScreenPos();
  const float w = ImGui::GetContentRegionAvail().x - fs * 3.6f;
  const float h = ImGui::GetTextLineHeight() * 0.56f;
  const float y = p.y + (ImGui::GetTextLineHeight() - h) * 0.5f;
  const float r = h * 0.5f;
  ImDrawList* dl = ImGui::GetWindowDrawList();
  dl->AddRectFilled(ImVec2(p.x, y), ImVec2(p.x + w, y + h), ImGui::GetColorU32(ui::Colors().field), r);
  dl->AddRect(ImVec2(p.x, y), ImVec2(p.x + w, y + h), ImGui::GetColorU32(ui::Colors().card_border), r);
  const float t = std::max(0.0f, std::min(1.0f, (v - lo) / (hi - lo)));
  if (centered) {
    const float mid = p.x + w * 0.5f, x = p.x + w * t;
    if (std::fabs(x - mid) > 1.0f)
      dl->AddRectFilled(ImVec2(std::min(mid, x), y + 1), ImVec2(std::max(mid, x), y + h - 1), ImGui::GetColorU32(col), r);
    dl->AddLine(ImVec2(mid, y - 2), ImVec2(mid, y + h + 2), ImGui::GetColorU32(ui::Colors().text_dim), 1.3f);
  } else if (t > 0.005f) {
    dl->AddRectFilled(ImVec2(p.x + 1, y + 1), ImVec2(p.x + 1 + (w - 2) * t, y + h - 1), ImGui::GetColorU32(col), r);
  }
  for (int k = 1; k < 4; ++k)
    dl->AddLine(ImVec2(p.x + w * k * 0.25f, y + h), ImVec2(p.x + w * k * 0.25f, y + h + 3),
                ImGui::GetColorU32(ui::WithAlpha(ui::Colors().text_dim, 0.45f)));
  ImGui::Dummy(ImVec2(w, ImGui::GetTextLineHeight()));
  ImGui::SameLine();
  if (ui::GetFonts().mono) ImGui::PushFont(ui::GetFonts().mono);
  ImGui::Text("%+.2f", v);
  if (ui::GetFonts().mono) ImGui::PopFont();
}

// Top of the brake bar: the brake is in the .sim's unit (a pressure in MPa
// can reach ~10), so the bar reaches the largest value of this run, at least 1.
float BrakeTop(const SlidingVec& h, float v) {
  float top = std::max(1.0f, v);
  for (float x : h) top = std::max(top, x);
  return top;
}

// Bar range for an import the GUI knows nothing about: the values of this
// run, symmetric around 0 (a centred bar) once one of them was negative.
bool ImportRange(const SlidingVec& h, float v, float* lo, float* hi) {
  float mn = std::min(0.0f, v), mx = std::max(0.0f, v);
  for (float x : h) { mn = std::min(mn, x); mx = std::max(mx, x); }
  if (mn < 0.0f) {
    *hi = std::max(-mn, mx);
    *lo = -*hi;
    return true;
  }
  *lo = 0.0f;
  *hi = mx > 0.0f ? mx : 1.0f;
  return false;
}

double JNum(const json& o, const char* key, double def = 0.0) {
  auto it = o.find(key);
  return it != o.end() && it->is_number() ? it->get<double>() : def;
}

std::string JId(const json& o) {
  auto it = o.find("id");
  return it == o.end() ? std::string() : it->dump();
}

ImVec4 SceneColor(const json& o) {
  if (o.value("type", std::string()) == "walker") return ImVec4(1.00f, 0.62f, 0.25f, 1);
  return o.value("parked", false) ? ImVec4(0.55f, 0.58f, 0.64f, 1) : ImVec4(0.35f, 0.65f, 1.00f, 1);
}

}  // namespace

// --------------------------------------------------------------------------
// Bottom dock: plots (default dashboard + CarSim-style custom X-Y workbench).
void App::DrawPlots() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const float sc = ui::Scale();

  // Top mode & action bar (compact single row).
  const float bar_h = fs * 1.80f;
  ImGui::BeginChild("plot_topbar", ImVec2(0, bar_h), ImGuiChildFlags_None,
                    ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
  if (ui::Chip(ICON_FA_GAUGE_HIGH " 默认看板", plot_mode_ == 0, p.accent, "固定 4 图遥测 + 算法 self.debug 面板")) {
    if (plot_mode_ != 0) { plot_mode_ = 0; SavePrefs(); }
  }
  ui::RecordTarget("plots:mode_default");
  ImGui::SameLine(0, fs * 0.35f);
  if (ui::Chip(ICON_FA_CHART_AREA " 自定义 X-Y (CarSim)", plot_mode_ == 1, p.accent,
               "CarSim 风格曲线工作台：自由选择横纵坐标变量、叠加多条 Y 曲线、支持 X-Y 相平面与 1:1 轨迹")) {
    if (plot_mode_ != 1) { plot_mode_ = 1; SavePrefs(); }
  }
  ui::RecordTarget("plots:mode_custom");

  if (plot_mode_ == 1) {
    ImGui::SameLine(0, fs * 0.7f);
    ImGui::BeginDisabled(custom_plots_.size() >= 8);
    if (ui::Chip(ICON_FA_PLUS " 添加图表", false, p.success, "新增一张自定义 X-Y 曲线图（最多 8 张）")) {
      CustomPlotCfg nc;
      nc.x_id = "t";
      if (!h_exports_.empty()) nc.y_ids = {"exp:" + h_exports_[custom_plots_.size() % h_exports_.size()].first};
      else if (!h_dbg_.empty()) nc.y_ids = {"dbg:" + h_dbg_[custom_plots_.size() % h_dbg_.size()].first};
      else nc.y_ids = {"yaw"};
      custom_plots_.push_back(std::move(nc));
      SavePrefs();
    }
    ImGui::EndDisabled();
    ImGui::SameLine(0, fs * 0.35f);
    if (ui::Chip(ICON_FA_WAND_MAGIC_SPARKLES " CarSim 预设 " ICON_FA_CARET_DOWN, false, p.warning,
                 "一键切换常用车辆动力学分析布局")) {
      ImGui::OpenPopup("plot_presets");
    }
    if (ImGui::BeginPopup("plot_presets")) {
      auto has_exp = [&](const std::string& k) {
        return std::any_of(h_exports_.begin(), h_exports_.end(), [&](const auto& kv) { return kv.first == k; });
      };
      auto first_dbg = [&](size_t idx, const char* fallback) -> std::string {
        return idx < h_dbg_.size() ? ("dbg:" + h_dbg_[idx].first) : std::string(fallback);
      };
      if (ImGui::MenuItem("标准四图（时间 - 车速 / 转向 / 悬架 / 油门制动）")) {
        custom_plots_ = {
            {"t", {"speed"}, false, true, true},
            {"t", {"steer_fl", "steer_fr"}, false, true, false},
            {"t", {"susp_fl", "susp_fr", "susp_rl", "susp_rr"}, false, true, false},
            {"t", {"thr", "brk"}, false, true, false},
        };
        plot_cols_ = 2;
        SavePrefs();
      }
      if (ImGui::MenuItem("操纵稳定性（X-Y 轨迹 / 方向盘-侧向加速度 / 方向盘-横摆角速度 / 侧偏角）")) {
        const std::string ay = has_exp("Ay") ? "exp:Ay" : (has_exp("Ay_CG") ? "exp:Ay_CG" : "steer_fl");
        const std::string avz = has_exp("AVz") ? "exp:AVz" : "yaw";
        const std::string beta = has_exp("Beta") ? "exp:Beta" : (has_exp("Vy") ? "exp:Vy" : "roll");
        const std::string xk = has_exp("Xo") ? "exp:Xo" : "x";
        const std::string yk = has_exp("Yo") ? "exp:Yo" : "y";
        custom_plots_ = {
            {xk, {yk}, true, true, false},
            {"u3", {ay}, false, true, false},
            {"u3", {avz}, false, true, false},
            {"t", {beta}, false, true, true},
        };
        plot_cols_ = 2;
        SavePrefs();
      }
      if (ImGui::MenuItem("算法跟踪与相平面（X-Y 轨迹 / 误差相图 / 车速-误差 / 规划耗时）")) {
        const std::string d0 = first_dbg(0, "lane_off");
        const std::string d1 = first_dbg(1, "lane_hdg");
        const std::string d2 = first_dbg(2, "ctrl_ms");
        custom_plots_ = {
            {"x", {"y"}, true, true, false},
            {d0, {d1}, false, true, false},
            {"speed", {d0}, false, true, false},
            {"t", {d2}, false, true, true},
        };
        plot_cols_ = 2;
        SavePrefs();
      }
      if (ImGui::MenuItem("单图大图（X-Y 车辆轨迹 1:1）")) {
        const std::string xk = has_exp("Xo") ? "exp:Xo" : "x";
        const std::string yk = has_exp("Yo") ? "exp:Yo" : "y";
        custom_plots_ = {{xk, {yk}, true, true, false}};
        plot_cols_ = 1;
        SavePrefs();
      }
      if (ImGui::MenuItem("VLA + 安全盾分析（车速目标 / 介入与 CBF 裕度 / 控制修正 / G-G 摩擦圆）")) {
        auto has_dbg = [&](const std::string& k) {
          return std::any_of(h_dbg_.begin(), h_dbg_.end(), [&](const auto& kv) { return kv.first == k; });
        };
        std::vector<std::string> y1 = {"speed"};
        if (has_dbg("VLA_目标车速")) y1.push_back("dbg:VLA_目标车速");
        std::vector<std::string> y2;
        if (has_dbg("CBF_安全裕度(m)")) y2.push_back("dbg:CBF_安全裕度(m)");
        if (has_dbg("安全盾介入")) y2.push_back("dbg:安全盾介入");
        if (y2.empty()) y2.push_back("lane_off");
        std::vector<std::string> y3;
        if (has_dbg("转向修正量(°)")) y3.push_back("dbg:转向修正量(°)");
        if (has_dbg("纵向修正量(m/s²)")) y3.push_back("dbg:纵向修正量(m/s²)");
        if (y3.empty()) y3.push_back("u3");
        const bool has_gg = has_exp("Ax") && has_exp("Ay");
        custom_plots_ = {
            {"t", y1, false, true, false},
            {"t", y2, false, true, false},
            {"t", y3, false, true, false},
            has_gg ? CustomPlotCfg{"exp:Ax", {"exp:Ay"}, true, true, false}
                   : CustomPlotCfg{"t", {has_dbg("摩擦圆利用率") ? "dbg:摩擦圆利用率" : "ctrl_ms"}, false, true, true},
        };
        plot_cols_ = 2;
        SavePrefs();
      }
      ImGui::EndPopup();
    }
    ImGui::SameLine(0, fs * 0.65f);
    static const char* kColLabels[] = {"自动列", "1 列", "2 列", "3 列"};
    for (int c = 0; c < 4; ++c) {
      if (c) ImGui::SameLine(0, 3 * sc);
      if (ui::Chip(kColLabels[c], plot_cols_ == c, p.accent, "切换图表网格列数")) {
        plot_cols_ = c;
        SavePrefs();
      }
    }
  }

  // Right-aligned Plot-Only mode button (hides 3D viewport & pauses camera).
  const char* focus_lbl = plot_only_ ? ICON_FA_VIDEO " 恢复画面" : ICON_FA_EXPAND " 仅看曲线";
  const float focus_w = ImGui::GetFont()->CalcTextSizeA(fs * 0.88f, 1e9f, 0, focus_lbl).x + fs * 1.4f;
  const float right_x = ImGui::GetWindowContentRegionMax().x - focus_w;
  if (right_x > ImGui::GetCursorPosX() + fs * 0.4f) {
    ImGui::SameLine(right_x);
    if (ui::Chip(focus_lbl, plot_only_, p.accent,
                 plot_only_ ? "恢复 3D 视口画面（快捷键 F9）" : "隐藏并暂停 3D 画面，曲线工作台铺满中央区域（快捷键 F9）")) {
      SetPlotOnly(!plot_only_);
    }
    ui::RecordTarget("plots:only");
  }
  ImGui::EndChild();

  if (plot_mode_ == 1) {
    DrawCustomPlots();
    return;
  }

  const int n = static_cast<int>(h_t_.size());
  if (n < 2) {
    ImGui::TextColored(p.text_dim, "运行后显示车速、前轮转向角、悬架行程、油门 / 制动曲线；也可点上方“自定义 X-Y (CarSim)”自由配置横纵轴。");
    return;
  }
  // Y range from the data, but never narrower than a sensible span so that
  // near-constant signals do not get magnified into noise.
  auto fit = [](const SlidingVec* const* series, int count, float min_span, bool from_zero) {
    float lo = 1e30f, hi = -1e30f;
    for (int k = 0; k < count; ++k)
      for (float v : *series[k]) { lo = std::min(lo, v); hi = std::max(hi, v); }
    if (from_zero) lo = std::min(lo, 0.0f);
    const float mid = 0.5f * (lo + hi), half = std::max(0.5f * (hi - lo) * 1.1f, 0.5f * min_span);
    ImPlot::SetupAxisLimits(ImAxis_Y1, from_zero ? std::min(lo, mid - half) : mid - half, mid + half, ImPlotCond_Always);
  };
  const ImVec2 avail = ImGui::GetContentRegionAvail();
  const float gap = ImGui::GetStyle().ItemSpacing.x;
  const float gap_y = ImGui::GetStyle().ItemSpacing.y;
  // With the algorithm's own values (self.debug): a second row (or scrollable 4-col grid + filter chips when > 4).
  const bool with_dbg = !h_dbg_.empty();
  const bool many_dbg = h_dbg_.size() > 4;
  const float chip_h = many_dbg ? fs * 1.65f : 0.0f;
  const float top_h = with_dbg
      ? (many_dbg ? std::max(fs * 5.2f, (avail.y - chip_h - gap_y * 2.0f) * 0.48f) : (avail.y - gap_y) * 0.5f)
      : avail.y;
  const ImVec2 sz((avail.x - gap * 3) / 4.0f, top_h);
  ImPlotFlags pf = ImPlotFlags_NoMenus | ImPlotFlags_NoBoxSelect;
  ImPlotSpec line;
  line.LineWeight = 2.0f;
  ImPlotAxisFlags ax = ImPlotAxisFlags_AutoFit;
  if (ImPlot::BeginPlot("车速 (km/h)", sz, pf | ImPlotFlags_NoLegend)) {
    ImPlot::SetupAxes(nullptr, nullptr, ax, ImPlotAxisFlags_None);
    const SlidingVec* sp[1] = {&h_speed_};
    fit(sp, 1, 10.0f, true);
    ImPlotSpec sp_col = line;
    sp_col.LineColor = ImPlot::GetColormapColor(0);
    ImPlotSpec sp_fill;
    sp_fill.FillColor = sp_col.LineColor;
    sp_fill.FillAlpha = ui::IsDark() ? 0.16f : 0.12f;
    ImPlot::PlotShaded("车速", h_t_.data(), h_speed_.data(), n, 0.0, sp_fill);
    ImPlot::PlotLine("车速", h_t_.data(), h_speed_.data(), n, sp_col);
    ImPlot::EndPlot();
  }
  ImGui::SameLine();
  if (ImPlot::BeginPlot("前轮转向角 (°，左为正)", sz, pf)) {
    ImPlot::SetupAxes(nullptr, nullptr, ax, ImPlotAxisFlags_None);
    const SlidingVec* steer[2] = {&h_steer_fl_, &h_steer_fr_};
    fit(steer, 2, 4.0f, false);
    ImPlot::SetupLegend(ImPlotLocation_NorthWest, ImPlotLegendFlags_Horizontal);
    ImPlot::PlotLine("左前", h_t_.data(), h_steer_fl_.data(), n, line);
    ImPlot::PlotLine("右前", h_t_.data(), h_steer_fr_.data(), n, line);
    ImPlot::EndPlot();
  }
  ImGui::SameLine();
  if (ImPlot::BeginPlot("悬架行程 (mm)", sz, pf)) {
    ImPlot::SetupAxes(nullptr, nullptr, ax, ImPlotAxisFlags_None);
    const SlidingVec* susp[4] = {&h_susp_[0], &h_susp_[1], &h_susp_[2], &h_susp_[3]};
    fit(susp, 4, 10.0f, false);
    ImPlot::SetupLegend(ImPlotLocation_NorthWest, ImPlotLegendFlags_Horizontal);
    static const char* kW[] = {"左前", "右前", "左后", "右后"};
    for (int i = 0; i < 4; ++i) ImPlot::PlotLine(kW[i], h_t_.data(), h_susp_[i].data(), n, line);
    ImPlot::EndPlot();
  }
  ImGui::SameLine();
  // What control() returned: the brake is in the .sim's unit (a pressure in MPa
  // can reach ~10), other import sets are shown as they are: Y fits the data.
  const SlidingVec* io[3] = {&h_thr_, &h_brk_, &h_u3_};
  const int n_io = imports_named_ ? 2 : std::max(1, std::min(n_imports_, 3));
  if (ImPlot::BeginPlot(imports_named_ ? "油门 / 制动###io" : "导入 1 / 2 / 3###io", sz, pf)) {
    ImPlot::SetupAxes(nullptr, nullptr, ax, ImPlotAxisFlags_None);
    fit(io, n_io, 1.1f, true);
    ImPlot::SetupLegend(ImPlotLocation_NorthWest, ImPlotLegendFlags_Horizontal);
    for (int i = 0; i < n_io; ++i)
      ImPlot::PlotLine(imports_named_ ? (i ? "制动" : "油门") : Fmt("导入 %d", i + 1).c_str(), h_t_.data(), io[i]->data(), n, line);
    ImPlot::EndPlot();
  }
  if (!with_dbg) return;

  // Compact signal toggle strip when the algorithm emits more than 4 self.debug signals.
  if (many_dbg) {
    ImGui::BeginChild("dbg_chips", ImVec2(0, chip_h), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar);
    ImGui::AlignTextToFramePadding();
    ImGui::TextColored(p.text_dim, "self.debug (%d)", static_cast<int>(h_dbg_.size()));
    ImGui::SameLine(0, fs * 0.5f);
    if (ui::Chip("全部显示", dbg_hidden_.empty(), p.accent, "显示全部 self.debug 曲线")) dbg_hidden_.clear();
    for (size_t i = 0; i < h_dbg_.size(); ++i) {
      ImGui::SameLine(0, fs * 0.3f);
      const std::string& name = h_dbg_[i].first;
      const bool shown = dbg_hidden_.find(name) == dbg_hidden_.end();
      const ImVec4 c = ImPlot::GetColormapColor(static_cast<int>(i % 6));
      ImGui::PushID(static_cast<int>(i));
      if (ui::Chip(name.c_str(), shown, c, shown ? "点击隐藏该曲线" : "点击显示该曲线")) {
        if (shown) dbg_hidden_.insert(name);
        else dbg_hidden_.erase(name);
      }
      ImGui::PopID();
    }
    ImGui::EndChild();
  }

  std::vector<size_t> vis;
  vis.reserve(h_dbg_.size());
  for (size_t i = 0; i < h_dbg_.size(); ++i)
    if (!many_dbg || dbg_hidden_.find(h_dbg_[i].first) == dbg_hidden_.end()) vis.push_back(i);
  if (vis.empty()) {
    ImGui::TextColored(p.text_dim, "已隐藏全部 self.debug 曲线，点上方“全部显示”恢复。");
    return;
  }

  auto draw_dbg_grid = [&](float grid_w, float row_h, int cols) {
    const float pw = (grid_w - gap * (cols - 1)) / static_cast<float>(cols);
    const ImVec2 ds(pw, row_h);
    for (size_t k = 0; k < vis.size(); ++k) {
      const size_t idx = vis[k];
      auto& sr = h_dbg_[idx];
      if (static_cast<int>(k) % cols != 0) ImGui::SameLine();
      const int nn = std::min(n, static_cast<int>(sr.second.size()));
      if (ImPlot::BeginPlot(Fmt("%s（算法）###dbg%d", sr.first.c_str(), static_cast<int>(idx)).c_str(), ds,
                            pf | ImPlotFlags_NoLegend)) {
        ImPlot::SetupAxes(nullptr, nullptr, ax, ImPlotAxisFlags_None);
        float lo = 1e30f, hi = -1e30f;
        for (float v : sr.second) if (std::isfinite(v)) { lo = std::min(lo, v); hi = std::max(hi, v); }
        float y_ref = 0.0f;
        if (lo <= hi) {
          const float mid = 0.5f * (lo + hi), half = std::max(0.55f * (hi - lo), std::max(1e-6f, std::fabs(mid) * 0.01f));
          y_ref = mid - half;
          ImPlot::SetupAxisLimits(ImAxis_Y1, y_ref, mid + half, ImPlotCond_Always);
        }
        const ImVec4 col = ImPlot::GetColormapColor(static_cast<int>(idx % 6));
        ImPlotSpec dshade;
        dshade.FillColor = col;
        dshade.FillAlpha = ui::IsDark() ? 0.14f : 0.10f;
        ImPlotSpec dline = line;
        dline.LineColor = col;
        const float* xs = h_t_.data() + (n - nn);
        const float* ys = sr.second.data() + (sr.second.size() - nn);
        ImPlot::PlotShaded(sr.first.c_str(), xs, ys, nn, y_ref, dshade);
        ImPlot::PlotLine(sr.first.c_str(), xs, ys, nn, dline);
        ImPlot::EndPlot();
      }
      if (k == 0) ui::RecordTarget("plots:debug");
    }
  };

  if (!many_dbg) {
    draw_dbg_grid(avail.x, top_h, static_cast<int>(vis.size()));
  } else {
    ImGui::BeginChild("dbg_scroll", ImVec2(0, 0), ImGuiChildFlags_None);
    const ImVec2 da = ImGui::GetContentRegionAvail();
    const int cols = std::min(4, static_cast<int>(vis.size()));
    const float row_h = std::max(fs * 5.2f, vis.size() <= 4 ? da.y : std::min(da.y, fs * 8.5f));
    draw_dbg_grid(da.x, row_h, cols);
    ImGui::EndChild();
  }
}

void App::DrawCustomPlots() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const float sc = ui::Scale();

  // Build unified categorized channel directory aligned 1:1 with h_t_.
  struct PlotChan {
    std::string id;
    std::string label;
    const char* group;
    const SlidingVec* vec;
  };
  const std::string au = run_info_.value("units", json::object()).value("angle", std::string("deg")) == "rad" ? "rad" : "°";
  std::vector<PlotChan> chans = {
      {"t", "时间 t (s)", "基础运动", &h_t_},
      {"speed", "车速 (km/h)", "基础运动", &h_speed_},
      {"rt", "实时倍率 (x)", "基础运动", &h_rt_},
      {"ctrl_ms", "算法耗时 (ms)", "基础运动", &h_ctrl_ms_},
      {"thr", imports_named_ ? "油门 (0..1)" : "导入 1", "控制输入", &h_thr_},
      {"brk", imports_named_ ? "制动" : "导入 2", "控制输入", &h_brk_},
      {"u3", imports_named_ ? "方向盘转角 (°)" : "导入 3", "控制输入", &h_u3_},
      {"x", "X 坐标 (m)", "位姿与车道", &h_x_},
      {"y", "Y 坐标 (m)", "位姿与车道", &h_y_},
      {"z", "Z 高度 (m)", "位姿与车道", &h_z_},
      {"yaw", "航向角 Yaw (" + au + ")", "位姿与车道", &h_yaw_},
      {"pitch", "俯仰角 Pitch (" + au + ")", "位姿与车道", &h_pitch_},
      {"roll", "侧倾角 Roll (" + au + ")", "位姿与车道", &h_roll_},
      {"lane_off", "车道横向偏离 (m)", "位姿与车道", &h_lane_off_},
      {"lane_hdg", "车道航向偏差 (" + au + ")", "位姿与车道", &h_lane_hdg_},
      {"steer_fl", "左前轮转角 (°)", "车轮与悬架", &h_steer_fl_},
      {"steer_fr", "右前轮转角 (°)", "车轮与悬架", &h_steer_fr_},
      {"susp_fl", "左前悬架行程 (mm)", "车轮与悬架", &h_susp_[0]},
      {"susp_fr", "右前悬架行程 (mm)", "车轮与悬架", &h_susp_[1]},
      {"susp_rl", "左后悬架行程 (mm)", "车轮与悬架", &h_susp_[2]},
      {"susp_rr", "右后悬架行程 (mm)", "车轮与悬架", &h_susp_[3]},
  };
  for (const auto& kv : h_exports_)
    chans.push_back({"exp:" + kv.first, kv.first + " (CarSim)", "CarSim 导出", &kv.second});
  for (const auto& kv : h_dbg_)
    chans.push_back({"dbg:" + kv.first, kv.first + " (算法)", "算法 self.debug", &kv.second});

  auto find_chan = [&](const std::string& id) -> const PlotChan* {
    for (const auto& c : chans)
      if (c.id == id) return &c;
    return nullptr;
  };
  auto label_of = [&](const std::string& id) -> std::string {
    if (const PlotChan* c = find_chan(id)) return c->label;
    if (id.rfind("exp:", 0) == 0) return id.substr(4) + " (CarSim)";
    if (id.rfind("dbg:", 0) == 0) return id.substr(4) + " (算法)";
    return id;
  };

  if (custom_plots_.empty()) custom_plots_.push_back({"t", {"speed"}, false, true, true});

  ImGui::BeginChild("cplot_grid", ImVec2(0, 0), ImGuiChildFlags_None);
  const ImVec2 avail = ImGui::GetContentRegionAvail();
  const float gap_x = ImGui::GetStyle().ItemSpacing.x;
  const float gap_y = ImGui::GetStyle().ItemSpacing.y;
  const int n_plots = static_cast<int>(custom_plots_.size());
  int cols = 1;
  if (plot_cols_ > 0) {
    cols = std::min(plot_cols_, n_plots);
  } else if (n_plots == 1) {
    cols = 1;
  } else if (n_plots == 2) {
    cols = avail.x > fs * 44.0f ? 2 : 1;
  } else if (n_plots <= 4) {
    cols = avail.x > fs * 42.0f ? 2 : 1;
  } else {
    cols = avail.x > fs * 66.0f ? 3 : (avail.x > fs * 40.0f ? 2 : 1);
  }
  const int rows = (n_plots + cols - 1) / cols;
  const float min_card_h = plot_only_ ? fs * 14.0f : fs * 11.5f;
  const float fit_h = (avail.y - gap_y * (rows - 1)) / static_cast<float>(rows);
  const float card_h = std::max(min_card_h, fit_h);
  // Account for vertical scrollbar width when cards overflow vertically.
  const float total_h = rows * card_h + (rows - 1) * gap_y;
  const float sb_w = total_h > avail.y + 1.0f ? ImGui::GetStyle().ScrollbarSize + 2.0f : 0.0f;
  const float card_w = std::max(fs * 16.0f, (avail.x - sb_w - gap_x * (cols - 1)) / static_cast<float>(cols));

  int remove_idx = -1;
  bool dirty_prefs = false;
  static std::vector<float> px, py;

  for (int idx = 0; idx < n_plots; ++idx) {
    if (idx % cols != 0) ImGui::SameLine();
    CustomPlotCfg& cfg = custom_plots_[static_cast<size_t>(idx)];
    if (cfg.y_ids.empty()) cfg.y_ids.push_back("speed");

    ImGui::PushID(idx);
    ImGui::PushStyleColor(ImGuiCol_ChildBg, p.card);
    ImGui::PushStyleColor(ImGuiCol_Border, p.card_border);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 6.0f * sc);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8 * sc, 6 * sc));
    ImGui::BeginChild("##cpcard", ImVec2(card_w, card_h),
                      ImGuiChildFlags_Borders | ImGuiChildFlags_AlwaysUseWindowPadding,
                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);

    // Compact CarSim-style axis control bar: X selector <-> Y multi-selector + 1:1 / AutoFit / Close.
    const std::string x_lbl = label_of(cfg.x_id);
    std::string y_btn_lbl = label_of(cfg.y_ids[0]);
    if (cfg.y_ids.size() > 1) y_btn_lbl += Fmt(" +%d", static_cast<int>(cfg.y_ids.size()) - 1);

    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(6 * sc, 2 * sc));
    const float ctrl_right_w = fs * (n_plots > 1 ? 6.6f : 4.8f);
    const float picker_avail = std::max(fs * 10.0f, ImGui::GetContentRegionAvail().x - ctrl_right_w - fs * 2.4f);
    const float x_w = std::clamp(picker_avail * 0.44f, fs * 5.5f, fs * 13.5f);
    const float y_w = std::clamp(picker_avail - x_w, fs * 6.0f, fs * 15.5f);

    // X-axis picker button
    if (ImGui::Button(Fmt("X: %s  " ICON_FA_CARET_DOWN "##xbtn", x_lbl.c_str()).c_str(), ImVec2(x_w, 0))) {
      plot_var_filter_.clear();
      ImGui::OpenPopup("xpick");
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("横坐标 (X 轴)：%s\n点击更换任意遥测 / CarSim 导出 / 调试变量", x_lbl.c_str());

    // Swap X <-> Y[0]
    ImGui::SameLine(0, 3 * sc);
    if (ImGui::Button(ICON_FA_ARROW_RIGHT_ARROW_LEFT "##swap")) {
      std::swap(cfg.x_id, cfg.y_ids[0]);
      if (cfg.x_id == "t") cfg.equal_aspect = false;
      dirty_prefs = true;
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("互换横纵坐标变量");

    // Y-axis multi-picker button
    ImGui::SameLine(0, 3 * sc);
    if (ImGui::Button(Fmt("Y: %s  " ICON_FA_CARET_DOWN "##ybtn", y_btn_lbl.c_str()).c_str(), ImVec2(y_w, 0))) {
      plot_var_filter_.clear();
      ImGui::OpenPopup("ypick");
    }
    if (ImGui::IsItemHovered()) {
      std::string tip = "纵坐标 (Y 轴，支持多选叠加)：";
      for (const auto& yid : cfg.y_ids) tip += "\n  · " + label_of(yid);
      ImGui::SetTooltip("%s", tip.c_str());
    }

    // Right mini toggles: 1:1 equal aspect, AutoFit, Close
    const float r_start = ImGui::GetWindowContentRegionMax().x - ctrl_right_w;
    if (r_start > ImGui::GetCursorPosX()) ImGui::SameLine(r_start);
    else ImGui::SameLine(0, 4 * sc);

    if (cfg.equal_aspect) {
      ImGui::PushStyleColor(ImGuiCol_Button, ui::WithAlpha(p.accent, ui::IsDark() ? 0.30f : 0.18f));
      ImGui::PushStyleColor(ImGuiCol_Text, p.accent);
    }
    if (ImGui::Button("1:1##eq")) {
      cfg.equal_aspect = !cfg.equal_aspect;
      dirty_prefs = true;
    }
    if (cfg.equal_aspect) ImGui::PopStyleColor(2);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("1:1 等比例坐标（适合 X-Y 平面轨迹图）");

    ImGui::SameLine(0, 3 * sc);
    if (cfg.auto_fit) {
      ImGui::PushStyleColor(ImGuiCol_Button, ui::WithAlpha(p.accent, ui::IsDark() ? 0.28f : 0.16f));
      ImGui::PushStyleColor(ImGuiCol_Text, p.accent);
    }
    if (ImGui::Button(cfg.auto_fit ? ICON_FA_EXPAND "##af" : ICON_FA_LOCK "##af")) {
      cfg.auto_fit = !cfg.auto_fit;
      dirty_prefs = true;
    }
    if (cfg.auto_fit) ImGui::PopStyleColor(2);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("%s", cfg.auto_fit ? "自动缩放（开启）：点击暂停自动缩放，方便框选/滚轮放大细节"
                                           : "手动缩放（已锁定）：左键拖曳平移、右键框选放大、双击复位；点击恢复自动缩放");

    if (n_plots > 1) {
      ImGui::SameLine(0, 3 * sc);
      if (ImGui::Button(ICON_FA_XMARK "##rm")) remove_idx = idx;
      if (ImGui::IsItemHovered()) ImGui::SetTooltip("关闭此图表");
    }
    ImGui::PopStyleVar();

    // X-axis variable picker popup (searchable + grouped)
    if (ImGui::BeginPopup("xpick")) {
      ImGui::SetNextItemWidth(fs * 17.5f);
      if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
      InputStrHint("##xf", ICON_FA_MAGNIFYING_GLASS " 搜索横坐标变量...", plot_var_filter_);
      ImGui::Separator();
      ImGui::BeginChild("xlist", ImVec2(fs * 17.5f, fs * 17.0f));
      const char* last_grp = nullptr;
      for (const auto& c : chans) {
        if (!ContainsIcase(c.label, plot_var_filter_) && !ContainsIcase(c.id, plot_var_filter_) &&
            !ContainsIcase(c.group, plot_var_filter_))
          continue;
        if (!last_grp || std::string(last_grp) != c.group) {
          last_grp = c.group;
          ImGui::PushStyleColor(ImGuiCol_Text, p.accent);
          ImGui::TextUnformatted(c.group);
          ImGui::PopStyleColor();
        }
        const bool sel = cfg.x_id == c.id;
        if (ImGui::Selectable(("  " + c.label + "##" + c.id).c_str(), sel)) {
          cfg.x_id = c.id;
          const bool is_xy = (c.id == "x" && !cfg.y_ids.empty() && cfg.y_ids[0] == "y") ||
                             (c.id == "exp:Xo" && !cfg.y_ids.empty() && cfg.y_ids[0] == "exp:Yo");
          if (is_xy) cfg.equal_aspect = true;
          else if (c.id == "t") cfg.equal_aspect = false;
          dirty_prefs = true;
          ImGui::CloseCurrentPopup();
        }
      }
      ImGui::EndChild();
      ImGui::EndPopup();
    }

    // Y-axis multi-variable picker popup (searchable + grouped checkboxes)
    if (ImGui::BeginPopup("ypick")) {
      ImGui::SetNextItemWidth(fs * 14.0f);
      if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
      InputStrHint("##yf", ICON_FA_MAGNIFYING_GLASS " 搜索纵坐标变量...", plot_var_filter_);
      ImGui::SameLine();
      if (ImGui::SmallButton("仅留首项") && cfg.y_ids.size() > 1) {
        cfg.y_ids.resize(1);
        dirty_prefs = true;
      }
      ImGui::TextColored(p.text_dim, "已选 %d 条纵轴曲线（可多选叠加）", static_cast<int>(cfg.y_ids.size()));
      ImGui::Separator();
      ImGui::BeginChild("ylist", ImVec2(fs * 19.0f, fs * 17.5f));
      const char* last_grp = nullptr;
      for (const auto& c : chans) {
        if (!ContainsIcase(c.label, plot_var_filter_) && !ContainsIcase(c.id, plot_var_filter_) &&
            !ContainsIcase(c.group, plot_var_filter_))
          continue;
        if (!last_grp || std::string(last_grp) != c.group) {
          last_grp = c.group;
          ImGui::PushStyleColor(ImGuiCol_Text, p.accent);
          ImGui::TextUnformatted(c.group);
          ImGui::PopStyleColor();
        }
        auto it = std::find(cfg.y_ids.begin(), cfg.y_ids.end(), c.id);
        bool checked = it != cfg.y_ids.end();
        if (ImGui::Checkbox((c.label + "##y_" + c.id).c_str(), &checked)) {
          if (checked && it == cfg.y_ids.end()) {
            cfg.y_ids.push_back(c.id);
            const bool is_xy = (cfg.x_id == "x" && c.id == "y") || (cfg.x_id == "exp:Xo" && c.id == "exp:Yo");
            if (is_xy && cfg.y_ids.size() == 1) cfg.equal_aspect = true;
            dirty_prefs = true;
          } else if (!checked && it != cfg.y_ids.end() && cfg.y_ids.size() > 1) {
            cfg.y_ids.erase(it);
            dirty_prefs = true;
          }
        }
      }
      ImGui::EndChild();
      ImGui::EndPopup();
    }

    // Main interactive ImPlot canvas
    const ImVec2 plot_sz = ImGui::GetContentRegionAvail();
    ImPlotFlags pflags = ImPlotFlags_Crosshairs;
    if (cfg.equal_aspect) pflags |= ImPlotFlags_Equal;
    if (cfg.y_ids.size() <= 1) pflags |= ImPlotFlags_NoLegend;
    const ImPlotAxisFlags axf = cfg.auto_fit ? ImPlotAxisFlags_AutoFit : ImPlotAxisFlags_None;
    const std::string y_axis_lbl = cfg.y_ids.size() == 1 ? label_of(cfg.y_ids[0]) : std::string();
    ImPlot::PushStyleVar(ImPlotStyleVar_FitPadding, ImVec2(0.05f, 0.08f));
    if (ImPlot::BeginPlot(Fmt("##cp_%d", idx).c_str(), plot_sz, pflags)) {
      ImPlot::SetupAxes(x_lbl.c_str(), y_axis_lbl.empty() ? nullptr : y_axis_lbl.c_str(), axf, axf);
      if (cfg.y_ids.size() > 1) ImPlot::SetupLegend(ImPlotLocation_NorthWest, ImPlotLegendFlags_Horizontal);

      const PlotChan* xc = find_chan(cfg.x_id);
      const bool is_time = cfg.x_id == "t";
      if (xc && xc->vec && xc->vec->size() >= 2) {
        const SlidingVec& xv = *xc->vec;
        const size_t nx = xv.size();
        for (size_t yi = 0; yi < cfg.y_ids.size(); ++yi) {
          const PlotChan* yc = find_chan(cfg.y_ids[yi]);
          if (!yc || !yc->vec || yc->vec->size() < 2) continue;
          const SlidingVec& yv = *yc->vec;
          const size_t ny = yv.size();
          const size_t m = std::min(nx, ny);
          const size_t ox = nx - m, oy = ny - m;
          px.clear();
          py.clear();
          px.reserve(m);
          py.reserve(m);
          float ymin = 1e30f;
          for (size_t k = 0; k < m; ++k) {
            const float vx = xv[ox + k], vy = yv[oy + k];
            if (std::isfinite(vx) && std::isfinite(vy)) {
              px.push_back(vx);
              py.push_back(vy);
              ymin = std::min(ymin, vy);
            }
          }
          if (px.size() < 2) continue;
          const ImVec4 col = ImPlot::GetColormapColor(static_cast<int>(yi % 6));
          const std::string slbl = yc->label;
          if (is_time && cfg.y_ids.size() == 1 && cfg.shaded) {
            ImPlotSpec shade;
            shade.FillColor = col;
            shade.FillAlpha = ui::IsDark() ? 0.15f : 0.11f;
            ImPlot::PlotShaded(slbl.c_str(), px.data(), py.data(), static_cast<int>(px.size()),
                               ymin >= 0.0f ? 0.0 : static_cast<double>(ymin), shade);
          }
          ImPlotSpec lspec;
          lspec.LineWeight = 2.0f;
          lspec.LineColor = col;
          ImPlot::PlotLine(slbl.c_str(), px.data(), py.data(), static_cast<int>(px.size()), lspec);
          // On non-time X-Y plots (trajectory / phase portrait / handling diagram), highlight the live operating point.
          if (!is_time) {
            ImPlotSpec mspec;
            mspec.Marker = ImPlotMarker_Circle;
            mspec.MarkerSize = 5.5f * sc;
            mspec.MarkerFillColor = col;
            mspec.MarkerLineColor = ImVec4(1, 1, 1, 0.95f);
            ImPlot::PlotScatter(Fmt("##cur_%zu", yi).c_str(), &px.back(), &py.back(), 1, mspec);
          }
        }
      }
      ImPlot::EndPlot();
    }
    ImPlot::PopStyleVar();

    ImGui::EndChild();
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor(2);
    ImGui::PopID();
  }

  if (remove_idx >= 0 && custom_plots_.size() > 1) {
    custom_plots_.erase(custom_plots_.begin() + remove_idx);
    dirty_prefs = true;
  }
  if (dirty_prefs) SavePrefs();
  ImGui::EndChild();
}

void App::DrawVehicleState() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const bool have = !last_tel_.empty();
  ImGui::BeginChild("vstate", ImVec2(0, 0));
  if (ImGui::BeginTable("vs", 4, ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingStretchSame)) {
    ImGui::TableNextRow();
    // Readouts
    ImGui::TableSetColumnIndex(0);
    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float tw = (ImGui::GetContentRegionAvail().x - gap) / 2.0f;
    ui::KpiTile("车速", have ? Fmt("%.1f", last_tel_.value("speed_kmh", 0.0)).c_str() : "-", "km/h", tw);
    ImGui::SameLine();
    ui::KpiTile("仿真时间", have ? Fmt("%.2f", last_tel_.value("t", 0.0)).c_str() : "-", "s", tw);
    ui::KpiTile("实时倍率", have ? Fmt("%.2f", last_tel_.value("rt_factor", 0.0)).c_str() : "-", "x", tw);
    ImGui::SameLine();
    ui::KpiTile("帧", have ? Fmt("%d", last_tel_.value("frame", 0)).c_str() : "-", "", tw);
    // The user's control() alone (CarSim runs with an algorithm): this frame and the longest so far.
    const bool ctrl = have && last_tel_.contains("ctrl_ms");
    ui::KpiTile("算法耗时  本帧 / 最长", ctrl ? Fmt("%.2f / %.2f", last_tel_.value("ctrl_ms", 0.0), last_tel_.value("ctrl_ms_max", 0.0)).c_str() : "-",
                "ms", tw * 2 + gap);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("你的 control() 每次调用花的时间（不含 CarSim、CARLA 和准备 scene 的时间）。\n"
                        "比仿真步长（%.0f ms）长时，仿真就跑不到实时。运行结束时输出页有平均和最长值。",
                        run_info_.value("frame_dt", cfg_["sync"].value("frame_dt", 0.02)) * 1000.0);
    // Controls
    ImGui::TableSetColumnIndex(1);
    ImGui::TextColored(p.text_dim, ICON_FA_SLIDERS "  控制输入");
    const json a = have ? last_tel_["action"] : json::array();
    const bool cosim = last_tel_.value("dynamics", std::string()) == "CarSim";
    if (imports_named_) {
      const float thr = a.size() > 0 ? static_cast<float>(appui::NumAt(a, 0)) : 0.0f, brk = a.size() > 1 ? static_cast<float>(appui::NumAt(a, 1)) : 0.0f;
      const float sw = a.size() > 2 ? static_cast<float>(appui::NumAt(a, 2)) : 0.0f;
      // + = left (CarSim's sign); the bar runs from +1 (left) to -1 (right).
      const float steer = cosim ? sw / std::max(1.0f, cfg_["sync"].value("steering_wheel_max_deg", 540.0f)) : -sw;
      ControlBar("油门", thr, 0, 1, p.success, false);
      ControlBar("制动", brk, 0, BrakeTop(h_brk_, brk), p.danger, false);
      ImGui::BeginGroup();
      ControlBar("转向", steer, 1, -1, p.accent, true);
      ImGui::EndGroup();
      if (ImGui::IsItemHovered()) ImGui::SetTooltip("方向盘转角 / 最大转角，左为正（CarSim 的符号）");
    } else {
      // Not the default [油门, 制动, 方向盘]: the first imports as control() returned them.
      const SlidingVec* hist[3] = {&h_thr_, &h_brk_, &h_u3_};
      for (int i = 0; i < std::min(n_imports_, 3); ++i) {
        const float v = static_cast<float>(appui::NumAt(a, static_cast<size_t>(i)));
        float lo = 0, hi = 1;
        const bool centred = ImportRange(*hist[i], v, &lo, &hi);
        ControlBar(Fmt("导入 %d", i + 1).c_str(), v, lo, hi, p.accent, centred);
      }
      if (n_imports_ > 3) ImGui::TextColored(p.text_dim, "共 %d 个导入，这里显示前 3 个", n_imports_);
    }
    if (collect_stats_.contains("frames")) {
      ImGui::TextColored(p.text_dim, ICON_FA_DATABASE "  采集 %d 帧  %.1f MB", collect_stats_.value("frames", 0),
                         collect_stats_.value("bytes", 0.0) / 1e6);
      const int maxf = cfg_["collect"].value("max_frames", 0);
      if (maxf > 0) ImGui::ProgressBar(std::min(1.0f, collect_stats_.value("frames", 0) / static_cast<float>(maxf)), ImVec2(-1, fs * 0.5f), "");
    }
    // Pose: the scene's ego, in CarSim's global frame (origin on the spawn
    // point, x along its heading, y left) and the run's units, like Xo / Yo / Yaw.
    ImGui::TableSetColumnIndex(2);
    ImGui::PushStyleColor(ImGuiCol_Text, p.text_dim);
    ImGui::TextWrapped(ICON_FA_LOCATION_CROSSHAIRS "  位姿 · CarSim 全局坐标（原点 = 出生点，y 向左）");
    ImGui::PopStyleColor();
    ui::RecordTarget("vstate:pose");
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("CarSim 参考点在 CarSim 全局坐标系里的位置：原点 = 出生点，x 沿出生点方向，y 向左，z 向上；\n"
                        "和导出变量 Xo、Yo、Yaw 对应。航向左为正，俯仰正 = 低头，侧倾正 = 右侧下沉；角度单位按“CarSim 动力学”页");
    if (ImGui::BeginTable("pose", 2, ImGuiTableFlags_SizingStretchSame | ImGuiTableFlags_RowBg)) {
      const std::string au = run_info_.value("units", json::object()).value("angle", std::string("deg")) == "rad" ? "rad" : "°";
      const std::string names[] = {"X m", "Y m", "Z m", "航向 " + au, "俯仰 " + au, "侧倾 " + au};
      static const char* kKeys[] = {"X", "Y", "Z", "Yaw", "Pitch", "Roll"};
      const json none = json::object();
      const json& eg = last_scene_.is_object() && last_scene_.contains("ego") && last_scene_["ego"].is_object() ? last_scene_["ego"] : none;
      for (int i = 0; i < 6; ++i) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextColored(p.text_dim, "%s", names[i].c_str());
        ImGui::TableSetColumnIndex(1);
        if (ui::GetFonts().mono) ImGui::PushFont(ui::GetFonts().mono);
        const auto it = eg.find(kKeys[i]);
        if (have && it != eg.end() && it->is_number()) ImGui::Text("%10.2f", it->get<double>()); else ImGui::TextDisabled("%10s", "-");
        if (ui::GetFonts().mono) ImGui::PopFont();
      }
      ImGui::EndTable();
    }
    // Wheels
    ImGui::TableSetColumnIndex(3);
    ImGui::TextColored(p.text_dim, ICON_FA_CIRCLE_DOT "  车轮（转向左为正）");
    if (ImGui::BeginTable("wheels", 4, ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchSame)) {
      ImGui::TableSetupColumn("");
      ImGui::TableSetupColumn("转向 °");
      ImGui::TableSetupColumn("转角 °");
      ImGui::TableSetupColumn("悬架 mm");
      ImGui::TableHeadersRow();
      static const char* kW[] = {"左前", "右前", "左后", "右后"};
      const json empty = json::array();
      const json& st = have ? last_tel_["wheel_steer"] : empty;
      const json& ro = have ? last_tel_["wheel_rotation"] : empty;
      const json& su = have ? last_tel_["wheel_suspension_mm"] : empty;
      for (size_t i = 0; i < 4; ++i) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0); ImGui::TextColored(p.text_dim, "%s", kW[i]);
        if (ui::GetFonts().mono) ImGui::PushFont(ui::GetFonts().mono);
        // CARLA's wheel angle (+ = right) shown + = left; 0 - x: no "-0.00" for a straight wheel.
        ImGui::TableSetColumnIndex(1); if (i < st.size()) ImGui::Text("%+7.2f", 0.0 - appui::NumAt(st, i)); else ImGui::TextDisabled("   -");
        ImGui::TableSetColumnIndex(2); if (i < ro.size()) ImGui::Text("%6.0f", appui::NumAt(ro, i)); else ImGui::TextDisabled("   -");
        ImGui::TableSetColumnIndex(3); if (i < su.size()) ImGui::Text("%+6.1f", appui::NumAt(su, i)); else ImGui::TextDisabled("   -");
        if (ui::GetFonts().mono) ImGui::PopFont();
      }
      ImGui::EndTable();
    }
    ImGui::EndTable();
  }
  ImGui::EndChild();
}

// The obstacles and lane around the ego, in CarSim's frames: a bird's-eye
// view (x forward = up, y left = left) and the list of objects.
// --------------------------------------------------------------------------
// 轨迹: the lines the control algorithm hands in self.draw (e.g. KMPPI's
// candidate rollouts), top-down in its ego frame: forward to the right, left
// up, the lane from the scene. Lateral distances are magnified (by default
// to fit the lines' own lateral range, labelled on the plot): a spread of a
// metre over 30 m is invisible at true scale.
void App::DrawDrawTab() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  static const int kMags[] = {0, 1, 5, 10, 20};
  static const char* kMagNames[] = {"自动（铺满线的范围）", "×1（真实比例）", "×5", "×10", "×20"};
  int mi = 0;
  for (int i = 0; i < 5; ++i) if (kMags[i] == draw_mag_) mi = i;
  ImGui::AlignTextToFramePadding();
  ImGui::TextUnformatted("横向放大");
  ImGui::SameLine();
  ImGui::SetNextItemWidth(fs * 11);
  if (ImGui::Combo("##drawmag", &mi, kMagNames, 5)) draw_mag_ = kMags[mi];
  ui::RecordTarget("draw:mag");
  ImGui::SameLine();
  ImGui::TextColored(p.text_dim, "控制算法用 self.draw 画的线（控制算法编写指南 15.4 节）· %d 条", static_cast<int>(draw_.size()));

  const ImVec2 o = ImGui::GetCursorScreenPos();
  const ImVec2 sz(std::max(50.0f, ImGui::GetContentRegionAvail().x), std::max(50.0f, ImGui::GetContentRegionAvail().y));
  ImGui::InvisibleButton("##drawcanvas", sz);
  ui::RecordTarget("draw:canvas");
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec2 e(o.x + sz.x, o.y + sz.y);
  dl->AddRectFilled(o, e, ImGui::GetColorU32(ImVec4(0.08f, 0.09f, 0.10f, 1)));
  dl->PushClipRect(o, e, true);
  if (draw_.empty()) {
    const char* msg = "运行时，控制算法用 self.draw 画的线显示在这里（例如 KMPPI 的候选轨迹）";
    const ImVec2 ts = ImGui::CalcTextSize(msg);
    dl->AddText(ImVec2(o.x + (sz.x - ts.x) * 0.5f, o.y + (sz.y - ts.y) * 0.5f), ImGui::GetColorU32(p.text_dim), msg);
    dl->PopClipRect();
    return;
  }
  // Extent: forward from a little behind the reference point to the farthest point;
  // sideways the lines' own range (the lane may reach past it: clipped).
  double xmax = 20.0, ylo = 1e9, yhi = -1e9;
  for (const json& ln : draw_)
    if (ln.contains("points") && ln["points"].is_array())
      for (const json& q : ln["points"])
        if (q.is_array() && q.size() >= 2) {
          xmax = std::max(xmax, appui::NumAt(q, 0) + 3.0);
          ylo = std::min(ylo, appui::NumAt(q, 1));
          yhi = std::max(yhi, appui::NumAt(q, 1));
        }
  if (ylo > yhi) ylo = yhi = 0.0;
  const double ymid = 0.5 * (ylo + yhi), yspan = std::max(0.2, 0.5 * (yhi - ylo)) * 1.15;  // half range, 15 % margin
  const json lane = last_scene_.is_object() && last_scene_.contains("lane") && last_scene_["lane"].is_object()
                        ? last_scene_["lane"] : json();
  const double half_lane = lane.is_object() ? JNum(lane, "width", 3.5) * 0.5 : 0.0;
  const double xmin = -6.0;
  const float pad = fs * 1.2f;
  const double s = (sz.x - 2 * pad) / (xmax - xmin);  // px per metre forward
  const double mag = draw_mag_ > 0 ? draw_mag_ : std::max(1.0, (sz.y * 0.5 - pad) / (yspan * s));
  // Auto: the lines' middle in the middle of the plot; a fixed scale: the reference point's line.
  const double yc = draw_mag_ > 0 ? 0.0 : ymid;
  const float cy = o.y + sz.y * 0.5f;
  auto to = [&](double x, double y) {
    return ImVec2(static_cast<float>(o.x + pad + (x - xmin) * s), static_cast<float>(cy - (y - yc) * s * mag));
  };
  const double yr = (sz.y * 0.5) / (s * mag);  // lateral half range on the plot, m
  // Grid: every 10 m forward, every 0.5 m (or 1 m) sideways.
  const ImU32 grid = ImGui::GetColorU32(ImVec4(1, 1, 1, 0.07f)), label = ImGui::GetColorU32(ImVec4(1, 1, 1, 0.35f));
  const float ls = fs * 0.72f;
  for (double x = 0; x <= xmax; x += 10) {
    dl->AddLine(ImVec2(to(x, 0).x, o.y), ImVec2(to(x, 0).x, e.y), grid);
    dl->AddText(ImGui::GetFont(), ls, ImVec2(to(x, 0).x + 3, e.y - ls - 3), label, Fmt("%.0f m", x).c_str());
  }
  // Sideways grid: a step of 0.1 / 0.2 / 0.5 / 1 / 2 m, about 2 font heights apart.
  double ystep = 0.1;
  for (double st : {0.1, 0.2, 0.5, 1.0, 2.0, 5.0}) { ystep = st; if (st * s * mag >= fs * 2.0) break; }
  for (double y = std::ceil((yc - yr) / ystep) * ystep; y <= yc + yr; y += ystep) {
    const float py = to(0, y).y;
    const bool zero = std::fabs(y) < ystep * 0.01;
    dl->AddLine(ImVec2(o.x, py), ImVec2(e.x, py), zero ? ImGui::GetColorU32(ImVec4(1, 1, 1, 0.15f)) : grid);
    dl->AddText(ImGui::GetFont(), ls, ImVec2(o.x + 3, py - ls - 1), label, Fmt(ystep < 0.5 ? "%+.1f m" : "%+.1f m", zero ? 0.0 : y).c_str());
  }
  // The lane (the scene's centre line and its edges).
  if (lane.is_object() && lane.contains("center_rel") && lane["center_rel"].is_array()) {
    std::vector<std::pair<double, double>> pts;
    for (const json& q : lane["center_rel"])
      if (q.is_array() && q.size() >= 2) pts.emplace_back(appui::NumAt(q, 0), appui::NumAt(q, 1));
    std::vector<ImVec2> c, l, r;
    for (size_t i = 0; i < pts.size(); ++i) {
      const size_t i0 = i + 1 < pts.size() ? i : (i ? i - 1 : 0), i1 = std::min(i0 + 1, pts.size() - 1);
      double dx = pts[i1].first - pts[i0].first, dy = pts[i1].second - pts[i0].second;
      const double n = std::max(1e-6, std::sqrt(dx * dx + dy * dy));
      dx /= n; dy /= n;
      c.push_back(to(pts[i].first, pts[i].second));
      l.push_back(to(pts[i].first - dy * half_lane, pts[i].second + dx * half_lane));
      r.push_back(to(pts[i].first + dy * half_lane, pts[i].second - dx * half_lane));
    }
    if (c.size() > 1) {
      dl->AddPolyline(l.data(), static_cast<int>(l.size()), ImGui::GetColorU32(ImVec4(1, 1, 1, 0.45f)), 0, 1.5f);
      dl->AddPolyline(r.data(), static_cast<int>(r.size()), ImGui::GetColorU32(ImVec4(1, 1, 1, 0.45f)), 0, 1.5f);
      dl->AddPolyline(c.data(), static_cast<int>(c.size()), ImGui::GetColorU32(ui::WithAlpha(p.warning, 0.35f)), 0, 1.0f);
    }
  }
  // The algorithm's lines, in its order (the last on top); a single point is a dot.
  for (const json& ln : draw_) {
    if (!ln.contains("points") || !ln["points"].is_array()) continue;
    const json col = ln.value("color", json::array({255, 255, 255}));
    const ImU32 cu = IM_COL32(col.size() > 0 ? col[0].get<int>() : 255, col.size() > 1 ? col[1].get<int>() : 255,
                              col.size() > 2 ? col[2].get<int>() : 255, 230);
    const double w = JNum(ln, "width", 0.05);
    std::vector<ImVec2> q;
    for (const json& pt : ln["points"])
      if (pt.is_array() && pt.size() >= 2) q.push_back(to(appui::NumAt(pt, 0), appui::NumAt(pt, 1)));
    // Widths are the CARLA line widths (m): thin here, so the thick ones do not hide the rest.
    if (q.size() == 1)
      dl->AddCircleFilled(q[0], std::clamp(static_cast<float>(w * 20.0), 1.5f, 3.5f) * ui::Scale(), cu);
    else if (q.size() > 1)
      dl->AddPolyline(q.data(), static_cast<int>(q.size()), cu, 0, std::clamp(static_cast<float>(w * 22.0), 1.0f, 3.0f) * ui::Scale());
  }
  // The reference point (CarSim's origin): a small arrow forward.
  const ImVec2 r0 = to(0, 0);
  const float a = fs * 0.55f;
  dl->AddTriangleFilled(ImVec2(r0.x + a, r0.y), ImVec2(r0.x - a * 0.6f, r0.y - a * 0.6f), ImVec2(r0.x - a * 0.6f, r0.y + a * 0.6f),
                        ImGui::GetColorU32(p.accent));
  dl->PopClipRect();
  const std::string cap = Fmt("俯视 · x 向前（右）· y 向左（上）· 横向 ×%.1f（纵向真实比例）· 三角 = 参考点", mag);
  dl->AddText(ImGui::GetFont(), fs * 0.78f, ImVec2(o.x + fs * 0.4f, o.y + fs * 0.3f), ImGui::GetColorU32(ImVec4(1, 1, 1, 0.75f)),
              cap.c_str());
  ui::RecordTarget("draw:lines");
}

void App::DrawSceneTab() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const json& sc = last_scene_;
  if (!sc.is_object() || !sc.contains("objects")) {
    ImGui::TextColored(p.text_dim, "运行后显示自车 50 m 内的车辆、行人和停放车辆，以及前方车道（CarSim 坐标系和单位）。");
    ImGui::TextColored(p.text_dim, "控制算法收到哪些量在“场景信息”页勾选；算法里写 control(exports, t, dt, scene) 就能用。");
    return;
  }
  // In the units of the run that sent it (the CarSim page may have changed since).
  const json units = run_info_.value("units", json::object());
  const std::string su = units.value("speed", std::string("km/h")), au = units.value("angle", std::string("deg"));
  const ImVec2 avail = ImGui::GetContentRegionAvail();
  const float bev = std::max(fs * 8.0f, std::min(avail.y, avail.x * 0.4f));
  ImGui::BeginChild("scene_bev", ImVec2(bev, avail.y));
  DrawSceneBev(sc, ImVec2(bev, avail.y));
  ImGui::EndChild();
  ImGui::SameLine();
  ImGui::BeginChild("scene_list", ImVec2(0, avail.y));
  const json& objs = sc["objects"];
  const int total = sc.value("n_objects", static_cast<int>(objs.size()));
  std::string head = Fmt("50 m 内 %d 个障碍物", total);
  if (total > static_cast<int>(objs.size())) head += Fmt("（下表是最近的 %d 个）", static_cast<int>(objs.size()));
  if (sc.contains("lane") && sc["lane"].is_object()) {
    const json& ln = sc["lane"];
    head += Fmt("  ·  车道宽 %.1f m，偏离中心 %+.2f m，航向偏差 %+.1f %s", JNum(ln, "width"), JNum(ln, "offset"),
                JNum(ln, "heading_err"), au.c_str());
    if (ln.contains("speed_limit") && ln["speed_limit"].is_number()) head += Fmt("，限速 %.0f %s", JNum(ln, "speed_limit"), su.c_str());
    const std::string light = ln.contains("light_state") && ln["light_state"].is_string() ? ln["light_state"].get<std::string>() : "";
    if (!light.empty())
      head += Fmt("，前方%s %.0f m", light == "red" ? "红灯" : light == "yellow" ? "黄灯" : "绿灯", JNum(ln, "light_dist"));
    if (ln.value("in_junction", false)) head += "，路口内";
  }
  ImGui::TextColored(p.text_dim, "%s", head.c_str());
  ImGui::Checkbox("隐藏停放车辆", &scene_moving_only_);
  ui::RecordTarget("scene:moving_only");
  if (sc.contains("sensors") && sc["sensors"].is_object() && !sc["sensors"].empty()) {
    ImGui::SameLine(0, fs);
    std::string s = "给算法的传感器：";
    for (auto& kv : sc["sensors"].items()) {
      const json& v = kv.value();
      std::string shape;
      if (v.contains("shape") && v["shape"].is_array())
        for (const json& d : v["shape"]) shape += (shape.empty() ? "" : "×") + d.dump();
      else if (v.contains("shape") && v["shape"].is_number()) shape = Fmt("%d 个事件", v["shape"].get<int>());
      s += Fmt("%s %s  ", kv.key().c_str(), shape.empty() ? "无数据" : shape.c_str());
    }
    ImGui::TextColored(p.text_dim, "%s", s.c_str());
  }
  if (sc.contains("collisions") && sc["collisions"].is_array() && !sc["collisions"].empty()) {
    std::string s = ICON_FA_CAR_BURST "  碰撞：";
    for (const json& c : sc["collisions"]) s += c.value("model", std::string()) + "  ";
    ImGui::TextColored(p.danger, "%s", s.c_str());
  }
  std::string hover;
  const ImGuiTableFlags tf = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollY |
                             ImGuiTableFlags_SizingStretchProp;
  const std::string c_vx = "rel_vx " + su, c_vy = "rel_vy " + su, c_sp = "Speed " + su;
  if (ImGui::BeginTable("scene_objs", 10, tf, ImVec2(0, ImGui::GetContentRegionAvail().y))) {
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn("id", 0, 0.9f);
    ImGui::TableSetupColumn("类型", 0, 0.9f);
    ImGui::TableSetupColumn("model", 0, 2.2f);
    ImGui::TableSetupColumn("rel_x m", 0, 1.0f);
    ImGui::TableSetupColumn("rel_y m", 0, 1.0f);
    ImGui::TableSetupColumn("dist m", 0, 1.0f);
    ImGui::TableSetupColumn("gap m", 0, 1.0f);
    ImGui::TableSetupColumn(c_vx.c_str(), 0, 1.2f);
    ImGui::TableSetupColumn(c_vy.c_str(), 0, 1.2f);
    ImGui::TableSetupColumn(c_sp.c_str(), 0, 1.2f);
    ImGui::TableHeadersRow();
    ImFont* mono = ui::GetFonts().mono;
    for (const json& o : objs) {
      if (scene_moving_only_ && o.value("parked", false)) continue;
      const std::string id = JId(o);
      ImGui::TableNextRow();
      if (id == scene_hover_) ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, ImGui::GetColorU32(ui::WithAlpha(p.accent, 0.25f)));
      ImGui::TableSetColumnIndex(0);
      ImGui::Selectable(Fmt("##row%s", id.c_str()).c_str(), false,
                        ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap);
      if (ImGui::IsItemHovered()) hover = id;
      ImGui::SameLine(0, 0);
      // Map objects have 20-digit ids: show the end, which tells them apart.
      ImGui::TextColored(p.text_dim, "%s", id.size() > 8 ? ("…" + id.substr(id.size() - 6)).c_str() : id.c_str());
      if (id.size() > 8 && ImGui::IsItemHovered()) ImGui::SetTooltip("id %s", id.c_str());
      ImGui::TableSetColumnIndex(1);
      const bool walker = o.value("type", std::string()) == "walker";
      ImGui::TextColored(SceneColor(o), "%s", walker ? "行人" : o.value("parked", false) ? "停放车辆" : "车辆");
      ImGui::TableSetColumnIndex(2);
      ImGui::TextUnformatted(o.value("model", std::string()).c_str());
      if (mono) ImGui::PushFont(mono);
      const char* keys[] = {"rel_x", "rel_y", "dist", "gap", "rel_vx", "rel_vy", "Speed"};
      for (int k = 0; k < 7; ++k) {
        ImGui::TableSetColumnIndex(3 + k);
        ImGui::Text(k == 2 || k == 3 || k == 6 ? "%7.1f" : "%+7.1f", JNum(o, keys[k]));
      }
      if (mono) ImGui::PopFont();
    }
    ImGui::EndTable();
  }
  scene_hover_ = hover;
  ImGui::EndChild();
}

void App::DrawSceneBev(const json& sc, ImVec2 size) {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec2 o = ImGui::GetCursorScreenPos();
  const ImVec2 e(o.x + size.x, o.y + size.y);
  dl->AddRectFilled(o, e, ImGui::GetColorU32(ImVec4(0.05f, 0.06f, 0.07f, 1)), 3.0f);
  dl->PushClipRect(o, e, true);
  const double range = 50.0;
  const json units = run_info_.value("units", json::object());  // of the run that sent this scene
  const bool rad = units.value("angle", std::string("deg")) == "rad";
  const double to_rad = rad ? 1.0 : 3.14159265 / 180.0;
  // Origin = CarSim reference point, a little below the centre: more room ahead.
  const ImVec2 ego(o.x + size.x * 0.5f, o.y + size.y * 0.62f);
  const float k = static_cast<float>(std::min(size.x * 0.5, size.y * 0.62) / range);
  auto to = [&](double x, double y) { return ImVec2(ego.x - static_cast<float>(y) * k, ego.y - static_cast<float>(x) * k); };
  for (int r = 10; r <= range; r += 10)
    dl->AddCircle(ego, r * k, ImGui::GetColorU32(ImVec4(1, 1, 1, r % 50 == 0 ? 0.10f : 0.045f)), 64);
  if (sc.contains("lane") && sc["lane"].is_object() && sc["lane"].contains("center_rel")) {
    const json& ln = sc["lane"];
    const double half = JNum(ln, "width", 3.5) * 0.5;
    std::vector<std::pair<double, double>> pts;
    for (const json& q : ln["center_rel"])
      if (q.is_array() && q.size() >= 2) pts.emplace_back(appui::NumAt(q, 0), appui::NumAt(q, 1));
    std::vector<ImVec2> c, l, r;
    for (size_t i = 0; i < pts.size(); ++i) {
      const size_t i0 = i + 1 < pts.size() ? i : (i ? i - 1 : 0), i1 = std::min(i0 + 1, pts.size() - 1);
      double dx = pts[i1].first - pts[i0].first, dy = pts[i1].second - pts[i0].second;
      const double n = std::max(1e-6, std::sqrt(dx * dx + dy * dy));
      dx /= n; dy /= n;
      c.push_back(to(pts[i].first, pts[i].second));
      l.push_back(to(pts[i].first - dy * half, pts[i].second + dx * half));
      r.push_back(to(pts[i].first + dy * half, pts[i].second - dx * half));
    }
    if (c.size() > 1) {
      dl->AddPolyline(l.data(), static_cast<int>(l.size()), ImGui::GetColorU32(ImVec4(1, 1, 1, 0.30f)), 0, 1.2f);
      dl->AddPolyline(r.data(), static_cast<int>(r.size()), ImGui::GetColorU32(ImVec4(1, 1, 1, 0.30f)), 0, 1.2f);
      dl->AddPolyline(c.data(), static_cast<int>(c.size()), ImGui::GetColorU32(ui::WithAlpha(p.warning, 0.8f)), 0, 1.6f);
    }
  }
  auto box = [&](double x, double y, double yaw, double len, double wid, ImU32 fill, ImU32 edge, float thick) {
    const double ca = std::cos(yaw), sa = std::sin(yaw);
    const double hl = std::max(0.15, len * 0.5), hw = std::max(0.15, wid * 0.5);
    ImVec2 q[4];
    const double cs[4][2] = {{hl, hw}, {hl, -hw}, {-hl, -hw}, {-hl, hw}};
    for (int i = 0; i < 4; ++i) q[i] = to(x + ca * cs[i][0] - sa * cs[i][1], y + sa * cs[i][0] + ca * cs[i][1]);
    dl->AddConvexPolyFilled(q, 4, fill);
    dl->AddPolyline(q, 4, edge, ImDrawFlags_Closed, thick);
  };
  std::vector<std::string> hit_ids;
  if (sc.contains("collisions") && sc["collisions"].is_array())
    for (const json& c : sc["collisions"]) hit_ids.push_back(JId(c));
  const double spd = units.value("speed", std::string("km/h")) == "km/h" ? 3.6 : 1.0;
  for (const json& ob : sc["objects"]) {
    if (scene_moving_only_ && ob.value("parked", false)) continue;
    const std::string id = JId(ob);
    const bool hit = std::find(hit_ids.begin(), hit_ids.end(), id) != hit_ids.end();
    const bool hov = id == scene_hover_;
    const ImVec4 col = hit ? p.danger : SceneColor(ob);
    box(JNum(ob, "rel_x"), JNum(ob, "rel_y"), JNum(ob, "rel_yaw") * to_rad, JNum(ob, "length"), JNum(ob, "width"),
        ImGui::GetColorU32(ui::WithAlpha(col, hov ? 0.75f : 0.35f)), ImGui::GetColorU32(hov ? ImVec4(1, 1, 1, 1) : col),
        hov ? 2.5f : 1.2f);
    // Velocity relative to the ego, 1 s ahead.
    const double vx = JNum(ob, "rel_vx") / spd, vy = JNum(ob, "rel_vy") / spd;
    if (!ob.value("parked", false) && std::hypot(vx, vy) > 0.3)
      dl->AddLine(to(JNum(ob, "rel_x"), JNum(ob, "rel_y")), to(JNum(ob, "rel_x") + vx, JNum(ob, "rel_y") + vy),
                  ImGui::GetColorU32(ui::WithAlpha(col, 0.9f)), 1.3f);
  }
  const json eg = sc.value("ego", json::object());
  box(JNum(eg, "box_x"), JNum(eg, "box_y"), 0, JNum(eg, "length", 4.7), JNum(eg, "width", 2.0), ImGui::GetColorU32(ImVec4(1, 1, 1, 0.85f)),
      ImGui::GetColorU32(hit_ids.empty() ? ImVec4(1, 1, 1, 1) : p.danger), 2.0f);
  dl->AddCircleFilled(ego, 3.0f, ImGui::GetColorU32(p.accent));  // CarSim reference point
  dl->PopClipRect();
  const float ls = fs * 0.78f;
  dl->AddText(ImGui::GetFont(), ls, ImVec2(o.x + fs * 0.4f, o.y + fs * 0.3f), ImGui::GetColorU32(kHudDim),
              "俯视 · x 向前（上）· y 向左 · 圆环 10 m · 蓝点 = 参考点");
  const char* legend[] = {"车辆", "行人", "停放车辆", "车道中心"};
  const ImVec4 lc[] = {ImVec4(0.35f, 0.65f, 1.00f, 1), ImVec4(1.00f, 0.62f, 0.25f, 1), ImVec4(0.55f, 0.58f, 0.64f, 1), p.warning};
  float lx = o.x + fs * 0.4f;
  for (int i = 0; i < 4; ++i) {
    dl->AddRectFilled(ImVec2(lx, e.y - fs * 1.0f), ImVec2(lx + ls * 0.7f, e.y - fs * 1.0f + ls * 0.7f), ImGui::GetColorU32(lc[i]), 1.0f);
    dl->AddText(ImGui::GetFont(), ls, ImVec2(lx + ls, e.y - fs * 1.1f), ImGui::GetColorU32(kHudDim), legend[i]);
    lx += ls * 1.3f + ImGui::GetFont()->CalcTextSizeA(ls, 1e9f, 0, legend[i]).x + fs * 0.4f;
  }
  ImGui::Dummy(size);
}

void App::DrawLogList(int warns, int errors, int algos) {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const float sc = ui::Scale();
  ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(7 * sc, 2 * sc));
  const char* names[] = {"全部", "警告", "错误", "算法"};  // 算法: what the control algorithm printed
  const int counts[] = {static_cast<int>(log_.size()), warns, errors, algos};
  const ImVec4 cols[] = {p.accent, p.warning, p.danger, p.accent};
  bool to_end = dock_tab_select_ == 2;  // the status bar's "N 个错误": show the newest lines
  for (int i = 0; i < 4; ++i) {
    if (i) ImGui::SameLine(0, 3 * sc);
    const bool on = log_filter_ == i;
    ImGui::PushStyleColor(ImGuiCol_Button, on ? ui::WithAlpha(cols[i], ui::IsDark() ? 0.24f : 0.14f) : ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_Border, on ? ui::WithAlpha(cols[i], 0.55f) : ImVec4(0, 0, 0, 0));
    if (on) ImGui::PushStyleColor(ImGuiCol_Text, cols[i]);
    if (ImGui::SmallButton(Fmt("%s %d##lf%d", names[i], counts[i], i).c_str())) {
      log_filter_ = i;
      to_end = true;
    }
    ui::RecordTarget(Fmt("log:filter%d", i));
    ImGui::PopStyleColor(on ? 3 : 2);
  }
  ImGui::SameLine(0, fs * 0.7f);
  const float search_w = std::clamp(ImGui::GetContentRegionAvail().x - fs * 13.5f, fs * 7.5f, fs * 15.0f);
  ImGui::SetNextItemWidth(search_w);
  InputStrHint("##log_search", ICON_FA_MAGNIFYING_GLASS " 搜索日志...", log_search_);
  if (!log_search_.empty()) {
    ImGui::SameLine(0, 2 * sc);
    if (ImGui::SmallButton(ICON_FA_XMARK "##log_clr_q")) log_search_.clear();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("清除搜索关键词");
  }
  ImGui::SameLine(0, fs * 0.6f);
  const bool copied = ImGui::GetTime() - log_copied_at_ < 1.5;
  if (copied) ImGui::PushStyleColor(ImGuiCol_Text, p.success);
  const bool want_copy = ImGui::SmallButton(copied ? ICON_FA_CHECK " 已复制" : ICON_FA_COPY " 复制");
  if (copied) ImGui::PopStyleColor();
  if (ImGui::IsItemHovered()) ImGui::SetTooltip("复制当前筛选出的日志到剪贴板");
  ImGui::SameLine(0, 4 * sc);
  if (ImGui::SmallButton(ICON_FA_TRASH " 清空")) ClearLog();

  static std::vector<size_t> filtered;
  filtered.clear();
  filtered.reserve(log_.size());
  bool any_multi = false;
  for (size_t i = 0; i < log_.size(); ++i) {
    const LogLine& l = log_[i];
    const int lv = l.level == "error" ? 2 : l.level == "warn" ? 1 : 0;
    const bool algo = l.level == "algo";
    if (log_filter_ == 1 && lv < 1) continue;
    if (log_filter_ == 2 && lv < 2) continue;
    if (log_filter_ == 3 && !algo) continue;
    if (!log_search_.empty() && !ContainsIcase(l.text, log_search_) && !ContainsIcase(l.time, log_search_)) continue;
    filtered.push_back(i);
    if (l.multiline) any_multi = true;
  }
  if (!log_search_.empty()) {
    ImGui::SameLine(0, fs * 0.6f);
    ImGui::TextColored(p.text_dim, "匹配 %d 条", static_cast<int>(filtered.size()));
  }
  if (want_copy) {
    std::string out;
    out.reserve(filtered.size() * 80);
    for (size_t idx : filtered) {
      const LogLine& l = log_[idx];
      out += '[';
      out += l.time;
      out += "] [";
      out += l.level;
      out += "] ";
      out += l.text;
      out += '\n';
    }
    ImGui::SetClipboardText(out.c_str());
    log_copied_at_ = ImGui::GetTime();
  }
  ImGui::PopStyleVar();
  ImGui::PushStyleColor(ImGuiCol_ChildBg, p.field);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(fs * 0.55f, fs * 0.3f));
  ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(6, 2));
  ImGui::BeginChild("logscroll", ImVec2(0, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AlwaysUseWindowPadding);
  // New lines scroll to the end only when it is shown (or the page was just
  // opened): scrolled up, the user can read while the algorithm keeps printing.
  to_end = to_end || ImGui::IsWindowAppearing();
  const bool at_end = to_end || ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - fs;
  ImFont* mono = ui::GetFonts().mono;

  auto draw_line = [&](const LogLine& l) {
    const int lv = l.level == "error" ? 2 : l.level == "warn" ? 1 : 0;
    const bool algo = l.level == "algo";
    const ImVec4 c = lv == 2 ? p.danger : lv == 1 ? p.warning : p.text;
    if (mono) ImGui::PushFont(mono);
    ImGui::TextColored(p.text_dim, "%s", l.time.c_str());
    if (mono) ImGui::PopFont();
    ImGui::SameLine(fs * 5.2f);
    ImGui::TextColored(algo ? p.accent : lv ? c : p.text_dim, "%s",
                       algo ? ICON_FA_CODE : lv == 2 ? ICON_FA_CIRCLE_XMARK : lv == 1 ? ICON_FA_TRIANGLE_EXCLAMATION : ICON_FA_CIRCLE_INFO);
    ImGui::SameLine(fs * 6.6f);
    ImGui::TextColored(c, "%s", l.text.c_str());  // (a traceback is one entry of several lines)
  };

  if (!any_multi && !ui::RecordingTargets()) {
    ImGuiListClipper clipper;
    clipper.Begin(static_cast<int>(filtered.size()));
    while (clipper.Step()) {
      for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
        draw_line(log_[filtered[static_cast<size_t>(row)]]);
    }
  } else {
    const auto last_algo = std::find_if(log_.rbegin(), log_.rend(), [](const LogLine& l) { return l.level == "algo"; });
    bool other_shown = false;
    for (size_t idx : filtered) {
      const LogLine& l = log_[idx];
      const bool algo = l.level == "algo";
      draw_line(l);
      // For the tour: the newest line of the algorithm and any other line on screen.
      if (ImGui::IsItemVisible()) {
        if (last_algo != log_.rend() && &l == &*last_algo) ui::RecordTarget("log:algo_last");
        else if (!algo && !other_shown) {
          ui::RecordTarget("log:other");
          other_shown = true;
        }
      }
    }
  }

  if (log_scroll_ || to_end) {
    if (at_end) ImGui::SetScrollHereY(1.0f);
    log_scroll_ = false;
  }
  ImGui::EndChild();
  ImGui::PopStyleVar(2);
  ImGui::PopStyleColor();
}
