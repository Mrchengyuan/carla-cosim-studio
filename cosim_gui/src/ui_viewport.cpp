// Centre viewport: ego camera filling the area (or multi-pane layout),
// with a camera bar, instrument cluster HUD, minimap and status banners.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "app.h"
#include "imgui.h"
#include "ui_kit.h"
#include "view_modes.h"

using appui::Fmt;

namespace {

constexpr float kPi = 3.14159265f;

// Overlay colours on top of the camera image: always light-on-dark midnight glass.
const ImVec4 kHudBg(0.055f, 0.075f, 0.11f, 0.78f);
const ImVec4 kHudBorder(0.75f, 0.85f, 1.0f, 0.15f);
const ImVec4 kHudHighlight(1.0f, 1.0f, 1.0f, 0.06f);
const ImVec4 kHudText(0.94f, 0.96f, 0.99f, 1.0f);
const ImVec4 kHudDim(0.82f, 0.88f, 0.96f, 0.62f);

void HudPanel(ImDrawList* dl, ImVec2 a, ImVec2 b, float r = 8.0f) {
  dl->AddRectFilled(a, b, ImGui::GetColorU32(kHudBg), r);
  dl->AddRect(a, b, ImGui::GetColorU32(kHudBorder), r);
  if (b.x - a.x > r * 2.5f && b.y - a.y > 10.0f)
    dl->AddLine(ImVec2(a.x + r, a.y + 1.0f), ImVec2(b.x - r, a.y + 1.0f), ImGui::GetColorU32(kHudHighlight));
}

// Top of the brake bar: the brake is in the .sim's unit (a pressure in MPa
// can reach ~10), so the bar reaches the largest value of this run, at least 1.
float BrakeTop(const SlidingVec& h, float v) {
  float top = std::max(1.0f, v);
  for (float x : h) top = std::max(top, x);
  return top;
}

}  // namespace

// --------------------------------------------------------------------------
// Centre viewport: ego camera filling the area, with a camera bar, the
// instrument cluster and a minimap drawn over it.
void App::DrawViewport(float w, float h) {
  if (panel_ == kPanelDataset) {  // the viewport shows the dataset being browsed
    DrawDatasetViewport(w, h);
    return;
  }
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const float sc = ui::Scale();
  ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.05f, 0.065f, 0.09f, 1.0f));
  ImGui::BeginChild("viewport", ImVec2(w, h), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec2 o = ImGui::GetWindowPos();
  const ImVec2 e(o.x + w, o.y + h);
  const int ego = world_.value("ego_id", 0);

  // Subtle architectural grid, visible when there is no camera feed.
  const ImU32 grid = ImGui::GetColorU32(ImVec4(0.75f, 0.85f, 1.0f, 0.032f));
  const float gstep = fs * 3.0f;
  for (float gx = o.x; gx < e.x; gx += gstep) dl->AddLine(ImVec2(gx, o.y), ImVec2(gx, e.y), grid);
  for (float gy = o.y; gy < e.y; gy += gstep) dl->AddLine(ImVec2(o.x, gy), ImVec2(e.x, gy), grid);

  // Pane layout: the main camera pane (mo, mw x mh) plus up to three more.
  const bool multi = view_on_ && carla_connected_ && ego && view_layout_ > 0;
  const float gap = 4.0f * sc;
  ImVec2 mo = o;
  float mw = w, mh = h;
  if (multi && view_layout_ == 1) {
    mw = std::floor(w * 0.68f);
    const float sw = w - mw - gap, sh = (h - 2 * gap) / 3.0f;
    for (int i = 1; i < 4; ++i) DrawPane(i, ImVec2(o.x + mw + gap, o.y + (i - 1) * (sh + gap)), ImVec2(sw, sh));
  } else if (multi && view_layout_ == 2) {
    mw = (w - gap) * 0.5f;
    mh = (h - gap) * 0.5f;
    DrawPane(1, ImVec2(o.x + mw + gap, o.y), ImVec2(mw, mh));
    DrawPane(2, ImVec2(o.x, o.y + mh + gap), ImVec2(mw, mh));
    DrawPane(3, ImVec2(o.x + mw + gap, o.y + mh + gap), ImVec2(mw, mh));
  }
  const ImVec2 me(mo.x + mw, mo.y + mh);
  if (multi) {
    dl->AddRectFilled(mo, me, ImGui::GetColorU32(ImVec4(0.035f, 0.045f, 0.065f, 1.0f)));
    dl->AddRect(mo, me, ImGui::GetColorU32(kHudBorder));
  }

  const bool image = view_on_ && view_tex_ && view_w_ > 0 && view_h_ > 0;
  if (image) {
    const float s = std::min(mw / view_w_, mh / view_h_);
    const ImVec2 sz(view_w_ * s, view_h_ * s);
    const ImVec2 a(mo.x + (mw - sz.x) * 0.5f, mo.y + (mh - sz.y) * 0.5f);
    dl->AddImage(static_cast<ImTextureID>(static_cast<intptr_t>(view_tex_)), a, ImVec2(a.x + sz.x, a.y + sz.y));
  } else {
    // Centered glass status card showing the next step to take.
    const char* icon = ICON_FA_VIDEO_SLASH;
    std::string msg, sub;
    int action = 0;
    if (!be_.Connected() && Remote()) { msg = "正在连接云端后端 ..."; sub = "经启动器建立的 SSH 隧道，断开后自动重连"; icon = ICON_FA_SPINNER; }
    else if (!be_.Connected() && !plat::IsAlive(backend_proc_)) { msg = "后端没有运行"; sub = "界面靠 Python 后端和 CARLA 通信"; action = 4; }
    else if (!carla_connected_) { msg = "未连接 CARLA"; sub = "启动 CARLA 服务器后点“连接”"; action = 1; }
    else if (!ego) { msg = "还没有主车"; sub = "在“车辆与视角”里选择车型和出生点"; action = 2; }
    else if (view_on_) { msg = "正在等待画面 ..."; icon = ICON_FA_SPINNER; }
    else { msg = "实时画面已关闭"; action = 3; }
    ImFont* title = ui::GetFonts().title ? ui::GetFonts().title : ImGui::GetFont();
    const ImVec2 ms = title->CalcTextSizeA(title->FontSize, 1e9f, 0, msg.c_str());
    const ImVec2 ss = sub.empty() ? ImVec2(0, 0) : ImGui::CalcTextSize(sub.c_str());
    const char* label = action == 1 ? ICON_FA_PLUG "  连接 CARLA" : action == 2 ? ICON_FA_PLUS "  生成主车"
                      : action == 3 ? ICON_FA_PLAY "  打开画面" : action == 4 ? ICON_FA_POWER_OFF "  启动后端" : nullptr;
    const float bw = label ? ImGui::CalcTextSize(label).x + fs * 2.4f : 0.0f;
    const float card_w = std::min(w - fs * 2.0f, std::max({fs * 20.0f, ms.x + fs * 4.5f, ss.x + fs * 4.0f, bw + fs * 4.0f}));
    const float card_h = fs * (label ? 12.2f : 9.4f);
    const ImVec2 c(o.x + w * 0.5f, o.y + h * 0.48f);
    const ImVec2 ca(c.x - card_w * 0.5f, c.y - card_h * 0.5f);
    const ImVec2 cb(c.x + card_w * 0.5f, c.y + card_h * 0.5f);
    HudPanel(dl, ca, cb, 12.0f * sc);
    // Soft circular emblem behind the status icon.
    const ImVec2 ic(c.x, ca.y + fs * 2.75f);
    dl->AddCircleFilled(ic, fs * 1.75f, ImGui::GetColorU32(ui::WithAlpha(p.accent, 0.14f)), 40);
    dl->AddCircle(ic, fs * 1.75f, ImGui::GetColorU32(ui::WithAlpha(p.accent, 0.35f)), 40, 1.2f);
    const float icon_sz = fs * 1.65f;
    const ImVec2 isz = ImGui::GetFont()->CalcTextSizeA(icon_sz, 1e9f, 0, icon);
    dl->AddText(ImGui::GetFont(), icon_sz, ImVec2(ic.x - isz.x * 0.5f, ic.y - isz.y * 0.5f),
                ImGui::GetColorU32(action == 4 ? p.warning : p.accent), icon);
    const float msg_y = ca.y + fs * 5.05f;
    dl->AddText(title, title->FontSize, ImVec2(c.x - ms.x * 0.5f, msg_y), ImGui::GetColorU32(kHudText), msg.c_str());
    if (!sub.empty()) {
      dl->AddText(ImVec2(c.x - ss.x * 0.5f, msg_y + ms.y + fs * 0.45f), ImGui::GetColorU32(kHudDim), sub.c_str());
    }
    if (label) {
      ImGui::SetCursorScreenPos(ImVec2(c.x - bw * 0.5f, cb.y - fs * 2.85f));
      ImGui::BeginDisabled(!busy_.empty() || (action == 1 && !be_.Connected()));
      const bool pressed = ui::Button("", label, ui::Kind::Primary, ImVec2(bw, fs * 2.0f));
      ui::RecordTarget("viewport:action");
      if (pressed) {
        if (action == 1) ConnectCarla();
        else if (action == 4) {
          if (backend_problem_.empty()) StartBackend();  // never started: nothing to recover
          else RestartBackend();
        }
        else if (action == 2) { panel_ = kPanelVehicle; monitor_open_ = true; SpawnEgo(); }
        else { view_auto_ = true; StartView(); }
      }
      ImGui::EndDisabled();
    }
  }

  // Camera bar (top-left): floating translucent glass segmented dock.
  if (carla_connected_ && ego) {
    const float bar_h = fs * 1.85f;
    const float dock_pad = 3.0f * sc;
    ImGui::SetCursorScreenPos(ImVec2(o.x + fs * 0.7f + dock_pad, o.y + fs * 0.7f + dock_pad));
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(1, 1, 1, 0.13f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(1, 1, 1, 0.20f));
    ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_Text, kHudText);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 5.0f * sc);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.0f);
    static const char* kLayoutIcons[] = {ICON_FA_SQUARE, ICON_FA_TABLE_COLUMNS, ICON_FA_TABLE_CELLS_LARGE};
    static const char* kLayoutTexts[] = {"单画面", "1+3", "2×2"};
    // The bar must stay inside the main pane: over a side pane it would cover
    // that pane's source picker (small windows, 2 x 2). Icons only when the
    // full labels do not fit; the names show as tooltips.
    const float pad = ImGui::GetStyle().FramePadding.x * 2 + 4.0f * sc;
    float full = bar_h + fs * 2.2f;  // close button, dock padding and gaps
    for (const ViewModeDef& m : kViewModes) full += ImGui::CalcTextSize(Fmt("%s %s", m.icon, m.text).c_str()).x + pad;
    for (int i = 0; i < 3; ++i) full += ImGui::CalcTextSize(Fmt("%s %s", kLayoutIcons[i], kLayoutTexts[i]).c_str()).x + pad;
    const bool compact = full > mw - fs * 1.4f;
    auto label = [&](const char* icon, const char* text, const char* id) {
      return compact ? Fmt("%s##%s", icon, id) : Fmt("%s %s##%s", icon, text, id);
    };
    dl->ChannelsSplit(2);
    dl->ChannelsSetCurrent(1);
    const ImVec2 view_min = ImGui::GetCursorScreenPos();
    for (int i = 0; i < kViewModeCount; ++i) {
      const ViewModeDef& m = kViewModes[i];
      if (i) ImGui::SameLine(0, i == 6 ? fs * (compact ? 0.35f : 0.6f) : 2.0f * sc);  // close-ups separated slightly
      const bool on = view_on_ && view_rig_sensor_.empty() && view_mode_ == m.id;
      if (on) ImGui::PushStyleColor(ImGuiCol_Button, ui::WithAlpha(p.accent, 0.92f));
      ImGui::BeginDisabled(!busy_.empty());
      const bool pressed = ImGui::Button(label(m.icon, m.text, m.id).c_str(), ImVec2(compact ? bar_h : 0, bar_h));
      if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", m.tip);
      ui::RecordTarget(std::string("view:") + m.id);
      if (pressed) {
        view_mode_ = m.id;
        view_auto_ = true;
        StartView();
      }
      ImGui::EndDisabled();
      if (on) ImGui::PopStyleColor();
    }
    if (view_on_) {
      ImGui::SameLine(0, fs * 0.35f);
      ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ui::WithAlpha(p.danger, 0.75f));
      const bool pressed = ImGui::Button(ICON_FA_XMARK, ImVec2(bar_h, bar_h));
      ImGui::PopStyleColor();
      ui::RecordTarget("view:close");
      if (pressed) {
        Call("view_stop", json::object(), nullptr);
        view_on_ = false;
        view_auto_ = false;
      }
      if (ImGui::IsItemHovered()) ImGui::SetTooltip("关闭画面（节省带宽）");
    }
    const ImVec2 view_max = ImGui::GetItemRectMax();
    // Layout: single view, one large + three small, 2 x 2.
    ImGui::SameLine(0, fs * (compact ? 0.55f : 0.85f));
    const ImVec2 lay_min = ImGui::GetCursorScreenPos();
    static const char* kLayoutTips[] = {"只显示主相机", "主相机 + 三个小视图（语义、点云、深度等，可点标签更换）",
                                        "四宫格：主相机 + 三个视图"};
    for (int i = 0; i < 3; ++i) {
      if (i) ImGui::SameLine(0, 2.0f * sc);
      const bool on = view_layout_ == i;
      if (on) ImGui::PushStyleColor(ImGuiCol_Button, ui::WithAlpha(p.accent, 0.92f));
      ImGui::BeginDisabled(!busy_.empty());
      const bool pressed = ImGui::Button(label(kLayoutIcons[i], kLayoutTexts[i], Fmt("layout%d", i).c_str()).c_str(),
                                         ImVec2(compact ? bar_h : 0, bar_h));
      ui::RecordTarget(Fmt("layout:%d", i));
      if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", kLayoutTips[i]);
      if (pressed && view_layout_ != i) {
        view_layout_ = i;
        view_auto_ = true;
        SendViews();
      }
      ImGui::EndDisabled();
      if (on) ImGui::PopStyleColor();
    }
    const ImVec2 lay_max = ImGui::GetItemRectMax();
    dl->ChannelsSetCurrent(0);
    HudPanel(dl, ImVec2(view_min.x - dock_pad, view_min.y - dock_pad),
             ImVec2(view_max.x + dock_pad, view_max.y + dock_pad), 7.5f * sc);
    HudPanel(dl, ImVec2(lay_min.x - dock_pad, lay_min.y - dock_pad),
             ImVec2(lay_max.x + dock_pad, lay_max.y + dock_pad), 7.5f * sc);
    dl->ChannelsMerge();
    const float bar_end = lay_max.x + dock_pad;  // right end of the camera bar
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor(5);
    // Camera caption (top-right)
    if (image) {
      const std::string cap = Fmt("%s  %d×%d  ·  %d 帧", view_rig_sensor_.empty() ? "主车相机" : view_rig_sensor_.c_str(),
                                  view_w_, view_h_, view_frames_);
      const ImVec2 cs = ImGui::CalcTextSize(cap.c_str());
      const float cap_h = bar_h + dock_pad * 2.0f;
      // Next to the camera bar when it fits, below it otherwise (narrow panes).
      const float left = me.x - cs.x - fs * 1.8f;
      const float top = multi || left < bar_end + fs * 0.5f ? mo.y + fs * 3.2f : mo.y + fs * 0.7f;
      const ImVec2 a(left, top);
      HudPanel(dl, a, ImVec2(me.x - fs * 0.7f, a.y + cap_h), 7.5f * sc);
      dl->AddText(ImVec2(a.x + fs * 0.55f, a.y + (cap_h - fs) * 0.5f), ImGui::GetColorU32(kHudDim), cap.c_str());
    }
  }

  // Instrument cluster (bottom-left), minimap (bottom-right), and VLA + Safety Shield HUD (top-right).
  // Instruments only where the main pane is large (not in the 2x2 grid).
  if (carla_connected_ && ego && mh > fs * 16 && mw > fs * 20 && !(multi && view_layout_ == 2)) {
    DrawHud(ImVec2(mo.x + fs * 0.7f, me.y - fs * 0.7f));
    const float mm = std::min(fs * 13.5f, std::min(mh * 0.4f, mw * 0.3f));
    if (mw > fs * 42) DrawMinimap(ImVec2(me.x - fs * 0.7f - mm, me.y - fs * 0.7f - mm), mm);
    if (!last_vla_.empty() && last_vla_.is_object() && mw > fs * 28 && mh > fs * 18) {
      const float vla_w = std::min(fs * 24.0f, mw * 0.46f);
      DrawVlaHud(ImVec2(me.x - fs * 0.7f, mo.y + fs * 3.15f), vla_w);
    }
  }
  float note_y = o.y + fs * 3.0f;
  if (!backend_problem_.empty()) {
    // The backend hung or died: the way out is a fresh one.
    const char* label = ICON_FA_POWER_OFF "  重启后端";
    const float lw = ImGui::CalcTextSize(label).x + fs * 1.6f;
    const float bw = std::min(w - fs * 2.0f, ImGui::CalcTextSize(backend_problem_.c_str()).x + lw + fs * 3.4f);
    const ImVec2 a(o.x + (w - bw) * 0.5f, note_y), b2(a.x + bw, a.y + fs * 2.2f);
    dl->AddRectFilled(a, b2, ImGui::GetColorU32(ImVec4(0.08f, 0.08f, 0.09f, 0.92f)), 4.0f);
    dl->AddRect(a, b2, ImGui::GetColorU32(p.danger), 4.0f, 0, 1.5f);
    dl->AddText(ImVec2(a.x + fs * 0.7f, a.y + fs * 0.6f), ImGui::GetColorU32(p.danger), ICON_FA_TRIANGLE_EXCLAMATION);
    dl->PushClipRect(a, ImVec2(b2.x - lw - fs * 0.8f, b2.y), true);
    dl->AddText(ImVec2(a.x + fs * 2.0f, a.y + fs * 0.6f), ImGui::GetColorU32(kHudText), backend_problem_.c_str());
    dl->PopClipRect();
    ImGui::SetCursorScreenPos(ImVec2(b2.x - lw - fs * 0.4f, a.y + fs * 0.3f));
    const bool pressed = ui::Button("", label, ui::Kind::Primary, ImVec2(lw, 0));
    ui::RecordTarget("viewport:restart_backend");
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("%s", Remote() ? "服务器上的后端把线程调用栈记进它的日志（remote_backend.log）后退出，服务器随即启动新的后端；\n"
                                         "界面重新连接 CARLA，同时清理上一个后端留在 CARLA 里的主车、交通和传感器"
                                       : "结束当前后端（它的线程调用栈会记到 backend.prev.log），启动新的后端并重新连接 CARLA，\n"
                                         "同时清理上一个后端留在 CARLA 里的主车、交通和传感器");
    if (pressed) RestartBackend();
    note_y += fs * 2.6f;
  }
  if (!run_note_.empty()) {
    // Banner under the camera bar: why the last run ended, dismissable.
    const ImVec4 col = run_note_level_ == "error" ? p.danger : p.warning;
    const float bw = std::min(w - fs * 2.0f, ImGui::CalcTextSize(run_note_.c_str()).x + fs * 4.0f);
    const ImVec2 a(o.x + (w - bw) * 0.5f, note_y), b2(a.x + bw, a.y + fs * 2.2f);
    dl->AddRectFilled(a, b2, ImGui::GetColorU32(ImVec4(0.08f, 0.08f, 0.09f, 0.9f)), 4.0f);
    dl->AddRect(a, b2, ImGui::GetColorU32(col), 4.0f, 0, 1.5f);
    dl->AddText(ImVec2(a.x + fs * 0.7f, a.y + fs * 0.6f), ImGui::GetColorU32(col),
                run_note_level_ == "error" ? ICON_FA_CIRCLE_XMARK : ICON_FA_CIRCLE_INFO);
    dl->PushClipRect(a, ImVec2(b2.x - fs * 2.0f, b2.y), true);
    dl->AddText(ImVec2(a.x + fs * 2.0f, a.y + fs * 0.6f), ImGui::GetColorU32(kHudText), run_note_.c_str());
    dl->PopClipRect();
    ImGui::SetCursorScreenPos(ImVec2(b2.x - fs * 1.8f, a.y + fs * 0.35f));
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_Text, kHudDim);
    if (ImGui::Button(ICON_FA_XMARK "##note")) run_note_.clear();
    ImGui::PopStyleColor(3);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("关闭提示");
  }
  if (Running() && last_tel_.value("at_red_light", false)) {
    const char* t = ICON_FA_TRAFFIC_LIGHT "  正在等红灯";
    const ImVec2 ts = ImGui::CalcTextSize(t);
    const ImVec2 a(o.x + (w - ts.x) * 0.5f - fs * 0.6f, o.y + fs * 3.0f);
    HudPanel(dl, a, ImVec2(a.x + ts.x + fs * 1.2f, a.y + fs * 1.8f));
    dl->AddText(ImVec2(a.x + fs * 0.6f, a.y + fs * 0.4f), ImGui::GetColorU32(p.danger), t);
  }
  ImGui::EndChild();
  ImGui::PopStyleColor();
}

// One extra viewport pane: image, source picker on its label, legend.
void App::DrawPane(int i, ImVec2 pos, ImVec2 size) {
  const float fs = ImGui::GetFontSize();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  ViewPane& pane = panes_[i];
  const ImVec2 end(pos.x + size.x, pos.y + size.y);
  dl->AddRectFilled(pos, end, ImGui::GetColorU32(ImVec4(0.03f, 0.035f, 0.04f, 1)));
  if (pane.tex && pane.w > 0 && pane.h > 0 && pane.frames > 0) {
    const float s = std::min(size.x / pane.w, size.y / pane.h);
    const ImVec2 sz(pane.w * s, pane.h * s);
    const ImVec2 a(pos.x + (size.x - sz.x) * 0.5f, pos.y + (size.y - sz.y) * 0.5f);
    dl->AddImage(static_cast<ImTextureID>(static_cast<intptr_t>(pane.tex)), a, ImVec2(a.x + sz.x, a.y + sz.y));
  } else {
    const char* t = "正在等待画面 ...";
    const ImVec2 ts = ImGui::CalcTextSize(t);
    dl->AddText(ImVec2(pos.x + (size.x - ts.x) * 0.5f, pos.y + (size.y - ts.y) * 0.5f), ImGui::GetColorU32(kHudDim), t);
  }
  dl->AddRect(pos, end, ImGui::GetColorU32(ImVec4(1, 1, 1, 0.12f)));

  // Label = source picker.
  const std::string label = ViewSourceLabel(pane.source);
  const std::string chip = label + "  " ICON_FA_CARET_DOWN;
  const ImVec2 cs = ImGui::CalcTextSize(chip.c_str());
  const ImVec2 ca(pos.x + fs * 0.4f, pos.y + fs * 0.4f), cb(ca.x + cs.x + fs * 1.0f, ca.y + fs * 1.6f);
  ImGui::SetCursorScreenPos(ca);
  ImGui::PushID(i);
  if (ImGui::InvisibleButton("##src", ImVec2(cb.x - ca.x, cb.y - ca.y))) ImGui::OpenPopup("srcpick");
  ui::RecordTarget(Fmt("pane:%d", i));
  const bool hov = ImGui::IsItemHovered();
  dl->AddRectFilled(ca, cb, ImGui::GetColorU32(hov ? ImVec4(0.2f, 0.22f, 0.25f, 0.9f) : kHudBg), 3.0f);
  dl->AddRect(ca, cb, ImGui::GetColorU32(kHudBorder), 3.0f);
  dl->AddText(ImVec2(ca.x + fs * 0.5f, ca.y + fs * 0.3f), ImGui::GetColorU32(kHudText), chip.c_str());
  if (hov) ImGui::SetTooltip("点击更换这个视图显示的内容");
  if (ImGui::BeginPopup("srcpick")) {
    const auto sources = ViewSources();
    for (const auto& src : sources) {
      if (ImGui::MenuItem(src.second.c_str(), nullptr, src.first == pane.source)) {
        pane.source = src.first;
        SendViews();
      }
      ui::RecordTarget("src:" + src.first);
    }
    ImGui::EndPopup();
  }
  ImGui::PopID();

  // Legends for the bird's-eye views.
  std::string kind = pane.source;
  if (kind.rfind("rig:", 0) == 0)
    for (const json& s : RigSensors())
      if ("rig:" + s.value("name", std::string()) == pane.source) kind = s.value("type", std::string());
  const char* legend = kind == "lidar" ? "俯视 · 车头朝上 · 圆环间隔 10 m · 颜色 = 高度（蓝低 红高）"
                     : kind == "radar" ? "俯视 · 车头朝上 · 圆环间隔 10 m · 相对速度：红 = 靠近  蓝 = 远离  白 = 无相对运动"
                     : kind == "semantic" ? "CityScapes 配色：路面紫 · 车辆蓝 · 行人红 · 植被绿"
                     : kind == "depth" ? "对数深度：越亮越远" : nullptr;
  if (legend && size.y > fs * 6) {
    const float ls = fs * 0.78f;
    const ImVec2 lsz = ImGui::GetFont()->CalcTextSizeA(ls, 1e9f, 0, legend);
    const ImVec2 la(pos.x + fs * 0.4f, end.y - fs * 0.4f - ls - fs * 0.5f);
    if (lsz.x + fs < size.x) {
      HudPanel(dl, la, ImVec2(la.x + lsz.x + fs * 0.8f, la.y + ls + fs * 0.5f));
      dl->AddText(ImGui::GetFont(), ls, ImVec2(la.x + fs * 0.4f, la.y + fs * 0.25f), ImGui::GetColorU32(kHudDim), legend);
    }
  }
  if (pane.frames > 0) {
    const std::string fr = Fmt("%d×%d", pane.w, pane.h);
    const float ls = fs * 0.75f;
    const float fw = ImGui::GetFont()->CalcTextSizeA(ls, 1e9f, 0, fr.c_str()).x;
    dl->AddText(ImGui::GetFont(), ls, ImVec2(end.x - fw - fs * 0.5f, pos.y + fs * 0.5f), ImGui::GetColorU32(kHudDim), fr.c_str());
  }
}

// Speed arc gauge, steering wheel, pedal bars. anchor = bottom-left corner.
void App::DrawHud(ImVec2 anchor) {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const float sc = ui::Scale();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const bool have = !last_tel_.empty();
  const float W = fs * 18.6f, H = fs * 6.9f;
  const ImVec2 a(anchor.x, anchor.y - H), b(anchor.x + W, anchor.y);
  HudPanel(dl, a, b, 9.0f * sc);
  ImFont* big = ui::GetFonts().mono_big ? ui::GetFonts().mono_big : ImGui::GetFont();
  ImFont* mono = ui::GetFonts().mono ? ui::GetFonts().mono : ImGui::GetFont();

  // Speedometer 240-deg arc gauge + digital readout
  const float speed = have ? static_cast<float>(last_tel_.value("speed_kmh", 0.0)) : 0.0f;
  const ImVec2 gc(a.x + fs * 3.55f, a.y + fs * 3.35f);
  const float gr = fs * 2.45f;
  const float a0 = kPi * 0.78f;         // bottom-left (~140 deg)
  const float span_ang = kPi * 1.44f;   // 260 deg sweep clockwise to bottom-right
  dl->PathArcTo(gc, gr, a0, a0 + span_ang, 36);
  dl->PathStroke(ImGui::GetColorU32(ImVec4(1, 1, 1, 0.11f)), 0, 4.0f * sc);
  const float sp_frac = std::clamp(speed / 140.0f, 0.0f, 1.0f);
  if (have && sp_frac > 0.005f) {
    const ImVec4 arc_col = speed > 110.0f ? p.danger : speed > 75.0f ? p.warning : p.accent;
    dl->PathArcTo(gc, gr, a0, a0 + span_ang * sp_frac, 36);
    dl->PathStroke(ImGui::GetColorU32(ui::WithAlpha(arc_col, 0.25f)), 0, 8.0f * sc);
    dl->PathArcTo(gc, gr, a0, a0 + span_ang * sp_frac, 36);
    dl->PathStroke(ImGui::GetColorU32(arc_col), 0, 4.0f * sc);
  }
  const std::string sp = have ? Fmt("%.0f", speed) : std::string("-");
  const float big2 = big->FontSize * 1.18f;
  const ImVec2 ss = big->CalcTextSizeA(big2, 1e9f, 0, sp.c_str());
  dl->AddText(big, big2, ImVec2(gc.x - ss.x * 0.5f, gc.y - ss.y * 0.62f), ImGui::GetColorU32(kHudText), sp.c_str());
  const float usz = fs * 0.78f;
  const float uw = ImGui::GetFont()->CalcTextSizeA(usz, 1e9f, 0, "km/h").x;
  dl->AddText(ImGui::GetFont(), usz, ImVec2(gc.x - uw * 0.5f, gc.y + ss.y * 0.36f), ImGui::GetColorU32(kHudDim), "km/h");
  const std::string tt = have ? Fmt("t %.2f s", last_tel_.value("t", 0.0)) : std::string("t - s");
  const float tw = mono->CalcTextSizeA(mono->FontSize * 0.92f, 1e9f, 0, tt.c_str()).x;
  dl->AddText(mono, mono->FontSize * 0.92f, ImVec2(gc.x - tw * 0.5f, b.y - fs * 1.25f), ImGui::GetColorU32(kHudDim), tt.c_str());

  // Divider between speed gauge and controls
  dl->AddLine(ImVec2(a.x + fs * 7.1f, a.y + fs * 0.7f), ImVec2(a.x + fs * 7.1f, b.y - fs * 0.7f), ImGui::GetColorU32(kHudBorder));

  const json act = have ? last_tel_["action"] : json::array();
  if (!imports_named_) {
    // The .sim's imports are not the default [油门, 制动, 方向盘]: their values as returned.
    for (int i = 0; i < std::min(n_imports_, 3); ++i) {
      const float y = a.y + fs * (0.95f + 1.45f * i);
      dl->AddText(ImGui::GetFont(), fs * 0.85f, ImVec2(a.x + fs * 7.9f, y), ImGui::GetColorU32(kHudDim), Fmt("导入 %d", i + 1).c_str());
      const std::string v = have ? Fmt("%+.4g", appui::NumAt(act, static_cast<size_t>(i))) : std::string("-");
      const float vw = mono->CalcTextSizeA(mono->FontSize, 1e9f, 0, v.c_str()).x;
      dl->AddText(mono, mono->FontSize, ImVec2(b.x - fs * 0.9f - vw, y), ImGui::GetColorU32(kHudText), v.c_str());
    }
    if (n_imports_ > 3)
      dl->AddText(ImGui::GetFont(), fs * 0.8f, ImVec2(a.x + fs * 7.9f, a.y + fs * 5.2f), ImGui::GetColorU32(kHudDim),
                  Fmt("共 %d 个导入", n_imports_).c_str());
    return;
  }
  // Steering wheel: angle in degrees, + = left (CarSim's sign).
  const bool cosim = last_tel_.value("dynamics", std::string()) == "CarSim";
  const float sw_max = std::max(1.0f, cfg_.contains("sync") ? cfg_["sync"].value("steering_wheel_max_deg", 540.0f) : 540.0f);
  const float raw = act.size() > 2 ? static_cast<float>(appui::NumAt(act, 2)) : 0.0f;
  const float wheel_deg = cosim ? raw : -raw * sw_max;  // CarSim: deg, + left; CARLA: -1..1, + right
  const ImVec2 wc(a.x + fs * 10.6f, a.y + H * 0.44f);
  const float r = fs * 2.15f;
  dl->AddCircle(wc, r, ImGui::GetColorU32(ImVec4(1, 1, 1, 0.10f)), 48, 5.5f * sc);
  dl->AddCircle(wc, r, ImGui::GetColorU32(kHudText), 48, 2.6f * sc);
  dl->AddCircleFilled(wc, r * 0.28f, ImGui::GetColorU32(ImVec4(1, 1, 1, 0.07f)), 24);
  dl->AddCircle(wc, r * 0.28f, ImGui::GetColorU32(kHudDim), 24, 1.5f * sc);
  const float ang = -wheel_deg * kPi / 180.0f;  // screen angles (y down) turn clockwise: to the right
  for (float base : {0.0f, kPi, kPi * 0.5f}) {  // right, left, bottom spokes (screen angles, y down)
    const float t = base + ang;
    dl->AddLine(ImVec2(wc.x + std::cos(t) * r * 0.28f, wc.y + std::sin(t) * r * 0.28f),
                ImVec2(wc.x + std::cos(t) * r, wc.y + std::sin(t) * r), ImGui::GetColorU32(kHudText), 2.2f * sc);
  }
  const float top = -kPi * 0.5f + ang;
  const ImVec2 tdc(wc.x + std::cos(top) * r, wc.y + std::sin(top) * r);
  dl->AddCircleFilled(tdc, fs * 0.38f, ImGui::GetColorU32(ui::WithAlpha(p.accent, 0.28f)), 20);
  dl->AddCircleFilled(tdc, fs * 0.22f, ImGui::GetColorU32(p.accent), 20);
  const std::string wd = have ? Fmt("%+.0f°", wheel_deg) : std::string("-");
  const ImVec2 ws = mono->CalcTextSizeA(mono->FontSize * 0.92f, 1e9f, 0, wd.c_str());
  dl->AddText(mono, mono->FontSize * 0.92f, ImVec2(wc.x - ws.x * 0.5f, b.y - fs * 1.25f), ImGui::GetColorU32(kHudDim), wd.c_str());

  // Divider between steering wheel and pedals
  dl->AddLine(ImVec2(a.x + fs * 13.8f, a.y + fs * 0.7f), ImVec2(a.x + fs * 13.8f, b.y - fs * 0.7f), ImGui::GetColorU32(kHudBorder));

  // Pedals: rounded capsule tracks with subtle quarter ticks
  const float thr = act.size() > 0 ? static_cast<float>(appui::NumAt(act, 0)) : 0.0f;
  const float brk = act.size() > 1 ? static_cast<float>(appui::NumAt(act, 1)) : 0.0f;
  auto pedal = [&](float x, float v, const ImVec4& col, const char* label) {
    const float y0 = a.y + fs * 0.85f, y1 = b.y - fs * 1.65f, bw = fs * 0.82f;
    const float pr = bw * 0.45f;
    dl->AddRectFilled(ImVec2(x, y0), ImVec2(x + bw, y1), ImGui::GetColorU32(ImVec4(1, 1, 1, 0.08f)), pr);
    dl->AddRect(ImVec2(x, y0), ImVec2(x + bw, y1), ImGui::GetColorU32(ImVec4(1, 1, 1, 0.12f)), pr);
    const float cv = std::clamp(v, 0.0f, 1.0f);
    if (cv > 0.01f) {
      const float fy = y1 - (y1 - y0) * cv;
      dl->AddRectFilled(ImVec2(x + 1, fy), ImVec2(x + bw - 1, y1 - 1), ImGui::GetColorU32(col), pr);
    }
    for (int k = 1; k < 4; ++k) {
      const float ty = y0 + (y1 - y0) * (k * 0.25f);
      dl->AddLine(ImVec2(x + bw + 2.0f, ty), ImVec2(x + bw + 4.5f, ty), ImGui::GetColorU32(ImVec4(1, 1, 1, 0.22f)));
    }
    const float ls = fs * 0.8f;
    const float lw = ImGui::GetFont()->CalcTextSizeA(ls, 1e9f, 0, label).x;
    dl->AddText(ImGui::GetFont(), ls, ImVec2(x + (bw - lw) * 0.5f, b.y - fs * 1.3f), ImGui::GetColorU32(kHudDim), label);
  };
  pedal(a.x + fs * 14.8f, thr, p.success, "油门");
  pedal(a.x + fs * 16.7f, brk / BrakeTop(h_brk_, brk), p.danger, "制动");
}

// Spawn points as the road skeleton, the ego trail and the ego heading.
// top-left corner + size; CARLA x to the right, y downwards.
void App::DrawMinimap(ImVec2 tl, float size) {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const float sc = ui::Scale();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec2 br(tl.x + size, tl.y + size);
  HudPanel(dl, tl, br, 9.0f * sc);
  dl->AddText(ImGui::GetFont(), fs * 0.8f, ImVec2(tl.x + fs * 0.6f, tl.y + fs * 0.4f), ImGui::GetColorU32(kHudDim),
              ICON_FA_MAP "  地图");
  // Subtle tactical cross-grid inside minimap
  const ImU32 mgrid = ImGui::GetColorU32(ImVec4(1, 1, 1, 0.045f));
  dl->AddLine(ImVec2(tl.x + size * 0.5f, tl.y + fs * 1.5f), ImVec2(tl.x + size * 0.5f, br.y - fs * 0.5f), mgrid);
  dl->AddLine(ImVec2(tl.x + fs * 0.5f, tl.y + size * 0.5f + fs * 0.3f), ImVec2(br.x - fs * 0.5f, tl.y + size * 0.5f + fs * 0.3f), mgrid);
  if (spawn_xs_.empty()) return;
  const float pad = fs * 1.3f;
  const float span = std::max(1.0f, std::max(spawn_x1_ - spawn_x0_, spawn_y1_ - spawn_y0_));
  const float k = (size - 2 * pad) / span;
  const float cx = (spawn_x0_ + spawn_x1_) * 0.5f, cy = (spawn_y0_ + spawn_y1_) * 0.5f;
  auto map = [&](float x, float y) { return ImVec2(tl.x + size * 0.5f + (x - cx) * k, tl.y + size * 0.5f + fs * 0.3f + (y - cy) * k); };
  dl->PushClipRect(tl, br, true);
  const ImU32 sp_col = ImGui::GetColorU32(ImVec4(0.85f, 0.90f, 1.0f, 0.28f));
  const size_t n_sp = spawn_xs_.size();
  for (size_t i = 0; i < n_sp; ++i)
    dl->AddCircleFilled(map(spawn_xs_[i], spawn_ys_[i]), 1.6f * sc, sp_col, 6);
  const int sp = cfg_.contains("carla") ? cfg_["carla"].value("spawn_index", 0) : 0;
  if (sp >= 0 && sp < static_cast<int>(n_sp))
    dl->AddCircle(map(spawn_xs_[static_cast<size_t>(sp)], spawn_ys_[static_cast<size_t>(sp)]), fs * 0.38f,
                  ImGui::GetColorU32(p.warning), 16, 1.6f * sc);
  const size_t n = std::min(trail_x_.size(), trail_y_.size());
  if (n > 1) {
    static std::vector<ImVec2> pts;
    pts.clear();
    pts.reserve(n);
    for (size_t i = 0; i < n; ++i) pts.push_back(map(trail_x_[i], trail_y_[i]));
    dl->AddPolyline(pts.data(), static_cast<int>(pts.size()), ImGui::GetColorU32(ui::WithAlpha(p.accent, 0.28f)), 0, 5.0f * sc);
    dl->AddPolyline(pts.data(), static_cast<int>(pts.size()), ImGui::GetColorU32(p.accent), 0, 2.2f * sc);
  }
  if (!last_tel_.empty()) {
    const json& loc = last_tel_["location"];
    const float yaw = static_cast<float>(appui::NumAt(last_tel_["rotation"], 1)) * kPi / 180.0f;
    const ImVec2 c = map(static_cast<float>(appui::NumAt(loc, 0)), static_cast<float>(appui::NumAt(loc, 1)));
    const float s = fs * 0.58f;
    dl->AddCircleFilled(c, s * 1.15f, ImGui::GetColorU32(ui::WithAlpha(p.accent, 0.25f)), 18);
    const ImVec2 f(c.x + std::cos(yaw) * s, c.y + std::sin(yaw) * s);
    const ImVec2 l(c.x + std::cos(yaw + 2.5f) * s * 0.8f, c.y + std::sin(yaw + 2.5f) * s * 0.8f);
    const ImVec2 r(c.x + std::cos(yaw - 2.5f) * s * 0.8f, c.y + std::sin(yaw - 2.5f) * s * 0.8f);
    dl->AddTriangleFilled(f, l, r, ImGui::GetColorU32(ImVec4(1, 1, 1, 1)));
  }
  dl->PopClipRect();
}

// Floating top-right glass card displaying Slow-System VLA CoT reasoning & Fast-System Physical Safety Shield status.
void App::DrawVlaHud(ImVec2 top_right, float max_w) {
  if (last_vla_.empty() || !last_vla_.is_object()) return;
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  const float sc = ui::Scale();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  ImFont* reg = ImGui::GetFont();
  ImFont* mono = ui::GetFonts().mono ? ui::GetFonts().mono : reg;

  const std::string provider = last_vla_.value("provider", std::string("VLA"));
  const std::string intent_cn = last_vla_.value("intent_cn", std::string("车道保持"));
  const std::string reasoning = last_vla_.value("reasoning", std::string());
  const std::string shield_reason = last_vla_.value("shield_reason", std::string("放行"));
  const bool shield_en = last_vla_.value("shield_enabled", true);
  const bool shield_act = last_vla_.value("shield_active", false);
  const bool hallucinated = last_vla_.value("hallucinated", false);
  const float lat_ms = last_vla_.value("latency_ms", 0.0f);
  const float slow_hz = last_vla_.value("slow_hz", 0.0f);
  const float conf = last_vla_.value("confidence", 0.0f);
  const float vla_spd = last_vla_.value("vla_speed_kmh", 0.0f);
  const float safe_spd = last_vla_.value("safe_speed_kmh", 0.0f);
  const float cbf_m = last_vla_.value("cbf_margin", 10.0f);
  const float fric = last_vla_.value("friction_ratio", 0.0f);
  const float dax = last_vla_.value("delta_ax", 0.0f);
  const float dsteer = last_vla_.value("delta_steer_deg", 0.0f);
  const float intv_pct = last_vla_.value("intervention_pct", 0.0f);

  const float pad = fs * 0.72f;
  const float W = std::max(fs * 19.5f, max_w);
  const float inner_w = W - pad * 2.0f;
  const float cot_fs = fs * 0.86f;
  const float cot_wrap = std::max(fs * 8.0f, inner_w - fs * 0.8f);
  const ImVec2 cot_sz = reasoning.empty()
      ? ImVec2(0.0f, cot_fs)
      : reg->CalcTextSizeA(cot_fs, 1e9f, cot_wrap, reasoning.c_str());
  const float cot_h = std::min(cot_fs * 4.5f, std::max(cot_fs * 1.45f, cot_sz.y + fs * 0.42f));
  const float H = pad * 2.0f + fs * 6.85f + cot_h;

  const ImVec2 a(top_right.x - W, top_right.y);
  const ImVec2 b(top_right.x, top_right.y + H);
  HudPanel(dl, a, b, 10.0f * sc);

  // Accent top highlight border matching Shield status
  const ImVec4 shield_col = !shield_en ? p.danger : (shield_act ? p.warning : p.success);
  if (shield_act || !shield_en) {
    dl->AddRect(a, b, ImGui::GetColorU32(ui::WithAlpha(shield_col, 0.72f)), 10.0f * sc, 0, 1.8f * sc);
  }

  // Row 1: Provider & slow-loop rate (left) + Shield status pill (right)
  float y = a.y + pad;
  const std::string hdr = Fmt(ICON_FA_BRAIN "  %s  ·  %.1f Hz · %.0f ms", provider.c_str(), slow_hz, lat_ms);
  dl->AddText(reg, fs * 0.88f, ImVec2(a.x + pad, y), ImGui::GetColorU32(kHudText), hdr.c_str());

  const std::string sp_txt = !shield_en
      ? std::string(ICON_FA_TRIANGLE_EXCLAMATION " 安全盾关闭")
      : (shield_act ? Fmt(ICON_FA_BOLT " 介入：%s", shield_reason.c_str())
                    : std::string(ICON_FA_CIRCLE_CHECK " 安全盾放行"));
  const float sp_fs = fs * 0.80f;
  const ImVec2 sp_sz = reg->CalcTextSizeA(sp_fs, inner_w * 0.56f, 0.0f, sp_txt.c_str());
  const float pill_w = std::min(inner_w * 0.56f, sp_sz.x + fs * 0.85f);
  const float pill_h = fs * 1.28f;
  const ImVec2 pa(b.x - pad - pill_w, y - fs * 0.12f);
  const ImVec2 pb(b.x - pad, pa.y + pill_h);
  dl->AddRectFilled(pa, pb, ImGui::GetColorU32(ui::WithAlpha(shield_col, 0.22f)), pill_h * 0.5f);
  dl->AddRect(pa, pb, ImGui::GetColorU32(ui::WithAlpha(shield_col, 0.65f)), pill_h * 0.5f);
  dl->PushClipRect(pa, pb, true);
  dl->AddText(reg, sp_fs, ImVec2(pa.x + fs * 0.42f, pa.y + (pill_h - sp_fs) * 0.48f),
              ImGui::GetColorU32(shield_col), sp_txt.c_str());
  dl->PopClipRect();

  // Divider
  y += fs * 1.50f;
  dl->AddLine(ImVec2(a.x + pad, y), ImVec2(b.x - pad, y), ImGui::GetColorU32(kHudBorder));
  y += fs * 0.42f;

  // Row 2: Intent + Speed target vs safe + Confidence
  const std::string row2 = Fmt("意图：%s%s   |   目标 %.0f → %.0f km/h   |   置信 %.0f%%",
                               intent_cn.c_str(), hallucinated ? " [幻觉]" : "",
                               vla_spd, safe_spd, conf * 100.0f);
  dl->PushClipRect(ImVec2(a.x + pad, y), ImVec2(b.x - pad, y + fs * 1.3f), true);
  dl->AddText(reg, fs * 0.84f, ImVec2(a.x + pad, y),
              ImGui::GetColorU32(hallucinated ? p.danger : ImVec4(0.84f, 0.62f, 1.0f, 1.0f)), row2.c_str());
  dl->PopClipRect();
  y += fs * 1.35f;

  // Row 3: Wrapped Chain-of-Thought reasoning box
  const ImVec2 ca(a.x + pad, y);
  const ImVec2 cb(b.x - pad, y + cot_h);
  dl->AddRectFilled(ca, cb, ImGui::GetColorU32(ImVec4(1, 1, 1, 0.045f)), 5.0f * sc);
  dl->PushClipRect(ca, cb, true);
  dl->AddText(reg, cot_fs, ImVec2(ca.x + fs * 0.4f, ca.y + fs * 0.16f), ImGui::GetColorU32(kHudText),
              reasoning.c_str(), nullptr, inner_w - fs * 0.8f);
  dl->PopClipRect();
  y += cot_h + fs * 0.50f;

  // Row 4: Dual safety gauges — CBF Margin (left) and Kamm Friction Circle Ratio (right)
  const float half_w = (inner_w - fs * 0.8f) * 0.5f;
  auto draw_bar = [&](float x0, const char* lbl, const std::string& val_s, float frac, const ImVec4& col) {
    dl->AddText(reg, fs * 0.78f, ImVec2(x0, y), ImGui::GetColorU32(kHudDim), lbl);
    const ImVec2 vs = mono->CalcTextSizeA(fs * 0.78f, 1e9f, 0, val_s.c_str());
    dl->AddText(mono, fs * 0.78f, ImVec2(x0 + half_w - vs.x, y), ImGui::GetColorU32(col), val_s.c_str());
    const float by0 = y + fs * 1.05f, by1 = by0 + fs * 0.42f;
    dl->AddRectFilled(ImVec2(x0, by0), ImVec2(x0 + half_w, by1), ImGui::GetColorU32(ImVec4(1, 1, 1, 0.10f)), 3.0f * sc);
    const float f = std::clamp(frac, 0.0f, 1.0f);
    if (f > 0.01f)
      dl->AddRectFilled(ImVec2(x0, by0), ImVec2(x0 + half_w * f, by1), ImGui::GetColorU32(col), 3.0f * sc);
  };
  const ImVec4 cbf_col = cbf_m < 0.0f ? p.danger : (cbf_m < 2.5f ? p.warning : p.success);
  const ImVec4 fric_col = fric > 0.82f ? p.danger : (fric > 0.65f ? p.warning : p.accent);
  draw_bar(a.x + pad, "CBF 安全裕度", Fmt("%+.1f m", cbf_m), (cbf_m + 2.0f) / 14.0f, cbf_col);
  draw_bar(a.x + pad + half_w + fs * 0.8f, "摩擦圆 μg", Fmt("%.0f%%", fric * 100.0f), fric, fric_col);

  // Row 5: Exact Shield correction deltas & cumulative intervention rate
  y += fs * 1.82f;
  const std::string foot = Fmt("Δax %+.2f m/s²   ·   Δδ %+.1f°   ·   安全盾介入率 %.1f%%", dax, dsteer, intv_pct);
  dl->AddText(reg, fs * 0.78f, ImVec2(a.x + pad, y), ImGui::GetColorU32(kHudDim), foot.c_str());
}

