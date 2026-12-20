// Remote launcher: Dear ImGui interface (header, step bar, status banner,
// environment checks, settings, log viewer, confirmation modals).
#include "launcher.h"
#include "launcher_internal.h"

#include <algorithm>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <thread>

#ifndef _WIN32
#include <csignal>
#endif

#include "imgui.h"
#include "platform.h"
#include "ui_kit.h"

using namespace launcher_detail;

namespace {

ImVec4 StColor(Launcher::St s) {
  const ui::Palette& p = ui::Colors();
  switch (s) {
    case Launcher::St::Busy: return p.accent;
    case Launcher::St::Ok: return p.success;
    case Launcher::St::Warn: return p.warning;
    case Launcher::St::Fail: return p.danger;
    default: return p.text_dim;
  }
}

const char* StIcon(Launcher::St s) {
  switch (s) {
    case Launcher::St::Ok: return ICON_FA_CIRCLE_CHECK;
    case Launcher::St::Warn: return ICON_FA_TRIANGLE_EXCLAMATION;
    case Launcher::St::Fail: return ICON_FA_CIRCLE_XMARK;
    case Launcher::St::Busy: return ICON_FA_SPINNER;
    default: return ICON_FA_CIRCLE;
  }
}

ImVec4 Mix(const ImVec4& a, const ImVec4& b, float t) {
  return ImVec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t);
}

void Spinner(ImDrawList* dl, ImVec2 c, float r, float thick, ImU32 col) {
  const float t = static_cast<float>(ImGui::GetTime());
  const float a0 = t * 5.5f, a1 = a0 + 1.9f + 0.9f * std::sin(t * 2.2f);
  dl->PathClear();
  for (int i = 0; i <= 24; ++i) {
    const float a = a0 + (a1 - a0) * i / 24.0f;
    dl->PathLineTo(ImVec2(c.x + std::cos(a) * r, c.y + std::sin(a) * r));
  }
  dl->PathStroke(col, 0, thick);
}

// Text centred on x, clipped to width w.
void CenterText(ImDrawList* dl, ImFont* f, float size, float cx, float y, float w, ImU32 col, const std::string& s) {
  std::string t = s;
  ImVec2 ts = f->CalcTextSizeA(size, FLT_MAX, 0, t.c_str());
  while (ts.x > w && t.size() > 3) {
    // drop the last UTF-8 character
    size_t cut = t.size() - 1;
    while (cut > 0 && (static_cast<unsigned char>(t[cut]) & 0xC0) == 0x80) --cut;
    t.resize(cut);
    ts = f->CalcTextSizeA(size, FLT_MAX, 0, (t + "…").c_str());
    if (ts.x <= w) {
      t += "…";
      break;
    }
  }
  dl->AddText(f, size, ImVec2(cx - ts.x * 0.5f, y), col, t.c_str());
}

// A section card with a title bar, rounded like the step bar and the banner.
void CardBegin(const char* icon, const char* title, const char* id) {
  const ui::Palette& p = ui::Colors();
  const float s = ui::Scale(), fs = ImGui::GetFontSize();
  ImGui::PushStyleColor(ImGuiCol_ChildBg, p.card);
  ImGui::PushStyleColor(ImGuiCol_Border, p.card_border);
  ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 8 * s);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(14 * s, 10 * s));
  ImGui::BeginChild(id, ImVec2(0, 0), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysUseWindowPadding);
  const ImVec2 wp = ImGui::GetWindowPos();
  const float w = ImGui::GetWindowWidth(), h = fs * 2.2f;
  ImDrawList* dl = ImGui::GetWindowDrawList();
  dl->AddRectFilled(ImVec2(wp.x + 1, wp.y + 1), ImVec2(wp.x + w - 1, wp.y + h), ImGui::GetColorU32(p.header), 8 * s,
                    ImDrawFlags_RoundCornersTop);
  dl->AddLine(ImVec2(wp.x + 1, wp.y + h), ImVec2(wp.x + w - 1, wp.y + h), ImGui::GetColorU32(p.card_border));
  const float ty = wp.y + (h - fs) * 0.5f;
  dl->AddText(ImVec2(wp.x + 14 * s, ty), ImGui::GetColorU32(p.accent), icon);
  ImFont* bold = ui::GetFonts().bold ? ui::GetFonts().bold : ImGui::GetFont();
  dl->AddText(bold, fs, ImVec2(wp.x + 14 * s + fs * 1.6f, ty), ImGui::GetColorU32(p.text), title);
  ImGui::SetCursorPosY(h + 10 * s);
}

void CardEnd() {
  ImGui::Dummy(ImVec2(0, 2 * ui::Scale()));
  ImGui::EndChild();
  ImGui::PopStyleVar(2);
  ImGui::PopStyleColor(2);
  ImGui::Dummy(ImVec2(0, 4 * ui::Scale()));
}

}  // namespace

bool Launcher::Btn(const char* id, const char* icon, const char* text, int kind, float w) {
  ImGui::PushID(id);
  const float s = ui::Scale();
  ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(12 * s, 6 * s));
  ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 5 * s);
  const bool r = ui::Button(icon, text, static_cast<ui::Kind>(kind), ImVec2(w, 0));
  ImGui::PopStyleVar(2);
  ui::RecordTarget(id);
  ImGui::PopID();
  return r;
}

void Launcher::Frame() {
  Update();
  TourTick();
  const float s = ui::Scale();
  ImGuiViewport* vp = ImGui::GetMainViewport();
  ImGui::SetNextWindowPos(vp->WorkPos);
  ImGui::SetNextWindowSize(vp->WorkSize);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
  ImGui::Begin("##launcher", nullptr,
               ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus |
                   ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
  ImGui::PopStyleVar();
  DrawHeader();
  const float pad = 18 * s;
  ImGui::SetCursorPos(ImVec2(pad, ImGui::GetCursorPosY() + 12 * s));
  ImGui::BeginChild("##body", ImVec2(vp->WorkSize.x - 2 * pad, vp->WorkSize.y - ImGui::GetCursorPosY() - 14 * s),
                    ImGuiChildFlags_None, ImGuiWindowFlags_NoBackground);
  DrawSteps();
  ImGui::Dummy(ImVec2(0, 10 * s));
  DrawBanner();
  ImGui::Dummy(ImVec2(0, 10 * s));
  const float w = ImGui::GetContentRegionAvail().x;
  const bool wide = w > 820 * s;
  if (wide) {
    const float left = std::floor(w * 0.56f);
    ImGui::BeginGroup();
    ImGui::PushItemWidth(left);
    ImGui::BeginChild("##checks", ImVec2(left, 0), ImGuiChildFlags_AutoResizeY, ImGuiWindowFlags_NoBackground);
    DrawChecks();
    ImGui::EndChild();
    ImGui::PopItemWidth();
    ImGui::EndGroup();
    ImGui::SameLine(0, 12 * s);
    ImGui::BeginChild("##settings", ImVec2(0, 0), ImGuiChildFlags_AutoResizeY, ImGuiWindowFlags_NoBackground);
    DrawSettings();
    ImGui::EndChild();
  } else {
    DrawChecks();
    DrawSettings();
  }
  DrawLog();
  ImGui::EndChild();
  DrawModals();
  ImGui::End();
}

void Launcher::DrawHeader() {
  const ui::Palette& p = ui::Colors();
  const ui::Fonts& f = ui::GetFonts();
  const float s = ui::Scale();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec2 wp = ImGui::GetWindowPos();
  const float W = ImGui::GetWindowWidth(), H = 64 * s;
  dl->AddRectFilled(wp, ImVec2(wp.x + W, wp.y + H), ImGui::GetColorU32(p.chrome));
  dl->AddLine(ImVec2(wp.x, wp.y + H), ImVec2(wp.x + W, wp.y + H), ImGui::GetColorU32(p.card_border));
  // Logo: a rounded tile in the accent colour with a car.
  const float L = 40 * s;
  const ImVec2 lo(wp.x + 18 * s, wp.y + (H - L) * 0.5f);
  dl->AddRectFilled(lo, ImVec2(lo.x + L, lo.y + L), ImGui::GetColorU32(p.accent), 10 * s);
  dl->AddRectFilled(lo, ImVec2(lo.x + L, lo.y + L * 0.5f), IM_COL32(255, 255, 255, 28), 10 * s, ImDrawFlags_RoundCornersTop);
  ImFont* tf = f.title ? f.title : ImGui::GetFont();
  const float ts = tf->FontSize;
  const ImVec2 ic = tf->CalcTextSizeA(ts, FLT_MAX, 0, ICON_FA_CAR_SIDE);
  dl->AddText(tf, ts, ImVec2(lo.x + (L - ic.x) * 0.5f, lo.y + (L - ts) * 0.5f), IM_COL32_WHITE, ICON_FA_CAR_SIDE);
  const float tx = lo.x + L + 14 * s;
  dl->AddText(tf, ts, ImVec2(tx, wp.y + 11 * s), ImGui::GetColorU32(p.text), "CARLA CoSim Studio");
  const float tw = tf->CalcTextSizeA(ts, FLT_MAX, 0, "CARLA CoSim Studio").x;
  ImFont* bf = f.bold ? f.bold : ImGui::GetFont();
  const float fs = ImGui::GetFontSize();
  const char* tag = "远程启动器";
  const ImVec2 tg = bf->CalcTextSizeA(fs * 0.86f, FLT_MAX, 0, tag);
  const ImVec2 ta(tx + tw + 10 * s, wp.y + 13 * s);
  dl->AddRectFilled(ta, ImVec2(ta.x + tg.x + 14 * s, ta.y + tg.y + 6 * s), ImGui::GetColorU32(ui::WithAlpha(p.accent, 0.16f)), 10 * s);
  dl->AddText(bf, fs * 0.86f, ImVec2(ta.x + 7 * s, ta.y + 3 * s), ImGui::GetColorU32(p.accent), tag);
  dl->AddText(ImGui::GetFont(), fs * 0.92f, ImVec2(tx, wp.y + 11 * s + ts + 4 * s), ImGui::GetColorU32(p.text_dim),
              "这台电脑运行 CarSim 和仿真界面 · CARLA、后端和控制算法在云服务器上");
  // Right: help, logs, theme.
  const float bh = ImGui::GetFrameHeight();
  float x = W - 18 * s;
  auto right_button = [&](const char* id, const char* icon, const char* label, const char* tip) {
    const std::string text = std::string(icon) + "  " + label;
    const float bw = ImGui::CalcTextSize(text.c_str()).x + 20 * s;
    x -= bw;
    ImGui::SetCursorPos(ImVec2(x, (H - bh) * 0.5f));
    x -= 6 * s;
    ImGui::PushID(id);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0, 0, 0, 0));
    const bool r = ImGui::Button(text.c_str(), ImVec2(bw, 0));
    ImGui::PopStyleColor(2);
    ui::RecordTarget(id);
    if (tip && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tip);
    ImGui::PopID();
    return r;
  };
  if (right_button("hdr:theme", dark_ ? ICON_FA_SUN : ICON_FA_MOON, dark_ ? "浅色" : "深色", "切换浅色 / 深色界面")) {
    dark_ = !dark_;
    theme_changed_ = true;
    SaveSettings();
  }
  if (right_button("hdr:logs", ICON_FA_FOLDER_OPEN, "日志", ("打开日志文件夹：" + state_dir_).c_str()))
    plat::OpenWithSystem(state_dir_);
  if (right_button("hdr:help", ICON_FA_BOOK_OPEN, "使用说明", "打开使用说明（常见问题也在里面）")) {
    if (!plat::OpenWithSystem(plat::FileExists(notes_) ? notes_ : kDocUrl)) plat::OpenWithSystem(kDocUrl);
  }
  ImGui::SetCursorPos(ImVec2(0, H));
  ImGui::Dummy(ImVec2(0, 0));
}

void Launcher::DrawSteps() {
  const ui::Palette& p = ui::Colors();
  const ui::Fonts& f = ui::GetFonts();
  const float s = ui::Scale();
  const float fs = ImGui::GetFontSize();
  St env = St::Busy;
  if (phase_ != Phase::Checking) {
    env = St::Ok;
    for (const auto& c : checks_)
      if (c.st == St::Fail) env = St::Fail;
    if (pip_) env = St::Busy;
  }
  std::string env_detail = env == St::Ok ? "全部通过" : env == St::Fail ? "有问题要处理" : "正在检查…";
  if (env == St::Fail) {
    int n = 0;
    for (const auto& c : checks_) n += c.st == St::Fail;
    env_detail = std::to_string(n) + " 项需要处理";
  }
  struct Node {
    const char* icon;
    const char* name;
    St st;
    std::string detail;
  } nodes[4] = {{ICON_FA_LIST_CHECK, "环境检查", env, env_detail},
                {ICON_FA_CLOUD, "云端连接", cloud_.st, cloud_.detail.empty() ? "未连接" : cloud_.detail},
                {ICON_FA_GEARS, "CarSim 服务", svc_.st, svc_.detail.empty() ? "未启动" : svc_.detail},
                {ICON_FA_DISPLAY, "仿真界面", gui_.st, gui_.detail.empty() ? "未打开" : gui_.detail}};
  if (!Running() && phase_ != Phase::Stopped && phase_ != Phase::Failed) {
    nodes[1].detail = "未连接";
    nodes[2].detail = "未启动";
    nodes[3].detail = "未打开";
  }
  const float W = ImGui::GetContentRegionAvail().x;
  const float H = 92 * s;
  const ImVec2 o = ImGui::GetCursorScreenPos();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  dl->AddRectFilled(o, ImVec2(o.x + W, o.y + H), ImGui::GetColorU32(p.card), 8 * s);
  dl->AddRect(o, ImVec2(o.x + W, o.y + H), ImGui::GetColorU32(p.card_border), 8 * s);
  const float col = W / 4.0f, R = 17 * s, cy = o.y + 12 * s + R;
  for (int i = 0; i < 4; ++i) {
    const float cx = o.x + col * (i + 0.5f);
    if (i < 3) {  // connector to the next node
      const float x0 = cx + R + 8 * s, x1 = cx + col - R - 8 * s;
      const bool done = nodes[i].st == St::Ok && nodes[i + 1].st != St::Idle;
      dl->AddLine(ImVec2(x0, cy), ImVec2(x1, cy), ImGui::GetColorU32(done ? ui::WithAlpha(p.success, 0.8f) : p.card_border), 2 * s);
    }
    const ImVec4 c = StColor(nodes[i].st);
    const bool active = nodes[i].st != St::Idle;
    dl->AddCircleFilled(ImVec2(cx, cy), R, ImGui::GetColorU32(active ? ui::WithAlpha(c, 0.16f) : p.field), 40);
    dl->AddCircle(ImVec2(cx, cy), R, ImGui::GetColorU32(active ? c : p.card_border), 40, 1.5f * s);
    if (nodes[i].st == St::Busy) Spinner(dl, ImVec2(cx, cy), R + 4 * s, 2.5f * s, ImGui::GetColorU32(p.accent));
    const char* icon = nodes[i].st == St::Ok ? ICON_FA_CHECK : nodes[i].st == St::Fail ? ICON_FA_XMARK : nodes[i].icon;
    const ImVec2 is = ImGui::CalcTextSize(icon);
    dl->AddText(ImVec2(cx - is.x * 0.5f, cy - is.y * 0.5f), ImGui::GetColorU32(active ? c : p.text_dim), icon);
    ImFont* bf = f.bold ? f.bold : ImGui::GetFont();
    CenterText(dl, bf, fs, cx, cy + R + 7 * s, col - 12 * s, ImGui::GetColorU32(p.text), nodes[i].name);
    CenterText(dl, ImGui::GetFont(), fs * 0.86f, cx, cy + R + 9 * s + fs, col - 12 * s,
               ImGui::GetColorU32(nodes[i].st == St::Idle ? p.text_dim : Mix(c, p.text, 0.25f)), nodes[i].detail);
  }
  ImGui::Dummy(ImVec2(W, H));
}

void Launcher::DrawBanner() {
  const ui::Palette& p = ui::Colors();
  const ui::Fonts& f = ui::GetFonts();
  const float s = ui::Scale();
  const float fs = ImGui::GetFontSize();
  St st = St::Idle;
  std::string title, detail;
  const std::string server = user_ + "@" + host_ + ":" + std::to_string(port_);
  switch (phase_) {
    case Phase::Checking:
      st = St::Busy;
      title = "正在检查这台电脑的环境…";
      detail = "启动包文件、SSH、Python 和 numpy、本机端口";
      break;
    case Phase::Idle:
      if (checks_ok_) {
        st = St::Ok;
        title = "一切就绪，可以启动";
        detail = "点“启动”：连接云端服务器 " + server + "，然后自动打开仿真界面";
      } else {
        st = St::Fail;
        title = "还不能启动：请先处理下面标红的项目";
        detail = "处理好以后点“重新检查”";
      }
      break;
    case Phase::Connecting:
      st = St::Busy;
      title = "正在连接云端服务器…";
      detail = server + " · 已用 " + Elapsed(Since(start_t_));
      break;
    case Phase::Starting:
      st = reconnect_pending_ ? St::Warn : St::Busy;
      title = reconnect_pending_ ? "与云端的连接断了，正在重连…" : "云端正在准备：" + cloud_.detail;
      detail = "已用 " + Elapsed(Since(start_t_)) + " · 首次启动 CARLA 约需 1 分钟，就绪后自动打开仿真界面";
      break;
    case Phase::Ready:
      if (reconnect_pending_ || cloud_.st == St::Warn || !server_ready_) {
        st = St::Warn;
        title = "与云端的连接断了，正在重连…";
        detail = "仿真界面会在云端重新连上后自动恢复连接";
      } else if (svc_.st == St::Fail) {
        st = St::Warn;
        title = "CarSim 服务停止了";
        detail = svc_.detail + " · 运行日志里有原因；点“重启 CarSim 服务”再试";
      } else {
        st = St::Ok;
        title = gui_.st == St::Busy ? "就绪：正在打开仿真界面…" : "就绪：可以在仿真界面里开始仿真了";
        detail = "已运行 " + Elapsed(Since(start_t_)) + " · 关闭仿真界面后会自动断开云端连接";
      }
      break;
    case Phase::Stopping:
      st = St::Busy;
      title = "正在断开…";
      detail = "停止 CarSim 服务，结束云端的会话";
      break;
    case Phase::Stopped:
      st = St::Idle;
      title = stop_note_.empty() ? "已断开" : stop_note_ + "，云端连接已断开";
      detail = "需要继续仿真时点“再次启动”";
      break;
    case Phase::Failed:
      st = St::Fail;
      title = fail_title_;
      detail = fail_hint_;
      break;
  }
  const ImVec4 c = StColor(st);
  const float W = ImGui::GetContentRegionAvail().x;
  const ImVec2 o = ImGui::GetCursorScreenPos();
  // buttons first (their width limits the text)
  struct B {
    const char* id;
    const char* icon;
    const char* text;
    int kind;
  };
  std::vector<B> bs;
  if (phase_ == Phase::Idle && checks_ok_) bs.push_back({"banner:start", ICON_FA_PLAY, "启动", 0});
  if (phase_ == Phase::Idle && !checks_ok_) bs.push_back({"banner:recheck", ICON_FA_ROTATE_RIGHT, "重新检查", 1});
  if (phase_ == Phase::Starting && svc_.st == St::Fail && !service_proc_)
    bs.push_back({"banner:restart_service", ICON_FA_ROTATE_RIGHT, "重启 CarSim 服务", 0});
  if (phase_ == Phase::Connecting || phase_ == Phase::Starting) bs.push_back({"banner:stop", ICON_FA_STOP, "取消", 1});
  if (phase_ == Phase::Ready) {
    if (svc_.st == St::Fail && !service_proc_) bs.push_back({"banner:restart_service", ICON_FA_ROTATE_RIGHT, "重启 CarSim 服务", 0});
    if (!gui_proc_) bs.push_back({"banner:open_gui", ICON_FA_DISPLAY, "打开仿真界面", 0});
    bs.push_back({"banner:stop", ICON_FA_STOP, "停止并断开", 2});
  }
  if (phase_ == Phase::Stopped) bs.push_back({"banner:start", ICON_FA_PLAY, "再次启动", 0});
  if (phase_ == Phase::Failed) {
    bs.push_back({"banner:retry", ICON_FA_ROTATE_RIGHT, "重试", 0});
  }
  float bw_total = 0;
  const float bpad = 24 * s;
  for (const auto& b : bs) bw_total += ImGui::CalcTextSize((std::string(b.icon) + "  " + b.text).c_str()).x + bpad + 8 * s;
  const float text_w = W - 90 * s - bw_total - 16 * s;
  ImFont* tf = f.title ? f.title : ImGui::GetFont();
  const float tsz = tf->FontSize;
  const ImVec2 dsz = ImGui::GetFont()->CalcTextSizeA(fs * 0.95f, FLT_MAX, text_w, detail.c_str());
  const float H = std::max(84 * s, 22 * s + tsz + 6 * s + dsz.y + 18 * s);
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec4 bg = Mix(p.card, c, ui::IsDark() ? 0.10f : 0.07f);
  dl->AddRectFilled(o, ImVec2(o.x + W, o.y + H), ImGui::GetColorU32(bg), 8 * s);
  dl->AddRect(o, ImVec2(o.x + W, o.y + H), ImGui::GetColorU32(ui::WithAlpha(c, 0.45f)), 8 * s);
  dl->AddRectFilled(o, ImVec2(o.x + 5 * s, o.y + H), ImGui::GetColorU32(c), 8 * s, ImDrawFlags_RoundCornersLeft);
  // icon
  const ImVec2 ic(o.x + 46 * s, o.y + H * 0.5f);
  if (st == St::Busy) {
    Spinner(dl, ic, 17 * s, 3.5f * s, ImGui::GetColorU32(c));
  } else {
    const char* icon = st == St::Ok ? ICON_FA_CIRCLE_CHECK : st == St::Fail ? ICON_FA_CIRCLE_XMARK
                       : st == St::Warn ? ICON_FA_TRIANGLE_EXCLAMATION : ICON_FA_CIRCLE_PAUSE;
    const float isz = tsz * 1.45f;
    const ImVec2 is = tf->CalcTextSizeA(isz, FLT_MAX, 0, icon);
    dl->AddText(tf, isz, ImVec2(ic.x - is.x * 0.5f, ic.y - is.y * 0.5f), ImGui::GetColorU32(c), icon);
  }
  const float tx = o.x + 80 * s;
  const float ty = o.y + (H - (tsz + 6 * s + dsz.y)) * 0.5f;
  dl->AddText(tf, tsz, ImVec2(tx, ty), ImGui::GetColorU32(p.text), title.c_str());
  dl->AddText(ImGui::GetFont(), fs * 0.95f, ImVec2(tx, ty + tsz + 6 * s), ImGui::GetColorU32(p.text_dim), detail.c_str(),
              nullptr, text_w);
  // buttons, right-aligned, vertically centred
  float x = o.x + W - 18 * s;
  for (auto it = bs.rbegin(); it != bs.rend(); ++it) x -= ImGui::CalcTextSize((std::string(it->icon) + "  " + it->text).c_str()).x + bpad + 8 * s;
  const float bh = ImGui::GetFontSize() + 12 * s;
  for (const auto& b : bs) {
    ImGui::SetCursorScreenPos(ImVec2(x + 8 * s, o.y + (H - bh) * 0.5f));
    const float bw = ImGui::CalcTextSize((std::string(b.icon) + "  " + b.text).c_str()).x + bpad;
    if (Btn(b.id, b.icon, b.text, b.kind, bw)) {
      const std::string id = b.id;
      if (id == "banner:start" || id == "banner:retry") {
        if (id == "banner:retry" && !checks_ok_) StartChecks();
        else Start();
      } else if (id == "banner:recheck") {
        StartChecks();
      } else if (id == "banner:stop") {
        if (gui_proc_ && gui_proc_->Running()) ask_stop_ = true;
        else Stop(phase_ == Phase::Ready ? "已停止" : "已取消", false);
      } else if (id == "banner:restart_service") {
        RunService();
      } else if (id == "banner:open_gui") {
        StartGui();
      }
    }
    x += bw + 8 * s;
  }
  ImGui::SetCursorScreenPos(o);
  ImGui::Dummy(ImVec2(W, H));
}

void Launcher::DrawChecks() {
  const ui::Palette& p = ui::Colors();
  const float s = ui::Scale();
  const float fs = ImGui::GetFontSize();
  CardBegin(ICON_FA_LIST_CHECK, "这台电脑的环境", "card:checks");
  const bool can_act = !Running() && phase_ != Phase::Checking && !pip_;
  for (size_t i = 0; i < checks_.size(); ++i) {
    const Check& c = checks_[i];
    ImGui::PushID(static_cast<int>(i));
    const float x0 = ImGui::GetCursorPosX();
    const ImVec2 pos = ImGui::GetCursorScreenPos();
    const ImVec4 col = StColor(c.st);
    if (c.st == St::Busy) {
      Spinner(ImGui::GetWindowDrawList(), ImVec2(pos.x + fs * 0.5f, pos.y + fs * 0.62f), fs * 0.42f, 2.0f * s,
              ImGui::GetColorU32(col));
      ImGui::Dummy(ImVec2(fs, fs));
    } else {
      ImGui::TextColored(col, "%s", StIcon(c.st));
    }
    ImGui::SameLine(x0 + fs * 1.6f);
    if (ui::GetFonts().bold) ImGui::PushFont(ui::GetFonts().bold);
    ImGui::TextUnformatted(c.name.c_str());
    if (ui::GetFonts().bold) ImGui::PopFont();
    ImGui::SameLine(x0 + fs * 7.0f);
    ImGui::PushStyleColor(ImGuiCol_Text, c.st == St::Fail ? p.danger : p.text_dim);
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(c.detail.c_str());
    ImGui::PopTextWrapPos();
    ImGui::PopStyleColor();
    if (c.st == St::Fail && !c.hint.empty()) {
      ImGui::Indent(fs * 1.6f);
      ImGui::PushStyleColor(ImGuiCol_Text, Mix(p.text, p.warning, 0.55f));
      ImGui::PushTextWrapPos(0.0f);
      ImGui::TextUnformatted(c.hint.c_str());
      ImGui::PopTextWrapPos();
      ImGui::PopStyleColor();
      if (!can_act) ImGui::BeginDisabled();
      if (i == kSsh) {
#ifdef _WIN32
        if (Btn("check:ssh_settings", ICON_FA_UP_RIGHT_FROM_SQUARE, "打开“可选功能”设置", 1))
          plat::OpenWithSystem("ms-settings:optionalfeatures");
#endif
      } else if (i == kPython) {
        if (Btn("check:py_download", ICON_FA_DOWNLOAD, "下载 Python", 1)) plat::OpenWithSystem(kPythonUrl);
        ImGui::SameLine();
        if (Btn("check:py_pick", ICON_FA_FOLDER_OPEN, "选择 python.exe…", 1)) {
          std::string path, err;
#ifdef _WIN32
          const char* ext = "exe";
#else
          const char* ext = "";
#endif
          if (plat::PickFile("选择 python.exe", ext, path, err)) {
            python_setting_ = path;
            SaveSettings();
            Log(kLauncher, kInfo, "使用指定的 Python：" + path);
            StartChecks();
          } else if (!err.empty()) {
            Log(kLauncher, kWarn, err);
          }
        }
      } else if (i == kNumpy) {
        if (Btn("check:numpy", ICON_FA_DOWNLOAD, "安装 numpy", 0)) InstallNumpy();
      } else if (i == kPorts && !busy_pids_.empty()) {
        if (Btn("check:kill_old", ICON_FA_PLUG_CIRCLE_XMARK, "结束旧连接", 0)) {
          for (long pid : busy_pids_) {
#ifdef _WIN32
            if (HANDLE h = OpenProcess(PROCESS_TERMINATE, FALSE, static_cast<DWORD>(pid))) {
              TerminateProcess(h, 1);
              CloseHandle(h);
            }
#else
            kill(static_cast<pid_t>(pid), SIGTERM);
#endif
            Log(kLauncher, kInfo, "结束了占用端口的旧连接（ssh，PID " + std::to_string(pid) + "）");
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
          StartChecks();
        }
      }
      if (!can_act) ImGui::EndDisabled();
      ImGui::Unindent(fs * 1.6f);
    }
    ImGui::Dummy(ImVec2(0, 2 * s));
    ImGui::PopID();
  }
  ImGui::Dummy(ImVec2(0, 2 * s));
  if (!can_act) ImGui::BeginDisabled();
  if (Btn("check:recheck", ICON_FA_ROTATE_RIGHT, "重新检查", 1)) StartChecks();
  if (!can_act) ImGui::EndDisabled();
  CardEnd();
}

void Launcher::DrawSettings() {
  const ui::Palette& p = ui::Colors();
  const float fs = ImGui::GetFontSize();
  CardBegin(ICON_FA_SLIDERS, "连接与设置", "card:settings");
  const float x0 = ImGui::GetCursorPosX();
  auto row = [&](const char* label) {
    ImGui::AlignTextToFramePadding();
    ImGui::PushStyleColor(ImGuiCol_Text, p.text_dim);
    ImGui::TextUnformatted(label);
    ImGui::PopStyleColor();
    ImGui::SameLine(x0 + fs * 5.2f);
  };
  row("云服务器");
  ImGui::TextUnformatted((user_ + "@" + host_ + (port_ ? ":" + std::to_string(port_) : "")).c_str());
  row("");
  ui::DimWrapped("地址和钥匙在启动包里设定；服务器换了请用新的启动包");
  row("本机端口");
  ImGui::Text("%d（界面）· %d（CarSim 服务）", local_gui_port_, local_carsim_port_);
  ImGui::Dummy(ImVec2(0, 2));
  row("Python");
  const bool can = !Running() && phase_ != Phase::Checking && !pip_;
  if (!can) ImGui::BeginDisabled();
  if (python_setting_.empty()) {
    ImGui::TextUnformatted("自动查找（py -3，再 python）");
  } else {
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(python_setting_.c_str());
    ImGui::PopTextWrapPos();
  }
  row("");
  if (Btn("set:py_pick", ICON_FA_FOLDER_OPEN, "选择…", 1)) {
    std::string path, err;
#ifdef _WIN32
    const char* ext = "exe";
#else
    const char* ext = "";
#endif
    if (plat::PickFile("选择 python.exe（装有 numpy 的 64 位 Python）", ext, path, err)) {
      python_setting_ = path;
      SaveSettings();
      Log(kLauncher, kInfo, "使用指定的 Python：" + path);
      StartChecks();
    } else if (!err.empty()) {
      Log(kLauncher, kWarn, err);
    }
  }
  if (!python_setting_.empty()) {
    ImGui::SameLine();
    if (Btn("set:py_auto", ICON_FA_WAND_MAGIC_SPARKLES, "改回自动", 1)) {
      python_setting_.clear();
      SaveSettings();
      Log(kLauncher, kInfo, "Python 改回自动查找");
      StartChecks();
    }
  }
  if (!can) ImGui::EndDisabled();
  ImGui::Dummy(ImVec2(0, 2));
  row("运行记录");
  ui::DimWrapped("保存在云服务器上（carsim_carla_bridge/runs/…），可在仿真界面的“数据浏览”里查看");
  CardEnd();
}

void Launcher::DrawLog() {
  const ui::Palette& p = ui::Colors();
  const float s = ui::Scale();
  const float fs = ImGui::GetFontSize();
  ImGui::Dummy(ImVec2(0, 2 * s));
  const float W = ImGui::GetContentRegionAvail().x;
  const float H = std::max(ImGui::GetContentRegionAvail().y, 150 * s);
  ImGui::PushStyleColor(ImGuiCol_ChildBg, p.card);
  ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 8 * s);
  ImGui::BeginChild("##logcard", ImVec2(W, H), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar);
  ImGui::SetCursorPos(ImVec2(12 * s, 8 * s));
  ImGui::TextColored(p.accent, ICON_FA_TERMINAL);
  ImGui::SameLine();
  if (ui::GetFonts().bold) ImGui::PushFont(ui::GetFonts().bold);
  ImGui::TextUnformatted("运行日志");
  if (ui::GetFonts().bold) ImGui::PopFont();
  ImGui::SameLine(0, 16 * s);
  static const char* kTabs[] = {"全部", "云端", "CarSim 服务", "仿真界面", "启动器"};
  static const int kTabSrc[] = {-1, kCloud, kService, kGui, kLauncher};
  for (int i = 0; i < 5; ++i) {
    const bool on = log_filter_ == kTabSrc[i];
    ImGui::PushStyleColor(ImGuiCol_Button, on ? ui::WithAlpha(p.accent, 0.22f) : ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_Border, on ? ui::WithAlpha(p.accent, 0.6f) : ImVec4(0, 0, 0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 10 * s);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(9 * s, 2 * s));
    ImGui::SameLine(0, 4 * s);
    const std::string id = std::string(kTabs[i]) + "##logtab";
    if (ImGui::Button(id.c_str())) {
      log_filter_ = kTabSrc[i];
      log_follow_ = true;
    }
    ui::RecordTarget(std::string("log:tab") + std::to_string(i));
    ImGui::PopStyleVar(2);
    ImGui::PopStyleColor(2);
  }
  static const char* kSrcName[] = {"启动器", "云端", "CarSim", "界面"};
  const char* copy = ICON_FA_COPY "  复制";
  const float cw = ImGui::CalcTextSize(copy).x + 16 * s;
  ImGui::SameLine(W - cw - 12 * s);
  ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(8 * s, 2 * s));
  if (ImGui::Button(copy)) {
    std::string all;
    for (const auto& l : log_)
      if (log_filter_ < 0 || l.src == log_filter_) all += l.time + " " + kSrcName[l.src] + "  " + l.text + "\n";
    ImGui::SetClipboardText(all.c_str());
  }
  if (ImGui::IsItemHovered()) ImGui::SetTooltip("把显示的日志复制到剪贴板（发给别人帮忙看问题时用）");
  ImGui::PopStyleVar();
  ImGui::SetCursorPosX(0);
  ImGui::Dummy(ImVec2(0, 2 * s));
  const ImVec2 lp = ImGui::GetCursorScreenPos();
  ImGui::GetWindowDrawList()->AddLine(ImVec2(lp.x, lp.y), ImVec2(lp.x + W, lp.y), ImGui::GetColorU32(p.card_border));
  ImGui::SetCursorPos(ImVec2(12 * s, ImGui::GetCursorPosY() + 4 * s));
  ImGui::BeginChild("##loglines", ImVec2(W - 16 * s, ImGui::GetContentRegionAvail().y - 6 * s), ImGuiChildFlags_None);
  ImGui::Dummy(ImVec2(0, 2 * s));
  const ImVec4 src_col[] = {p.text_dim, Mix(p.accent, p.text, 0.2f), Mix(ImVec4(0.66f, 0.49f, 0.90f, 1), p.text, 0.2f),
                            Mix(ImVec4(0.93f, 0.55f, 0.24f, 1), p.text, 0.2f)};
  ImFont* mono = ui::GetFonts().mono;
  for (const auto& l : log_) {
    if (log_filter_ >= 0 && l.src != log_filter_) continue;
    if (mono) ImGui::PushFont(mono);
    ImGui::TextColored(ui::WithAlpha(p.text_dim, 0.8f), "%s", l.time.c_str());
    if (mono) ImGui::PopFont();
    ImGui::SameLine(fs * 4.6f);
    ImGui::TextColored(src_col[l.src], "%s", kSrcName[l.src]);
    ImGui::SameLine(fs * 8.4f);
    const ImVec4 tc = l.lvl == kErr ? p.danger : l.lvl == kWarn ? p.warning : l.lvl == kOk ? p.success : p.text;
    ImGui::PushStyleColor(ImGuiCol_Text, tc);
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(l.text.c_str());
    ImGui::PopTextWrapPos();
    ImGui::PopStyleColor();
  }
  // Follow new lines unless the user scrolled up to read.
  if (ImGui::GetScrollY() < ImGui::GetScrollMaxY() - 4) {
    if (ImGui::IsWindowHovered() && ImGui::GetIO().MouseWheel != 0) log_follow_ = false;
  } else {
    log_follow_ = true;
  }
  if (log_follow_ && log_.size() != log_seen_) ImGui::SetScrollHereY(1.0f);
  log_seen_ = log_.size();
  ImGui::EndChild();
  ImGui::EndChild();
  ImGui::PopStyleVar();
  ImGui::PopStyleColor();
}

void Launcher::DrawModals() {
  const ui::Palette& p = ui::Colors();
  const float s = ui::Scale();
  auto modal = [&](const char* id, bool& flag, const char* title, const std::string& text, const char* ok_id,
                   const char* ok_text, const std::function<void()>& on_ok) {
    if (flag && !ImGui::IsPopupOpen(id)) ImGui::OpenPopup(id);
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(ImVec2(460 * s, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(20 * s, 16 * s));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8 * s);
    if (ImGui::BeginPopupModal(id, nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize)) {
      if (ui::GetFonts().title) ImGui::PushFont(ui::GetFonts().title);
      ImGui::TextColored(p.warning, ICON_FA_TRIANGLE_EXCLAMATION);
      ImGui::SameLine();
      ImGui::TextUnformatted(title);
      if (ui::GetFonts().title) ImGui::PopFont();
      ImGui::Dummy(ImVec2(0, 4 * s));
      ImGui::PushTextWrapPos(0.0f);
      ImGui::TextUnformatted(text.c_str());
      ImGui::PopTextWrapPos();
      ImGui::Dummy(ImVec2(0, 10 * s));
      const float bw = 130 * s;
      ImGui::SetCursorPosX(ImGui::GetWindowWidth() - 2 * bw - 28 * s);
      if (Btn(ok_id, ICON_FA_POWER_OFF, ok_text, 2, bw)) {
        flag = false;
        ImGui::CloseCurrentPopup();
        on_ok();
      }
      ImGui::SameLine();
      if (Btn("modal:cancel", "", "取消", 1, bw) || ImGui::IsKeyPressed(ImGuiKey_Escape)) {
        flag = false;
        ImGui::CloseCurrentPopup();
      }
      ImGui::EndPopup();
    }
    ImGui::PopStyleVar(2);
  };
  const bool gui_open = gui_proc_ && gui_proc_->Running();
  modal("##quit", ask_quit_, "关闭启动器？",
        gui_open ? "仿真界面还开着。关闭启动器会同时关闭仿真界面（界面里没保存的配置会丢失）、CarSim 服务和云端连接。"
                 : "关闭启动器会断开云端连接，并关闭 CarSim 服务。",
        "modal:quit", "全部关闭", [this] {
          Stop("启动器关闭", false);
          quit_ = true;
        });
  modal("##stop", ask_stop_, "停止仿真？",
        "会关闭仿真界面（界面里没保存的配置会丢失）、CarSim 服务，并断开云端连接。", "modal:stop", "停止",
        [this] { Stop("已停止", false); });
}
