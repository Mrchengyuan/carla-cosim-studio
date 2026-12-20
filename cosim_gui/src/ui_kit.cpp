#include "ui_kit.h"

#include <algorithm>
#include <cstdio>
#include <map>

#include "imgui_internal.h"

namespace ui {

namespace {
Fonts g_fonts;
Palette g_pal;
bool g_dark = true;
float g_scale = 1.0f;

ImVec4 Hex(unsigned rgb, float a = 1.0f) {
  return ImVec4(((rgb >> 16) & 0xFF) / 255.0f, ((rgb >> 8) & 0xFF) / 255.0f, (rgb & 0xFF) / 255.0f, a);
}
ImVec4 Mix(const ImVec4& a, const ImVec4& b, float t) {
  return ImVec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t);
}
}  // namespace

Fonts& GetFonts() { return g_fonts; }
const Palette& Colors() { return g_pal; }
bool IsDark() { return g_dark; }
float Scale() { return g_scale; }
ImVec4 WithAlpha(ImVec4 c, float a) {
  c.w = a;
  return c;
}

void ApplyTheme(bool dark, float scale) {
  g_dark = dark;
  g_scale = scale;
  Palette& p = g_pal;
  if (dark) {  // deep midnight slate: crisp elevation hierarchy for engineering tools
    p.bg = Hex(0x11151C);
    p.panel = Hex(0x171D27);
    p.card = Hex(0x1E2533);
    p.header = Hex(0x252E3F);
    p.card_border = Hex(0x2E394E);
    p.field = Hex(0x121721);
    p.text = Hex(0xE6ECF5);
    p.text_dim = Hex(0x8D9BB0);
    p.accent = Hex(0x4C8DFF);
    p.accent_hover = Hex(0x66A0FF);
    p.accent_active = Hex(0x3674E6);
    p.success = Hex(0x3DD68C);
    p.warning = Hex(0xF5B942);
    p.danger = Hex(0xF26368);
    p.plot_bg = Hex(0x121721);
    p.chrome = Hex(0x161B24);
  } else {  // studio paper: clean cool daylight neutral with elevated white cards
    p.bg = Hex(0xECF0F6);
    p.panel = Hex(0xF4F7FB);
    p.card = Hex(0xFFFFFF);
    p.header = Hex(0xEFF3F9);
    p.card_border = Hex(0xD2DBE7);
    p.field = Hex(0xFFFFFF);
    p.text = Hex(0x182230);
    p.text_dim = Hex(0x5E6C80);
    p.accent = Hex(0x2563EB);
    p.accent_hover = Hex(0x3B76F6);
    p.accent_active = Hex(0x1D4ED8);
    p.success = Hex(0x16A34A);
    p.warning = Hex(0xD97706);
    p.danger = Hex(0xDC2626);
    p.plot_bg = Hex(0xFAFCFF);
    p.chrome = Hex(0xF8FAFD);
  }

  ImGuiStyle& s = ImGui::GetStyle();
  s = ImGuiStyle();
  ImVec4* c = s.Colors;
  c[ImGuiCol_Text] = p.text;
  c[ImGuiCol_TextDisabled] = p.text_dim;
  c[ImGuiCol_WindowBg] = p.bg;
  c[ImGuiCol_ChildBg] = ImVec4(0, 0, 0, 0);
  c[ImGuiCol_PopupBg] = p.card;
  c[ImGuiCol_Border] = p.card_border;
  c[ImGuiCol_BorderShadow] = ImVec4(0, 0, 0, 0);
  c[ImGuiCol_FrameBg] = p.field;
  c[ImGuiCol_FrameBgHovered] = Mix(p.field, p.accent, dark ? 0.14f : 0.08f);
  c[ImGuiCol_FrameBgActive] = Mix(p.field, p.accent, dark ? 0.22f : 0.14f);
  c[ImGuiCol_TitleBg] = p.chrome;
  c[ImGuiCol_TitleBgActive] = p.chrome;
  c[ImGuiCol_MenuBarBg] = p.chrome;
  c[ImGuiCol_ScrollbarBg] = ImVec4(0, 0, 0, 0);
  c[ImGuiCol_ScrollbarGrab] = dark ? Hex(0x364257) : Hex(0xC2CBD8);
  c[ImGuiCol_ScrollbarGrabHovered] = dark ? Hex(0x475671) : Hex(0xA6B3C6);
  c[ImGuiCol_ScrollbarGrabActive] = p.accent;
  c[ImGuiCol_CheckMark] = p.accent;
  c[ImGuiCol_SliderGrab] = p.accent;
  c[ImGuiCol_SliderGrabActive] = p.accent_active;
  c[ImGuiCol_Button] = dark ? Hex(0x283244) : Hex(0xFFFFFF);
  c[ImGuiCol_ButtonHovered] = dark ? Hex(0x334056) : Hex(0xEDF2F8);
  c[ImGuiCol_ButtonActive] = dark ? Hex(0x3E4D66) : Hex(0xE1E8F2);
  c[ImGuiCol_Header] = WithAlpha(p.accent, dark ? 0.26f : 0.14f);
  c[ImGuiCol_HeaderHovered] = WithAlpha(p.accent, dark ? 0.18f : 0.09f);
  c[ImGuiCol_HeaderActive] = WithAlpha(p.accent, dark ? 0.34f : 0.20f);
  c[ImGuiCol_Separator] = p.card_border;
  c[ImGuiCol_SeparatorHovered] = p.accent;
  c[ImGuiCol_SeparatorActive] = p.accent;
  c[ImGuiCol_ResizeGrip] = ImVec4(0, 0, 0, 0);
  c[ImGuiCol_Tab] = p.panel;
  c[ImGuiCol_TabHovered] = p.header;
  c[ImGuiCol_TabSelected] = p.card;
  c[ImGuiCol_TabSelectedOverline] = p.accent;
  c[ImGuiCol_TabDimmed] = p.panel;
  c[ImGuiCol_TabDimmedSelected] = p.card;
  c[ImGuiCol_TabDimmedSelectedOverline] = WithAlpha(p.accent, 0.45f);
  c[ImGuiCol_DockingPreview] = WithAlpha(p.accent, 0.45f);
  c[ImGuiCol_DockingEmptyBg] = p.bg;
  c[ImGuiCol_TableHeaderBg] = p.header;
  c[ImGuiCol_TableBorderStrong] = p.card_border;
  c[ImGuiCol_TableBorderLight] = Mix(p.card, p.card_border, 0.65f);
  c[ImGuiCol_TableRowBg] = ImVec4(0, 0, 0, 0);
  c[ImGuiCol_TableRowBgAlt] = dark ? ImVec4(1, 1, 1, 0.025f) : ImVec4(0, 0, 0, 0.024f);
  c[ImGuiCol_PlotLines] = p.accent;
  c[ImGuiCol_PlotHistogram] = p.accent;
  c[ImGuiCol_NavHighlight] = p.accent;
  c[ImGuiCol_TextSelectedBg] = WithAlpha(p.accent, 0.35f);
  c[ImGuiCol_ModalWindowDimBg] = ImVec4(0, 0, 0, dark ? 0.55f : 0.35f);

  s.WindowPadding = ImVec2(10, 8);
  s.FramePadding = ImVec2(8, 5);
  s.CellPadding = ImVec2(8, 5);
  s.ItemSpacing = ImVec2(8, 7);
  s.ItemInnerSpacing = ImVec2(6, 4);
  s.IndentSpacing = 16;
  s.ScrollbarSize = 10;
  s.GrabMinSize = 10;
  s.WindowBorderSize = 0;
  s.ChildBorderSize = 1;
  s.PopupBorderSize = 1;
  s.FrameBorderSize = 1;
  s.TabBorderSize = 0;
  s.WindowRounding = 6;
  s.ChildRounding = 6;
  s.FrameRounding = 5;
  s.PopupRounding = 6;
  s.ScrollbarRounding = 4;
  s.GrabRounding = 4;
  s.TabRounding = 5;
  s.SeparatorTextBorderSize = 1;
  s.SelectableTextAlign = ImVec2(0, 0.5f);
  s.DockingSeparatorSize = 4;  // easy to grab between docked panels
  s.ScaleAllSizes(scale);
}

void DimWrapped(const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  ImGui::PushStyleColor(ImGuiCol_Text, Colors().text_dim);
  ImGui::TextWrappedV(fmt, args);
  ImGui::PopStyleColor();
  va_end(args);
}

void BeginCard(const char* icon, const char* title, const char* id) {
  const Palette& p = g_pal;
  const float fs = ImGui::GetFontSize();
  const float r = 7.0f * g_scale;
  ImGui::PushStyleColor(ImGuiCol_ChildBg, p.card);
  ImGui::PushStyleColor(ImGuiCol_Border, p.card_border);
  ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, r);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(14 * g_scale, 10 * g_scale));
  ImGui::BeginChild(id ? id : title, ImVec2(0, 0),
                    ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysUseWindowPadding);
  // Rounded title bar matching the card's top corners, with a subtle left accent bar.
  const ImVec2 wp = ImGui::GetWindowPos();
  const float w = ImGui::GetWindowWidth();
  const float h = fs * 2.15f;
  ImDrawList* dl = ImGui::GetWindowDrawList();
  dl->AddRectFilled(ImVec2(wp.x + 1, wp.y + 1), ImVec2(wp.x + w - 1, wp.y + h), ImGui::GetColorU32(p.header),
                    std::max(1.0f, r - 1.0f), ImDrawFlags_RoundCornersTop);
  dl->AddRectFilled(ImVec2(wp.x + 1, wp.y + h * 0.24f), ImVec2(wp.x + 1 + 3.0f * g_scale, wp.y + h * 0.76f),
                    ImGui::GetColorU32(p.accent), 1.5f * g_scale);
  dl->AddLine(ImVec2(wp.x + 1, wp.y + h), ImVec2(wp.x + w - 1, wp.y + h), ImGui::GetColorU32(p.card_border));
  const float ty = wp.y + (h - fs) * 0.5f;
  dl->AddText(ImVec2(wp.x + 14 * g_scale, ty), ImGui::GetColorU32(p.accent), icon);
  ImFont* bold = g_fonts.bold ? g_fonts.bold : ImGui::GetFont();
  dl->AddText(bold, fs, ImVec2(wp.x + 14 * g_scale + fs * 1.55f, ty), ImGui::GetColorU32(p.text), title);
  ImGui::SetCursorPosY(h + 10 * g_scale);
}

void EndCard() {
  ImGui::Dummy(ImVec2(0, 2 * g_scale));
  ImGui::EndChild();
  ImGui::PopStyleVar(2);
  ImGui::PopStyleColor(2);
  ImGui::Dummy(ImVec2(0, 4 * g_scale));
}

void PageHeader(const char* group, const char* icon, const char* title, const char* desc) {
  const Palette& p = g_pal;
  const float fs = ImGui::GetFontSize();
  ImGui::PushStyleColor(ImGuiCol_Text, p.text_dim);
  ImGui::SetWindowFontScale(0.90f);
  ImGui::Text("%s  " ICON_FA_ANGLE_RIGHT "  %s", group, title);
  ImGui::SetWindowFontScale(1.0f);
  ImGui::PopStyleColor();
  ImGui::Dummy(ImVec2(0, 1 * g_scale));
  if (g_fonts.title) ImGui::PushFont(g_fonts.title);
  ImGui::TextColored(p.accent, "%s", icon);
  ImGui::SameLine(0, ImGui::GetFontSize() * 0.5f);
  ImGui::TextUnformatted(title);
  if (g_fonts.title) ImGui::PopFont();
  ImGui::PushStyleColor(ImGuiCol_Text, p.text_dim);
  ImGui::TextWrapped("%s", desc);
  ImGui::PopStyleColor();
  ImGui::Dummy(ImVec2(0, 4 * g_scale));
  const ImVec2 lp = ImGui::GetCursorScreenPos();
  const float lw = ImGui::GetContentRegionAvail().x;
  ImDrawList* dl = ImGui::GetWindowDrawList();
  dl->AddLine(lp, ImVec2(lp.x + lw, lp.y), ImGui::GetColorU32(p.card_border));
  dl->AddRectFilled(ImVec2(lp.x, lp.y - 1.0f), ImVec2(lp.x + std::min(lw, fs * 2.4f), lp.y + 1.5f),
                    ImGui::GetColorU32(p.accent), 1.0f);
  ImGui::Dummy(ImVec2(0, 6 * g_scale));
}

void PanelTitle(const char* icon, const char* title) {
  const Palette& p = g_pal;
  const float fs = ImGui::GetFontSize();
  const ImVec2 wp = ImGui::GetWindowPos();
  const float w = ImGui::GetWindowWidth();
  const float h = fs * 1.9f;
  ImDrawList* dl = ImGui::GetWindowDrawList();
  dl->AddRectFilled(wp, ImVec2(wp.x + w, wp.y + h), ImGui::GetColorU32(p.header));
  dl->AddLine(ImVec2(wp.x, wp.y + h - 1), ImVec2(wp.x + w, wp.y + h - 1), ImGui::GetColorU32(p.card_border));
  const float ty = wp.y + (h - fs) * 0.5f;
  dl->AddText(ImVec2(wp.x + fs * 0.7f, ty), ImGui::GetColorU32(p.text_dim), icon);
  ImFont* bold = g_fonts.bold ? g_fonts.bold : ImGui::GetFont();
  dl->AddText(bold, fs * 0.92f, ImVec2(wp.x + fs * 2.1f, ty + fs * 0.04f), ImGui::GetColorU32(p.text_dim), title);
  ImGui::SetCursorPosY(h + 4 * g_scale);
}

float LabelWidth() { return ImGui::GetFontSize() * 9.5f; }

void Row(const char* label, const char* help, float widget_width) {
  ImGui::AlignTextToFramePadding();
  ImGui::PushStyleColor(ImGuiCol_Text, g_pal.text_dim);
  ImGui::TextUnformatted(label);
  ImGui::PopStyleColor();
  if (help) {
    ImGui::SameLine(0, 4);
    HelpMarker(help);
  }
  ImGui::SameLine(LabelWidth());
  float avail = ImGui::GetContentRegionAvail().x;
  ImGui::SetNextItemWidth(widget_width > 0 ? std::min(widget_width, avail) : std::min(avail, ImGui::GetFontSize() * 26));
}

void HelpMarker(const char* text) {
  ImGui::PushStyleColor(ImGuiCol_Text, WithAlpha(g_pal.text_dim, 0.75f));
  ImGui::SetWindowFontScale(0.85f);
  ImGui::TextUnformatted(ICON_FA_CIRCLE_QUESTION);
  ImGui::SetWindowFontScale(1.0f);
  ImGui::PopStyleColor();
  if (ImGui::BeginItemTooltip()) {
    ImGui::PushTextWrapPos(ImGui::GetFontSize() * 28.0f);
    ImGui::TextUnformatted(text);
    ImGui::PopTextWrapPos();
    ImGui::EndTooltip();
  }
}

void Splitter(const char* id, bool vertical, float length, float* size, float lo, float hi, bool invert) {
  const float t = 5.0f * g_scale;
  const ImVec2 pos = ImGui::GetCursorScreenPos();
  ImGui::InvisibleButton(id, vertical ? ImVec2(t, length) : ImVec2(length, t));
  const bool hot = ImGui::IsItemHovered() || ImGui::IsItemActive();
  if (hot) ImGui::SetMouseCursor(vertical ? ImGuiMouseCursor_ResizeEW : ImGuiMouseCursor_ResizeNS);
  if (ImGui::IsItemActive()) {
    const float d = vertical ? ImGui::GetIO().MouseDelta.x : ImGui::GetIO().MouseDelta.y;
    *size = std::max(lo, std::min(hi, *size + (invert ? -d : d)));
  }
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImU32 col = ImGui::GetColorU32(hot ? g_pal.accent : g_pal.card_border);
  if (vertical)
    dl->AddLine(ImVec2(pos.x + t * 0.5f, pos.y), ImVec2(pos.x + t * 0.5f, pos.y + length), col, hot ? 2.0f : 1.0f);
  else
    dl->AddLine(ImVec2(pos.x, pos.y + t * 0.5f), ImVec2(pos.x + length, pos.y + t * 0.5f), col, hot ? 2.0f : 1.0f);
}

bool Button(const char* icon, const char* text, Kind kind, ImVec2 size) {
  const Palette& p = g_pal;
  int pushed = 0;
  auto push = [&](ImGuiCol idx, ImVec4 col) { ImGui::PushStyleColor(idx, col); ++pushed; };
  ImVec4 base;
  switch (kind) {
    case Kind::Primary: base = p.accent; break;
    case Kind::Danger: base = p.danger; break;
    case Kind::Success: base = p.success; break;
    default: base = ImVec4(0, 0, 0, 0); break;
  }
  if (kind != Kind::Secondary) {
    push(ImGuiCol_Button, base);
    push(ImGuiCol_ButtonHovered, Mix(base, ImVec4(1, 1, 1, 1), 0.12f));
    push(ImGuiCol_ButtonActive, Mix(base, ImVec4(0, 0, 0, 1), 0.12f));
    push(ImGuiCol_Border, Mix(base, ImVec4(0, 0, 0, 1), 0.15f));
    push(ImGuiCol_Text, ImVec4(1, 1, 1, 1));
  }
  bool r = false;
  if (icon && *icon) {
    char buf[256];
    const int n = std::snprintf(buf, sizeof(buf), "%s  %s", icon, text);
    if (n >= 0 && static_cast<size_t>(n) < sizeof(buf)) {
      r = ImGui::Button(buf, size);
    } else {
      std::string label = std::string(icon) + "  " + text;
      r = ImGui::Button(label.c_str(), size);
    }
  } else {
    r = ImGui::Button(text, size);
  }
  ImGui::PopStyleColor(pushed);
  return r;
}

bool IconButton(const char* icon, const char* tooltip, const char* id) {
  ImGui::PushID(id);
  ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
  ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0, 0, 0, 0));
  ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(5 * g_scale, 3 * g_scale));
  bool r = ImGui::Button(icon);
  ImGui::PopStyleVar();
  ImGui::PopStyleColor(2);
  if (tooltip && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tooltip);
  ImGui::PopID();
  return r;
}

bool ToolButton(const char* icon, const char* label, const ImVec4& icon_color, const char* tooltip, float height,
                bool prominent) {
  const Palette& p = g_pal;
  const float fs = ImGui::GetFontSize();
  const bool disabled = (ImGui::GetCurrentContext()->CurrentItemFlags & ImGuiItemFlags_Disabled) != 0;
  const ImVec2 ts = ImGui::CalcTextSize(label);
  const float pad = fs * 0.65f;
  const ImVec2 size(pad * 2 + fs * 1.3f + ts.x, height);
  const ImVec2 pos = ImGui::GetCursorScreenPos();
  ImGui::PushID(label);
  const bool clicked = ImGui::InvisibleButton("##tb", size);
  RecordTarget(label);
  const bool hov = ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled);
  const bool act = ImGui::IsItemActive();
  ImGui::PopID();
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const float rad = 5.0f * g_scale;
  const ImVec2 end(pos.x + size.x, pos.y + size.y);
  if (prominent && !disabled) {
    const float fill_a = act ? (g_dark ? 0.34f : 0.24f) : hov ? (g_dark ? 0.25f : 0.17f) : (g_dark ? 0.16f : 0.11f);
    const float bdr_a = hov ? (g_dark ? 0.65f : 0.55f) : (g_dark ? 0.45f : 0.36f);
    dl->AddRectFilled(pos, end, ImGui::GetColorU32(WithAlpha(icon_color, fill_a)), rad);
    dl->AddRect(pos, end, ImGui::GetColorU32(WithAlpha(icon_color, bdr_a)), rad);
  } else if ((hov || act) && !disabled) {
    dl->AddRectFilled(pos, end, ImGui::GetColorU32(act ? ImGuiCol_ButtonActive : ImGuiCol_ButtonHovered), rad);
  }
  const float a = disabled ? 0.35f : 1.0f;
  const float ty = pos.y + (height - fs) * 0.5f;
  dl->AddText(ImVec2(pos.x + pad, ty), ImGui::GetColorU32(WithAlpha(icon_color, icon_color.w * a)), icon);
  dl->AddText(ImVec2(pos.x + pad + fs * 1.3f, ty), ImGui::GetColorU32(WithAlpha(p.text, a)), label);
  if (tooltip && hov && ImGui::BeginTooltip()) {
    ImGui::TextUnformatted(tooltip);
    ImGui::EndTooltip();
  }
  return clicked && !disabled;
}

void ToolSeparator(float height) {
  ImGui::SameLine(0, 6 * g_scale);
  const ImVec2 pos = ImGui::GetCursorScreenPos();
  ImGui::GetWindowDrawList()->AddLine(ImVec2(pos.x, pos.y + height * 0.2f), ImVec2(pos.x, pos.y + height * 0.8f),
                                      ImGui::GetColorU32(g_pal.card_border));
  ImGui::Dummy(ImVec2(1, height));
  ImGui::SameLine(0, 6 * g_scale);
}

void Pill(const char* text, const ImVec4& color) {
  ImDrawList* dl = ImGui::GetWindowDrawList();
  ImVec2 ts = ImGui::CalcTextSize(text);
  ImVec2 pad(9 * g_scale, 2.5f * g_scale);
  ImVec2 pos = ImGui::GetCursorScreenPos();
  float h = ImGui::GetFrameHeight();
  float y = pos.y + (h - ts.y - 2 * pad.y) * 0.5f;
  const ImVec2 a(pos.x, y), b(pos.x + ts.x + 2 * pad.x, y + ts.y + 2 * pad.y);
  const float r = (b.y - a.y) * 0.5f;
  dl->AddRectFilled(a, b, ImGui::GetColorU32(WithAlpha(color, g_dark ? 0.16f : 0.11f)), r);
  dl->AddRect(a, b, ImGui::GetColorU32(WithAlpha(color, g_dark ? 0.48f : 0.42f)), r);
  dl->AddText(ImVec2(pos.x + pad.x, y + pad.y), ImGui::GetColorU32(color), text);
  ImGui::Dummy(ImVec2(ts.x + 2 * pad.x, h));
}

bool Chip(const char* label, bool active, const ImVec4& color, const char* tooltip) {
  const Palette& p = g_pal;
  const float fs = ImGui::GetFontSize();
  const float ts_sz = fs * 0.88f;
  const ImVec2 ts = ImGui::GetFont()->CalcTextSizeA(ts_sz, 1e9f, 0, label);
  const float pad_x = fs * 0.65f;
  const float h = fs * 1.55f;
  const ImVec2 sz(ts.x + pad_x * 2.0f, h);
  const ImVec2 pos = ImGui::GetCursorScreenPos();
  const bool clicked = ImGui::InvisibleButton(label, sz);
  const bool hov = ImGui::IsItemHovered();
  const bool disabled = (ImGui::GetCurrentContext()->CurrentItemFlags & ImGuiItemFlags_Disabled) != 0;
  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImVec2 end(pos.x + sz.x, pos.y + sz.y);
  const float r = h * 0.5f;
  const ImVec4 bg = active ? WithAlpha(color, g_dark ? 0.24f : 0.15f)
                  : (hov && !disabled) ? WithAlpha(p.text, g_dark ? 0.08f : 0.06f) : p.field;
  const ImVec4 bdr = active ? WithAlpha(color, g_dark ? 0.72f : 0.65f)
                   : (hov && !disabled) ? WithAlpha(color, 0.45f) : p.card_border;
  const ImVec4 txt = active ? (g_dark ? Mix(color, ImVec4(1, 1, 1, 1), 0.35f) : color)
                            : (disabled ? WithAlpha(p.text_dim, 0.5f) : p.text_dim);
  dl->AddRectFilled(pos, end, ImGui::GetColorU32(bg), r);
  dl->AddRect(pos, end, ImGui::GetColorU32(bdr), r);
  dl->AddText(ImGui::GetFont(), ts_sz, ImVec2(pos.x + pad_x, pos.y + (h - ts.y) * 0.5f), ImGui::GetColorU32(txt), label);
  if (tooltip && hov && ImGui::BeginTooltip()) {
    ImGui::PushTextWrapPos(fs * 28.0f);
    ImGui::TextUnformatted(tooltip);
    ImGui::PopTextWrapPos();
    ImGui::EndTooltip();
  }
  return clicked && !disabled;
}

void StatusDot(const ImVec4& color) {
  ImVec2 pos = ImGui::GetCursorScreenPos();
  float h = ImGui::GetTextLineHeight();
  float r = h * 0.2f;
  ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(pos.x + r + 1, pos.y + h * 0.5f + 1), r,
                                              ImGui::GetColorU32(color));
  ImGui::Dummy(ImVec2(r * 2 + 4, h));
}

void KpiTile(const char* label, const char* value, const char* unit, float width) {
  const Palette& p = g_pal;
  const float fs = ImGui::GetFontSize();
  ImFont* big = g_fonts.mono_big ? g_fonts.mono_big : ImGui::GetFont();
  const float h = fs * 1.0f + big->FontSize + fs * 0.95f;
  const ImVec2 pos = ImGui::GetCursorScreenPos();
  const float r = 6.0f * g_scale;
  ImDrawList* dl = ImGui::GetWindowDrawList();
  dl->AddRectFilled(pos, ImVec2(pos.x + width, pos.y + h), ImGui::GetColorU32(p.field), r);
  dl->AddRectFilled(ImVec2(pos.x + 1, pos.y + 4 * g_scale), ImVec2(pos.x + 3.5f * g_scale, pos.y + h - 4 * g_scale),
                    ImGui::GetColorU32(WithAlpha(p.accent, 0.72f)), 1.5f * g_scale);
  dl->AddRect(pos, ImVec2(pos.x + width, pos.y + h), ImGui::GetColorU32(p.card_border), r);
  const float pad = fs * 0.65f;
  dl->AddText(ImGui::GetFont(), fs * 0.82f, ImVec2(pos.x + pad, pos.y + fs * 0.38f), ImGui::GetColorU32(p.text_dim), label);
  // Value right-aligned like a panel meter, unit after it.
  const float us = fs * 0.82f;
  const float uw = unit && *unit ? ImGui::GetFont()->CalcTextSizeA(us, 1e9f, 0, unit).x + fs * 0.3f : 0.0f;
  // The mono fonts only have Latin glyphs: a value in Chinese (e.g. "不限") in the
  // title font (the UI's CJK, baked closer to this size than the regular font).
  bool ascii = true;
  for (const char* c = value; *c; ++c) ascii = ascii && static_cast<unsigned char>(*c) < 0x80;
  ImFont* vf = ascii ? big : g_fonts.title ? g_fonts.title : ImGui::GetFont();
  const ImVec2 vs = vf->CalcTextSizeA(big->FontSize, 1e9f, 0, value);
  const float vy = pos.y + fs * 1.25f;
  dl->AddText(vf, big->FontSize, ImVec2(pos.x + width - pad - uw - vs.x, vy), ImGui::GetColorU32(p.text), value);
  if (uw > 0)
    dl->AddText(ImGui::GetFont(), us, ImVec2(pos.x + width - pad - uw + fs * 0.3f, vy + big->FontSize - us - fs * 0.1f),
                ImGui::GetColorU32(p.text_dim), unit);
  ImGui::Dummy(ImVec2(width, h));
}

namespace {
struct Target {
  ImVec2 center;
  int frame;  // ImGui frame it was last recorded in
};
std::map<std::string, Target>& Targets() {
  static std::map<std::string, Target> t;
  return t;
}
}  // namespace

namespace {
bool g_record_targets = false;
std::string g_tour_target;
}

void SetRecordTargets(bool on) {
  g_record_targets = on;
  if (!on) Targets().clear();
}

bool RecordingTargets() { return g_record_targets; }

void SetTourTarget(const std::string& name) { g_tour_target = name; }

void RecordTarget(const std::string& name) {
  if (!g_record_targets) return;
  RecordTarget(name, ImGui::GetItemRectMin(), ImGui::GetItemRectMax());
}

void RecordTarget(const std::string& name, const ImVec2& a, const ImVec2& b) {
  if (!g_record_targets) return;
  Targets()[name] = {ImVec2((a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f), ImGui::GetFrameCount()};
  if (name == g_tour_target) {
    // Like a user scrolling to it: a target outside the visible part of its
    // window (small screens) would be clicked "through" something else.
    // (ScrollToRectEx also scrolls the parent windows: cards are child windows.)
    ImGuiWindow* w = ImGui::GetCurrentWindow();
    for (ImGuiWindow* p = w; p; p = (p->Flags & ImGuiWindowFlags_ChildWindow) ? p->ParentWindow : nullptr)
      if (a.y < p->ClipRect.Min.y || b.y > p->ClipRect.Max.y) {
        ImGui::ScrollToRectEx(w, ImRect(a, b), ImGuiScrollFlags_KeepVisibleCenterY);
        break;
      }
  }
}

bool FindTarget(const std::string& name, ImVec2* center) {
  auto it = Targets().find(name);
  if (it == Targets().end()) return false;
  *center = it->second.center;
  return true;
}

bool TargetShown(const std::string& name) {
  auto it = Targets().find(name);
  return it != Targets().end() && it->second.frame >= ImGui::GetFrameCount() - 1;
}

bool FoldHeader(const char* icon, const char* title, bool default_open, bool force_open) {
  const Palette& p = g_pal;
  const float fs = ImGui::GetFontSize();
  ImGuiStorage* st = ImGui::GetStateStorage();
  const ImGuiID id = ImGui::GetID(title);
  bool open = force_open || st->GetBool(id, default_open);
  const ImVec2 pos = ImGui::GetCursorScreenPos();
  const float w = ImGui::GetContentRegionAvail().x, h = fs * 1.9f;
  if (ImGui::InvisibleButton(title, ImVec2(w, h)) && !force_open) {
    open = !open;
    st->SetBool(id, open);
  }
  const bool hov = ImGui::IsItemHovered();
  const float r = 5.0f * g_scale;
  ImDrawList* dl = ImGui::GetWindowDrawList();
  dl->AddRectFilled(pos, ImVec2(pos.x + w, pos.y + h), ImGui::GetColorU32(hov ? Mix(p.header, p.accent, 0.14f) : p.header), r);
  dl->AddRect(pos, ImVec2(pos.x + w, pos.y + h), ImGui::GetColorU32(hov ? WithAlpha(p.accent, 0.45f) : p.card_border), r);
  const float ty = pos.y + (h - fs) * 0.5f;
  dl->AddText(ImGui::GetFont(), fs * 0.72f, ImVec2(pos.x + fs * 0.6f, ty + fs * 0.14f), ImGui::GetColorU32(p.text_dim),
              open ? ICON_FA_CHEVRON_DOWN : ICON_FA_CHEVRON_RIGHT);
  dl->AddText(ImVec2(pos.x + fs * 1.55f, ty), ImGui::GetColorU32(p.accent), icon);
  ImFont* bold = g_fonts.bold ? g_fonts.bold : ImGui::GetFont();
  dl->AddText(bold, fs, ImVec2(pos.x + fs * 3.05f, ty), ImGui::GetColorU32(p.text), title);
  if (open) ImGui::Dummy(ImVec2(0, 2 * g_scale));
  return open;
}

void SectionCaption(const char* text) {
  ImGui::Dummy(ImVec2(0, 4 * g_scale));
  ImGui::PushStyleColor(ImGuiCol_Text, g_pal.text_dim);
  ImGui::SetWindowFontScale(0.86f);
  ImGui::TextUnformatted(text);
  ImGui::SetWindowFontScale(1.0f);
  ImGui::PopStyleColor();
}

}  // namespace ui
