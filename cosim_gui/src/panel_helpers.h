// Shared widget and JSON helpers used across panels.cpp and panel_*.cpp.
#pragma once

#include <string>

#include "backend_client.h"

namespace panel_ui {

bool EditDouble(json& obj, const char* key, double step, const char* fmt, double lo = -1e18, double hi = 1e18);
bool EditString(json& obj, const char* key);
bool EditPath(json& obj, const char* key, bool folder, const char* title, const char* target, std::string& err);
std::string FindCarsimRepo(const std::string& repo, const std::string& sim);
void PathMark(bool ok, const std::string& resolved, const char* need = nullptr);
void PathStatus(const std::string& resolved, const char* need = nullptr);
bool ChoiceCard(const char* id, const char* icon, const char* title, const char* desc, bool selected, float w);
void KeyCap(const char* k, bool down);
bool InList(const json& arr, const std::string& k);
void SetInList(json& arr, const std::string& k, bool on);

}  // namespace panel_ui
