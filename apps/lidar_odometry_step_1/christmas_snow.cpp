#include "christmas_snow.h"

#include <imgui.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <random>

namespace
{
    //! The greeting for today, or nullptr outside the season (24 December to 1 January, local time).
    const char* season_greeting()
    {
        const std::time_t now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
        std::tm local{};
#ifdef _WIN32
        localtime_s(&local, &now);
#else
        localtime_r(&now, &local);
#endif
        if (local.tm_mon == 0 && local.tm_mday == 1)
            return "Happy New Year from HDMapping!  (N: stop the snow)";
        const char* christmas = "Merry Christmas from HDMapping!  (N: stop the snow)";
        if (local.tm_mon == 11 && local.tm_mday >= 24)
            return christmas;
        if (const char* env = std::getenv("HDMAPPING_LET_IT_SNOW"); env && env[0] == '1')
            return christmas;
        return nullptr;
    }
} // namespace

void ChristmasSnow::draw()
{
    const ImGuiIO& io = ImGui::GetIO();
    const ImVec2 size = io.DisplaySize;
    if (!initialized)
    {
        initialized = true;
        greeting = season_greeting();
        std::mt19937 rng(std::random_device{}());
        std::uniform_real_distribution<float> unit(0.0f, 1.0f);
        for (auto& f : flakes)
            f = { unit(rng), unit(rng), 1.0f + 2.5f * unit(rng), 20.0f + 50.0f * unit(rng), 6.283f * unit(rng) };
    }
    if (!greeting)
        return;
    if (ImGui::IsKeyPressed(ImGuiKey_N, false) && !io.WantTextInput)
    {
        snowing = !snowing;
        if (!snowing)
            return;
    }
    if (!snowing || size.x <= 0.0f || size.y <= 0.0f)
        return;

    // Positions are fractions of the window, so the snow fills it after a resize or a switch to fullscreen;
    // the number of flakes follows the window area, so a large screen is not sparse.
    const int count = std::clamp(static_cast<int>(size.x * size.y / 4000.0f), 50, kMaxFlakes);
    const float t = static_cast<float>(ImGui::GetTime());
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    for (int i = 0; i < count; ++i)
    {
        Flake& f = flakes[i];
        f.y += f.speed * io.DeltaTime / size.y;
        if (f.y * size.y > size.y + f.radius)
        {
            f.y = -f.radius / size.y;
            f.x = std::fmod(f.x + 0.618f, 1.0f);
        }
        const float x = f.x * size.x + 15.0f * std::sin(0.8f * t + f.phase);
        dl->AddCircleFilled(ImVec2(x, f.y * size.y), f.radius, IM_COL32(255, 255, 255, 200));
    }

    const ImVec2 text_size = ImGui::CalcTextSize(greeting);
    const ImVec2 pos(size.x - text_size.x - 12.0f, size.y - text_size.y - 10.0f);
    dl->AddText(ImVec2(pos.x + 1.0f, pos.y + 1.0f), IM_COL32(0, 0, 0, 160), greeting);
    dl->AddText(pos, IM_COL32(220, 30, 40, 255), greeting);
}
