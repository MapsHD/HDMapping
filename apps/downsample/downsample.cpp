#include <GL/glew.h>

#include <GL/freeglut.h>

#include <imgui.h>
#include <imgui_impl_glut.h>
#include <imgui_impl_opengl2.h>
#include <imgui_internal.h>
#include <implot/implot.h>

#include <spdlog/spdlog.h>

#include <Core/pfd_wrapper.hpp>
#include <Core/system_info.hpp>
#include <Core/utils.hpp>

#include <HDMapping/HDMAPPING_ConfigureInfo.hpp>

#include "downsample_console.h"
#include "downsample_core.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#include "resource.h"
#include <windows.h>
#endif

namespace fs = std::filesystem;

std::string winTitle = std::string("Downsample ") + HDMAPPING_CONFIGURE_PROJECT_VERSION;
std::vector<std::string> infoLines = { "Thins a LAS/LAZ point cloud with buckets (voxels)",
                                       "",
                                       "Each bucket keeps n / divisor points (default 1 of 10), computed from groups of consecutive points",
                                       "Buckets with far fewer points than the median bucket are removed as noise",
                                       "Clouds larger than the memory limit are processed in parts through work files on disk",
                                       "Command line: downsample <input.laz> <output.laz> [bucket size in m]" };
static std::vector<ShortcutEntry> make_app_shortcuts()
{
    std::vector<ShortcutEntry> entries(80, { "", "", "" });
    entries[29].description = "Load LAZ";
    entries[38].description = "Save LAZ";
    return entries;
}

static const std::vector<ShortcutEntry> appShortcuts = make_app_shortcuts();

enum class WorkerTask
{
    Analyze,
    Save,
    AnalyzeAndSave
};

static Downsample::Params params;
static Downsample::InputInfo input_info;
static bool cube_bucket = true;

static Downsample::Base base;
static Histogram base_histogram;
static double last_base_seconds = 0.0;

static Downsample::Progress progress;
static std::thread worker;
static std::atomic<bool> running{ false };
static std::mutex result_mutex;
static bool has_new_base = false;
static Downsample::Base new_base;
static Downsample::Result last_result;
static bool has_result = false;
static std::string last_error;

static uint64_t available_ram = 0;
static uint64_t total_ram = 0;
static uint64_t available_disk = 0;
static fs::path disk_checked_folder;
static std::chrono::steady_clock::time_point resources_checked;

static fs::path window_work_folder()
{
    if (!params.work_dir.empty() || params.input.empty())
        return params.work_dir;
    return fs::absolute(params.input).parent_path();
}

static Downsample::Params job_params()
{
    Downsample::Params p = params;
    p.work_dir = window_work_folder();
    return p;
}

static void refresh_resources()
{
    const auto now = std::chrono::steady_clock::now();
    const fs::path folder = window_work_folder();
    if (total_ram != 0 && folder == disk_checked_folder && now - resources_checked < std::chrono::seconds(1))
        return;
    resources_checked = now;
    available_ram = system_info::getAvailableRAMBytes();
    total_ram = system_info::getTotalRAMBytes();
    disk_checked_folder = folder;
    available_disk = Downsample::available_disk_bytes(folder);
}

static void collect_worker_results()
{
    if (running)
        return;
    if (worker.joinable())
        worker.join();
    std::lock_guard<std::mutex> lock(result_mutex);
    if (!has_new_base)
        return;
    has_new_base = false;
    if (new_base.ok)
    {
        base = std::move(new_base);
        last_base_seconds = base.seconds;
        base_histogram = make_histogram(base, std::pow(10.0, 0.1));
    }
    else if (!new_base.cancelled)
        last_error = new_base.error;
    new_base = Downsample::Base();
}

static void start_job(WorkerTask job)
{
    if (worker.joinable())
        worker.join();
    if (job != WorkerTask::Save)
    {
        base = Downsample::Base();
        base_histogram = Histogram();
    }
    progress.stage = Downsample::StageCountSlabs;
    progress.fraction = 0.0;
    progress.cancel = false;
    {
        std::lock_guard<std::mutex> lock(result_mutex);
        has_result = false;
        last_error.clear();
    }
    running = true;
    worker = std::thread(
        [job, p = job_params(), b = base]()
        {
            Downsample::Base analyzed = b;
            if (job != WorkerTask::Save)
            {
                analyzed = Downsample::analyze(p, progress);
                std::lock_guard<std::mutex> lock(result_mutex);
                new_base = analyzed;
                has_new_base = true;
            }
            if (job != WorkerTask::Analyze && analyzed.ok)
            {
                Downsample::Result result = Downsample::save(p, analyzed, progress);
                std::lock_guard<std::mutex> lock(result_mutex);
                last_result = result;
                has_result = true;
            }
            running = false;
        });
}

static void load_input(const fs::path& path)
{
    if (running)
        return;
    base = Downsample::Base();
    base_histogram = Histogram();
    params.input = path;
    params.output.clear();
    input_info = Downsample::read_input_info(path);
    {
        std::lock_guard<std::mutex> lock(result_mutex);
        has_result = false;
        last_error.clear();
    }
    if (!input_info.ok)
    {
        spdlog::error("cannot read {}: {}", path.string(), input_info.error);
        std::lock_guard<std::mutex> lock(result_mutex);
        last_error = input_info.error;
        return;
    }
    start_job(WorkerTask::Analyze);
}

static void load_laz()
{
    if (running)
        return;
    const std::string path = mandeye::fd::OpenFileDialogOneFile("Load LAZ", mandeye::fd::LAS_LAZ_filter);
    if (!path.empty())
        load_input(fs::path(path));
}

static void save_laz()
{
    if (running || !input_info.ok)
        return;
    const std::string default_name = params.input.stem().string() + "_downsampled.laz";
    const std::string path = mandeye::fd::SaveFileDialog("Save LAZ", mandeye::fd::LAS_LAZ_filter, ".laz", default_name);
    if (path.empty())
        return;
    params.output = fs::path(path);
    const std::string error = Downsample::output_error(params);
    if (!error.empty())
    {
        spdlog::error("{}", error);
        std::lock_guard<std::mutex> lock(result_mutex);
        has_result = false;
        last_error = error;
        return;
    }
    start_job(Downsample::base_matches(base, params) ? WorkerTask::Save : WorkerTask::AnalyzeAndSave);
}

static void bucket_controls()
{
    ImGui::SeparatorText("Bucket size [m]");
    ImGui::Checkbox("Cube", &cube_bucket);
    if (cube_bucket)
    {
        ImGui::InputDouble("Edge", &params.bucket_x, 0.01, 0.1, "%.3f");
        params.bucket_x = std::max(params.bucket_x, 0.001);
        params.bucket_y = params.bucket_x;
        params.bucket_z = params.bucket_x;
    }
    else
    {
        ImGui::InputDouble("X", &params.bucket_x, 0.01, 0.1, "%.3f");
        ImGui::InputDouble("Y", &params.bucket_y, 0.01, 0.1, "%.3f");
        ImGui::InputDouble("Z", &params.bucket_z, 0.01, 0.1, "%.3f");
        params.bucket_x = std::max(params.bucket_x, 0.001);
        params.bucket_y = std::max(params.bucket_y, 0.001);
        params.bucket_z = std::max(params.bucket_z, 0.001);
    }
    if (!input_info.ok || running || Downsample::base_matches(base, params))
        return;
    if (ImGui::Button("Recalculate base"))
        start_job(WorkerTask::Analyze);
    if (last_base_seconds > 0.0)
    {
        ImGui::SameLine();
        ImGui::Text("previous calculation took %.0f s", last_base_seconds);
    }
}

static void method_controls()
{
    ImGui::SeparatorText("Point made from each group");
    int method = static_cast<int>(params.method);
    ImGui::RadioButton("Median", &method, static_cast<int>(Downsample::Method::Median));
    ImGui::SameLine();
    ImGui::RadioButton("Mean", &method, static_cast<int>(Downsample::Method::Mean));
    ImGui::SameLine();
    ImGui::RadioButton("Measured point nearest to median", &method, static_cast<int>(Downsample::Method::NearestToMedian));
    params.method = static_cast<Downsample::Method>(method);
    switch (params.method)
    {
    case Downsample::Method::Median:
        ImGui::TextWrapped(
            "Median of each value separately (position, intensity, time, colour): the point is not one of the measured points.");
        break;
    case Downsample::Method::Mean:
        ImGui::TextWrapped(
            "Mean of each value separately (position, intensity, time, colour): the point is not one of the measured points.");
        break;
    default:
        ImGui::TextWrapped(
            "The measured point nearest to the median position, with all its values. A tie goes to the earlier point in the file.");
        break;
    }
    if (params.method != Downsample::Method::NearestToMedian)
        ImGui::TextWrapped("Classification, returns, flags, user data and point source: the most frequent value in the group.");

    ImGui::BeginDisabled(params.method == Downsample::Method::Mean);
    int even = static_cast<int>(params.even_median);
    ImGui::Text("Median of an even number of values:");
    ImGui::RadioButton("Mean of the two middle values", &even, static_cast<int>(Downsample::EvenMedian::MeanOfMiddle));
    ImGui::SameLine();
    ImGui::RadioButton("Lower middle value", &even, static_cast<int>(Downsample::EvenMedian::Lower));
    params.even_median = static_cast<Downsample::EvenMedian>(even);
    ImGui::EndDisabled();
}

static void thinning_controls()
{
    ImGui::SeparatorText("Noise and thinning");
    const uint64_t step_one = 1;
    const uint64_t step_ten = 10;
    ImGui::Checkbox("Noise filter", &params.noise_filter);
    ImGui::BeginDisabled(!params.noise_filter);
    ImGui::InputScalar("Noise divisor N", ImGuiDataType_U64, &params.noise_divisor, &step_ten, &step_ten);
    params.noise_divisor = std::max<uint64_t>(params.noise_divisor, 1);
    ImGui::TextWrapped("A bucket with fewer points than the median bucket / N is removed.");
    ImGui::EndDisabled();
    ImGui::Checkbox("One point per bucket", &params.one_per_bucket);
    ImGui::BeginDisabled(params.one_per_bucket);
    ImGui::InputScalar("Divisor D", ImGuiDataType_U64, &params.divisor, &step_one, &step_ten);
    params.divisor = std::max<uint64_t>(params.divisor, 1);
    int rounding = static_cast<int>(params.rounding);
    ImGui::Text("Rounding of n / D:");
    ImGui::RadioButton("Nearest (half up)", &rounding, static_cast<int>(Downsample::Rounding::Nearest));
    ImGui::SameLine();
    ImGui::RadioButton("Down", &rounding, static_cast<int>(Downsample::Rounding::Down));
    ImGui::SameLine();
    ImGui::RadioButton("Up", &rounding, static_cast<int>(Downsample::Rounding::Up));
    params.rounding = static_cast<Downsample::Rounding>(rounding);
    ImGui::TextWrapped(
        "A bucket with n points keeps n / D points, each made from a group of consecutive points in the file. D = 1 keeps every "
        "point unchanged.");
    ImGui::EndDisabled();
}

static void histogram_tooltip()
{
    if (!ImPlot::IsPlotHovered() || base_histogram.buckets.empty())
        return;
    const double x = ImPlot::GetPlotMousePos().x;
    const auto it = std::upper_bound(base_histogram.edges.begin(), base_histogram.edges.end(), x);
    if (it == base_histogram.edges.begin() || it == base_histogram.edges.end())
        return;
    const size_t i = static_cast<size_t>(it - base_histogram.edges.begin()) - 1;
    const uint64_t low = static_cast<uint64_t>(base_histogram.edges[i]);
    const uint64_t high = static_cast<uint64_t>(base_histogram.edges[i + 1]) - 1;
    ImGui::BeginTooltip();
    if (low == high)
        ImGui::Text("%llu points per bucket", static_cast<unsigned long long>(low));
    else
        ImGui::Text("%llu - %llu points per bucket", static_cast<unsigned long long>(low), static_cast<unsigned long long>(high));
    ImGui::Text(
        "%llu buckets (%.2f %%)",
        static_cast<unsigned long long>(base_histogram.buckets[i]),
        percent(base_histogram.buckets[i], base.buckets));
    ImGui::Text(
        "%llu points (%.2f %%)", static_cast<unsigned long long>(base_histogram.points[i]), percent(base_histogram.points[i], base.points));
    ImGui::EndTooltip();
}

static void base_controls()
{
    ImGui::SeparatorText("Base: points per bucket");
    if (!Downsample::base_matches(base, params))
    {
        if (input_info.ok && !running)
            ImGui::TextWrapped("The base is not calculated for this bucket size. Use Recalculate base, or Save LAZ calculates it first.");
        return;
    }
    ImGui::Text(
        "%llu buckets, points per bucket: min %llu, median %.1f, mean %.2f, max %llu",
        static_cast<unsigned long long>(base.buckets),
        static_cast<unsigned long long>(base.min_count),
        base.median(),
        base.mean(),
        static_cast<unsigned long long>(base.max_count));

    const Downsample::Estimate e = Downsample::estimate(base, params);
    if (ImPlot::BeginPlot("##histogram", ImVec2(-1, 260)))
    {
        ImPlot::SetupAxes("points in bucket", "buckets", ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
        ImPlot::SetupAxisScale(ImAxis_X1, ImPlotScale_Log10);
        ImPlot::PlotStairs(
            "buckets",
            base_histogram.edges.data(),
            base_histogram.plot_buckets.data(),
            static_cast<int>(base_histogram.edges.size()),
            ImPlotStairsFlags_Shaded);
        const ImVec4 red(1.0f, 0.0f, 0.0f, 1.0f);
        if (e.noise_active && e.noise_max_count > 0)
        {
            const double line = static_cast<double>(e.noise_max_count) + 1.0;
            ImPlot::SetNextLineStyle(red, 2.0f);
            ImPlot::PlotInfLines("noise threshold", &line, 1);
        }
        if (e.rounding_active && e.rounding_max_count > 0)
        {
            const double line = static_cast<double>(e.rounding_max_count) + 1.0;
            ImPlot::SetNextLineStyle(red, 2.0f);
            ImPlot::PlotInfLines("rounding threshold", &line, 1);
        }
        histogram_tooltip();
        ImPlot::EndPlot();
    }

    const ImVec4 red_text(1.0f, 0.4f, 0.4f, 1.0f);
    if (e.noise_active && e.noise_max_count == 0)
        ImGui::TextColored(
            red_text,
            "Noise filter removes nothing: no bucket has fewer points than the median bucket (%.1f) / %llu",
            base.median(),
            static_cast<unsigned long long>(params.noise_divisor));
    else if (e.noise_active)
        ImGui::TextColored(
            red_text,
            "Noise (buckets with at most %llu points, below the median bucket (%.1f) / %llu): %llu buckets (%.2f %%), %llu points "
            "(%.2f %%) removed",
            static_cast<unsigned long long>(e.noise_max_count),
            base.median(),
            static_cast<unsigned long long>(params.noise_divisor),
            static_cast<unsigned long long>(e.noise_buckets),
            percent(e.noise_buckets, base.buckets),
            static_cast<unsigned long long>(e.noise_points),
            percent(e.noise_points, base.points));
    if (e.rounding_active)
        ImGui::TextColored(
            red_text,
            "Rounding (buckets with at most %llu points): %llu buckets (%.2f %%), %llu points (%.2f %%) removed",
            static_cast<unsigned long long>(e.rounding_max_count),
            static_cast<unsigned long long>(e.rounding_buckets),
            percent(e.rounding_buckets, base.buckets),
            static_cast<unsigned long long>(e.rounding_points),
            percent(e.rounding_points, base.points));
    ImGui::Text(
        "Result: %llu points (%.2f %% of %llu) from %llu buckets",
        static_cast<unsigned long long>(e.points_out),
        percent(e.points_out, base.points),
        static_cast<unsigned long long>(base.points),
        static_cast<unsigned long long>(e.buckets_out));
    ImGui::Text(
        "Estimated file size %.1f MB (input %.1f MB); a thinner cloud may compress worse",
        megabytes(e.bytes_out),
        megabytes(base.input.file_bytes));
    if (base.parts == 0)
        ImGui::Text("The cloud fits in memory, no work files");
    else
        ImGui::Text("%llu part(s), %.1f GB of work files", static_cast<unsigned long long>(base.parts), gigabytes(base.work_bytes));
}

static void memory_controls()
{
    ImGui::SeparatorText("Memory limit");
    int mode = static_cast<int>(params.memory_limit);
    ImGui::RadioButton("% of available RAM", &mode, static_cast<int>(Downsample::MemoryLimit::PercentOfAvailable));
    ImGui::SameLine();
    ImGui::RadioButton("GB", &mode, static_cast<int>(Downsample::MemoryLimit::Gigabytes));
    params.memory_limit = static_cast<Downsample::MemoryLimit>(mode);

    if (params.memory_limit == Downsample::MemoryLimit::PercentOfAvailable)
    {
        float value = static_cast<float>(params.memory_percent);
        ImGui::SliderFloat("##percent", &value, 10.0f, 95.0f, "%.0f %%");
        params.memory_percent = value;
    }
    else
    {
        float value = static_cast<float>(params.memory_gb);
        ImGui::SliderFloat("##gb", &value, 0.5f, std::max(static_cast<float>(gigabytes(total_ram)), 1.0f), "%.1f GB");
        params.memory_gb = value;
    }
    ImGui::Text(
        "Limit %.1f GB, available %.1f GB of %.1f GB",
        gigabytes(Downsample::memory_budget_bytes(params)),
        gigabytes(available_ram),
        gigabytes(total_ram));
}

static void work_dir_controls()
{
    ImGui::SeparatorText("Work files");
    if (params.input.empty() && params.work_dir.empty())
        ImGui::TextWrapped("Folder of the input file");
    else
        ImGui::TextWrapped("%s", window_work_folder().string().c_str());
    ImGui::Text("Free space %.1f GB", gigabytes(available_disk));
    if (input_info.ok)
        ImGui::Text("Needed if the cloud does not fit in memory: up to %.1f GB", gigabytes(Downsample::work_bytes_needed(input_info)));
    if (ImGui::Button("Choose folder"))
    {
        const std::string folder = mandeye::fd::SelectFolder("Folder for work files");
        if (!folder.empty())
            params.work_dir = fs::path(folder);
    }
    ImGui::SameLine();
    if (ImGui::Button("Folder of the input file"))
        params.work_dir.clear();
    if (base.ok)
        ImGui::TextDisabled("Memory limit and work folder apply to the next base calculation.");
}

static void progress_controls()
{
    if (running)
    {
        ImGui::Separator();
        const int stage = progress.stage.load();
        const double fraction = std::clamp(progress.fraction.load(), 0.0, 1.0);
        ImGui::Text("%s", Downsample::stage_name(stage));
        ImGui::ProgressBar(static_cast<float>(fraction));
        ImGui::BeginDisabled(progress.cancel.load());
        if (ImGui::Button("Cancel"))
            progress.cancel = true;
        ImGui::EndDisabled();
#ifdef _WIN32
        SetTaskbarProgress(fraction);
#endif
        return;
    }

    std::lock_guard<std::mutex> lock(result_mutex);
    if (!last_error.empty())
    {
        ImGui::Separator();
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s", last_error.c_str());
    }
    if (!has_result)
        return;
    ImGui::Separator();
    if (last_result.ok)
        ImGui::TextWrapped(
            "Saved %s: %llu of %llu points, %.1f s",
            params.output.filename().string().c_str(),
            static_cast<unsigned long long>(last_result.points_out),
            static_cast<unsigned long long>(last_result.points_in),
            last_result.seconds);
    else if (last_result.cancelled)
        ImGui::TextWrapped("Cancelled, nothing saved");
    else
        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s", last_result.error.c_str());
}

static void parameters_window()
{
    if (!ImGui::Begin("Downsample"))
    {
        ImGui::End();
        return;
    }
    refresh_resources();
    if (input_info.ok)
    {
        ImGui::TextWrapped("Input: %s", params.input.string().c_str());
        ImGui::Text(
            "%llu points, LAS %d.%d, point format %d, %.1f MB",
            static_cast<unsigned long long>(input_info.points),
            input_info.version_major,
            input_info.version_minor,
            input_info.point_format,
            megabytes(input_info.file_bytes));
        ImGui::Text(
            "Extent %.1f x %.1f x %.1f m",
            input_info.max[0] - input_info.min[0],
            input_info.max[1] - input_info.min[1],
            input_info.max[2] - input_info.min[2]);
    }
    else
        ImGui::TextDisabled("Load a LAS/LAZ file (File > Load LAZ)");

    ImGui::BeginDisabled(running.load());
    bucket_controls();
    method_controls();
    thinning_controls();
    base_controls();
    memory_controls();
    work_dir_controls();
    ImGui::EndDisabled();

    progress_controls();
    ImGui::End();
}

static void main_menu()
{
    if (!ImGui::BeginMainMenuBar())
        return;
    if (ImGui::BeginMenu("File"))
    {
        if (ImGui::MenuItem("Load LAZ", "Ctrl+O", false, !running))
            load_laz();
        if (ImGui::MenuItem("Save LAZ", "Ctrl+S", false, !running && input_info.ok))
            save_laz();
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Help"))
    {
        ImGui::MenuItem("Info", nullptr, &info_gui);
        ImGui::EndMenu();
    }
    ImGui::EndMainMenuBar();
}

void display()
{
    collect_worker_results();

    ImGuiIO& io = ImGui::GetIO();
    glViewport(0, 0, static_cast<GLsizei>(io.DisplaySize.x), static_cast<GLsizei>(io.DisplaySize.y));
    glClearColor(bg_color.x * bg_color.w, bg_color.y * bg_color.w, bg_color.z * bg_color.w, bg_color.w);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    ImGui_ImplOpenGL2_NewFrame();
    ImGui_ImplGLUT_NewFrame();
    ImGui::NewFrame();

    ShowMainDockSpace();

    if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_O, false))
    {
        load_laz();
        io.AddKeyEvent(ImGuiKey_O, false);
        io.AddKeyEvent(ImGuiMod_Ctrl, false);
    }
    if (io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_S, false))
    {
        save_laz();
        io.AddKeyEvent(ImGuiKey_S, false);
        io.AddKeyEvent(ImGuiMod_Ctrl, false);
    }

    main_menu();
    parameters_window();
    info_window(infoLines, appShortcuts);

#ifdef _WIN32
    if (!running)
        ClearTaskbarProgress();
#endif

    ImGui::Render();
    ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

    glutSwapBuffers();
    glutPostRedisplay();
}

void mouse(int glut_button, int state, int x, int y)
{
    ImGuiIO& io = ImGui::GetIO();
    io.MousePos = ImVec2(static_cast<float>(x), static_cast<float>(y));

    int button = -1;
    if (glut_button == GLUT_LEFT_BUTTON)
        button = 0;
    if (glut_button == GLUT_RIGHT_BUTTON)
        button = 1;
    if (glut_button == GLUT_MIDDLE_BUTTON)
        button = 2;
    if (button != -1 && state == GLUT_DOWN)
        io.MouseDown[button] = true;
    if (button != -1 && state == GLUT_UP)
        io.MouseDown[button] = false;
}

int main(int argc, char* argv[])
{
    try
    {
        if (checkClHelp(argc, argv))
        {
            print_usage(winTitle, argv[0]);
            return 0;
        }
        if (argc > 2)
            return run_console(winTitle, argc, argv);

        if (!initGL(&argc, argv, winTitle, display, mouse))
        {
            spdlog::error("cannot open the window");
            return 1;
        }
        ImPlot::CreateContext();
        glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE, GLUT_ACTION_GLUTMAINLOOP_RETURNS);
#ifdef _WIN32
        InitTaskbarProgress();
#endif

        if (argc == 2)
            load_input(fs::path(argv[1]));

        glutMainLoop();

        progress.cancel = true;
        if (worker.joinable())
            worker.join();
        base = Downsample::Base();
        new_base = Downsample::Base();

        ImPlot::DestroyContext();
        ImGui_ImplOpenGL2_Shutdown();
        ImGui_ImplGLUT_Shutdown();
        ImGui::DestroyContext();
    } catch (const std::bad_alloc& e)
    {
        spdlog::error("System is out of memory : {}", e.what());
        return 1;
    } catch (const std::exception& e)
    {
        spdlog::error(e.what());
        return 1;
    } catch (...)
    {
        spdlog::error("Unknown fatal error occurred!");
        return 1;
    }

    return 0;
}
