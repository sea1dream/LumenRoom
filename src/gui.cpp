#include "lumen/core.hpp"
#include "lumen/scene.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <GLFW/glfw3.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl2.h>
#include <imgui.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace lumen {
namespace {
constexpr int imageWidth = 560;
constexpr int imageHeight = 420;
constexpr uint64_t pixelsPerSample = imageWidth * imageHeight;
constexpr int previewWidth = 40;
constexpr int previewHeight = 30;
constexpr const char* presetNames[] = {"康奈尔房间", "玻璃展厅", "BVH 压力场景"};
// 配色参考 Anthropic 官网，以暖白色为底、深灰色显示正文、陶土色标出重点。
constexpr ImVec4 accent{0.76f, 0.39f, 0.29f, 1.0f};
constexpr ImVec4 amber{0.57f, 0.36f, 0.22f, 1.0f};
constexpr ImVec4 paper{0.969f, 0.961f, 0.941f, 1.0f};
constexpr ImVec4 ink{0.17f, 0.17f, 0.15f, 1.0f};

// 只有整幅图像的本次采样完成后才发布结果。主线程不访问正在渲染的 Tracer。
struct RenderJob {
    std::mutex mutex;
    std::thread thread;
    std::atomic<bool> cancel{false};
    std::atomic<bool> running{false};
    std::atomic<uint64_t> completedPixels{0};
    std::vector<Vec3> sum;
    std::vector<Vec3> preview;
    RenderStats stats;
    std::chrono::steady_clock::time_point batchStarted{};
    uint32_t samples = 0;
    uint64_t revision = 0;
    size_t triangles = 0;
    size_t nodes = 0;
    std::string error;

    ~RenderJob() {
        cancel = true;
        if (thread.joinable()) {
            thread.join();
        }
    }

    void start(RoomConfig room, RenderSettings settings, int limit, int batch, bool fresh) {
        if (limit < 1 || batch < 1) {
            throw std::invalid_argument("目标样本数和预览更新间隔必须为正整数");
        }
        if (running) {
            return;
        }
        if (thread.joinable()) {
            thread.join();
        }
        {
            std::lock_guard lock(mutex);
            error.clear();
            if (fresh) {
                sum.assign(static_cast<size_t>(imageWidth) * imageHeight, Vec3{});
                preview.clear();
                stats = {};
                samples = 0;
                triangles = nodes = 0;
                ++revision;
            }
            completedPixels.store(samples * pixelsPerSample, std::memory_order_relaxed);
        }
        cancel = false;
        running = true;
        try {
            thread = std::thread([this, room, settings, limit, batch]() mutable {
                try {
                    Tracer tracer(buildRoom(room));
                    const bool slowTraversal =
                        !settings.useBvh && tracer.scene().triangles.size() >= 1000;
                    const unsigned available = std::thread::hardware_concurrency();
                    if (slowTraversal && settings.threads == 0 && available > 1) {
                        settings.threads = static_cast<int>(std::min(available - 1, 256U));
                    }
                    std::vector<Vec3> accumulation;
                    RenderStats total;
                    uint32_t completed;
                    bool needsPreview;
                    {
                        std::lock_guard lock(mutex);
                        accumulation = sum;
                        total = stats;
                        completed = samples;
                        triangles = tracer.scene().triangles.size();
                        nodes = tracer.nodeCount();
                        needsPreview = slowTraversal && completed == 0 && preview.empty();
                    }
                    // 低分辨率构图也使用当前求交方式。它只供界面显示，和正式样本分开。
                    if (needsPreview && !cancel) {
                        RenderSettings draft = settings;
                        draft.width = previewWidth;
                        draft.height = previewHeight;
                        std::vector<Vec3> pixels;
                        RenderStats draftStats;
                        if (tracer.renderSample(0, draft, pixels, draftStats, &cancel)) {
                            std::lock_guard lock(mutex);
                            preview = std::move(pixels);
                            ++revision;
                        }
                    }
                    std::vector<Vec3> sample;
                    while (!cancel && completed < static_cast<uint32_t>(limit)) {
                        {
                            std::lock_guard lock(mutex);
                            batchStarted = std::chrono::steady_clock::now();
                        }
                        const int batchSize = slowTraversal && completed == 0
                                                  ? 1
                                                  : batch - static_cast<int>(completed % batch);
                        bool changed = false;
                        for (int i = 0;
                             i < batchSize && !cancel && completed < static_cast<uint32_t>(limit);
                             ++i) {
                            RenderStats sampleStats;
                            if (!tracer.renderSample(completed, settings, sample, sampleStats,
                                                     &cancel, &completedPixels)) {
                                break;
                            }
                            if (sample.size() != accumulation.size()) {
                                throw std::runtime_error("采样图像尺寸与累积图像不一致");
                            }
                            for (size_t p = 0; p < sample.size(); ++p) {
                                accumulation[p] += sample[p];
                            }
                            total += sampleStats;
                            ++completed;
                            changed = true;
                        }
                        std::lock_guard lock(mutex);
                        batchStarted = {};
                        if (changed) {
                            sum = accumulation;
                            stats = total;
                            samples = completed;
                            ++revision;
                        }
                    }
                } catch (const std::exception& e) {
                    std::lock_guard lock(mutex);
                    error = e.what();
                } catch (...) {
                    std::lock_guard lock(mutex);
                    error = "渲染器发生未知异常";
                }
                {
                    std::lock_guard lock(mutex);
                    batchStarted = {};
                    completedPixels.store(samples * pixelsPerSample, std::memory_order_relaxed);
                }
                running = false;
            });
        } catch (...) {
            running = false;
            throw;
        }
    }
};

void editorStyle() {
    ImGui::StyleColorsLight();
    auto& style = ImGui::GetStyle();
    style.WindowPadding = {24, 20};
    style.ChildRounding = 8;
    style.ScrollbarSize = 10;
    style.TabRounding = 4;
    style.TabBorderSize = 0;
    style.FrameBorderSize = 0;
    style.FramePadding = {10, 8};
    style.ItemSpacing = {10, 10};
    style.WindowRounding = 0;
    style.FrameRounding = 3;
    style.GrabRounding = 3;
    style.ScrollbarRounding = 3;
    style.WindowBorderSize = 0;
    style.ChildBorderSize = 1;
    style.Colors[ImGuiCol_WindowBg] = paper;
    style.Colors[ImGuiCol_PopupBg] = paper;
    style.Colors[ImGuiCol_Tab] = {0.91f, 0.90f, 0.87f, 1};
    style.Colors[ImGuiCol_TabHovered] = {0.86f, 0.80f, 0.75f, 1};
    style.Colors[ImGuiCol_TabSelected] = {0.98f, 0.97f, 0.95f, 1};
    style.Colors[ImGuiCol_TabSelectedOverline] = accent;
    style.Colors[ImGuiCol_NavCursor] = accent;
    style.Colors[ImGuiCol_ChildBg] = {0.982f, 0.975f, 0.964f, 1};
    style.Colors[ImGuiCol_FrameBg] = {0.914f, 0.892f, 0.866f, 1};
    style.Colors[ImGuiCol_FrameBgHovered] = {0.875f, 0.824f, 0.783f, 1};
    style.Colors[ImGuiCol_FrameBgActive] = {0.820f, 0.710f, 0.650f, 1};
    style.Colors[ImGuiCol_Button] = {0.886f, 0.839f, 0.795f, 1};
    style.Colors[ImGuiCol_ButtonHovered] = {0.820f, 0.710f, 0.650f, 1};
    style.Colors[ImGuiCol_ButtonActive] = {0.780f, 0.300f, 0.200f, 1};
    style.Colors[ImGuiCol_Header] = {0.902f, 0.858f, 0.814f, 1};
    style.Colors[ImGuiCol_HeaderHovered] = {0.820f, 0.710f, 0.650f, 1};
    style.Colors[ImGuiCol_CheckMark] = accent;
    style.Colors[ImGuiCol_SliderGrab] = accent;
    style.Colors[ImGuiCol_SliderGrabActive] = amber;
    style.Colors[ImGuiCol_Text] = ink;
    style.Colors[ImGuiCol_TextDisabled] = {0.40f, 0.36f, 0.33f, 1};
    style.Colors[ImGuiCol_Border] = {0.80f, 0.76f, 0.71f, 1};
    style.Colors[ImGuiCol_Separator] = {0.78f, 0.72f, 0.66f, 1};
    style.Colors[ImGuiCol_SeparatorHovered] = {0.78f, 0.30f, 0.20f, 1};
    style.Colors[ImGuiCol_SeparatorActive] = {0.68f, 0.32f, 0.16f, 1};
    style.Colors[ImGuiCol_ScrollbarBg] = {0.92f, 0.90f, 0.87f, 1};
    style.Colors[ImGuiCol_ScrollbarGrab] = {0.72f, 0.67f, 0.61f, 1};
    style.Colors[ImGuiCol_ScrollbarGrabHovered] = {0.60f, 0.52f, 0.46f, 1};
    style.Colors[ImGuiCol_ScrollbarGrabActive] = {0.78f, 0.30f, 0.20f, 1};
    style.Colors[ImGuiCol_PlotHistogram] = {0.78f, 0.30f, 0.20f, 1};
    style.Colors[ImGuiCol_PlotHistogramHovered] = {0.68f, 0.32f, 0.16f, 1};
}

void heading(const char* title) {
    ImGui::Spacing();
    ImGui::TextColored(accent, "%s", title);
    ImGui::Separator();
}

bool positionSliders(const char* label, float& x, float& y, float& z, float horizontalLimit,
                     HeightRange heights) {
    ImGui::TextDisabled("%s", label);
    ImGui::PushID(label);
    const float gap = ImGui::GetStyle().ItemInnerSpacing.x;
    ImGui::PushItemWidth((ImGui::GetContentRegionAvail().x - 2 * gap) / 3);
    constexpr auto flags = ImGuiSliderFlags_AlwaysClamp;
    bool changed = ImGui::SliderFloat("##X", &x, -horizontalLimit, horizontalLimit, "X  %.2f", flags);
    ImGui::SameLine(0, gap);
    changed |= ImGui::SliderFloat("##Y", &y, heights.minY, heights.maxY, "Y  %.2f", flags);
    ImGui::SameLine(0, gap);
    changed |= ImGui::SliderFloat("##Z", &z, -horizontalLimit, horizontalLimit, "Z  %.2f", flags);
    ImGui::PopItemWidth();
    ImGui::PopID();
    return changed;
}

}  // 匿名命名空间

int runGui() {
    if (!glfwInit()) {
        throw std::runtime_error("窗口系统初始化失败，请检查显示驱动");
    }
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 2);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    GLFWwindow* window = glfwCreateWindow(1360, 900, "Lumen Room | CPU 路径追踪", nullptr, nullptr);
    if (!window) {
        glfwTerminate();
        throw std::runtime_error("无法创建 OpenGL 显示窗口");
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glfwSetWindowSizeLimits(window, 1000, 680, GLFW_DONT_CARE, GLFW_DONT_CARE);
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    auto& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    io.IniFilename = nullptr;
    // 从系统已安装的字体中加载中文字体，工程包不附带字体文件。
    ImFont* chineseFont = nullptr;
    const char* fontPaths[] = {"C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simhei.ttf",
                               "C:/Windows/Fonts/simsun.ttc"};
    for (const char* path : fontPaths) {
        if (std::filesystem::exists(path)) {
            chineseFont = io.Fonts->AddFontFromFileTTF(path, 17.0f, nullptr,
                                                       io.Fonts->GetGlyphRangesChineseFull());
            if (chineseFont) {
                break;
            }
        }
    }
    if (!chineseFont) {
        ImGui::DestroyContext();
        glfwDestroyWindow(window);
        glfwTerminate();
        throw std::runtime_error(
            "无法加载中文字体。请检查 Windows 字体目录中的微软雅黑（msyh.ttc）、"
            "黑体（simhei.ttf）或宋体（simsun.ttc），修复字体后重新启动。");
    }
    // 标题优先使用系统中的衬线字体，与面板正文区分。
    ImFont* titleFont = chineseFont;
    if (std::filesystem::exists("C:/Windows/Fonts/georgia.ttf")) {
        if (auto* font = io.Fonts->AddFontFromFileTTF("C:/Windows/Fonts/georgia.ttf", 34.0f)) {
            titleFont = font;
        }
    }
    editorStyle();
    const bool glfwBackend = ImGui_ImplGlfw_InitForOpenGL(window, true);
    const bool glBackend = glfwBackend && ImGui_ImplOpenGL2_Init();
    if (!glBackend) {
        if (glfwBackend) {
            ImGui_ImplGlfw_Shutdown();
        }
        ImGui::DestroyContext();
        glfwDestroyWindow(window);
        glfwTerminate();
        throw std::runtime_error("无法初始化界面显示后端");
    }
    GLuint texture = 0;
    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    std::vector<uint8_t> black(static_cast<size_t>(imageWidth) * imageHeight * 3, 0);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, imageWidth, imageHeight, 0, GL_RGB, GL_UNSIGNED_BYTE,
                 black.data());

    std::exception_ptr fatal;
    try {
        RenderJob job;
        RoomConfig room = presetConfig(0);
        Camera coordinateDraft = room.camera;
        bool coordinatesPending = false;
        float preferredOrbitDistance = length(room.camera.position - room.camera.target);
        RenderSettings settings;
        settings.width = imageWidth;
        settings.height = imageHeight;
        int maxSamples = 64;
        int samplesPerUpdate = 1;
        float exposure = 0;
        float previousExposure = 999;
        bool wantRendering = true;
        bool restartPending = true;
        bool fresh = true;
        bool help = false;
        bool orbiting = false;
        ImVec2 previousOrbitMouse{};
        uint64_t shownRevision = ~uint64_t{0};
        std::vector<Vec3> snapshot;
        uint32_t displaySamples = 0;
        int displayPreset = -1;
        int textureWidth = imageWidth;
        uint32_t spp = 0;
        RenderStats stats;
        size_t triangles = 0, nodes = 0;
        std::string renderError;
        std::string notice = "已就绪。CPU 负责路径追踪，OpenGL 仅用于显示图像。";
        const auto output = projectRoot() / "output";
        const auto configFile = output / "room-config.txt";
        int inspectorTab = 0;

        while (!glfwWindowShouldClose(window)) {
            glfwPollEvents();
            ImGui_ImplOpenGL2_NewFrame();
            ImGui_ImplGlfw_NewFrame();
            ImGui::NewFrame();
            bool changed = false;
            bool cameraEdited = false;
            bool coordinatesActive = false;
            bool imageChanged = false;
            bool currentPreview = false;
            uint64_t livePixels = 0;
            double elapsed = 0;
            const bool pendingNewImage = restartPending && fresh;
            {
                std::lock_guard lock(job.mutex);
                // 等旧任务结束时，旧图仍可显示，旧样本不计入新场景，也不能作为新图导出。
                spp = pendingNewImage ? 0 : job.samples;
                stats = pendingNewImage ? RenderStats{} : job.stats;
                triangles = pendingNewImage ? 0 : job.triangles;
                nodes = pendingNewImage ? 0 : job.nodes;
                renderError = pendingNewImage ? "" : job.error;
                if (!pendingNewImage) {
                    currentPreview = spp == 0 && !job.preview.empty();
                    livePixels = job.completedPixels.load(std::memory_order_relaxed);
                    elapsed = stats.seconds;
                    if (job.batchStarted != std::chrono::steady_clock::time_point{}) {
                        elapsed += std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                                                 job.batchStarted).count();
                    }
                }
                if ((spp > 0 || currentPreview) && shownRevision != job.revision) {
                    snapshot = currentPreview ? job.preview : job.sum;
                    displaySamples = currentPreview ? 1 : spp;
                    displayPreset = room.preset;
                    shownRevision = job.revision;
                    imageChanged = true;
                }
            }
            if (displaySamples > 0 && (imageChanged || previousExposure != exposure)) {
                const bool small = snapshot.size() == previewWidth * previewHeight;
                const int width = small ? previewWidth : imageWidth;
                const int height = small ? previewHeight : imageHeight;
                const auto rgb = displayRgb(snapshot, displaySamples, exposure);
                glBindTexture(GL_TEXTURE_2D, texture);
                if (textureWidth != width) {
                    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB,
                                 GL_UNSIGNED_BYTE, rgb.data());
                    textureWidth = width;
                } else {
                    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, width, height, GL_RGB,
                                    GL_UNSIGNED_BYTE, rgb.data());
                }
                previousExposure = exposure;
            }

            const ImGuiViewport* viewport = ImGui::GetMainViewport();
            ImGui::SetNextWindowPos(viewport->WorkPos);
            ImGui::SetNextWindowSize(viewport->WorkSize);
            ImGui::Begin("路径追踪编辑器", nullptr,
                         ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                             ImGuiWindowFlags_NoSavedSettings);
            ImGui::TextDisabled("计算机图形学  /  交互式路径追踪实验室");
            ImGui::PushFont(titleFont);
            ImGui::TextUnformatted("Lumen Room");
            ImGui::PopFont();
            ImGui::SameLine(ImGui::GetWindowWidth() - 145);
            if (ImGui::Button("使用帮助")) {
                help = true;
            }
            ImGui::Separator();
            const float bodyHeight = ImGui::GetContentRegionAvail().y - 49;
            const float inspectorWidth = std::clamp(viewport->WorkSize.x * 0.29f, 330.0f, 400.0f);
            const float leftWidth = ImGui::GetContentRegionAvail().x - inspectorWidth -
                                    ImGui::GetStyle().ItemSpacing.x;
            ImGui::BeginChild("渲染预览区", ImVec2(leftWidth, bodyHeight),
                              ImGuiChildFlags_Borders);
            ImGui::Text("渲染预览 · %s", presetNames[room.preset]);
            ImGui::SameLine();
            const char* status = "已暂停";
            if (!renderError.empty()) {
                status = "渲染失败";
            } else if (wantRendering && restartPending) {
                status = "更新中";
            } else if (job.running && wantRendering) {
                status = spp == 0 && !currentPreview ? "等待首批样本" : "渲染中";
            } else if (spp >= static_cast<uint32_t>(maxSamples)) {
                status = "已完成";
            }
            ImGui::TextColored(job.running ? accent : amber, "  %s", status);
            ImGui::SameLine();
            if (currentPreview) {
                ImGui::TextDisabled("  %d × %d 构图预览", previewWidth, previewHeight);
            } else if (spp == 0 && displayPreset >= 0) {
                ImGui::TextDisabled("  暂显上一帧 · %s", presetNames[displayPreset]);
            } else {
                ImGui::TextDisabled("  %d × %d  |  线性 RGB 累积", imageWidth, imageHeight);
            }
            ImGui::Separator();
            const ImVec2 available = ImGui::GetContentRegionAvail();
            const float scale = std::max(
                0.1f, std::min(available.x / imageWidth, (available.y - 220) / imageHeight));
            const ImVec2 imageSize(imageWidth * scale, imageHeight * scale);
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() +
                                 std::max(0.0f, (available.x - imageSize.x) * 0.5f));
            ImGui::Image((ImTextureID)(intptr_t)texture, imageSize);
            const bool hovered = ImGui::IsItemHovered();
            if (hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
                orbiting = true;
                previousOrbitMouse = io.MouseClickedPos[ImGuiMouseButton_Left];
            }
            ImVec2 drag{};
            if (orbiting && ImGui::IsMousePosValid()) {
                drag = ImVec2(io.MousePos.x - previousOrbitMouse.x,
                              io.MousePos.y - previousOrbitMouse.y);
                previousOrbitMouse = io.MousePos;
            }
            orbiting = orbiting && ImGui::IsMouseDown(ImGuiMouseButton_Left);
            const float wheel = hovered ? io.MouseWheel : 0.0f;
            if (drag.x != 0 || drag.y != 0 || wheel != 0) {
                navigateRoomCamera(room.camera, preferredOrbitDistance, -drag.x * 0.008f,
                                   drag.y * 0.008f, wheel);
                changed = true;
            }
            ImGui::TextWrapped("左键拖动：旋转视角  /  滚轮：推拉相机  /  松开控件后自动更新");
            ImGui::Separator();
            ImGui::PushStyleColor(ImGuiCol_Button, ink);
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.30f, 0.29f, 0.26f, 1));
            ImGui::PushStyleColor(ImGuiCol_ButtonActive, accent);
            ImGui::PushStyleColor(ImGuiCol_Text, paper);
            if (ImGui::Button(wantRendering && job.running ? "暂停渲染" : "开始渲染",
                              ImVec2(110, 36))) {
                if (wantRendering && job.running) {
                    wantRendering = false;
                    job.cancel = true;
                } else {
                    wantRendering = true;
                    restartPending = true;
                    if (spp >= static_cast<uint32_t>(maxSamples)) {
                        fresh = true;
                    }
                }
            }
            ImGui::PopStyleColor(4);
            ImGui::SameLine();
            if (ImGui::Button("重新采样", ImVec2(110, 36))) {
                job.cancel = true;
                fresh = true;
                wantRendering = true;
                restartPending = true;
            }
            ImGui::SameLine();
            ImGui::SetNextItemWidth(130);
            ImGui::SliderFloat("曝光 EV", &exposure, -4, 4, "%+.1f", ImGuiSliderFlags_AlwaysClamp);
            const auto targetPixels = pixelsPerSample * maxSamples;
            ImGui::ProgressBar(static_cast<float>(livePixels) / static_cast<float>(targetPixels),
                               ImVec2(-1, 6), "");
            ImGui::TextColored(accent, "%u / %d SPP（每像素样本）", spp, maxSamples);
            if (wantRendering && job.running && !restartPending && livePixels < targetPixels) {
                const float fraction = static_cast<float>(livePixels % pixelsPerSample) / pixelsPerSample;
                const auto sample = static_cast<unsigned>(livePixels / pixelsPerSample + 1);
                ImGui::SameLine();
                ImGui::Text("第 %u 个样本  %.1f%%", sample, 100.0f * fraction);
                ImGui::SameLine();
                ImGui::ProgressBar(fraction, ImVec2(75, ImGui::GetTextLineHeight()), "");
            }
            ImGui::Text("累计用时：%.2f 秒  |  已发布射线：%.1f 百万", elapsed,
                        static_cast<double>(stats.rays) / 1e6);
            ImGui::TextDisabled("三角形：%zu  |  BVH 节点：%zu", triangles, nodes);
            ImGui::TextDisabled("三角形测试：%.2f 百万  |  包围盒测试：%.2f 百万",
                                static_cast<double>(stats.triangleTests) / 1e6,
                                static_cast<double>(stats.boxTests) / 1e6);
            if (!renderError.empty()) {
                ImGui::PushStyleColor(ImGuiCol_Text, amber);
                ImGui::TextWrapped("渲染失败：%s", renderError.c_str());
                ImGui::PopStyleColor();
            }
            ImGui::EndChild();
            ImGui::SameLine();
            ImGui::BeginChild("参数面板", ImVec2(0, bodyHeight), ImGuiChildFlags_Borders);
            // 为右侧中文标签留出宽度，防止控件占满整行后文字被裁掉。
            ImGui::PushItemWidth(-116);
            ImGui::TextUnformatted("实验设置");
            ImGui::TextDisabled("修改参数后自动重新采样");
            ImGui::Spacing();
            const char* sections[] = {"场景", "相机", "采样", "导出"};
            const float sectionWidth = (ImGui::GetContentRegionAvail().x -
                                         3 * ImGui::GetStyle().ItemSpacing.x) / 4;
            for (int i = 0; i < 4; ++i) {
                if (i) ImGui::SameLine();
                const bool selected = inspectorTab == i;
                ImGui::PushStyleColor(ImGuiCol_Button, selected ? ink :
                                      ImGui::GetStyleColorVec4(ImGuiCol_FrameBg));
                ImGui::PushStyleColor(ImGuiCol_Text, selected ? paper : ink);
                if (ImGui::Button(sections[i], ImVec2(sectionWidth, 36))) inspectorTab = i;
                ImGui::PopStyleColor(2);
            }
            ImGui::Spacing();
            if (inspectorTab == 0) {
            heading("场景与材质");
            int preset = room.preset;
            if (ImGui::Combo("##Preset", &preset, presetNames, IM_ARRAYSIZE(presetNames))) {
                room = presetConfig(preset);
                cameraEdited = true;
                notice = std::string("已切换到") + presetNames[preset] + "。";
            }
            ImGui::TextDisabled("主体材质");
            int material = static_cast<int>(room.objectMaterial);
            if (ImGui::Combo("##Material", &material, "漫反射\0镜面\0玻璃\0")) {
                room.objectMaterial = static_cast<MaterialKind>(material);
                changed = true;
            }
            changed |=
                ImGui::ColorEdit3("主体颜色", &room.objectColor.x, ImGuiColorEditFlags_NoInputs);
            changed |=
                ImGui::ColorEdit3("墙面颜色", &room.wallColor.x, ImGuiColorEditFlags_NoInputs);
            changed |= positionSliders("主体位置", room.objectX, room.objectY, room.objectZ, 1.5f,
                                       objectHeightRange(room.preset));

            heading("面积光源");
            changed |= ImGui::SliderFloat("##Power", &room.lightPower, 0, 40, "光源强度  %.1f",
                                          ImGuiSliderFlags_AlwaysClamp);
            changed |= ImGui::SliderFloat("##Size", &room.lightSize, 0.2f, 2.4f, "光源尺寸  %.2f",
                                          ImGuiSliderFlags_AlwaysClamp);
            changed |= positionSliders("光源位置", room.lightX, room.lightY, room.lightZ, 1.0f,
                                       lightHeightRange);

            }
            if (inspectorTab == 1) {
            heading("构图与视角");
            ImGui::TextWrapped("拖动预览图环绕目标，滚轮推拉。靠近房间边界时，相机会自动缩短观察距离。");
            ImGui::Spacing();
            if (!coordinatesPending) {
                coordinateDraft = room.camera;
            }
            ImGui::TextDisabled("相机位置（X、Y、Z）");
            const bool positionEdited =
                ImGui::DragFloat3("##Position", &coordinateDraft.position.x, 0.025f, -20, 20, "%.2f",
                                  ImGuiSliderFlags_AlwaysClamp);
            coordinatesActive = ImGui::IsItemActive();
            ImGui::TextDisabled("观察目标（X、Y、Z）");
            const bool targetEdited =
                ImGui::DragFloat3("##Target", &coordinateDraft.target.x, 0.025f, -20, 20, "%.2f",
                                  ImGuiSliderFlags_AlwaysClamp);
            coordinatesActive |= ImGui::IsItemActive();
            coordinatesPending |= positionEdited || targetEdited;
            changed |= ImGui::SliderFloat("##FOV", &room.camera.fov, 15, 100, "视场角  %.0f°",
                                          ImGuiSliderFlags_AlwaysClamp);
            if (ImGui::Button("重置相机", ImVec2(-1, 0))) {
                room.camera = presetConfig(room.preset).camera;
                cameraEdited = true;
            }
            }
            if (inspectorTab == 2) {
            heading("渲染质量");
            ImGui::TextDisabled("CPU 蒙特卡洛路径追踪");
            ImGui::TextDisabled("SPP：每像素样本数");
            if (ImGui::SliderInt("##MaxSamples", &maxSamples, 1, 1024, "目标样本  %d SPP",
                                 ImGuiSliderFlags_AlwaysClamp)) {
                changed = true;
            }
            if (ImGui::SliderInt("##Batch", &samplesPerUpdate, 1, 16, "每 %d SPP 更新预览",
                                 ImGuiSliderFlags_AlwaysClamp)) {
                changed = true;
            }
            changed |= ImGui::SliderInt("##Depth", &settings.maxDepth, 1, 32, "最大路径深度  %d",
                                        ImGuiSliderFlags_AlwaysClamp);
            changed |= ImGui::Checkbox("包围盒加速（BVH）", &settings.useBvh);
            changed |= ImGui::Checkbox("直接光源采样（NEE）", &settings.useNee);
            changed |= ImGui::Checkbox("俄罗斯轮盘赌", &settings.useRr);
            ImGui::TextWrapped("随机种子：42  /  自动分配 CPU 线程");

            ImGui::Spacing();
            if (!settings.useBvh && room.preset != 0) {
                ImGui::TextWrapped("逐三角形求交较慢。构图预览后可查看当前样本进度，也可随时暂停或切换场景。");
            } else {
                ImGui::TextWrapped("建议：交互预览使用 16–64 SPP，最终出图使用 256 SPP 或更多。");
            }
            }
            if (inspectorTab == 3) {
            heading("图像与场景");
            ImGui::TextWrapped("导出文件保存在项目的 output 文件夹中。");
            ImGui::Spacing();
            ImGui::BeginDisabled(spp == 0 || changed);
            if (ImGui::Button("保存图片（PPM）", ImVec2(-1, 0))) {
                try {
                    publishOutputs({output / "lumen-room.ppm"}, [&](const auto& staging) {
                        savePpm(staging / "lumen-room.ppm", displayRgb(snapshot, spp, exposure),
                                imageWidth, imageHeight);
                    });
                    notice = "已保存至 output/lumen-room.ppm（包含当前曝光效果）";
                } catch (const std::exception& e) {
                    notice = std::string("图像导出失败：") + e.what();
                }
            }
            if (ImGui::Button("保存线性图像（PFM）", ImVec2(-1, 0))) {
                try {
                    auto linear = snapshot;
                    for (auto& pixel : linear) {
                        pixel = pixel / static_cast<float>(spp);
                    }
                    publishOutputs({output / "lumen-room.pfm"}, [&](const auto& staging) {
                        savePfm(staging / "lumen-room.pfm", linear, imageWidth, imageHeight);
                    });
                    notice = "已保存至 output/lumen-room.pfm（线性 HDR，不应用曝光）";
                } catch (const std::exception& e) {
                    notice = std::string("图像导出失败：") + e.what();
                }
            }
            ImGui::EndDisabled();
            if (ImGui::Button("保存场景配置", ImVec2(-1, 0))) {
                try {
                    publishOutputs({configFile}, [&](const auto& staging) {
                        saveConfig(staging / configFile.filename(), room);
                    });
                    notice = "场景配置已保存至 output/room-config.txt";
                } catch (const std::exception& e) {
                    notice = std::string("场景配置操作失败：") + e.what();
                }
            }
            if (ImGui::Button("载入场景配置", ImVec2(-1, 0))) {
                try {
                    room = loadConfig(configFile);
                    cameraEdited = true;
                    notice = "已载入 output/room-config.txt，正在更新场景";
                } catch (const std::exception& e) {
                    notice = std::string("场景配置操作失败：") + e.what();
                }
            }
            ImGui::Spacing();
            ImGui::TextDisabled("PPM · 当前曝光后的图像");
            ImGui::TextDisabled("PFM · 线性 HDR 辐亮度");
            }
            ImGui::PopItemWidth();
            ImGui::EndChild();
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            ImGui::TextWrapped("%s", notice.c_str());
            ImGui::PopStyleColor();
            ImGui::End();

            if (help) {
                ImGui::OpenPopup("使用帮助##Guide");
            }
            if (ImGui::BeginPopupModal("使用帮助##Guide", &help,
                                       ImGuiWindowFlags_AlwaysAutoResize)) {
                ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 590);
                ImGui::TextColored(accent, "交互式房间与路径追踪");
                ImGui::Separator();
                ImGui::TextWrapped(
                    "在预览图上按住鼠标左键拖动可环绕观察目标旋转相机，滚轮用于推拉相机。"
                    "目标在室内时，相机会在墙面前收近，绕回开口时恢复观察距离。"
                    "松开鼠标后会重新采样。修改曝光只调整显示效果。");
                ImGui::TextWrapped(
                    "SPP 表示每像素样本数。样本越多，随机噪声通常越少。"
                    "漫反射、理想镜面和玻璃材质用于比较不同的反射与折射光路。");
                ImGui::Spacing();
                ImGui::TextWrapped(
                    "包围盒加速（BVH）：通过层次包围盒减少射线与三角形求交。"
                    "直接光源采样（NEE）：显式采样面积光源，改善直接照明的收敛。"
                    "俄罗斯轮盘赌：按概率终止路径，并对存活路径进行权重补偿。"
                    "最大路径深度指最多访问的表面数，最后一个表面不再继续散射。");
                ImGui::TextWrapped(
                    "暂停保留已完成的样本，再次开始会继续累积；重新采样会清空旧结果。"
                    "全部光传输计算由 CPU 执行，OpenGL 仅显示图像与界面。");
                ImGui::TextWrapped(
                    "PPM 保存应用当前曝光后的图片；PFM 保存未曝光的线性 HDR 辐亮度。"
                    "场景配置将预设、材质、光源和相机参数保存到 output/room-config.txt。"
                    "三种场景均使用程序化三角形网格构建。");
                ImGui::PushStyleColor(ImGuiCol_Text, amber);
                ImGui::TextWrapped("建议：调整场景时使用 16-64 SPP，定稿时提高到 256 SPP 或更多。");
                ImGui::PopStyleColor();
                ImGui::PopTextWrapPos();
                if (ImGui::Button("关闭", ImVec2(180, 0))) {
                    help = false;
                    ImGui::CloseCurrentPopup();
                }
                ImGui::EndPopup();
            }

            // 松手或退出数值框后才提交一组坐标，让输入过程中的中间值留在编辑器里。
            if (coordinatesPending && !coordinatesActive) {
                coordinatesPending = false;
                if (!cameraEdited) {
                    if (hasRoomCameraDirection(coordinateDraft)) {
                        const Vec3 previousOffset = room.camera.position - room.camera.target;
                        if (previousOffset.x != 0 || previousOffset.z != 0) {
                            room.camera.poleYaw = std::atan2(previousOffset.x, previousOffset.z);
                        }
                        room.camera.position = coordinateDraft.position;
                        room.camera.target = coordinateDraft.target;
                        cameraEdited = true;
                        notice = "相机坐标已更新。";
                    } else {
                        notice = "相机位置与观察目标过近，已保留上一个有效视角。请调整其中一个坐标。";
                    }
                }
            }
            if (cameraEdited) {
                preferredOrbitDistance = length(room.camera.position - room.camera.target);
                changed = true;
            }
            if (changed) {
                job.cancel = true;
                restartPending = true;
                fresh = true;
                wantRendering = true;
            }
            if (restartPending && wantRendering && !job.running && !ImGui::IsAnyItemActive() &&
                !orbiting) {
                try {
                    job.start(room, settings, maxSamples, samplesPerUpdate, fresh);
                    fresh = false;
                    restartPending = false;
                } catch (const std::exception& e) {
                    notice = std::string("渲染启动失败：") + e.what();
                    restartPending = false;
                    wantRendering = false;
                }
            }
            ImGui::Render();
            int width = 0, height = 0;
            glfwGetFramebufferSize(window, &width, &height);
            glViewport(0, 0, width, height);
            glClearColor(0.965f, 0.953f, 0.936f, 1);
            glClear(GL_COLOR_BUFFER_BIT);
            ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
            glfwSwapBuffers(window);
            if (width == 0 || height == 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
            }
        }
    } catch (...) {
        fatal = std::current_exception();
    }

    glDeleteTextures(1, &texture);
    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    if (fatal) {
        std::rethrow_exception(fatal);
    }
    return 0;
}
}  // 命名空间 lumen
