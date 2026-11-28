#include <algorithm>
#include <charconv>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <limits>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string_view>

#include "lumen/messages.hpp"
#include "lumen/scene.hpp"

namespace lumen {
namespace {

struct Options {
    bool benchmark = false;
    int preset = 0;
    std::optional<std::filesystem::path> scene;
    RenderSettings render;
    uint32_t spp = 64;
    uint32_t rays = 20000;
    float exposure = 0;
    std::filesystem::path output;
};

std::vector<std::filesystem::path> outputFiles(const Options& options) {
    auto files = std::vector{options.output};
    if (!options.benchmark) {
        auto sidecar = options.output;
        files.push_back(sidecar.replace_extension(".pfm"));
        files.push_back(sidecar.replace_extension(".json"));
    }
    return files;
}

void usage() {
    writeTerminalText(
        stdout,
        "Lumen Room · CPU 蒙特卡洛路径追踪器\n\n"
        "用法\n"
        "  LumenRoom                     打开交互式窗口（图形版）\n"
        "  LumenRoom --help              显示命令行帮助\n"
        "  LumenRoom --render [参数]     渲染并保存 PPM 显示图、线性 PFM 图像和 JSON 统计文件\n"
        "  LumenRoom --benchmark [参数]  用同一组主光线比较 BVH 与逐三角形遍历的结果和耗时\n\n"
        "场景选择（默认使用 cornell）\n"
        "  --preset 名称       选择预设：cornell 康奈尔房间、gallery 玻璃展厅、stress 压力场景\n"
        "  --scene 文件        从 .room 文件读取场景，与 --preset 二选一\n\n"
        "通用参数\n"
        "  --width N           图像宽度，默认 560 像素\n"
        "  --height N          图像高度，默认 420 像素\n"
        "  --seed N            随机种子，默认 42\n"
        "  --output 文件       指定输出路径；渲染用 .ppm，基准测试用 .csv\n"
        "                      省略时写入项目目录下的 output/render.ppm 或 output/benchmark.csv。\n"
        "  输入和输出的相对路径均以当前工作目录为准。\n\n"
        "渲染参数（--render）\n"
        "  --spp N             每像素采样数，默认 64\n"
        "  --depth N           最大路径深度，默认 12\n"
        "  --threads N         工作线程数，默认 0，由程序自动选择\n"
        "  --exposure EV       显示曝光补偿，默认 0 EV，仅影响 PPM 图像\n"
        "  --no-bvh            关闭包围体层次结构（BVH），逐个测试三角形\n"
        "  --no-nee            关闭直接光源采样（NEE）\n"
        "  --no-rr             关闭俄罗斯轮盘赌（RR）路径终止策略\n\n"
        "基准测试参数（--benchmark）\n"
        "  --rays N            用于比较的主光线数，默认 20000\n\n"
        "示例（将 LumenRoom 换成实际的程序路径）\n"
        "  LumenRoom --render --preset gallery --width 640 --height 480 --spp 128\n"
        "  LumenRoom --benchmark --preset stress --rays 5000 --output output/bvh.csv\n");
}

template <typename T>
T integer(std::string_view text, T low, T high, std::string_view name) {
    T result{};
    const auto parsed = std::from_chars(text.data(), text.data() + text.size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() || result < low ||
        result > high) {
        throw std::invalid_argument(std::string(name) + " 需要 " + std::to_string(low) + " 至 " +
                                    std::to_string(high) + " 之间的整数");
    }
    return result;
}

float number(std::string_view text, float low, float high, std::string_view name) {
    float result{};
    const auto parsed = std::from_chars(text.data(), text.data() + text.size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() ||
        !std::isfinite(result) || result < low || result > high) {
        std::ostringstream message;
        message << name << " 需要 " << low << " 至 " << high << " 之间的有限数值";
        throw std::invalid_argument(message.str());
    }
    return result;
}

std::filesystem::path utf8Path(std::string_view text) {
    std::u8string encoded;
    encoded.reserve(text.size());
    for (unsigned char byte : text) {
        encoded.push_back(static_cast<char8_t>(byte));
    }
    return std::filesystem::path(encoded);
}

Options parse(int argc, char** argv) {
    Options options;
    bool action = false, presetSpecified = false;
    std::set<std::string> flags;
    for (int i = 1; i < argc; ++i) {
        const std::string flag = argv[i];
        if (!flags.insert(flag).second) {
            throw std::invalid_argument("参数重复：" + flag);
        }
        const auto value = [&]() -> std::string_view {
            if (i + 1 >= argc || std::string_view(argv[i + 1]).starts_with("--")) {
                throw std::invalid_argument(flag + " 缺少参数值");
            }
            return argv[++i];
        };
        if (flag == "--render" || flag == "--benchmark") {
            if (action) {
                throw std::invalid_argument("--render 和 --benchmark 只能选择一个");
            }
            action = true;
            options.benchmark = flag == "--benchmark";
        } else if (flag == "--preset") {
            const auto preset = value();
            if (preset == "cornell") {
                options.preset = 0;
            } else if (preset == "gallery") {
                options.preset = 1;
            } else if (preset == "stress") {
                options.preset = 2;
            } else {
                throw std::invalid_argument("--preset 的可选值为 cornell、gallery 或 stress");
            }
            presetSpecified = true;
        } else if (flag == "--scene") {
            options.scene = utf8Path(value());
        } else if (flag == "--output") {
            options.output = utf8Path(value());
        } else if (flag == "--width") {
            options.render.width = integer<int>(value(), 1, 8192, flag);
        } else if (flag == "--height") {
            options.render.height = integer<int>(value(), 1, 8192, flag);
        } else if (flag == "--spp") {
            options.spp = integer<uint32_t>(value(), 1, 1000000, flag);
        } else if (flag == "--depth") {
            options.render.maxDepth = integer<int>(value(), 1, 128, flag);
        } else if (flag == "--threads") {
            options.render.threads = integer<int>(value(), 0, 256, flag);
        } else if (flag == "--seed") {
            options.render.seed =
                integer<uint64_t>(value(), 0, std::numeric_limits<uint64_t>::max(), flag);
        } else if (flag == "--rays") {
            options.rays = integer<uint32_t>(value(), 1, 1000000, flag);
        } else if (flag == "--exposure") {
            options.exposure = number(value(), -16, 16, flag);
        } else if (flag == "--no-bvh") {
            options.render.useBvh = false;
        } else if (flag == "--no-nee") {
            options.render.useNee = false;
        } else if (flag == "--no-rr") {
            options.render.useRr = false;
        } else {
            throw std::invalid_argument("未知参数：" + flag);
        }
    }
    if (!action) {
        throw std::invalid_argument("请选择 --render 或 --benchmark");
    }
    if (presetSpecified && options.scene) {
        throw std::invalid_argument("--scene 与 --preset 只能选择一个");
    }
    if (!options.benchmark && flags.contains("--rays")) {
        throw std::invalid_argument("--rays 仅适用于 --benchmark");
    }
    if (options.benchmark) {
        for (const char* renderOnly :
             {"--spp", "--depth", "--threads", "--exposure", "--no-bvh", "--no-nee", "--no-rr"}) {
            if (flags.contains(renderOnly)) {
                throw std::invalid_argument(std::string(renderOnly) + " 仅适用于 --render");
            }
        }
    }
    if (options.output.empty()) {
        options.output =
            projectRoot() / "output" / (options.benchmark ? "benchmark.csv" : "render.ppm");
    }
    const auto wanted = options.benchmark ? ".csv" : ".ppm";
    if (options.output.extension() != wanted) {
        throw std::invalid_argument(std::string("输出文件扩展名必须为 ") + wanted);
    }
    if (options.scene && std::filesystem::exists(*options.scene)) {
        for (const auto& file : outputFiles(options)) {
            if (std::filesystem::exists(file) && std::filesystem::equivalent(*options.scene, file)) {
                throw std::invalid_argument("输出文件会覆盖输入场景，请另选输出路径");
            }
        }
    }
    return options;
}

void writeStats(const std::filesystem::path& file, const Options& options, const Tracer& tracer,
                const RenderStats& stats, double elapsed, double buildSeconds) {
    std::ofstream out(file);
    if (!out) {
        throw std::runtime_error("无法创建渲染统计 JSON 文件");
    }
    out << std::setprecision(12) << "{\n  \"width\": " << options.render.width
        << ",\n  \"height\": " << options.render.height
        << ",\n  \"samples_per_pixel\": " << options.spp
        << ",\n  \"max_depth\": " << options.render.maxDepth
        << ",\n  \"seed\": " << options.render.seed
        << ",\n  \"requested_threads\": " << options.render.threads
        << ",\n  \"triangles\": " << tracer.scene().triangles.size()
        << ",\n  \"bvh_nodes\": " << tracer.nodeCount()
        << ",\n  \"bvh\": " << (options.render.useBvh ? "true" : "false")
        << ",\n  \"next_event_estimation\": " << (options.render.useNee ? "true" : "false")
        << ",\n  \"russian_roulette\": " << (options.render.useRr ? "true" : "false")
        << ",\n  \"exposure_ev\": " << options.exposure
        << ",\n  \"build_seconds\": " << buildSeconds << ",\n  \"render_seconds\": " << elapsed
        << ",\n  \"rays\": " << stats.rays << ",\n  \"triangle_tests\": " << stats.triangleTests
        << ",\n  \"box_tests\": " << stats.boxTests << "\n}\n";
    out.close();
    if (!out) {
        throw std::runtime_error("写入渲染统计 JSON 文件失败");
    }
}

int render(const Options& options, const Tracer& tracer, double buildSeconds) {
    const auto begin = std::chrono::steady_clock::now();
    const std::size_t pixels = static_cast<std::size_t>(options.render.width) *
                               static_cast<std::size_t>(options.render.height);
    std::vector<Vec3> sum(pixels), sample;
    RenderStats total;
    for (uint32_t index = 0; index < options.spp; ++index) {
        RenderStats current;
        if (!tracer.renderSample(index, options.render, sample, current)) {
            throw std::runtime_error("渲染已取消");
        }
        if (sample.size() != pixels) {
            throw std::runtime_error("渲染器返回的像素数与图像尺寸不符");
        }
        for (std::size_t pixel = 0; pixel < pixels; ++pixel) {
            if (!finite(sample[pixel])) {
                throw std::runtime_error("渲染结果含有非有限辐亮度值");
            }
            sum[pixel] += sample[pixel];
        }
        total += current;
        if (index == 0 || index + 1 == options.spp || (index + 1) % 16 == 0) {
            writeTerminalText(stdout, "采样进度：" + std::to_string(index + 1) + '/' +
                                          std::to_string(options.spp) + '\n');
        }
    }
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    const auto files = outputFiles(options);
    publishOutputs(files, [&](const std::filesystem::path& staging) {
        savePpm(staging / files[0].filename(), displayRgb(sum, options.spp, options.exposure),
                options.render.width, options.render.height);
        for (Vec3& pixel : sum) {
            pixel = pixel / static_cast<float>(options.spp);
        }
        savePfm(staging / files[1].filename(), sum, options.render.width, options.render.height);
        writeStats(staging / files[2].filename(), options, tracer, total, elapsed, buildSeconds);
    });
    std::ostringstream summary;
    summary << "渲染完成：" << options.render.width << " × " << options.render.height
            << " 像素，每像素 " << options.spp << " 个样本，耗时 " << elapsed << " 秒。\n"
            << "共追踪 " << total.rays << " 条光线，执行 " << total.triangleTests
            << " 次三角形求交测试。\n"
            << "已保存 PPM 显示图、线性 PFM 图像和 JSON 统计文件。\n";
    writeTerminalText(stdout, summary.str());
    return 0;
}

int benchmark(const Options& options, const Tracer& tracer, double buildSeconds) {
    std::vector<Ray> rays;
    rays.reserve(options.rays);
    Rng rng(options.render.seed);
    for (uint32_t i = 0; i < options.rays; ++i) {
        const float x = rng.uniform() * static_cast<float>(options.render.width);
        const float y = rng.uniform() * static_cast<float>(options.render.height);
        rays.push_back(
            tracer.scene().camera.generate(x, y, options.render.width, options.render.height));
    }
    std::vector<Hit> accelerated;
    accelerated.reserve(rays.size());
    RenderStats bvh, naive;
    auto begin = std::chrono::steady_clock::now();
    for (const Ray& ray : rays) {
        accelerated.push_back(tracer.intersect(ray, true, bvh));
    }
    const double bvhSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    std::vector<Hit> references;
    references.reserve(rays.size());
    begin = std::chrono::steady_clock::now();
    for (const Ray& ray : rays) {
        references.push_back(tracer.intersect(ray, false, naive));
    }
    const double naiveSeconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    uint64_t mismatches = 0;
    float maxDistanceError = 0;
    for (std::size_t i = 0; i < rays.size(); ++i) {
        const Hit reference = references[i];
        const Hit fast = accelerated[i];
        bool different = reference.found != fast.found;
        if (reference.found && fast.found) {
            const float error = std::abs(reference.t - fast.t);
            maxDistanceError = std::max(maxDistanceError, error);
            different = different || reference.triangle != fast.triangle || reference.t != fast.t;
        }
        if (different) {
            ++mismatches;
        }
    }
    publishOutputs({options.output}, [&](const std::filesystem::path& staging) {
        std::ofstream out(staging / options.output.filename());
        if (!out) {
            throw std::runtime_error("无法创建基准测试 CSV 文件");
        }
        out << std::setprecision(12)
            << "method,primary_rays,triangles,bvh_nodes,seconds,triangle_tests,box_tests,mismatches,"
               "max_t_error,build_seconds\n"
            << "bvh," << rays.size() << ',' << tracer.scene().triangles.size() << ','
            << tracer.nodeCount() << ',' << bvhSeconds << ',' << bvh.triangleTests << ','
            << bvh.boxTests << ',' << mismatches << ',' << maxDistanceError << ',' << buildSeconds
            << '\n'
            << "naive," << rays.size() << ',' << tracer.scene().triangles.size() << ",0,"
            << naiveSeconds << ',' << naive.triangleTests << ',' << naive.boxTests << ',' << mismatches
            << ',' << maxDistanceError << ",0\n";
        out.close();
        if (!out) {
            throw std::runtime_error("写入基准测试 CSV 文件失败");
        }
    });
    std::ostringstream summary;
    summary << "对比 " << rays.size() << " 条主光线，命中状态、三角形编号或距离不一致的光线数："
            << mismatches << "。\n"
            << "BVH 耗时 " << bvhSeconds << " 秒，逐三角形遍历耗时 " << naiveSeconds << " 秒";
    if (bvhSeconds > 0) {
        summary << "，加速比 " << naiveSeconds / bvhSeconds << " 倍";
    }
    summary << "。\n三角形求交测试次数：BVH " << bvh.triangleTests << " 次，逐三角形遍历 "
            << naive.triangleTests << " 次。已保存 CSV 结果。\n";
    writeTerminalText(stdout, summary.str());
    return mismatches == 0 ? 0 : 2;
}

}  // 匿名命名空间

int runCli(int argc, char** argv) {
    try {
        if (argc == 2 && std::string_view(argv[1]) == "--help") {
            usage();
            return 0;
        }
        const Options options = parse(argc, argv);
        const RoomConfig config =
            options.scene ? loadConfig(*options.scene) : presetConfig(options.preset);
        const auto start = std::chrono::steady_clock::now();
        const Tracer tracer(buildRoom(config));
        const double buildSeconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        writeTerminalText(stdout, "场景包含 " + std::to_string(tracer.scene().triangles.size()) +
                                      " 个三角形、" + std::to_string(tracer.nodeCount()) +
                                      " 个 BVH 节点。\n");
        return options.benchmark ? benchmark(options, tracer, buildSeconds)
                                 : render(options, tracer, buildSeconds);
    } catch (const std::exception& error) {
        writeTerminalText(
            stderr, std::string("错误：") + error.what() + "\n运行 LumenRoom --help 查看用法。\n");
        return 1;
    }
}

}  // 命名空间 lumen
