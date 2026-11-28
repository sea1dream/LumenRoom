#include <algorithm>
#include <barrier>
#include <chrono>
#include <functional>
#include <future>
#include <sstream>
#include <string_view>
#include <limits>
#include <stdexcept>
#include <string>

#include "lumen/messages.hpp"
#include "lumen/scene.hpp"

using namespace lumen;

namespace {
void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void near(float a, float b, float tolerance = 1e-4f) {
    require(std::abs(a - b) <= tolerance,
            "期望值为 " + std::to_string(b) + "，实际值为 " + std::to_string(a));
}

void near(Vec3 a, Vec3 b, float tolerance = 1e-4f) {
    near(a.x, b.x, tolerance);
    near(a.y, b.y, tolerance);
    near(a.z, b.z, tolerance);
}

struct SampleMoments {
    int count = 0;
    double mean[3]{};
    double m2[3]{};
    RenderStats stats;

    void add(Vec3 value) {
        require(finite(value) && value.x >= 0 && value.y >= 0 && value.z >= 0,
                "蒙特卡洛样本含有无效辐亮度");
        ++count;
        for (int channel = 0; channel < 3; ++channel) {
            const double delta = static_cast<double>(value[channel]) - mean[channel];
            mean[channel] += delta / count;
            m2[channel] += delta * (static_cast<double>(value[channel]) - mean[channel]);
        }
    }

    double variance(int channel) const {
        return m2[channel] / (count - 1);
    }
};

SampleMoments samplePath(const Tracer& tracer, Ray ray, const RenderSettings& settings, int count,
                         uint64_t seed) {
    SampleMoments result;
    Rng rng(seed);
    for (int i = 0; i < count; ++i) {
        result.add(tracer.radiance(ray, rng, settings, result.stats));
    }
    return result;
}

void compareIndependentMeans(const char* label, const SampleMoments& first,
                             const SampleMoments& second) {
    require(first.count > 1 && second.count > 1, "比较均值至少需要两组各含多个样本的数据");
    std::ostringstream header;
    header << "统计：" << label << "，样本数=" << first.count << '/' << second.count
           << "，光线数=" << first.stats.rays << '/' << second.stats.rays << '\n';
    writeTerminalText(stdout, header.str());
    for (int channel = 0; channel < 3; ++channel) {
        const double varianceOfDifference =
            first.variance(channel) / first.count + second.variance(channel) / second.count;
        const double standardError = std::sqrt(std::max(0.0, varianceOfDifference));
        const double tolerance = 6.0 * standardError + 1.0e-4;
        const double difference = std::abs(first.mean[channel] - second.mean[channel]);
        std::ostringstream row;
        row << "  通道 " << channel << "，均值=" << first.mean[channel] << '/' << second.mean[channel]
            << "，合成标准误=" << standardError << "，绝对差=" << difference
            << "，容差=" << tolerance << '\n';
        writeTerminalText(stdout, row.str());
        require(
            difference <= tolerance,
            std::string(label) + "的均值差超过允许误差（六倍合成标准误加数值容差）");
    }
}

template <class F>
void rejects(F f, std::string_view expected = {}) {
    bool thrown = false;
    try {
        f();
    } catch (const std::exception& error) {
        thrown = true;
        if (!expected.empty()) {
            require(std::string_view(error.what()).find(expected) != std::string_view::npos,
                    std::string("异常应说明「") + std::string(expected) + "」，实际为「" + error.what() + "」");
        }
    }
    require(thrown, "程序错误地接受了无效输入");
}

Scene singleTriangle() {
    Scene s;
    s.materials.push_back(Material{});
    s.triangles.push_back({{-2, -2, 0}, {2, -2, 0}, {0, 2, 0}, 0});
    return s;
}

void math() {
    near(dot({1, 2, 3}, {4, 5, 6}), 32);
    near(cross({1, 0, 0}, {0, 1, 0}), {0, 0, 1});
    near(length(normalized({1, 2, 3})), 1);
    rejects([] { normalized({}); });
    near(reflected(normalized({1, -1, 0}), {0, 1, 0}), normalized({1, 1, 0}));
    Vec3 out;
    require(refracted({0, -1, 0}, {0, 1, 0}, 1 / 1.5f, out), "沿法线入射时折射计算失败");
    near(out, {0, -1, 0});
    require(refracted({0.5f, -std::sqrt(0.75f), 0}, {0, 1, 0}, 1 / 1.5f, out), "折射方向不满足斯涅尔定律");
    near(out.x, 1 / 3.f);
    require(!refracted({0.9f, -std::sqrt(0.19f), 0}, {0, 1, 0}, 1.5f, out), "未检测到全内反射");
}

void randomSampling() {
    Rng rng(123), same(123);
    Vec3 average{};
    for (int i = 0; i < 10000; ++i) {
        float v = rng.uniform();
        require(v >= 0 && v < 1, "随机数超出 [0,1) 区间");
        near(v, same.uniform(), 0);
    }
    for (int i = 0; i < 50000; ++i) {
        auto v = cosineHemisphere({0, 1, 0}, rng);
        near(length(v), 1);
        require(v.y >= 0, "采样方向落入了错误的半球");
        average += v;
    }
    average = average / 50000.f;
    near(average.x, 0, .012f);
    near(average.z, 0, .012f);
    near(average.y, 2 / 3.f, .012f);
}

void camera() {
    Camera c;
    c.position = {0, 0, 5};
    c.target = {0, 0, 0};
    c.fov = 90;
    near(c.generate(50, 50, 100, 100).direction, {0, 0, -1});
    require(c.generate(75, 50, 100, 100).direction.x > 0, "相机画面的左右方向颠倒");
    require(c.generate(50, 25, 100, 100).direction.y > 0, "相机画面的上下方向颠倒");
    auto wide = c.generate(150, 50, 200, 100).direction;
    near(wide.x / -wide.z, 1);

    auto room = presetConfig(0);
    for (float sign : {-1.0f, 1.0f}) {
        Camera& view = room.camera;
        view.target = {1, 1, 1};
        view.position = view.target + Vec3{0, 3 * sign, 0};
        view.poleYaw = 0;
        near(buildRoom(room).camera.generate(50, 50, 100, 100).direction, {0, -sign, 0});
        require(view.generate(75, 50, 100, 100).direction.x > 0, "相机位于极点时画面左右颠倒");

        // 沿一条经线转到极点，调整水平方位角，再沿新的经线离开极点。
        view.position = view.target + Vec3{3, 0, 0};
        view.orbit(0, sign * (pi / 2 - 0.01f));
        const Vec3 approach = view.generate(75, 50, 100, 100).direction;
        view.orbit(0, sign * 0.1f);
        near(view.position, view.target + Vec3{0, 3 * sign, 0});
        near(approach, view.generate(75, 50, 100, 100).direction, 0.011f);
        view.orbit(-pi / 4, 0);
        auto path = std::filesystem::current_path() / "test-output" /
                    (sign > 0 ? "looking-down.room" : "looking-up.room");
        saveConfig(path, room);
        Camera restored = loadConfig(path).camera;
        const Vec3 atPole = view.generate(75, 50, 100, 100).direction;
        near(restored.generate(75, 50, 100, 100).direction, atPole);
        restored.orbit(0, -sign * 0.06f);
        near(length(restored.position - restored.target), 3);
        require(restored.position.x > restored.target.x && restored.position.z > restored.target.z,
                "相机离开极点后丢失了环绕方位角");
        near(restored.generate(75, 50, 100, 100).direction, atPole, 0.061f);
    }
    room.camera.position = room.camera.target;
    require(!hasRoomCameraDirection(room.camera), "相机与目标重合时仍得到有效视线");
    rejects([&] { buildRoom(room); }, "两点间距");
    room.camera.position.y += 0.00001f;
    require(!hasRoomCameraDirection(room.camera), "相机接受了过短的视线");
    room.camera.position.y += 0.001f;
    require(hasRoomCameraDirection(room.camera), "相机拒绝了有效的近距离视线");
}

void roomCameraNavigation() {
    for (int preset = 0; preset < 3; ++preset) {
        const Camera home = presetConfig(preset).camera;
        Camera camera = home;
        float preferred = length(home.position - home.target);
        const float originalDistance = preferred;
        // 绕房间一圈，每一步都从上一帧的实际位置继续；回到开口时应恢复原距离。
        for (int step = 0; step < 120; ++step) {
            navigateRoomCamera(camera, preferred, -2 * pi / 120, 0, 0);
            near(camera.target, home.target, 0);
            require(std::abs(camera.position.x) < 2.5f && camera.position.y > 0 &&
                        camera.position.y < 4 && camera.position.z > -2.5f,
                    "绕视过程中相机越过侧墙、后墙、地板或天花板");
        }
        near(camera.position, home.position);
        near(preferred, originalDistance);

        for (float sign : {-1.0f, 1.0f}) {
            camera = home;
            navigateRoomCamera(camera, preferred, 0, sign * pi, 0);
            near(camera.position.x, home.target.x, 0);
            near(camera.position.z, home.target.z, 0);
            near(camera.generate(1, 1, 2, 2).direction, {0, -sign, 0});
            require(camera.position.y > 0 && camera.position.y < 3.98f,
                    "垂直观察时相机越过地板或顶灯");
        }

        camera = home;
        navigateRoomCamera(camera, preferred, -pi / 2, 0, 0);
        const float nearWall = length(camera.position - camera.target);
        require(nearWall < originalDistance, "侧向观察时未缩短距离");
        navigateRoomCamera(camera, preferred, 0, 0, -1);
        near(length(camera.position - camera.target), nearWall);
        require(preferred > originalDistance, "未记录滚轮设置的远距");
        navigateRoomCamera(camera, preferred, 0, 0, 1);
        require(length(camera.position - camera.target) < nearWall, "靠墙时向前滚动无效");
        navigateRoomCamera(camera, preferred, pi / 2, 0, 0);
        near(length(camera.position - camera.target), preferred);
    }

    Camera camera;
    camera.target = {0, 0, 0};
    const Vec3 position = camera.position;
    float preferred = length(position - camera.target);
    navigateRoomCamera(camera, preferred, 0, -pi, 0);
    near(camera.position, position, 0);
}

void triangle() {
    Tracer tracer(singleTriangle());
    RenderStats stats;
    for (bool bvh : {false, true}) {
        auto h = tracer.intersect({{0, 0, 2}, {0, 0, -1}}, bvh, stats);
        require(h.found, "射线未命中预期的三角形");
        near(h.t, 2);
        near(h.normal, {0, 0, 1});
        require(!tracer.intersect({{3, 0, 2}, {0, 0, -1}}, bvh, stats).found, "射线在三角形外部被判定为命中");
        require(!tracer.intersect({{0, 0, 2}, {1, 0, 0}}, bvh, stats).found, "平行于三角形的射线被判定为命中");
        near(tracer.intersect({{0, 0, 2}, {0, 0, -2}}, bvh, stats).t, 1);
        require(tracer.intersect({{0, 0, -2}, {0, 0, 1}}, bvh, stats).found,
                "三角形背面被错误剔除");
        require(!tracer.intersect({{0, 0, 2}, {0, 0, -1}}, bvh, stats, .001f, 1).found,
                "求交忽略了距离上限 tMax");
        // 转为 float 时，1/25 向下舍入，1/3 向上舍入。闭区间的两个端点都应能命中。
        for (float speed : {25.0f, 3.0f}) {
            const Ray ray{{0, 0, -1}, {0, 0, speed}};
            const float t = 1.0f / speed;
            const auto boundary = tracer.intersect(ray, bvh, stats, t, t);
            require(boundary.found && boundary.t == t, "舍入后位于区间端点的交点被错误剔除");
            require(!tracer.intersect(ray, bvh, stats, 0, std::nextafter(t, 0.0f)).found,
                    "接受了超过距离上限 tMax 的交点");
            require(!tracer.intersect(ray, bvh, stats, std::nextafter(t, 1.0f), 1).found,
                    "接受了小于距离下限 tMin 的交点");
        }
    }
}

void bvhReference() {
    Scene s;
    s.materials.push_back(Material{});
    Rng rng(145);
    for (int i = 0; i < 600; ++i) {
        Vec3 a{rng.uniform() * 10 - 5, rng.uniform() * 10 - 5, rng.uniform() * 10 - 5};
        s.triangles.push_back({a, a + Vec3{.15f, .5f, .05f}, a + Vec3{.5f, -.1f, .3f}, 0});
    }
    Tracer t(s);
    RenderStats slow, fast;
    for (int i = 0; i < 4000; ++i) {
        Ray r{{rng.uniform() * 16 - 8, rng.uniform() * 16 - 8, 9},
              normalized({rng.uniform() * 2 - 1, rng.uniform() * 2 - 1, -1})};
        auto a = t.intersect(r, false, slow), b = t.intersect(r, true, fast);
        require(a.found == b.found, "BVH 与逐三角形遍历的命中状态不一致");
        if (a.found) {
            near(a.t, b.t, 1e-5f);
            require(a.triangle == b.triangle, "两种遍历得到的最近三角形编号不一致");
        }
    }
    require(fast.triangleTests < slow.triangleTests / 5, "BVH 剪枝后的三角形测试次数仍过多");
    require(t.nodeCount() > 1, "BVH 未生成子节点");
}

void radianceBasics() {
    Scene empty;
    empty.background = {.2f, .4f, .8f};
    Tracer t(empty);
    Rng rng(1);
    RenderSettings set;
    RenderStats stats;
    near(t.radiance({{}, {0, 0, -1}}, rng, set, stats), empty.background);
    Scene light = singleTriangle();
    light.materials[0].emission = {2, 3, 4};
    Tracer e(light);
    near(e.radiance({{0, 0, 2}, {0, 0, -1}}, rng, set, stats), {2, 3, 4});
    near(e.radiance({{0, 0, -2}, {0, 0, 1}}, rng, set, stats), {});
}

void diffuseEnergy() {
    Scene s = singleTriangle();
    s.background = {.6f, .8f, 1};
    s.materials[0].albedo = {.25f, .5f, .75f};
    Tracer t(s);
    RenderSettings settings;
    settings.useRr = false;
    RenderStats stats;
    Rng rng(5);
    for (int i = 0; i < 50; ++i) {
        near(t.radiance({{0, 0, 2}, {0, 0, -1}}, rng, settings, stats),
             s.background * s.materials[0].albedo);
    }
}

void mirrorEnergy() {
    Scene s = singleTriangle();
    s.background = {.5f, .75f, 1};
    s.materials[0].kind = MaterialKind::Mirror;
    s.materials[0].albedo = Vec3(.8f);
    Tracer t(s);
    RenderSettings settings;
    RenderStats stats;
    Rng rng(5);
    near(t.radiance({{0, 0, 2}, {0, 0, -1}}, rng, settings, stats), s.background * .8f);
}

void totalInternalReflection() {
    Scene s = singleTriangle();
    s.background = {.2f, .4f, .7f};
    s.materials[0].kind = MaterialKind::Glass;
    s.materials[0].albedo = Vec3(1);
    Tracer t(s);
    RenderSettings settings;
    RenderStats stats;
    Rng rng(7);
    near(t.radiance({{0, 0, -.1f}, normalized({.9f, 0, .4358899f})}, rng, settings, stats),
         s.background);
}

void areaLighting() {
    Scene s;
    s.materials.push_back(Material{});
    s.materials.push_back(Material{Vec3(0), {8, 8, 8}});
    // 地板法线指向 Y 轴正方向，光源法线指向 Y 轴负方向。
    s.triangles = {{{-3, 0, -3}, {0, 0, 3}, {3, 0, -3}, 0},
                   {{-1, 2, -1}, {1, 2, -1}, {0, 2, 1}, 1}};
    Tracer t(s);
    RenderSettings settings;
    settings.maxDepth = 2;
    settings.useNee = true;
    RenderStats stats;
    Rng rng(8);
    Vec3 mean{};
    for (int i = 0; i < 1000; ++i) {
        mean += t.radiance({{0, 1, 0}, {0, -1, 0}}, rng, settings, stats);
    }
    require(mean.x / 1000 > .1f, "未得到面光源的直接照明");
    // maxDepth 统计访问表面数：depth=1 连通不到灯，两种估计都应截断为黑。
    settings.maxDepth = 1;
    for (bool useNee : {false, true}) {
        settings.useNee = useNee;
        near(t.radiance({{0, 1, 0}, {0, -1, 0}}, rng, settings, stats), {});
    }
}

void neeMatchesBsdfMean() {
    Scene scene;
    scene.materials.push_back(Material{{0.6f, 0.7f, 0.8f}});
    scene.materials.push_back(Material{Vec3(0), {6, 8, 10}});
    // 能量只沿“相机 → 漫反射表面 → 光源”这条路径传递，黑色的发光表面不再反射入射光。
    scene.triangles = {{{-3, 0, -3}, {0, 0, 3}, {3, 0, -3}, 0},
                       {{-1, 2, -1}, {1, 2, -1}, {0, 2, 1}, 1}};
    const Tracer tracer(scene);
    const Ray incident{{0, 1, 0}, {0, -1, 0}};
    RenderSettings settings;
    settings.maxDepth = 2;
    settings.useRr = false;
    settings.useNee = true;
    const auto nee = samplePath(tracer, incident, settings, 100000, 0x13a57ULL);
    settings.useNee = false;
    const auto bsdf = samplePath(tracer, incident, settings, 100000, 0xb61f9ULL);
    require(nee.mean[0] > 0.1 && bsdf.mean[0] > 0.1, "用于均值比较的样本未得到直接光");
    compareIndependentMeans("直接光能量（NEE 与 BSDF 采样）", nee, bsdf);
}

void unitIorGlassTransmitsBackground() {
    RenderSettings settings;
    settings.maxDepth = 2;
    settings.useRr = false;
    for (float side : {1.0f, -1.0f}) {
        Scene scene = singleTriangle();
        scene.background = {0.2f, 0.4f, 0.7f};
        scene.materials[0].kind = MaterialKind::Glass;
        scene.materials[0].ior = 1.0f;
        scene.materials[0].albedo = Vec3(1);
        scene.materials.push_back(Material{Vec3(0)});
        // 两侧分别测试入射。黑面只挡住反射方向，正确透射应始终得到完整背景。
        const float blockerZ = 3 * side;
        scene.triangles.push_back(
            {{-20, -20, blockerZ}, {20, -20, blockerZ}, {0, 20, blockerZ}, 1});
        const Tracer tracer(scene);
        const float tangent = std::sqrt(3.0f);
        const Ray normal{{0, 0, 2 * side}, {0, 0, -side}};
        // 入射角为 60 度，初次命中坐标原点；错误反射会在 z=+/-3 命中黑面。
        const Ray oblique{{-tangent, 0, side}, normalized({tangent, 0, -side})};
        for (bool useBvh : {false, true}) {
            settings.useBvh = useBvh;
            RenderStats stats;
            const Hit first = tracer.intersect(oblique, useBvh, stats);
            require(first.found && first.material == 0, "斜入射测试光线未命中玻璃界面");
            near(first.point, {});
            const Hit reflectedHit = tracer.intersect(
                {{0, 0, 0.001f * side}, normalized({tangent, 0, side})}, useBvh, stats);
            require(reflectedHit.found && reflectedHit.material == 1,
                    "斜入射测试场景未遮挡预期的反射路径");
            Rng rng(4812);
            for (int sample = 0; sample < 256; ++sample) {
                near(tracer.radiance(normal, rng, settings, stats), scene.background);
                near(tracer.radiance(oblique, rng, settings, stats), scene.background);
            }
        }
    }
    const Vec3 incoming = normalized({0.4f, 0, -1});
    Vec3 outgoing;
    require(refracted(incoming, {0, 0, 1}, 1, outgoing), "两侧折射率相同时折射计算失败");
    near(outgoing, incoming);
}

void roulettePreservesMeanAndReducesRays() {
    const Tracer tracer(buildRoom(presetConfig(0)));
    // 从房间高处平射到后墙，避开灯及两个箱子，确保不是直接读取自发光。
    const Ray incident{{0, 3, 2}, {0, 0, -1}};
    RenderStats firstHitStats;
    const Hit firstHit = tracer.intersect(incident, true, firstHitStats);
    require(firstHit.found, "轮盘赌测试的光线未命中康奈尔房间");
    const Material& firstMaterial =
        tracer.scene().materials[static_cast<size_t>(firstHit.material)];
    require(
        firstMaterial.kind == MaterialKind::Diffuse && maxComponent(firstMaterial.emission) == 0,
        "轮盘赌测试的首个交点应在不发光的漫反射墙面上");
    RenderSettings settings;
    settings.maxDepth = 12;
    settings.useNee = true;
    settings.useRr = false;
    const auto full = samplePath(tracer, incident, settings, 20000, 0xf011ULL);
    settings.useRr = true;
    const auto roulette = samplePath(tracer, incident, settings, 20000, 0xa117ULL);
    require(full.mean[0] > 0 && roulette.mean[0] > 0, "轮盘赌对照测试未得到照明");
    compareIndependentMeans("康奈尔房间能量（关闭与开启轮盘赌）", full, roulette);
    require(roulette.stats.rays < full.stats.rays, "启用俄罗斯轮盘赌后追踪的光线数未减少");
}

void deterministicRender() {
    const auto scene = buildRoom(presetConfig(0));
    const Tracer serial(scene), shared(scene);
    RenderSettings settings;
    settings.width = 24;
    settings.height = 18;
    settings.maxDepth = 6;

    struct Sample {
        std::vector<Vec3> pixels;
        RenderStats stats;
    };

    const auto render = [&](const Tracer& tracer, uint32_t index, int threads, bool bvh = true) {
        auto options = settings;
        options.threads = threads;
        options.useBvh = bvh;
        Sample result;
        require(tracer.renderSample(index, options, result.pixels, result.stats), "渲染失败");
        return result;
    };
    const auto compare = [&](const Sample& actual, uint32_t index) {
        const auto expected = render(serial, index, 1);
        require(expected.pixels.size() == 432 && actual.pixels.size() == expected.pixels.size(),
                "图像尺寸有误");
        for (size_t i = 0; i < actual.pixels.size(); ++i) {
            const auto pixel = actual.pixels[i];
            near(pixel, expected.pixels[i], 0);
            require(finite(pixel) && pixel.x >= 0 && pixel.y >= 0 && pixel.z >= 0,
                    "辐亮度无效");
        }
        require(actual.stats.rays == expected.stats.rays &&
                    actual.stats.triangleTests == expected.stats.triangleTests &&
                    actual.stats.boxTests == expected.stats.boxTests,
                "改变线程数后，采样路径或求交计数发生变化");
    };

    uint32_t index = 0;
    for (int threads : {4, 4, 4, 2, 1, 6}) {
        compare(render(shared, index, threads), index);
        ++index;
    }
    const auto bvh = render(shared, 4, 4), linear = render(shared, 4, 4, false);
    require(bvh.pixels.size() == linear.pixels.size(), "切换 BVH 后图像尺寸发生变化");
    for (size_t i = 0; i < bvh.pixels.size(); ++i) {
        near(bvh.pixels[i], linear.pixels[i], 1e-4f);
    }

    settings.threads = 4;
    std::atomic<bool> cancel{true};
    Sample resumed;
    require(!shared.renderSample(7, settings, resumed.pixels, resumed.stats, &cancel),
            "渲染未响应取消请求");
    cancel = false;
    require(shared.renderSample(7, settings, resumed.pixels, resumed.stats, &cancel),
            "取消后再次渲染失败");
    compare(resumed, 7);

    std::barrier start(2);
    auto otherCaller = std::async(std::launch::async, [&] {
        start.arrive_and_wait();
        return render(shared, 8, 2);
    });
    start.arrive_and_wait();
    const auto current = render(shared, 9, 4);
    compare(otherCaller.get(), 8);
    compare(current, 9);
}

void slowSampleProgress() {
    const Tracer tracer(buildRoom(presetConfig(2)));
    RenderSettings settings;
    settings.width = 97;
    settings.height = 61;
    settings.maxDepth = 3;
    settings.threads = 1;
    settings.useBvh = false;
    std::atomic<bool> cancel{false};
    std::atomic<uint64_t> pixels{0};
    std::vector<Vec3> output;
    RenderStats stats;
    auto task = std::async(std::launch::async, [&] {
        return tracer.renderSample(0, settings, output, stats, &cancel, &pixels);
    });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (pixels.load() == 0 && std::chrono::steady_clock::now() < deadline &&
           task.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) {
    }
    const auto partial = pixels.load();
    cancel = true;
    require(!task.get(), "中途取消后发布了不完整样本");
    require(partial > 0 && partial < 97 * 61, "首个完整样本之前没有报告像素进度");

    settings.width = 37;
    settings.height = 5;
    settings.threads = 4;
    settings.useBvh = true;
    cancel = false;
    pixels = 7;
    require(tracer.renderSample(0, settings, output, stats, &cancel, &pixels),
            "取消后切换设置未能完成采样");
    require(pixels == 7 + 37 * 5, "进度漏算了行尾像素或覆盖了已有计数");
    std::vector<Vec3> expected;
    RenderStats baseline;
    tracer.renderSample(0, settings, expected, baseline);
    for (size_t i = 0; i < expected.size(); ++i) {
        near(output[i], expected[i], 0);
    }
}

void outputTransform() {
    auto rgb = displayRgb({{0, 0, 0}, {1, 1, 1}, {10, 0, 0}}, 1);
    require(rgb.size() == 9 && rgb[0] == 0, "RGB 输出尺寸或首像素错误");
    require(rgb[3] >= 187 && rgb[3] <= 189, "Reinhard 色调映射与 sRGB 编码结果不符");
    require(rgb[6] > rgb[3] && rgb[7] == 0, "颜色通道顺序错误或过早截断");
    require(displayRgb({{2, 2, 2}}, 2) == displayRgb({{1, 1, 1}}, 1), "样本平均值错误");
}

void sceneRoundTrip() {
    auto c = presetConfig(1);
    c.lightPower = 9.5f;
    c.lightX = -.43f;
    c.lightY = 2.37f;
    c.lightZ = .82f;
    c.objectX = .123f;
    c.objectY = 1.79f;
    c.objectZ = -.3f;
    auto path = std::filesystem::current_path() / "test-output/roundtrip.room";
    saveConfig(path, c);
    auto d = loadConfig(path);
    near(c.lightPower, d.lightPower);
    near({c.objectX, c.objectY, c.objectZ}, {d.objectX, d.objectY, d.objectZ}, 0);
    near({c.lightX, c.lightY, c.lightZ}, {d.lightX, d.lightY, d.lightZ}, 0);
    near(c.camera.position, d.camera.position);
    auto a = buildRoom(c), b = buildRoom(d);
    require(a.triangles.size() == b.triangles.size(), "场景保存并重新载入后，几何数量发生变化");
    for (int preset = 0; preset < 3; ++preset) {
        auto scene = buildRoom(presetConfig(preset));
        require(!scene.triangles.empty(), "场景预设没有几何体");
        Tracer tracer(scene);
    }
}

void scenePositions() {
    const Vec3 objectShift{.25f, .62f, -.31f};
    const Vec3 lightShift{-.3f, -1.25f, .19f};
    for (int preset = 0; preset < 3; ++preset) {
        auto config = presetConfig(preset);
        const Scene original = buildRoom(config);
        config.objectX += objectShift.x;
        config.objectY += objectShift.y;
        config.objectZ += objectShift.z;
        config.lightX += lightShift.x;
        config.lightY += lightShift.y;
        config.lightZ += lightShift.z;
        const Scene moved = buildRoom(config);
        require(original.triangles.size() == moved.triangles.size(), "移动主体或光源改变了三角形数量");
        int objectFaces = 0, lightFaces = 0;
        for (size_t i = 0; i < original.triangles.size(); ++i) {
            const Triangle& before = original.triangles[i];
            const Triangle& after = moved.triangles[i];
            Vec3 shift;
            if (before.material == 3) {
                shift = objectShift;
                ++objectFaces;
            } else if (before.material == 7) {
                shift = lightShift;
                ++lightFaces;
            } else if (preset == 1 && before.material == 8 && before.a.x < 0) {
                // 左展台随球水平移动，调节球心高度时仍应贴地。
                shift = {objectShift.x, 0, objectShift.z};
            }
            require(before.material == after.material, "移动改变了三角形材质");
            near(after.a, before.a + shift);
            near(after.b, before.b + shift);
            near(after.c, before.c + shift);
        }
        require(objectFaces > 0 && lightFaces == 2, "场景缺少主体或完整方形灯面");
        const auto heights = objectHeightRange(preset);
        for (float y : {heights.minY, heights.maxY}) {
            config.objectY = y;
            buildRoom(config);
        }
        for (float y : {heights.minY - .01f, heights.maxY + .01f,
                        std::numeric_limits<float>::quiet_NaN()}) {
            config.objectY = y;
            rejects([&] { buildRoom(config); }, "主体的 Y 坐标");
        }
    }
    auto config = presetConfig(0);
    for (float y : {lightHeightRange.minY, lightHeightRange.maxY}) {
        config.lightY = y;
        buildRoom(config);
    }
    for (float y : {0.0f, ceilingY, std::numeric_limits<float>::infinity()}) {
        config.lightY = y;
        rejects([&] { buildRoom(config); }, "光源");
    }
}

void validation() {
    Scene s = singleTriangle();
    s.triangles[0].material = 99;
    rejects([&] { Tracer t(s); });
    s = singleTriangle();
    s.materials[0].albedo.x = -1;
    rejects([&] { Tracer t(s); });
    s = singleTriangle();
    s.triangles[0].a.x = std::numeric_limits<float>::infinity();
    rejects([&] { Tracer t(s); });
    s = singleTriangle();
    s.camera.poleYaw = std::numeric_limits<float>::quiet_NaN();
    rejects([&] { Tracer t(s); });
    Tracer t(singleTriangle());
    RenderSettings set;
    set.width = 0;
    std::vector<Vec3> image;
    RenderStats stats;
    rejects([&] { t.renderSample(0, set, image, stats); });
    rejects([] { loadConfig("a_file_that_does_not_exist.room"); }, "无法打开场景配置文件");
    rejects([] { normalized({0, 0, 0}); }, "无法归一化零向量");
    auto room = presetConfig(0);
    room.lightPower = 101;
    rejects([&] { buildRoom(room); }, "光源强度");
    room.lightPower = 12;
    room.camera.fov = 121;
    rejects([&] { buildRoom(room); }, "视场角");
}
}  // 匿名命名空间

int main() {
    const std::vector<std::pair<std::string, std::function<void()>>> tests = {
        {"向量、反射与斯涅尔折射", math},
        {"随机数与余弦分布", randomSampling},
        {"相机朝向与宽高比", camera},
        {"房间环绕、墙面限位与滚轮", roomCameraNavigation},
        {"三角形求交边界", triangle},
        {"BVH 与 4000 条参考光线对照", bvhReference},
        {"背景与自发光", radianceBasics},
        {"朗伯漫反射能量", diffuseEnergy},
        {"镜面反射能量", mirrorEnergy},
        {"全内反射", totalInternalReflection},
        {"面光源与直接光采样", areaLighting},
        {"NEE 与 BSDF 十万样本均值", neeMatchesBsdfMean},
        {"折射率为 1 的白玻璃透射", unitIorGlassTransmitsBackground},
        {"轮盘赌两万样本的能量与光线数", roulettePreservesMeanAndReducesRays},
        {"线程数与 BVH 对渲染可复现性的影响", deterministicRender},
        {"慢速求交的像素进度、取消与恢复", slowSampleProgress},
        {"线性 RGB 与色调映射", outputTransform},
        {"场景读写与全部预设", sceneRoundTrip},
        {"主体与灯面的三轴移动、高度边界及展台位置", scenePositions},
        {"无效输入校验", validation}};
    int failures = 0;
    for (const auto& [name, test] : tests) {
        try {
            test();
            writeTerminalText(stdout, std::string("通过 ") + name + '\n');
        } catch (const std::exception& e) {
            ++failures;
            writeTerminalText(stderr, std::string("失败 ") + name + "：" + e.what() + '\n');
        }
    }
    writeTerminalText(stdout, std::to_string(tests.size() - failures) + "/" +
                                  std::to_string(tests.size()) + " 组测试通过\n");
    return failures ? 1 : 0;
}
