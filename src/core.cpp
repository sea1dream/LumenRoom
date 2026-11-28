#include "lumen/core.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <exception>
#include <functional>
#include <limits>
#include <mutex>
#include <numeric>
#include <stdexcept>
#include <thread>
#include <utility>

namespace lumen {
namespace {

constexpr float rayEpsilon = 1e-4f;
// 仅在正在取消的采样内部展开调用栈，避免将未完成的求交误报为未命中。
struct SampleCancelled {};

uint64_t mixSeed(uint64_t value) {
    value += 0x9e3779b97f4a7c15ULL;
    value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
    return value ^ (value >> 31U);
}

void validateCamera(const Camera& camera) {
    if (!finite(camera.position) || !finite(camera.target) || !std::isfinite(camera.fov) ||
        !std::isfinite(camera.poleYaw) || camera.fov <= 0 || camera.fov >= 179) {
        throw std::invalid_argument("相机坐标和朝向必须为有限数，且视场角必须大于 0、小于 179 度");
    }
    normalized(camera.target - camera.position);
}

void validateSettings(const RenderSettings& settings) {
    if (settings.width <= 0 || settings.height <= 0 || settings.maxDepth <= 0 ||
        settings.threads < 0) {
        throw std::invalid_argument(
            "图像尺寸和路径深度必须为正数，线程数不能为负数");
    }
    const auto width = static_cast<std::size_t>(settings.width);
    const auto height = static_cast<std::size_t>(settings.height);
    if (height > std::numeric_limits<std::size_t>::max() / width ||
        width * height > std::vector<Vec3>().max_size()) {
        throw std::invalid_argument("渲染图像尺寸过大");
    }
}

float offsetSize(Vec3 point) {
    const float scale = std::max({1.0f, std::abs(point.x), std::abs(point.y), std::abs(point.z)});
    return std::max(rayEpsilon, 8.0f * std::numeric_limits<float>::epsilon() * scale);
}

Vec3 offsetPoint(Vec3 point, Vec3 outward, Vec3 outgoing) {
    return point + outward * (dot(outward, outgoing) >= 0 ? offsetSize(point) : -offsetSize(point));
}

struct Bounds {
    Vec3 minimum{std::numeric_limits<float>::infinity()};
    Vec3 maximum{-std::numeric_limits<float>::infinity()};

    void include(Vec3 point) {
        for (int axis = 0; axis < 3; ++axis) {
            minimum[axis] = std::min(minimum[axis], point[axis]);
            maximum[axis] = std::max(maximum[axis], point[axis]);
        }
    }

    void include(const Bounds& other) {
        include(other.minimum);
        include(other.maximum);
    }

    bool intersects(const Ray& ray, float tMin, float tMax, float& entry) const {
        // 逐轴求射线与包围盒的参数区间，再取交集。方向分量为零时单独判断，避免在边界上出现 0/0。
        double near = tMin;
        double far = tMax;
        for (int axis = 0; axis < 3; ++axis) {
            if (ray.direction[axis] == 0) {
                if (ray.origin[axis] < minimum[axis] || ray.origin[axis] > maximum[axis]) {
                    return false;
                }
                continue;
            }
            double first =
                (static_cast<double>(minimum[axis]) - ray.origin[axis]) / ray.direction[axis];
            double second =
                (static_cast<double>(maximum[axis]) - ray.origin[axis]) / ray.direction[axis];
            if (first > second) {
                std::swap(first, second);
            }
            near = std::max(near, first);
            far = std::min(far, second);
            // 三角形命中距离和接口的区间端点均用 float 表示。两个端点用 double 比较时可能不同，
            // 舍入到 float 后却可能相等，此时仍须保留闭区间上的命中。
            if (near > far && static_cast<float>(near) > static_cast<float>(far)) {
                return false;
            }
        }
        entry = static_cast<float>(near);
        return true;
    }
};

struct TriangleInfo {
    Bounds bounds;
    Vec3 centroid;
    Vec3 normal;
    double area = 0;
};

TriangleInfo makeInfo(const Triangle& triangle) {
    if (!finite(triangle.a) || !finite(triangle.b) || !finite(triangle.c)) {
        throw std::invalid_argument("三角形坐标必须为有限数");
    }
    const double ex = static_cast<double>(triangle.b.x) - triangle.a.x;
    const double ey = static_cast<double>(triangle.b.y) - triangle.a.y;
    const double ez = static_cast<double>(triangle.b.z) - triangle.a.z;
    const double fx = static_cast<double>(triangle.c.x) - triangle.a.x;
    const double fy = static_cast<double>(triangle.c.y) - triangle.a.y;
    const double fz = static_cast<double>(triangle.c.z) - triangle.a.z;
    const double nx = ey * fz - ez * fy;
    const double ny = ez * fx - ex * fz;
    const double nz = ex * fy - ey * fx;
    const double square = nx * nx + ny * ny + nz * nz;
    if (!(square > 0) || !std::isfinite(square)) {
        throw std::invalid_argument("三角形面积必须为有限非零值");
    }
    const double magnitude = std::sqrt(square);
    TriangleInfo result;
    result.normal = {static_cast<float>(nx / magnitude), static_cast<float>(ny / magnitude),
                     static_cast<float>(nz / magnitude)};
    result.area = 0.5 * magnitude;
    result.centroid = {
        static_cast<float>((static_cast<double>(triangle.a.x) + triangle.b.x + triangle.c.x) / 3),
        static_cast<float>((static_cast<double>(triangle.a.y) + triangle.b.y + triangle.c.y) / 3),
        static_cast<float>((static_cast<double>(triangle.a.z) + triangle.b.z + triangle.c.z) / 3)};
    result.bounds.include(triangle.a);
    result.bounds.include(triangle.b);
    result.bounds.include(triangle.c);
    // 给零厚度三角形的盒子一个浮点 ULP 余量，降低边界比较的舍入误差。
    for (int axis = 0; axis < 3; ++axis) {
        result.bounds.minimum[axis] =
            std::nextafter(result.bounds.minimum[axis], -std::numeric_limits<float>::infinity());
        result.bounds.maximum[axis] =
            std::nextafter(result.bounds.maximum[axis], std::numeric_limits<float>::infinity());
    }
    return result;
}

bool triangleIntersection(const Triangle& triangle, const Ray& ray, float tMin, float tMax,
                          float& distance) {
    // 双面 Moller--Trumbore。用 double 中间量减少共享边和细三角形的误差。
    double e[3], f[3], p[3], from[3];
    for (int i = 0; i < 3; ++i) {
        e[i] = static_cast<double>(triangle.b[i]) - triangle.a[i];
        f[i] = static_cast<double>(triangle.c[i]) - triangle.a[i];
        from[i] = static_cast<double>(ray.origin[i]) - triangle.a[i];
    }
    p[0] = ray.direction.y * f[2] - ray.direction.z * f[1];
    p[1] = ray.direction.z * f[0] - ray.direction.x * f[2];
    p[2] = ray.direction.x * f[1] - ray.direction.y * f[0];
    const double determinant = e[0] * p[0] + e[1] * p[1] + e[2] * p[2];
    if (determinant == 0) {
        return false;
    }
    const double inverse = 1.0 / determinant;
    const double u = (from[0] * p[0] + from[1] * p[1] + from[2] * p[2]) * inverse;
    if (u < 0 || u > 1) {
        return false;
    }
    const double q[] = {from[1] * e[2] - from[2] * e[1], from[2] * e[0] - from[0] * e[2],
                        from[0] * e[1] - from[1] * e[0]};
    const double v =
        (ray.direction.x * q[0] + ray.direction.y * q[1] + ray.direction.z * q[2]) * inverse;
    if (v < 0 || u + v > 1) {
        return false;
    }
    const double t = (f[0] * q[0] + f[1] * q[1] + f[2] * q[2]) * inverse;
    if (!std::isfinite(t)) {
        return false;
    }
    distance = static_cast<float>(t);
    // 以最终存储的 float 参数比较，完全重合的三角形才能稳定按 ID 打破平局。
    return std::isfinite(distance) && distance >= tMin && distance <= tMax;
}

float srgb(float linear) {
    return linear <= 0.0031308f ? 12.92f * linear : 1.055f * std::pow(linear, 1.0f / 2.4f) - 0.055f;
}

// 每次采样时，调用线程处理第 0 组图像行，线程池中待命的线程处理其余各组。
class SampleWorkers {
public:
    ~SampleWorkers() {
        {
            std::lock_guard lock(mutex);
            stopping = true;
        }
        ready.notify_all();
        for (auto& thread : threads) {
            thread.join();
        }
    }

    void run(unsigned count, std::function<void(unsigned)> renderRows) {
        // 各调用方使用独立的采样缓冲区。共用一个 Tracer 时，需要串行向它的线程池提交任务。
        std::lock_guard submit(submitMutex);
        std::unique_lock lock(mutex);
        for (unsigned id = static_cast<unsigned>(threads.size()) + 1; id < count; ++id) {
            threads.emplace_back([this, id] { work(id); });
        }
        task = std::move(renderRows);
        activeCount = count;
        remaining = count - 1;
        ++generation;
        lock.unlock();
        ready.notify_all();
        task(0);
        lock.lock();
        finished.wait(lock, [&] { return remaining == 0; });
        task = {};
    }

private:
    void work(unsigned id) {
        uint64_t seen = 0;
        std::unique_lock lock(mutex);
        for (;;) {
            ready.wait(lock, [&] { return stopping || (id < activeCount && generation != seen); });
            if (stopping) {
                return;
            }
            seen = generation;
            lock.unlock();
            task(id);
            lock.lock();
            if (--remaining == 0) {
                finished.notify_one();
            }
        }
    }

    std::mutex submitMutex;
    std::mutex mutex;
    std::condition_variable ready, finished;
    std::vector<std::thread> threads;
    std::function<void(unsigned)> task;
    uint64_t generation = 0;
    unsigned activeCount = 0;
    unsigned remaining = 0;
    bool stopping = false;
};

}  // 匿名命名空间

bool finite(Vec3 value) {
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

Vec3 normalized(Vec3 value) {
    if (!finite(value)) {
        throw std::invalid_argument("向量分量必须为有限数");
    }
    const double norm =
        std::sqrt(static_cast<double>(value.x) * value.x + static_cast<double>(value.y) * value.y +
                  static_cast<double>(value.z) * value.z);
    if (!(norm > 0)) {
        throw std::invalid_argument("无法归一化零向量，请检查相机位置和观察目标");
    }
    return {static_cast<float>(value.x / norm), static_cast<float>(value.y / norm),
            static_cast<float>(value.z / norm)};
}

float maxComponent(Vec3 value) {
    return std::max({value.x, value.y, value.z});
}

Vec3 reflected(Vec3 incoming, Vec3 normal) {
    return incoming - normal * (2.0f * dot(incoming, normal));
}

bool refracted(Vec3 incoming, Vec3 facingNormal, float eta, Vec3& outgoing) {
    if (!finite(incoming) || !finite(facingNormal) || !std::isfinite(eta) || eta <= 0) {
        throw std::invalid_argument("折射参数必须为有限数，折射率比必须为正数");
    }
    const float cosine = std::clamp(-dot(incoming, facingNormal), 0.0f, 1.0f);
    const double discriminant =
        1.0 - static_cast<double>(eta) * eta * (1.0 - static_cast<double>(cosine) * cosine);
    if (discriminant < 0) {
        outgoing = {};
        return false;
    }
    outgoing =
        normalized(incoming * eta +
                   facingNormal * (eta * cosine - static_cast<float>(std::sqrt(discriminant))));
    return true;
}

Rng::Rng(uint64_t seed) : state_(seed) {
}

float Rng::uniform() {
    // SplitMix64 高 24 位转换为 float，严格不产生 1，seed=0 也没有退化状态。
    state_ += 0x9e3779b97f4a7c15ULL;
    uint64_t value = state_;
    value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
    value ^= value >> 31U;
    return static_cast<float>(value >> 40U) * (1.0f / 16777216.0f);
}

Vec3 cosineHemisphere(Vec3 normal, Rng& rng) {
    normal = normalized(normal);
    const float radius = std::sqrt(rng.uniform());
    const float angle = 2.0f * pi * rng.uniform();
    const float x = radius * std::cos(angle);
    const float y = radius * std::sin(angle);
    const float z = std::sqrt(std::max(0.0f, 1.0f - radius * radius));
    const Vec3 helper = std::abs(normal.y) < 0.999f ? Vec3{0, 1, 0} : Vec3{1, 0, 0};
    const Vec3 tangent = normalized(cross(helper, normal));
    const Vec3 bitangent = cross(normal, tangent);
    return normalized(tangent * x + bitangent * y + normal * z);
}

void Camera::orbit(float yawDelta, float pitchDelta) {
    const Vec3 offset = position - target;
    const float radius = std::max(0.25f, length(offset));
    const float horizontal = std::hypot(offset.x, offset.z);
    const float yaw = horizontal > 0 ? std::atan2(offset.x, offset.z) : poleYaw;
    poleYaw = std::remainder(yaw + yawDelta, 2 * pi);
    constexpr float halfPi = pi / 2;
    const float pitch = std::clamp(std::atan2(offset.y, horizontal) + pitchDelta, -halfPi, halfPi);
    if (std::abs(pitch) == halfPi) {
        position = target + Vec3{0, std::copysign(radius, pitch), 0};
        return;
    }
    const float groundRadius = radius * std::cos(pitch);
    position = target + Vec3{groundRadius * std::sin(poleYaw), radius * std::sin(pitch),
                             groundRadius * std::cos(poleYaw)};
}

Ray Camera::generate(float pixelX, float pixelY, int width, int height) const {
    validateCamera(*this);
    if (width <= 0 || height <= 0 || !std::isfinite(pixelX) || !std::isfinite(pixelY)) {
        throw std::invalid_argument("相机像素坐标或图像尺寸无效");
    }
    const Vec3 forward = normalized(target - position);
    const Vec3 horizontalRight = cross(forward, {0, 1, 0});
    const Vec3 right = horizontalRight.x == 0 && horizontalRight.z == 0
                           ? Vec3{std::cos(poleYaw), 0, -std::sin(poleYaw)}
                           : normalized(horizontalRight);
    const Vec3 up = cross(right, forward);
    const float scale = std::tan(fov * pi / 360.0f);
    const float x = (2.0f * pixelX / static_cast<float>(width) - 1.0f) *
                    (static_cast<float>(width) / static_cast<float>(height)) * scale;
    const float y = (1.0f - 2.0f * pixelY / static_cast<float>(height)) * scale;
    return {position, normalized(forward + right * x + up * y)};
}

struct Tracer::Impl {
    struct Node {
        Bounds bounds;
        int left = -1, right = -1;
        int start = 0, count = 0;
    };

    Scene scene;
    std::vector<TriangleInfo> info;
    std::vector<int> order;
    std::vector<Node> nodes;
    std::vector<int> lights;
    std::vector<double> lightCdf;
    double lightArea = 0;
    SampleWorkers workers;

    int build(int begin, int end) {
        const int index = static_cast<int>(nodes.size());
        nodes.emplace_back();
        Bounds bounds, centers;
        for (int i = begin; i < end; ++i) {
            bounds.include(
                info[static_cast<std::size_t>(order[static_cast<std::size_t>(i)])].bounds);
            centers.include(
                info[static_cast<std::size_t>(order[static_cast<std::size_t>(i)])].centroid);
        }
        nodes[static_cast<std::size_t>(index)].bounds = bounds;
        if (end - begin <= 4) {
            nodes[static_cast<std::size_t>(index)].start = begin;
            nodes[static_cast<std::size_t>(index)].count = end - begin;
            return index;
        }
        int axis = 0;
        for (int i = 1; i < 3; ++i) {
            if (static_cast<double>(centers.maximum[i]) - centers.minimum[i] >
                static_cast<double>(centers.maximum[axis]) - centers.minimum[axis]) {
                axis = i;
            }
        }
        const int middle = begin + (end - begin) / 2;
        std::nth_element(order.begin() + begin, order.begin() + middle, order.begin() + end,
                         [&](int a, int b) {
                             const float ca = info[static_cast<std::size_t>(a)].centroid[axis];
                             const float cb = info[static_cast<std::size_t>(b)].centroid[axis];
                             return ca == cb ? a < b : ca < cb;
                         });
        const int left = build(begin, middle);
        const int right = build(middle, end);
        nodes[static_cast<std::size_t>(index)].left = left;
        nodes[static_cast<std::size_t>(index)].right = right;
        return index;
    }
};

Tracer::Tracer(Scene scene) : impl_(std::make_unique<Impl>()) {
    validateCamera(scene.camera);
    if (!finite(scene.background) || scene.background.x < 0 || scene.background.y < 0 ||
        scene.background.z < 0) {
        throw std::invalid_argument("背景颜色必须为有限非负值");
    }
    if (scene.triangles.size() > static_cast<std::size_t>(std::numeric_limits<int>::max() / 2)) {
        throw std::invalid_argument("场景三角形数量过多");
    }
    for (const Material& material : scene.materials) {
        if (!finite(material.albedo) || !finite(material.emission) || material.albedo.x < 0 ||
            material.albedo.y < 0 || material.albedo.z < 0 || maxComponent(material.albedo) > 1 ||
            material.emission.x < 0 || material.emission.y < 0 || material.emission.z < 0 ||
            !std::isfinite(material.ior) || material.ior <= 0 ||
            (material.kind != MaterialKind::Diffuse && material.kind != MaterialKind::Mirror &&
             material.kind != MaterialKind::Glass)) {
            throw std::invalid_argument(
                "材质反照率必须在 [0,1] 内，自发光必须非负，折射率必须为正数");
        }
    }
    impl_->scene = std::move(scene);
    impl_->info.reserve(impl_->scene.triangles.size());
    for (std::size_t i = 0; i < impl_->scene.triangles.size(); ++i) {
        const Triangle& triangle = impl_->scene.triangles[i];
        if (triangle.material < 0 ||
            static_cast<std::size_t>(triangle.material) >= impl_->scene.materials.size()) {
            throw std::invalid_argument("三角形引用了不存在的材质");
        }
        impl_->info.push_back(makeInfo(triangle));
        if (maxComponent(
                impl_->scene.materials[static_cast<std::size_t>(triangle.material)].emission) > 0) {
            impl_->lights.push_back(static_cast<int>(i));
            impl_->lightArea += impl_->info.back().area;
            impl_->lightCdf.push_back(impl_->lightArea);
        }
    }
    impl_->order.resize(impl_->scene.triangles.size());
    std::iota(impl_->order.begin(), impl_->order.end(), 0);
    impl_->nodes.reserve(impl_->scene.triangles.size() * 2);
    if (!impl_->order.empty()) {
        impl_->build(0, static_cast<int>(impl_->order.size()));
    }
}

Tracer::~Tracer() = default;

const Scene& Tracer::scene() const {
    return impl_->scene;
}

size_t Tracer::nodeCount() const {
    return impl_->nodes.size();
}

Hit Tracer::intersect(const Ray& ray, bool useBvh, RenderStats& stats, float tMin,
                      float tMax) const {
    return intersect(ray, useBvh, stats, tMin, tMax, nullptr);
}

Hit Tracer::intersect(const Ray& ray, bool useBvh, RenderStats& stats, float tMin, float tMax,
                      const std::atomic<bool>* cancel) const {
    if (!finite(ray.origin) || !finite(ray.direction) ||
        (ray.direction.x == 0 && ray.direction.y == 0 && ray.direction.z == 0) ||
        !std::isfinite(tMin) || std::isnan(tMax) || tMin < 0 || tMax < tMin) {
        throw std::invalid_argument("射线或求交区间无效");
    }
    ++stats.rays;
    Hit closest;
    closest.t = tMax;
    const auto testTriangle = [&](int index) {
        ++stats.triangleTests;
        float distance = 0;
        const Triangle& triangle = impl_->scene.triangles[static_cast<std::size_t>(index)];
        if (triangleIntersection(triangle, ray, tMin, closest.t, distance) &&
            (!closest.found || distance < closest.t ||
             (distance == closest.t && index < closest.triangle))) {
            closest.found = true;
            closest.t = distance;
            closest.point = ray.origin + ray.direction * distance;
            closest.normal = impl_->info[static_cast<std::size_t>(index)].normal;
            closest.triangle = index;
            closest.material = triangle.material;
        }
    };
    if (!useBvh) {
        const auto count = impl_->scene.triangles.size();
        constexpr std::size_t chunk = 256;
        for (std::size_t first = 0; first < count; first += chunk) {
            if (cancel && cancel->load(std::memory_order_relaxed)) {
                throw SampleCancelled{};
            }
            const auto end = std::min(first + chunk, count);
            for (std::size_t i = first; i < end; ++i) {
                testTriangle(static_cast<int>(i));
            }
        }
    } else if (!impl_->nodes.empty()) {
        // 按中位数划分的 BVH 深度约为 log2(N)，遍历时使用固定栈，避免为每条光线动态分配内存。
        struct Pending {
            int index;
            float entry;
        };

        Pending stack[64];
        int size = 0;
        float entry = 0;
        ++stats.boxTests;
        if (impl_->nodes[0].bounds.intersects(ray, tMin, closest.t, entry)) {
            stack[size++] = {0, entry};
        }
        while (size != 0) {
            const Pending pending = stack[--size];
            if (pending.entry > closest.t) {
                continue;
            }
            const auto& node = impl_->nodes[static_cast<std::size_t>(pending.index)];
            if (node.count != 0) {
                for (int i = 0; i < node.count; ++i) {
                    testTriangle(impl_->order[static_cast<std::size_t>(node.start + i)]);
                }
            } else {
                float leftEntry = 0, rightEntry = 0;
                stats.boxTests += 2;
                const bool left =
                    impl_->nodes[static_cast<std::size_t>(node.left)].bounds.intersects(
                        ray, tMin, closest.t, leftEntry);
                const bool right =
                    impl_->nodes[static_cast<std::size_t>(node.right)].bounds.intersects(
                        ray, tMin, closest.t, rightEntry);
                if (left && right) {
                    // 先访问近子树，更早缩短 tMax，远子树就能被剪枝。
                    if (leftEntry < rightEntry) {
                        stack[size++] = {node.right, rightEntry};
                        stack[size++] = {node.left, leftEntry};
                    } else {
                        stack[size++] = {node.left, leftEntry};
                        stack[size++] = {node.right, rightEntry};
                    }
                } else if (left) {
                    stack[size++] = {node.left, leftEntry};
                } else if (right) {
                    stack[size++] = {node.right, rightEntry};
                }
            }
        }
    }
    return closest;
}

Vec3 Tracer::radiance(Ray ray, Rng& rng, const RenderSettings& settings, RenderStats& stats) const {
    return radiance(ray, rng, settings, stats, nullptr);
}

Vec3 Tracer::radiance(Ray ray, Rng& rng, const RenderSettings& settings, RenderStats& stats,
                      const std::atomic<bool>* cancel) const {
    validateSettings(settings);
    if (!finite(ray.origin)) {
        throw std::invalid_argument("路径起点必须为有限数");
    }
    ray.direction = normalized(ray.direction);
    Vec3 result, throughput{1};
    bool previousSpecular = true;
    for (int bounce = 0; bounce < settings.maxDepth; ++bounce) {
        const Hit hit = intersect(ray, settings.useBvh, stats, rayEpsilon, 1e30f, cancel);
        if (!hit.found) {
            result += throughput * impl_->scene.background;
            break;
        }
        const Material& material = impl_->scene.materials[static_cast<std::size_t>(hit.material)];
        const bool front = dot(ray.direction, hit.normal) < 0;
        const Vec3 normal = front ? hit.normal : -hit.normal;
        // NEE 已估计漫反射之后直接碰灯的路径。只在初次或镜面事件后
        // 累加命中发光项，避免同一直接光路径被两种采样重复估计。
        if (front && (!settings.useNee || previousSpecular)) {
            result += throughput * material.emission;
        }
        if (maxComponent(material.albedo) <= 0) {
            break;
        }
        if (material.kind == MaterialKind::Diffuse && settings.useNee && !impl_->lights.empty() &&
            bounce + 1 < settings.maxDepth) {
            const double choice = static_cast<double>(rng.uniform()) * impl_->lightArea;
            const auto selected =
                std::upper_bound(impl_->lightCdf.begin(), impl_->lightCdf.end(), choice);
            const auto slot = static_cast<std::size_t>(selected - impl_->lightCdf.begin());
            const int lightId = impl_->lights[std::min(slot, impl_->lights.size() - 1)];
            const Triangle& light = impl_->scene.triangles[static_cast<std::size_t>(lightId)];
            const float root = std::sqrt(rng.uniform());
            const float second = rng.uniform();
            const Vec3 lightPoint =
                light.a * (1 - root) + light.b * (root * (1 - second)) + light.c * (root * second);
            const Vec3 delta = lightPoint - hit.point;
            const float distanceSquared = dot(delta, delta);
            if (distanceSquared > rayEpsilon * rayEpsilon && std::isfinite(distanceSquared)) {
                const float distance = std::sqrt(distanceSquared);
                const Vec3 direction = delta / distance;
                const float surfaceCosine = std::max(0.0f, dot(normal, direction));
                const float lightCosine = std::max(
                    0.0f, dot(impl_->info[static_cast<std::size_t>(lightId)].normal, -direction));
                if (surfaceCosine > 0 && lightCosine > 0) {
                    const Vec3 origin = offsetPoint(hit.point, hit.normal, direction);
                    const Vec3 shadowDelta = lightPoint - origin;
                    const float shadowDistance = length(shadowDelta);
                    if (shadowDistance > 2 * rayEpsilon &&
                        !intersect({origin, shadowDelta / shadowDistance}, settings.useBvh, stats,
                                   rayEpsilon, shadowDistance - rayEpsilon, cancel)
                             .found) {
                        const Vec3 emission =
                            impl_->scene.materials[static_cast<std::size_t>(light.material)]
                                .emission;
                        // 面积采样 p_A=1/总灯面积；几何项 cosθ cosθ_light / r²。
                        const double weight = static_cast<double>(surfaceCosine) * lightCosine *
                                              impl_->lightArea /
                                              (static_cast<double>(pi) * distanceSquared);
                        result +=
                            throughput * material.albedo * emission * static_cast<float>(weight);
                    }
                }
            }
        }
        // maxDepth 统计访问表面数。NEE 连接的光源也是下一个表面，故最后
        // 一个表面只读自发光，不做 NEE 或继续散射，保持开/关 NEE 的截断一致。
        if (bounce + 1 == settings.maxDepth) {
            break;
        }
        Vec3 outgoing;
        if (material.kind == MaterialKind::Diffuse) {
            outgoing = cosineHemisphere(normal, rng);
            // 朗伯漫反射的 f=albedo/π，余弦采样的概率密度 p=cosθ/π，因此权重 f*cosθ/p 恰好等于反照率。
            throughput = throughput * material.albedo;
            previousSpecular = false;
        } else if (material.kind == MaterialKind::Mirror) {
            outgoing = normalized(reflected(ray.direction, normal));
            throughput = throughput * material.albedo;
            previousSpecular = true;
        } else {
            const float eta = front ? 1.0f / material.ior : material.ior;
            Vec3 transmission;
            const bool canTransmit = refracted(ray.direction, normal, eta, transmission);
            const float cosine = std::clamp(-dot(ray.direction, normal), 0.0f, 1.0f);
            const float ratio = (1 - material.ior) / (1 + material.ior);
            const float r0 = ratio * ratio;
            // 等折射率两侧不存在光学边界；Schlick 的掠射项在此特例中应为零。
            const float fresnel =
                material.ior == 1.0f ? 0.0f : r0 + (1 - r0) * std::pow(1 - cosine, 5.0f);
            if (!canTransmit || rng.uniform() < fresnel) {
                outgoing = normalized(reflected(ray.direction, normal));
                throughput = throughput * material.albedo;
            } else {
                outgoing = transmission;
                // 按 Fresnel 概率选分支后权重抵消；辐亮度透射另含 (n_i/n_t)²。
                throughput = throughput * material.albedo * (eta * eta);
            }
            previousSpecular = true;
        }
        if (settings.useRr && bounce >= 2) {
            const float survival = std::clamp(maxComponent(throughput), 0.05f, 0.95f);
            if (rng.uniform() >= survival) {
                break;
            }
            throughput = throughput / survival;  // 存活路径必须补偿概率，不能无故变暗。
        }
        if (!finite(throughput)) {
            throw std::runtime_error("路径权重溢出，请检查材质参数");
        }
        ray = {offsetPoint(hit.point, hit.normal, outgoing), outgoing};
    }
    return result;
}

bool Tracer::renderSample(uint32_t sampleIndex, const RenderSettings& settings,
                          std::vector<Vec3>& output, RenderStats& stats,
                          const std::atomic<bool>* cancel,
                          std::atomic<uint64_t>* completedPixels) const {
    validateSettings(settings);
    const auto start = std::chrono::steady_clock::now();
    output.assign(
        static_cast<std::size_t>(settings.width) * static_cast<std::size_t>(settings.height),
        Vec3{});
    unsigned workers = settings.threads == 0 ? std::max(1U, std::thread::hardware_concurrency())
                                             : static_cast<unsigned>(settings.threads);
    workers = std::min(workers, static_cast<unsigned>(settings.height));
    workers = std::min(workers, 256U);
    std::vector<RenderStats> local(workers);
    std::vector<std::exception_ptr> errors(workers);
    std::atomic<bool> failed{false};
    const auto stopped = [&] {
        return failed.load(std::memory_order_relaxed) ||
               (cancel && cancel->load(std::memory_order_relaxed));
    };
    const auto worker = [&](unsigned id) noexcept {
        try {
            for (int y = static_cast<int>(id); y < settings.height;
                 y += static_cast<int>(workers)) {
                if (stopped()) {
                    return;
                }
                for (int x = 0; x < settings.width; ++x) {
                    if (stopped()) {
                        return;
                    }
                    const auto index =
                        static_cast<std::size_t>(y) * static_cast<std::size_t>(settings.width) +
                        static_cast<std::size_t>(x);
                    // 种子只由全局 seed、像素、样本编号决定；线程调度不影响任何随机数。
                    const uint64_t seed = mixSeed(
                        settings.seed ^ mixSeed(static_cast<uint64_t>(index)) ^
                        mixSeed(static_cast<uint64_t>(sampleIndex) + 0x123456789abcdef0ULL));
                    Rng rng(seed);
                    const float px = static_cast<float>(x) + rng.uniform();
                    const float py = static_cast<float>(y) + rng.uniform();
                    output[index] = radiance(
                        impl_->scene.camera.generate(px, py, settings.width, settings.height), rng,
                        settings, local[id], cancel);
                    // 分段上报，低速场景也能在一整行完成前看到进度。
                    constexpr int pixelBatch = 32;
                    if (completedPixels && ((x + 1) % pixelBatch == 0 || x + 1 == settings.width)) {
                        completedPixels->fetch_add(x % pixelBatch + 1, std::memory_order_relaxed);
                    }
                }
            }
        } catch (const SampleCancelled&) {
            return;
        } catch (...) {
            errors[id] = std::current_exception();
            failed.store(true, std::memory_order_relaxed);
        }
    };
    if (workers == 1) {
        worker(0);
    } else {
        impl_->workers.run(workers, worker);
    }
    for (const auto& part : local) {
        stats += part;
    }
    stats.seconds +=
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    for (const auto& error : errors) {
        if (error) {
            std::rethrow_exception(error);
        }
    }
    return !stopped();
}

std::vector<uint8_t> displayRgb(const std::vector<Vec3>& sum, uint32_t samples, float exposure) {
    if (!std::isfinite(exposure)) {
        throw std::invalid_argument("曝光值必须为有限数");
    }
    if (sum.size() > std::numeric_limits<std::size_t>::max() / 3) {
        throw std::invalid_argument("显示图像尺寸过大");
    }
    std::vector<uint8_t> output(sum.size() * 3, 0);
    if (samples == 0) {
        return output;
    }
    const double scale = std::exp2(static_cast<double>(exposure)) / samples;
    for (std::size_t i = 0; i < sum.size(); ++i) {
        if (!finite(sum[i])) {
            throw std::invalid_argument("显示图像包含非有限辐亮度");
        }
        for (int channel = 0; channel < 3; ++channel) {
            const double linear = std::max(0.0, static_cast<double>(sum[i][channel]));
            const double value = linear == 0 ? 0 : linear * scale;
            const float mapped =
                std::isinf(value) ? 1.0f : static_cast<float>(value / (1.0 + value));
            const float encoded = std::clamp(srgb(mapped), 0.0f, 1.0f);
            output[i * 3 + static_cast<std::size_t>(channel)] =
                static_cast<uint8_t>(std::lround(encoded * 255));
        }
    }
    return output;
}

}  // 命名空间 lumen
