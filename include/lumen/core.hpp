#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

namespace lumen {
constexpr float pi = 3.14159265358979323846f;

struct Vec3 {
    float x = 0, y = 0, z = 0;
    constexpr Vec3() = default;

    constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {
    }

    explicit constexpr Vec3(float a) : x(a), y(a), z(a) {
    }

    float& operator[](int i) {
        return i == 0 ? x : (i == 1 ? y : z);
    }

    float operator[](int i) const {
        return i == 0 ? x : (i == 1 ? y : z);
    }

    Vec3& operator+=(Vec3 b) {
        x += b.x;
        y += b.y;
        z += b.z;
        return *this;
    }
};

inline Vec3 operator+(Vec3 a, Vec3 b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Vec3 operator-(Vec3 a, Vec3 b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Vec3 operator-(Vec3 a) {
    return {-a.x, -a.y, -a.z};
}

inline Vec3 operator*(Vec3 a, Vec3 b) {
    return {a.x * b.x, a.y * b.y, a.z * b.z};
}

inline Vec3 operator*(Vec3 a, float b) {
    return {a.x * b, a.y * b, a.z * b};
}

inline Vec3 operator*(float b, Vec3 a) {
    return a * b;
}

inline Vec3 operator/(Vec3 a, float b) {
    return a * (1 / b);
}

inline float dot(Vec3 a, Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

inline float length(Vec3 a) {
    return std::sqrt(dot(a, a));
}

Vec3 normalized(Vec3 a);
bool finite(Vec3 a);
float maxComponent(Vec3 a);
Vec3 reflected(Vec3 incoming, Vec3 normal);
bool refracted(Vec3 incoming, Vec3 facingNormal, float eta, Vec3& outgoing);

class Rng {
public:
    explicit Rng(uint64_t seed);
    float uniform();  // 返回值严格落在 [0,1) 内，工作线程数不会改变随机序列。
private:
    uint64_t state_;
};

Vec3 cosineHemisphere(Vec3 normal, Rng& rng);

struct Ray {
    Vec3 origin;
    Vec3 direction;
};

struct Triangle {
    Vec3 a, b, c;
    int material = 0;
};
enum class MaterialKind { Diffuse = 0, Mirror = 1, Glass = 2 };

struct Material {
    Vec3 albedo{0.75f};
    Vec3 emission{};
    MaterialKind kind = MaterialKind::Diffuse;
    float ior = 1.5f;
};

struct Camera {
    Vec3 position{0, 1.5f, 6.5f};
    Vec3 target{0, 1.3f, 0};
    float fov = 42;
    // 绕世界坐标系 Y 轴的方位角，单位为弧度。相机位于极点时，还需这个角度来确定画面朝向。
    float poleYaw = 0;
    void orbit(float yawDelta, float pitchDelta);
    Ray generate(float pixelX, float pixelY, int width, int height) const;
};

struct Scene {
    std::vector<Material> materials;
    std::vector<Triangle> triangles;
    Camera camera;
    Vec3 background{};
};

struct Hit {
    bool found = false;
    float t = 1e30f;
    Vec3 point{}, normal{};  // normal 是原始几何法线，命中背面时也保留原方向。
    int triangle = -1, material = -1;
};

struct RenderSettings {
    int width = 560, height = 420;
    int maxDepth = 12, threads = 0;
    uint64_t seed = 42;
    bool useBvh = true, useNee = true, useRr = true;
};

struct RenderStats {
    uint64_t rays = 0, triangleTests = 0, boxTests = 0;
    double seconds = 0;

    RenderStats& operator+=(const RenderStats& b) {
        rays += b.rays;
        triangleTests += b.triangleTests;
        boxTests += b.boxTests;
        seconds += b.seconds;
        return *this;
    }
};

class Tracer {
public:
    explicit Tracer(Scene scene);
    ~Tracer();
    Tracer(const Tracer&) = delete;
    Tracer& operator=(const Tracer&) = delete;
    const Scene& scene() const;
    size_t nodeCount() const;
    Hit intersect(const Ray& ray, bool useBvh, RenderStats& stats, float tMin = 1e-4f,
                  float tMax = 1e30f) const;
    Vec3 radiance(Ray ray, Rng& rng, const RenderSettings& settings, RenderStats& stats) const;
    // 取消时返回 false。可选计数器分段累加已算完的像素，不代表整幅样本已发布。
    bool renderSample(uint32_t sampleIndex, const RenderSettings& settings,
                      std::vector<Vec3>& output, RenderStats& stats,
                      const std::atomic<bool>* cancel = nullptr,
                      std::atomic<uint64_t>* completedPixels = nullptr) const;

private:
    Hit intersect(const Ray& ray, bool useBvh, RenderStats& stats, float tMin, float tMax,
                  const std::atomic<bool>* cancel) const;
    Vec3 radiance(Ray ray, Rng& rng, const RenderSettings& settings, RenderStats& stats,
                  const std::atomic<bool>* cancel) const;
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

std::vector<uint8_t> displayRgb(const std::vector<Vec3>& sum, uint32_t samples, float exposure = 0);
}  // 命名空间 lumen
