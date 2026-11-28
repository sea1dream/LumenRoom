#include "lumen/scene.hpp"

#include <algorithm>
#include <bit>
#include <fstream>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <utility>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif

namespace lumen {
namespace {

constexpr float halfSide = 2.5f;            // 三个房间在 X、Z 方向的半边长
constexpr float shortBoxHeight = 1.14f;     // 康奈尔房间左前方矮箱的高度
constexpr float galleryBallRadius = 0.78f;  // 玻璃展厅左侧可编辑球的半径
constexpr float galleryStandHeight = 0.2f;  // 玻璃展厅左球底座的高度
constexpr float stressBallRadius = 0.58f;   // 压力场景中央可编辑大球的半径

void validate(const RoomConfig& c) {
    const auto color = [](Vec3 v) {
        return finite(v) && v.x >= 0 && v.y >= 0 && v.z >= 0 && v.x <= 1 &&
               v.y <= 1 && v.z <= 1;
    };
    if (c.preset < 0 || c.preset > 2 || !color(c.wallColor) ||
        !color(c.objectColor) || static_cast<int>(c.objectMaterial) < 0 ||
        static_cast<int>(c.objectMaterial) > 2) {
        throw std::invalid_argument("场景预设、主体材质或 RGB 颜色无效");
    }
    if (!std::isfinite(c.lightPower) || c.lightPower < 0 ||
        c.lightPower > 100 || !std::isfinite(c.lightSize) ||
        c.lightSize < 0.1f || c.lightSize > 3.0f || !std::isfinite(c.lightX) ||
        !std::isfinite(c.lightY) || !std::isfinite(c.lightZ) ||
        c.lightY < lightHeightRange.minY || c.lightY > lightHeightRange.maxY ||
        std::abs(c.lightX) + c.lightSize / 2 > 2.45f ||
        std::abs(c.lightZ) + c.lightSize / 2 > 2.45f) {
        throw std::invalid_argument("光源强度、尺寸或位置超出房间允许范围");
    }
    if (!std::isfinite(c.objectX) || !std::isfinite(c.objectZ) ||
        std::abs(c.objectX) > 1.55f || std::abs(c.objectZ) > 1.55f) {
        throw std::invalid_argument(
            "主体的 X、Z 坐标必须在 [-1.55, 1.55] 范围内");
    }
    const auto heights = objectHeightRange(c.preset);
    if (!std::isfinite(c.objectY) || c.objectY < heights.minY ||
        c.objectY > heights.maxY) {
        throw std::invalid_argument(
            "主体的 Y 坐标超出范围，请将主体放在地板或展台以上、天花板以下");
    }
    if (!hasRoomCameraDirection(c.camera)) {
        throw std::invalid_argument(
            "相机位置和观察目标必须是有限坐标，两点间距至少为 0.0001");
    }
    if (!std::isfinite(c.camera.poleYaw) || !std::isfinite(c.camera.fov) ||
        c.camera.fov < 10 || c.camera.fov > 120) {
        throw std::invalid_argument(
            "相机朝向必须为有限数，视场角须在 10 至 120 度之间");
    }
    for (int i = 0; i < 3; ++i) {
        if (std::abs(c.camera.position[i]) > 1000 ||
            std::abs(c.camera.target[i]) > 1000) {
            throw std::invalid_argument(
                "相机位置和观察目标的各坐标分量必须在 [-1000, 1000] 范围内");
        }
    }
}

void quad(Scene& scene, Vec3 a, Vec3 b, Vec3 c, Vec3 d, int material) {
    // a、b、c、d 沿边缘依次排列。对角线 a–c 将四边形分成两个共用材质的三角形。
    scene.triangles.push_back({a, b, c, material});
    scene.triangles.push_back({a, c, d, material});
}

void box(Scene& scene, Vec3 center, Vec3 size, float angle, int material) {
    // center 是箱体中心，size 是沿局部 X、Y、Z 的宽、高、深，angle 是绕 Y
    // 轴旋转的弧度。
    const Vec3 h = size / 2;
    const auto p = [&](float x, float y, float z) {
        return center + Vec3{x * std::cos(angle) + z * std::sin(angle), y,
                             -x * std::sin(angle) + z * std::cos(angle)};
    };
    quad(scene, p(-h.x, -h.y, h.z), p(h.x, -h.y, h.z), p(h.x, h.y, h.z),
         p(-h.x, h.y, h.z),
         material);  // 前面（局部 +Z）
    quad(scene, p(h.x, -h.y, -h.z), p(-h.x, -h.y, -h.z), p(-h.x, h.y, -h.z),
         p(h.x, h.y, -h.z),
         material);  // 后面（局部 -Z）
    quad(scene, p(h.x, -h.y, h.z), p(h.x, -h.y, -h.z), p(h.x, h.y, -h.z),
         p(h.x, h.y, h.z),
         material);  // 右面（局部 +X）
    quad(scene, p(-h.x, -h.y, -h.z), p(-h.x, -h.y, h.z), p(-h.x, h.y, h.z),
         p(-h.x, h.y, -h.z),
         material);  // 左面（局部 -X）
    quad(scene, p(-h.x, h.y, h.z), p(h.x, h.y, h.z), p(h.x, h.y, -h.z),
         p(-h.x, h.y, -h.z),
         material);  // 顶面（局部 +Y）
    quad(scene, p(-h.x, -h.y, -h.z), p(h.x, -h.y, -h.z), p(h.x, -h.y, h.z),
         p(-h.x, -h.y, h.z),
         material);  // 底面（局部 -Y）
}

void sphere(Scene& scene, Vec3 center, float radius, int latitudes,
            int longitudes, int material) {
    // center、radius 指定球心和半径。latitudes、longitudes
    // 控制纬向、经向的分段数。
    const auto point = [&](int row, int column) {
        const float theta =
            pi * static_cast<float>(row) / static_cast<float>(latitudes);
        const float phi = 2 * pi * static_cast<float>(column % longitudes) /
                          static_cast<float>(longitudes);
        return center + radius * Vec3{std::sin(theta) * std::cos(phi),
                                      std::cos(theta),
                                      std::sin(theta) * std::sin(phi)};
    };
    const auto triangle = [&](Vec3 a, Vec3 b, Vec3 c) {
        if (dot(cross(b - a, c - a), (a + b + c) / 3 - center) < 0) {
            std::swap(b, c);
        }
        scene.triangles.push_back({a, b, c, material});
    };
    const Vec3 north = center + Vec3{0, radius, 0};
    const Vec3 south = center - Vec3{0, radius, 0};
    for (int col = 0; col < longitudes; ++col) {
        triangle(north, point(1, col), point(1, col + 1));
        triangle(south, point(latitudes - 1, col + 1),
                 point(latitudes - 1, col));
        for (int row = 1; row < latitudes - 1; ++row) {
            triangle(point(row, col), point(row + 1, col),
                     point(row + 1, col + 1));
            triangle(point(row, col), point(row + 1, col + 1),
                     point(row, col + 1));
        }
    }
}

void parentDirectory(const std::filesystem::path& path) {
    if (!path.parent_path().empty()) {
        std::filesystem::create_directories(path.parent_path());
    }
}

std::size_t imageSize(int width, int height) {
    if (width <= 0 || height <= 0 || width > 16384 || height > 16384) {
        throw std::invalid_argument(
            "图像的宽度和高度必须在 1 至 16384 像素之间");
    }
    return static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
}

}  // namespace

HeightRange objectHeightRange(int preset) {
    switch (preset) {
        case 0:
            return {shortBoxHeight / 2, ceilingY - shortBoxHeight / 2};
        case 1:
            return {galleryStandHeight + galleryBallRadius,
                    ceilingY - galleryBallRadius};
        case 2:
            return {stressBallRadius, ceilingY - stressBallRadius};
        default:
            throw std::invalid_argument("未知的主体位置预设");
    }
}

RoomConfig presetConfig(int preset) {
    RoomConfig result;  // 康奈尔房间采用 RoomConfig 的默认值。
    result.preset = preset;
    if (preset == 1) {  // 玻璃展厅的默认主体、墙色和灯光
        result.objectMaterial = MaterialKind::Glass;
        result.objectColor = Vec3{0.97f, 0.99f, 1.0f};
        result.wallColor = Vec3{0.17f, 0.46f, 0.57f};
        result.lightPower = 15;
        result.objectX = -0.85f;
        result.objectY = 0.98f;
        result.objectZ = 0.55f;
    } else if (preset == 2) {  // 压力场景的默认主体、灯光和相机
        result.objectX = 0;
        result.objectY = 1.0f;
        result.objectZ = 0;
        result.lightSize = 2.0f;
        result.lightPower = 14;
        result.camera.position = Vec3{0, 2.2f, 7.2f};
        result.camera.target = Vec3{0, 0.9f, 0};
    }
    validate(result);
    return result;
}

bool hasRoomCameraDirection(const Camera& camera) {
    return finite(camera.position) && finite(camera.target) &&
           length(camera.target - camera.position) >= 1e-4f;
}

void navigateRoomCamera(Camera& camera, float& preferredDistance,
                        float yawDelta, float pitchDelta, float wheelSteps) {
    const float currentDistance = length(camera.position - camera.target);
    if (wheelSteps != 0) {
        // 已靠墙时，向前滚动应能立刻靠近目标。向后滚动仍可设置回到正面时的距离。
        const float from = wheelSteps > 0
                               ? std::min(currentDistance, preferredDistance)
                               : preferredDistance;
        preferredDistance =
            std::clamp(from * std::exp(-wheelSteps * 0.12f), 0.25f, 30.0f);
    }

    Camera next = camera;
    next.orbit(yawDelta, pitchDelta);
    const Vec3 direction = normalized(next.position - next.target);
    const Vec3 target = next.target;
    float distance = std::max(0.25f, preferredDistance);
    constexpr Vec3 lower{-halfSide, 0, -halfSide},
        upper{halfSide, ceilingY, halfSide};
    if (std::abs(target.x) <= halfSide && target.y >= 0 &&
        target.y <= ceilingY && std::abs(target.z) <= halfSide) {
        // 将侧墙、地板和天花板的内侧范围延伸到正面开口外，经过开口边缘时距离也连续。
        // 沿正 Z 方向没有前墙，默认正面视角可自由拉远。
        constexpr float clearance = 0.06f;
        for (int axis = 0; axis < 3; ++axis) {
            const float component = direction[axis];
            if (component == 0 || (axis == 2 && component > 0)) {
                continue;
            }
            const float gap = component > 0 ? upper[axis] - target[axis]
                                            : target[axis] - lower[axis];
            const float inset = std::min(clearance, gap * 0.5f);
            distance = std::min(distance, (gap - inset) / std::abs(component));
        }
    }
    // 目标恰在墙面上时，朝墙外的方向没有容纳相机的空间，保留上一个有效视角。
    if (distance >= 2e-4f) {
        next.position = target + direction * distance;
        camera = next;
    }
}

Scene buildRoom(const RoomConfig& config) {
    validate(config);
    Scene scene;
    scene.camera = config.camera;
    // 每行依次为反照率 RGB、自发光
    // RGB、材质类型和折射率。建模调用的最后一个参数是材质编号。
    // 地板、天花板、后墙、康奈尔高箱和部分阵列小球共用 0。
    // 要给其中一件单独配色，可在表尾添加材质，把这个物体的建模调用末项换成新编号。
    scene.materials = {
        {Vec3{0.76f}, {}, MaterialKind::Diffuse, 1.5f},  // 0 浅灰漫反射
        {Vec3{0.67f, 0.13f, 0.09f},
         {},
         MaterialKind::Diffuse,
         1.5f},  // 1 砖红漫反射，左墙
        {config.wallColor,
         {},
         MaterialKind::Diffuse,
         1.5f},  // 2 右墙漫反射，部分球共用
        {config.objectColor,
         {},
         config.objectMaterial,
         1.5f},  // 3 主体材质，随场景设置
        {Vec3{0.94f}, {}, MaterialKind::Mirror, 1.5f},  // 4 银色镜面，展厅右球
        {Vec3{0.98f, 0.99f, 1.0f},
         {},
         MaterialKind::Glass,
         1.5f},  // 5 预留玻璃，预设未引用
        {Vec3{0.92f, 0.68f, 0.30f},
         {},
         MaterialKind::Mirror,
         1.5f},  // 6 金色镜面，方块及部分球
        {Vec3{}, Vec3{config.lightPower}, MaterialKind::Diffuse,
         1.5f},  // 7 白色自发光，方形灯面
        {Vec3{0.12f, 0.14f, 0.17f}, {}, MaterialKind::Diffuse, 1.5f}
        // 8 深灰漫反射，展厅底座
    };

    // 三个场景共用这五个面。默认相机从 +Z 开口向里看，+X 向右，+Y 向上。
    quad(scene, {-halfSide, 0, -halfSide}, {-halfSide, 0, halfSide},
         {halfSide, 0, halfSide}, {halfSide, 0, -halfSide},
         0);  // 地板（Y = 0）
    quad(scene, {-halfSide, ceilingY, -halfSide},
         {halfSide, ceilingY, -halfSide}, {halfSide, ceilingY, halfSide},
         {-halfSide, ceilingY, halfSide}, 0);  // 天花板（+Y 侧）
    quad(scene, {-halfSide, 0, -halfSide}, {halfSide, 0, -halfSide},
         {halfSide, ceilingY, -halfSide}, {-halfSide, ceilingY, -halfSide},
         0);  // 后墙（-Z 侧）
    quad(scene, {-halfSide, 0, halfSide}, {-halfSide, 0, -halfSide},
         {-halfSide, ceilingY, -halfSide}, {-halfSide, ceilingY, halfSide},
         1);  // 左墙（-X 侧）
    quad(scene, {halfSide, 0, -halfSide}, {halfSide, 0, halfSide},
         {halfSide, ceilingY, halfSide}, {halfSide, ceilingY, -halfSide},
         2);  // 右墙（+X 侧）

    // 方形面积光源。X、Y、Z 是灯面中心，lightSize
    // 是边长，下面四个顶点的顺序使灯面朝下。
    const float x = config.lightX + 1, y = config.lightY, z = config.lightZ + 3,
                h = config.lightSize / 2;
    quad(scene, {x - h, y, z - h}, {x + h, y, z - h}, {x + h, y, z + h},
         {x - h, y, z + h}, 7);

    const Vec3 objectCenter{config.objectX, config.objectY,
                            config.objectZ};  // 界面的「主体位置」
    if (config.preset == 0) {                 // 康奈尔房间
        box(scene, objectCenter, {1.1f, shortBoxHeight, 1.1f}, -0.23f,
            3);  // 左前矮箱，可编辑主体
        box(scene, {0.85f, 1.1f, -0.75f}, {1.25f, 2.2f, 1.25f}, 0.26f,
            0);                       // 右后高箱，浅灰色
    } else if (config.preset == 1) {  // 玻璃展厅
        // 左球底座随球沿 X、Z 平移。调高球心 Y 时，底座仍贴地。
        box(scene, {config.objectX, galleryStandHeight / 2, config.objectZ},
            {1.65f, galleryStandHeight, 1.65f}, 0, 8);
        sphere(scene, objectCenter, galleryBallRadius, 28, 56,
               3);  // 左侧可编辑球，默认玻璃
        box(scene, {0.95f, 0.15f, -0.5f}, {1.55f, 0.3f, 1.55f}, 0.1f,
            8);  // 右球的深灰底座
        sphere(scene, {0.95f, 1.05f, -0.5f}, 0.75f, 9, 18,
               4);  // 右侧银色镜球，表面可见面片
        box(scene, {0.7f, 0.36f, 1.4f}, {0.62f, 0.72f, 0.62f}, -0.25f,
            6);  // 右前方金色镜面方块
    } else {     // BVH 压力场景
        // 地面上 9×9 个封闭小球，共 32,076 个三角形。列沿 X 从左向右，行沿 Z
        // 从后向前。
        for (int row = 0; row < 9; ++row) {
            for (int col = 0; col < 9; ++col) {
                const float sx = -2.08f + 0.52f * static_cast<float>(col);
                const float sz = -2.08f + 0.52f * static_cast<float>(row);
                const float radius =
                    0.18f + 0.025f * static_cast<float>((row + col) % 3);
                // 行列之和为 7
                // 的倍数用金色（6）。其余球每隔三列用右墙色（2），剩下用浅灰（0）。
                const int material =
                    ((row + col) % 7 == 0) ? 6 : ((col % 3 == 0) ? 2 : 0);
                sphere(scene, {sx, radius, sz}, radius, 12, 18,
                       material);  // 球阵中的一颗贴地小球
            }
        }
        sphere(scene, objectCenter, stressBallRadius, 18, 36,
               3);  // 阵列中央的大球，可编辑主体
    }
    return scene;
}

RoomConfig loadConfig(const std::filesystem::path& path) {
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error(
            "无法打开场景配置文件，请先保存配置或检查文件是否存在");
    }
    RoomConfig config;
    int version = 0;
    std::istringstream lightPosition, objectPosition;
    const auto finishField = [](std::istream& fields, const std::string& key) {
        if (!fields) {
            throw std::invalid_argument("场景配置字段值无效：" + key);
        }
        std::string extra;
        if (fields >> extra) {
            throw std::invalid_argument("场景配置字段包含多余值：" + key);
        }
    };
    std::set<std::string> seen;
    std::string line;
    int lines = 0;
    while (std::getline(input, line)) {
        if (lines == 0 && line.starts_with("\xEF\xBB\xBF")) {
            line.erase(0, 3);
        }
        if (++lines > 64 || line.size() > 512) {
            throw std::invalid_argument("场景配置文件过大");
        }
        const auto comment = line.find('#');
        if (comment != std::string::npos) {
            line.resize(comment);
        }
        std::istringstream fields(line);
        std::string key;
        if (!(fields >> key)) {
            continue;
        }
        if (!seen.insert(key).second) {
            throw std::invalid_argument("场景配置中存在重复字段：" + key);
        }
        if (key == "version") {
            if (!(fields >> version) || (version != 1 && version != 2)) {
                throw std::invalid_argument("不支持此场景配置版本");
            }
        } else if (key == "preset") {
            fields >> config.preset;
        } else if (key == "wall_color") {
            fields >> config.wallColor.x >> config.wallColor.y >>
                config.wallColor.z;
        } else if (key == "object_color") {
            fields >> config.objectColor.x >> config.objectColor.y >>
                config.objectColor.z;
        } else if (key == "object_material") {
            int material = -1;
            fields >> material;
            config.objectMaterial = static_cast<MaterialKind>(material);
        } else if (key == "light_power") {
            fields >> config.lightPower;
        } else if (key == "light_position") {
            lightPosition = std::move(fields);
            continue;
        } else if (key == "light_size") {
            fields >> config.lightSize;
        } else if (key == "object_position") {
            objectPosition = std::move(fields);
            continue;
        } else if (key == "camera_position") {
            fields >> config.camera.position.x >> config.camera.position.y >>
                config.camera.position.z;
        } else if (key == "camera_target") {
            fields >> config.camera.target.x >> config.camera.target.y >>
                config.camera.target.z;
        } else if (key == "camera_fov") {
            fields >> config.camera.fov;
        } else if (key == "camera_pole_yaw") {
            fields >> config.camera.poleYaw;
        } else {
            throw std::invalid_argument("场景配置包含未知字段：" + key);
        }
        finishField(fields, key);
    }
    if (!input.eof()) {
        throw std::runtime_error("读取场景配置失败");
    }
    if (seen.size() - seen.count("camera_pole_yaw") != 12) {
        throw std::invalid_argument(
            "场景配置缺少必需字段，请检查全部 12 个字段");
    }
    // 版本和预设可以写在坐标之后。第一版只保存 X、Z，高度取该预设原有的值。
    if (version == 1) {
        config.objectY = presetConfig(config.preset).objectY;
    }
    const auto readPosition = [&](std::istream& fields, const char* key,
                                  float& x, float& y, float& z) {
        fields >> x;
        if (version == 2) {
            fields >> y;
        }
        fields >> z;
        finishField(fields, key);
    };
    readPosition(lightPosition, "light_position", config.lightX, config.lightY,
                 config.lightZ);
    readPosition(objectPosition, "object_position", config.objectX,
                 config.objectY, config.objectZ);
    validate(config);
    return config;
}

void saveConfig(const std::filesystem::path& path, const RoomConfig& c) {
    validate(c);
    parentDirectory(path);
    std::ofstream out(path);
    if (!out) {
        throw std::runtime_error("无法创建场景配置文件，请检查目录权限");
    }
    out << std::setprecision(std::numeric_limits<float>::max_digits10)
        << "# 房间材质编号：0 为漫反射，1 为镜面，2 为玻璃\nversion 2\npreset "
        << c.preset << "\nwall_color " << c.wallColor.x << ' ' << c.wallColor.y
        << ' ' << c.wallColor.z << "\nobject_color " << c.objectColor.x << ' '
        << c.objectColor.y << ' ' << c.objectColor.z << "\nobject_material "
        << static_cast<int>(c.objectMaterial) << "\nlight_power "
        << c.lightPower << "\nlight_position " << c.lightX << ' ' << c.lightY
        << ' ' << c.lightZ << "\nlight_size " << c.lightSize
        << "\nobject_position " << c.objectX << ' ' << c.objectY << ' '
        << c.objectZ << "\ncamera_position " << c.camera.position.x << ' '
        << c.camera.position.y << ' ' << c.camera.position.z
        << "\ncamera_target " << c.camera.target.x << ' ' << c.camera.target.y
        << ' ' << c.camera.target.z << "\ncamera_fov " << c.camera.fov << '\n';
    if (c.camera.position.x == c.camera.target.x &&
        c.camera.position.z == c.camera.target.z && c.camera.poleYaw != 0) {
        out << "camera_pole_yaw " << c.camera.poleYaw << '\n';
    }
    out.close();
    if (!out) {
        throw std::runtime_error("写入场景配置失败");
    }
}

void savePpm(const std::filesystem::path& path, const std::vector<uint8_t>& rgb,
             int width, int height) {
    if (rgb.size() != imageSize(width, height) * 3) {
        throw std::invalid_argument("PPM 图像像素数量不匹配");
    }
    parentDirectory(path);
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        throw std::runtime_error("无法创建 PPM 图片，请检查目录权限");
    }
    out << "P6\n" << width << ' ' << height << "\n255\n";
    out.write(reinterpret_cast<const char*>(rgb.data()),
              static_cast<std::streamsize>(rgb.size()));
    out.close();
    if (!out) {
        throw std::runtime_error("写入 PPM 图片失败");
    }
}

void savePfm(const std::filesystem::path& path, const std::vector<Vec3>& linear,
             int width, int height) {
    if (linear.size() != imageSize(width, height)) {
        throw std::invalid_argument("PFM 图像像素数量不匹配");
    }
    for (Vec3 pixel : linear) {
        if (!finite(pixel)) {
            throw std::invalid_argument("PFM 图像包含非有限辐亮度");
        }
    }
    parentDirectory(path);
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        throw std::runtime_error("无法创建 PFM 图像，请检查目录权限");
    }
    out << "PF\n"
        << width << ' ' << height << '\n'
        << (std::endian::native == std::endian::little ? "-1.0\n" : "1.0\n");
    static_assert(std::is_standard_layout_v<Vec3> &&
                  std::is_trivially_copyable_v<Vec3> && sizeof(float) == 4 &&
                  sizeof(Vec3) == 3 * sizeof(float));
    const auto rowBytes = static_cast<std::streamsize>(width * sizeof(Vec3));
    for (int y = height - 1; y >= 0; --y) {
        const Vec3* row = linear.data() + static_cast<std::size_t>(y) * width;
        out.write(reinterpret_cast<const char*>(row), rowBytes);
    }
    out.close();
    if (!out) {
        throw std::runtime_error("写入 PFM 图像失败");
    }
}

void publishOutputs(
    const std::vector<std::filesystem::path>& files,
    const std::function<void(const std::filesystem::path&)>& write) {
    namespace fs = std::filesystem;
    if (files.empty()) {
        throw std::invalid_argument("请至少指定一个输出文件");
    }
    auto staging = files.front();
    staging.replace_extension(".lumen-tmp");
    parentDirectory(staging);
    if (!fs::create_directory(staging)) {
        throw std::runtime_error(
            "另一项导出正在使用此文件，或上次中断的导出尚待恢复");
    }
    const auto backups = staging / "previous";
    std::size_t backedUp = 0;
    std::size_t installed = 0;
    try {
        fs::create_directory(backups);
        for (std::size_t i = 0; i < files.size(); ++i) {
            const auto status = fs::symlink_status(files[i]);
            if (files[i].parent_path() != files.front().parent_path() ||
                (fs::exists(status) && !fs::is_regular_file(status))) {
                throw std::invalid_argument("导出位置已有同名目录或特殊文件");
            }
            constexpr auto writable = fs::perms::owner_write |
                                      fs::perms::group_write |
                                      fs::perms::others_write;
            if (fs::exists(status) &&
                (status.permissions() & writable) == fs::perms::none) {
                throw std::runtime_error("已有导出文件为只读，无法替换");
            }
            for (std::size_t j = 0; j < i; ++j) {
                if (files[i] == files[j] ||
                    (fs::exists(status) && fs::exists(files[j]) &&
                     fs::equivalent(files[i], files[j]))) {
                    throw std::invalid_argument("多个导出路径指向同一文件");
                }
            }
        }
        write(staging);
        for (const auto& file : files) {
            if (!fs::is_regular_file(staging / file.filename())) {
                throw std::runtime_error("导出文件尚未写全，已取消保存");
            }
        }
        for (const auto& file : files) {
            if (fs::exists(file)) {
                fs::rename(file, backups / file.filename());
            }
            ++backedUp;
        }
        for (const auto& file : files) {
            fs::rename(staging / file.filename(), file);
            ++installed;
        }
    } catch (...) {
        // 只撤销已完成的移动操作。如果回滚也失败，则保留备份目录供恢复。
        try {
            while (installed > 0) {
                const auto& file = files[--installed];
                fs::rename(file, staging / file.filename());
            }
            while (backedUp > 0) {
                const auto& file = files[--backedUp];
                const auto backup = backups / file.filename();
                if (fs::exists(backup)) {
                    fs::rename(backup, file);
                }
            }
        } catch (const fs::filesystem_error&) {
            throw std::runtime_error(
                "恢复旧文件时发生错误，请检查同名 .lumen-tmp 目录中的 previous "
                "文件夹");
        }
        std::error_code ignored;
        fs::remove_all(staging, ignored);
        throw;
    }
    std::error_code ignored;
    fs::remove_all(staging, ignored);
}

std::filesystem::path projectRoot() {
    std::filesystem::path start;
#ifdef _WIN32
    std::vector<wchar_t> path(32768);
    const DWORD count = GetModuleFileNameW(nullptr, path.data(),
                                           static_cast<DWORD>(path.size()));
    if (count != 0 && count < path.size()) {
        start = std::filesystem::path(std::wstring(path.data(), count))
                    .parent_path();
    }
#endif
    if (start.empty()) {
        start = std::filesystem::current_path();
    }
    for (auto current = start; !current.empty();
         current = current.parent_path()) {
        if (std::filesystem::is_directory(current / L"scenes")) {
            return current;
        }
        if (current == current.parent_path()) {
            break;
        }
    }
    return start;
}

}  // namespace lumen
