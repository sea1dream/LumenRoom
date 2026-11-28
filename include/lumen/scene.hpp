#pragma once
#include <filesystem>
#include <functional>
#include <string>

#include "lumen/core.hpp"

namespace lumen {
struct HeightRange {
    float minY, maxY;
};

inline constexpr float ceilingY = 4.0f;
inline constexpr HeightRange lightHeightRange{0.02f, ceilingY - 0.02f};

struct RoomConfig {
    int preset = 0;  // 0 表示康奈尔房间，1 表示玻璃展厅，2 表示 BVH 压力场景。
    Vec3 wallColor{0.18f, 0.52f, 0.63f};
    Vec3 objectColor{0.82f, 0.46f, 0.18f};
    MaterialKind objectMaterial = MaterialKind::Diffuse;
    float lightPower = 12, lightX = 0, lightY = lightHeightRange.maxY, lightZ = 0, lightSize = 1.3f;
    float objectX = -0.75f, objectY = 0.57f, objectZ = 0;
    Camera camera;
};

RoomConfig presetConfig(int preset);
HeightRange objectHeightRange(int preset);
bool hasRoomCameraDirection(const Camera& camera);
// 预览图的环绕和滚轮操作共用墙面限位。preferredDistance 记录用户想要的观察距离。
void navigateRoomCamera(Camera& camera, float& preferredDistance, float yawDelta, float pitchDelta,
                        float wheelSteps);
Scene buildRoom(const RoomConfig& config);
RoomConfig loadConfig(const std::filesystem::path& path);
void saveConfig(const std::filesystem::path& path, const RoomConfig& config);
void savePpm(const std::filesystem::path& path, const std::vector<uint8_t>& rgb, int width,
             int height);
void savePfm(const std::filesystem::path& path, const std::vector<Vec3>& linear, int width,
             int height);
// 写入回调先在暂存目录生成各文件，随后将这一组文件发布到同一输出目录。
void publishOutputs(const std::vector<std::filesystem::path>& files,
                    const std::function<void(const std::filesystem::path&)>& write);
std::filesystem::path projectRoot();
int runCli(int argc, char** argv);  // 仅在 argc > 1 时调用，处理 --help、--render 和 --benchmark。
int runGui();
}  // 命名空间 lumen
