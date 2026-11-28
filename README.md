# Lumen Room

交互式 CPU 路径追踪器。使用 C++20 和 CMake 构建，GUI 基于 GLFW、Dear ImGui 与 OpenGL。光线求交、路径积分和 BVH 在本项目源码中实现。

![康奈尔房间渲染结果](assets/cornell.png)

## 功能

- 康奈尔房间、玻璃展厅、BVH 压力场景三个预设
- 漫反射、理想镜面、玻璃、面积光源和直接光源采样
- 多线程渐进渲染，BVH 与逐三角形遍历对照
- 中文界面中调节主体材质、RGB、XYZ 位置、灯光、相机和采样设置
- 导出 PPM、PFM 图像和可重新加载的 `.room` 场景配置
- 以命令行渲染和运行基准测试

![三维位置控件](assets/gui-position-xyz.jpg)

## 构建与运行

Windows 上安装 Visual Studio 的 C++ 桌面开发组件及 CMake。在本目录运行 `build.cmd`，脚本会配置、编译 Release 程序并运行 CTest。构建后运行 `run.cmd` 打开界面。

```powershell
.\build.cmd
.\run.cmd
.\bin\LumenRoom.exe --help
.\bin\LumenRoom.exe --render --preset gallery --width 320 --height 240 --spp 32 --output output/gallery.ppm
```

也可在 Visual Studio 中打开此目录的 `CMakeLists.txt`。命令行版可通过 `-DLUMEN_BUILD_GUI=OFF` 构建。

`src/scene.cpp` 的材质表和各场景几何调用有中文注释，可直接定位墙、箱子、球和灯面。`scenes/` 包含三个预设配置及一个兼容旧格式的相机示例。

## 项目结构

- `include/lumen/` 与 `src/` 放置渲染核心、场景、GUI 和命令行源码
- `tests/` 放置核心与文件处理回归测试
- `third_party/` 放置 GLFW、Dear ImGui 及其许可证
- `assets/` 放置项目渲染图与界面截图

项目开发使用了 AI 辅助，包括需求分析、实现、调试、测试和文档整理。外部库遵循 `third_party/glfw/LICENSE.md`、`third_party/imgui/LICENSE.txt` 和 `docs/licenses/ProggyClean-MIT.txt` 中的许可证。
