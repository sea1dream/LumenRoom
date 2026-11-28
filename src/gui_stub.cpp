#include <stdexcept>

namespace lumen {
int runGui() {
    throw std::runtime_error("此版本仅支持命令行。请运行 LumenRoom --help 查看渲染用法。");
}
}  // 命名空间 lumen
