#include <exception>
#include <string>
#include <vector>

#include "lumen/messages.hpp"
#include "lumen/scene.hpp"
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif

int applicationMain(int argc, char** argv) {
    try {
        return argc > 1 ? lumen::runCli(argc, argv) : lumen::runGui();
    } catch (const std::exception& e) {
        lumen::writeTerminalText(stderr, std::string("错误：") + e.what() + '\n');
        return 1;
    }
}
#ifdef _WIN32
// Windows 的窄字符命令行参数依赖系统代码页。这里用宽字符入口读取 UTF-16 参数，
// 再显式转为 UTF-8，使中文场景路径和输出路径在不同系统代码页下都能使用。
int wmain(int argc, wchar_t** argv) {
    std::vector<std::string> utf8;
    std::vector<char*> arguments;
    utf8.reserve(argc);
    for (int i = 0; i < argc; ++i) {
        const int bytes = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, argv[i], -1, nullptr,
                                              0, nullptr, nullptr);
        if (bytes <= 0) {
            lumen::writeTerminalText(stderr, "命令行参数包含无效的 Unicode 字符。\n");
            return 1;
        }
        std::string text(static_cast<size_t>(bytes), '\0');
        WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, argv[i], -1, text.data(), bytes, nullptr,
                            nullptr);
        text.pop_back();
        utf8.push_back(std::move(text));
    }
    for (auto& text : utf8) {
        arguments.push_back(text.data());
    }
    return applicationMain(argc, arguments.data());
}
#else
int main(int argc, char** argv) {
    return applicationMain(argc, argv);
}
#endif
