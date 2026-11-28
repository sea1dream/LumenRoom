#include "lumen/messages.hpp"

#include <string>

#ifdef _WIN32
#define NOMINMAX
#include <io.h>
#include <windows.h>
#endif

namespace lumen {
void writeTerminalText(std::FILE* stream, std::string_view text) {
#ifdef _WIN32
    const int fd = _fileno(stream);
    const HANDLE handle =
        fd >= 0 ? reinterpret_cast<HANDLE>(_get_osfhandle(fd)) : INVALID_HANDLE_VALUE;
    DWORD mode = 0;
    if (GetConsoleMode(handle, &mode)) {
        // 直接向控制台写入宽字符，避免修改同一终端中其他进程的代码页。
        std::string lines;
        lines.reserve(text.size());
        for (const char byte : text) {
            if (byte == '\n' && (lines.empty() || lines.back() != '\r')) {
                lines += '\r';
            }
            lines += byte;
        }
        std::wstring wide(lines.size(), L'\0');
        const int capacity = static_cast<int>(lines.size());
        const int size =
            MultiByteToWideChar(CP_UTF8, 0, lines.data(), capacity, wide.data(), capacity);
        int offset = 0;
        while (offset < size) {
            DWORD written = 0;
            if (!WriteConsoleW(handle, wide.data() + offset, static_cast<DWORD>(size - offset),
                               &written, nullptr) ||
                written == 0) {
                break;
            }
            offset += static_cast<int>(written);
        }
        if (offset != 0) {
            return;
        }
    }
#endif
    // 重定向到文件或管道时写 UTF-8，便于脚本读取。
    std::fwrite(text.data(), 1, text.size(), stream);
}
}  // 命名空间 lumen
