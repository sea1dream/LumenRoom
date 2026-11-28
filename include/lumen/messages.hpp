#pragma once

#include <cstdio>
#include <string_view>

namespace lumen {
void writeTerminalText(std::FILE* stream, std::string_view text);
}  // 命名空间 lumen
