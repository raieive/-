#pragma once
#include <cerrno>
#include <climits>
#include <cstdlib>
#include <cstring>

// 有界命令解析：拒絕溢位、額外參數、小數及格式錯誤。
inline bool parse_jog(const char* text, int& channel, int& speed, unsigned& duration) {
  if (std::strncmp(text, "jog ", 4) != 0) return false;
  const char* cursor = text + 4;
  long values[3]{};
  for (long& value : values) {
    while (*cursor == ' ') ++cursor;
    if (!*cursor) return false;
    errno = 0;
    char* end = nullptr;
    value = std::strtol(cursor, &end, 10);
    if (errno == ERANGE || end == cursor || (*end != ' ' && *end != '\0')) return false;
    cursor = end;
  }
  while (*cursor == ' ') ++cursor;
  if (*cursor || values[0] < 1 || values[0] > 4 || values[1] < -1000 ||
      values[1] > 1000 || values[2] <= 0 || values[2] > INT_MAX) return false;
  channel = static_cast<int>(values[0]);
  speed = static_cast<int>(values[1]);
  duration = static_cast<unsigned>(values[2]);
  return true;
}
