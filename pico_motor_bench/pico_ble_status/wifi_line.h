#pragma once
// Wi-Fi 閘道的一行 JSON 請求解析（與 ros2/sim/fake-pico.mjs 同一格式）：
//   {"op": "read", "char": "challenge"|"status"|"calibration", "id": 1}
//   {"op": "write", "char": "control", "hex": "<18 位元組>", "id": 2}
// 只取出需要的欄位，不是通用 JSON 解析器。純函式，可在電腦上測試。

#include <cstddef>
#include <cstdint>
#include <string_view>

namespace wifi_line {

// 取出 "key": "字串" 或 "key": 數字 的值；找不到或格式不符回傳空字串。
inline std::string_view field(std::string_view line, std::string_view key) {
  for (std::size_t at = 0; (at = line.find(key, at)) != std::string_view::npos; at += key.size()) {
    if (at == 0 || line[at - 1] != '"' || at + key.size() >= line.size() ||
        line[at + key.size()] != '"') continue;
    std::size_t i = at + key.size() + 1;
    while (i < line.size() && line[i] == ' ') ++i;
    if (i >= line.size() || line[i] != ':') continue;
    ++i;
    while (i < line.size() && line[i] == ' ') ++i;
    if (i >= line.size()) return {};
    if (line[i] == '"') {
      const std::size_t end = line.find('"', i + 1);
      return end == std::string_view::npos ? std::string_view{} : line.substr(i + 1, end - i - 1);
    }
    std::size_t end = i;
    while (end < line.size() && line[end] >= '0' && line[end] <= '9') ++end;
    return line.substr(i, end - i);
  }
  return {};
}

// 十六進位字串轉位元組，長度必須剛好是 size * 2。
inline bool unhex(std::string_view text, uint8_t* out, std::size_t size) {
  if (text.size() != size * 2) return false;
  for (std::size_t i = 0; i < text.size(); ++i) {
    const char c = text[i];
    const int v = c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 :
        c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1;
    if (v < 0) return false;
    if (i % 2 == 0) out[i / 2] = static_cast<uint8_t>(v << 4);
    else out[i / 2] = static_cast<uint8_t>(out[i / 2] | v);
  }
  return true;
}

// 位元組轉小寫十六進位，不加結尾 0；回傳寫入的字元數。
inline std::size_t hex(const uint8_t* data, std::size_t size, char* out) {
  constexpr char digits[] = "0123456789abcdef";
  for (std::size_t i = 0; i < size; ++i) {
    out[2 * i] = digits[data[i] >> 4];
    out[2 * i + 1] = digits[data[i] & 15];
  }
  return size * 2;
}

// 熱點名稱比對：ASCII 不分大小寫（iPhone 熱點名稱常是「…的iPhone」），其他位元組須相同。
inline bool same_ssid(std::string_view a, std::string_view b) {
  if (a.size() != b.size()) return false;
  for (std::size_t i = 0; i < a.size(); ++i) {
    auto lower = [](char c) { return c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c; };
    if (lower(a[i]) != lower(b[i])) return false;
  }
  return true;
}

}  // namespace wifi_line
