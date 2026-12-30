// Wi-Fi 一行請求解析的主機測試：
//   g++ -std=c++17 -Wall -Wextra -Ipico_motor_bench/pico_ble_status test/wifi_line/host_tests.cpp
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <string_view>

#include "wifi_line.h"

int main() {
  using wifi_line::field;
  // Python json.dumps 的格式（冒號與逗號後有空格），id 在最後。
  constexpr std::string_view read = R"({"op": "read", "char": "challenge", "id": 17})";
  assert(field(read, "op") == "read");
  assert(field(read, "char") == "challenge");
  assert(field(read, "id") == "17");
  assert(field(read, "hex").empty());
  // 緊湊格式、id 在前。
  constexpr std::string_view write = R"({"id":3,"op":"write","char":"control","hex":"0601aabb"})";
  assert(field(write, "op") == "write" && field(write, "hex") == "0601aabb" && field(write, "id") == "3");
  // 鍵名必須完整加引號；值裡出現鍵名不能誤判。
  assert(field(R"({"xop": "read"})", "op").empty());
  assert(field(R"({"char": "op", "op": "write"})", "op") == "write");
  assert(field(R"({"op": "rea)", "op").empty());  // 字串沒有結尾引號。
  assert(field(R"({"op")", "op").empty());

  uint8_t frame[3]{};
  assert(wifi_line::unhex("0aFf10", frame, 3) && frame[0] == 0x0a && frame[1] == 0xff && frame[2] == 0x10);
  assert(!wifi_line::unhex("0aff1", frame, 3) && !wifi_line::unhex("0aff1g", frame, 3));
  char text[7]{};
  assert(wifi_line::hex(frame, 3, text) == 6 && std::string_view(text, 6) == "0aff10");

  assert(wifi_line::same_ssid("\xe7\x9a\x84" "iPhone", "\xe7\x9a\x84" "iphone"));
  assert(!wifi_line::same_ssid("\xe7\x9a\x84" "iPhone", "\xe7\x9a\x85" "iPhone"));
  assert(!wifi_line::same_ssid("abc", "abcd"));
  std::puts("PASS: wifi line parsing, hex and hotspot name matching");
}
