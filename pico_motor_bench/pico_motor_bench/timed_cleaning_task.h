#pragma once

// ToF＋時間 Z 字清潔任務（2026-12-21）。
// 不使用編碼器與 IMU：轉 90° 與換行前進都以實測的固定時間控制，前方 GP13 ToF 判斷是否到邊，
// 左右 ToF（選用）協助決定第一次往哪一側轉。機器人可以放在黑板任何位置、朝任一行的方向出發。
//
// 第一趟（往一側推進）：
//   直行清洗，前方 ≤ 250 mm 為一行結束 → 第一次轉 90° → 停穩重測
//     淨空 → 換行前進 shift_ms（約一個車寬；途中前方 ≤ 250 mm 提早結束）
//           → 同方向第二次轉 90° → 停穩重測 → 淨空則清下一行，下次到邊改向另一側轉
//     仍 ≤ 250 mm → 這一側已清到邊，進入第二趟
//   第一次到邊時方向未定：左右 ToF 都有讀值就轉向空間較大的一側；
//   沒有讀值則先右轉，右側擋住就掉頭 180° 改走左側；兩側都擋住則停車等待「繼續」。
// 第二趟（清出發點的另一側）：
//   掉頭 180° → 沿邊緣直行回程（不噴水），到另一端邊緣停下
//   → 轉入該行（遠離側邊的方向）→ 依相同 Z 字一路清到另一端邊緣後完成。
//   不計算行數：第二趟會經過第一趟清過的區域，直到第一次轉彎後前方到邊為止。
// 轉彎為差速原地轉向（左右履帶反向）。21 × 21 cm 機身轉動時四角半徑約 148 mm，
// 車頭前緣在中心前 105 mm，前方 250 mm 停車時轉向約有 207 mm 餘裕，可容納前後擦布突出。
// segment_ms > 0：每行直行滿 segment_ms 也視為一行結束（只清洗部分寬度時使用）。
// planned：最多清洗的行數（1～64），兩趟合計。
// 到邊流程每個動作之間停 1 秒（2026-12-27，方便現場觀察）：
//   直行到邊 → 停 1 秒 → 轉 90° → 停 1 秒重測 → 換行 → 停 1 秒 → 轉 90° → 停 1 秒重測 → 直行。
//   回程到邊與掉頭也一樣。轉彎與換行的計時從停頓結束後才開始。
// 噴水（2026-12-30）：只在馬達確定在動時噴。每段移動（直行、轉向、換行、回程）一開始就噴，
//   開 2 秒、關 2 秒循環；停頓、停車時關泵，下一段移動重新從「開」開始。網頁另有噴水總開關（op 21）。
//
// BLE 指令沿用原編號（auto_ble.cpp 不需修改）：
//   15 set_turn90  → turn90_ms（左右轉 90° 共用；掉頭 180° 為兩倍）
//   16 set_turn180 → shift_ms（換行前進時間；原本的左轉 180° 時間已不使用）

#include <cstdint>
#include "ble_cleaning_task.h"

namespace cleaner {

struct TimedCleaningConfig {
  uint32_t segment_ms = 0;  // 每行直行時間上限；0 = 直行到前方 ToF 觸發。
  uint32_t turn90_ms = 0;   // 原地轉 90° 所需時間（左右共用），實測。
  uint32_t shift_ms = 0;    // 兩次轉彎之間換行前進的時間，實測（目標約一個車寬）。
  bool valid() const { return turn90_ms && shift_ms; }
};

class TimedCleaningTask {
 public:
  static constexpr unsigned max_segments = BleCleaningTask::max_segments;
  static constexpr uint16_t trigger_mm = 250;            // 前方 ≤ 250 mm 視為到邊（2026-12-21 由 200 改為 120；2026-12-25 實測 120 太近，改為 180；2026-12-28 改為 250）。
  static constexpr uint32_t pause_ms = 1000;            // 到邊流程每個動作之間停車觀察的時間。
  static constexpr uint32_t settle_ms = pause_ms;       // 轉彎後停車重測（≥ 240 ms 讓 ToF 更新）。
  static constexpr uint32_t straight_limit_ms = 180000;  // 單行或回程超過 3 分鐘視為異常。

  TimedCleaningConfig config{};

  // calibrated 由呼叫端傳入「時間參數已設定」；lanes 為最多清洗行數。
  // front／back／left／right：出發時的四向距離，0 代表未啟用或沒有讀值。
  // 起點貼著邊框（2026-12-21）：
  //   前方 > 250 mm：直接直行清洗。左或右貼邊時，第一行沿著邊框清，到邊時自動轉向空間較大的一側。
  //   前方 ≤ 250 mm（車頭頂著邊框）：先原地轉向，找到前方淨空的方向才開始直行：
  //     後方淨空 → 掉頭 180°；否則左右有讀值 → 轉向較大且淨空的一側 90°；
  //     都沒有可用讀值 → 依序試轉 90°，每轉一次停穩重測，最多轉 3 次（270°）仍擋住則停車等待「繼續」。
  bool start(unsigned lanes, bool calibrated, uint64_t now, unsigned front = 0, unsigned back = 0,
             unsigned left = 0, unsigned right = 0) {
    if (!calibrated || !config.valid() || lanes == 0 || lanes > max_segments) return false;
    const auto saved = config;
    *this = TimedCleaningTask{};
    config = saved;
    planned = lanes;
    if (!front || front > trigger_mm) {
      enter(BleCleaningPhase::straight, now);
      return true;
    }
    using Phase = BleCleaningPhase;
    if (back > trigger_mm) {
      search_right_ = true;
      search_quarters_ = 2;
      turn(Phase::around, Purpose::start_search, now);
    } else if (left && right && (left > trigger_mm || right > trigger_mm)) {
      search_right_ = right >= left;
      search_quarters_ = 1;
      turn(search_right_ ? Phase::right : Phase::left, Purpose::start_search, now);
    } else {
      search_right_ = true;
      search_quarters_ = 1;
      turn(Phase::right, Purpose::start_search, now);
    }
    return true;
  }

  // front_mm：前方距離，0 代表沒有可用讀值（呼叫端應先處理通訊故障）。
  // left_mm／right_mm：左右距離，0 代表未啟用或沒有讀值（只用於第一次選擇轉向）。
  // stopped：馬達板已確認停止寫入。
  BleCleaningMotion step(uint64_t now, unsigned front_mm, unsigned left_mm, unsigned right_mm,
                         bool stopped) {
    using Phase = BleCleaningPhase;
    using Motion = BleCleaningMotion;
    if (hold_) {  // 動作前停 1 秒，計時從停頓結束後開始。
      if (now - since_ < pause_ms) return Motion::stop;
      hold_ = false;
      since_ = now;
    }
    const auto elapsed = now - since_;
    switch (phase) {
      case Phase::straight: {
        if (!front_mm || elapsed >= straight_limit_ms) break;
        const bool lane_end = front_mm <= trigger_mm || (config.segment_ms && elapsed >= config.segment_ms);
        if (!lane_end) return Motion::forward;
        ++completed;
        if (completed >= planned) {
          enter(Phase::complete, now);
          return Motion::stop;
        }
        if (!direction_known_ && left_mm && right_mm) {
          if (left_mm <= trigger_mm && right_mm <= trigger_mm) {
            enter(Phase::blocked, now);  // 前、左、右都太近。
            return Motion::stop;
          }
          turn_right_ = right_mm >= left_mm;  // 轉向空間較大的一側。
        }
        turn(turn_right_ ? Phase::right : Phase::left, Purpose::first, now, true);
        return Motion::stop;
      }
      case Phase::right:
      case Phase::left:
      case Phase::second_right:
      case Phase::second_left:
      case Phase::around: {
        const uint32_t duration = phase == Phase::around ? 2 * config.turn90_ms : config.turn90_ms;
        if (elapsed >= duration) {
          enter(phase == Phase::right ? Phase::check_right : phase == Phase::left ? Phase::check_left :
                phase == Phase::around ? Phase::check_around : Phase::check_second, now);
          return Motion::stop;
        }
        return phase == Phase::right || phase == Phase::second_right || phase == Phase::around ?
            Motion::right : Motion::left;
      }
      case Phase::check_right:
      case Phase::check_left:
      case Phase::check_second:
      case Phase::check_around:
        if (elapsed < settle_ms) return Motion::stop;
        if (!stopped || !front_mm) break;
        decide(front_mm > trigger_mm, now);
        return Motion::stop;
      case Phase::shift:
        if (!front_mm) break;
        if (front_mm <= trigger_mm || elapsed >= config.shift_ms) {
          turn(turn_right_ ? Phase::second_right : Phase::second_left, Purpose::second, now, true);
          return Motion::stop;
        }
        return Motion::forward;
      case Phase::transit:
        if (!front_mm || elapsed >= straight_limit_ms) break;
        if (front_mm > trigger_mm) return Motion::forward;
        start_second_sweep(now);
        return Motion::stop;
      default:
        return Motion::stop;
    }
    phase = Phase::fault;
    return Motion::stop;
  }

  // 與 BleCleaningTask 相同簽名；distance 不使用。
  bool resume(uint64_t now, double, unsigned front_mm, bool stopped) {
    if (phase != BleCleaningPhase::blocked || !front_mm || front_mm <= trigger_mm || !stopped)
      return false;
    enter(BleCleaningPhase::straight, now);
    return true;
  }

  // driving：馬達本週期已確定寫入行駛輸出。從這段移動開始算，開 2 秒、關 2 秒；
  // driving = false（停頓、停車）時關泵，並讓下一段移動重新從「開」開始。
  bool pump(uint64_t now, bool driving) {
    if (!driving) {
      driving_ = false;
      return false;
    }
    if (!driving_) {
      driving_ = true;
      driving_since_ = now;
    }
    return (now - driving_since_) % 4000 < 2000;
  }

  // 供測試與診斷。
  bool next_turn_right() const { return turn_right_; }
  unsigned sweep() const { return sweep_; }

  BleCleaningPhase phase = BleCleaningPhase::idle;
  unsigned planned = 0;
  unsigned completed = 0;  // 已完成的行數（兩趟合計）。

 private:
  enum class Purpose : uint8_t { first, try_opposite, second, reverse, enter_row, start_search };

  void enter(BleCleaningPhase next, uint64_t now) {
    phase = next;
    since_ = now;
    hold_ = false;
  }

  // pause：從行進中直接轉彎時先停 pause_ms（轉彎後的重測已含停頓，不再重複）。
  void turn(BleCleaningPhase next, Purpose purpose, uint64_t now, bool pause = false) {
    purpose_ = purpose;
    enter(next, now);
    hold_ = pause;
  }

  // 轉彎停穩後依前方是否淨空決定下一步。
  void decide(bool clear, uint64_t now) {
    using Phase = BleCleaningPhase;
    switch (purpose_) {
      case Purpose::first:
        if (clear) {
          direction_known_ = true;
          enter(Phase::shift, now);
        } else if (!direction_known_) {
          turn_right_ = !turn_right_;  // 掉頭 180° 後等於往另一側轉。
          turn(Phase::around, Purpose::try_opposite, now);
        } else if (sweep_ == 0) {
          turn(Phase::around, Purpose::reverse, now);  // 這一側已清到邊。
        } else {
          enter(Phase::complete, now);
        }
        break;
      case Purpose::try_opposite:
        if (clear) {
          direction_known_ = true;
          enter(Phase::shift, now);
        } else {
          enter(Phase::blocked, now);
        }
        break;
      case Purpose::second:
        turn_right_ = !turn_right_;  // 下一行到邊時改向另一側轉。
        enter(clear ? Phase::straight : Phase::blocked, now);
        break;
      case Purpose::reverse:
        enter(clear ? Phase::transit : Phase::complete, now);  // 另一側沒有空間時直接完成。
        break;
      case Purpose::enter_row:
        enter(clear ? Phase::straight : Phase::blocked, now);
        break;
      case Purpose::start_search:
        if (clear) {
          enter(Phase::straight, now);
        } else if (search_quarters_ < 3) {
          ++search_quarters_;  // 同方向再轉 90° 試下一個方向。
          turn(search_right_ ? Phase::right : Phase::left, Purpose::start_search, now);
        } else {
          enter(Phase::blocked, now);  // 四個方向都太近。
        }
        break;
    }
  }

  // 回程到另一端邊緣：轉入該行開始第二趟，一路清到邊緣為止（不計算行數）。
  void start_second_sweep(uint64_t now) {
    using Phase = BleCleaningPhase;
    sweep_ = 1;
    // 到邊時往 turn_right_ 側轉，側邊在另一側；掉頭後側邊換邊，因此轉入行要往 !turn_right_ 側。
    // 第二趟第一次到邊的轉向與轉入方向相同，Z 字才會朝出發行推進。
    turn_right_ = !turn_right_;
    turn(turn_right_ ? Phase::second_right : Phase::second_left, Purpose::enter_row, now, true);
  }

  Purpose purpose_ = Purpose::first;
  bool direction_known_ = false;  // 第一趟的推進方向是否已確定。
  bool turn_right_ = true;        // 下一次到邊的第一次轉向。
  unsigned sweep_ = 0;            // 0 = 第一趟，1 = 第二趟。
  bool search_right_ = true;      // 出發轉向尋找淨空方向時的轉向。
  unsigned search_quarters_ = 0;  // 出發轉向已轉的 90° 次數。
  bool hold_ = false;             // 目前階段開始前的停頓尚未結束。
  uint64_t since_ = 0;
  bool driving_ = false;           // 噴水週期：上一週期馬達是否在動。
  uint64_t driving_since_ = 0;
};

}  // namespace cleaner
