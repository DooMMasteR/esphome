#include <gtest/gtest.h>

#include <algorithm>
#include <initializer_list>
#include <memory>
#include <vector>

#include "../common.h"
#include "esphome/components/epaper_spi/epaper_spi_jd79660.h"

namespace esphome::epaper_spi::testing {
namespace {

/// Reaches the protected EPaperBase members of the final EPaperJD79660 driver through member
/// pointers, like EPaperBaseAccess in test_fill_marks_drawn.cpp. Never instantiated.
class JD79660Access : public EPaperBase {
 public:
  static void install(EPaperBase &display, spi::SPIDelegate *delegate, GPIOPin *dc, GPIOPin *reset,
                      uint8_t full_update_every) {
    (display.*&JD79660Access::delegate_) = delegate;
    display.set_dc_pin(dc);
    display.set_reset_pin(reset);
    display.set_full_update_every(full_update_every);
    display.set_auto_clear(false);
    EXPECT_TRUE((display.*&JD79660Access::init_buffer_)(display.*&JD79660Access::buffer_length_));
    (display.*&JD79660Access::reset_bounds_)();
  }

  static void set_state(EPaperBase &display, EPaperState state) { (display.*&JD79660Access::state_) = state; }
  static EPaperState state(const EPaperBase &display) { return display.*&JD79660Access::state_; }
  static void step(EPaperBase &display) { (display.*&JD79660Access::process_state_)(); }
  static void set_dirty(EPaperBase &display, uint16_t x_low, uint16_t y_low, uint16_t x_high, uint16_t y_high) {
    (display.*&JD79660Access::x_low_) = x_low;
    (display.*&JD79660Access::y_low_) = y_low;
    (display.*&JD79660Access::x_high_) = x_high;
    (display.*&JD79660Access::y_high_) = y_high;
  }
  static split_buffer::SplitBuffer &buffer(EPaperBase &display) { return display.*&JD79660Access::buffer_; }
  static uint8_t update_count(const EPaperBase &display) { return display.*&JD79660Access::update_count_; }
};

/// A JD79660 driven through its state machine step by step, with the bus recorded.
class TestableJD79660 {
 public:
  TestableJD79660(uint16_t width, uint16_t height, bool partial_window)
      : display_(std::make_unique<EPaperJD79660>("test", width, height, nullptr, 0, nullptr, 0, partial_window)) {}

  void install(spi::SPIDelegate *delegate, uint8_t full_update_every) {
    JD79660Access::install(*display_, delegate, &dc_, &reset_pin_, full_update_every);
  }

  /// Fill the frame buffer with byte i -> i, so expected window slices stay unambiguous.
  void set_linear_frame() {
    auto &buffer = JD79660Access::buffer(*display_);
    for (size_t i = 0; i < buffer.size(); i++)
      buffer[i] = (uint8_t) i;
  }

  /// Change one byte so the next update's frame hash differs and the base does not skip the refresh.
  void set_byte(size_t index, uint8_t value) { JD79660Access::buffer(*display_)[index] = value; }

  void set_dirty(uint16_t x_low, uint16_t y_low, uint16_t x_high, uint16_t y_high) {
    JD79660Access::set_dirty(*display_, x_low, y_low, x_high, y_high);
  }

  void request_full_update() { display_->request_full_update(); }

  /// Run the UPDATE state with the frame already drawn; true if the update goes on to send the frame.
  bool run_update_state() {
    JD79660Access::set_state(*display_, EPaperState::UPDATE);
    JD79660Access::step(*display_);
    return JD79660Access::state(*display_) == EPaperState::RESET;
  }

  /// Run an update from the drawn frame through to idle; false if the update was skipped.
  bool run_update() {
    const bool pushed = run_update_state();
    while (JD79660Access::state(*display_) != EPaperState::IDLE)
      JD79660Access::step(*display_);
    return pushed;
  }

  /// Run an update and count the steps spent in TRANSFER_DATA (a chunked push yields more than once).
  int run_update_counting_transfer_steps() {
    EXPECT_TRUE(run_update_state()) << "update was skipped";
    int steps = 0;
    while (JD79660Access::state(*display_) != EPaperState::IDLE) {
      if (JD79660Access::state(*display_) == EPaperState::TRANSFER_DATA)
        steps++;
      JD79660Access::step(*display_);
    }
    return steps;
  }

  uint8_t update_count() const { return JD79660Access::update_count(*display_); }

  RecordingPin dc_;
  RecordingPin reset_pin_;

 private:
  std::unique_ptr<EPaperJD79660> display_;
};

/// The frame buffer filled with byte i -> i, as set_linear_frame() leaves it.
std::vector<uint8_t> linear_frame(size_t length) {
  std::vector<uint8_t> frame(length);
  for (size_t i = 0; i < length; i++)
    frame[i] = (uint8_t) i;
  return frame;
}

/// Without the window flag, every push is the whole frame in order: 0x10 then the full buffer,
/// and no 0x83 ever reaches the bus, even with partial updates cycling.
TEST(EPaperJD79660Transfer, FullFrameUnchangedWhenWindowDisabled) {
  TestableJD79660 display(16, 4, false);
  RecordingDelegate bus(&display.dc_);
  display.install(&bus, 5);

  display.set_linear_frame();
  display.set_dirty(0, 0, 16, 4);
  EXPECT_TRUE(display.run_update());

  EXPECT_EQ(std::count(bus.commands.begin(), bus.commands.end(), 0x83), 0) << "window register sent without opt-in";
  EXPECT_EQ(bus.data[0x10], linear_frame(16));
}

/// The first update of a window-capable model arms nothing: a full-screen R83H with PMODE=0
/// precedes the full-frame 0x10.
TEST(EPaperJD79660Transfer, FirstFullUpdateResetsWindowToFullScreen) {
  TestableJD79660 display(16, 4, true);
  RecordingDelegate bus(&display.dc_);
  display.install(&bus, 5);

  display.set_linear_frame();
  display.set_dirty(0, 0, 16, 4);
  EXPECT_TRUE(display.run_update());

  // Full screen on 16x4: HRST=0, HRED=15 -> D7:D2 = 15&0xFC = 0x0C in byte 4; VRST=0, VRED=3.
  EXPECT_EQ(bus.data[0x83], (std::vector<uint8_t>{0x00, 0x00, 0x00, 0x0C, 0x00, 0x00, 0x00, 0x03, 0x00}));
  EXPECT_EQ(bus.data[0x10], linear_frame(16));
  EXPECT_EQ(display.update_count(), 1);
}

/// A partial update streams only the dirty rectangle, rounded to the IC's granularities:
/// R83H carries the window with PMODE=1, and 0x10 carries just those rows and columns.
TEST(EPaperJD79660Transfer, WindowedPartialSendsOnlyDirtyRows) {
  TestableJD79660 display(16, 4, true);
  RecordingDelegate bus(&display.dc_);
  display.install(&bus, 5);

  display.set_linear_frame();
  display.set_dirty(0, 0, 16, 4);
  EXPECT_TRUE(display.run_update());
  bus.clear();

  // Dirty pixels x 4..11, y 1..2: window x 4..11 (2 bytes), rows 1..2 -> buffer bytes 5,6,9,10.
  // R83H: HRST=4 -> D7:D2 = 4&0xFC = 0x04; HRED=11 -> 11&0xFC = 0x08; VRST=1, VRED=2; PMODE=1.
  display.set_byte(0, 0xFF);  // outside the window; only makes the frame hash differ
  display.set_dirty(4, 1, 12, 3);
  EXPECT_TRUE(display.run_update());

  EXPECT_EQ(bus.data[0x83], (std::vector<uint8_t>{0x00, 0x04, 0x00, 0x08, 0x00, 0x01, 0x00, 0x02, 0x01}));
  EXPECT_EQ(bus.data[0x10], (std::vector<uint8_t>{0x05, 0x06, 0x09, 0x0A}));

  const auto window_it = std::find(bus.commands.begin(), bus.commands.end(), 0x83);
  const auto transfer_it = std::find(bus.commands.begin(), bus.commands.end(), 0x10);
  ASSERT_NE(window_it, bus.commands.end());
  ASSERT_NE(transfer_it, bus.commands.end());
  EXPECT_LT(window_it, transfer_it) << "window register must precede the transfer";
}

/// A pushed windowed frame does not leave the window armed: the next full update resets R83H to
/// the full screen with PMODE=0 before sending the whole frame again.
TEST(EPaperJD79660Transfer, FullFrameAfterWindowedResetsWindow) {
  TestableJD79660 display(16, 4, true);
  RecordingDelegate bus(&display.dc_);
  display.install(&bus, 5);

  display.set_linear_frame();
  display.set_dirty(0, 0, 16, 4);
  EXPECT_TRUE(display.run_update());
  display.set_byte(0, 0xFF);  // outside the window; only makes the frame hash differ
  display.set_dirty(4, 1, 12, 3);
  EXPECT_TRUE(display.run_update());
  bus.clear();

  display.request_full_update();
  EXPECT_TRUE(display.run_update());

  // Full screen on 16x4: HRST=0, HRED=15 -> D7:D2 = 15&0xFC = 0x0C in byte 4; VRST=0, VRED=3.
  EXPECT_EQ(bus.data[0x83], (std::vector<uint8_t>{0x00, 0x00, 0x00, 0x0C, 0x00, 0x00, 0x00, 0x03, 0x00}));
  std::vector<uint8_t> expected_full = linear_frame(16);
  expected_full[0] = 0xFF;  // the byte changed before the windowed update
  EXPECT_EQ(bus.data[0x10], expected_full);
  EXPECT_EQ(display.update_count(), 1);
}

/// A chunked windowed push resumes where it left off: the resumed display sends the same bytes
/// in the same order as one that never yields, just across more TRANSFER_DATA steps.
TEST(EPaperJD79660Transfer, ResumedWindowedPushMatches) {
  TestableJD79660 whole(128, 20, true);
  RecordingDelegate bus_whole(&whole.dc_);
  whole.install(&bus_whole, 5);

  TestableJD79660 yielding(128, 20, true);
  RecordingDelegate bus_yielding(&yielding.dc_, MAX_TRANSFER_TIME + 1);
  yielding.install(&bus_yielding, 5);

  whole.set_linear_frame();
  yielding.set_linear_frame();
  whole.set_dirty(0, 0, 128, 20);
  yielding.set_dirty(0, 0, 128, 20);
  EXPECT_TRUE(whole.run_update());
  EXPECT_TRUE(yielding.run_update());
  bus_whole.clear();
  bus_yielding.clear();

  // Dirty rows 4..11 across the full width: 8 rows x 32 bytes, two 128-byte chunks.
  // R83H: HRED=127 -> D7:D2 = 127&0xFC = 0x7C; VRST=4, VRED=11; PMODE=1.
  whole.set_byte(0, 0xFF);  // outside the window; only makes the frame hash differ
  whole.set_dirty(0, 4, 128, 12);
  EXPECT_TRUE(whole.run_update());
  yielding.set_byte(0, 0xFF);
  yielding.set_dirty(0, 4, 128, 12);
  const int steps = yielding.run_update_counting_transfer_steps();

  EXPECT_GT(steps, 1) << "yielding push did not resume across steps";
  EXPECT_EQ(bus_yielding.commands, bus_whole.commands);
  EXPECT_EQ(bus_yielding.data, bus_whole.data);
  EXPECT_EQ(bus_yielding.data[0x83], (std::vector<uint8_t>{0x00, 0x00, 0x00, 0x7C, 0x00, 0x04, 0x00, 0x0B, 0x01}));
  const std::vector<uint8_t> frame = linear_frame(128 * 20);
  const std::vector<uint8_t> expected(frame.begin() + 4 * 32, frame.begin() + 12 * 32);
  EXPECT_EQ(bus_yielding.data[0x10], expected);
}

/// full_update_every=1 never cycles a partial update, so a window-capable model still sends
/// nothing but full frames there.
TEST(EPaperJD79660Transfer, WindowNotUsedWithFullUpdateEveryOne) {
  TestableJD79660 display(16, 4, true);
  RecordingDelegate bus(&display.dc_);
  display.install(&bus, 1);

  display.set_linear_frame();
  display.set_dirty(0, 0, 16, 4);
  EXPECT_TRUE(display.run_update());
  bus.clear();

  display.set_dirty(4, 1, 12, 3);
  EXPECT_TRUE(display.run_update());

  EXPECT_EQ(std::count(bus.commands.begin(), bus.commands.end(), 0x83), 0) << "window sent without partial updates";
  EXPECT_EQ(bus.data[0x10], linear_frame(16));
}

}  // namespace
}  // namespace esphome::epaper_spi::testing
