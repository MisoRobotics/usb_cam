#include <gtest/gtest.h>

#include <string>
#include <vector>

#include <usb_cam/v4l_param_utils.h>

using usb_cam::nearestValidV4lValue;
using usb_cam::parseV4l2CtlRange;
using usb_cam::parseV4l2CtlValue;
using usb_cam::V4lControlRange;
using usb_cam::setV4lParameterVerified;

TEST(ParseV4l2CtlValue, ReadsRequestedControl) {
  int value = 0;
  ASSERT_TRUE(parseV4l2CtlValue("exposure_time_absolute: 35\n",
                                "exposure_time_absolute", value));
  EXPECT_EQ(35, value);
}

TEST(ParseV4l2CtlValue, PicksTheMatchingLineAmongSeveral) {
  const std::string out = "auto_exposure: 1\n"
                          "exposure_time_absolute: 35\n"
                          "gain: 125\n";
  int value = 0;
  ASSERT_TRUE(parseV4l2CtlValue(out, "gain", value));
  EXPECT_EQ(125, value);
  ASSERT_TRUE(parseV4l2CtlValue(out, "auto_exposure", value));
  EXPECT_EQ(1, value);
}

TEST(ParseV4l2CtlValue, DoesNotMatchAControlThatOnlySharesAPrefix) {
  int value = 0;
  EXPECT_FALSE(parseV4l2CtlValue("gain_automatic: 1\n", "gain", value));
}

TEST(ParseV4l2CtlValue, RejectsErrorsAndNonIntegers) {
  int value = 7;
  EXPECT_FALSE(parseV4l2CtlValue(
      "VIDIOC_G_EXT_CTRLS: failed: Protocol error\n", "gain", value));
  EXPECT_FALSE(parseV4l2CtlValue("gain: abc\n", "gain", value));
  EXPECT_FALSE(parseV4l2CtlValue("", "gain", value));
  EXPECT_EQ(7, value);
}

TEST(ParseV4l2CtlValue, AcceptsNegativeValuesAndTrailingWhitespace) {
  int value = 0;
  ASSERT_TRUE(parseV4l2CtlValue("  brightness: -5 \r\n", "brightness", value));
  EXPECT_EQ(-5, value);
}

namespace {
// Part of `v4l2-ctl --list-ctrls` output from a UVC camera.
const char *const LIST_CTRLS =
    "User Controls\n"
    "\n"
    "                     brightness 0x00980900 (int)    : min=-64 max=64 "
    "step=1 default=0 value=5\n"
    "        white_balance_automatic 0x0098090c (bool)   : default=1 "
    "value=1\n"
    "      white_balance_temperature 0x0098091a (int)    : min=2800 max=6500 "
    "step=10 default=4600 value=4600 flags=inactive\n"
    "                  auto_exposure 0x009a0901 (menu)   : min=0 max=3 "
    "default=3 value=1 (Manual Mode)\n"
    "\t\t\t\t1: Manual Mode\n";
} // namespace

TEST(ParseV4l2CtlRange, ReadsRangeAndStep) {
  V4lControlRange r;
  ASSERT_TRUE(parseV4l2CtlRange(LIST_CTRLS, "white_balance_temperature", r));
  EXPECT_TRUE(r.has_range);
  EXPECT_EQ(2800, r.min);
  EXPECT_EQ(6500, r.max);
  EXPECT_EQ(10, r.step);
  ASSERT_TRUE(parseV4l2CtlRange(LIST_CTRLS, "auto_exposure", r));
  EXPECT_EQ(0, r.min);
  EXPECT_EQ(3, r.max);
  EXPECT_EQ(1, r.step);
  ASSERT_TRUE(parseV4l2CtlRange(LIST_CTRLS, "white_balance_automatic", r));
  EXPECT_FALSE(r.has_range);
}

TEST(ParseV4l2CtlRange, MissingControlIsNotFound) {
  V4lControlRange r;
  EXPECT_FALSE(parseV4l2CtlRange(LIST_CTRLS, "focus_absolute", r));
  EXPECT_FALSE(parseV4l2CtlRange(LIST_CTRLS, "white_balance", r));
}

TEST(NearestValidV4lValue, ClampsAndRoundsToStep) {
  V4lControlRange r;
  ASSERT_TRUE(parseV4l2CtlRange(LIST_CTRLS, "white_balance_temperature", r));
  EXPECT_EQ(4600, nearestValidV4lValue(r, 4600));
  EXPECT_EQ(2800, nearestValidV4lValue(r, 2000));
  EXPECT_EQ(6500, nearestValidV4lValue(r, 7000));
  EXPECT_EQ(4600, nearestValidV4lValue(r, 4604));
  EXPECT_EQ(4610, nearestValidV4lValue(r, 4605)); // halfway rounds up
  ASSERT_TRUE(parseV4l2CtlRange(LIST_CTRLS, "brightness", r));
  EXPECT_EQ(-64, nearestValidV4lValue(r, -100));
  EXPECT_EQ(7, nearestValidV4lValue(r, 7));
}

TEST(NearestValidV4lValue, DoesNotRoundPastMax) {
  // Steps are 3, 7, 11, 15, but max is 14.
  V4lControlRange r;
  r.has_range = true;
  r.min = 3;
  r.max = 14;
  r.step = 4;
  EXPECT_EQ(11, nearestValidV4lValue(r, 13));
}

namespace {
// Fake device control: writes fail for the first `failing_writes` calls,
// reads return whatever was last written successfully.
struct FakeControl {
  int failing_writes = 0;
  int current = 0;
  int writes = 0;
  int waits = 0;
  bool readable = true;

  bool write(int value) {
    ++writes;
    if (writes <= failing_writes)
      return false;
    current = value;
    return true;
  }
  bool read(int &value) const {
    if (!readable)
      return false;
    value = current;
    return true;
  }
};
} // namespace

TEST(SetV4lParameterVerified, SucceedsFirstTry) {
  FakeControl c;
  const auto r = setV4lParameterVerified(
      [&]() { return c.write(35); }, [&](int &v) { return c.read(v); }, 35, 5,
      [&]() { ++c.waits; });
  EXPECT_TRUE(r.ok);
  EXPECT_EQ(1, r.attempts);
  EXPECT_EQ(0, c.waits);
}

TEST(SetV4lParameterVerified, RetriesAfterTransientWriteFailure) {
  // Mirrors "exposure_time_absolute: Protocol error" right after a mode
  // switch: the camera keeps its auto-picked exposure until a write sticks.
  FakeControl c;
  c.current = 312;
  c.failing_writes = 2;
  const auto r = setV4lParameterVerified(
      [&]() { return c.write(35); }, [&](int &v) { return c.read(v); }, 35, 5,
      [&]() { ++c.waits; });
  EXPECT_TRUE(r.ok);
  EXPECT_EQ(3, r.attempts);
  EXPECT_EQ(2, c.waits);
  EXPECT_EQ(35, c.current);
}

TEST(SetV4lParameterVerified, ReportsLastReadbackWhenValueNeverSticks) {
  FakeControl c;
  c.current = 312;
  c.failing_writes = 100;
  const auto r = setV4lParameterVerified(
      [&]() { return c.write(35); }, [&](int &v) { return c.read(v); }, 35, 4,
      [&]() { ++c.waits; });
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(4, r.attempts);
  EXPECT_EQ(3, c.waits);
  EXPECT_TRUE(r.have_readback);
  EXPECT_EQ(312, r.readback);
}

TEST(SetV4lParameterVerified, WriteThatReportsSuccessButDoesNotStickIsRetried) {
  int current = 312;
  int writes = 0;
  const auto r = setV4lParameterVerified(
      [&]() {
        // First write is silently ignored by the device.
        if (++writes > 1)
          current = 35;
        return true;
      },
      [&](int &v) {
        v = current;
        return true;
      },
      35, 5, []() {});
  EXPECT_TRUE(r.ok);
  EXPECT_EQ(2, r.attempts);
}

TEST(SetV4lParameterVerified, UnreadableControlFails) {
  FakeControl c;
  c.readable = false;
  const auto r = setV4lParameterVerified(
      [&]() { return c.write(35); }, [&](int &v) { return c.read(v); }, 35, 3,
      []() {});
  EXPECT_FALSE(r.ok);
  EXPECT_FALSE(r.have_readback);
  EXPECT_EQ(3, r.attempts);
}

TEST(SetV4lParameterVerified, AtLeastOneAttempt) {
  FakeControl c;
  const auto r = setV4lParameterVerified(
      [&]() { return c.write(35); }, [&](int &v) { return c.read(v); }, 35, 0,
      []() {});
  EXPECT_TRUE(r.ok);
  EXPECT_EQ(1, r.attempts);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
