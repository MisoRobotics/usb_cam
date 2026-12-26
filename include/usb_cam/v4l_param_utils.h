#ifndef USB_CAM_V4L_PARAM_UTILS_H
#define USB_CAM_V4L_PARAM_UTILS_H

#include <cstdlib>
#include <functional>
#include <sstream>
#include <string>

namespace usb_cam {

/**
 * Parse the value of `param` from `v4l2-ctl -C <param>` output.
 *
 * v4l2-ctl prints one "<name>: <value>" line per requested control.
 *
 * @param output The text v4l2-ctl printed.
 * @param param The control name to look for.
 * @param value Set to the parsed value on success.
 * @return true if a line for `param` with an integer value was found.
 */
inline bool parseV4l2CtlValue(const std::string &output,
                              const std::string &param, int &value) {
  std::istringstream lines(output);
  std::string line;
  const std::string prefix = param + ":";
  while (std::getline(lines, line)) {
    const auto start = line.find_first_not_of(" \t");
    if (start == std::string::npos ||
        line.compare(start, prefix.size(), prefix) != 0)
      continue;
    const std::string rest = line.substr(start + prefix.size());
    const char *begin = rest.c_str();
    char *end = nullptr;
    const long parsed = std::strtol(begin, &end, 10);
    if (end == begin)
      return false;
    while (*end == ' ' || *end == '\t' || *end == '\r')
      ++end;
    if (*end != '\0')
      return false;
    value = static_cast<int>(parsed);
    return true;
  }
  return false;
}

/** The values a control accepts, from `v4l2-ctl --list-ctrls`. */
struct V4lControlRange {
  /** False if v4l2-ctl printed no min and max, e.g. for a bool control. */
  bool has_range = false;
  long min = 0;
  long max = 0;
  /** 1 if v4l2-ctl printed no step, e.g. for a menu control. */
  long step = 1;
};

/**
 * Parse the range of `param` from `v4l2-ctl --list-ctrls` output.
 *
 * v4l2-ctl prints one line per control, e.g.
 *   "  brightness 0x00980900 (int)    : min=-64 max=64 step=1 default=0 ..."
 *
 * @return true if a line for `param` was found.
 */
inline bool parseV4l2CtlRange(const std::string &output,
                              const std::string &param,
                              V4lControlRange &range) {
  std::istringstream lines(output);
  std::string line;
  while (std::getline(lines, line)) {
    std::istringstream words(line);
    std::string name, id;
    if (!(words >> name >> id) || name != param || id.compare(0, 2, "0x") != 0)
      continue;
    range = V4lControlRange();
    bool have_min = false, have_max = false;
    std::string word;
    while (words >> word) {
      const auto eq = word.find('=');
      if (eq == std::string::npos)
        continue;
      const std::string key = word.substr(0, eq);
      const char *begin = word.c_str() + eq + 1;
      char *end = nullptr;
      const long number = std::strtol(begin, &end, 10);
      if (end == begin || *end != '\0')
        continue;
      if (key == "min") {
        range.min = number;
        have_min = true;
      } else if (key == "max") {
        range.max = number;
        have_max = true;
      } else if (key == "step" && number > 0) {
        range.step = number;
      }
    }
    range.has_range = have_min && have_max;
    return true;
  }
  return false;
}

/**
 * The value closest to `value` that a control accepts.
 *
 * A value below min or above max becomes min or max. A value in range that
 * is not min plus a multiple of step becomes the nearest step; halfway
 * rounds up, unless that would pass max.
 */
inline long nearestValidV4lValue(const V4lControlRange &range, long value) {
  if (!range.has_range)
    return value;
  if (value <= range.min)
    return range.min;
  if (value >= range.max)
    return range.min + ((range.max - range.min) / range.step) * range.step;
  const long offset = value - range.min;
  long steps = offset / range.step;
  if ((offset % range.step) * 2 >= range.step)
    ++steps;
  const long nearest = range.min + steps * range.step;
  return nearest > range.max ? nearest - range.step : nearest;
}

/** Outcome of setV4lParameterVerified(). */
struct VerifiedWriteResult {
  bool ok = false;
  int attempts = 0;
  /** Last value read back, if any read succeeded. */
  bool have_readback = false;
  int readback = 0;
};

/**
 * Write a control and read it back until the device reports `expected`.
 *
 * A UVC control write can fail transiently (e.g. "Protocol error" right after
 * switching auto_exposure modes) or be silently ignored. Retrying the write
 * and checking the read-back value catches both.
 *
 * @param write Writes the control; returns false if the write reported an
 *     error.
 * @param read Reads the control back; returns false if it could not be read.
 * @param expected The value the control must end up with.
 * @param max_attempts Number of write+read attempts (at least 1).
 * @param wait Called between attempts, e.g. to sleep.
 */
inline VerifiedWriteResult
setV4lParameterVerified(const std::function<bool()> &write,
                        const std::function<bool(int &)> &read, int expected,
                        int max_attempts, const std::function<void()> &wait) {
  VerifiedWriteResult result;
  if (max_attempts < 1)
    max_attempts = 1;
  for (int attempt = 1; attempt <= max_attempts; ++attempt) {
    result.attempts = attempt;
    write();
    int value = 0;
    if (read(value)) {
      result.have_readback = true;
      result.readback = value;
      if (value == expected) {
        result.ok = true;
        return result;
      }
    }
    if (attempt < max_attempts)
      wait();
  }
  return result;
}

} // namespace usb_cam

#endif // USB_CAM_V4L_PARAM_UTILS_H
