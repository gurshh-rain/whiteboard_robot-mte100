#ifndef VEX_SIMULATOR_H
#define VEX_SIMULATOR_H

#include <atomic>
#include <array>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#define PORT1 1
#define PORT2 2
#define PORT3 3
#define PORT4 4
#define PORT5 5
#define PORT6 6
#define PORT7 7
#define PORT8 8
#define PORT9 9
#define PORT10 10
#define PORT11 11
#define PORT12 12

namespace vex {

namespace simulator {
inline std::mutex outputMutex;

struct motorState {
  double position = 0;
  double speed = 0;
  //mechanical end stops, e.g. the marker hitting the board
  double minPosition = -1e9;
  double maxPosition = 1e9;
  std::chrono::steady_clock::time_point updated = std::chrono::steady_clock::now();
};

inline std::array<motorState, 13> motors;
inline double inertialRotation = 0;
inline std::chrono::steady_clock::time_point inertialUpdated =
    std::chrono::steady_clock::now();

inline void updateMotor(int port) {
  motorState &state = motors[port];
  auto now = std::chrono::steady_clock::now();
  double seconds = std::chrono::duration<double>(now - state.updated).count();
  state.position += state.speed * 6.0 * seconds;
  if (state.position > state.maxPosition) state.position = state.maxPosition;
  if (state.position < state.minPosition) state.position = state.minPosition;
  state.updated = now;
}

inline void updateInertial() {
  auto now = std::chrono::steady_clock::now();
  double seconds = std::chrono::duration<double>(now - inertialUpdated).count();
  inertialRotation += (motors[PORT7].speed - motors[PORT10].speed) * 1.8 * seconds;
  inertialUpdated = now;
}

inline std::string escape(const std::string &value) {
  std::ostringstream result;
  for (char character : value) {
    switch (character) {
      case '\\': result << "\\\\"; break;
      case '"': result << "\\\""; break;
      case '\n': result << "\\n"; break;
      case '\r': result << "\\r"; break;
      case '\t': result << "\\t"; break;
      default: result << character;
    }
  }
  return result.str();
}

inline void emit(const std::string &message) {
  std::lock_guard<std::mutex> lock(outputMutex);
  std::cout << message << std::endl;
}
}

// VEX Constants
enum Direction { forward, reverse };
enum Unit { percent, degrees, msec, inches };
enum BrakeMode { brake, hold, coast };

class color {
 public:
  explicit color(const char *value = "#000000") : value_(value) {}
  const std::string &value() const { return value_; }

  static const color white;
  static const color black;
  static const color red;
  static const color green;
  static const color blue;
  static const color yellow;

 private:
  std::string value_;
};

inline const color color::white("#ffffff");
inline const color color::black("#000000");
inline const color color::red("#e53935");
inline const color color::green("#43a047");
inline const color color::blue("#1e88e5");
inline const color color::yellow("#fdd835");

enum timeUnits { msec_unit }; // renamed to avoid collision with Unit::msec
enum class fontType {
  mono20, mono30, mono40, mono60, prop20, prop30, prop40, prop60, mono15, mono12
};

inline constexpr fontType mono20 = fontType::mono20;
inline constexpr fontType mono30 = fontType::mono30;
inline constexpr fontType mono40 = fontType::mono40;
inline constexpr fontType mono60 = fontType::mono60;
inline constexpr fontType prop20 = fontType::prop20;
inline constexpr fontType prop30 = fontType::prop30;
inline constexpr fontType prop40 = fontType::prop40;
inline constexpr fontType prop60 = fontType::prop60;
inline constexpr fontType mono15 = fontType::mono15;
inline constexpr fontType mono12 = fontType::mono12;

inline void wait(int amount, Unit) {
  std::this_thread::sleep_for(std::chrono::milliseconds(amount));
}

inline void wait(int amount, timeUnits) {
  std::this_thread::sleep_for(std::chrono::milliseconds(amount));
}

inline void vexTaskSleep(int amount) {
  std::this_thread::sleep_for(std::chrono::milliseconds(amount));
}

class motor {
 public:
  motor(int port, int gears = 1, bool reversed = false) : port_(port) {
    //The current robot's marker motor stalls on the board 120 degrees down.
    if (port == PORT5) simulator::motors[port].maxPosition = 120;
  }
  void setMaxTorque(double, Unit) {}
  void spin(Direction dir, double speed, Unit) {
    simulator::updateInertial();
    simulator::updateMotor(port_);
    simulator::motors[port_].speed = dir == forward ? speed : -speed;
    simulator::emit("{\"op\":\"spin\",\"port\":" + std::to_string(port_) +
                    ",\"dir\":" + std::to_string(dir) +
                    ",\"speed\":" + std::to_string(speed) + "}");
  }
  double position(Unit) {
    simulator::updateMotor(port_);
    return simulator::motors[port_].position;
  }
  void resetPosition() {
    simulator::updateMotor(port_);
    simulator::motors[port_].position = 0;
  }
  void stop(int brake_type = 0) {
    simulator::updateInertial();
    simulator::updateMotor(port_);
    simulator::motors[port_].speed = 0;
  }

 private:
  int port_;
};

class motor_group {
 public:
  motor_group(motor &m1, motor &m2) : m1_(m1), m2_(m2) {}
  void spin(Direction dir, double speed, Unit) {
    m1_.spin(dir, speed, percent);
    m2_.spin(dir, speed, percent);
    simulator::emit("{\"op\":\"groupSpin\",\"dir\":" + std::to_string(dir) + ",\"speed\":" + std::to_string(speed) + "}");
  }
  void stop(int brake_type = 0) {
    m1_.stop(brake_type);
    m2_.stop(brake_type);
  }
  double position(Unit unit) { return m1_.position(unit); }
  void resetPosition() {
    m1_.resetPosition();
    m2_.resetPosition();
  }

 private:
  motor &m1_;
  motor &m2_;
};

class inertial {
 public:
  explicit inertial(int port = 0) {}
  void calibrate() {}
  bool isCalibrating() { return false; }
  void setRotation(int angle, Unit) {
    simulator::updateInertial();
    simulator::inertialRotation = angle;
  }
  double rotation(Unit) {
    simulator::updateInertial();
    return simulator::inertialRotation;
  }
};

class brain {
 public:
  class button {
   public:
    explicit button(int id = -1) : id_(id), isPressing_(false) {
      if (id >= 0 && id < 3) {
        buttons_[id] = this;
      }
    }
    void pressed(void (*callback)(void)) { pressedCallback_ = callback; }
    void released(void (*callback)(void)) { releasedCallback_ = callback; }
    bool pressing() { return isPressing_; }

    static void update(int id, bool pressed) {
      if (id < 0 || id >= 3 || buttons_[id] == nullptr) return;
      button *target = buttons_[id];
      bool changed = target->isPressing_.exchange(pressed) != pressed;
      if (!changed) return;
      if (pressed && target->pressedCallback_) target->pressedCallback_();
      if (!pressed && target->releasedCallback_) target->releasedCallback_();
    }
   private:
    int id_;
    std::atomic<bool> isPressing_;
    void (*pressedCallback_)(void) = nullptr;
    void (*releasedCallback_)(void) = nullptr;
    static inline button *buttons_[3] = {nullptr, nullptr, nullptr};
  };

  class lcd {
   public:
    void setCursor(int row, int column) {
      row_ = row; column_ = column;
    }
    void setFont(fontType font) {
      font_ = font;
      simulator::emit("{\"op\":\"setFont\",\"font\":" + std::to_string(static_cast<int>(font)) + "}");
    }
    int column() { return column_; }
    int row() { return row_; }
    int getStringWidth(const char *text) { return std::string(text).size() * 10; }
    int getStringHeight(const char *) { return 20; }
    void setPenWidth(unsigned int width) {
      simulator::emit("{\"op\":\"setPenWidth\",\"width\":" + std::to_string(width) + "}");
    }
    void setPenColor(const color &value) {
      simulator::emit("{\"op\":\"setPenColor\",\"color\":\"" + value.value() + "\"}");
    }
    void setPenColor(const char *value) { setPenColor(color(value)); }
    void setPenColor(int value) { setPenColor(colorValue(value)); }
    void setFillColor(const color &value) {
      simulator::emit("{\"op\":\"setFillColor\",\"color\":\"" + value.value() + "\"}");
    }
    void setFillColor(const char *value) { setFillColor(color(value)); }
    void setFillColor(int value) { setFillColor(colorValue(value)); }
    void clearScreen() { clearScreen(color::white); }
    void clearScreen(const color &value) {
      backgroundColor_ = value;
      simulator::emit("{\"op\":\"clearScreen\",\"color\":\"" + value.value() + "\"}");
    }
    void clearScreen(const char *value) { clearScreen(color(value)); }
    void clearScreen(int value) { clearScreen(colorValue(value)); }
    void drawLine(int x1, int y1, int x2, int y2) {
      simulator::emit("{\"op\":\"drawLine\",\"x1\":" + std::to_string(x1) + ",\"y1\":" + std::to_string(y1) + ",\"x2\":" + std::to_string(x2) + ",\"y2\":" + std::to_string(y2) + "}");
    }
    void drawPixel(int x, int y) {
      simulator::emit("{\"op\":\"drawPixel\",\"x\":" + std::to_string(x) + ",\"y\":" + std::to_string(y) + "}");
    }
    void drawRectangle(int x, int y, int width, int height) {
      simulator::emit("{\"op\":\"drawRectangle\",\"x\":" + std::to_string(x) + ",\"y\":" + std::to_string(y) + ",\"width\":" + std::to_string(width) + ",\"height\":" + std::to_string(height) + "}");
    }
    void drawRectangle(int x, int y, int width, int height, const color &value) {
      setFillColor(value);
      drawRectangle(x, y, width, height);
    }
    void drawCircle(int x, int y, int radius) {
      simulator::emit("{\"op\":\"drawCircle\",\"x\":" + std::to_string(x) + ",\"y\":" + std::to_string(y) + ",\"radius\":" + std::to_string(radius) + "}");
    }
    void drawCircle(int x, int y, int radius, const color &value) {
      setFillColor(value);
      drawCircle(x, y, radius);
    }
    void print(const char *format, ...) {
      va_list args; va_start(args, format);
      char buf[512]; std::vsnprintf(buf, sizeof(buf), format, args);
      va_end(args);
      simulator::emit("{\"op\":\"printAt\",\"x\":" + std::to_string(column_*10) + ",\"y\":" + std::to_string(row_*20) + ",\"text\":\"" + simulator::escape(buf) + "\"}");
      column_++;
    }
    void printAt(int x, int y, const char *format, ...) {
      va_list args; va_start(args, format);
      char buf[512]; std::vsnprintf(buf, sizeof(buf), format, args);
      va_end(args);
      simulator::emit("{\"op\":\"printAt\",\"x\":" + std::to_string(x) + ",\"y\":" + std::to_string(y) + ",\"text\":\"" + simulator::escape(buf) + "\"}");
    }
    void printAt(int x, int y, bool opaque, const char *format, ...) {
      printAt(x, y, format);
    }
    void clearLine(int number) {
      simulator::emit("{\"op\":\"clearLine\",\"row\":" + std::to_string(number) + "}");
    }
    void clearLine() {
      simulator::emit("{\"op\":\"clearLine\",\"row\":" + std::to_string(row_) + "}");
    }
    void newLine() {
      clearLine();
      row_++;
      column_ = 1;
    }
   private:
    int row_ = 1;
    int column_ = 1;
    fontType font_ = fontType::mono20;
    color backgroundColor_ = color::white;
    static color colorValue(int value) { return color("#ffffff"); }
  };
  brain() {
    static std::once_flag inputFlag;
    std::call_once(inputFlag, [] {
      std::thread([] {
        std::string action, name, state;
        while (std::cin >> action >> name >> state) {
          if (action == "button") {
            int id = name == "left" ? 0 : name == "right" ? 1 : name == "check" ? 2 : -1;
            button::update(id, state == "down");
          }
        }
      }).detach();
    });
  }
  button buttonUp = button(0);
  button &buttonLeft = buttonUp;
  button buttonDown = button(1);
  button &buttonRight = buttonDown;
  button buttonCheck = button(2);
  lcd Screen;
};

class touchled { public: explicit touchled(int) {} };
class optical { public: explicit optical(int) {} };
class distance {
 public:
  explicit distance(int) {}
  double objectDistance(Unit) { return 100; }
};
class bumper { public: explicit bumper(int) {} };

}

#endif
