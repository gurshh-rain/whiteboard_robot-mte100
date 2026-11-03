#ifndef VEX_SIMULATOR_H
#define VEX_SIMULATOR_H

#include <atomic>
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

enum timeUnits { msec };
enum class fontType {
  mono20,
  mono30,
  mono40,
  mono60,
  prop20,
  prop30,
  prop40,
  prop60,
  mono15,
  mono12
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

inline void wait(int amount, timeUnits) {
  std::this_thread::sleep_for(std::chrono::milliseconds(amount));
}

inline void vexTaskSleep(int amount) {
  std::this_thread::sleep_for(std::chrono::milliseconds(amount));
}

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
      if (id < 0 || id >= 3 || buttons_[id] == nullptr) {
        return;
      }
      button *target = buttons_[id];
      bool changed = target->isPressing_.exchange(pressed) != pressed;
      if (!changed) {
        return;
      }
      if (pressed && target->pressedCallback_) {
        target->pressedCallback_();
      }
      if (!pressed && target->releasedCallback_) {
        target->releasedCallback_();
      }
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
      int rows = 108 / fontHeight();
      int columns = 160 / fontWidth();
      row_ = row < 1 ? 1 : row > rows ? rows : row;
      column_ = column < 1 ? 1 : column > columns ? columns : column;
    }

    void setFont(fontType font) {
      font_ = font;
      setCursor(row_, column_);
      simulator::emit("{\"op\":\"setFont\",\"font\":" +
                      std::to_string(static_cast<int>(font)) + "}");
    }

    int column() { return column_; }
    int row() { return row_; }
    int getStringWidth(const char *text) {
      return static_cast<int>(std::string(text).size()) * fontWidth();
    }
    int getStringHeight(const char *) { return fontHeight(); }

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
      row_ = 1;
      column_ = 1;
      simulator::emit("{\"op\":\"clearScreen\",\"color\":\"" + value.value() + "\"}");
    }

    void clearScreen(const char *value) { clearScreen(color(value)); }
    void clearScreen(int value) { clearScreen(colorValue(value)); }

    void drawLine(int x1, int y1, int x2, int y2) {
      simulator::emit("{\"op\":\"drawLine\",\"x1\":" + std::to_string(x1) +
                      ",\"y1\":" + std::to_string(y1) + ",\"x2\":" +
                      std::to_string(x2) + ",\"y2\":" + std::to_string(y2) + "}");
    }

    void drawPixel(int x, int y) {
      simulator::emit("{\"op\":\"drawPixel\",\"x\":" + std::to_string(x) +
                      ",\"y\":" + std::to_string(y) + "}");
    }

    void drawRectangle(int x, int y, int width, int height) {
      simulator::emit("{\"op\":\"drawRectangle\",\"x\":" + std::to_string(x) +
                      ",\"y\":" + std::to_string(y) + ",\"width\":" +
                      std::to_string(width) + ",\"height\":" + std::to_string(height) + "}");
    }

    void drawRectangle(int x, int y, int width, int height, const color &value) {
      setFillColor(value);
      drawRectangle(x, y, width, height);
    }

    void drawCircle(int x, int y, int radius) {
      simulator::emit("{\"op\":\"drawCircle\",\"x\":" + std::to_string(x) +
                      ",\"y\":" + std::to_string(y) + ",\"radius\":" +
                      std::to_string(radius) + "}");
    }

    void drawCircle(int x, int y, int radius, const color &value) {
      setFillColor(value);
      drawCircle(x, y, radius);
    }

    void print(const char *format, ...) {
      va_list arguments;
      va_start(arguments, format);
      std::string text = formatText(format, arguments);
      va_end(arguments);
      emitText((column_ - 1) * fontWidth(), row_ * fontHeight(), text, true, false);
      column_ += static_cast<int>(text.size());
      int columns = 160 / fontWidth();
      if (column_ > columns) {
        column_ = columns;
      }
    }

    void printAt(int x, int y, const char *format, ...) {
      va_list arguments;
      va_start(arguments, format);
      std::string text = formatText(format, arguments);
      va_end(arguments);
      emitText(x, y, text, false, false);
    }

    void printAt(int x, int y, bool opaque, const char *format, ...) {
      va_list arguments;
      va_start(arguments, format);
      std::string text = formatText(format, arguments);
      va_end(arguments);
      emitText(x, y, text, false, opaque);
    }

    void clearLine(int number) {
      int row = number < 1 ? 1 : number > 108 / fontHeight() ? 108 / fontHeight() : number;
      emitClearLine(row, 1);
    }

    void clearLine() {
      emitClearLine(row_, column_);
    }

    void newLine() {
      clearLine();
      if (row_ < 108 / fontHeight()) {
        ++row_;
      }
      column_ = 1;
    }

   private:
    int row_ = 1;
    int column_ = 1;
    fontType font_ = fontType::mono20;
    color backgroundColor_ = color::white;

    int fontHeight() const {
      const int heights[] = {20, 30, 40, 60, 20, 30, 40, 60, 15, 12};
      return heights[static_cast<int>(font_)];
    }

    int fontWidth() const {
      const int widths[] = {10, 15, 20, 30, 10, 15, 20, 30, 8, 6};
      return widths[static_cast<int>(font_)];
    }

    void emitClearLine(int row, int column) {
      simulator::emit("{\"op\":\"clearLine\",\"x\":" +
                      std::to_string((column - 1) * fontWidth()) + ",\"y\":" +
                      std::to_string((row - 1) * fontHeight()) + ",\"height\":" +
                      std::to_string(fontHeight()) + ",\"color\":\"" +
                      backgroundColor_.value() + "\"}");
    }

    void emitText(int x, int y, const std::string &text, bool cursor, bool opaque) {
      simulator::emit("{\"op\":\"printAt\",\"x\":" + std::to_string(x) +
                      ",\"y\":" + std::to_string(y) + ",\"text\":\"" +
                      simulator::escape(text) + "\",\"font\":" +
                      std::to_string(static_cast<int>(font_)) + ",\"cursor\":" +
                      (cursor ? "true" : "false") + ",\"opaque\":" +
                      (opaque ? "true" : "false") + "}");
    }

    static color colorValue(int value) {
      char hex[8];
      std::snprintf(hex, sizeof(hex), "#%06x", value & 0xffffff);
      return color(hex);
    }

    static std::string formatText(const char *format, va_list arguments) {
      char buffer[512];
      std::vsnprintf(buffer, sizeof(buffer), format, arguments);
      return buffer;
    }
  };

  brain() {
    static std::once_flag inputFlag;
    std::call_once(inputFlag, [] {
      std::thread([] {
        std::string action;
        std::string name;
        std::string state;
        while (std::cin >> action >> name >> state) {
          if (action != "button") {
            continue;
          }
          int id = name == "left" ? 0 : name == "right" ? 1 : name == "check" ? 2 : -1;
          button::update(id, state == "down");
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

class inertial {
 public:
  void calibrate() {}
  bool isCalibrating() { return false; }
};

class motor {
 public:
  motor(int, int = 1, bool = false) {}
};

class smartdrive {
 public:
  smartdrive(motor &, motor &, inertial &, int) {}
};

class touchled {
 public:
  explicit touchled(int) {}
};

class optical {
 public:
  explicit optical(int) {}
};

class distance {
 public:
  explicit distance(int) {}
};

class bumper {
 public:
  explicit bumper(int) {}
};

}

#endif
