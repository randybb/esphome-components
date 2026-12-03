#pragma once

#include <array>
#include <string>

#include "esphome/components/display/display.h"
#include "esphome/core/color.h"
#include "esphome/core/component.h"

namespace esphome::robot_face {

enum Mood : uint8_t {
  MOOD_NEUTRAL,
  MOOD_HAPPY,
  MOOD_SAD,
  MOOD_ANGRY,
  MOOD_TIRED,
  MOOD_SURPRISED,
  MOOD_LOVE,
  MOOD_DIZZY,
  MOOD_PUPPY,
  MOOD_DEVIL,
  MOOD_CURIOUS,
  MOOD_SUSPICIOUS,
};

/// Animated robot face (two rounded-rectangle eyes and an optional mouth) drawn into a display.
/// Every value eases towards its target, so moods, gaze and blinks are transitions, not jumps.
/// The display lambda calls draw(); while something moves, the face requests display frames itself.
class RobotFace : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::PROCESSOR; }

  void set_display(display::Display *display) { this->display_ = display; }
  void set_foreground(Color color) { this->fg_ = color; }
  void set_background(Color color) { this->bg_ = color; }
  void set_love_color(Color color) {
    this->love_ = color;
    this->has_love_color_ = true;
  }
  void set_devil_color(Color color) {
    this->devil_ = color;
    this->has_devil_color_ = true;
  }
  void set_center_x(int x) { this->center_x_ = x; }
  void set_eyes_y(int y) { this->eyes_y_ = y; }
  void set_eye_shape(int width, int height, int radius, int spacing) {
    this->eye_w_ = width;
    this->eye_h_ = height;
    this->eye_r_ = radius;
    this->eye_spacing_ = spacing;
  }
  void set_gaze_range(int x, int y) {
    this->gaze_range_x_ = x;
    this->gaze_range_y_ = y;
  }
  void set_mouth(int y, int width) {
    this->mouth_y_ = y;
    this->mouth_w_ = width;
  }
  void set_frame_interval(uint32_t ms) { this->frame_interval_ = ms; }
  void set_auto_blink(bool on) { this->auto_blink_ = on; }
  void set_idle(bool on);
  /// eyes close by themselves after this long without any call below (0 = never)
  void set_sleep_after(uint32_t ms) { this->sleep_after_ = ms; }

  void set_mood(Mood mood);
  /// neutral, happy, sad, angry, tired, surprised, love, dizzy, puppy, devil, curious, suspicious;
  /// false for an unknown name
  bool set_mood(const std::string &name);
  Mood get_mood() const { return this->mood_; }
  /// -1..1 on both axes, 0/0 = straight ahead; also stops idle looking around until set_idle(true)
  void look(float x, float y);
  void blink();
  /// closes and opens one eye: 0 = left, 1 = right (as seen on the screen)
  void wink(int eye);
  /// opens one eye first and the other one a moment later, like waking up to look what is going on
  void peek(int eye = 0);
  /// closed eyes (sleeping) until opened again
  void set_eyes_open(bool open);
  bool is_sleeping() const { return !this->eye_open_[0] && !this->eye_open_[1]; }
  /// mouth moves at random while speaking
  void set_speaking(bool speaking);
  /// eyes hop up and down / shake left and right for about a second
  void laugh();
  void confused();

  /// draws the face; clears only its own parts, so the rest of the screen is left alone
  void draw(display::Display &it);
  /// the screen was cleared: the next draw() paints everything without clearing old parts
  void invalidate() { this->redraw_ = true; }

 protected:
  struct Box {
    int x, y, w, h;
  };
  struct Eased {
    float value{0};
    float target{0};
    bool step(float k);
  };

  void kick_() { this->kick_frame_ = true; }
  void activity_();
  void update_open_targets_();
  void draw_eye_(display::Display &it, int cx, int cy, float w, float h, float open, bool left, Color color);
  void draw_mouth_(display::Display &it, int cx, int cy);
  void rounded_rect_(display::Display &it, int x, int y, int w, int h, int r, Color c);

  display::Display *display_{nullptr};
  Color fg_{Color::WHITE};
  Color bg_{Color::BLACK};
  Color love_{Color::WHITE};
  bool has_love_color_{false};
  Color devil_{Color::WHITE};
  bool has_devil_color_{false};
  int center_x_{-1};
  int eyes_y_{0};
  int eye_w_{64}, eye_h_{60}, eye_r_{16}, eye_spacing_{60};
  int gaze_range_x_{30}, gaze_range_y_{12};
  int mouth_y_{-1}, mouth_w_{90};
  uint32_t frame_interval_{33};
  bool auto_blink_{true};
  bool idle_{true};

  Mood mood_{MOOD_NEUTRAL};
  bool eye_open_[2]{true, true};
  bool speaking_{false};

  Eased gaze_x_, gaze_y_, scale_, mouth_open_, smile_;
  Eased open_[2];
  Eased lid_tired_, lid_sad_, lid_angry_, lid_happy_;
  // turn: how much the eye on the looked-at side grows; squint: one eye narrowed (suspicious);
  // height: eye height factor (devil eyes are narrow, puppy eyes tall)
  Eased turn_, squint_, height_;

  uint32_t last_draw_{0};
  uint32_t last_frame_request_{0};
  uint32_t next_blink_{0};
  uint32_t blink_end_[2]{0, 0};
  uint32_t peek_end_{0};
  int peek_eye_{0};
  uint32_t sleep_after_{0};
  uint32_t last_activity_{0};
  uint32_t next_idle_{0};
  uint32_t next_mouth_{0};
  uint32_t laugh_end_{0};
  uint32_t confused_end_{0};
  bool moving_{false};
  bool redraw_{true};
  std::array<int, 13> eye_key_{};
  std::array<int, 5> mouth_key_{};
  Box eye_box_[2]{};
  Box mouth_box_{};
  bool kick_frame_{false};
};

}  // namespace esphome::robot_face
