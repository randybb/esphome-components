#include "robot_face.h"

#include <array>
#include <cmath>

#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::robot_face {

static const char *const TAG = "robot_face";

// shake animations: amplitude in pixels and half period
static constexpr int SHAKE_PX = 6;
static constexpr uint32_t SHAKE_HALF_MS = 90;
static constexpr uint32_t SHAKE_MS = 1000;
static constexpr uint32_t BLINK_MS = 130;
static constexpr uint32_t WINK_MS = 300;
static constexpr uint32_t PEEK_MS = 700;
// surprised eyes are this much bigger
static constexpr float SURPRISED_SCALE = 1.15f;
// the eye on the side the face looks to grows up to this much, a lot more when curious
static constexpr float TURN = 0.08f;
static constexpr float CURIOUS_TURN = 0.3f;

static uint32_t random_between(uint32_t lo, uint32_t hi) { return lo + random_uint32() % (hi - lo + 1); }
static float random_unit() { return (random_uint32() % 2001) / 1000.0f - 1.0f; }

bool RobotFace::Eased::step(float k) {
  const float diff = this->target - this->value;
  if (std::fabs(diff) < 0.004f) {
    this->value = this->target;
    return false;
  }
  this->value += diff * k;
  return true;
}

void RobotFace::setup() {
  for (Eased &o : this->open_)
    o.value = o.target = 1.0f;
  this->scale_.value = this->scale_.target = 1.0f;
  this->height_.value = this->height_.target = 1.0f;
  this->turn_.value = this->turn_.target = TURN;
  const uint32_t now = millis();
  this->next_blink_ = now + random_between(2000, 5000);
  this->next_idle_ = now + random_between(3000, 7000);
  this->last_activity_ = now;
}

void RobotFace::activity_() {
  this->last_activity_ = millis();
  this->kick_();
}

void RobotFace::update_open_targets_() {
  for (int i = 0; i < 2; i++)
    this->open_[i].target = this->eye_open_[i] && this->blink_end_[i] == 0 ? 1.0f : 0.0f;
}

void RobotFace::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Robot face:\n"
                "  Eyes: %dx%d, radius %d, spacing %d, y %d\n"
                "  Gaze range: %d/%d\n"
                "  Mouth: %s\n"
                "  Frame interval: %" PRIu32 " ms",
                this->eye_w_, this->eye_h_, this->eye_r_, this->eye_spacing_, this->eyes_y_, this->gaze_range_x_,
                this->gaze_range_y_, this->mouth_y_ >= 0 ? "yes" : "no", this->frame_interval_);
}

void RobotFace::loop() {
  const uint32_t now = millis();

  const bool awake = this->eye_open_[0] && this->eye_open_[1];
  if (this->auto_blink_ && awake && now >= this->next_blink_) {
    for (uint32_t &end : this->blink_end_)
      end = now + BLINK_MS;
    this->update_open_targets_();
    this->next_blink_ = now + random_between(2000, 6000);
  }
  for (uint32_t &end : this->blink_end_) {
    if (end != 0 && now >= end) {
      end = 0;
      this->update_open_targets_();
    }
  }
  if (this->peek_end_ != 0 && now >= this->peek_end_) {
    this->peek_end_ = 0;
    this->eye_open_[this->peek_eye_] = true;
    this->update_open_targets_();
  }
  if (this->sleep_after_ != 0 && awake && this->peek_end_ == 0 && now - this->last_activity_ >= this->sleep_after_) {
    ESP_LOGD(TAG, "Falling asleep");
    this->eye_open_[0] = this->eye_open_[1] = false;
    this->update_open_targets_();
    this->kick_();
  }
  if (this->idle_ && awake && now >= this->next_idle_) {
    this->gaze_x_.target = random_unit();
    this->gaze_y_.target = random_unit() * 0.7f;
    // curious eyes look around a lot more often
    this->next_idle_ = now + (this->mood_ == MOOD_CURIOUS ? random_between(900, 2200) : random_between(2500, 7000));
  }
  if (this->speaking_ && now >= this->next_mouth_) {
    this->mouth_open_.target = 0.15f + (random_uint32() % 86) / 100.0f;
    this->next_mouth_ = now + 90;
  }

  // frames only while the face is on screen (drawn in the last second) and something moves,
  // or once after a change while it is not
  const bool shaking = now < this->laugh_end_ || now < this->confused_end_;
  const bool shown = now - this->last_draw_ < 1000;
  const bool wants = this->kick_frame_ || (shown && (this->moving_ || shaking || this->speaking_));
  if (wants && this->display_ != nullptr && now - this->last_frame_request_ >= this->frame_interval_) {
    this->last_frame_request_ = now;
    this->kick_frame_ = false;
    this->display_->update();
  }
}

void RobotFace::set_idle(bool on) {
  this->idle_ = on;
  this->next_idle_ = millis() + random_between(1000, 3000);
}

void RobotFace::set_mood(Mood mood) {
  this->mood_ = mood;
  this->lid_tired_.target = mood == MOOD_TIRED ? 1.0f : 0.0f;
  this->lid_sad_.target = mood == MOOD_SAD ? 1.0f : 0.0f;
  this->lid_angry_.target = mood == MOOD_ANGRY ? 1.0f : 0.0f;
  this->lid_happy_.target = mood == MOOD_HAPPY ? 1.0f : 0.0f;
  this->scale_.target = mood == MOOD_SURPRISED ? SURPRISED_SCALE : 1.0f;
  this->turn_.target = TURN;
  this->squint_.target = 0.0f;
  this->height_.target = 1.0f;
  switch (mood) {
    case MOOD_PUPPY:  // big and tall, outer corners down
      this->lid_sad_.target = 0.55f;
      this->scale_.target = 1.12f;
      this->height_.target = 1.08f;
      break;
    case MOOD_DEVIL:  // narrow, inner corners down
      this->lid_angry_.target = 1.0f;
      this->height_.target = 0.75f;
      break;
    case MOOD_CURIOUS:
      this->turn_.target = CURIOUS_TURN;
      this->scale_.target = 1.05f;
      this->next_idle_ = std::min(this->next_idle_, millis() + 800);
      break;
    case MOOD_SUSPICIOUS:
      this->squint_.target = 1.0f;
      break;
    default:
      break;
  }
  switch (mood) {
    case MOOD_HAPPY:
    case MOOD_LOVE:
      this->smile_.target = 1.0f;
      break;
    case MOOD_SAD:
    case MOOD_ANGRY:
      this->smile_.target = -0.7f;
      break;
    default:
      this->smile_.target = 0.0f;
      break;
  }
  this->activity_();
}

bool RobotFace::set_mood(const std::string &name) {
  static const char *const NAMES[] = {"neutral", "happy", "sad",   "angry",   "tired",   "surprised",
                                      "love",    "dizzy", "puppy", "devil",   "curious", "suspicious"};
  for (uint8_t i = 0; i < sizeof(NAMES) / sizeof(NAMES[0]); i++) {
    if (str_equals_case_insensitive(name, NAMES[i])) {
      this->set_mood(static_cast<Mood>(i));
      return true;
    }
  }
  ESP_LOGW(TAG, "Unknown mood '%s'", name.c_str());
  return false;
}

void RobotFace::look(float x, float y) {
  this->idle_ = false;
  this->gaze_x_.target = clamp(x, -1.0f, 1.0f);
  this->gaze_y_.target = clamp(y, -1.0f, 1.0f);
  this->activity_();
}

void RobotFace::blink() {
  const uint32_t now = millis();
  for (uint32_t &end : this->blink_end_)
    end = now + BLINK_MS;
  this->update_open_targets_();
  this->activity_();
}

void RobotFace::wink(int eye) {
  this->blink_end_[eye ? 1 : 0] = millis() + WINK_MS;
  this->update_open_targets_();
  this->activity_();
}

void RobotFace::peek(int eye) {
  eye = eye ? 1 : 0;
  this->eye_open_[eye] = true;
  this->eye_open_[1 - eye] = false;
  this->peek_eye_ = 1 - eye;
  this->peek_end_ = millis() + PEEK_MS;
  this->blink_end_[0] = this->blink_end_[1] = 0;
  this->update_open_targets_();
  this->activity_();
}

void RobotFace::set_eyes_open(bool open) {
  this->eye_open_[0] = this->eye_open_[1] = open;
  this->blink_end_[0] = this->blink_end_[1] = 0;
  this->peek_end_ = 0;
  this->update_open_targets_();
  if (open)
    this->activity_();
  else
    this->kick_();
}

void RobotFace::set_speaking(bool speaking) {
  this->speaking_ = speaking;
  if (!speaking)
    this->mouth_open_.target = 0.0f;
  this->activity_();
}

void RobotFace::laugh() {
  this->laugh_end_ = millis() + SHAKE_MS;
  this->activity_();
}

void RobotFace::confused() {
  this->confused_end_ = millis() + SHAKE_MS;
  this->activity_();
}

void RobotFace::rounded_rect_(display::Display &it, int x, int y, int w, int h, int r, Color c) {
  r = std::min({r, w / 2, h / 2});
  if (r <= 1) {
    it.filled_rectangle(x, y, w, h, c);
    return;
  }
  it.filled_rectangle(x + r, y, w - 2 * r, h, c);
  it.filled_rectangle(x, y + r, r, h - 2 * r, c);
  it.filled_rectangle(x + w - r, y + r, r, h - 2 * r, c);
  it.filled_circle(x + r, y + r, r, c);
  it.filled_circle(x + w - r - 1, y + r, r, c);
  it.filled_circle(x + r, y + h - r - 1, r, c);
  it.filled_circle(x + w - r - 1, y + h - r - 1, r, c);
}

void RobotFace::draw_eye_(display::Display &it, int cx, int cy, float wf, float hf, float open, bool left,
                          Color color) {
  const int w = (int) wf;
  const int hfull = (int) hf;

  if (this->mood_ == MOOD_LOVE) {
    // heart: two circles over a triangle, squashed by a blink
    const int r = w / 4;
    const int squash = std::max(4, (int) (hfull * open));
    const int top = cy - squash / 2;
    const Color c = this->has_love_color_ ? this->love_ : this->fg_;
    if (squash < r) {
      it.filled_rectangle(cx - w / 2, cy - squash / 2, w, squash, c);
      return;
    }
    it.filled_circle(cx - r, top + r, r, c);
    it.filled_circle(cx + r, top + r, r, c);
    it.filled_triangle(cx - 2 * r, top + r + 1, cx + 2 * r, top + r + 1, cx, top + squash, c);
    return;
  }
  if (this->mood_ == MOOD_DIZZY) {
    const int a = std::min(w, hfull) / 3;
    for (int d = -2; d <= 2; d++) {
      it.line(cx - a + d, cy - a, cx + a + d, cy + a, this->fg_);
      it.line(cx - a + d, cy + a, cx + a + d, cy - a, this->fg_);
    }
    return;
  }

  // a closed eye is a short line
  const int h = std::max(4, (int) (hf * open));
  const int x0 = cx - w / 2, y0 = cy - h / 2;
  const int x1 = x0 + w, y1 = y0 + h;
  this->rounded_rect_(it, x0, y0, w, h, this->eye_r_, color);
  if (h <= 4)
    return;

  // lids are background shapes over the eye, clipped to it; inner = towards the nose
  it.start_clipping(x0, y0, x1, y1);
  const int inner_x = left ? x1 + 1 : x0 - 1;
  const int outer_x = left ? x0 - 1 : x1 + 1;
  // suspicious: the left eye (as seen) narrowed from above
  const float tired = this->lid_tired_.value + (left ? this->squint_.value * 1.2f : 0.0f);
  if (tired > 0.0f) {
    const int lid = (int) (h * 0.45f * tired);
    it.filled_rectangle(x0 - 1, y0 - 1, w + 2, lid + 1, this->bg_);
  }
  if (this->lid_sad_.value > 0.0f) {
    const int lid = (int) (h * 0.6f * this->lid_sad_.value);
    it.filled_triangle(inner_x, y0 - 1, outer_x, y0 - 1, outer_x, y0 + lid, this->bg_);
  }
  if (this->lid_angry_.value > 0.0f) {
    const int lid = (int) (h * 0.6f * this->lid_angry_.value);
    it.filled_triangle(inner_x, y0 - 1, outer_x, y0 - 1, inner_x, y0 + lid, this->bg_);
  }
  if (this->lid_happy_.value > 0.0f) {
    // a background rounded rect pushed up from below leaves a "^" shaped eye
    const int lid = (int) (h * 0.55f * this->lid_happy_.value);
    this->rounded_rect_(it, x0 - 1, y1 - lid, w + 2, h, this->eye_r_, this->bg_);
  }
  it.end_clipping();
}

void RobotFace::draw_mouth_(display::Display &it, int cx, int cy) {
  const float m = this->mouth_open_.value;
  if (m > 0.02f) {
    // open (speaking) mouth, as wide as it is closed
    const int mw = this->mouth_w_ - (int) (this->mouth_w_ * 0.45f * m);
    const int mh = 4 + (int) (26 * m);
    it.filled_rectangle(cx - mw / 2, cy - mh / 2, mw, mh, this->fg_);
    return;
  }
  if (this->mood_ == MOOD_SURPRISED) {
    it.filled_ring(cx, cy, 15, 9, this->fg_);
    return;
  }
  // a parabola: flat when neutral, ends up for a smile, down for a frown
  const int half = this->mouth_w_ / 2;
  const float bend = this->smile_.value * 14.0f;
  int px = cx - half, py = cy - (int) bend;
  for (int i = 1; i <= 16; i++) {
    const float t = i / 8.0f - 1.0f;  // -1..1
    const int x = cx + (int) (t * half);
    const int y = cy - (int) (bend * t * t);
    for (int d = -2; d <= 1; d++)
      it.line(px, py + d, x, y + d, this->fg_);
    px = x;
    py = y;
  }
}

void RobotFace::draw(display::Display &it) {
  const uint32_t now = millis();
  const uint32_t dt = std::min<uint32_t>(now - this->last_draw_, 200);
  this->last_draw_ = now;
  // exponential easing, about 90 % of the way in 150 ms whatever the frame rate; blinks twice as fast
  const float k = 1.0f - std::exp(-(float) dt / 65.0f);
  bool moving = false;
  for (Eased &o : this->open_)
    moving |= o.step(std::min(1.0f, k * 2.0f));
  for (Eased *e : {&this->gaze_x_, &this->gaze_y_, &this->scale_, &this->mouth_open_, &this->smile_, &this->lid_tired_,
                   &this->lid_sad_, &this->lid_angry_, &this->lid_happy_, &this->turn_, &this->squint_,
                   &this->height_})
    moving |= e->step(k);
  this->moving_ = moving;

  int shake_x = 0, shake_y = 0;
  if (now < this->laugh_end_)
    shake_y = (now / SHAKE_HALF_MS) % 2 ? SHAKE_PX : -SHAKE_PX;
  if (now < this->confused_end_)
    shake_x = (now / SHAKE_HALF_MS) % 2 ? SHAKE_PX : -SHAKE_PX;

  const int cx = this->center_x_ >= 0 ? this->center_x_ : it.get_width() / 2;
  const int gx = (int) (this->gaze_x_.value * this->gaze_range_x_);
  const int gy = (int) (this->gaze_y_.value * this->gaze_range_y_);

  // Only a part whose geometry changed is cleared (its previous box) and drawn again: pixel work on
  // a PSRAM frame buffer and the SPI transfer of the dirty region are what a frame costs.
  const float w = this->eye_w_ * this->scale_.value;
  const float h = this->eye_h_ * this->scale_.value * this->height_.value;
  const int offset = this->eye_spacing_ / 2 + (int) (w / 2);
  // the eye on the side the face looks to gets a little bigger, like turning towards it
  const float turn = this->gaze_x_.value * this->turn_.value;
  const int ey = this->eyes_y_ + gy + shake_y;
  const float sizes[2] = {1.0f - turn, 1.0f + turn};
  const int centers[2] = {cx - offset + gx + shake_x, cx + offset + gx + shake_x};
  const std::array<int, 13> eye_key = {centers[0],
                                       ey,
                                       (int) (w * sizes[0]),
                                       (int) (w * sizes[1]),
                                       (int) (h * this->open_[0].value),
                                       (int) (h * this->open_[1].value),
                                       (int) (this->lid_tired_.value * 100),
                                       (int) (this->lid_sad_.value * 100),
                                       (int) (this->lid_angry_.value * 100),
                                       (int) (this->lid_happy_.value * 100),
                                       (int) (this->squint_.value * 100),
                                       (int) (h),
                                       this->mood_};
  if (this->redraw_ || eye_key != this->eye_key_) {
    this->eye_key_ = eye_key;
    for (int i = 0; i < 2; i++) {
      Box &box = this->eye_box_[i];
      if (!this->redraw_ && box.w > 0)
        it.filled_rectangle(box.x, box.y, box.w, box.h, this->bg_);
      const int ew = (int) (w * sizes[i]), eh = (int) (h * sizes[i]);
      box = {centers[i] - ew / 2 - 3, ey - eh / 2 - 3, ew + 6, eh + 6};
      const Color color = this->mood_ == MOOD_DEVIL && this->has_devil_color_ ? this->devil_ : this->fg_;
      this->draw_eye_(it, centers[i], ey, w * sizes[i], h * sizes[i], this->open_[i].value, i == 0, color);
    }
  }

  if (this->mouth_y_ >= 0) {
    const int mx = cx + gx / 2 + shake_x, my = this->mouth_y_ + gy / 2 + shake_y;
    const std::array<int, 5> mouth_key = {mx, my, (int) (this->mouth_open_.value * 100),
                                          (int) (this->smile_.value * 100), this->mood_ == MOOD_SURPRISED};
    if (this->redraw_ || mouth_key != this->mouth_key_) {
      this->mouth_key_ = mouth_key;
      Box &box = this->mouth_box_;
      if (!this->redraw_ && box.w > 0)
        it.filled_rectangle(box.x, box.y, box.w, box.h, this->bg_);
      box = {mx - this->mouth_w_ / 2 - 3, my - 19, this->mouth_w_ + 6, 38};
      this->draw_mouth_(it, mx, my);
    }
  }
  this->redraw_ = false;
}

}  // namespace esphome::robot_face
