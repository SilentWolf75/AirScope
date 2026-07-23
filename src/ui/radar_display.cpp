#include "ui/radar_display.h"

#include <lgfx/v1/lgfx_fonts.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "config.h"
#include "hardware/display.h"
#include "hardware/display_font.h"
#include "services/adsb_client.h"
#include "services/radar_location.h"
#include "ui/radar_range.h"
#include "ui/radar_theme.h"
#include "ui/runway_overlay.h"

#include <Preferences.h>

namespace ui {
namespace {
void initPalette();
}
}

// namespace fonts = lgfx::v1::fonts;

namespace ui {
namespace radar {

uint16_t kColorBackground = 0x0000;
uint16_t kColorGrid = 0x0320;
uint16_t kColorLabel = 0xFFFF;
uint16_t kColorCenter = 0xFFFF;
uint16_t kColorAircraft = 0x001F;
uint16_t kColorTrackVector = 0xFFFF;
uint16_t kColorTagType = 0x5DFF;
uint16_t kColorTagAltitude = 0xFFE0;
uint16_t kColorRunway = 0x4D5F;
uint16_t kColorRunwayLabel = 0x7DFF;

Theme g_current_theme = THEME_PHOSPHOR;
float g_sweep_angle = 0.0f;

struct Palette {
  uint8_t bgR, bgG, bgB;
  uint8_t gridR, gridG, gridB;
  uint8_t acR, acG, acB;
  uint8_t trackR, trackG, trackB;
  uint8_t tagTypeR, tagTypeG, tagTypeB;
  uint8_t tagAltR, tagAltG, tagAltB;
  uint8_t rwyR, rwyG, rwyB;
  uint8_t rwyLblR, rwyLblG, rwyLblB;
};

static const Palette kPalettes[THEME_COUNT] = {
  // Phosphor (Green)
  {4, 10, 28,     16, 120, 32,   255, 160, 0,   0, 255, 255,   255, 200, 0,   90, 200, 255,  56, 150, 170,  110, 210, 230},
  // Amber (Orange)
  {16, 6, 0,      255, 126, 0,   255, 220, 0,   255, 180, 0,   255, 255, 255, 255, 180, 50,  140, 70, 0,    200, 110, 0},
  // Red (Alert)
  {16, 0, 0,      255, 16, 16,   255, 255, 255, 255, 80, 80,   255, 220, 0,   255, 180, 180, 140, 10, 10,   200, 50, 50},
  // White (Dark Mode)
  {0, 0, 0,       200, 200, 200, 0, 255, 255,   100, 180, 255, 255, 255, 255, 180, 220, 255, 100, 100, 100, 160, 160, 160}
};

void themeInit() {
  Preferences prefs;
  if (prefs.begin("airscope", true)) {
    uint8_t saved = prefs.getUChar("theme", 0);
    g_current_theme = (saved < THEME_COUNT) ? static_cast<Theme>(saved) : THEME_PHOSPHOR;
    prefs.end();
  }
  initPalette();
}

void themeNext() {
  g_current_theme = static_cast<Theme>((g_current_theme + 1) % THEME_COUNT);
  Preferences prefs;
  if (prefs.begin("airscope", false)) {
    prefs.putUChar("theme", static_cast<uint8_t>(g_current_theme));
    prefs.end();
  }
  initPalette();
  Serial.printf("Theme changed to %d\n", g_current_theme);
}

}  // namespace radar

namespace {

bool s_label_metrics_ready = false;
bool s_cardinal_use_vlw = false;
bool s_scale_use_vlw = false;
float s_cardinal_vlw_size = 0.56f;
float s_scale_vlw_size = 0.50f;
float s_tag_vlw_size = 0.56f;
const lgfx::GFXfont* s_cardinal_gfx = &fonts::FreeSansBold12pt7b;
const lgfx::GFXfont* s_scale_gfx = &fonts::FreeSansBold9pt7b;
const lgfx::GFXfont* s_tag_gfx = &fonts::FreeSansBold12pt7b;
struct TargetHistoryItem {
  char callsign[12];
  float lat[3];
  float lon[3];
  uint8_t count = 0;
  unsigned long last_seen_ms = 0;
};

static TargetHistoryItem s_history[services::adsb::kMaxAircraft];
static size_t s_history_count = 0;

bool s_tag_label_metrics_ready = false;
bool s_tag_use_vlw = false;

int s_scale_label_max_w = 0;
int s_scale_label_h = 0;

lgfx::LovyanGFX* s_draw = &tft;
LGFX_Sprite s_frame(&tft);
bool s_frame_ready = false;

class DrawScope {
 public:
  explicit DrawScope(lgfx::LovyanGFX& gfx) : prev_(s_draw) { s_draw = &gfx; }
  ~DrawScope() { s_draw = prev_; }

 private:
  lgfx::LovyanGFX* prev_;
};

int absDiff(int a, int b) { return std::abs(a - b); }

int measureGfxHeight(const lgfx::GFXfont& font) {
  tft.setFont(&font);
  tft.setTextSize(1);
  return tft.fontHeight();
}

int measureVlwHeight(float size) {
  tft.setTextSize(size);
  return tft.fontHeight();
}

float findVlwSizeForHeight(int target_px) {
  float lo = 0.25f;
  float hi = 1.2f;
  for (int i = 0; i < 16; ++i) {
    const float mid = (lo + hi) * 0.5f;
    if (measureVlwHeight(mid) < target_px) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return hi;
}

void applyScaleStyle();

const lgfx::GFXfont* pickGfxFontClosest(
    int target_px, const lgfx::GFXfont* const* candidates, size_t count) {
  const lgfx::GFXfont* best = candidates[0];
  int best_diff = absDiff(measureGfxHeight(*best), target_px);

  for (size_t i = 1; i < count; ++i) {
    const int diff = absDiff(measureGfxHeight(*candidates[i]), target_px);
    if (diff < best_diff) {
      best_diff = diff;
      best = candidates[i];
    }
  }
  return best;
}

void initLabelMetrics() {
  if (s_label_metrics_ready) {
    return;
  }

  const int cardinal_target = radar::kCardinalLabelHeightPx;

  if (displayFontIsSmooth()) {
    s_cardinal_use_vlw = true;
    s_cardinal_vlw_size = findVlwSizeForHeight(cardinal_target);
    const int cardinal_h = measureVlwHeight(s_cardinal_vlw_size);
    const int scale_target = cardinal_h - radar::kScaleBelowCardinalPx;
    s_scale_use_vlw = true;
    s_scale_vlw_size = findVlwSizeForHeight(scale_target);
  } else {
    const lgfx::GFXfont* cardinal_candidates[] = {&fonts::FreeSansBold12pt7b,
                                                  &fonts::FreeSansBold9pt7b};
    s_cardinal_gfx =
        pickGfxFontClosest(cardinal_target, cardinal_candidates, 2);
    s_cardinal_use_vlw = false;

    const int cardinal_h = measureGfxHeight(*s_cardinal_gfx);
    const int scale_target = cardinal_h - radar::kScaleBelowCardinalPx;
    const lgfx::GFXfont* scale_candidates[] = {&fonts::FreeSansBold9pt7b,
                                               &fonts::FreeSansBold12pt7b};
    s_scale_gfx = pickGfxFontClosest(scale_target, scale_candidates, 2);
    s_scale_use_vlw = false;
  }

  applyScaleStyle();
  s_scale_label_h = tft.fontHeight();
  s_scale_label_max_w = 0;
  char label[12];
  for (size_t i = 0; i < radar::kRangePresetCount; ++i) {
    for (bool miles : {false, true}) {
      radar::formatRing3Label(label, sizeof(label), radar::kRangePresets[i].ring3_km,
                              miles);
      const int w = tft.textWidth(label);
      if (w > s_scale_label_max_w) {
        s_scale_label_max_w = w;
      }
    }
  }

  s_label_metrics_ready = true;
}

void initTagLabelMetrics() {
  if (s_tag_label_metrics_ready) {
    return;
  }

  const int target = radar::kAircraftTagLabelHeightPx;
  if (displayFontIsSmooth()) {
    s_tag_use_vlw = true;
    s_tag_vlw_size = findVlwSizeForHeight(target);
  } else {
    const lgfx::GFXfont* tag_candidates[] = {&fonts::FreeSansBold12pt7b,
                                               &fonts::FreeSansBold9pt7b};
    s_tag_gfx = pickGfxFontClosest(target, tag_candidates, 2);
    s_tag_use_vlw = false;
  }

  s_tag_label_metrics_ready = true;
}

void initPalette() {
  const radar::Palette& p = radar::kPalettes[radar::g_current_theme];
  radar::kColorBackground = tft.color565(p.bgR, p.bgG, p.bgB);
  radar::kColorGrid = tft.color565(p.gridR, p.gridG, p.gridB);
  radar::kColorLabel = tft.color565(255, 255, 255);
  radar::kColorCenter = tft.color565(255, 255, 255);
  // GC9A01 BGR panel: swap R/B in color565 so logical red renders red on screen.
  if (config::kDisplayRgbOrder) {
    radar::kColorAircraft = tft.color565(p.acB, p.acG, p.acR);
  } else {
    radar::kColorAircraft = tft.color565(p.acR, p.acG, p.acB);
  }
  radar::kColorTrackVector = tft.color565(p.trackR, p.trackG, p.trackB);
  radar::kColorTagType = tft.color565(p.tagTypeR, p.tagTypeG, p.tagTypeB);
  radar::kColorTagAltitude = tft.color565(p.tagAltR, p.tagAltG, p.tagAltB);
  radar::kColorRunway = tft.color565(p.rwyR, p.rwyG, p.rwyB);
  radar::kColorRunwayLabel = tft.color565(p.rwyLblR, p.rwyLblG, p.rwyLblB);
}

constexpr float kKmPerDeg = 111.0f;

uint16_t blendColors(uint16_t color1, uint16_t color2, float alpha) {
  uint8_t r1 = (color1 >> 11) & 0x1F;
  uint8_t g1 = (color1 >> 5) & 0x3F;
  uint8_t b1 = color1 & 0x1F;

  uint8_t r2 = (color2 >> 11) & 0x1F;
  uint8_t g2 = (color2 >> 5) & 0x3F;
  uint8_t b2 = color2 & 0x1F;

  uint8_t r = r1 * alpha + r2 * (1.0f - alpha);
  uint8_t g = g1 * alpha + g2 * (1.0f - alpha);
  uint8_t b = b1 * alpha + b2 * (1.0f - alpha);

  return (r << 11) | (g << 5) | b;
}

void drawRadarSweep(float current_angle) {
  const int cx = radar::kCenterX;
  const int cy = radar::kCenterY;
  const int grid_r = radar::kGridOuterRadius;

  for (int i = 23; i >= 0; --i) {
    float angle = current_angle - i * 1.0f;
    float rad = angle * M_PI / 180.0f;
    int tx = cx + static_cast<int>(grid_r * cosf(rad));
    int ty = cy + static_cast<int>(grid_r * sinf(rad));

    float intensity = 1.0f - (i / 24.0f);
    uint16_t color = blendColors(radar::kColorGrid, radar::kColorBackground, intensity);
    s_draw->drawLine(cx, cy, tx, ty, color);
  }
}

void offsetKmFromCenter(float lat, float lon, float* dx_km, float* dy_km,
                        float* dist_km) {
  *dx_km =
      static_cast<float>(lon - services::location::lon()) * kKmPerDeg;
  *dy_km =
      static_cast<float>(lat - services::location::lat()) * kKmPerDeg;
  *dist_km = sqrtf((*dx_km) * (*dx_km) + (*dy_km) * (*dy_km));
}

float innerRingMaxKm() {
  const float outer_km = radar::rangeCurrent().outer_km;
  return outer_km * (static_cast<float>(radar::kGridOuterRadius -
                                       radar::kAircraftInsideRingInsetPx) /
                     static_cast<float>(radar::kGridOuterRadius));
}

/** Flat lat/lon as x/y: 1° ≈ 111 km, north = screen up. */
void latLonToScreen(float lat, float lon, int* out_x, int* out_y) {
  const float outer_km = radar::rangeCurrent().outer_km;
  const float px_per_km = static_cast<float>(radar::kGridOuterRadius) / outer_km;

  float dx_km = 0.0f;
  float dy_km = 0.0f;
  float dist_km = 0.0f;
  offsetKmFromCenter(lat, lon, &dx_km, &dy_km, &dist_km);

  *out_x = radar::kCenterX + static_cast<int>(lroundf(dx_km * px_per_km));
  *out_y = radar::kCenterY - static_cast<int>(lroundf(dy_km * px_per_km));
}

bool isInsideOuterRingKm(float dist_km) { return dist_km <= innerRingMaxKm(); }

int distSqFromCenter(int x, int y) {
  const int dx = x - radar::kCenterX;
  const int dy = y - radar::kCenterY;
  return dx * dx + dy * dy;
}

bool isInsideOuterRing(int x, int y) {
  const int max_r = radar::kGridOuterRadius - radar::kAircraftInsideRingInsetPx;
  return distSqFromCenter(x, y) <= max_r * max_r;
}

/** Rim dot from true bearing; always on screen edge (even if target is 50+ km away). */
bool beyondRingEdgeDotFromLatLon(float lat, float lon, int* out_x, int* out_y) {
  float dx_km = 0.0f;
  float dy_km = 0.0f;
  float dist_km = 0.0f;
  offsetKmFromCenter(lat, lon, &dx_km, &dy_km, &dist_km);
  if (dist_km < 0.01f) {
    return false;
  }
  if (isInsideOuterRingKm(dist_km)) {
    return false;
  }

  const int cx = radar::kCenterX;
  const int cy = radar::kCenterY;
  const int rim_r = radar::kCenterX - radar::kBeyondRingScreenMarginPx;
  const float angle_rad = atan2f(dx_km, dy_km);

  *out_x = cx + static_cast<int>(lroundf(sinf(angle_rad) * rim_r));
  *out_y = cy - static_cast<int>(lroundf(cosf(angle_rad) * rim_r));
  return true;
}

void drawBeyondRingDot(int x, int y) {
  s_draw->fillSmoothCircle(x, y, radar::kBeyondRingDotRadiusPx,
                           radar::kColorAircraft);
}

void clipPointToOuterRing(int x0, int y0, int* x1, int* y1) {
  const int max_r = radar::kGridOuterRadius;
  const int max_r_sq = max_r * max_r;
  if (distSqFromCenter(*x1, *y1) <= max_r_sq) {
    return;
  }

  const int dx = *x1 - x0;
  const int dy = *y1 - y0;
  float t = 1.0f;
  for (int step = 0; step < 20; ++step) {
    const int px = x0 + static_cast<int>(lroundf(dx * t));
    const int py = y0 + static_cast<int>(lroundf(dy * t));
    if (distSqFromCenter(px, py) <= max_r_sq) {
      *x1 = px;
      *y1 = py;
      return;
    }
    t -= 0.05f;
    if (t <= 0.0f) {
      *x1 = x0;
      *y1 = y0;
      return;
    }
  }
}

int speedLineLengthPx(float gs_knots) {
  if (gs_knots <= 0.0f) {
    return 0;
  }

  // Fixed screen scale: 60 s horizon at gs, not tied to current range zoom.
  constexpr float kKmPerKnotPerHorizon =
      1.852f * radar::kAircraftTrackHorizonSec / 3600.0f;
  const float px =
      gs_knots * kKmPerKnotPerHorizon * radar::kGridOuterRadius /
      radar::kAircraftTrackRefOuterKm * radar::kAircraftTrackLengthScale;

  const int len = static_cast<int>(px + 0.5f);
  if (len < radar::kAircraftSpeedLineMinPx) {
    return radar::kAircraftSpeedLineMinPx;
  }
  return len;
}

void noseTip(int cx, int cy, float heading_deg, int* tip_x, int* tip_y) {
  constexpr float kDegToRad = 0.01745329252f;
  const float rad = heading_deg * kDegToRad;
  *tip_x = cx + static_cast<int>(lroundf(sinf(rad) * radar::kAircraftNoseLenPx));
  *tip_y = cy - static_cast<int>(lroundf(cosf(rad) * radar::kAircraftNoseLenPx));
}

enum AcType {
  AC_TYPE_DEFAULT,
  AC_TYPE_JET,
  AC_TYPE_PROP,
  AC_TYPE_HELI,
  AC_TYPE_FIGHTER
};

AcType classifyAircraft(const char* type, float gs_knots) {
  if (type == nullptr || type[0] == '\0') {
    if (gs_knots > 180.0f) return AC_TYPE_JET;
    return AC_TYPE_PROP;
  }
  
  if (type[0] == 'H' && isdigit(type[1])) {
    return AC_TYPE_HELI;
  }
  if (strncmp(type, "B206", 4) == 0 || strncmp(type, "B407", 4) == 0 ||
      strncmp(type, "R22", 3) == 0 || strncmp(type, "R44", 3) == 0 ||
      strncmp(type, "R66", 3) == 0 || strncmp(type, "AS50", 4) == 0 ||
      strncmp(type, "AS35", 4) == 0 || strncmp(type, "AW13", 4) == 0 ||
      strncmp(type, "EC35", 4) == 0 || strncmp(type, "EC45", 4) == 0 ||
      strncmp(type, "UH60", 4) == 0) {
    return AC_TYPE_HELI;
  }

  if (strncmp(type, "F15", 3) == 0 || strncmp(type, "F16", 3) == 0 ||
      strncmp(type, "F18", 3) == 0 || strncmp(type, "F22", 3) == 0 ||
      strncmp(type, "F35", 3) == 0 || strncmp(type, "FA1", 3) == 0 ||
      strncmp(type, "A10", 3) == 0 || strncmp(type, "T38", 3) == 0 ||
      strncmp(type, "T45", 3) == 0 || strncmp(type, "MIG", 3) == 0 ||
      strncmp(type, "SU2", 3) == 0 || strncmp(type, "SU3", 3) == 0 ||
      strncmp(type, "J10", 3) == 0 || strncmp(type, "J15", 3) == 0 ||
      strncmp(type, "J20", 3) == 0 || strncmp(type, "E2", 2) == 0) {
    return AC_TYPE_FIGHTER;
  }

  if ((type[0] == 'A' && type[1] == '3' && isdigit(type[2])) ||
      (type[0] == 'B' && type[1] == '7' && isdigit(type[2])) ||
      strncmp(type, "CRJ", 3) == 0 || strncmp(type, "ERJ", 3) == 0 ||
      strncmp(type, "E17", 3) == 0 || strncmp(type, "E19", 3) == 0 ||
      strncmp(type, "E75", 3) == 0 || strncmp(type, "E90", 3) == 0 ||
      strncmp(type, "MD8", 3) == 0 || strncmp(type, "MD9", 3) == 0 ||
      strncmp(type, "B70", 3) == 0 || strncmp(type, "B72", 3) == 0 ||
      strncmp(type, "GLF", 3) == 0 || strncmp(type, "F2T", 3) == 0 ||
      strncmp(type, "LJ", 2) == 0 || strncmp(type, "CL6", 3) == 0 ||
      strncmp(type, "C55", 3) == 0 || strncmp(type, "C56", 3) == 0 ||
      strncmp(type, "C68", 3) == 0 || strncmp(type, "C75", 3) == 0) {
    return AC_TYPE_JET;
  }

  if (strncmp(type, "C17", 3) == 0 || strncmp(type, "C15", 3) == 0 ||
      strncmp(type, "C18", 3) == 0 || strncmp(type, "C20", 3) == 0 ||
      strncmp(type, "C21", 3) == 0 || strncmp(type, "PA2", 3) == 0 ||
      strncmp(type, "PA3", 3) == 0 || strncmp(type, "PA4", 3) == 0 ||
      strncmp(type, "SR2", 3) == 0 || strncmp(type, "DA4", 3) == 0 ||
      strncmp(type, "BE3", 3) == 0 || strncmp(type, "BE5", 3) == 0 ||
      strncmp(type, "BE9", 3) == 0 || strncmp(type, "B35", 3) == 0 ||
      strncmp(type, "M20", 3) == 0 || strncmp(type, "PC1", 3) == 0 ||
      strncmp(type, "RV", 2) == 0) {
    return AC_TYPE_PROP;
  }

  if (gs_knots > 180.0f) {
    return AC_TYPE_JET;
  }
  
  return AC_TYPE_PROP;
}

void drawJetIcon(int cx, int cy, float heading_deg, uint16_t color) {
  constexpr float kDegToRad = 0.01745329252f;
  const float rad = heading_deg * kDegToRad;
  const float sin_h = sinf(rad);
  const float cos_h = cosf(rad);

  int nose_x = cx + static_cast<int>(8.0f * sin_h);
  int nose_y = cy - static_cast<int>(8.0f * cos_h);
  int tail_x = cx - static_cast<int>(8.0f * sin_h);
  int tail_y = cy + static_cast<int>(8.0f * cos_h);
  s_draw->drawLine(nose_x, nose_y, tail_x, tail_y, color);

  int wing_center_x = cx + static_cast<int>(1.0f * sin_h);
  int wing_center_y = cy - static_cast<int>(1.0f * cos_h);
  int wing_left_x = wing_center_x - static_cast<int>(8.0f * cos_h + 4.0f * sin_h);
  int wing_left_y = wing_center_y - static_cast<int>(8.0f * sin_h - 4.0f * cos_h);
  int wing_right_x = wing_center_x + static_cast<int>(8.0f * cos_h - 4.0f * sin_h);
  int wing_right_y = wing_center_y + static_cast<int>(8.0f * sin_h + 4.0f * cos_h);
  s_draw->drawLine(wing_center_x, wing_center_y, wing_left_x, wing_left_y, color);
  s_draw->drawLine(wing_center_x, wing_center_y, wing_right_x, wing_right_y, color);

  int tailplane_left_x = tail_x - static_cast<int>(3.0f * cos_h + 1.0f * sin_h);
  int tailplane_left_y = tail_y - static_cast<int>(3.0f * sin_h - 1.0f * cos_h);
  int tailplane_right_x = tail_x + static_cast<int>(3.0f * cos_h - 1.0f * sin_h);
  int tailplane_right_y = tail_y + static_cast<int>(3.0f * sin_h + 1.0f * cos_h);
  s_draw->drawLine(tail_x, tail_y, tailplane_left_x, tailplane_left_y, color);
  s_draw->drawLine(tail_x, tail_y, tailplane_right_x, tailplane_right_y, color);
}

void drawPropIcon(int cx, int cy, float heading_deg, uint16_t color) {
  constexpr float kDegToRad = 0.01745329252f;
  const float rad = heading_deg * kDegToRad;
  const float sin_h = sinf(rad);
  const float cos_h = cosf(rad);

  int nose_x = cx + static_cast<int>(6.0f * sin_h);
  int nose_y = cy - static_cast<int>(6.0f * cos_h);
  int tail_x = cx - static_cast<int>(6.0f * sin_h);
  int tail_y = cy + static_cast<int>(6.0f * cos_h);
  s_draw->drawLine(nose_x, nose_y, tail_x, tail_y, color);

  int wing_center_x = cx + static_cast<int>(1.0f * sin_h);
  int wing_center_y = cy - static_cast<int>(1.0f * cos_h);
  int wing_left_x = wing_center_x - static_cast<int>(7.0f * cos_h);
  int wing_left_y = wing_center_y - static_cast<int>(7.0f * sin_h);
  int wing_right_x = wing_center_x + static_cast<int>(7.0f * cos_h);
  int wing_right_y = wing_center_y + static_cast<int>(7.0f * sin_h);
  s_draw->drawLine(wing_left_x, wing_left_y, wing_right_x, wing_right_y, color);

  int tailplane_left_x = tail_x - static_cast<int>(3.0f * cos_h);
  int tailplane_left_y = tail_y - static_cast<int>(3.0f * sin_h);
  int tailplane_right_x = tail_x + static_cast<int>(3.0f * cos_h);
  int tailplane_right_y = tail_y + static_cast<int>(3.0f * sin_h);
  s_draw->drawLine(tailplane_left_x, tailplane_left_y, tailplane_right_x, tailplane_right_y, color);
}

void drawHeliIcon(int cx, int cy, float heading_deg, uint16_t color) {
  constexpr float kDegToRad = 0.01745329252f;
  const float rad = heading_deg * kDegToRad;
  const float sin_h = sinf(rad);
  const float cos_h = cosf(rad);

  s_draw->drawCircle(cx, cy, 3, color);

  int tail_x = cx - static_cast<int>(7.0f * sin_h);
  int tail_y = cy + static_cast<int>(7.0f * cos_h);
  s_draw->drawLine(cx, cy, tail_x, tail_y, color);

  int rotor_left_x = tail_x - static_cast<int>(2.0f * cos_h);
  int rotor_left_y = tail_y - static_cast<int>(2.0f * sin_h);
  int rotor_right_x = tail_x + static_cast<int>(2.0f * cos_h);
  int rotor_right_y = tail_y + static_cast<int>(2.0f * sin_h);
  s_draw->drawLine(rotor_left_x, rotor_left_y, rotor_right_x, rotor_right_y, color);

  int main_left_x = cx - static_cast<int>(6.0f * cos_h);
  int main_left_y = cy - static_cast<int>(6.0f * sin_h);
  int main_right_x = cx + static_cast<int>(6.0f * cos_h);
  int main_right_y = cy + static_cast<int>(6.0f * sin_h);
  s_draw->drawLine(main_left_x, main_left_y, main_right_x, main_right_y, color);
}

void drawDefaultTriangle(int cx, int cy, float heading_deg, uint16_t color) {
  constexpr float kDegToRad = 0.01745329252f;
  const float rad = heading_deg * kDegToRad;
  const float sin_h = sinf(rad);
  const float cos_h = cosf(rad);

  int tip_x = 0;
  int tip_y = 0;
  noseTip(cx, cy, heading_deg, &tip_x, &tip_y);

  const int base_x =
      cx - static_cast<int>(lroundf(sin_h * static_cast<float>(radar::kAircraftTailLenPx)));
  const int base_y =
      cy + static_cast<int>(lroundf(cos_h * static_cast<float>(radar::kAircraftTailLenPx)));

  const int wing_x = static_cast<int>(lroundf(cos_h * radar::kAircraftTailHalfPx));
  const int wing_y = static_cast<int>(lroundf(sin_h * radar::kAircraftTailHalfPx));

  s_draw->fillTriangle(tip_x, tip_y, base_x + wing_x, base_y + wing_y,
                       base_x - wing_x, base_y - wing_y, color);
}

void drawFighterIcon(int cx, int cy, float heading_deg, uint16_t color) {
  constexpr float kDegToRad = 0.01745329252f;
  const float rad = heading_deg * kDegToRad;
  const float sin_h = sinf(rad);
  const float cos_h = cosf(rad);

  int nose_x = cx + static_cast<int>(7.0f * sin_h);
  int nose_y = cy - static_cast<int>(7.0f * cos_h);
  int tail_x = cx - static_cast<int>(7.0f * sin_h);
  int tail_y = cy + static_cast<int>(7.0f * cos_h);
  s_draw->drawLine(nose_x, nose_y, tail_x, tail_y, color);

  int wing_root_x = cx + static_cast<int>(2.0f * sin_h);
  int wing_root_y = cy - static_cast<int>(2.0f * cos_h);
  int wing_left_x = wing_root_x - static_cast<int>(6.0f * cos_h + 7.0f * sin_h);
  int wing_left_y = wing_root_y - static_cast<int>(6.0f * sin_h - 7.0f * cos_h);
  int wing_right_x = wing_root_x + static_cast<int>(6.0f * cos_h - 7.0f * sin_h);
  int wing_right_y = wing_root_y + static_cast<int>(6.0f * sin_h + 7.0f * cos_h);
  
  s_draw->drawLine(wing_root_x, wing_root_y, wing_left_x, wing_left_y, color);
  s_draw->drawLine(wing_root_x, wing_root_y, wing_right_x, wing_right_y, color);
  s_draw->drawLine(wing_left_x, wing_left_y, tail_x, tail_y, color);
  s_draw->drawLine(wing_right_x, wing_right_y, tail_x, tail_y, color);
}

void drawHeadingTriangle(int cx, int cy, float heading_deg, uint16_t color, const char* type, float gs_knots) {
  AcType classification = classifyAircraft(type, gs_knots);
  switch (classification) {
    case AC_TYPE_JET:
      drawJetIcon(cx, cy, heading_deg, color);
      break;
    case AC_TYPE_PROP:
      drawPropIcon(cx, cy, heading_deg, color);
      break;
    case AC_TYPE_HELI:
      drawHeliIcon(cx, cy, heading_deg, color);
      break;
    case AC_TYPE_FIGHTER:
      drawFighterIcon(cx, cy, heading_deg, color);
      break;
    default:
      drawDefaultTriangle(cx, cy, heading_deg, color);
      break;
  }
}

void drawSpeedVector(int cx, int cy, float heading_deg, float track_deg,
                     float gs_knots, uint16_t color) {
  const int len = speedLineLengthPx(gs_knots);
  if (len <= 0) {
    return;
  }

  int tip_x = 0;
  int tip_y = 0;
  noseTip(cx, cy, heading_deg, &tip_x, &tip_y);

  constexpr float kDegToRad = 0.01745329252f;
  const float rad = track_deg * kDegToRad;
  int ex = tip_x + static_cast<int>(lroundf(sinf(rad) * len));
  int ey = tip_y - static_cast<int>(lroundf(cosf(rad) * len));
  clipPointToOuterRing(tip_x, tip_y, &ex, &ey);
  if (ex == tip_x && ey == tip_y) {
    return;
  }
  s_draw->drawWideLine(tip_x, tip_y, ex, ey, radar::kAircraftTrackLineHalfWidth,
                       color);
}

void applyTagStyle() {
  if (s_tag_use_vlw) {
    displayFontSetSmoothSize(*s_draw, s_tag_vlw_size);
  } else {
    displayFontSetBitmap(*s_draw, s_tag_gfx);
  }
}

int measureTagBlockWidth(const services::adsb::Aircraft& plane) {
  applyTagStyle();
  int max_w = 0;
  if (plane.callsign[0] != '\0') {
    const int w = s_draw->textWidth(plane.callsign);
    if (w > max_w) {
      max_w = w;
    }
  }
  if (plane.type[0] != '\0') {
    const int w = s_draw->textWidth(plane.type);
    if (w > max_w) {
      max_w = w;
    }
  }
  if (plane.alt[0] != '\0') {
    const int w = s_draw->textWidth(plane.alt);
    if (w > max_w) {
      max_w = w;
    }
  }
  return max_w;
}

void drawAircraftTag(int x, int y, const services::adsb::Aircraft& plane) {
  initTagLabelMetrics();
  applyTagStyle();

  const int line_h = s_draw->fontHeight();
  const int block_w = measureTagBlockWidth(plane);
  const int block_h = line_h * 3;
  int ly = y - block_h / 2;

  const int symbol_half =
      radar::kAircraftNoseLenPx + radar::kAircraftTailHalfPx;
  // West (left): tag toward center on the right; east (right): tag on the left.
  const bool tag_on_right = x < radar::kCenterX;
  int anchor_x = 0;
  if (tag_on_right) {
    anchor_x = x + symbol_half + radar::kAircraftLabelGapPx;
    anchor_x = std::min(anchor_x, radar::kSize - block_w - 1);
    s_draw->setTextDatum(textdatum_t::top_left);
  } else {
    anchor_x = x - symbol_half - radar::kAircraftLabelGapPx;
    anchor_x = std::max(anchor_x, block_w + 1);
    s_draw->setTextDatum(textdatum_t::top_right);
  }
  ly = std::max(1, std::min(ly, radar::kSize - block_h - 1));

  if (plane.callsign[0] != '\0') {
    s_draw->setTextColor(radar::kColorLabel, radar::kColorBackground);
    s_draw->drawString(plane.callsign, anchor_x, ly);
  }
  ly += line_h;

  if (plane.type[0] != '\0') {
    s_draw->setTextColor(radar::kColorTagType, radar::kColorBackground);
    s_draw->drawString(plane.type, anchor_x, ly);
  }
  ly += line_h;

  if (plane.alt[0] != '\0') {
    s_draw->setTextColor(radar::kColorTagAltitude, radar::kColorBackground);
    s_draw->drawString(plane.alt, anchor_x, ly);
  }
}

struct AircraftDrawItem {
  size_t index = 0;
  int x = 0;
  int y = 0;
  int dist_sq = 0;
};

struct BeyondDotDrawItem {
  int x = 0;
  int y = 0;
  int dist_sq = 0;
};

void sortDrawItemsFarFirst(AircraftDrawItem* items, size_t count) {
  for (size_t i = 1; i < count; ++i) {
    const AircraftDrawItem key = items[i];
    size_t j = i;
    while (j > 0 && items[j - 1].dist_sq < key.dist_sq) {
      items[j] = items[j - 1];
      --j;
    }
    items[j] = key;
  }
}

void sortBeyondDotsFarFirst(BeyondDotDrawItem* items, size_t count) {
  for (size_t i = 1; i < count; ++i) {
    const BeyondDotDrawItem key = items[i];
    size_t j = i;
    while (j > 0 && items[j - 1].dist_sq < key.dist_sq) {
      items[j] = items[j - 1];
      --j;
    }
    items[j] = key;
  }
}

void drawAircraft() {
  initLabelMetrics();

  static services::adsb::Aircraft local_planes[services::adsb::kMaxAircraft];
  const size_t n = services::adsb::copyAircraftList(local_planes, services::adsb::kMaxAircraft);

  // 1. Clear stale history items (older than 20 seconds)
  unsigned long now_ms = millis();
  for (size_t i = 0; i < s_history_count; ) {
    if (now_ms - s_history[i].last_seen_ms > 20000) {
      if (s_history_count > 1) {
        s_history[i] = s_history[s_history_count - 1];
      }
      s_history_count--;
    } else {
      ++i;
    }
  }

  // 2. Update history list with current aircraft
  for (size_t i = 0; i < n; ++i) {
    if (local_planes[i].callsign[0] == '\0') {
      continue;
    }
    int idx = -1;
    for (size_t h = 0; h < s_history_count; ++h) {
      if (strcmp(s_history[h].callsign, local_planes[i].callsign) == 0) {
        idx = h;
        break;
      }
    }
    if (idx != -1) {
      // Check if coordinates changed significantly
      float dlat = fabsf(s_history[idx].lat[0] - local_planes[i].lat);
      float dlon = fabsf(s_history[idx].lon[0] - local_planes[i].lon);
      if (dlat > 0.00001f || dlon > 0.00001f) {
        // Shift history
        s_history[idx].lat[2] = s_history[idx].lat[1];
        s_history[idx].lon[2] = s_history[idx].lon[1];
        s_history[idx].lat[1] = s_history[idx].lat[0];
        s_history[idx].lon[1] = s_history[idx].lon[0];
        s_history[idx].lat[0] = local_planes[i].lat;
        s_history[idx].lon[0] = local_planes[i].lon;
        s_history[idx].count = std::min(static_cast<uint8_t>(3), static_cast<uint8_t>(s_history[idx].count + 1));
      }
      s_history[idx].last_seen_ms = now_ms;
    } else {
      // Add new history item
      if (s_history_count < services::adsb::kMaxAircraft) {
        strncpy(s_history[s_history_count].callsign, local_planes[i].callsign, sizeof(s_history[s_history_count].callsign) - 1);
        s_history[s_history_count].callsign[sizeof(s_history[s_history_count].callsign) - 1] = '\0';
        s_history[s_history_count].lat[0] = local_planes[i].lat;
        s_history[s_history_count].lon[0] = local_planes[i].lon;
        s_history[s_history_count].count = 1;
        s_history[s_history_count].last_seen_ms = now_ms;
        s_history_count++;
      }
    }
  }

  // 3. Draw fading history trails
  for (size_t i = 0; i < n; ++i) {
    if (local_planes[i].callsign[0] == '\0') {
      continue;
    }
    int idx = -1;
    for (size_t h = 0; h < s_history_count; ++h) {
      if (strcmp(s_history[h].callsign, local_planes[i].callsign) == 0) {
        idx = h;
        break;
      }
    }
    if (idx != -1 && s_history[idx].count > 1) {
      for (uint8_t j = 1; j < s_history[idx].count; ++j) {
        float dx_km = 0.0f;
        float dy_km = 0.0f;
        float dist_km = 0.0f;
        offsetKmFromCenter(s_history[idx].lat[j], s_history[idx].lon[j], &dx_km, &dy_km, &dist_km);
        if (isInsideOuterRingKm(dist_km)) {
          int hx = 0;
          int hy = 0;
          latLonToScreen(s_history[idx].lat[j], s_history[idx].lon[j], &hx, &hy);
          
          float intensity = (j == 1) ? 0.6f : 0.3f;
          uint16_t trail_color = blendColors(radar::kColorAircraft, radar::kColorBackground, intensity);
          int dot_size = (j == 1) ? 2 : 1;
          s_draw->fillCircle(hx, hy, dot_size, trail_color);
        }
      }
    }
  }

  AircraftDrawItem items[services::adsb::kMaxAircraft];
  BeyondDotDrawItem dots[services::adsb::kMaxAircraft];
  size_t draw_count = 0;
  size_t dot_count = 0;

  for (size_t i = 0; i < n; ++i) {
    float dx_km = 0.0f;
    float dy_km = 0.0f;
    float dist_km = 0.0f;
    offsetKmFromCenter(local_planes[i].lat, local_planes[i].lon, &dx_km, &dy_km, &dist_km);

    if (isInsideOuterRingKm(dist_km)) {
      int x = 0;
      int y = 0;
      latLonToScreen(local_planes[i].lat, local_planes[i].lon, &x, &y);
      items[draw_count].index = i;
      items[draw_count].x = x;
      items[draw_count].y = y;
      items[draw_count].dist_sq = distSqFromCenter(x, y);
      ++draw_count;
      continue;
    }

    int dot_x = 0;
    int dot_y = 0;
    if (!beyondRingEdgeDotFromLatLon(local_planes[i].lat, local_planes[i].lon, &dot_x,
                                     &dot_y)) {
      continue;
    }
    dots[dot_count].x = dot_x;
    dots[dot_count].y = dot_y;
    dots[dot_count].dist_sq = distSqFromCenter(dot_x, dot_y);
    ++dot_count;
  }

  sortBeyondDotsFarFirst(dots, dot_count);
  for (size_t d = 0; d < dot_count; ++d) {
    drawBeyondRingDot(dots[d].x, dots[d].y);
  }

  sortDrawItemsFarFirst(items, draw_count);
  for (size_t d = 0; d < draw_count; ++d) {
    const size_t i = items[d].index;
    const int x = items[d].x;
    const int y = items[d].y;
    drawSpeedVector(x, y, local_planes[i].nose_deg, local_planes[i].track_deg,
                    local_planes[i].gs_knots, radar::kColorTrackVector);
    drawHeadingTriangle(x, y, local_planes[i].nose_deg, radar::kColorAircraft,
                        local_planes[i].type, local_planes[i].gs_knots);
  }
  for (size_t d = 0; d < draw_count; ++d) {
    const size_t i = items[d].index;
    drawAircraftTag(items[d].x, items[d].y, local_planes[i]);
  }
}

void applyCardinalStyle() {
  if (s_cardinal_use_vlw) {
    displayFontSetSmoothSize(*s_draw, s_cardinal_vlw_size);
  } else {
    displayFontSetBitmap(*s_draw, s_cardinal_gfx);
  }
}

void applyScaleStyle() {
  if (s_scale_use_vlw) {
    displayFontSetSmoothSize(*s_draw, s_scale_vlw_size);
  } else {
    displayFontSetBitmap(*s_draw, s_scale_gfx);
  }
}

void drawCardinalLabel(const char* text, int x, int y, textdatum_t datum) {
  applyCardinalStyle();
  s_draw->setTextDatum(datum);
  s_draw->setTextColor(radar::kColorLabel, radar::kColorBackground);
  s_draw->drawString(text, x, y);
}

void drawScaleLabelWithBackground(const char* text, int x, int y) {
  applyScaleStyle();
  s_draw->setTextDatum(textdatum_t::middle_right);

  const int tw = s_draw->textWidth(text);
  const int th = s_draw->fontHeight();
  constexpr int kPadX = 3;
  constexpr int kPadY = 2;

  const int left = x - tw - kPadX;
  const int top = y - th / 2 - kPadY;

  s_draw->fillRect(left, top, tw + kPadX * 2, th + kPadY * 2,
                   radar::kColorBackground);
  s_draw->setTextColor(radar::kColorGrid, radar::kColorBackground);
  s_draw->drawString(text, x, y);
}

void drawGridRing(int cx, int cy, int r, uint16_t color) {
  if (r <= 0) {
    return;
  }
  const int thickness =
      std::max(1, static_cast<int>(radar::kGridStrokeHalfWidth * 2.0f));
  for (int i = 0; i < thickness && r - i > 0; ++i) {
    s_draw->drawCircle(cx, cy, r - i, color);
  }
}

void drawRings(int cx, int cy, int outer_radius) {
  for (int i = 1; i <= radar::kRingCount; ++i) {
    const int r = (outer_radius * i) / radar::kRingCount;
    drawGridRing(cx, cy, r, radar::kColorGrid);
  }
}

void drawDegreeTicks(int cx, int cy, int radius) {
  for (int angle = 0; angle < 360; angle += 10) {
    if (angle == 0 || angle == 90 || angle == 180 || angle == 270) {
      continue;
    }
    int length = (angle % 30 == 0) ? 7 : 3;
    float rad = angle * M_PI / 180.0f;
    float c = cosf(rad);
    float s = sinf(rad);
    int x1 = cx + static_cast<int>(radius * c);
    int y1 = cy + static_cast<int>(radius * s);
    int x2 = cx + static_cast<int>((radius - length) * c);
    int y2 = cy + static_cast<int>((radius - length) * s);
    s_draw->drawLine(x1, y1, x2, y2, radar::kColorGrid);
  }
}

void drawRingLabels(int cx, int cy, int outer_radius) {
  s_draw->setFont(&fonts::FreeSansBold9pt7b);
  s_draw->setTextColor(radar::kColorGrid);
  s_draw->setTextDatum(textdatum_t::bottom_left);
  
  float r3_km = radar::rangeCurrent().ring3_km;
  bool miles = radar::useMiles();
  
  char buf[8];
  
  radar::formatRing3Label(buf, sizeof(buf), r3_km / 3.0f, miles);
  s_draw->drawString(buf, cx + 4, cy - (outer_radius / 3) - 2);
  
  radar::formatRing3Label(buf, sizeof(buf), r3_km * 2.0f / 3.0f, miles);
  s_draw->drawString(buf, cx + 4, cy - (outer_radius * 2 / 3) - 2);
}

void drawCrosshairs(int cx, int cy, int radius, uint16_t color) {
  s_draw->drawWideLine(cx, cy - radius, cx, cy + radius,
                       radar::kGridStrokeHalfWidth, color);
  s_draw->drawWideLine(cx - radius, cy, cx + radius, cy,
                       radar::kGridStrokeHalfWidth, color);
}

void drawCenterDot(int cx, int cy) {
  s_draw->fillSmoothCircle(cx, cy, radar::kCenterDotRadius, radar::kColorCenter);
}

void drawCardinalLabels() {
  const int cx = radar::kCenterX;
  const int cy = radar::kCenterY;
  const int edge = radar::kSize - 1;

  drawCardinalLabel("N", cx, radar::kCardinalNorthOffsetY, textdatum_t::top_center);
  drawCardinalLabel("S", cx, edge + radar::kCardinalSouthOffsetY,
                    textdatum_t::bottom_center);
  drawCardinalLabel("W", 0, cy, textdatum_t::middle_left);
  drawCardinalLabel("E", edge, cy, textdatum_t::middle_right);
}

int scaleLabelAnchorX(int cx, int outer_radius) {
  return cx + outer_radius - radar::kScaleGapFromOuterRing;
}

void drawScaleLabel(int cx, int cy, int outer_radius) {
  char scale_label[12];
  radar::formatCurrentRing3Label(scale_label, sizeof(scale_label));
  drawScaleLabelWithBackground(scale_label,
                               scaleLabelAnchorX(cx, outer_radius), cy);
}

template <typename Gfx>
void drawStaticGrid(Gfx& gfx) {
  initLabelMetrics();
  const DrawScope scope(gfx);
  displayFontEnsureLoaded(gfx);
  const int cx = radar::kCenterX;
  const int cy = radar::kCenterY;
  const int grid_r = radar::kGridOuterRadius;

  gfx.fillScreen(radar::kColorBackground);
  drawRings(cx, cy, grid_r);
  drawDegreeTicks(cx, cy, grid_r);
  drawRingLabels(cx, cy, grid_r);
  drawCrosshairs(cx, cy, grid_r, radar::kColorGrid);
  initPalette();
  runway::drawLargeAirportRunways(gfx);
  drawCenterDot(cx, cy);
  drawCardinalLabels();
  drawScaleLabel(cx, cy, grid_r);
  gfx.setTextDatum(textdatum_t::top_left);
}

bool ensureFrameSprite() {
  if (s_frame_ready) {
    return true;
  }
  s_frame.setColorDepth(16);
  if (!s_frame.createSprite(radar::kSize, radar::kSize)) {
    Serial.println("radar: frame sprite alloc failed");
    return false;
  }
  s_frame_ready = true;
  return true;
}

// Double-buffered frame: composite the grid AND aircraft into the off-screen
// sprite, then blit it to the panel in a single pushSprite. Because the panel
// is updated in one pass, labels never show an erase/redraw gap — no flicker.
void renderFrame() {
  drawStaticGrid(s_frame);  // opens its own DrawScope(s_frame)
  {
    const DrawScope scope(s_frame);
    drawRadarSweep(radar::g_sweep_angle);
    drawAircraft();
  }
  s_frame.pushSprite(0, 0);
  tft.setTextDatum(textdatum_t::top_left);
}

}  // namespace

void radarDisplayDraw() {
  initPalette();
  initLabelMetrics();

  if (ensureFrameSprite()) {
    renderFrame();
    return;
  }

  // Fallback when the sprite can't be allocated: draw straight to the panel.
  const DrawScope scope(tft);
  drawStaticGrid(tft);
  drawRadarSweep(radar::g_sweep_angle);
  drawAircraft();
  tft.setTextDatum(textdatum_t::top_left);
}

void radarDisplayRefreshAircraft() {
  initPalette();

  if (ensureFrameSprite()) {
    renderFrame();
    return;
  }

  radarDisplayDraw();
}

}  // namespace ui
