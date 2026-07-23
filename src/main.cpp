/**
 * Plane Radar — WiFi setup, then radar UI on the round GC9A01 display.
 */

#include <Arduino.h>
#include <WiFi.h>

#include "config.h"
#include "hardware/display.h"
#include "services/adsb_client.h"
#include "services/radar_location.h"
#include "services/wifi_setup.h"
#include "ui/radar_display.h"
#include "ui/radar_range.h"
#include "ui/radar_theme.h"
#include "ui/status_screens.h"

namespace {

bool g_radar_visible = false;
unsigned long g_wifi_down_since = 0;
unsigned long g_last_reconnect_ms = 0;
unsigned long g_last_adsb_fetch_ms = 0;
unsigned long g_last_sweep_draw_ms = 0;

void showRadarIfConnected() {
  if (WiFi.status() != WL_CONNECTED) {
    g_radar_visible = false;
    return;
  }
  ui::radarDisplayDraw();
  g_radar_visible = true;
}

void onRangeTap() {
  ui::radar::rangeNext();
  char range_label[12];
  ui::radar::formatCurrentRing3Label(range_label, sizeof(range_label));
  Serial.printf("Range: %s (outer ~%.0f km)\n", range_label,
                ui::radar::rangeCurrent().outer_km);

  if (g_radar_visible && WiFi.status() == WL_CONNECTED) {
    ui::radarDisplayDraw();
  }
}

void handleBootButton() {
  static unsigned long s_last_tap_ms = 0;
  static int s_tap_count = 0;

  bootButtonPollLongPress();
  if (bootButtonConsumeTap()) {
    s_tap_count++;
    s_last_tap_ms = millis();
  }

  if (s_tap_count > 0 && millis() - s_last_tap_ms > 250) {
    if (s_tap_count == 1) {
      onRangeTap();
    } else if (s_tap_count >= 2) {
      ui::radar::themeNext();
      if (g_radar_visible && WiFi.status() == WL_CONNECTED) {
        ui::radarDisplayDraw();
      }
    }
    s_tap_count = 0;
  }
}

TaskHandle_t g_fetch_task_handle = NULL;

void fetchAdsbTask(void* parameter) {
  while (true) {
    if (WiFi.status() == WL_CONNECTED && g_radar_visible) {
      const float fetch_km = ui::radar::fetchRadiusKm();
      services::adsb::fetchUpdate(services::location::lat(),
                                  services::location::lon(), fetch_km);
    }
    vTaskDelay(pdMS_TO_TICKS(config::kAdsbFetchIntervalMs));
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("Plane Radar");

  bootButtonInit();
  displayInit();
  statusScreenSplash();
  if (wifiShowsSetupScreenOnBoot()) {
    statusScreenPortal();
  }
  services::location::init();
  ui::radar::rangeInit();
  ui::radar::themeInit();

  xTaskCreate(
    fetchAdsbTask,
    "fetch_adsb",
    12288,
    NULL,
    1,
    &g_fetch_task_handle
  );

  if (wifiSetupConnect()) {
    showRadarIfConnected();
  }
}

void loop() {
  handleBootButton();
  wifiLoop();

  if (g_radar_visible && WiFi.status() == WL_CONNECTED &&
      millis() - g_last_sweep_draw_ms >= 40) {
    g_last_sweep_draw_ms = millis();
    ui::radar::g_sweep_angle += 3.0f;
    if (ui::radar::g_sweep_angle >= 360.0f) {
      ui::radar::g_sweep_angle -= 360.0f;
    }
    ui::radarDisplayRefreshAircraft();
  }

  if (WiFi.status() != WL_CONNECTED) {
    if (g_radar_visible) {
      Serial.println("WiFi lost — will reconnect");
      g_radar_visible = false;
    }

    if (g_wifi_down_since == 0) {
      g_wifi_down_since = millis();
    }

    const unsigned long down_ms = millis() - g_wifi_down_since;
    if (down_ms >= config::kWifiDownGraceMs &&
        millis() - g_last_reconnect_ms >= config::kWifiReconnectIntervalMs) {
      g_last_reconnect_ms = millis();
      if (wifiReconnect()) {
        g_wifi_down_since = 0;
        showRadarIfConnected();
      }
    }
  } else {
    g_wifi_down_since = 0;
    if (!g_radar_visible) {
      showRadarIfConnected();
    }
  }

  delay(10);
}
