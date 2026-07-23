#include "services/adsb_client.h"

#include <HTTPClient.h>
#include <WiFiClientSecure.h>

#include <ArduinoJson.h>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <cstring>

#include "config.h"

namespace services::adsb {

namespace {

constexpr char kApiBase[] = "https://opendata.adsb.fi/api/v3/lat/";
constexpr float kKmPerNm = 1.852f;
constexpr unsigned long kRequestTimeoutMs = 10000;
/** Keep the last contacts through brief empty responses (feed hiccups). */
constexpr unsigned long kEmptyRetainMs = 10000;

Aircraft s_aircraft[kMaxAircraft];
size_t s_aircraft_count = 0;
unsigned long s_last_nonempty_ms = 0;
SemaphoreHandle_t s_aircraft_mutex = xSemaphoreCreateMutex();

float kmToNauticalMiles(float km) { return km / kKmPerNm; }

bool readJsonFloat(const JsonObject& obj, const char* key, float* out) {
  if (obj[key].is<float>() || obj[key].is<double>() || obj[key].is<int>()) {
    *out = obj[key].as<float>();
    return true;
  }
  return false;
}

float pickNoseHeading(const JsonObject& plane) {
  float v = 0.0f;
  if (readJsonFloat(plane, "true_heading", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "mag_heading", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "track", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "dir", &v)) {
    return v;
  }
  return 0.0f;
}

float pickTrackHeading(const JsonObject& plane) {
  float v = 0.0f;
  if (readJsonFloat(plane, "track", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "true_heading", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "mag_heading", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "dir", &v)) {
    return v;
  }
  return 0.0f;
}

float pickGroundSpeed(const JsonObject& plane) {
  float v = 0.0f;
  if (readJsonFloat(plane, "gs", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "tas", &v)) {
    return v;
  }
  if (readJsonFloat(plane, "ias", &v)) {
    return v;
  }
  return 0.0f;
}

bool isOnGround(const JsonObject& plane) {
  if (!plane["alt_baro"].is<const char*>()) {
    return false;
  }
  return strcmp(plane["alt_baro"].as<const char*>(), "ground") == 0;
}

void copyJsonStringTrimmed(const JsonObject& obj, const char* key, char* out,
                           size_t out_len) {
  out[0] = '\0';
  if (out_len == 0 || !obj[key].is<const char*>()) {
    return;
  }
  const char* s = obj[key].as<const char*>();
  size_t n = strnlen(s, out_len - 1);
  while (n > 0 && s[n - 1] == ' ') {
    --n;
  }
  memcpy(out, s, n);
  out[n] = '\0';
}

void formatAltitudeTag(const JsonObject& plane, char* out, size_t out_len) {
  out[0] = '\0';
  if (out_len == 0) {
    return;
  }

  if (plane["alt_baro"].is<const char*>()) {
    const char* s = plane["alt_baro"].as<const char*>();
    if (strcmp(s, "ground") == 0) {
      strncpy(out, "GND", out_len - 1);
      out[out_len - 1] = '\0';
      return;
    }
  }

  float alt = 0.0f;
  if (readJsonFloat(plane, "alt_baro", &alt) ||
      readJsonFloat(plane, "alt_geom", &alt)) {
    snprintf(out, out_len, "%d ft", static_cast<int>(lroundf(alt)));
  }
}

void fillTagFields(Aircraft* ac, const JsonObject& plane) {
  copyJsonStringTrimmed(plane, "flight", ac->callsign, sizeof(ac->callsign));
  if (ac->callsign[0] == '\0') {
    copyJsonStringTrimmed(plane, "hex", ac->callsign, sizeof(ac->callsign));
  }

  copyJsonStringTrimmed(plane, "t", ac->type, sizeof(ac->type));
  formatAltitudeTag(plane, ac->alt, sizeof(ac->alt));
}

}  // namespace

size_t copyAircraftList(Aircraft* dest, size_t max_count) {
  if (s_aircraft_mutex == NULL) {
    return 0;
  }
  // The writer only holds the mutex for a memcpy, so blocking here is bounded.
  xSemaphoreTake(s_aircraft_mutex, portMAX_DELAY);
  size_t count = s_aircraft_count;
  if (count > max_count) {
    count = max_count;
  }
  memcpy(dest, s_aircraft, count * sizeof(Aircraft));
  xSemaphoreGive(s_aircraft_mutex);
  return count;
}

bool fetchUpdate(double center_lat, double center_lon, float fetch_radius_km) {
  const float dist_nm = kmToNauticalMiles(fetch_radius_km);

  String url = kApiBase;
  url += String(center_lat, 6);
  url += "/lon/";
  url += String(center_lon, 6);
  url += "/dist/";
  url += String(dist_nm, 1);

  WiFiClientSecure client;
  client.setInsecure();

  HTTPClient http;
  if (!http.begin(client, url)) {
    Serial.println("adsb: http.begin failed");
    return false;
  }

  http.setConnectTimeout(kRequestTimeoutMs);
  http.setTimeout(kRequestTimeoutMs);
  const int code = http.GET();
  if (code != HTTP_CODE_OK) {
    Serial.printf("adsb: HTTP %d\n", code);
    http.end();
    return false;
  }

  // Parse straight from the socket with a field filter: only the keys we use
  // are ever allocated, so peak RAM stays small even over busy airspace.
  JsonDocument filter;
  JsonObject plane_filter = filter["ac"].add<JsonObject>();
  for (const char* key :
       {"hex", "flight", "t", "lat", "lon", "alt_baro", "alt_geom",
        "true_heading", "mag_heading", "track", "dir", "gs", "tas", "ias"}) {
    plane_filter[key] = true;
  }

  JsonDocument doc;
  const DeserializationError err =
      deserializeJson(doc, http.getStream(), DeserializationOption::Filter(filter));
  http.end();
  if (err) {
    Serial.printf("adsb: JSON parse error: %s\n", err.c_str());
    return false;
  }

  JsonArray ac = doc["ac"].as<JsonArray>();

  size_t n = 0;
  Aircraft temp_aircraft[kMaxAircraft];

  for (JsonObject plane : ac) {
    if (n >= kMaxAircraft) {
      break;
    }
    if (!plane["lat"].is<float>() || !plane["lon"].is<float>()) {
      continue;
    }
    if (isOnGround(plane) && !config::kAdsbShowGroundAircraft) {
      continue;
    }

    temp_aircraft[n].lat = plane["lat"].as<float>();
    temp_aircraft[n].lon = plane["lon"].as<float>();
    temp_aircraft[n].nose_deg = pickNoseHeading(plane);
    temp_aircraft[n].track_deg = pickTrackHeading(plane);
    temp_aircraft[n].gs_knots = pickGroundSpeed(plane);
    fillTagFields(&temp_aircraft[n], plane);
    ++n;
  }

  const unsigned long now_ms = millis();
  if (n == 0) {
    // Feed sometimes returns a blank list for one poll; keep the last
    // contacts briefly instead of blinking every plane off the scope.
    if (s_aircraft_count > 0 && now_ms - s_last_nonempty_ms < kEmptyRetainMs) {
      Serial.println("adsb: empty response — retaining previous contacts");
      return true;
    }
  } else {
    s_last_nonempty_ms = now_ms;
  }

  if (s_aircraft_mutex == NULL) {
    return false;
  }
  xSemaphoreTake(s_aircraft_mutex, portMAX_DELAY);
  s_aircraft_count = n;
  memcpy(s_aircraft, temp_aircraft, n * sizeof(Aircraft));
  xSemaphoreGive(s_aircraft_mutex);

  Serial.printf("adsb: %u aircraft\n", static_cast<unsigned>(n));
  return true;
}

}  // namespace services::adsb
