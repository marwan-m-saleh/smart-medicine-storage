// Host tests for the control and formatting code in sketch/sketch.ino.
// HOST_TEST removes everything that needs an ESP32.
#define HOST_TEST
#include "../sketch/sketch.ino"

static int failures = 0, checks = 0;
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; \
  printf("FAIL line %d: %s\n", __LINE__, #x); } } while (0)

static bool near(float a, float b) { return fabsf(a - b) < 0.01f; }
static int request(const char* s) { return parseRequest((const uint8_t*)s, strlen(s)); }

// Feeds one manual reading every SAMPLE_MS.
struct Rig {
  Controller c;
  uint32_t now = 0;
  void read(float t, float rh = 55) { now += SAMPLE_MS; c.sample(t, rh, now, false); }
};

static void hysteresis() {
  Rig r;
  r.read(5);    CHECK(r.c.f.alarms == 0 && !r.c.f.cooling);
  r.read(8);    CHECK(r.c.f.alarms == 0 && !r.c.f.cooling);
  r.read(10);   CHECK(r.c.f.alarms == HOT && r.c.f.cooling);
  r.read(7);    CHECK(r.c.f.alarms == 0 && r.c.f.cooling);
  r.read(5);    CHECK(r.c.f.alarms == 0 && !r.c.f.cooling);
  r.read(2);    CHECK(r.c.f.alarms == 0);
  r.read(-3);   CHECK(r.c.f.alarms == COLD && !r.c.f.cooling);
}

static void doorTimer() {
  Rig r;
  r.read(5);
  uint32_t t = r.now;
  r.c.scan(true, t);
  r.c.scan(true, t + 39);  CHECK(!r.c.f.open);
  r.c.scan(true, t + 40);  CHECK(r.c.f.open);
  uint32_t opened = t + 40;
  r.c.scan(true, opened + DOOR_MS);      CHECK(!(r.c.f.alarms & DOOR));
  r.c.scan(true, opened + DOOR_MS + 1);  CHECK(r.c.f.alarms & DOOR);
  r.c.scan(false, opened + DOOR_MS + 2);
  r.c.scan(false, opened + DOOR_MS + 42);
  CHECK(!r.c.f.open && r.c.f.alarms == 0);

  // A bounce shorter than the debounce time is ignored.
  Door d;
  d.scan(true, 100); d.scan(false, 120); d.scan(false, 200);
  CHECK(!d.open);

  // The timer survives millis() wrapping around.
  Door w;
  w.scan(true, 0xFFFFFF00u); w.scan(true, 0xFFFFFF28u);
  CHECK(w.open && !w.late(0xFFFFFF28u + DOOR_MS) && w.late(0xFFFFFF28u + DOOR_MS + 1));
}

static void combinedAlarmsAndFault() {
  Rig r;
  r.read(10);
  r.c.scan(true, r.now); r.c.scan(true, r.now + 40);
  r.now += 12000; r.c.scan(true, r.now);
  CHECK(r.c.f.alarms == (HOT | DOOR));
  CHECK(!strcmp(r.c.f.advice(), "close_door"));
  r.read(5);        CHECK(r.c.f.alarms == DOOR);
  uint16_t n = r.c.report.n;
  r.read(NAN);      CHECK(r.c.f.alarms == (FAULT | DOOR) && !r.c.f.cooling);
  CHECK(r.c.report.n == n);          // bad reading excluded
  r.c.scan(false, r.now); r.c.scan(false, r.now + 40);
  CHECK(r.c.f.alarms == FAULT);
  r.read(5);        CHECK(r.c.f.alarms == 0);
  r.read(5, 101);   CHECK(r.c.f.alarms == FAULT);
}

static void windowSummary() {
  // Entry 3 of the report: seven readings of 5 C and three of 10 C.
  Rig r;
  for (int i = 0; i < 7; i++) r.read(5);
  for (int i = 0; i < 3; i++) r.read(10);
  Frame f = r.c.take(true, r.now);
  CHECK(f.window.n == 10 && near(f.window.mean(), 6.5f));
  CHECK(near(f.window.lo, 5) && near(f.window.hi, 10) && f.window.seen == HOT);
  CHECK(r.c.cloud.n == 0 && r.c.report.n == 10);   // windows are independent
}

static void trendEstimate() {
  Rig r;
  r.read(5); r.read(5.5f); r.read(6); r.read(6.5f);
  CHECK(near(r.c.f.eta, 6));
  CHECK(!r.c.f.cooling);
  r.read(6.4f);
  CHECK(!isfinite(r.c.f.eta));
}

static void thermalModel() {
  Controller c;
  uint32_t now = SAMPLE_MS;
  c.sample(5, 55, now, true);
  CHECK(near(c.f.t, 9.5f) && c.f.cooling && near(c.f.raw, 5));
  now += SAMPLE_MS; c.sample(5, 55, now, true);
  CHECK(near(c.f.t, 9.0f));
  now += SAMPLE_MS; c.sample(5, 55, now, false);
  CHECK(near(c.f.t, 5) && c.report.n == 1);        // modes never share a window
}

static void formats() {
  Rig r;
  r.read(NAN);
  char buf[580], a[17], b[17];
  CHECK(r.c.latest().json(buf, sizeof buf, 10));
  CHECK(strstr(buf, "\"tempC\":null") && !strstr(buf, "nan"));
  CHECK(!r.c.latest().json(buf, 40, 10));           // truncation is reported
  CHECK(r.c.latest().cloudForm(buf, sizeof buf) && !strstr(buf, "field1="));
  r.read(5);
  CHECK(r.c.latest().cloudForm(buf, sizeof buf) && strstr(buf, "field1=5.00&field2=55.00&"));
  r.c.f.display(a, b);
  CHECK(!strcmp(a, "M  5.0C RH 55%") && !strcmp(b, "OK    SHUT C:0"));
}

static void requestsAndReplies() {
  CHECK(request("{\"interval\":6}") == 6);
  CHECK(request(" { \"interval\" : 120 } ") == 120);
  CHECK(request("{\"get\":\"status\"}") == 0);
  CHECK(request("{\"interval\":1}") == -1 && request("{\"interval\":121}") == -1);
  CHECK(request("{\"interval\":06}") == -1 && request("{\"interval\":1 0}") == -1);
  CHECK(request("{\"interval\":6.5}") == -1 && request("{\"interval\":-6}") == -1);
  CHECK(request("") == -1 && request("hello") == -1);
  CHECK(accepted(200, "4") && accepted(200, "12\r\n"));
  CHECK(!accepted(200, "0") && !accepted(400, "4") && !accepted(200, "4x"));
}

static void simulatedDay() {
  // 24 hours of controller time with the thermal model and a door cycle.
  Controller c;
  bool sane = true, cooled = false, rested = false;
  const uint32_t day = 24u * 3600u * 1000u;
  for (uint32_t now = 20; now <= day; now += 20) {
    c.scan(now % 600000 < 15000, now);
    if (now % SAMPLE_MS == 0) {
      c.sample(5, 55, now, true);
      sane = sane && c.f.valid && c.f.t >= 3 && c.f.t <= 22;
      cooled |= c.f.cooling; rested |= !c.f.cooling;
    }
    if (now - c.cloudTime >= CLOUD_MS) sane = sane && c.take(true, now).window.n > 0;
  }
  CHECK(sane && cooled && rested);
}

int main() {
  hysteresis(); doorTimer(); combinedAlarmsAndFault(); windowSummary();
  trendEstimate(); thermalModel(); formats(); requestsAndReplies(); simulatedDay();
  printf("%d checks, %d failures\n", checks, failures);
  return failures != 0;
}
