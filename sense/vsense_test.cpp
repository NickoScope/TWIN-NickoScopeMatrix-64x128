// The virtual Sense against a panel played here: c++ -std=c++17 vsense_test.cpp vsense.cpp -o t && ./t
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "fw/lights.h"
#include "vsense.h"
static int hellos, parts, knobs, vals; static lnk::Knob knob; static float temp; static char ledsNote[40]; static uint16_t can;
static void read(lnk::Reader &r, const uint8_t *p, size_t n) {
  lnk::Frame f;
  for (size_t i = 0; i < n; i++) if (r.feed(p[i], f)) {
    if (f.type == lnk::HELLO) { hellos++; lnk::Hello h; memcpy(&h, f.data, sizeof h); can = h.can; assert(h.proto == lnk::kProto); }
    if (f.type == lnk::MODULE) { parts++; lnk::Module m; memcpy(&m, f.data, sizeof m); if (!strcmp(m.name, "leds")) strcpy(ledsNote, m.note); }
    if (f.type == lnk::KNOB) { knobs++; memcpy(&knob, f.data, sizeof knob); }
    if (f.type == lnk::VALUES) { vals++; lnk::Value v; memcpy(&v, f.data + 1, sizeof v); if (!strcmp(v.key, "temp")) temp = v.v; }
  }
}
int main() {
  void *s = vsense_new();
  lnk::Reader r; uint8_t out[8192], f[256], rgb[144 * 3];
  uint32_t ms = 1000;
  auto run = [&](uint32_t to) { for (; ms < to; ms += 5) read(r, out, vsense_tick(s, ms, out, sizeof out)); };
  run(1500);
  assert(vsense_strip(s, rgb, 144) == 15 && rgb[0] == 60 && rgb[1] == 0);          // red first
  run(2600); assert(rgb[0] == 60); vsense_strip(s, rgb, 144); assert(rgb[1] == 60 && rgb[0] == 0);   // then green
  run(5000);
  assert(hellos >= 3 && parts >= 4 && vals >= 2 && r.bad == 0 && (can & lnk::CAN_LEDS) && (can & lnk::CAN_KNOB) && !(can & lnk::CAN_UPDATE));
  assert(vsense_strip(s, rgb, 144) == 0);                                          // dark until the panel speaks
  const lnk::Welcome w = {lnk::kProto, 0, 5};
  vsense_feed(s, f, lnk::pack(f, sizeof f, lnk::WELCOME, 0, &w, sizeof w));
  const lnk::Light l = {lights::RAINBOW, 255, 0, 0, 0, 0, 255, 80, 50, 30, 0};
  vsense_feed(s, f, lnk::pack(f, sizeof f, lnk::LIGHT, 1, &l, sizeof l));
  run(6000);
  assert(vsense_strip(s, rgb, 144) == 30);
  int lit = 0, differ = 0; for (int i = 0; i < 30; i++) { lit += rgb[i * 3] + rgb[i * 3 + 1] + rgb[i * 3 + 2] > 0; differ += memcmp(rgb, rgb + i * 3, 3) != 0; }
  assert(lit == 30 && differ > 20);
  assert(strstr(ledsNote, "rainbow") && strstr(ledsNote, "30 LEDs"));
  const char *code = "led: r = x; g = 0; b = 1 - x;";
  lnk::LightCode c = {}; c.sum = lnk::crc16((const uint8_t *)code, strlen(code)); c.part = 0; c.parts = 1; memcpy(c.text, code, strlen(code));
  vsense_feed(s, f, lnk::pack(f, sizeof f, lnk::LIGHT_CODE, 2, &c, 4 + strlen(code)));
  lnk::Light o = l; o.effect = lights::OWN; o.bright = 100;
  vsense_feed(s, f, lnk::pack(f, sizeof f, lnk::LIGHT, 3, &o, sizeof o));
  run(6500);
  vsense_strip(s, rgb, 144);
  assert(rgb[2] > rgb[0] && rgb[29 * 3] > rgb[29 * 3 + 2]);                        // blue on the left, red on the right
  const int k0 = knobs; vsense_knob(s, 2, 0, 0); vsense_knob(s, -1, 1, 0); run(6520);
  assert(knobs > k0 && knob.cw == 2 && knob.ccw == 1 && knob.press == 1 && knob.hold == 0);
  assert(vsense_set(s, "temp", 31.5f) == 1 && vsense_set(s, "nothing", 1) == 0); run(6600); assert(temp == 31.5f);
  vsense_sw(s, 1); run(6650); vsense_sw(s, 0); run(6700); assert(knob.press == 2 && knob.hold == 0);
  vsense_sw(s, 1); run(7800); assert(knob.hold == 1); vsense_sw(s, 0); run(7900); assert(knob.press == 2 && knob.hold == 1);
  lnk::Light off = l; off.effect = lights::OFF; vsense_feed(s, f, lnk::pack(f, sizeof f, lnk::LIGHT, 4, &off, sizeof off)); run(8000);
  assert(vsense_strip(s, rgb, 144) == 0);
  char j[300]; vsense_state(s, j, sizeof j); puts(j);
  vsense_free(s);
  puts("vsense: all well");
}
