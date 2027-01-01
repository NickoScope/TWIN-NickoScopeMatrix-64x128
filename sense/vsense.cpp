// A Sense module that is not there, for the twin.
//
// The panel's firmware runs unchanged; this is what it finds on the header: a module that says HELLO, names its
// parts and answers as xiao/src of the firmware's repository does. The frames and the strip's light come from the
// firmware's own headers (fw/, copied word for word: link_proto.h, lights.h, light_code.h), so an effect looks here
// as it does on the strip.
//
// Its parts: i2c (a BME688 whose air the page sets), knob (the page's knob: with a module on the wire the panel does
// not read the header's), leds (the strip, drawn by the page), sense. No camera, no microphone, no radio and no
// firmware of its own: it does not say CAN_UPDATE, so the panel offers none.
#include "vsense.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include "fw/lights.h"

namespace {
const uint8_t kI2c = 1, kKnob = 2, kLeds = 3, kSelf = 4;       // by name, as module.cpp counts them
struct Part { uint8_t id; const char *name; char note[40]; bool changed; };

struct Sense {
  lnk::Reader reader;
  std::string out;
  uint32_t ms = 0, born = 0, helloMs = 0, partsMs = 0, airMs = 0, selfMs = 0, knobMs = 0, ledsMs = 0, frameMs = 0, welcomeMs = 0;
  bool     started = false, up = false, said = false;
  uint8_t  seq = 0;
  Part     parts[4] = {{kI2c, "i2c", "77 bme688", true}, {kKnob, "knob", "", true}, {kLeds, "leds", "off", true}, {kSelf, "sense", "a twin's", true}};
  // the air
  float temp = 22.5f, hum = 40, press = 1013, gas = 50, air = 90;
  // the knob: counts since the start
  uint16_t cw = 0, ccw = 0, press_ = 0, hold = 0;
  bool     down = false, held = false;                      // the switch, as xiao/src/knob.cpp times it
  uint32_t downAt = 0;
  uint32_t knobSum = 0;
  // the strip
  lnk::Light light = {};
  lnk::LightEnv env = {255, 127, 0xFFFF, 0, {}};
  uint8_t  bands[32] = {};
  uint32_t bandsMs = 0, t0 = 0;
  uint8_t  was = 0;
  lights::Memory memory;
  lightcode::Program *code[2] = {};
  uint8_t  codeNow = 0;
  uint16_t sum = 0, pieceSum = 0;
  uint8_t  next = 0;
  size_t   len = 0;
  char     text[lightcode::kSource + 1];
  uint8_t  rgb[lights::kMost * 3] = {};
  int      shown = 0, ma = 0;
  bool     darkSaid = false;

  void send(uint8_t type, const void *d, size_t n) {
    uint8_t f[lnk::kMaxData + 8];
    const size_t k = lnk::pack(f, sizeof f, type, seq++, d, n);
    out.append((const char *)f, k);
  }
  void say(uint8_t id, const char *what) {
    for (Part &p : parts) if (p.id == id && strncmp(p.note, what, sizeof p.note - 1)) { snprintf(p.note, sizeof p.note, "%s", what); p.changed = true; }
  }
  static lnk::Value value(const char *key, float v, const char *unit) {
    lnk::Value x = {};
    strncpy(x.key, key, sizeof x.key - 1);
    strncpy(x.unit, unit, sizeof x.unit - 1);
    x.v = v;
    return x;
  }
  void values(uint8_t id, const lnk::Value *v, uint8_t n) {
    uint8_t d[1 + 6 * sizeof(lnk::Value)];
    d[0] = id;
    memcpy(d + 1, v, n * sizeof(lnk::Value));
    send(lnk::VALUES, d, 1 + n * sizeof(lnk::Value));
  }

  void takeCode(const lnk::Frame &f) {                       // as xiao/src/leds.cpp
    lnk::LightCode c;
    const size_t head = sizeof c - sizeof c.text;
    if (f.n <= head || f.n > sizeof c) return;
    memcpy(&c, f.data, f.n);
    const size_t n = f.n - head;
    if (c.part == 0) { pieceSum = c.sum; next = 0; len = 0; }
    if (c.sum != pieceSum || c.part != next || len + n > (size_t)lightcode::kSource) return;
    memcpy(text + len, c.text, n);
    len += n;
    if (++next < c.parts) return;
    next = 255;
    text[len] = 0;
    if (pieceSum == sum || lnk::crc16((const uint8_t *)text, len) != pieceSum) return;
    const uint8_t spare = !codeNow;
    if (!code[spare]) code[spare] = new lightcode::Program();
    if (!code[spare]->compile(text)) { const char *e = code[spare]->error(); send(lnk::TEXT, e, strlen(e)); return; }
    sum = pieceSum;
    codeNow = spare;
    memory = lights::Memory();
  }
  void take(const lnk::Frame &f) {
    if (f.type == lnk::WELCOME && f.n >= sizeof(lnk::Welcome)) {
      if (f.data[0] != lnk::kProto) return;
      welcomeMs = lnk::moment(ms);
      up = true;
    } else if (f.type == lnk::LIGHT_CODE) takeCode(f);
    else if (f.type == lnk::LIGHT_MUSIC && f.n == 32) { memcpy(bands, f.data, 32); bandsMs = lnk::moment(ms); }
    else if (f.type == lnk::LIGHT_ENV && f.n >= 5 && f.n <= sizeof(lnk::LightEnv)) {
      lnk::LightEnv e = {};
      memcpy(&e, f.data, f.n);
      const int most = (int)(f.n - 5) / 3;
      if (e.n > most) e.n = (uint8_t)most;
      env = e;
    } else if (f.type == lnk::LIGHT && f.n >= sizeof(lnk::Light)) {
      lnk::Light l;
      memcpy(&l, f.data, sizeof l);
      if (l.effect >= lights::EFFECTS) l.effect = lights::OFF;
      if (said && !memcmp(&l, &light, sizeof l)) return;
      said = true;
      light = l;
      char t[40];
      if (l.effect == lights::OFF) snprintf(t, sizeof t, "off, %u LEDs", l.count);
      else snprintf(t, sizeof t, "%s #%02X%02X%02X %u%%, %u LEDs", lights::name(l.effect), l.r, l.g, l.b, l.bright, l.count);
      say(kLeds, t);
    }
  }

  // 50 frames a second, as the module's own task makes them. The first three seconds: red, green and blue on 15 LEDs.
  void frame() {
    const uint32_t age = ms - born;
    if (age < 3000) {
      memset(rgb, 0, sizeof rgb);
      for (int k = 0; k < 15; k++) rgb[k * 3 + age / 1000] = 60;
      shown = 15;
      return;
    }
    if (light.effect != was) { was = light.effect; t0 = ms; }
    if (light.effect == lights::OFF && !shown) { ma = 0; return; }
    float b[32];
    const bool hears = lights::hears(light.effect) || light.effect == lights::OWN;
    const bool music = hears && bandsMs && ms - bandsMs < 300;
    if (music) for (int i = 0; i < 32; i++) b[i] = bands[i] / 255.0f;
    memset(rgb, 0, sizeof rgb);
    ma = lights::frame(memory, light, ms - t0, music ? b : nullptr, rgb, code[codeNow], &env);
    int n = light.count;
    if (n < 1) n = 1;
    if (n > lights::kMost) n = lights::kMost;
    shown = light.effect == lights::OFF ? 0 : n;
  }

  void tick(uint32_t now) {
    ms = now;
    if (!started) { started = true; born = now; frameMs = now; t0 = now; light.count = 15; }
    lnk::Frame f;
    while (reader.idle(f)) take(f);
    if (up && ms - welcomeMs > lnk::kLostMs) up = false;
    if (ms - helloMs >= lnk::kHelloMs || !helloMs) {
      helloMs = lnk::moment(ms);
      lnk::Hello h = {};
      h.proto = lnk::kProto;
      h.can = lnk::CAN_KNOB | lnk::CAN_LEDS;
      h.upS = (ms - born) / 1000;
      h.rttUs = 300;
      h.bad = (uint16_t)reader.bad;
      strncpy(h.fw, "twin", sizeof h.fw - 1);
      send(lnk::HELLO, &h, sizeof h);
    }
    const bool all = ms - partsMs >= 10000 || !partsMs;
    if (all) partsMs = lnk::moment(ms);
    for (Part &p : parts) if (p.changed || all) {
      lnk::Module m = {};
      m.id = p.id; m.state = lnk::WORKING;
      strncpy(m.name, p.name, sizeof m.name - 1);
      strncpy(m.note, p.note, sizeof m.note - 1);
      send(lnk::MODULE, &m, sizeof m);
      p.changed = false;
    }
    if (ms - airMs >= 3000 || !airMs) {
      airMs = lnk::moment(ms);
      const lnk::Value v[] = {value("temp", temp, "C"), value("hum", hum, "%"), value("press", press, "hPa"), value("gas", gas, "kOhm"), value("air", air, "%")};
      values(kI2c, v, 5);
    }
    if (ms - selfMs >= 10000 || !selfMs) {
      selfMs = lnk::moment(ms);
      const lnk::Value v[] = {value("chip", 40, "C"), value("up", (ms - born) / 1000.0f, "s")};
      values(kSelf, v, 2);
    }
    if (down && !held && ms - downAt >= 1000) { held = true; hold = (uint16_t)(hold + 1); }
    const uint32_t s = (uint32_t)cw + ccw + press_ + hold;
    if (s != knobSum || ms - knobMs >= 250) {
      knobSum = s; knobMs = ms;
      const lnk::Knob k = {cw, ccw, press_, hold};
      send(lnk::KNOB, &k, sizeof k);
    }
    if (ms - frameMs > 1000) frameMs = ms - 20;               // the machine stood still: no hundred frames at once
    while (ms - frameMs >= 20) { frameMs += 20; frame(); }
    if (ms - ledsMs >= 5000 && (ma || !darkSaid)) {
      ledsMs = ms; darkSaid = !ma;
      const lnk::Value v[] = {value("current", (float)ma, "mA")};
      values(kLeds, v, 1);
    }
  }
};
}  // namespace

extern "C" {
void *vsense_new(void) { return new Sense(); }
void vsense_free(void *s) { Sense *x = (Sense *)s; if (x) { delete x->code[0]; delete x->code[1]; } delete x; }
void vsense_feed(void *s, const uint8_t *p, size_t n) {
  Sense &x = *(Sense *)s;
  lnk::Frame f;
  for (size_t i = 0; i < n; i++) if (x.reader.feed(p[i], f)) x.take(f);
}
size_t vsense_tick(void *s, uint32_t ms, uint8_t *out, size_t cap) {
  Sense &x = *(Sense *)s;
  x.tick(ms);
  const size_t n = x.out.size() < cap ? x.out.size() : cap;
  memcpy(out, x.out.data(), n);
  x.out.erase(0, n);
  return n;
}
int vsense_strip(void *s, uint8_t *rgb, int cap) {
  Sense &x = *(Sense *)s;
  const int n = x.shown < cap ? x.shown : cap;
  memcpy(rgb, x.rgb, (size_t)n * 3);
  return n;
}
void vsense_knob(void *s, int turns, int press, int hold) {
  Sense &x = *(Sense *)s;
  if (turns > 0) x.cw = (uint16_t)(x.cw + turns); else x.ccw = (uint16_t)(x.ccw - turns);
  x.press_ = (uint16_t)(x.press_ + press);
  x.hold = (uint16_t)(x.hold + hold);
}
void vsense_sw(void *s, int down) {
  Sense &x = *(Sense *)s;
  if ((down != 0) == x.down) return;
  x.down = down != 0;
  if (x.down) { x.downAt = x.ms; x.held = false; }
  else if (!x.held && x.ms - x.downAt < 500) x.press_ = (uint16_t)(x.press_ + 1);
}
int vsense_set(void *s, const char *key, float v) {
  Sense &x = *(Sense *)s;
  if (v != v) return 0;
  float *to = !strcmp(key, "temp") ? &x.temp : !strcmp(key, "hum") ? &x.hum : !strcmp(key, "press") ? &x.press : !strcmp(key, "gas") ? &x.gas : !strcmp(key, "air") ? &x.air : nullptr;
  if (!to) return 0;
  *to = v;
  x.airMs = 0;                                               // said at the next turn
  return 1;
}
size_t vsense_state(void *s, char *json, size_t cap) {
  Sense &x = *(Sense *)s;
  char note[40];
  size_t k = 0;
  for (const char *p = x.parts[2].note; *p && k < sizeof note - 1; p++) if (*p != '"' && *p != '\\' && (unsigned char)*p >= 0x20) note[k++] = *p;
  note[k] = 0;
  const int n = snprintf(json, cap, "{\"up\":%s,\"leds\":%d,\"ma\":%d,\"light\":\"%s\",\"temp\":%.1f,\"hum\":%.0f,\"press\":%.0f,\"gas\":%.0f,\"air\":%.0f}",
                         x.up ? "true" : "false", x.shown, x.ma, note, x.temp, x.hum, x.press, x.gas, x.air);
  return n < 0 ? 0 : (size_t)n < cap ? (size_t)n : cap - 1;
}
}
