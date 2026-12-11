// Self-balancing robot: ESP32-S3 + MPU-6050 + L298N + 2x TT motor
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <LittleFS.h>
#include <esp_system.h>
#include <stdarg.h>
#include "math3d.h"
#include "tuner.h"
#include "web_page.h"

// ---------- pins (from the wiring diagram) ----------
const int PIN_ENA = 4, PIN_IN1 = 5, PIN_IN2 = 6;     // left motor
const int PIN_IN3 = 15, PIN_IN4 = 16, PIN_ENB = 7;   // right motor
const int PIN_SDA = 9, PIN_SCL = 8;
const uint8_t MPU = 0x68;

// ---------- constants ----------
// Your phone hotspot (2.4 GHz). Leave HOTSPOT_SSID empty to use only the robot's own WiFi.
const char *HOTSPOT_SSID = "";
const char *HOTSPOT_PASS = "";
const char *AP_SSID = "BalanceBot";
const char *AP_PASS = "balance123";
const uint32_t LOOP_US = 5000;        // 200 Hz
const float DT = LOOP_US * 1e-6f;
const float FILTER_TAU = 0.5f;        // complementary filter time constant (s)
const float FALL_DEG = 35.0f;
const bool AUTO_OFF = true;           // true = motors stop by themselves after a fall
const int PWM_HZ = 1000;           // lower frequency = more torque on L298N + TT motors

// ---------- saved settings ----------
struct Config {
  uint32_t magic;
  Vec3 gyroBias, up, fwd, left, accUp;
  bool gyroOk, axisOk, zeroOk;
  int invL, invR;          // +1 or -1
  int dbL, dbR;            // PWM where the wheel starts to turn
  float kp, ki, kd, sp;    // sp = balance angle (deg)
  int maxPwm;              // limits voltage on the TT motors
  float bestTime, bestKp, bestKi, bestKd, bestSp;
  uint32_t attempt;
};
const uint32_t MAGIC = 0xBA1A0001;
const int MOTOR_REV = 2;
Config cfg;
Preferences prefs;

void defaults() {
  cfg = {};
  cfg.magic = MAGIC;
  cfg.invL = cfg.invR = 1;
  cfg.dbL = cfg.dbR = 70;
  cfg.kp = 18; cfg.ki = 0; cfg.kd = 0.6f;
  cfg.maxPwm = 220;
}
void saveCfg() { prefs.putBytes("cfg", &cfg, sizeof(cfg)); }

// ---------- logging ----------
SemaphoreHandle_t logMux, fsMux;
QueueHandle_t cmdQ;
String logBuf;
char statusLine[120] = "booting";

void say(const char *fmt, ...) {
  char b[300];
  va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  Serial.println(b);
  xSemaphoreTake(logMux, portMAX_DELAY);
  logBuf += b; logBuf += '\n';
  if (logBuf.length() > 5000) logBuf.remove(0, logBuf.length() - 4000);
  xSemaphoreGive(logMux);
}

// ---------- motors ----------
void pwmSetup(int pin, int ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, PWM_HZ, 8, ch);
#else
  ledcSetup(ch, PWM_HZ, 8);
  ledcAttachPin(pin, ch);
#endif
}
void pwmOut(int pin, int ch, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(ch, duty);
#endif
}
// speed: -255..255, positive = robot drives forward
void motor(int pinA, int pinB, int en, int ch, int speed) {
  digitalWrite(pinA, speed > 0);
  digitalWrite(pinB, speed < 0);
  pwmOut(en, ch, min(abs(speed), 255));
}
void motorL(int s) { motor(PIN_IN1, PIN_IN2, PIN_ENA, 0, s * cfg.invL); }
void motorR(int s) { motor(PIN_IN3, PIN_IN4, PIN_ENB, 1, s * cfg.invR); }
void motorsOff() { motorL(0); motorR(0); }

// Adds each motor's deadband and applies the PWM limit
int shape(float u, int db, int limit) {
  if (fabsf(u) < 0.5f) return 0;
  int p = min((int)(fabsf(u) + db), limit);
  return u > 0 ? p : -p;
}

// ---------- MPU-6050 ----------
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool mpuBytes(uint8_t reg, uint8_t *buf, int n) {
  Wire.beginTransmission(MPU); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
bool mpuInit() {
  bool ok = mpuWrite(0x6B, 0x01);   // wake, gyro clock
  delay(50);
  ok &= mpuWrite(0x1A, 0x03);       // 42 Hz low-pass
  ok &= mpuWrite(0x1B, 0x08);       // +-500 deg/s
  ok &= mpuWrite(0x1C, 0x00);       // +-2 g
  return ok;
}
// acc in g, gyro in deg/s (raw, bias not removed)
bool mpuRead(Vec3 &a, Vec3 &g) {
  uint8_t b[14];
  if (!mpuBytes(0x3B, b, 14)) return false;
  auto v = [&](int i) { return (float)(int16_t)((b[i] << 8) | b[i + 1]); };
  a = {v(0) / 16384.f, v(2) / 16384.f, v(4) / 16384.f};
  g = {v(8) / 65.5f, v(10) / 65.5f, v(12) / 65.5f};
  return true;
}

// Average n samples; stdG = gyro noise / movement
bool average(int n, Vec3 &acc, Vec3 &gyr, float &stdG) {
  Vec3 sa{0,0,0}, sg{0,0,0}; float sq = 0; int got = 0;
  for (int i = 0; i < n; i++) {
    Vec3 a, g;
    if (mpuRead(a, g)) {
      sa = {sa.x+a.x, sa.y+a.y, sa.z+a.z};
      sg = {sg.x+g.x, sg.y+g.y, sg.z+g.z};
      sq += dot(g, g); got++;
    }
    delay(4);
  }
  if (got < n * 9 / 10) return false;
  acc = scale(sa, 1.f / got); gyr = scale(sg, 1.f / got);
  stdG = sqrtf(fmaxf(0, sq / got - dot(gyr, gyr)));
  return true;
}

// ---------- state ----------
enum Mode { IDLE, ARMED, RUN, LIFT, RAMP, PULSE };
Mode mode = IDLE;
float angle = 0, rate = 0, integral = 0, pidOut = 0;
bool angleInit = false;
int i2cErrors = 0, i2cStreak = 0;
uint32_t modeStart = 0, readySince = 0;
int rampSide = 0, rampPwm = 0;
const char *fellEnd = nullptr;        // set at the first fall of a run
uint32_t fellMs = 0;
Tuner tuner;
bool autoTune = false;
const uint32_t AUTO_GOAL_MS = 20000;  // auto-tune ends when a run lasts this long
float lastDur = 0, lastRms = 0, lastMeanOut = 0;

// ---------- run recording ----------
struct Sample { uint32_t ms; float angle, rate, out; };
const int NS = 2000;                 // last 20 s at 100 Hz
Sample samples[NS];
int sHead = 0, sCount = 0;

struct Stats {
  uint32_t n, nNear, satNear, crossings;
  float sumErr, sumSq, sumOut;
  int lastSide;
  uint32_t maxLoopUs;
} st;

// suggestion produced by the last run
char sugKey[4] = "";
float sugVal = 0;
int fallStreak = 0;                  // +n forward falls in a row, -n backward

void suggest(const char *k, float v) { strlcpy(sugKey, k, sizeof(sugKey)); sugVal = v; }

String diagnose(const char *end, float dur, float rms, float meanOut,
                float satPct, float hz) {
  suggest("", 0);
  if (!strcmp(end, "I2C"))
    return "Sensor stopped answering. Check SDA/SCL/GND, keep them away from motor wires. Do not tune yet.";
  if (dur < 0.4f)
    return "Run too short to judge. Hold it closer to upright and let go gently. If it always jumps away, do the lift test.";
  if (hz >= 4.0f) {
    if (rms < 2.0f) { suggest("kd", cfg.kd * 0.75f); return "Fast buzzing/jitter: Kd too high (amplifying noise)."; }
    suggest("kp", cfg.kp * 0.8f); return "Fast, large vibration: Kp too high.";
  }
  if (hz >= 0.7f && rms > 3.0f && st.crossings >= 3) {
    if (cfg.kd < 2.5f) { suggest("kd", cfg.kd * 1.3f); return "Swinging back and forth: needs more damping (Kd)."; }
    suggest("kp", cfg.kp * 0.85f); return "Still swinging with high Kd: lower Kp.";
  }
  if (abs(fallStreak) >= 3) {
    suggest("sp", cfg.sp - (fallStreak > 0 ? 1.0f : -1.0f));
    return "Falls to the same side 3+ times: balance point is off.";
  }
  if (dur >= 1.5f && fabsf(meanOut) > 0.2f) {
    float step = fabsf(meanOut) > 0.4f ? 1.0f : 0.5f;
    suggest("sp", cfg.sp - (meanOut > 0 ? step : -step));
    return meanOut > 0 ? "Keeps driving forward: balance point too far forward."
                       : "Keeps driving backward: balance point too far back.";
  }
  if (!strncmp(end, "FALL", 4) && st.crossings <= 2) {
    if (satPct > 30) {
      if (cfg.maxPwm < 220) { suggest("max", cfg.maxPwm + 20); return "Motors at their limit while nearly upright: allow more PWM."; }
      return "Motors at max and still falls. Charge battery, or move the battery higher (falls slower).";
    }
    suggest("kp", cfg.kp * 1.3f); return "Falls without swinging back: Kp too low.";
  }
  if (dur >= 20) {
    if (cfg.ki == 0) { suggest("ki", 40); return "Stable. Optional: add a little Ki to reduce lean."; }
    return "Stable. Tuning is good.";
  }
  if (rms > 3.0f) { suggest("kp", cfg.kp * 1.15f); return "Responds but sluggish: a bit more Kp."; }
  return "No clear fault. Run again for 20 s or more.";
}

void appendLine(const char *path, const char *line, const char *header) {
  xSemaphoreTake(fsMux, portMAX_DELAY);
  bool fresh = !LittleFS.exists(path);
  File f = LittleFS.open(path, "a");
  if (f) { if (fresh) f.println(header); f.println(line); f.close(); }
  xSemaphoreGive(fsMux);
}
const char *HIST_HDR = "attempt,end,seconds,kp,ki,kd,sp,max,dbL,dbR,meanErr,rmsErr,meanOut,satPct,swingHz,i2cErr,maxLoopUs,verdict";

void finishRun(const char *end) {
  motorsOff();
  mode = IDLE;
  prefs.putBool("running", false);
  float dur = ((fellEnd ? fellMs : millis()) - modeStart) / 1000.f;
  float n = max((uint32_t)1, st.n);
  float meanErr = st.sumErr / n, rms = sqrtf(st.sumSq / n);
  float meanOut = st.sumOut / n / cfg.maxPwm;
  float satPct = 100.f * st.satNear / max((uint32_t)1, st.nNear);
  float hz = dur > 0.1f ? st.crossings / 2.f / dur : 0;

  if (!strcmp(end, "FALL_FWD")) fallStreak = fallStreak > 0 ? fallStreak + 1 : 1;
  else if (!strcmp(end, "FALL_BACK")) fallStreak = fallStreak < 0 ? fallStreak - 1 : -1;
  else fallStreak = 0;

  if (dur > cfg.bestTime && strcmp(end, "I2C")) {
    cfg.bestTime = dur; cfg.bestKp = cfg.kp; cfg.bestKi = cfg.ki;
    cfg.bestKd = cfg.kd; cfg.bestSp = cfg.sp;
  }
  lastDur = dur; lastRms = rms; lastMeanOut = meanOut;
  String why = diagnose(end, dur, rms, meanOut, satPct, hz);

  say("--- attempt %u: %s after %.1f s ---", (unsigned)cfg.attempt, end, dur);
  say("meanErr %.2f  rms %.2f  meanOut %.0f%%  saturated %.0f%%  swing %.1f Hz  i2cErr %d  maxLoop %u us",
      meanErr, rms, meanOut * 100, satPct, hz, i2cErrors, (unsigned)st.maxLoopUs);
  say("%s", why.c_str());
  if (sugKey[0] && !autoTune) say("NEXT: set %s to %.2f (send 'apply')", sugKey, sugVal);
  say("best so far: %.1f s (kp %.1f ki %.1f kd %.2f sp %.2f)",
      cfg.bestTime, cfg.bestKp, cfg.bestKi, cfg.bestKd, cfg.bestSp);

  char line[420];
  snprintf(line, sizeof(line),
    "%u,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d,%d,%.2f,%.2f,%.2f,%.0f,%.2f,%d,%u,\"%s\"",
    (unsigned)cfg.attempt, end, dur, cfg.kp, cfg.ki, cfg.kd, cfg.sp, cfg.maxPwm,
    cfg.dbL, cfg.dbR, meanErr, rms, meanOut, satPct, hz, i2cErrors,
    (unsigned)st.maxLoopUs, why.c_str());
  appendLine("/history.csv", line, HIST_HDR);

  xSemaphoreTake(fsMux, portMAX_DELAY);
  File f = LittleFS.open("/lastrun.csv", "w");
  if (f) {
    f.println("ms,angle,rate,out");
    for (int i = 0; i < sCount; i++) {
      Sample &s = samples[(sHead - sCount + i + NS) % NS];
      f.printf("%u,%.2f,%.1f,%.0f\n", (unsigned)s.ms, s.angle, s.rate, s.out);
    }
    f.close();
  }
  xSemaphoreGive(fsMux);
  saveCfg();
}

void useGains(const float *v) { cfg.sp = v[0]; cfg.kp = v[1]; cfg.kd = v[2]; cfg.ki = v[3]; saveCfg(); }

// Leave auto-tune and go back to the best settings it found
void endTune() {
  if (!autoTune) return;
  autoTune = false;
  useGains(tuner.best);
  say("auto-tune ended after %d runs. Kept: sp %.2f kp %.2f kd %.2f ki %.2f",
      tuner.count, cfg.sp, cfg.kp, cfg.kd, cfg.ki);
}

void stopAll() {
  if (mode == RUN) finishRun(fellEnd ? fellEnd : "STOPPED");
  else { motorsOff(); mode = IDLE; }
  endTune();
}

// Called after a finished run while auto-tuning
void tuneStep(const char *end) {
  if (!strcmp(end, "TIME")) {
    say("GOAL REACHED: stayed up %.0f s", lastDur);
    for (int k = 0; k < Tuner::N; k++) tuner.best[k] = tuner.trial[k];
    endTune();
    return;
  }
  if (lastDur < 0.4f) say("auto: too short to count, same settings again");
  else {
    bool kept = tuner.report(Tuner::score(lastDur, lastRms, lastMeanOut),
                             !strcmp(end, "FALL_FWD") ? 1 : -1);
    say("auto: run %d %s", tuner.count, kept ? "KEPT" : "rejected");
    useGains(tuner.trial);
  }
  mode = ARMED; readySince = 0;
  say("auto: next sp %.2f kp %.2f kd %.2f ki %.2f. Stand it up.", cfg.sp, cfg.kp, cfg.kd, cfg.ki);
}

void showSettings() {
  say("gyro %s | axes %s | balance point %s", cfg.gyroOk ? "OK" : "TODO",
      cfg.axisOk ? "OK" : "TODO", cfg.zeroOk ? "OK" : "TODO");
  say("kp %.2f ki %.2f kd %.2f sp %.2f max %d dbl %d dbr %d invL %d invR %d",
      cfg.kp, cfg.ki, cfg.kd, cfg.sp, cfg.maxPwm, cfg.dbL, cfg.dbR, cfg.invL, cfg.invR);
}

bool ready() {
  if (cfg.gyroOk && cfg.axisOk && cfg.zeroOk) return true;
  say("Calibration not finished:"); showSettings(); return false;
}

// ---------- commands ----------
bool haveUp = false;
void handle(String c) {
  c.trim(); c.toLowerCase();
  if (!c.length()) return;
  if (c == "stop" || c == "s") { stopAll(); say("stopped"); return; }
  if (c == "moved") {
    if (mode != RAMP) return;
    motorsOff(); mode = IDLE;
    int db = max(0, rampPwm - 4);               // minus reaction time
    (rampSide ? cfg.dbR : cfg.dbL) = db;
    saveCfg(); say("deadband %s = %d (saved)", rampSide ? "right" : "left", db);
    return;
  }
  if (mode != IDLE) { say("busy - send 'stop' first"); return; }

  Vec3 a, g; float stdG;
  if (c == "gyro") {
    say("gyro: do not touch the robot...");
    delay(1000);
    if (!average(600, a, g, stdG)) { say("FAIL: sensor read errors, check wiring"); return; }
    if (stdG > 1.0f) { say("FAIL: robot moved (noise %.2f, need < 1.0). Rest it on something and retry.", stdG); return; }
    cfg.gyroBias = g; cfg.gyroOk = true; angleInit = false; saveCfg();
    say("OK gyro bias %.2f %.2f %.2f, noise %.2f, |acc| %.3f g", g.x, g.y, g.z, stdG, norm(a));
  } else if (c == "up") {
    if (!average(200, a, g, stdG)) { say("FAIL: sensor read"); return; }
    cfg.accUp = a; haveUp = true; cfg.axisOk = false; cfg.zeroOk = false; saveCfg();
    say("upright captured (%.2f %.2f %.2f). Now tilt ~30 deg FORWARD, hold, send 'fwd'.", a.x, a.y, a.z);
  } else if (c == "fwd") {
    if (!haveUp && norm(cfg.accUp) < 0.5f) { say("do 'up' first"); return; }
    if (!average(200, a, g, stdG)) { say("FAIL: sensor read"); return; }
    Vec3 u, f, l;
    float tilt = findAxes(cfg.accUp, a, u, f, l);
    if (tilt < 15 || tilt > 60) { say("FAIL: tilt was %.0f deg, need 15..60. Retry 'fwd'.", tilt); return; }
    cfg.up = u; cfg.fwd = f; cfg.left = l; cfg.axisOk = true; angleInit = false; saveCfg();
    say("OK axes found, tilt %.0f deg. fwd=(%.2f %.2f %.2f)", tilt, f.x, f.y, f.z);
  } else if (c == "ml" || c == "mr") {
    rampSide = c == "mr";
    mode = PULSE; modeStart = millis();
    say("pulsing %s wheel: it must turn FORWARD, otherwise send invl / invr", rampSide ? "right" : "left");
  } else if (c == "invl") { cfg.invL = -cfg.invL; saveCfg(); say("left inverted -> %d", cfg.invL); }
  else if (c == "invr") { cfg.invR = -cfg.invR; saveCfg(); say("right inverted -> %d", cfg.invR); }
  else if (c == "dbl" || c == "dbr") {
    rampSide = c == "dbr"; rampPwm = 0; mode = RAMP; modeStart = millis();
    say("ramping: send 'moved' as soon as it turns");
  } else if (c == "zero") {
    if (!cfg.gyroOk || !cfg.axisOk) { say("do gyro and axes first"); return; }
    if (!average(300, a, g, stdG)) { say("FAIL: sensor read"); return; }
    float p = pitchFromAcc(a, cfg.up, cfg.fwd);
    if (fabsf(p) > 15) { say("FAIL: angle %.1f too far from upright. Redo 'up' or hold correctly.", p); return; }
    if (stdG > 6) { say("FAIL: too shaky (%.1f), hold with two fingers and retry", stdG); return; }
    cfg.sp = p; cfg.zeroOk = true; saveCfg();
    say("OK balance point %.2f deg (shake %.1f)", p, stdG);
  } else if (c == "lift") {
    if (!ready()) return;
    mode = LIFT; modeStart = millis(); integral = 0;
    say("LIFT TEST 15 s: wheels in air. Tilt forward -> wheels forward. Tilt back -> backward.");
  } else if (c == "run") {
    if (!ready()) return;
    mode = ARMED; readySince = 0;
    say("armed: stand it upright, motors start by themselves");
  } else if (c == "auto") {
    if (!ready()) return;
    const float now[Tuner::N] = {cfg.sp, cfg.kp, cfg.kd, cfg.ki};
    tuner.start(now); autoTune = true;
    mode = ARMED; readySince = 0;
    say("AUTO-TUNE: stand it up. After each fall, stand it up again. STOP to end.");
  } else if (c == "apply") {
    if (!sugKey[0]) { say("no suggestion"); return; }
    String cmd = String(sugKey) + " " + String(sugVal, 2);
    suggest("", 0); handle(cmd);
  } else if (c == "best") {
    if (cfg.bestTime <= 0) { say("no runs yet"); return; }
    cfg.kp = cfg.bestKp; cfg.ki = cfg.bestKi; cfg.kd = cfg.bestKd; cfg.sp = cfg.bestSp;
    saveCfg(); say("restored best run (%.1f s)", cfg.bestTime); showSettings();
  } else if (c == "show") showSettings();
  else if (c == "reset") {
    defaults(); saveCfg(); haveUp = false; fallStreak = 0;
    xSemaphoreTake(fsMux, portMAX_DELAY);
    LittleFS.remove("/history.csv"); LittleFS.remove("/lastrun.csv"); LittleFS.remove("/events.txt");
    xSemaphoreGive(fsMux);
    say("all calibration and history erased");
  } else {
    int sp = c.indexOf(' ');
    String k = sp > 0 ? c.substring(0, sp) : c;
    String val = sp > 0 ? c.substring(sp + 1) : "";
    float v = val.toFloat();
    if (!val.length()) { say("unknown command: %s", c.c_str()); return; }
    if (k == "kp") cfg.kp = constrain(v, 0.f, 100.f);
    else if (k == "ki") cfg.ki = constrain(v, 0.f, 300.f);
    else if (k == "kd") cfg.kd = constrain(v, 0.f, 10.f);
    else if (k == "sp") cfg.sp = constrain(v, -20.f, 20.f);
    else if (k == "max") cfg.maxPwm = constrain((int)v, 80, 230);
    else if (k == "dbl") cfg.dbL = constrain((int)v, 0, 150);
    else if (k == "dbr") cfg.dbR = constrain((int)v, 0, 150);
    else { say("unknown command: %s", c.c_str()); return; }
    saveCfg(); showSettings();
  }
}

// ---------- 200 Hz control task ----------
void startRun() {
  cfg.attempt++; saveCfg();
  prefs.putBool("running", true);     // if still set at boot, we crashed mid-run
  st = {}; sHead = sCount = 0; integral = 0; i2cErrors = i2cStreak = 0;
  fellEnd = nullptr;
  mode = RUN; modeStart = millis();
}

void computePid() {
  float err = angle - cfg.sp;
  integral = constrain(integral + err * DT * cfg.ki, -80.f, 80.f);
  pidOut = cfg.kp * err + integral + cfg.kd * rate;
}

// Motor tests only need time, so they work even when the sensor does not
void motorTests() {
  if (mode == PULSE) {
    if (millis() - modeStart > 800) { motorsOff(); mode = IDLE; return; }
    if (rampSide) motorR(200); else motorL(200);
  } else if (mode == RAMP) {
    rampPwm = (millis() - modeStart) / 50;   // +20 per second
    if (rampPwm > 150) { motorsOff(); mode = IDLE; say("ramp ended with no 'moved': check motor wiring / ENA, ENB jumpers"); return; }
    if (rampSide) motorR(rampPwm); else motorL(rampPwm);
  }
}

void controlTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t last = micros(), tick = 0;
  for (;;) {
    char cmd[48];
    if (xQueueReceive(cmdQ, cmd, 0)) {
      handle(cmd);
      wake = xTaskGetTickCount(); last = micros();
      angleInit = false;              // commands may block, so re-seed
    }
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(LOOP_US / 1000));
    uint32_t now = micros(), loopUs = now - last; last = now;
    float dt = constrain(loopUs * 1e-6f, 0.001f, 0.05f);

    motorTests();

    Vec3 a, g;
    if (mpuRead(a, g)) {
      i2cStreak = 0;
      if (cfg.axisOk) {
        Vec3 gc = sub(g, cfg.gyroBias);
        rate = dot(gc, cfg.left);
        float accAng = pitchFromAcc(a, cfg.up, cfg.fwd);
        float m = norm(a), alpha = FILTER_TAU / (FILTER_TAU + dt);
        if (!angleInit) { angle = accAng; angleInit = true; }
        else {
          angle += rate * dt;
          if (m > 0.8f && m < 1.2f) angle = alpha * angle + (1 - alpha) * accAng;
        }
      }
    } else {
      i2cErrors++;
      if (++i2cStreak >= 10) {
        if (mode == RUN) { finishRun(fellEnd ? fellEnd : "I2C"); endTune(); }
        else if (mode == LIFT || mode == ARMED) { stopAll(); say("sensor lost"); }
        Wire.end(); Wire.begin(PIN_SDA, PIN_SCL, 400000); Wire.setTimeOut(10);
        mpuInit(); i2cStreak = 0; angleInit = false;
      }
      continue;
    }

    switch (mode) {
      case ARMED:
        if (fabsf(angle - cfg.sp) < 3) {
          if (!readySince) readySince = millis();
          if (millis() - readySince > (autoTune ? 1500u : 500u)) { startRun(); wake = xTaskGetTickCount(); last = micros(); }
        } else readySince = 0;
        break;
      case RUN: {
        float err = angle - cfg.sp;
        if (!fellEnd && fabsf(err) > FALL_DEG) {
          fellEnd = err > 0 ? "FALL_FWD" : "FALL_BACK"; fellMs = millis();
          if (AUTO_OFF || autoTune) {  // auto-tune always stops motors on a fall
            finishRun(fellEnd);
            if (autoTune) tuneStep(fellEnd);
            wake = xTaskGetTickCount(); last = micros(); angleInit = false;
            break;
          }
          say("fell: motors stay ON, send 'stop' to end and get the result");
        }
        if (autoTune && millis() - modeStart >= AUTO_GOAL_MS) {
          finishRun("TIME"); tuneStep("TIME");
          wake = xTaskGetTickCount(); last = micros(); angleInit = false;
          break;
        }
        computePid();
        motorL(shape(pidOut, cfg.dbL, cfg.maxPwm));
        motorR(shape(pidOut, cfg.dbR, cfg.maxPwm));
        if (fellEnd) break;           // keep driving, but record only up to the fall
        st.n++; st.sumErr += err; st.sumSq += err * err;
        st.sumOut += constrain(pidOut, (float)-cfg.maxPwm, (float)cfg.maxPwm);
        if (fabsf(err) < 10) {
          st.nNear++;
          if (fabsf(pidOut) + cfg.dbL >= cfg.maxPwm) st.satNear++;
        }
        int side = err > 0.3f ? 1 : (err < -0.3f ? -1 : 0);
        if (side && st.lastSide && side != st.lastSide) st.crossings++;
        if (side) st.lastSide = side;
        if (loopUs > st.maxLoopUs) st.maxLoopUs = loopUs;
        if (tick % 2 == 0) {
          samples[sHead] = {millis() - modeStart, angle, rate, pidOut};
          sHead = (sHead + 1) % NS; if (sCount < NS) sCount++;
        }
        break;
      }
      case LIFT:
        computePid();
        if (millis() - modeStart > 15000 || fabsf(angle - cfg.sp) > 50) { stopAll(); say("lift test ended"); break; }
        motorL(shape(pidOut, cfg.dbL, min(cfg.maxPwm, 140)));
        motorR(shape(pidOut, cfg.dbR, min(cfg.maxPwm, 140)));
        break;
      default: break;
    }

    if (++tick % 40 == 0) {
      const char *names[] = {"IDLE", "ARMED", "RUN", "LIFT", "RAMP", "PULSE"};
      snprintf(statusLine, sizeof(statusLine), "%s | angle %.1f | target %.1f | pwm %.0f | kp %.1f kd %.2f ki %.1f",
               names[mode], angle, cfg.sp, mode == RUN || mode == LIFT ? pidOut : 0, cfg.kp, cfg.kd, cfg.ki);
    }
  }
}

// ---------- web + serial ----------
WebServer server(80);

void queueCmd(const String &s) {
  char c[48];
  strlcpy(c, s.c_str(), sizeof(c));
  xQueueSend(cmdQ, c, 0);
}

String readFile(const char *p) {
  String s = "(none)\n";
  xSemaphoreTake(fsMux, portMAX_DELAY);
  File f = LittleFS.open(p, "r");
  if (f) { s = f.readString(); f.close(); }
  xSemaphoreGive(fsMux);
  return s;
}

String report() {
  char b[500];
  snprintf(b, sizeof(b),
    "== BalanceBot report ==\nsteps: gyro %d, axes %d, zero %d\n"
    "gyroBias %.2f %.2f %.2f\nup %.2f %.2f %.2f\nfwd %.2f %.2f %.2f\n"
    "kp %.2f ki %.2f kd %.2f sp %.2f max %d db %d/%d inv %d/%d\nbest %.1f s, attempts %u\n",
    cfg.gyroOk, cfg.axisOk, cfg.zeroOk, cfg.gyroBias.x, cfg.gyroBias.y, cfg.gyroBias.z,
    cfg.up.x, cfg.up.y, cfg.up.z, cfg.fwd.x, cfg.fwd.y, cfg.fwd.z,
    cfg.kp, cfg.ki, cfg.kd, cfg.sp, cfg.maxPwm, cfg.dbL, cfg.dbR, cfg.invL, cfg.invR,
    cfg.bestTime, (unsigned)cfg.attempt);
  return String(b) + "\n== history ==\n" + readFile("/history.csv") +
         "\n== events ==\n" + readFile("/events.txt");
}

void setup() {
  const int pins[] = {PIN_IN1, PIN_IN2, PIN_IN3, PIN_IN4};
  for (int p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pwmSetup(PIN_ENA, 0); pwmSetup(PIN_ENB, 1);

  Serial.begin(115200);
  delay(500);
  logMux = xSemaphoreCreateMutex();
  fsMux = xSemaphoreCreateMutex();
  cmdQ = xQueueCreate(8, 48);

  if (!LittleFS.begin(true)) say("LittleFS failed: history will not be saved");
  prefs.begin("bot", false);
  if (prefs.getBytes("cfg", &cfg, sizeof(cfg)) != sizeof(cfg) || cfg.magic != MAGIC) defaults();
  motorsOff();
  if (prefs.getInt("motorRev", 1) < MOTOR_REV) {   // upgrade weak motor settings once
    cfg.dbL = max(cfg.dbL, 70); cfg.dbR = max(cfg.dbR, 70); cfg.maxPwm = max(cfg.maxPwm, 220);
    saveCfg(); prefs.putInt("motorRev", MOTOR_REV);
  }

  if (prefs.getBool("running", false)) {
    esp_reset_reason_t r = esp_reset_reason();
    const char *why = r == ESP_RST_BROWNOUT ? "BROWNOUT (voltage dipped)" :
                      r == ESP_RST_POWERON ? "power lost / switched off" :
                      r == ESP_RST_PANIC ? "software crash" : "reset";
    char line[100];
    snprintf(line, sizeof(line), "attempt %u ended by %s (code %d), kp %.1f max %d",
             (unsigned)cfg.attempt, why, (int)r, cfg.kp, cfg.maxPwm);
    appendLine("/events.txt", line, "events");
    say("WARNING: %s", line);
    prefs.putBool("running", false);
  }

  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(10);
  uint8_t who = 0;
  if (mpuInit() && mpuBytes(0x75, &who, 1)) say("MPU found, WHO_AM_I 0x%02X", who);
  else say("MPU NOT FOUND: check VCC=3V3, GND, SDA=IO8, SCL=IO9");

  bool joined = false;
  if (strlen(HOTSPOT_SSID)) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(HOTSPOT_SSID, HOTSPOT_PASS);
    say("joining hotspot '%s'...", HOTSPOT_SSID);
    for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(500);   // 20 s
    joined = WiFi.status() == WL_CONNECTED;
  }
  if (!joined) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
  }
  WiFi.setSleep(false);
  MDNS.begin("balancebot");
  server.on("/", [] { server.send_P(200, "text/html", WEB_PAGE); });
  server.on("/cmd", [] { queueCmd(server.arg("c")); server.send(200, "text/plain", "ok"); });
  server.on("/status", [] { server.send(200, "text/plain", statusLine); });
  server.on("/log", [] {
    xSemaphoreTake(logMux, portMAX_DELAY); String s = logBuf; xSemaphoreGive(logMux);
    server.send(200, "text/plain", s);
  });
  server.on("/report", [] { server.send(200, "text/plain", report()); });
  server.on("/history", [] { server.send(200, "text/csv", readFile("/history.csv")); });
  server.on("/lastrun", [] { server.send(200, "text/csv", readFile("/lastrun.csv")); });
  server.begin();
  if (joined) say("on hotspot -> http://%s  (or http://balancebot.local)", WiFi.localIP().toString().c_str());
  else say("own WiFi '%s' pass '%s' -> http://%s", AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
  showSettings();
  xTaskCreatePinnedToCore(controlTask, "ctrl", 8192, nullptr, 5, nullptr, 1);
}

void loop() {
  server.handleClient();
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (line == "report") Serial.println(report());
      else if (line == "ip") Serial.println(WiFi.getMode() == WIFI_STA ? WiFi.localIP().toString() : WiFi.softAPIP().toString());
      else if (line.length()) queueCmd(line);
      line = "";
    } else line += ch;
  }
  delay(2);
}