#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Preferences.h>
#include "DHT.h"

// Room occupancy counter for privacy-focused rooms (exam rooms, private meeting rooms).
//
// Layout: sonar 1 on the OUTSIDE face of the door, sonar 2 on the INSIDE face,
// each facing away from the door along the walking path.
//
// v4 detection: each sonar records an "episode" (first sighting, last sighting, hits).
// A crossing is judged only AFTER it has finished (both sonars see nothing for a moment).
// Two independent clues must agree on the direction:
//   - which sonar saw the object FIRST
//   - which sonar stopped seeing the object FIRST
// Entry: outside starts first AND outside stops first.
// Exit : inside starts first AND inside stops first.
// If the clues disagree (someone stepped in and backed out, or two people passed
// each other) nothing is counted and the count is flagged as uncertain ("?").

// ---------- Display ----------
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ---------- Pins ----------
#define DHTPIN 4
#define DHTTYPE DHT22
#define PIR_PIN 13
#define TRIG_OUT 5     // sonar on the outside face
#define ECHO_OUT 18    // HC-SR04 echo is 5 V: use a 1k/2k divider for the ESP32
#define TRIG_IN 19     // sonar on the inside face
#define ECHO_IN 23     // same divider here
#define BUZZER_PIN 25
#define LED_PIN 26
#define BUTTON_PIN 0   // onboard BOOT button, active LOW

DHT dht(DHTPIN, DHTTYPE);
Preferences prefs;

// ---------- Settings to tune ----------
const float TRIGGER_CM = 20.0;                 // closer than this counts as "seen"
const float MIN_VALID_CM = 3.0;                // ignore readings below the sensor's minimum range
const unsigned long ECHO_TIMEOUT_US = 3500;    // about 60 cm round trip
const unsigned long SAMPLE_INTERVAL_MS = 30;   // how often both sonars are read
const uint8_t MIN_HITS = 2;                    // readings (not necessarily consecutive) to count as a sighting
const unsigned long EPISODE_GAP_MS = 500;      // a pause longer than this starts a new sighting
const unsigned long SEQ_TIMEOUT_MS = 2000;     // time to walk through the door (2 s)
const unsigned long CLEAR_HOLD_MS = 400;       // both sonars quiet this long = the crossing is over
const unsigned long STUCK_MS = 20000UL;        // one sonar continuously "seeing" this long = blocked
const unsigned long STUCK_RECOVER_MS = 2000;   // a blocked sonar must read clear this long to recover
const unsigned long DHT_INTERVAL_MS = 3000;
const unsigned long DISPLAY_INTERVAL_MS = 250;
const unsigned long BUTTON_HOLD_MS = 1500;     // hold BOOT this long to zero the count
const unsigned long BEEP_NORMAL_MS = 100;      // confirmed entry or exit
const unsigned long BEEP_WARN_MS = 400;        // rejected / uncertain crossing

// PIR auto-zero is OFF: a PIR only sees movement, so patients or attendees sitting
// still would be wiped from the count. Turn on for demos only.
#define ENABLE_AUTO_ZERO 0
const unsigned long EMPTY_RESET_MS = 600000UL; // 10 min. Use about 20000 for a short demo
const unsigned long PIR_WARMUP_MS = 30000UL;

#define DEBUG_DISTANCES 1                      // 1 = print distances to Serial about 5 times a second

// ---------- State ----------
int peopleCount = 0;
bool uncertain = false;      // true when the count may be wrong and should be verified
float speedOfSound = 343.0;
float lastTemp = NAN;
bool pirState = false;
bool displayOk = false;

struct Detector {
  unsigned long firstHitMs;   // start of the current sighting
  unsigned long lastHitMs;    // most recent reading that saw the object
  uint8_t hits;               // readings in this sighting
  float minCm;                // closest reading in this sighting
  bool blocked;               // sonar stuck on something close; ignored until it clears
  unsigned long clearSinceMs; // when a blocked sonar first read clear (0 = not clear)
};
Detector outside = {0, 0, 0, 999.0, false, 0};
Detector inside = {0, 0, 0, 999.0, false, 0};

bool seenOut = false;        // the latest reading saw something in range
bool seenIn = false;

unsigned long lastSampleMs = 0;
unsigned long lastDhtMs = 0;
unsigned long lastDisplayMs = 0;
unsigned long lastMotionMs = 0;
unsigned long lastEventMs = 0;
unsigned long lastDebugMs = 0;
unsigned long buttonDownSince = 0;
bool buttonHandled = false;
bool buzzerOn = false;
unsigned long buzzerOffAt = 0;

float lastOutCm = -1.0;
float lastInCm = -1.0;

// ---------- Persistence ----------
void saveCount() {
  prefs.begin("counter", false);
  prefs.putInt("count", peopleCount);
  prefs.end();
}

// ---------- Helpers ----------
float readDistanceCm(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) return -1.0;  // no echo
  return (duration * (speedOfSound / 10000.0)) / 2.0;
}

void resetEpisode(Detector &d) {
  d.firstHitMs = 0;
  d.lastHitMs = 0;
  d.hits = 0;
  d.minCm = 999.0;
}

void updateDetector(Detector &d, bool hit, float cm, unsigned long now) {
  if (!hit) return;
  if (d.hits == 0 || now - d.lastHitMs > EPISODE_GAP_MS) {
    d.firstHitMs = now;   // new sighting starts
    d.hits = 0;
    d.minCm = cm;
  }
  if (d.hits < 255) d.hits++;
  d.lastHitMs = now;
  if (cm < d.minCm) d.minCm = cm;
}

// Detects a sonar that has been "seeing" something continuously for too long
// (blocked, or aimed at a fixed object) and ignores it until it reads clear again.
void updateBlockState(Detector &d, bool rawSeen, const char *label, unsigned long now) {
  if (d.blocked) {
    if (rawSeen) {
      d.clearSinceMs = 0;
    } else if (d.clearSinceMs == 0) {
      d.clearSinceMs = now;
    } else if (now - d.clearSinceMs >= STUCK_RECOVER_MS) {
      d.blocked = false;
      d.clearSinceMs = 0;
      Serial.printf("RECOVERED: %s sonar reads clear again\n", label);
    }
  } else if (rawSeen && d.hits > 0 && now - d.firstHitMs > STUCK_MS) {
    d.blocked = true;
    d.clearSinceMs = 0;
    resetEpisode(d);
    Serial.printf("FAULT: %s sonar has seen something close for over %lu s, ignoring it until clear\n",
                  label, STUCK_MS / 1000UL);
  }
}

void beep(unsigned long ms) {
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerOn = true;
  buzzerOffAt = millis() + ms;
}

void registerEvent(int dir) {
  if (dir > 0) {
    peopleCount++;
    Serial.println("ENTRY");
    beep(BEEP_NORMAL_MS);
  } else {
    if (peopleCount > 0) {
      peopleCount--;
      Serial.println("EXIT");
      beep(BEEP_NORMAL_MS);
      if (peopleCount == 0) uncertain = false;   // room reads empty again: trust it
    } else {
      Serial.println("EXIT at count 0 (a previous entry was probably missed)");
      beep(BEEP_WARN_MS);
    }
  }
  lastEventMs = millis();
  saveCount();
}

void flagUncertain(const char *msg) {
  uncertain = true;
  Serial.println(msg);
  beep(BEEP_WARN_MS);
  lastEventMs = millis();
}

// Called once a crossing has finished. Decides entry / exit / reject.
void finalizeCrossing() {
  bool o = outside.hits >= MIN_HITS;
  bool i = inside.hits >= MIN_HITS;

  if (!(o && i)) {
    if (o) {
      Serial.printf("UNPAIRED: outside sonar saw an object (%u hits, closest %.1f cm), inside never confirmed\n",
                    (unsigned)outside.hits, outside.minCm);
    } else if (i) {
      Serial.printf("UNPAIRED: inside sonar saw an object (%u hits, closest %.1f cm), outside never confirmed\n",
                    (unsigned)inside.hits, inside.minCm);
    }
    resetEpisode(outside);
    resetEpisode(inside);
    return;
  }

  // Positive difference = the outside sonar was earlier.
  long firstDiff = (long)(inside.firstHitMs - outside.firstHitMs);
  long lastDiff = (long)(inside.lastHitMs - outside.lastHitMs);
  int firstOrder = (firstDiff > 0) ? +1 : (firstDiff < 0 ? -1 : 0);   // +1: outside saw it first
  int lastOrder = (lastDiff > 0) ? +1 : (lastDiff < 0 ? -1 : 0);      // +1: outside stopped first

  int dir = 0;
  bool conflict = false;
  bool byLast = false;

  if (firstOrder != 0) {
    if (lastOrder == 0 || lastOrder == firstOrder) {
      dir = firstOrder;
    } else {
      conflict = true;
    }
  } else if (lastOrder != 0) {
    dir = lastOrder;          // first sightings tied: fall back to who stopped first
    byLast = true;
  }

  if (conflict) {
    flagUncertain("CONFLICT: start order and stop order disagree (turn-back or two people), not counted");
  } else if (dir == 0) {
    flagUncertain("AMBIGUOUS: sonar timings identical, not counted");
  } else {
    Detector &firstSonar = (dir > 0) ? outside : inside;
    Detector &secondSonar = (dir > 0) ? inside : outside;
    long gap = (long)(secondSonar.firstHitMs - firstSonar.lastHitMs);   // negative = overlapped
    if (gap > (long)SEQ_TIMEOUT_MS) {
      Serial.printf("UNPAIRED: sightings %ld ms apart, too far apart to be one crossing\n", gap);
    } else {
      if (byLast) Serial.println("(direction taken from stop order, start order tied)");
      registerEvent(dir);
    }
  }

  resetEpisode(outside);
  resetEpisode(inside);
}

void processSample(float dOut, float dIn, unsigned long now) {
  bool rawOut = (dOut >= MIN_VALID_CM && dOut <= TRIGGER_CM);
  bool rawIn = (dIn >= MIN_VALID_CM && dIn <= TRIGGER_CM);

  updateBlockState(outside, rawOut, "outside", now);
  updateBlockState(inside, rawIn, "inside", now);

  seenOut = rawOut && !outside.blocked;
  seenIn = rawIn && !inside.blocked;

  updateDetector(outside, seenOut, dOut, now);
  updateDetector(inside, seenIn, dIn, now);

  if (outside.hits == 0 && inside.hits == 0) return;

  // How long since anything was last seen?
  unsigned long idleOut = (outside.hits > 0) ? now - outside.lastHitMs : 0xFFFFFFFFUL;
  unsigned long idleIn = (inside.hits > 0) ? now - inside.lastHitMs : 0xFFFFFFFFUL;
  unsigned long idle = (idleOut < idleIn) ? idleOut : idleIn;
  bool both = (outside.hits >= MIN_HITS && inside.hits >= MIN_HITS);

  // Both sonars have confirmed and the doorway is now quiet: the crossing is over.
  // Only one sonar has anything: wait the full walking time for the other before giving up.
  if ((both && idle >= CLEAR_HOLD_MS) || idle > SEQ_TIMEOUT_MS) {
    finalizeCrossing();
  }
}

void drawDisplay() {
  if (!displayOk) return;
  display.clearDisplay();

  display.setTextSize(2);
  display.setCursor(0, 0);
  display.print("Count: ");
  display.print(peopleCount);
  if (uncertain) display.print("?");

  display.setTextSize(1);
  display.setCursor(0, 22);
  display.print(peopleCount > 0 ? "OCCUPIED" : "VACANT");
  if (uncertain) display.print("  (verify)");

  display.setCursor(0, 34);
  display.print("Temp: ");
  if (isnan(lastTemp)) {
    display.println("--");
  } else {
    display.print(lastTemp, 1);
    display.println(" C");
  }

  display.setCursor(0, 48);
  if (outside.blocked || inside.blocked) {
    display.print("FAULT:");
    if (outside.blocked) display.print(" OUT");
    if (inside.blocked) display.print(" IN");
    display.print(" blocked");
  } else {
    display.print("Out:");
    display.print(seenOut ? "X" : "-");
    display.print(" In:");
    display.print(seenIn ? "X" : "-");
    display.print(" PIR:");
    display.print(pirState ? "1" : "0");
  }

  display.display();
}

// ---------- Arduino entry points ----------
void setup() {
  Serial.begin(115200);

  pinMode(PIR_PIN, INPUT);
  pinMode(TRIG_OUT, OUTPUT);
  pinMode(ECHO_OUT, INPUT);
  pinMode(TRIG_IN, OUTPUT);
  pinMode(ECHO_IN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  dht.begin();

  // Restore the count after a power cycle. People may have come or gone while
  // the device was off, so a non-zero restored count is flagged for verification.
  prefs.begin("counter", false);
  peopleCount = prefs.getInt("count", 0);
  prefs.end();
  uncertain = (peopleCount > 0);
  Serial.printf("Restored count: %d%s\n", peopleCount, uncertain ? " (flagged for verification)" : "");

  // A missing display does not stop the counter
  displayOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (displayOk) {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(WHITE);
    display.setCursor(10, 20);
    display.println("System Starting...");
    display.display();
  } else {
    Serial.println(F("SSD1306 not found, continuing without display"));
  }
  delay(1000);

  lastMotionMs = millis();
}

void loop() {
  unsigned long now = millis();

  // Buzzer off timer (replaces the blocking delay)
  if (buzzerOn && now >= buzzerOffAt) {
    digitalWrite(BUZZER_PIN, LOW);
    buzzerOn = false;
  }

  // Door sensing
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;

    lastOutCm = readDistanceCm(TRIG_OUT, ECHO_OUT);
    delay(10);                           // let the first ping die out before the second
    lastInCm = readDistanceCm(TRIG_IN, ECHO_IN);

    processSample(lastOutCm, lastInCm, now);

#if DEBUG_DISTANCES
    if (now - lastDebugMs >= 200) {
      lastDebugMs = now;
      Serial.printf("out=%.1f cm  in=%.1f cm  hitsOut=%u  hitsIn=%u  count=%d%s%s%s\n",
                    lastOutCm, lastInCm, (unsigned)outside.hits, (unsigned)inside.hits, peopleCount,
                    uncertain ? " [?]" : "",
                    outside.blocked ? " [OUT BLOCKED]" : "",
                    inside.blocked ? " [IN BLOCKED]" : "");
    }
#endif
  }

  // Temperature and speed of sound (slow, the DHT22 only updates every ~2 s)
  if (now - lastDhtMs >= DHT_INTERVAL_MS) {
    lastDhtMs = now;
    float t = dht.readTemperature();
    if (!isnan(t)) {
      lastTemp = t;
      speedOfSound = 331.3 + (0.606 * t);
    }
  }

  // PIR: LED follows motion
  pirState = (digitalRead(PIR_PIN) == HIGH);
  digitalWrite(LED_PIN, pirState ? HIGH : LOW);
  if (pirState) lastMotionMs = now;

#if ENABLE_AUTO_ZERO
  if (now > PIR_WARMUP_MS && peopleCount > 0 &&
      now - lastMotionMs > EMPTY_RESET_MS &&
      now - lastEventMs > EMPTY_RESET_MS) {
    peopleCount = 0;
    uncertain = false;
    saveCount();
    Serial.println("AUTO ZERO");
  }
#endif

  // Manual zero: hold the BOOT button
  if (digitalRead(BUTTON_PIN) == LOW) {
    if (buttonDownSince == 0) {
      buttonDownSince = now;
    } else if (!buttonHandled && now - buttonDownSince >= BUTTON_HOLD_MS) {
      peopleCount = 0;
      uncertain = false;
      saveCount();
      buttonHandled = true;
      beep(BEEP_NORMAL_MS);
      Serial.println("MANUAL ZERO");
    }
  } else {
    buttonDownSince = 0;
    buttonHandled = false;
  }

  // Display
  if (now - lastDisplayMs >= DISPLAY_INTERVAL_MS) {
    lastDisplayMs = now;
    drawDisplay();
  }
}
