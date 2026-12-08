#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <Adafruit_HTU31D.h>
#include <hp_BH1750.h>
#include <Preferences.h>
#include <time.h>
#include <math.h>
#include "secrets.h"

// Gen 2 mint watering controller for the ESP32-S3.
// Board setting: USB CDC On Boot enabled; serial baud rate 115200.

const int SOIL_PIN = 1;
const int SDA_PIN = 21;
const int SCL_PIN = 47;
const int PUMP_PIN = 42;

// Soil ADC thresholds for this pot. Higher readings indicate drier soil.
// The minimum and maximum ADC values define the valid sensor range.
const int START_WATER_ADC = 1900;
const int STOP_WATER_ADC = 1400;
const int MIN_DROP_ADC = 25;
const int SOIL_MIN_ADC = 900;
const int SOIL_MAX_ADC = 3500;

// Pump timing based on the original calibration of 9 mL in 10 seconds.
const unsigned long DOSE_MS = 44444UL;
const float PUMP_ML_PER_SEC = 0.90f;

// Sample and upload every minute; allow 10 minutes for water to spread.
const unsigned long SAMPLE_MS = 60000UL;
const unsigned long UPLOAD_MS = 60000UL;
const unsigned long SETTLE_MS = 600000UL;

// Wait at least two hours from the last dose start before a new session.
const uint32_t MIN_CYCLE_GAP_S = 2UL * 3600UL;

// Limit each watering session to six doses.
const uint8_t MAX_DOSES_PER_CYCLE = 6;

// Keep the latest 64 dose records in persistent storage.
const uint8_t LOG_SIZE = 64;

Adafruit_HTU31D htu;
hp_BH1750 lightSensor;
Preferences prefs;

bool storageOK = false;
bool htuOK = false;
bool lightOK = false;
bool paused = true;

uint8_t fault = 0;

// Fault codes:
// 0 = no fault
// 1 = insufficient soil response
// 2 = invalid soil reading
// 4 = restart during an unfinished watering session
// 5 = persistent storage error
// 8 = six doses without reaching the target
// 9 = unable to continue an open session
//
// ThingSpeak field 8 reports the fault code, or one of these states:
// 0 = normal operation
// 6 = paused
// 7 = clock unavailable
// 10 = cooldown between sessions

enum Phase {
  IDLE,
  PUMPING,
  SETTLING,
  VERIFYING
};

Phase phase = IDLE;

unsigned long pumpStartMs = 0;
unsigned long settleStartMs = 0;
unsigned long lastSampleMs = 0;
unsigned long lastUploadMs = 0;
unsigned long lastWiFiTryMs = 0;

bool haveSample = false;
bool firstUpload = true;

int soilADC = -1;
int last3[3] = {0, 0, 0};

uint8_t last3Count = 0;
uint8_t last3Pos = 0;
uint8_t dryStreak = 0;

uint32_t lastDoseUTC = 0;
uint32_t lastCycleUTC = 0;
uint32_t doseTimeUTC = 0;

uint8_t cycleDoses = 0;
bool doseWasAuto = false;

int doseBefore = 0;
unsigned long doseActualMs = 0;

float doseActualEstimateMl = 0;
float pendingCloudMl = 0;

long verifySum = 0;
uint8_t verifyCount = 0;

// Check the clock and format watering timestamps in UTC.

bool clockOK() {
  return time(nullptr) > 1780000000;
}

uint32_t utcNow() {
  return (uint32_t)time(nullptr);
}

String utcText(uint32_t epoch) {
  if (epoch < 1780000000) {
    return "TIME_UNAVAILABLE";
  }

  time_t t = epoch;
  struct tm tmUTC;
  gmtime_r(&t, &tmUTC);

  char text[25];

  strftime(
    text,
    sizeof(text),
    "%Y-%m-%dT%H:%M:%SZ",
    &tmUTC
  );

  return String(text);
}

// Save dose results in a circular log, replacing the oldest record when full.

bool saveLog(
  const char *mode,
  const char *outcome,
  uint32_t when,
  unsigned long runtime,
  float ml,
  int before,
  int after
) {
  if (!storageOK) return false;

  uint8_t head =
    prefs.getUChar("head", 0) % LOG_SIZE;

  uint8_t count =
    prefs.getUChar("count", 0);

  if (count > LOG_SIZE) count = LOG_SIZE;

  char key[12];
  snprintf(key, sizeof(key), "e%u", head);

  String row =
    utcText(when) + "," +
    String(mode) + "," +
    String(runtime) + "," +
    String(ml, 2) + "," +
    String(before) + "," +
    (after < 0
      ? String("NA")
      : String(after)) + "," +
    (after < 0
      ? String("NA")
      : String(before - after)) + "," +
    String(outcome);

  if (prefs.putString(key, row) == 0) {
    return false;
  }

  if (prefs.putUChar(
      "head",
      (head + 1) % LOG_SIZE
    ) != 1) {
    return false;
  }

  if (prefs.putUChar(
      "count",
      count < LOG_SIZE
        ? count + 1
        : LOG_SIZE
    ) != 1) {
    return false;
  }

  return true;
}

// Print the saved dose records from oldest to newest.
void printLog() {
  if (!storageOK || phase == PUMPING) {
    Serial.println("Log unavailable.");
    return;
  }

  uint8_t head =
    prefs.getUChar("head", 0) % LOG_SIZE;

  uint8_t count =
    prefs.getUChar("count", 0);

  if (count > LOG_SIZE) count = LOG_SIZE;

  Serial.println(
    "UTC,mode,runtime_ms,estimated_mL,"
    "ADC_before,ADC_after,ADC_drop,result"
  );

  for (int i = 0; i < count; i++) {
    int index =
      (head + LOG_SIZE - count + i)
      % LOG_SIZE;

    char key[12];
    snprintf(key, sizeof(key), "e%d", index);

    String row = prefs.getString(key, "");

    if (row.length()) {
      Serial.println(row);
    }
  }

  Serial.println("END_CALIBRATION_LOG");
}

// Stop the pump and lock watering when a fault is detected.

void latchFault(uint8_t code) {
  digitalWrite(PUMP_PIN, LOW);

  Phase previous = phase;

  phase = IDLE;
  paused = true;
  fault = code;
  dryStreak = 0;
  cycleDoses = 0;

  // Save the fault before clearing session markers. Keep the markers if saving fails.

  if (storageOK) {
    bool saved =
      prefs.putUChar("fault", code) == 1;

    saved =
      (prefs.putBool("paused", true) == 1)
      && saved;

    if (
      previous == SETTLING ||
      previous == VERIFYING
    ) {
      saved = saveLog(
        doseWasAuto ? "AUTO" : "MANUAL",
        "FAULT_BEFORE_CHECK",
        doseTimeUTC,
        doseActualMs,
        doseActualEstimateMl,
        doseBefore,
        -1
      ) && saved;
    }

    if (saved) {
      saved =
        prefs.putBool("unfinished", false) == 1;

      if (saved) {
        saved =
          prefs.putBool("cycleopen", false) == 1;
      }
    }

    if (!saved) {
      fault = 5;
      prefs.putUChar("fault", 5);
    }
  }

  Serial.printf(
    "FAULT %u: PUMP LOCKED\n",
    fault
  );

  Serial.println(
    "Sensors and cloud continue."
  );
}

// Manage watering sessions, cooldown and pending water delivery records.

void closeCycle() {
  if (
    !storageOK ||
    prefs.putBool("cycleopen", false) != 1
  ) {
    latchFault(5);
    return;
  }

  cycleDoses = 0;
  dryStreak = 0;
}

bool cycleGapOK() {
  if (!clockOK()) return false;

  uint32_t now = utcNow();

  return !lastDoseUTC ||
    (
      now >= lastDoseUTC &&
      now - lastDoseUTC >= MIN_CYCLE_GAP_S
    );
}

bool persistPendingWater() {
  return storageOK &&
    prefs.putFloat(
      "pending",
      pendingCloudMl
    ) == 4;
}

int mean3() {
  return (
    last3[0] +
    last3[1] +
    last3[2] + 1
  ) / 3;
}

// Check the safety conditions before starting a dose.

bool startDose(
  bool automatic,
  bool newCycle,
  int baseline
) {
  if (
    paused ||
    fault ||
    phase != IDLE ||
    !storageOK
  ) {
    return false;
  }

  if (
    !clockOK() ||
    !haveSample ||
    last3Count < 3 ||
    millis() - lastSampleMs > 120000UL
  ) {
    Serial.println(
      "PUMP BLOCKED: clock or soil unavailable."
    );

    return false;
  }

  if (
    soilADC < SOIL_MIN_ADC ||
    soilADC > SOIL_MAX_ADC ||
    baseline <= STOP_WATER_ADC
  ) {
    Serial.println(
      "PUMP BLOCKED: invalid or wet soil."
    );

    return false;
  }

  uint32_t now = utcNow();

  // Require at least 10 minutes between dose starts.
  if (
    lastDoseUTC &&
    (
      now < lastDoseUTC ||
      now - lastDoseUTC < 600UL
    )
  ) {
    Serial.println(
      "PUMP BLOCKED: previous dose too recent."
    );

    return false;
  }

  // Apply the two-hour cooldown only when starting a new session.
  if (newCycle && !cycleGapOK()) {
    Serial.println(
      "PUMP BLOCKED: 2-hour inter-session cooldown."
    );

    return false;
  }

  if (
    !newCycle &&
    (
      cycleDoses == 0 ||
      cycleDoses >= MAX_DOSES_PER_CYCLE ||
      !prefs.getBool("cycleopen", false)
    )
  ) {
    return false;
  }

  if (newCycle) {

    // Record the new session before running the pump.

    if (
      prefs.putBool("cycleopen", true) != 1 ||
      prefs.putUInt("lastcycle", now) != 4
    ) {
      latchFault(5);
      return false;
    }

    lastCycleUTC = now;
    cycleDoses = 0;
  }

  doseBefore = baseline;
  doseWasAuto = automatic;
  doseTimeUTC = now;
  lastDoseUTC = now;

  // Save the dose details before switching on the pump so interruptions can be detected.

  if (
    prefs.putUInt(
      "lastdose", now
    ) != 4 ||

    prefs.putInt(
      "pre", baseline
    ) != 4 ||

    prefs.putUInt(
      "started", now
    ) != 4 ||

    prefs.putBool(
      "unfinished", true
    ) != 1
  ) {
    latchFault(5);
    return false;
  }

  cycleDoses++;

  Serial.printf(
    "%s DOSE %u/%u: PUMP ON, ADC=%d\n",
    automatic ? "AUTO" : "MANUAL",
    cycleDoses,
    MAX_DOSES_PER_CYCLE,
    baseline
  );

  phase = PUMPING;
  pumpStartMs = millis();

  digitalWrite(PUMP_PIN, HIGH);

  return true;
}

// Stop the pump, estimate water delivery and begin the settling period.

void finishPump(bool fullDose) {

  digitalWrite(PUMP_PIN, LOW);

  if (phase != PUMPING) return;

  doseActualMs =
    millis() - pumpStartMs;

  // Estimate water volume from the actual pump runtime.

  doseActualEstimateMl =
    (doseActualMs / 1000.0f) *
    PUMP_ML_PER_SEC;

  pendingCloudMl += doseActualEstimateMl;

  if (!persistPendingWater()) {
    latchFault(5);
    return;
  }

  Serial.printf(
    "PUMP OFF: %lu ms, estimated %.2f mL\n",
    doseActualMs,
    doseActualEstimateMl
  );

  if (fullDose) {

    settleStartMs = millis();
    phase = SETTLING;

    Serial.println(
      "Waiting 10 minutes before verification."
    );

  } else {

    bool ok = saveLog(
      doseWasAuto ? "AUTO" : "MANUAL",
      "STOPPED_BEFORE_VERIFICATION",
      doseTimeUTC,
      doseActualMs,
      doseActualEstimateMl,
      doseBefore,
      -1
    );

    if (
      !ok ||
      prefs.putBool("paused", true) != 1 ||
      prefs.putBool(
        "unfinished",
        false
      ) != 1
    ) {
      latchFault(5);
    } else {
      phase = IDLE;
      closeCycle();
    }
  }
}

// Compare the average of three post-dose readings with the pre-dose reading.

void verifyDose() {
  if (
    phase != VERIFYING ||
    verifyCount != 3
  ) {
    return;
  }

  const int after =
    (verifySum + 1) / 3;

  const int drop =
    doseBefore - after;

  // Accept a drop of at least 25 ADC, or a smaller positive drop if the wet target is reached.
  const bool valid =
    (drop >= MIN_DROP_ADC) ||
    (
      after <= STOP_WATER_ADC &&
      drop > 0
    );

  const char *result =
    !valid ? "LOW_RESPONSE" :
    after <= STOP_WATER_ADC ? "TARGET_REACHED" :
    (
      cycleDoses >= MAX_DOSES_PER_CYCLE &&
      doseWasAuto
    ) ? "SESSION_LIMIT" :
    "RESPONSE_OK";

  if (
    !saveLog(
      doseWasAuto ? "AUTO" : "MANUAL",
      result,
      doseTimeUTC,
      doseActualMs,
      doseActualEstimateMl,
      doseBefore,
      after
    ) ||

    prefs.putBool(
      "unfinished",
      false
    ) != 1
  ) {
    latchFault(5);
    return;
  }

  phase = IDLE;
  dryStreak = 0;

  Serial.printf(
    "DOSE ANALYSIS: %d -> %d, drop=%d, %s\n",
    doseBefore,
    after,
    drop,
    result
  );

  // Lock watering if the ADC drop is too small.

  if (!valid) {

    latchFault(1);

    Serial.println(
      "Check reservoir, tube, pump, sensor "
      "and soil distribution."
    );

    return;
  }

  // End the session if the target is reached, watering is paused or the dose was manual.

  if (
    after <= STOP_WATER_ADC ||
    paused ||
    !doseWasAuto
  ) {
    Serial.printf(
      "Session complete after %u dose(s).\n",
      cycleDoses
    );

    closeCycle();
    return;
  }

  // Lock watering if six doses have failed to reach the target.

  if (cycleDoses >= MAX_DOSES_PER_CYCLE) {

    latchFault(8);

    Serial.println(
      "Six-dose ceiling reached without reaching target."
    );

    return;
  }

  // Supply another dose if the soil response is sufficient but the target is not reached.

  Serial.println(
    "Valid response; authorising another 40 mL dose."
  );

  if (!startDose(true, false, after) && !fault) {

    // Lock watering if the open session cannot continue.

    latchFault(9);
  }
}

// Average 20 soil ADC readings taken at 10 ms intervals.

void sampleSoil() {

  long total = 0;

  for (int i = 0; i < 20; i++) {
    total += analogRead(SOIL_PIN);
    delay(10);
  }

  soilADC = (int)(total / 20);

  haveSample = true;
  lastSampleMs = millis();

  Serial.printf(
    "SOIL ADC: %d\n",
    soilADC
  );

  // Reject readings outside the valid ADC range.

  if (
    soilADC < SOIL_MIN_ADC ||
    soilADC > SOIL_MAX_ADC
  ) {
    last3Count = 0;
    dryStreak = 0;

    if (!fault) {
      latchFault(2);
    }

    return;
  }

  // Store the latest three valid soil readings.

  last3[last3Pos] = soilADC;
  last3Pos = (last3Pos + 1) % 3;

  if (last3Count < 3) {
    last3Count++;
  }

  // Collect three readings on the normal sampling schedule after settling.

  if (phase == VERIFYING) {

    verifySum += soilADC;
    verifyCount++;

    Serial.printf(
      "Post-dose reading %u/3\n",
      verifyCount
    );

    if (verifyCount == 3) {
      verifyDose();
    }

    return;
  }

  if (
    phase != IDLE ||
    paused ||
    fault
  ) {
    return;
  }

  // Require three consecutive dry readings before starting automatic watering.

  if (soilADC >= START_WATER_ADC) {

    if (dryStreak < 3) {
      dryStreak++;
    }

  } else {

    dryStreak = 0;
  }

  if (
    dryStreak < 3 ||
    last3Count < 3
  ) {
    return;
  }

  // Check the clock and cooldown before starting a new session.

  if (
    !clockOK() ||
    !cycleGapOK()
  ) {
    return;
  }

  dryStreak = 0;

  startDose(
    true,
    true,
    mean3()
  );
}

// Report the controller status to ThingSpeak and the serial monitor.

uint8_t telemetryStatus() {

  if (fault) return fault;

  if (paused) return 6;

  if (!clockOK()) return 7;

  if (
    phase == IDLE &&
    !cycleGapOK()
  ) {
    return 10;
  }

  return 0;
}

void showStatus() {

  Serial.printf(
    "Paused=%d Fault=%u Phase=%d "
    "Soil=%d Mean3=%d\n",

    paused,
    fault,
    (int)phase,
    soilADC,
    last3Count == 3 ? mean3() : -1
  );

  Serial.printf(
    "Session doses=%u/%u; "
    "last cycle=%s; "
    "cloud pending=%.2f mL\n",

    cycleDoses,
    MAX_DOSES_PER_CYCLE,
    utcText(lastCycleUTC).c_str(),
    pendingCloudMl
  );

  Serial.println(
    "k=kill/pause; s=resume; "
    "p=manual dose; i=status; "
    "l=CSV log; r=clear fault"
  );
}

// Handle local commands for pausing, resuming, manual watering and diagnostics.

void handleSerial() {

  // Process up to 32 characters per loop; only the stop command is accepted while pumping.

  for (
    int n = 0;
    n < 32 && Serial.available();
    n++
  ) {
    char c = Serial.read();

    if (
      phase == PUMPING &&
      c != 'k' &&
      c != 'K'
    ) {
      continue;
    }

    if (
      c == '\n' ||
      c == '\r' ||
      c == ' '
    ) {
      continue;
    }

    // Stop the pump and pause automatic watering.

    if (c == 'k' || c == 'K') {

      digitalWrite(PUMP_PIN, LOW);

      paused = true;

      if (phase == PUMPING) {
        finishPump(false);
      }

      // Allow verification to finish without starting another dose.

      if (
        !storageOK ||
        prefs.putBool(
          "paused",
          true
        ) != 1
      ) {
        latchFault(5);
      } else {
        Serial.println(
          "KILL ACTIVE: PUMP DISABLED."
        );
      }
    }

    // Resume automatic watering if no fault is active.

    else if (c == 's' || c == 'S') {

      if (fault || !storageOK) {

        Serial.printf(
          "Cannot resume: fault=%u. "
          "Inspect hardware; use r then s.\n",
          fault
        );

      } else if (

        prefs.putBool(
          "v3ready",
          true
        ) == 1 &&

        prefs.putBool(
          "paused",
          false
        ) == 1

      ) {

        paused = false;
        dryStreak = 0;

        Serial.println(
          "AUTO RESUMED."
        );

        Serial.println(
          "Requires 3 dry readings, "
          "valid clock and 2h inter-session cooldown."
        );

      } else {

        latchFault(5);
      }
    }

    // Request one manual dose, subject to the safety checks.

    else if (c == 'p' || c == 'P') {

      if (
        paused ||
        fault ||
        phase != IDLE
      ) {

        Serial.println(
          "Manual dose blocked by kill,"
          " fault or pending verification."
        );

      } else if (last3Count != 3) {

        Serial.println(
          "Need 3 valid soil readings first."
        );

      } else if (
        !startDose(
          false,
          true,
          mean3()
        )
      ) {

        Serial.println(
          "Manual request declined by safety checks."
        );
      }
    }

    // Export saved watering records as CSV.

    else if (c == 'l' || c == 'L') {

      printLog();
    }

    // Display the current controller status.

    else if (c == 'i' || c == 'I') {

      showStatus();
    }

    // Clear a fault after inspection, leaving watering paused.

    else if (c == 'r' || c == 'R') {

      if (
        !storageOK ||
        phase != IDLE ||

        prefs.getBool(
          "unfinished",
          false
        ) ||

        prefs.getBool(
          "cycleopen",
          false
        )
      ) {

        Serial.println(
          "Cannot clear fault while "
          "dosing/checking or with "
          "an incomplete dose."
        );

      } else if (

        prefs.putUChar(
          "fault",
          0
        ) == 1 &&

        prefs.putBool(
          "paused",
          true
        ) == 1

      ) {

        fault = 0;
        paused = true;
        dryStreak = 0;

        Serial.println(
          "Fault cleared after inspection."
        );

        Serial.println(
          "STILL PAUSED: type s to resume."
        );

        Serial.println(
          "Cooldown and logs unchanged."
        );

      } else {

        latchFault(5);
      }
    }
  }
}

// Collect environmental readings and upload the latest measurements to ThingSpeak.

void sendThingSpeak() {

  if (
    phase == PUMPING ||
    WiFi.status() != WL_CONNECTED ||
    !haveSample
  ) {
    return;
  }

  float waterToReport =
    pendingCloudMl;

  // Map the measurements to ThingSpeak fields 1 to 8.
  String payload =

    "field4=" + String(soilADC) +

    "&field5=" +
    String(waterToReport, 2) +

    "&field6=" +
    String(WiFi.RSSI()) +

    "&field7=" +
    String(millis() / 1000) +

    "&field8=" +
    String(telemetryStatus());

  if (htuOK) {

    sensors_event_t humidity, temp;

    if (htu.getEvent(&humidity, &temp)) {

      if (isfinite(temp.temperature)) {

        payload +=
          "&field1=" +
          String(temp.temperature, 2);
      }

      if (
        isfinite(humidity.relative_humidity)
      ) {

        payload +=
          "&field2=" +
          String(
            humidity.relative_humidity,
            2
          );
      }
    }
  }

  if (lightOK) {

    lightSensor.start();

    float lux =
      lightSensor.getLux();

    if (isfinite(lux)) {

      payload +=
        "&field3=" +
        String(lux, 2);
    }
  }

  WiFiClientSecure client;

  // HTTPS is used without server certificate verification in this prototype.

  client.setInsecure();

  HTTPClient http;

  if (!http.begin(
    client,
    "https://api.thingspeak.com/update.json"
  )) {
    return;
  }

  http.setTimeout(8000);

  http.addHeader(
    "Content-Type",
    "application/x-www-form-urlencoded"
  );

  http.addHeader(
    "THINGSPEAKAPIKEY",
    WRITE_API_KEY
  );

  int status =
    http.POST(payload);

  String reply =
    http.getString();

  bool accepted =

    status == 200 &&

    reply.indexOf("\"entry_id\":") >= 0 &&

    reply.indexOf("\"entry_id\":null") < 0;

  http.end();

  // Keep the estimated water volume in storage until ThingSpeak confirms the upload.

  if (accepted && waterToReport > 0) {

    float remaining =
      pendingCloudMl - waterToReport;

    if (remaining < 0) {
      remaining = 0;
    }

    if (
      prefs.putFloat(
        "pending",
        remaining
      ) == 4
    ) {

      pendingCloudMl = remaining;

    } else {

      latchFault(5);
    }
  }

  Serial.printf(
    "ThingSpeak HTTP %d, confirmed=%d, "
    "Field5=%.2f mL, status=%u\n",

    status,
    accepted,
    waterToReport,
    telemetryStatus()
  );
}

// Initialise the controller and restore its saved state.

void setup() {

  // Keep the pump off during startup.

  digitalWrite(PUMP_PIN, LOW);
  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(PUMP_PIN, LOW);

  Serial.begin(115200);
  delay(1200);

  Serial.println(
    "SIOT SMART PLANT V3 / GEN 2"
  );

  // Restore saved faults, pauses, timestamps and unreported water delivery.

  storageOK =
    prefs.begin("siotplant", false);

  if (storageOK) {

    paused =
      prefs.getBool("paused", false);

    fault =
      prefs.getUChar("fault", 0);

    lastDoseUTC =
      prefs.getUInt("lastdose", 0);

    lastCycleUTC =
      prefs.getUInt("lastcycle", 0);

    pendingCloudMl =
      prefs.getFloat("pending", 0);

    // Lock watering if the previous session was interrupted.

    if (
      prefs.getBool("unfinished", false) ||
      prefs.getBool("cycleopen", false)
    ) {

      saveLog(
        "UNKNOWN",
        "REBOOT_DURING_SESSION",
        prefs.getUInt("started", 0),
        0,
        0,
        prefs.getInt("pre", -1),
        -1
      );

      latchFault(fault ? fault : 4);
    }

    // On first use of this firmware version, clear the previous setup pause if no fault is active. Later pauses are retained.

    if (!prefs.getBool("v3ready", false)) {

      if (!fault) {

        if (
          prefs.putBool(
            "paused",
            false
          ) != 1
        ) {

          latchFault(5);

        } else {

          paused = false;
        }
      }

      if (
        prefs.putBool(
          "v3ready",
          true
        ) != 1
      ) {
        latchFault(5);
      }
    }

    if (fault) {
      paused = true;
    }

  } else {

    paused = true;
    fault = 5;
  }

  // Initialise the I2C sensors and 12-bit soil ADC.

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setTimeOut(50);

  analogReadResolution(12);

  htuOK =
    htu.begin(0x40);

  lightOK =
    lightSensor.begin(BH1750_TO_GROUND);

  Serial.printf(
    "HTU31=%d BH1750=%d Storage=%d\n",
    htuOK,
    lightOK,
    storageOK
  );

  // Connect to Wi-Fi and enable automatic reconnection.

  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);

  WiFi.begin(
    WIFI_SSID,
    WIFI_PASSWORD
  );

  // Synchronise the UTC clock using internet time servers.

  configTime(
    0,
    0,
    "pool.ntp.org",
    "time.google.com"
  );

  showStatus();
}

// Main loop: manage watering, sampling and uploads.

void loop() {

  // Check pump runtime before carrying out other tasks.

  if (
    phase == PUMPING &&
    millis() - pumpStartMs >= DOSE_MS
  ) {

    finishPump(true);
  }

  handleSerial();

  // Skip sensor and network operations while the pump is running.

  if (phase == PUMPING) {

    delay(2);
    return;
  }

  // Begin verification after the 10-minute settling period.

  if (
    phase == SETTLING &&
    millis() - settleStartMs >= SETTLE_MS
  ) {

    phase = VERIFYING;

    verifySum = 0;
    verifyCount = 0;

    Serial.println(
      "Settling complete. "
      "Taking 3 verification readings."
    );
  }

  // Take soil readings once per minute.

  if (
    !haveSample ||
    millis() - lastSampleMs >= SAMPLE_MS
  ) {

    sampleSoil();
  }

  // Skip the remaining tasks if sampling has started another dose.

  if (phase == PUMPING) {
    return;
  }

  // Retry Wi-Fi every 10 seconds if disconnected.

  if (
    WiFi.status() != WL_CONNECTED &&
    millis() - lastWiFiTryMs >= 10000UL
  ) {

    WiFi.reconnect();

    lastWiFiTryMs = millis();
  }

  // Upload measurements once per minute when connected.

  if (
    firstUpload ||
    millis() - lastUploadMs >= UPLOAD_MS
  ) {

    firstUpload = false;
    lastUploadMs = millis();

    sendThingSpeak();
  }

  delay(20);
}