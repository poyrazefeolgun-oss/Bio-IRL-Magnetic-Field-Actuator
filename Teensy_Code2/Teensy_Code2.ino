#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_MCP4728.h>

// ============================================================
// Teensy 4.1 combined controller
//   - Drives 5-coil magnetic field array using two MCP4728 I2C DACs
//   - Reads TMAG5170A1 over SPI continuously
//   - Streams binary TMAG packets to Python GUI at high rate
//   - Accepts ASCII commands from GUI: stop, cal, f1, f2, f2c, f3
// ============================================================

// ------------------------------
// DAC / coil mapping
// ------------------------------
// dacXY @ 0x60 on Wire:
//   SDA = Teensy pin 18
//   SCL = Teensy pin 19
//   Channel A = xP
//   Channel B = xM
//   Channel C = yP
//   Channel D = yM
// dacZ @ 0x61 on Wire1:
//   SDA1 = Teensy pin 17
//   SCL1 = Teensy pin 16
//   Channel A = z
//   Channels B/C/D unused
Adafruit_MCP4728 dacXY;
Adafruit_MCP4728 dacZ;

constexpr uint8_t DAC_XY_ADDR = 0x60;
constexpr uint8_t DAC_Z_ADDR  = 0x61;
constexpr uint32_t DAC_I2C_HZ = 800000;

// 0 V = -10 A, 2.5 V = 0 A, 5 V = +10 A
constexpr float COUNTS_PER_AMP = 204.75f;  // 4095 counts / 20 A
constexpr int CENTER_OFFSET = 2048;
constexpr float TWO_PI_F = 6.28318530718f;
constexpr float MAX_DIRECT_COIL_AMPS = 10.0f;

// Teensy + I2C DAC update target. MCP4728 I2C is still the bottleneck.
// Experimental high-rate DAC target for Teensy 4.1 + 800 kHz I2C.
// Watch DIAG tmag_missed_periods / dac_skipped_for_tmag while testing.
constexpr float MAX_DAC_UPDATES_PER_SEC = 4000.0f;
constexpr uint8_t MIN_ROTATION_STEPS = 2;
constexpr uint8_t MAX_ROTATION_STEPS = 64;

// Do not start a blocking I2C DAC write too close to the next TMAG read.
// This cannot preempt an I2C transfer, but it gives sensor reads priority.
constexpr uint32_t DAC_TMAG_GUARD_US = 30;


// ------------------------------
// ESCON 70/10 active-high driver enable pins
// ------------------------------
// These are intentionally controlled ONLY by explicit serial commands.
// They do NOT automatically turn on during f1/f2/f3, and they do NOT
// automatically turn off during stop. This lets the GUI have a separate
// Motor Drivers ON/OFF control.
//
// Wire each Teensy pin to the corresponding ESCON DigIN configured as:
//   Function: Enable
//   Polarity: Active High
//
// Recommended mapping:
//   pin 2 -> xP driver enable
//   pin 3 -> xM driver enable
//   pin 4 -> yP driver enable
//   pin 5 -> yM driver enable
//   pin 6 -> z  driver enable
constexpr uint8_t EN_XP = 2;
constexpr uint8_t EN_XM = 3;
constexpr uint8_t EN_YP = 4;
constexpr uint8_t EN_YM = 5;
constexpr uint8_t EN_Z  = 6;

constexpr uint8_t NUM_DRIVER_ENABLES = 5;
constexpr uint8_t DRIVER_ENABLE_PINS[NUM_DRIVER_ENABLES] = {
  EN_XP, EN_XM, EN_YP, EN_YM, EN_Z
};

bool driversEnabled = false;

// ------------------------------
// TMAG5170 SPI wiring / settings
// ------------------------------
// TMAG J1B pin 6  +3V3_A1  -> Teensy 3.3V
// TMAG J1B pin 4  GND_A1   -> Teensy GND
// TMAG J1A pin 1  CS_A1    -> Teensy pin 10
// TMAG J1A pin 3  SCLK_A1  -> Teensy pin 13 / SCK
// TMAG J1A pin 5  MOSI_A1  -> Teensy pin 11 / MOSI
// TMAG J1A pin 7  MISO_A1  -> Teensy pin 12 / MISO
// TMAG J1A pin 9  ALERT_A1 -> leave disconnected for now
constexpr uint8_t TMAG_CS_PIN = 10;
constexpr uint32_t TMAG_SPI_HZ = 5000000;
SPISettings tmagSPI(TMAG_SPI_HZ, MSBFIRST, SPI_MODE0);

// 5 kHz gives the blocking MCP4728 I2C writes more room than 10 kHz.
constexpr uint32_t TMAG_SAMPLE_HZ = 5000;
constexpr uint32_t TMAG_SAMPLE_PERIOD_US = 1000000UL / TMAG_SAMPLE_HZ;

constexpr uint8_t PACKET_SIZE = 13;
constexpr uint8_t HEADER_0 = 0xAA;
constexpr uint8_t HEADER_1 = 0x55;

uint32_t nextTmagSampleUs = 0;

uint32_t tmagSamplesSent = 0;
uint32_t tmagMissedPeriods = 0;
uint32_t tmagLateSamples = 0;
uint32_t tmagMaxLateUs = 0;

uint32_t dacUpdates = 0;
uint32_t dacSkippedForTmag = 0;
uint32_t dacXYWrites = 0;
uint32_t dacZWrites = 0;
uint32_t dacMaxWriteUs = 0;

// TMAG register addresses
constexpr uint8_t REG_DEVICE_CONFIG = 0x00;
constexpr uint8_t REG_SENSOR_CONFIG = 0x01;
constexpr uint8_t REG_SYSTEM_CONFIG = 0x02;
constexpr uint8_t REG_ALERT_CONFIG  = 0x03;
constexpr uint8_t REG_X_RESULT      = 0x09;
constexpr uint8_t REG_Y_RESULT      = 0x0A;
constexpr uint8_t REG_Z_RESULT      = 0x0B;

// ------------------------------
// Field control state
// ------------------------------
enum FieldMode : uint8_t {
  MODE_STOP = 0,
  MODE_STATIC = 1,
  MODE_ROTATING = 2,
};

volatile FieldMode activeMode = MODE_STOP;

// Calibration factors. These are amps-per-mT correction multipliers from GUI.
// Derived from the 2026-05-25 single-coil +/-10 A static sweep.
float c_xP = 0.469184f, c_xM = 0.461846f;
float c_yP = 0.477028f, c_yM = 0.415142f;
float c_z  = 1.193148f;

// Rotating field state
float g_A = 0.0f;
float g_HzAbs = 1.0f;
float g_dir = 1.0f;
float g_ux = 1.0f, g_uy = 0.0f, g_uz = 0.0f;
float g_vx = 0.0f, g_vy = 1.0f, g_vz = 0.0f;
float g_scaleX = 1.0f, g_scaleY = 1.0f, g_scaleZ = 1.0f;
float g_phaseCosX = 1.0f, g_phaseSinX = 0.0f;
float g_phaseCosY = 1.0f, g_phaseSinY = 0.0f;
float g_phaseCosZ = 1.0f, g_phaseSinZ = 0.0f;
float stepCos[64];
float stepSin[64];
bool g_squareWave = false;
int currentStep = 0;
int totalStepsForRotation = 64;
uint32_t lastDacStepUs = 0;
uint32_t rotationStartUs = 0;

// Serial command line buffer
char cmdLine[192];
uint8_t cmdIndex = 0;


// ============================================================
// ESCON driver enable functions
// ============================================================
void setupDriverEnablePins()
{
  // LOW = disabled. Set output-low immediately on boot.
  for (uint8_t i = 0; i < NUM_DRIVER_ENABLES; i++) {
    pinMode(DRIVER_ENABLE_PINS[i], OUTPUT);
    digitalWriteFast(DRIVER_ENABLE_PINS[i], LOW);
  }
  driversEnabled = false;
}

void setMotorDrivers(bool enabled)
{
  for (uint8_t i = 0; i < NUM_DRIVER_ENABLES; i++) {
    digitalWriteFast(DRIVER_ENABLE_PINS[i], enabled ? HIGH : LOW);
  }
  driversEnabled = enabled;
}

void reportDriverState()
{
  Serial.print("ACK_DRIVERS ");
  Serial.println(driversEnabled ? 1 : 0);
}

void motorDriversOn()
{
  setMotorDrivers(true);
}

void motorDriversOff()
{
  setMotorDrivers(false);
}

// ============================================================
// TMAG low-level SPI
// ============================================================
uint32_t tmagTransfer32(uint32_t frame)
{
  SPI.beginTransaction(tmagSPI);
  digitalWriteFast(TMAG_CS_PIN, LOW);

  uint8_t b0 = SPI.transfer((frame >> 24) & 0xFF);
  uint8_t b1 = SPI.transfer((frame >> 16) & 0xFF);
  uint8_t b2 = SPI.transfer((frame >> 8) & 0xFF);
  uint8_t b3 = SPI.transfer(frame & 0xFF);

  digitalWriteFast(TMAG_CS_PIN, HIGH);
  SPI.endTransaction();

  return ((uint32_t)b0 << 24) |
         ((uint32_t)b1 << 16) |
         ((uint32_t)b2 << 8)  |
         ((uint32_t)b3);
}

uint32_t makeWriteFrame(uint8_t reg, uint16_t data)
{
  return ((uint32_t)(reg & 0x7F) << 24) | ((uint32_t)data << 8);
}

uint32_t makeReadFrame(uint8_t reg)
{
  return 0x80000000UL | ((uint32_t)(reg & 0x7F) << 24);
}

void writeReg(uint8_t reg, uint16_t data)
{
  tmagTransfer32(makeWriteFrame(reg, data));
}

uint16_t readReg(uint8_t reg)
{
  uint32_t response = tmagTransfer32(makeReadFrame(reg));
  return (response >> 8) & 0xFFFF;
}

int16_t readSignedReg(uint8_t reg)
{
  return (int16_t)readReg(reg);
}

void configureTMAG5170()
{
  delay(10);

  // Disable SPI CRC so simple register commands work.
  tmagTransfer32(0x0F000407);
  delay(5);

  // SENSOR_CONFIG = 0x01C0
  // MAG_CH_EN = 0111 -> X/Y/Z enabled
  // X/Y/Z range = 00 -> +/-50 mT for A1
  writeReg(REG_SENSOR_CONFIG, 0x01C0);
  delay(5);

  // SYSTEM_CONFIG = 0x0000, normal 16-bit register reads.
  writeReg(REG_SYSTEM_CONFIG, 0x0000);
  delay(5);

  // ALERT_CONFIG = 0x0000, not using ALERT yet.
  writeReg(REG_ALERT_CONFIG, 0x0000);
  delay(5);

  // DEVICE_CONFIG = 0x0020
  // OPERATING_MODE = active measure / continuous conversion
  // CONV_AVG = fastest / 1x averaging
  // temperature disabled
  writeReg(REG_DEVICE_CONFIG, 0x0020);
  delay(50);
}

void sendSamplePacket(uint32_t timestamp_us, int16_t rawX, int16_t rawY, int16_t rawZ)
{
  uint8_t packet[PACKET_SIZE];

  packet[0] = HEADER_0;
  packet[1] = HEADER_1;

  packet[2] = (timestamp_us >> 0) & 0xFF;
  packet[3] = (timestamp_us >> 8) & 0xFF;
  packet[4] = (timestamp_us >> 16) & 0xFF;
  packet[5] = (timestamp_us >> 24) & 0xFF;

  packet[6] = (rawX >> 0) & 0xFF;
  packet[7] = (rawX >> 8) & 0xFF;
  packet[8] = (rawY >> 0) & 0xFF;
  packet[9] = (rawY >> 8) & 0xFF;
  packet[10] = (rawZ >> 0) & 0xFF;
  packet[11] = (rawZ >> 8) & 0xFF;

  uint8_t checksum = 0;
  for (uint8_t i = 0; i < 12; i++) checksum += packet[i];
  packet[12] = checksum;

  Serial.write(packet, PACKET_SIZE);
}

uint32_t timeUntilNextTmagSampleUs(uint32_t now)
{
  int32_t dt = (int32_t)(nextTmagSampleUs - now);
  return (dt > 0) ? (uint32_t)dt : 0;
}

bool enoughTimeForDacWrite(uint32_t now)
{
  return timeUntilNextTmagSampleUs(now) > DAC_TMAG_GUARD_US;
}

void serviceTMAGStream()
{
  uint32_t now = micros();
  if (nextTmagSampleUs == 0) {
    nextTmagSampleUs = now + TMAG_SAMPLE_PERIOD_US;
  }

  int32_t lateness = (int32_t)(now - nextTmagSampleUs);
  if (lateness >= 0) {
    if (lateness > 0) {
      tmagLateSamples++;
      if ((uint32_t)lateness > tmagMaxLateUs) tmagMaxLateUs = (uint32_t)lateness;
    }

    uint32_t missed = ((uint32_t)lateness) / TMAG_SAMPLE_PERIOD_US;
    tmagMissedPeriods += missed;
    nextTmagSampleUs += (missed + 1) * TMAG_SAMPLE_PERIOD_US;

    int16_t rawX = readSignedReg(REG_X_RESULT);
    int16_t rawY = readSignedReg(REG_Y_RESULT);
    int16_t rawZ = readSignedReg(REG_Z_RESULT);

    sendSamplePacket(now, rawX, rawY, rawZ);
    tmagSamplesSent++;
  }
}

// ============================================================
// DAC / field functions
// ============================================================
constexpr uint16_t DAC_VALUE_UNKNOWN = 0xFFFF;

uint16_t lastXP = DAC_VALUE_UNKNOWN;
uint16_t lastXM = DAC_VALUE_UNKNOWN;
uint16_t lastYP = DAC_VALUE_UNKNOWN;
uint16_t lastYM = DAC_VALUE_UNKNOWN;
uint16_t lastZ  = DAC_VALUE_UNKNOWN;

uint16_t ampsToDac(float amps)
{
  float val = CENTER_OFFSET + (amps * COUNTS_PER_AMP);
  if (val < 0.0f) val = 0.0f;
  if (val > 4095.0f) val = 4095.0f;
  return (uint16_t)(val + 0.5f);
}

void recordDacWriteDuration(uint32_t startUs)
{
  uint32_t duration = micros() - startUs;
  if (duration > dacMaxWriteUs) dacMaxWriteUs = duration;
}

void writeCoils(uint16_t xP, uint16_t xM, uint16_t yP, uint16_t yM, uint16_t z)
{
  bool wroteAny = false;

  if (xP != lastXP || xM != lastXM || yP != lastYP || yM != lastYM) {
    uint32_t startUs = micros();
    if (dacXY.fastWrite(xP, xM, yP, yM)) {
      lastXP = xP;
      lastXM = xM;
      lastYP = yP;
      lastYM = yM;
    }
    recordDacWriteDuration(startUs);
    dacXYWrites++;
    wroteAny = true;
  }

  if (z != lastZ) {
    uint32_t startUs = micros();
    if (dacZ.fastWrite(z, CENTER_OFFSET, CENTER_OFFSET, CENTER_OFFSET)) {
      lastZ = z;
    }
    recordDacWriteDuration(startUs);
    dacZWrites++;
    wroteAny = true;
  }

  if (wroteAny) dacUpdates++;
}

void zeroCoils()
{
  writeCoils(CENTER_OFFSET, CENTER_OFFSET, CENTER_OFFSET, CENTER_OFFSET, CENTER_OFFSET);
}

void writeField_mT(float bx, float by, float bz)
{
  // Coil signs follow your old Mega code:
  // +X field uses xP positive and xM negative, etc.
  writeCoils(
    ampsToDac(bx * c_xP),
    ampsToDac(-bx * c_xM),
    ampsToDac(by * c_yP),
    ampsToDac(-by * c_yM),
    ampsToDac(bz * c_z)
  );
}

bool writeSingleCoilAmps(const char *channel, float amps)
{
  if (amps > MAX_DIRECT_COIL_AMPS) amps = MAX_DIRECT_COIL_AMPS;
  if (amps < -MAX_DIRECT_COIL_AMPS) amps = -MAX_DIRECT_COIL_AMPS;

  uint16_t xP = CENTER_OFFSET;
  uint16_t xM = CENTER_OFFSET;
  uint16_t yP = CENTER_OFFSET;
  uint16_t yM = CENTER_OFFSET;
  uint16_t z = CENTER_OFFSET;

  if (strcasecmp(channel, "xp") == 0) {
    xP = ampsToDac(amps);
  } else if (strcasecmp(channel, "xm") == 0) {
    xM = ampsToDac(amps);
  } else if (strcasecmp(channel, "yp") == 0) {
    yP = ampsToDac(amps);
  } else if (strcasecmp(channel, "ym") == 0) {
    yM = ampsToDac(amps);
  } else if (strcasecmp(channel, "z") == 0) {
    z = ampsToDac(amps);
  } else {
    return false;
  }

  writeCoils(xP, xM, yP, yM, z);
  activeMode = MODE_STATIC;
  return true;
}

void calculateBasisVectors(float x, float y, float z)
{
  float mag = sqrtf(x*x + y*y + z*z);
  if (mag < 0.0001f) {
    g_ux = 1.0f; g_uy = 0.0f; g_uz = 0.0f;
    g_vx = 0.0f; g_vy = 1.0f; g_vz = 0.0f;
    return;
  }

  float nx = x / mag;
  float ny = y / mag;
  float nz = z / mag;

  float ax = (fabsf(nx) < 0.9f) ? 1.0f : 0.0f;
  float ay = 0.0f;
  float az = (fabsf(nx) < 0.9f) ? 0.0f : 1.0f;

  g_ux = ny*az - nz*ay;
  g_uy = nz*ax - nx*az;
  g_uz = nx*ay - ny*ax;

  float magU = sqrtf(g_ux*g_ux + g_uy*g_uy + g_uz*g_uz);
  if (magU < 0.0001f) {
    g_ux = 1.0f; g_uy = 0.0f; g_uz = 0.0f;
  } else {
    g_ux /= magU; g_uy /= magU; g_uz /= magU;
  }

  g_vx = ny*g_uz - nz*g_uy;
  g_vy = nz*g_ux - nx*g_uz;
  g_vz = nx*g_uy - ny*g_ux;
}

void calculateSteps()
{
  int possibleSteps = (int)(MAX_DAC_UPDATES_PER_SEC / g_HzAbs);
  if (possibleSteps > MAX_ROTATION_STEPS) possibleSteps = MAX_ROTATION_STEPS;
  if (possibleSteps < MIN_ROTATION_STEPS) possibleSteps = MIN_ROTATION_STEPS;
  totalStepsForRotation = possibleSteps;
}

void f1(float x, float y, float z, float A)
{
  float mag = sqrtf(x*x + y*y + z*z);
  float bx = 0.0f, by = 0.0f, bz = 0.0f;

  if (mag > 0.0001f) {
    bx = (x / mag) * A;
    by = (y / mag) * A;
    bz = (z / mag) * A;
  }

  writeField_mT(bx, by, bz);
  activeMode = MODE_STATIC;
}

float validCorrectionScale(float scale)
{
  if (!isfinite(scale) || scale <= 0.0f) return 1.0f;
  if (scale > 20.0f) return 20.0f;
  return scale;
}

float validPhaseAdvance(float phase)
{
  return isfinite(phase) ? phase : 0.0f;
}

void setupRotatingField(
  float x, float y, float z, float A, float Hz, bool squareWave,
  float scaleX, float scaleY, float scaleZ,
  float phaseX, float phaseY, float phaseZ)
{
  g_A = A;
  g_squareWave = squareWave;
  g_scaleX = squareWave ? 1.0f : validCorrectionScale(scaleX);
  g_scaleY = squareWave ? 1.0f : validCorrectionScale(scaleY);
  g_scaleZ = squareWave ? 1.0f : validCorrectionScale(scaleZ);
  float correctedPhaseX = squareWave ? 0.0f : validPhaseAdvance(phaseX);
  float correctedPhaseY = squareWave ? 0.0f : validPhaseAdvance(phaseY);
  float correctedPhaseZ = squareWave ? 0.0f : validPhaseAdvance(phaseZ);
  g_phaseCosX = cosf(correctedPhaseX); g_phaseSinX = sinf(correctedPhaseX);
  g_phaseCosY = cosf(correctedPhaseY); g_phaseSinY = sinf(correctedPhaseY);
  g_phaseCosZ = cosf(correctedPhaseZ); g_phaseSinZ = sinf(correctedPhaseZ);
  g_dir = (Hz < 0.0f) ? -1.0f : 1.0f;
  g_HzAbs = fabsf(Hz);
  if (g_HzAbs < 0.001f) g_HzAbs = 0.001f;

  float maxFieldHz = MAX_DAC_UPDATES_PER_SEC / MIN_ROTATION_STEPS;
  if (g_HzAbs > maxFieldHz) g_HzAbs = maxFieldHz;

  calculateBasisVectors(x, y, z);
  calculateSteps();

  for (int i = 0; i < totalStepsForRotation; i++) {
    float phase = g_dir * (i / (float)totalStepsForRotation) * TWO_PI_F;
    if (squareWave) {
      stepCos[i] = (cosf(phase) >= 0.0f) ? 1.0f : -1.0f;
      stepSin[i] = (sinf(phase) >= 0.0f) ? 1.0f : -1.0f;
    } else {
      stepCos[i] = cosf(phase);
      stepSin[i] = sinf(phase);
    }
  }

  currentStep = 0;
  rotationStartUs = micros();
  lastDacStepUs = rotationStartUs;
  activeMode = MODE_ROTATING;
}

void f2(float x, float y, float z, float A, float Hz)
{
  setupRotatingField(x, y, z, A, Hz, false, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f);
}

void f2c(
  float x, float y, float z, float A, float Hz,
  float scaleX, float scaleY, float scaleZ,
  float phaseX, float phaseY, float phaseZ)
{
  setupRotatingField(
    x, y, z, A, Hz, false,
    scaleX, scaleY, scaleZ,
    phaseX, phaseY, phaseZ
  );
}

void f3(float x, float y, float z, float A, float Hz)
{
  setupRotatingField(x, y, z, A, Hz, true, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f);
}

void reportDiagnostics()
{
  Serial.print("DIAG tmag_samples=");
  Serial.print(tmagSamplesSent);
  Serial.print(" tmag_late=");
  Serial.print(tmagLateSamples);
  Serial.print(" tmag_missed_periods=");
  Serial.print(tmagMissedPeriods);
  Serial.print(" tmag_max_late_us=");
  Serial.print(tmagMaxLateUs);
  Serial.print(" dac_updates=");
  Serial.print(dacUpdates);
  Serial.print(" dac_xy_writes=");
  Serial.print(dacXYWrites);
  Serial.print(" dac_z_writes=");
  Serial.print(dacZWrites);
  Serial.print(" dac_skipped_for_tmag=");
  Serial.print(dacSkippedForTmag);
  Serial.print(" dac_max_write_us=");
  Serial.print(dacMaxWriteUs);
  Serial.print(" steps=");
  Serial.print(totalStepsForRotation);
  Serial.print(" max_dac_hz=");
  Serial.println(MAX_DAC_UPDATES_PER_SEC, 1);
}

void resetDiagnostics()
{
  tmagSamplesSent = 0;
  tmagMissedPeriods = 0;
  tmagLateSamples = 0;
  tmagMaxLateUs = 0;
  dacUpdates = 0;
  dacSkippedForTmag = 0;
  dacXYWrites = 0;
  dacZWrites = 0;
  dacMaxWriteUs = 0;
}

void executeRotation()
{
  if (activeMode != MODE_ROTATING) return;

  uint32_t now = micros();
  uint32_t stepInterval = (uint32_t)(1000000.0f / (g_HzAbs * totalStepsForRotation));
  uint32_t minStepInterval = (uint32_t)(1000000.0f / MAX_DAC_UPDATES_PER_SEC);
  if (stepInterval < minStepInterval) stepInterval = minStepInterval;

  if ((uint32_t)(now - lastDacStepUs) >= stepInterval) {
    if (!enoughTimeForDacWrite(now)) {
      dacSkippedForTmag++;
      return;
    }

    uint32_t elapsedSteps = (uint32_t)(now - lastDacStepUs) / stepInterval;
    if (elapsedSteps < 1) elapsedSteps = 1;
    lastDacStepUs += elapsedSteps * stepInterval;

    float elapsedS = (now - rotationStartUs) * 0.000001f;
    float phase = g_dir * TWO_PI_F * g_HzAbs * elapsedS;
    float c = cosf(phase);
    float s = sinf(phase);
    if (g_squareWave) {
      c = (c >= 0.0f) ? 1.0f : -1.0f;
      s = (s >= 0.0f) ? 1.0f : -1.0f;
    }

    currentStep = (int)fmodf(fabsf(g_HzAbs * elapsedS) * totalStepsForRotation, totalStepsForRotation);

    float bx, by, bz;
    if (g_squareWave) {
      bx = g_A * (g_ux * c + g_vx * s);
      by = g_A * (g_uy * c + g_vy * s);
      bz = g_A * (g_uz * c + g_vz * s);
    } else {
      float cx = c * g_phaseCosX - s * g_phaseSinX;
      float sx = s * g_phaseCosX + c * g_phaseSinX;
      float cy = c * g_phaseCosY - s * g_phaseSinY;
      float sy = s * g_phaseCosY + c * g_phaseSinY;
      float cz = c * g_phaseCosZ - s * g_phaseSinZ;
      float sz = s * g_phaseCosZ + c * g_phaseSinZ;
      bx = g_A * g_scaleX * (g_ux * cx + g_vx * sx);
      by = g_A * g_scaleY * (g_uy * cy + g_vy * sy);
      bz = g_A * g_scaleZ * (g_uz * cz + g_vz * sz);
    }

    writeField_mT(bx, by, bz);
  }
}

// ============================================================
// Non-blocking ASCII command parser
// ============================================================

float nextFloatToken()
{
  char *p = strtok(nullptr, " \t\r\n");
  if (!p) return 0.0f;
  return atof(p);
}

void executeCommand(char *line)
{
  char *cmd = strtok(line, " \t\r\n");
  if (!cmd) return;

  if (strcasecmp(cmd, "stop") == 0) {
    // STOP only stops the field command and returns DACs to neutral.
    // It intentionally does NOT turn the ESCON drivers on/off.
    activeMode = MODE_STOP;
    zeroCoils();
    return;
  }

  if (strcasecmp(cmd, "drivers") == 0 ||
      strcasecmp(cmd, "driver") == 0 ||
      strcasecmp(cmd, "enable") == 0 ||
      strcasecmp(cmd, "en") == 0) {
    char *p = strtok(nullptr, " 	");
    if (!p) return;

    if (strcasecmp(p, "on") == 0 || strcmp(p, "1") == 0 || strcasecmp(p, "high") == 0) {
      motorDriversOn();
      reportDriverState();
    } else if (strcasecmp(p, "off") == 0 || strcmp(p, "0") == 0 || strcasecmp(p, "low") == 0) {
      motorDriversOff();
      reportDriverState();
    } else if (strcasecmp(p, "status") == 0 || strcmp(p, "?") == 0) {
      reportDriverState();
    }
    return;
  }

  if (strcasecmp(cmd, "cal") == 0) {
    char *p;
    if ((p = strtok(nullptr, " \t\r\n"))) c_xP = atof(p);
    if ((p = strtok(nullptr, " \t\r\n"))) c_xM = atof(p);
    if ((p = strtok(nullptr, " \t\r\n"))) c_yP = atof(p);
    if ((p = strtok(nullptr, " \t\r\n"))) c_yM = atof(p);
    if ((p = strtok(nullptr, " \t\r\n"))) c_z  = atof(p);
    return;
  }

  if (strcasecmp(cmd, "coil") == 0) {
    char *channel = strtok(nullptr, " \t\r\n");
    float amps = nextFloatToken();
    if (channel && writeSingleCoilAmps(channel, amps)) {
      Serial.print("ACK_COIL ");
      Serial.print(channel);
      Serial.print(" ");
      Serial.println(amps, 4);
    } else {
      Serial.println("ERR_COIL");
    }
    return;
  }

  if (strcasecmp(cmd, "diag") == 0 || strcasecmp(cmd, "status") == 0) {
    char *p = strtok(nullptr, " \t\r\n");
    if (p && strcasecmp(p, "reset") == 0) {
      resetDiagnostics();
      Serial.println("DIAG_RESET");
    } else {
      reportDiagnostics();
    }
    return;
  }

  if (strcasecmp(cmd, "f1") == 0) {
    float x = nextFloatToken();
    float y = nextFloatToken();
    float z = nextFloatToken();
    float A = nextFloatToken();
    f1(x, y, z, A);
    return;
  }

  if (strcasecmp(cmd, "f2c") == 0) {
    float x = nextFloatToken();
    float y = nextFloatToken();
    float z = nextFloatToken();
    float A = nextFloatToken();
    float hz = nextFloatToken();
    float scaleX = nextFloatToken();
    float scaleY = nextFloatToken();
    float scaleZ = nextFloatToken();
    float phaseX = nextFloatToken();
    float phaseY = nextFloatToken();
    float phaseZ = nextFloatToken();
    f2c(x, y, z, A, hz, scaleX, scaleY, scaleZ, phaseX, phaseY, phaseZ);
    return;
  }

  if (strcasecmp(cmd, "f2") == 0 || strcasecmp(cmd, "f3") == 0) {
    bool squareWave = (strcasecmp(cmd, "f3") == 0);
    float x = nextFloatToken();
    float y = nextFloatToken();
    float z = nextFloatToken();
    float A = nextFloatToken();
    float hz = nextFloatToken();
    if (squareWave) {
      f3(x, y, z, A, hz);
    } else {
      f2(x, y, z, A, hz);
    }
    return;
  }
}

void serviceSerialCommands()
{
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n' || c == '\r') {
      if (cmdIndex > 0) {
        cmdLine[cmdIndex] = '\0';
        executeCommand(cmdLine);
        cmdIndex = 0;
      }
    } else {
      if (cmdIndex < sizeof(cmdLine) - 1) {
        cmdLine[cmdIndex++] = c;
      } else {
        cmdIndex = 0; // overflow protection
      }
    }
  }
}

// ============================================================
// Setup / loop
// ============================================================
void setup()
{
  setupDriverEnablePins();

  pinMode(TMAG_CS_PIN, OUTPUT);
  digitalWriteFast(TMAG_CS_PIN, HIGH);

  Serial.begin(2000000);
  while (!Serial && millis() < 3000) {}

  Wire.begin();
  Wire1.begin();
  Wire.setClock(DAC_I2C_HZ);
  Wire1.setClock(DAC_I2C_HZ);

  if (!dacXY.begin(DAC_XY_ADDR, &Wire)) {
    Serial.println("ERR_DAC_XY");
    while (1) {}
  }

  if (!dacZ.begin(DAC_Z_ADDR, &Wire1)) {
    Serial.println("ERR_DAC_Z");
    while (1) {}
  }

  Wire.setClock(DAC_I2C_HZ);
  Wire1.setClock(DAC_I2C_HZ);

  zeroCoils();

  SPI.begin();
  configureTMAG5170();

  nextTmagSampleUs = micros() + TMAG_SAMPLE_PERIOD_US;
  Serial.println("TEENSY_FIELD_TMAG_READY");
}

void loop()
{
  serviceTMAGStream();
  serviceSerialCommands();
  executeRotation();
  serviceTMAGStream();
}
