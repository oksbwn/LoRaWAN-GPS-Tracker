#include <Arduino.h>
#include <lmic.h>
#include <hal/hal.h>
#include <SPI.h>

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BMP280.h>

#include "config.h"    // must define OTAA keys, loraDataPublishInterval, region (e.g. CFG_in866)

// Disable unused MAC features for Class A
#define DISABLE_PING 1
#define DISABLE_BEACONS 1

// ---------- Sensor objects ----------
Adafruit_MPU6050 mpu;
Adafruit_BMP280 bmp;

// ---------- LoRa payload buffer (10 bytes) ----------
// Format:
// 0-1: t_bmp   int16, °C x100
// 2-3: p_bmp   uint16, hPa x10
// 4-5: alt     int16, m
// 6-7: accMag  int16, m/s^2 x100
// 8-9: t_mpu   int16, °C x100
static uint8_t loraDataPackets[20];
static osjob_t sendjob;
static uint16_t batteryPercent = 0;
static uint16_t batteryVoltage_mV = 0;  // NEW: raw voltage in mV

// ---------- LMIC pin map for Heltec WiFi LoRa 32 V1/V2 ----------
const lmic_pinmap lmic_pins = {
  .nss  = 18,
  .rxtx = LMIC_UNUSED_PIN,
  .rst  = 14,
  .dio  = { 26, 33, 32 }
};

void printHex2(unsigned v) {
  v &= 0xFF;
  if (v < 16) Serial.print('0');
  Serial.print(v, HEX);
}

// ---------- LMIC event handler ----------
void onEvent(ev_t ev) {
  Serial.print(os_getTime());
  Serial.print(F(": "));
  switch (ev) {
    case EV_JOINING:
      Serial.println(F("EV_JOINING"));
      break;

    case EV_JOINED:
      Serial.println(F("EV_JOINED"));
      {
        u4_t netid = 0;
        devaddr_t devaddr = 0;
        u1_t nwkKey[16];
        u1_t artKey[16];
        LMIC_getSessionKeys(&netid, &devaddr, nwkKey, artKey);
        Serial.print(F("netid: "));   Serial.println(netid, DEC);
        Serial.print(F("devaddr: ")); Serial.println(devaddr, HEX);

        Serial.print(F("AppSKey: "));
        for (size_t i = 0; i < sizeof(artKey); ++i) {
          if (i != 0) Serial.print(' ');
          printHex2(artKey[i]);
        }
        Serial.println();

        Serial.print(F("NwkSKey: "));
        for (size_t i = 0; i < sizeof(nwkKey); ++i) {
          if (i != 0) Serial.print(' ');
          printHex2(nwkKey[i]);
        }
        Serial.println();
      }
      LMIC_setLinkCheckMode(0);
      break;

    case EV_JOIN_FAILED:
      Serial.println(F("EV_JOIN_FAILED"));
      break;

    case EV_REJOIN_FAILED:
      Serial.println(F("EV_REJOIN_FAILED"));
      break;

    case EV_TXSTART:
      Serial.println(F("EV_TXSTART"));
      break;

    case EV_TXCOMPLETE:
      Serial.println(F("EV_TXCOMPLETE (includes waiting for RX windows)"));
      if (LMIC.txrxFlags & TXRX_ACK)
        Serial.println(F("Received ack"));

      if (LMIC.dataLen) {
        Serial.print(F("Received "));
        Serial.print(LMIC.dataLen);
        Serial.println(F(" bytes"));
        Serial.print(F("Data: "));
        for (int i = 0; i < LMIC.dataLen; i++) {
          Serial.print(LMIC.frame[LMIC.dataBeg + i], HEX);
        }
        Serial.println();
      }
      break;

    case EV_JOIN_TXCOMPLETE:
      Serial.println(F("EV_JOIN_TXCOMPLETE: no JoinAccept"));
      break;

    case EV_RESET:
      Serial.println(F("EV_RESET"));
      break;

    case EV_LOST_TSYNC:
      Serial.println(F("EV_LOST_TSYNC"));
      break;

    case EV_RXCOMPLETE:
      Serial.println(F("EV_RXCOMPLETE"));
      break;

    case EV_LINK_DEAD:
      Serial.println(F("EV_LINK_DEAD"));
      break;

    case EV_LINK_ALIVE:
      Serial.println(F("EV_LINK_ALIVE"));
      break;

    case EV_TXCANCELED:
      Serial.println(F("EV_TXCANCELED"));
      break;

    default:
      Serial.print(F("Unknown event: "));
      Serial.println((unsigned)ev);
      break;
  }
}

void encodePayloadWithSensors() {
  // ---------- READ SENSORS ----------
  
  // Read MPU6050 (6-axis + temp)
  sensors_event_t a, g, temp_mpu;
  mpu.getEvent(&a, &g, &temp_mpu);  // accel (m/s²), gyro (rad/s), temp °C

  // Read BMP280
  float t_bmp  = bmp.readTemperature();      // °C
  float p_bmp  = bmp.readPressure() / 100.0f; // hPa

  // ---------- SCALE VALUES ----------
  
  // Accel X/Y/Z: m/s² × 100
  int16_t ax_i = (int16_t)roundf(a.acceleration.x * 100.0f);
  int16_t ay_i = (int16_t)roundf(a.acceleration.y * 100.0f);
  int16_t az_i = (int16_t)roundf(a.acceleration.z * 100.0f);

  // Gyro X/Y/Z: rad/s × 1000
  int16_t gx_i = (int16_t)roundf(g.gyro.x * 1000.0f);
  int16_t gy_i = (int16_t)roundf(g.gyro.y * 1000.0f);
  int16_t gz_i = (int16_t)roundf(g.gyro.z * 1000.0f);

  // BMP Temp: °C × 100  
  int16_t t_bmp_i = (int16_t)roundf(t_bmp * 100.0f);

  // BMP Pressure: hPa × 10
  uint16_t p_bmp_i = (uint16_t)roundf(p_bmp * 10.0f);

  // ---------- PACK 20 BYTES (big-endian) ----------
  
  // Bytes 0-1: Accel X
  loraDataPackets[0] = (ax_i >> 8) & 0xFF; loraDataPackets[1] = ax_i & 0xFF;
  
  // Bytes 2-3: Accel Y  
  loraDataPackets[2] = (ay_i >> 8) & 0xFF; loraDataPackets[3] = ay_i & 0xFF;
  
  // Bytes 4-5: Accel Z
  loraDataPackets[4] = (az_i >> 8) & 0xFF; loraDataPackets[5] = az_i & 0xFF;
  
  // Bytes 6-7: Gyro X
  loraDataPackets[6] = (gx_i >> 8) & 0xFF; loraDataPackets[7] = gx_i & 0xFF;
  
  // Bytes 8-9: Gyro Y
  loraDataPackets[8] = (gy_i >> 8) & 0xFF; loraDataPackets[9] = gy_i & 0xFF;
  
  // Bytes 10-11: Gyro Z
  loraDataPackets[10] = (gz_i >> 8) & 0xFF; loraDataPackets[11] = gz_i & 0xFF;
  
  // Bytes 12-13: BMP Temp
  loraDataPackets[12] = (t_bmp_i >> 8) & 0xFF; loraDataPackets[13] = t_bmp_i & 0xFF;
  
  // Bytes 14-15: BMP Pressure
  loraDataPackets[14] = (p_bmp_i >> 8) & 0xFF; loraDataPackets[15] = p_bmp_i & 0xFF;
  
  // Bytes 16-17: Battery % (from readBatteryVoltage())
  // Bytes 18-19: Battery mV (from readBatteryVoltage())

  // ---------- BATTERY ----------
  readBatteryVoltage();
  loraDataPackets[16] = (batteryPercent >> 8) & 0xFF;
  loraDataPackets[17] = batteryPercent & 0xFF;
  loraDataPackets[18] = (batteryVoltage_mV >> 8) & 0xFF;
  loraDataPackets[19] = batteryVoltage_mV & 0xFF;

  // ---------- DEBUG OUTPUT ----------
  Serial.println(F("=== 20-BYTE SENSOR PAYLOAD ==="));
  Serial.print(F("AX:")); Serial.print(a.acceleration.x, 3);
  Serial.print(F(" AY:")); Serial.print(a.acceleration.y, 3);
  Serial.print(F(" AZ:")); Serial.println(a.acceleration.z, 3);
  
  Serial.print(F("GX:")); Serial.print(g.gyro.x, 3);
  Serial.print(F(" GY:")); Serial.print(g.gyro.y, 3);
  Serial.print(F(" GZ:")); Serial.println(g.gyro.z, 3);
  
  Serial.print(F("BMP T:")); Serial.print(t_bmp, 2);
  Serial.print(F("C P:")); Serial.print(p_bmp, 1);
  Serial.print(F("hPa Batt:")); Serial.print(batteryPercent);
  Serial.print(F("% (")); Serial.print(batteryVoltage_mV); Serial.println(F("mV)"));
  
  Serial.print(F("RAW: "));
  for (int i = 0; i < 20; i++) {
    if (loraDataPackets[i] < 16) Serial.print('0');
    Serial.print(loraDataPackets[i], HEX);
    Serial.print(' ');
  }
  Serial.println();
}


// ---------- LMIC send ----------
void do_send(osjob_t* j) {
  if (LMIC.opmode & OP_TXRXPEND) {
    Serial.println(F("OP_TXRXPEND, not sending"));
  } else {
    encodePayloadWithSensors();
    LMIC_setTxData2(1, loraDataPackets, sizeof(loraDataPackets), 0); // port 1[web:120][web:131]
    Serial.println(F("Packet queued"));
  }
}

// ---------- Setup ----------
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println(F("Starting LoRaWAN Sensor Node (MPU6050 + BMP280)"));

  // I2C for sensors (your chosen pins)
  Wire.begin(21, 13);           // SDA=21, SCL=13 on your Heltec board[web:62]

  // Init MPU6050
  if (!mpu.begin(0x68, &Wire)) {
    Serial.println(F("Failed to find MPU6050"));
    while (1) delay(10);
  }
  Serial.println(F("MPU6050 found"));
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_10_HZ);  // smoother readings[web:86][web:133]

  // Init BMP280
  if (!bmp.begin(0x76)) {
    Serial.println(F("BMP280 not found at 0x76, trying 0x77..."));
    if (!bmp.begin(0x77)) {
      Serial.println(F("BMP280 not found"));
      while (1) delay(10);
    }
  }
  Serial.println(F("BMP280 found"));
  bmp.setSampling(
    Adafruit_BMP280::MODE_NORMAL,
    Adafruit_BMP280::SAMPLING_X2,
    Adafruit_BMP280::SAMPLING_X16,
    Adafruit_BMP280::FILTER_X16,
    Adafruit_BMP280::STANDBY_MS_500
  );                                            // typical config[web:42][web:61]

#ifdef CFG_in866
  Serial.println(F("Using IN866 (India 865–867 MHz)"));
#endif

  // LMIC init
  os_init();
  LMIC_reset();
  LMIC_setClockError(MAX_CLOCK_ERROR * 5 / 100);

  Serial.println(F("LMIC initialized, starting first uplink..."));
  do_send(&sendjob);
}

// ---------- Loop ----------
void loop() {
  os_runloop_once();

  // Periodic uplink using interval from config.h
  static unsigned long lastLoraDataPublishTime = 0;
  if (millis() - lastLoraDataPublishTime > (unsigned long)loraDataPublishInterval * 1000UL) {
    lastLoraDataPublishTime = millis();
    do_send(&sendjob);
  }
}

void readBatteryVoltage() {
  // Heltec WiFi LoRa 32: GPIO 0 = battery sense (0-3.65V measured, actual 0-4.2V after divider)
  analogReadResolution(12);        // 12-bit ADC (0-4095)
  analogSetAttenuation(ADC_11db);  // Full 0-3.3V+ range
  
  int raw = analogRead(0);         // GPIO 0 (battery sense)
  
  // Convert ADC to voltage: (raw/4095) * 3.65V * 2.0 (voltage divider)
  float voltage_measured = (raw / 4095.0f) * 3.65f;
  float voltage_actual = voltage_measured * 2.0f;  // Undo divider
  
  // Clamp to realistic LiPo range
  if (voltage_actual > 4.2f) voltage_actual = 4.2f;
  if (voltage_actual < 2.8f) voltage_actual = 2.8f;
  
  // Store as mV (3000-4200 range → uint16)
  batteryVoltage_mV = (uint16_t)roundf(voltage_actual * 1000.0f);
  
  // Calculate percentage (linear approximation)
  batteryPercent = (uint16_t)((voltage_actual - 3.0f) / (4.2f - 3.0f) * 100.0f);
  if (batteryPercent > 100) batteryPercent = 100;
  if (batteryPercent < 0) batteryPercent = 0;
  
  Serial.print(F("Battery: "));
  Serial.print(voltage_actual, 2);
  Serial.print(F("V ("));
  Serial.print(batteryVoltage_mV);
  Serial.print(F("mV, "));
  Serial.print(batteryPercent);
  Serial.println(F("%)"));
}
