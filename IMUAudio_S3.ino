/*
 * XIAO ESP32S3 + MPU-6050 + MAX4466 | IMU 500 Hz + ADPCM Audio 8 kHz (v4)
 * -----------------------------------------------------------------------
 * Wiring:
 *   MPU-6050 SDA -> D4 (GPIO 5), SCL -> D5 (GPIO 6), AD0 -> GND (0x68)
 *   MAX4466 OUT  -> A0 (GPIO 1)   <-- ADC pin, NOT I2C
 *   Both sensors VCC -> 3V3, GND -> GND
 *
 * Streams (separate BLE characteristics):
 *   DATA  (6e400003-...) : IMU packets, 16 samples/pkt, CRC-16
 *   AUDIO (6e400005-...) : IMA-ADPCM audio, 8 kHz, 4-bit/sample
 *                          packet = 8-byte header + N ADPCM bytes
 *                          each ADPCM byte = 2 samples (low nibble first)
 *   CTRL  (6e400002-...) : 0x01 start, 0x02 stop, 0x03 reset, 0x04 cal gyro,
 *                          0x05 ping, 0x06 audio ADPCM on, 0x07 audio off
 *   STATUS(6e400004-...) : JSON incl. "mac", "audioHz", "audioMode"
 *
 * ADPCM format (IMA/DVI, standard):
 *   Per packet, audioSeq increments. The first sample of each packet is
 *   encoded relative to the previous packet's final predictor/step, so the
 *   decoder must process packets in order. Dashboard does this.
 *
 * Bandwidth: audio 8 kHz * 0.5 B/sample = 4 KB/s; IMU ~5.76 KB/s; total ~9.8 KB/s.
 * Fits BLE GATT notify comfortably with MTU 247 and 7.5-15 ms conn interval.
 */

#include <Arduino.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <esp_timer.h>
#include <esp_mac.h>

// ===================== USER CONFIGURATION =====================
#define BLE_DEVICE_NAME      "XIAO-IMU-200Hz"

static constexpr int I2C_SDA_PIN     = 5;
static constexpr int I2C_SCL_PIN     = 6;
static constexpr uint32_t I2C_FREQ   = 400000;
static constexpr int AUDIO_ADC_PIN   = 1;        // A0

static constexpr uint32_t IMU_RATE_HZ      = 500;
static constexpr uint32_t IMU_PERIOD_US    = 1000000UL / IMU_RATE_HZ;
static constexpr uint32_t AUDIO_RATE_HZ    = 8000;
static constexpr uint32_t AUDIO_PERIOD_US  = 1000000UL / AUDIO_RATE_HZ;

static constexpr uint8_t ACCEL_FS_IDX = 2; // ±8g
static constexpr uint8_t GYRO_FS_IDX  = 1; // ±500 °/s

#define SERVICE_UUID       "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CTRL_CHAR_UUID     "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define DATA_CHAR_UUID     "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
#define STATUS_CHAR_UUID   "6e400004-b5a3-f393-e0a9-e50e24dcca9e"
#define AUDIO_CHAR_UUID    "6e400005-b5a3-f393-e0a9-e50e24dcca9e"

static constexpr uint8_t CMD_START_REC  = 0x01;
static constexpr uint8_t CMD_STOP_REC   = 0x02;
static constexpr uint8_t CMD_RESET_DATA = 0x03;
static constexpr uint8_t CMD_CAL_GYRO   = 0x04;
static constexpr uint8_t CMD_PING       = 0x05;
static constexpr uint8_t CMD_AUDIO_ON   = 0x06;
static constexpr uint8_t CMD_AUDIO_OFF  = 0x07;

static constexpr uint8_t PACKET_MAGIC     = 0xA5;
static constexpr uint8_t AUDIO_MAGIC      = 0xA6;
static constexpr uint8_t PACKET_VERSION   = 0x01;
static constexpr uint8_t FLAG_RECORDING   = 0x10;
static constexpr uint8_t FLAG_CALIBRATED  = 0x20;
static constexpr uint8_t FLAG_I2C_ERROR   = 0x40;
static constexpr uint8_t FLAG_OVERFLOW    = 0x80;

static constexpr uint8_t  HEADER_SIZE        = 12;
static constexpr uint8_t  SAMPLE_SIZE        = 14;
static constexpr uint8_t  MAX_BATCH_SAMPLES  = 16;
static constexpr uint16_t DESIRED_BLE_MTU    = 247;
static constexpr uint32_t MAX_BATCH_AGE_US   = 90000;

// Audio packet: 8-byte header + N ADPCM bytes. N <= 64 => 64*2 = 128 samples
// = 16 ms of audio per packet at 8 kHz.
static constexpr uint8_t AUDIO_HEADER_SIZE = 8;
static constexpr uint8_t AUDIO_MAX_BYTES   = 64;

static constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
static constexpr uint8_t REG_CONFIG       = 0x1A;
static constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
static constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
static constexpr uint8_t REG_INT_ENABLE   = 0x38;
static constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
static constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
static constexpr uint8_t REG_PWR_MGMT_2   = 0x6C;
static constexpr uint8_t REG_WHO_AM_I     = 0x75;

// ===================== DATA STRUCTURES =====================
struct RawSample {
  uint32_t ts_us;
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
};

struct __attribute__((packed)) PacketHeader {
  uint8_t  magic;
  uint8_t  versionFlags;
  uint16_t seq;
  uint32_t t0_us;
  uint8_t  count;
  uint8_t  rangeConfig;
  uint16_t crc16;   // little-endian
};

struct __attribute__((packed)) PacketSample {
  uint16_t dt_us;
  int16_t  ax, ay, az;
  int16_t  gx, gy, gz;
};

// Audio packet header (8 bytes):
//   magic(1) versionFlags(1) seq(2 LE) t0_us(4 LE)
//   followed by count bytes of ADPCM; count is implied by packet length.
struct __attribute__((packed)) AudioPacketHeader {
  uint8_t  magic;
  uint8_t  versionFlags;
  uint16_t seq;
  uint32_t t0_us;
};

// ===================== RING BUFFERS =====================
static constexpr uint32_t IMU_RING_SIZE = 4096;
static constexpr uint32_t IMU_RING_MASK = IMU_RING_SIZE - 1;
static RawSample imuRing[IMU_RING_SIZE];
static volatile uint32_t imuHead = 0;
static volatile uint32_t imuTail = 0;

// Audio ring stores raw PCM (int16) samples so ADPCM encoding can be done
// in the BLE task (keeps audioTask simple and deterministic).
static constexpr uint32_t AUDIO_RING_SIZE = 4096;  // 0.5 s at 8 kHz
static constexpr uint32_t AUDIO_RING_MASK = AUDIO_RING_SIZE - 1;
struct AudioPcmSample { uint32_t ts_us; int16_t pcm; };
static AudioPcmSample audioRing[AUDIO_RING_SIZE];
static volatile uint32_t audioHead = 0;
static volatile uint32_t audioTail = 0;

// ===================== GLOBAL STATE =====================
static uint8_t mpuAddr = 0x68;
static uint8_t mpuWhoAmI = 0x00;
static char    bleMacStr[18] = "00:00:00:00:00:00";

static BLEServer*         pServer     = nullptr;
static BLECharacteristic* pDataChar   = nullptr;
static BLECharacteristic* pAudioChar  = nullptr;
static BLECharacteristic* pCtrlChar   = nullptr;
static BLECharacteristic* pStatusChar = nullptr;

static volatile bool     deviceConnected = false;
static volatile bool     advRestartDue   = false;
static volatile uint32_t disconnectMs    = 0;
static volatile uint16_t connId          = 0;
static volatile uint16_t activeMtu       = 23;
static volatile bool     isRecording     = false;
static volatile bool     isCalibrated    = false;
static volatile bool     calRequested    = false;
static volatile bool     resetRequested  = false;
static volatile bool     statusRequested = false;
static volatile bool     flushRequested  = false;
static volatile bool     audioEnabled    = true;

static volatile uint32_t overflowCount      = 0;
static volatile uint32_t i2cErrorCount      = 0;
static volatile uint32_t audioOverflowCount = 0;
static volatile uint16_t packetSeq          = 0;
static volatile uint16_t audioSeq           = 0;

static volatile bool pktOverflowLatch = false;
static volatile bool pktI2cErrLatch   = false;

static int32_t calSumX = 0, calSumY = 0, calSumZ = 0;
static uint16_t calSamplesRemaining = 0;
static float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;

static TaskHandle_t imuTaskHandle   = nullptr;
static TaskHandle_t audioTaskHandle = nullptr;
static TaskHandle_t bleTaskHandle   = nullptr;
static esp_timer_handle_t imuTimer  = nullptr;

static uint8_t imuTxBuffer[HEADER_SIZE + MAX_BATCH_SAMPLES * SAMPLE_SIZE];
static uint8_t audioTxBuffer[AUDIO_HEADER_SIZE + AUDIO_MAX_BYTES];

// ===================== ADPCM ENCODER (IMA/DVI) =====================
// Standard IMA ADPCM tables.
static const int8_t kIndexTable[16] = {
  -1, -1, -1, -1, 2, 4, 6, 8,
  -1, -1, -1, -1, 2, 4, 6, 8
};
static const int16_t kStepTable[89] = {
  7,8,9,10,11,12,13,14,16,17,19,21,23,25,28,31,34,37,41,45,50,55,60,66,73,80,
  88,97,107,118,130,143,157,173,190,209,230,253,279,307,337,371,408,449,494,544,
  598,658,724,796,876,963,1060,1166,1282,1411,1552,1707,1878,2066,2272,2499,2749,
  3024,3327,3660,4026,4428,4871,5358,5894,6484,7132,7845,8630,9493,10442,11487,
  12635,13899,15289,16818,18500,20350,22385,24623,27086,29794,32767
};

struct AdpcmState {
  int32_t predictor = 0;
  int8_t  index     = 0;
};

static inline uint8_t adpcmEncodeSample(AdpcmState& st, int16_t sample) {
  int32_t pred = st.predictor;
  int32_t step = kStepTable[st.index];
  int32_t diff = static_cast<int32_t>(sample) - pred;
  uint8_t code = 0;
  if (diff < 0) { code = 8; diff = -diff; }
  int32_t vpdiff = step >> 3;
  if (diff >= step)      { code |= 4; diff -= step; vpdiff += step; }
  step >>= 1;
  if (diff >= step)      { code |= 2; diff -= step; vpdiff += step; }
  step >>= 1;
  if (diff >= step)      { code |= 1; vpdiff += step; }

  if (code & 8) pred -= vpdiff; else pred += vpdiff;
  if (pred > 32767) pred = 32767;
  if (pred < -32768) pred = -32768;
  st.predictor = pred;

  st.index += kIndexTable[code & 0x0F];
  if (st.index < 0)  st.index = 0;
  if (st.index > 88) st.index = 88;
  return code & 0x0F;
}

// ===================== SIMPLE FILTER =====================
struct Biquad {
  float b0=0,b1=0,b2=0,a1=0,a2=0,z1=0,z2=0;
  inline float process(float x){ float y=b0*x+z1; z1=b1*x-a1*y+z2; z2=b2*x-a2*y; return y; }
};
static Biquad hpAudio, lpAudio;
static void designBiquadLP(Biquad& f, float fc, float fs){
  float w0=2.0f*PI*fc/fs, cw=cosf(w0), sw=sinf(w0), alpha=sw/(2.0f*0.70710678f);
  float a0=1.0f+alpha;
  f.b0=((1.0f-cw)/2.0f)/a0; f.b1=(1.0f-cw)/a0; f.b2=f.b0;
  f.a1=(-2.0f*cw)/a0; f.a2=(1.0f-alpha)/a0;
}
static void designBiquadHP(Biquad& f, float fc, float fs){
  float w0=2.0f*PI*fc/fs, cw=cosf(w0), sw=sinf(w0), alpha=sw/(2.0f*0.70710678f);
  float a0=1.0f+alpha;
  f.b0=((1.0f+cw)/2.0f)/a0; f.b1=(-(1.0f+cw))/a0; f.b2=f.b0;
  f.a1=(-2.0f*cw)/a0; f.a2=(1.0f-alpha)/a0;
}

// ===================== CRC =====================
static uint16_t computePacketCrc(const uint8_t* buf, size_t payloadBytes) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < 10; i++) {
    crc ^= static_cast<uint16_t>(buf[i]) << 8;
    for (uint8_t b = 0; b < 8; b++) crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
  }
  size_t end = HEADER_SIZE + payloadBytes;
  for (size_t i = HEADER_SIZE; i < end; i++) {
    crc ^= static_cast<uint16_t>(buf[i]) << 8;
    for (uint8_t b = 0; b < 8; b++) crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
  }
  return crc;
}

static inline int16_t clampInt16(int32_t v) {
  if (v > 32767) return 32767;
  if (v < -32768) return -32768;
  return static_cast<int16_t>(v);
}

// ===================== I2C / MPU-6050 =====================
static bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}
static bool readRegs(uint8_t addr, uint8_t reg, uint8_t* dst, uint8_t len) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  uint8_t n = Wire.requestFrom(addr, len, static_cast<uint8_t>(true));
  if (n != len) return false;
  for (uint8_t i = 0; i < len; i++) dst[i] = Wire.read();
  return true;
}

static bool initMPU6050() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_FREQ); Wire.setTimeOut(5);
  uint8_t cands[2] = {0x68, 0x69};
  bool found = false;
  for (uint8_t c : cands) {
    uint8_t id = 0;
    if (readRegs(c, REG_WHO_AM_I, &id, 1) && id != 0x00 && id != 0xFF) {
      mpuAddr = c; mpuWhoAmI = id; found = true; break;
    }
  }
  if (!found) { Serial.println("[MPU6050] not found"); return false; }
  writeReg(mpuAddr, REG_PWR_MGMT_1, 0x80); delay(100);
  if (!writeReg(mpuAddr, REG_PWR_MGMT_1, 0x01)) return false;
  delay(10);
  writeReg(mpuAddr, REG_PWR_MGMT_2, 0x00);
  writeReg(mpuAddr, REG_CONFIG, 0x02);
  writeReg(mpuAddr, REG_SMPLRT_DIV, 1);
  writeReg(mpuAddr, REG_GYRO_CONFIG,  static_cast<uint8_t>(GYRO_FS_IDX << 3));
  writeReg(mpuAddr, REG_ACCEL_CONFIG, static_cast<uint8_t>(ACCEL_FS_IDX << 3));
  writeReg(mpuAddr, REG_INT_ENABLE, 0x00);
  Serial.printf("[MPU6050] 0x%02X WHO=0x%02X IMU=%lu Hz\n", mpuAddr, mpuWhoAmI, (unsigned long)IMU_RATE_HZ);
  return true;
}

static bool readMPU6050Burst(RawSample& s) {
  uint8_t raw[14];
  if (!readRegs(mpuAddr, REG_ACCEL_XOUT_H, raw, 14)) return false;
  s.ts_us = micros();
  s.ax = static_cast<int16_t>((raw[0]<<8)|raw[1]);
  s.ay = static_cast<int16_t>((raw[2]<<8)|raw[3]);
  s.az = static_cast<int16_t>((raw[4]<<8)|raw[5]);
  int16_t gx = static_cast<int16_t>((raw[8]<<8)|raw[9]);
  int16_t gy = static_cast<int16_t>((raw[10]<<8)|raw[11]);
  int16_t gz = static_cast<int16_t>((raw[12]<<8)|raw[13]);
  if (calSamplesRemaining > 0) {
    calSumX += gx; calSumY += gy; calSumZ += gz; calSamplesRemaining--;
    if (calSamplesRemaining == 0) {
      gyroBiasX = calSumX/200.0f; gyroBiasY = calSumY/200.0f; gyroBiasZ = calSumZ/200.0f;
      isCalibrated = true; statusRequested = true;
    }
  }
  s.gx = clampInt16(static_cast<int32_t>(lroundf(gx - gyroBiasX)));
  s.gy = clampInt16(static_cast<int32_t>(lroundf(gy - gyroBiasY)));
  s.gz = clampInt16(static_cast<int32_t>(lroundf(gz - gyroBiasZ)));
  return true;
}

// ===================== STATUS JSON =====================
static void sendStatusPacket() {
  if (!deviceConnected || pStatusChar == nullptr) return;
  char json[288];
  int len = snprintf(json, sizeof(json),
      "{\"hz\":%lu,\"mac\":\"%s\",\"who\":\"0x%02X\",\"addr\":\"0x%02X\","
      "\"afs\":%u,\"gfs\":%u,\"rec\":%u,\"cal\":%u,\"mtu\":%u,\"seq\":%u,"
      "\"ovf\":%lu,\"i2cErr\":%lu,\"audioHz\":%lu,\"audioMode\":\"adpcm\","
      "\"audioOvf\":%lu}",
      (unsigned long)IMU_RATE_HZ, bleMacStr, mpuWhoAmI, mpuAddr,
      ACCEL_FS_IDX, GYRO_FS_IDX,
      isRecording?1U:0U, isCalibrated?1U:0U, activeMtu, packetSeq,
      (unsigned long)overflowCount, (unsigned long)i2cErrorCount,
      (unsigned long)AUDIO_RATE_HZ, (unsigned long)audioOverflowCount);
  if (len > 0) {
    pStatusChar->setValue(reinterpret_cast<uint8_t*>(json), static_cast<size_t>(len));
    pStatusChar->notify();
  }
}

// ===================== BLE CALLBACKS =====================
class ServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* server, esp_ble_gatts_cb_param_t* param) override {
    connId = param->connect.conn_id; deviceConnected = true;
    advRestartDue = false; resetRequested = true;
    activeMtu = BLEDevice::getMTU();
    server->updateConnParams(param->connect.remote_bda, 0x06, 0x0C, 0, 400);
    statusRequested = true;
    Serial.printf("[BLE] Conn connId=%u MTU=%u\n", connId, activeMtu);
  }
  void onDisconnect(BLEServer* server) override {
    deviceConnected = false; isRecording = false; activeMtu = 23;
    disconnectMs = millis(); advRestartDue = true;
    Serial.println("[BLE] Disconnected");
  }
};

class ControlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pChar) override {
    const uint8_t* data = pChar->getData(); size_t len = pChar->getLength();
    if (!data || len == 0) return;
    uint8_t cmd = data[0];
    switch (cmd) {
      case CMD_START_REC:  isRecording=true; statusRequested=true; Serial.println("[CMD] START"); break;
      case CMD_STOP_REC:   flushRequested=true; isRecording=false; statusRequested=true; Serial.println("[CMD] STOP"); break;
      case CMD_RESET_DATA: resetRequested=true; statusRequested=true; Serial.println("[CMD] RESET"); break;
      case CMD_CAL_GYRO:   calRequested=true; Serial.println("[CMD] CAL"); break;
      case CMD_PING:       statusRequested=true; break;
      case CMD_AUDIO_ON:   audioEnabled=true; Serial.println("[CMD] AUDIO ON"); break;
      case CMD_AUDIO_OFF:  audioEnabled=false; Serial.println("[CMD] AUDIO OFF"); break;
      default: break;
    }
  }
};

// ===================== TIMERS / TASKS =====================
static void onImuTimer(void* arg) { if (imuTaskHandle) xTaskNotifyGive(imuTaskHandle); }

static void imuTask(void* param) {
  RawSample s;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (calRequested) {
      calRequested=false; calSumX=calSumY=calSumZ=0;
      calSamplesRemaining=200; isCalibrated=false;
    }
    if (readMPU6050Burst(s)) {
      if (deviceConnected) {
        uint32_t h = imuHead, n = (h+1)&IMU_RING_MASK;
        uint32_t t = __atomic_load_n(&imuTail, __ATOMIC_ACQUIRE);
        if (n == t) { overflowCount++; pktOverflowLatch = true; }
        else { imuRing[h] = s; __atomic_store_n(&imuHead, n, __ATOMIC_RELEASE); }
      }
    } else { i2cErrorCount++; pktI2cErrLatch = true; }
  }
}

// Audio acquisition: 8 kHz ADC -> bandpass 20-200 Hz -> int16 PCM ring.
static void audioTask(void* param) {
  designBiquadHP(hpAudio, 20.0f,  AUDIO_RATE_HZ);
  designBiquadLP(lpAudio, 200.0f, AUDIO_RATE_HZ);

  uint32_t nextUs = micros();
  for (;;) {
    uint32_t now = micros();
    if ((int32_t)(now - nextUs) < 0) { vTaskDelay(1); continue; }
    nextUs += AUDIO_PERIOD_US;

    int raw = analogRead(AUDIO_ADC_PIN);            // 0..4095
    float x = (static_cast<float>(raw) - 2048.0f) / 2048.0f;
    x = hpAudio.process(x);
    x = lpAudio.process(x);

    int16_t pcm = static_cast<int16_t>(lroundf(x * 16000.0f)); // ±~0.5 full-scale
    if (pcm > 32767) pcm = 32767;
    if (pcm < -32768) pcm = -32768;

    if (deviceConnected && audioEnabled) {
      uint32_t h = audioHead, n = (h+1)&AUDIO_RING_MASK;
      uint32_t t = __atomic_load_n(&audioTail, __ATOMIC_ACQUIRE);
      if (n == t) { audioOverflowCount++; }
      else {
        audioRing[h].ts_us = micros();
        audioRing[h].pcm = pcm;
        __atomic_store_n(&audioHead, n, __ATOMIC_RELEASE);
      }
    }
  }
}

// ===================== BLE PACKETIZER =====================
static uint8_t computeMaxSamplesForMtu(uint16_t mtu) {
  if (mtu < (3 + HEADER_SIZE + SAMPLE_SIZE)) return 0;
  uint16_t usable = mtu - 3 - HEADER_SIZE;
  uint8_t n = static_cast<uint8_t>(usable / SAMPLE_SIZE);
  if (n > MAX_BATCH_SAMPLES) n = MAX_BATCH_SAMPLES;
  if (n < 1) n = 1;
  return n;
}

static void transmitImuBatch(uint8_t count, uint32_t t0_us) {
  if (count == 0 || !deviceConnected) return;
  size_t payloadBytes = static_cast<size_t>(count) * SAMPLE_SIZE;
  uint8_t flags = PACKET_VERSION;
  if (isRecording)       flags |= FLAG_RECORDING;
  if (isCalibrated)      flags |= FLAG_CALIBRATED;
  if (pktI2cErrLatch)    flags |= FLAG_I2C_ERROR;
  if (pktOverflowLatch)  flags |= FLAG_OVERFLOW;
  pktI2cErrLatch = false; pktOverflowLatch = false;

  PacketHeader* hdr = reinterpret_cast<PacketHeader*>(imuTxBuffer);
  hdr->magic = PACKET_MAGIC; hdr->versionFlags = flags;
  hdr->seq = packetSeq++; hdr->t0_us = t0_us; hdr->count = count;
  hdr->rangeConfig = static_cast<uint8_t>((ACCEL_FS_IDX&0x03)|((GYRO_FS_IDX&0x03)<<2));
  hdr->crc16 = computePacketCrc(imuTxBuffer, payloadBytes);

  pDataChar->setValue(imuTxBuffer, HEADER_SIZE + payloadBytes);
  pDataChar->notify();
}

// Encode `samples` int16 PCM values into IMA-ADPCM bytes (2 samples per byte,
// low nibble first). Uses persistent encoder state so packets can be decoded
// in order across notifications.
static AdpcmState adpcmState;

static void transmitAudioBatch(uint32_t t0_us, const int16_t* samples, uint8_t nSamples) {
  if (nSamples == 0 || !deviceConnected || pAudioChar == nullptr) return;
  uint8_t nBytes = (nSamples + 1) / 2;
  if (nBytes > AUDIO_MAX_BYTES) nBytes = AUDIO_MAX_BYTES;

  AudioPacketHeader* hdr = reinterpret_cast<AudioPacketHeader*>(audioTxBuffer);
  hdr->magic = AUDIO_MAGIC;
  hdr->versionFlags = PACKET_VERSION | (isRecording ? FLAG_RECORDING : 0);
  hdr->seq = audioSeq++;
  hdr->t0_us = t0_us;

  uint8_t* payload = audioTxBuffer + AUDIO_HEADER_SIZE;
  uint8_t bytesDone = 0;
  for (uint8_t i = 0; i < nSamples && bytesDone < nBytes; i += 2) {
    uint8_t lo = adpcmEncodeSample(adpcmState, samples[i]);
    uint8_t hi = 0;
    if (i + 1 < nSamples) hi = adpcmEncodeSample(adpcmState, samples[i + 1]);
    payload[bytesDone++] = static_cast<uint8_t>((hi << 4) | (lo & 0x0F));
  }
  pAudioChar->setValue(audioTxBuffer, AUDIO_HEADER_SIZE + bytesDone);
  pAudioChar->notify();
}

static void bleTask(void* param) {
  uint8_t imuBatch = 0; uint32_t imuT0 = 0, prevImuTs = 0;
  uint32_t lastMtuCheckMs = 0;
  // Audio batching: accumulate until we have AUDIO_MAX_BYTES*2 samples or
  // a time threshold elapses, then transmit one ADPCM packet.
  int16_t audioBatch[AUDIO_MAX_BYTES * 2];
  uint8_t audioBatchCount = 0;
  uint32_t audioT0 = 0;

  for (;;) {
    if (!deviceConnected) {
      imuBatch = 0; audioBatchCount = 0;
      if (advRestartDue && (millis() - disconnectMs) >= 150) {
        advRestartDue = false; pServer->startAdvertising();
        Serial.println("[BLE] Advertising restarted");
      }
      vTaskDelay(pdMS_TO_TICKS(20)); continue;
    }

    uint32_t nowMs = millis();
    if ((nowMs - lastMtuCheckMs) >= 250 || activeMtu <= 23) {
      lastMtuCheckMs = nowMs;
      uint16_t peerMtu = pServer->getPeerMTU(connId);
      if (peerMtu >= 23 && peerMtu != activeMtu) {
        activeMtu = peerMtu;
        Serial.printf("[BLE] MTU=%u\n", activeMtu);
      }
    }

    if (resetRequested) {
      resetRequested = false;
      __atomic_store_n(&imuTail, __atomic_load_n(&imuHead, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
      __atomic_store_n(&audioTail, __atomic_load_n(&audioHead, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
      imuBatch = 0; audioBatchCount = 0;
      packetSeq = 0; audioSeq = 0;
      overflowCount = 0; i2cErrorCount = 0; audioOverflowCount = 0;
      pktOverflowLatch = false; pktI2cErrLatch = false;
      // Reset ADPCM state at stream start so decoder and encoder stay in sync.
      adpcmState.predictor = 0; adpcmState.index = 0;
    }
    if (statusRequested) { statusRequested = false; sendStatusPacket(); }

    uint8_t targetImu = computeMaxSamplesForMtu(activeMtu);

    // ---- IMU drain ----
    uint32_t iHead = __atomic_load_n(&imuHead, __ATOMIC_ACQUIRE);
    uint32_t iTail = imuTail;
    while (iTail != iHead) {
      const RawSample& s = imuRing[iTail];
      if (imuBatch == 0) { imuT0 = s.ts_us; prevImuTs = s.ts_us; }
      else {
        uint32_t d = s.ts_us - prevImuTs;
        if (d > 65535UL) {
          transmitImuBatch(imuBatch, imuT0);
          imuBatch = 0; imuT0 = s.ts_us; prevImuTs = s.ts_us;
        }
      }
      uint16_t dt = (imuBatch == 0) ? 0 : static_cast<uint16_t>(s.ts_us - prevImuTs);
      prevImuTs = s.ts_us;
      PacketSample* dst = reinterpret_cast<PacketSample*>(
          imuTxBuffer + HEADER_SIZE + imuBatch * SAMPLE_SIZE);
      dst->dt_us = dt;
      dst->ax = s.ax; dst->ay = s.ay; dst->az = s.az;
      dst->gx = s.gx; dst->gy = s.gy; dst->gz = s.gz;
      imuBatch++;
      iTail = (iTail + 1) & IMU_RING_MASK;
      __atomic_store_n(&imuTail, iTail, __ATOMIC_RELEASE);
      if (imuBatch >= targetImu) { transmitImuBatch(imuBatch, imuT0); imuBatch = 0; taskYIELD(); }
    }

    // ---- Audio drain (collect PCM, emit when batch full or 16 ms elapsed) ----
    uint32_t aHead = __atomic_load_n(&audioHead, __ATOMIC_ACQUIRE);
    uint32_t aTail = audioTail;
    while (aTail != aHead) {
      const AudioPcmSample& a = audioRing[aTail];
      if (audioBatchCount == 0) audioT0 = a.ts_us;
      audioBatch[audioBatchCount++] = a.pcm;
      aTail = (aTail + 1) & AUDIO_RING_MASK;
      __atomic_store_n(&audioTail, aTail, __ATOMIC_RELEASE);
      if (audioBatchCount >= AUDIO_MAX_BYTES * 2) {
        transmitAudioBatch(audioT0, audioBatch, audioBatchCount);
        audioBatchCount = 0;
        taskYIELD();
      }
    }
    if (audioBatchCount > 0 && (micros() - audioT0) >= 16000) {
      transmitAudioBatch(audioT0, audioBatch, audioBatchCount);
      audioBatchCount = 0;
    }

    if (imuBatch > 0 && (flushRequested || (micros() - imuT0) >= MAX_BATCH_AGE_US)) {
      flushRequested = false; transmitImuBatch(imuBatch, imuT0); imuBatch = 0;
    } else if (flushRequested) flushRequested = false;

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ===================== BLE INIT =====================
static void initBLE() {
  BLEDevice::init(BLE_DEVICE_NAME);
  BLEDevice::setMTU(DESIRED_BLE_MTU);

  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_BT);
  snprintf(bleMacStr, sizeof(bleMacStr), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());
  BLEService* pService = pServer->createService(SERVICE_UUID);

  pDataChar = pService->createCharacteristic(DATA_CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pDataChar->addDescriptor(new BLE2902());

  pAudioChar = pService->createCharacteristic(AUDIO_CHAR_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pAudioChar->addDescriptor(new BLE2902());

  pStatusChar = pService->createCharacteristic(STATUS_CHAR_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pStatusChar->addDescriptor(new BLE2902());

  pCtrlChar = pService->createCharacteristic(CTRL_CHAR_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pCtrlChar->setCallbacks(new ControlCallbacks());

  pService->start();
  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  pAdv->setMaxPreferred(0x0C);
  BLEDevice::startAdvertising();
  Serial.printf("[BLE] '%s' MAC=%s MTU=%u audio=ADPCM@%luHz\n",
                BLE_DEVICE_NAME, bleMacStr, DESIRED_BLE_MTU, (unsigned long)AUDIO_RATE_HZ);
}

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println("\n=== XIAO ESP32S3 IMU+ADPCM Audio (v4) ===");
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  if (!initMPU6050()) {
    Serial.println("[SYSTEM] Halted: check MPU-6050 wiring");
    while (true) delay(500);
  }
  initBLE();

  xTaskCreatePinnedToCore(imuTask,   "imu_acq",   4096, nullptr, 5, &imuTaskHandle,   1);
  xTaskCreatePinnedToCore(audioTask, "audio_acq", 4096, nullptr, 4, &audioTaskHandle, 1);
  xTaskCreatePinnedToCore(bleTask,   "ble_tx",    4096, nullptr, 3, &bleTaskHandle,   0);

  const esp_timer_create_args_t timerArgs = {
    .callback = &onImuTimer, .arg = nullptr,
    .dispatch_method = ESP_TIMER_TASK, .name = "imu_500hz"
  };
  ESP_ERROR_CHECK(esp_timer_create(&timerArgs, &imuTimer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(imuTimer, IMU_PERIOD_US));
  Serial.println("[SYSTEM] Ready.");
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }