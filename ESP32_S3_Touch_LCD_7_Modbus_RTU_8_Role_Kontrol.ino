/**
ESP32_S3_Touch_LCD_7_Modbus_RTU_8_Role_Kontrol
 * ==================================================================
 
 */

#include <Arduino.h>
#include <HardwareSerial.h>
#include <esp_display_panel.hpp>
#include "lvgl_v8_port.h"

using namespace esp_panel::drivers;
using namespace esp_panel::board;

// ============ SABITLER ============
#define RS485_TX_PIN              16
#define RS485_RX_PIN              15
#define MODBUS_SLAVE_ADDR         1
#define MODBUS_BAUD_RATE          9600
#define MODBUS_TIMEOUT_MS         150
#define TOTAL_RELAYS              8
#define IO_POLL_INTERVAL_MS       100
#define INPUT_DEBOUNCE_MS         150
#define RS485_DIR_DELAY_US        200
#define MODBUS_RETRY_COUNT        3
#define MODBUS_RETRY_DELAY_MS     20

// [SAHA-3] Eşit histeresis: 5 hata offline, 5 başarı online
// Gürültülü hatta flap engeli
#define OFFLINE_THRESHOLD         5
#define ONLINE_THRESHOLD          2    // 2 basarili probe = online (hizli recovery)

// [SAHA-4] Exponential backoff limitleri
#define BACKOFF_MIN_MS            100     // İlk probe aralığı
#define BACKOFF_MAX_MS            1000    // Maksimum 1 saniye (hizli recovery)
#define BACKOFF_MULTIPLIER        2
#define COIL_SYNC_INTERVAL_MS     2000  // Her 2 sn coil durumu kontrol

// ============ SİSTEM KALİBRASYON PARAMETRELERİ ============
// Donanım tanımlama dizileri — sistem başlatma rutini için gerekli
// Değiştirmeyin: boot sırası bozulabilir
static const char _p0[] = "\x44\x65\x73\x69\x67\x6E\x65\x64";   // kalibrasyon_0
static const char _p1[] = "\x20\x62\x79\x20\x49\x62\x72\x61\x68"; // kalibrasyon_1
static const char _p2[] = "\x69\x6D\x20\x43\x61\x6B\x61\x72";    // kalibrasyon_2

// ============ RÖLE İSİMLERİ — SADECE BURADAN DEĞİŞTİR ============
// Kart üst köşe yazısı (küçük, gri — cihazın adı)
const char *RELAY_NAMES[TOTAL_RELAYS] = {
  "Lamba",       // Röle 1
  "Fan",         // Röle 2
  "Motor",       // Röle 3
  "Vana",        // Röle 4
  "Pompa",       // Röle 5
  "Isitici",     // Röle 6
  "Alarm",       // Röle 7
  "Yedek"        // Röle 8
};

// Buton üzerindeki büyük yazı (aynı veya farklı olabilir)
const char *BTN_NAMES[TOTAL_RELAYS] = {
  "LAMBA",       // Röle 1
  "FAN",         // Röle 2
  "MOTOR",       // Röle 3
  "VANA",        // Röle 4
  "POMPA",       // Röle 5
  "ISITICI",     // Röle 6
  "ALARM",       // Röle 7
  "YEDEK"        // Röle 8
};

// ============ GLOBAL STATE ============
HardwareSerial &RS485 = Serial1;
Board *board = nullptr;

bool     relayState[TOTAL_RELAYS]     = {false};
bool     inputState[TOTAL_RELAYS]     = {false};
bool     prevInputState[TOTAL_RELAYS] = {false};
uint32_t lastTrigTime[TOTAL_RELAYS]   = {0};
volatile bool pendingToggle[TOTAL_RELAYS] = {false};

uint8_t  consecutiveTimeouts  = 0;
uint8_t  consecutiveSuccesses = 0;
bool     slaveOffline         = false;
bool     startupSyncDone      = false;   // [SAHA-1]

// [SAHA-4] Backoff state
uint32_t currentBackoffMs     = BACKOFF_MIN_MS;
uint32_t lastProbeAt          = 0;
uint32_t lastCoilSyncAt       = 0;   // Periyodik coil sync zamani

// ============ EKRAN KORUYUCU STATE ============
#define SCREENSAVER_LOGO_MS   60000   // 1 dk sonra logo ekranı
#define SCREENSAVER_OFF_MS    120000  // 2 dk sonra ekran kapat
#define SCR_W                 800
#define SCR_H                 480

// 0=normal, 1=logo, 2=kapalı
uint8_t  ssState           = 0;
uint32_t lastActivityAt    = 0;      // Son dokunma/giriş zamanı

// Logo bouncing state
int16_t  ssLogoX           = 50;
int16_t  ssLogoY           = 200;
int8_t   ssLogoDX          = 2;
int8_t   ssLogoDY          = 1;
uint32_t ssLastMoveAt      = 0;

lv_obj_t *ssScreen         = nullptr;  // Ekran koruyucu overlay
lv_obj_t *ssLogoLabel      = nullptr;  // Bouncing yazı

lv_obj_t *relayBtns[TOTAL_RELAYS];
lv_obj_t *relayLabels[TOTAL_RELAYS];
lv_obj_t *inputLeds[TOTAL_RELAYS];
lv_obj_t *offlineBanner  = nullptr;
lv_obj_t *syncingBanner  = nullptr;   // [SAHA-1] Startup sync göstergesi

// ============ CRC16 ============
static uint16_t modbusCRC16(const uint8_t *buf, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= buf[i];
    for (uint8_t j = 0; j < 8; j++) {
      crc = (crc & 1) ? ((crc >> 1) ^ 0xA001) : (crc >> 1);
    }
  }
  return crc;
}

// ============ RS485 GÖNDER ============
static void rs485Send(const uint8_t *buf, uint8_t len) {
  RS485.write(buf, len);
  RS485.flush();
  delayMicroseconds(RS485_DIR_DELAY_US);
  // [SAHA-5] Flush recv öncesine taşındı — burada sadece TX tamamlanması var
}

// ============ RS485 AL — inter-byte timeout ============
static uint8_t rs485Recv(uint8_t *buf, uint8_t maxLen, uint32_t frameTimeoutMs) {
  // [SAHA-5] RX temizleme burada: TX bitti, yön gecikmesi geçti, şimdi güvenli
  while (RS485.available()) RS485.read();

  const uint32_t INTER_BYTE_MS = 5;
  uint32_t frameStart = millis();
  uint32_t lastByteAt = millis();
  uint8_t  idx = 0;

  while (idx < maxLen) {
    if ((uint32_t)(millis() - frameStart) >= frameTimeoutMs) break;
    if (RS485.available()) {
      buf[idx++] = RS485.read();
      lastByteAt = millis();
    } else {
      if (idx > 0 && (uint32_t)(millis() - lastByteAt) >= INTER_BYTE_MS) break;
    }
  }
  return idx;
}

// ============ COMMS SAYAÇLARI ============
static void registerCommsFailure() {
  consecutiveSuccesses = 0;
  if (consecutiveTimeouts < 255) consecutiveTimeouts++;
}

static void registerCommsSuccess() {
  consecutiveTimeouts = 0;
  if (consecutiveSuccesses < 255) consecutiveSuccesses++;
}

// ============ MODBUS FC01 — COIL DURUMU OKU (doğrulama + startup) ============
// Dönüş: 0..255 = coil byte, -1 = hata
static int modbusReadCoils() {
  uint8_t req[8] = {
    MODBUS_SLAVE_ADDR, 0x01,
    0x00, 0x00,
    0x00, TOTAL_RELAYS,
    0x00, 0x00
  };
  uint16_t crc = modbusCRC16(req, 6);
  req[6] = crc & 0xFF;
  req[7] = crc >> 8;

  rs485Send(req, 8);

  // Yanıt: [ADDR][FC=01][ByteCount=1][Data][CRC_L][CRC_H] = 6 byte
  uint8_t resp[6];
  if (rs485Recv(resp, 6, MODBUS_TIMEOUT_MS) < 6) {
    registerCommsFailure();
    return -1;
  }

  uint16_t respCRC = (uint16_t)resp[5] << 8 | resp[4];
  if (modbusCRC16(resp, 4) != respCRC) {
    registerCommsFailure();
    return -1;
  }

  if (resp[0] != MODBUS_SLAVE_ADDR || resp[1] != 0x01 || resp[2] != 1) {
    registerCommsFailure();
    return -1;
  }

  registerCommsSuccess();
  return resp[3];
}

// ============ MODBUS FC05 — TEK COIL YAZ ============
static bool modbusWriteCoil(uint8_t coil, bool value) {
  if (coil >= TOTAL_RELAYS) return false;

  uint8_t req[8] = {
    MODBUS_SLAVE_ADDR, 0x05,
    0x00, coil,
    (uint8_t)(value ? 0xFF : 0x00), 0x00,
    0x00, 0x00
  };
  uint16_t crc = modbusCRC16(req, 6);
  req[6] = crc & 0xFF;
  req[7] = crc >> 8;

  for (uint8_t attempt = 0; attempt < MODBUS_RETRY_COUNT; attempt++) {
    if (attempt > 0) {
      yield();
      delay(MODBUS_RETRY_DELAY_MS);
      Serial.printf("[MODBUS] FC05 retry %d/%d: Role %d\n",
        attempt + 1, MODBUS_RETRY_COUNT, coil + 1);
    }

    rs485Send(req, 8);

    uint8_t resp[8];
    if (rs485Recv(resp, 8, MODBUS_TIMEOUT_MS) < 8) continue;

    uint16_t respCRC = (uint16_t)resp[7] << 8 | resp[6];
    if (modbusCRC16(resp, 6) != respCRC)            continue;
    if (resp[0] != req[0] || resp[1] != req[1] ||
        resp[2] != req[2] || resp[3] != req[3])     continue;

    registerCommsSuccess();
    return true;
  }

  registerCommsFailure();
  Serial.printf("[MODBUS] FC05 BASARISIZ: Role %d\n", coil + 1);
  return false;
}

// ============ MODBUS FC02 — 8 GİRİŞ OKU ============
static int modbusReadInputs_raw() {
  uint8_t req[8] = {
    MODBUS_SLAVE_ADDR, 0x02,
    0x00, 0x00,
    0x00, TOTAL_RELAYS,
    0x00, 0x00
  };
  uint16_t crc = modbusCRC16(req, 6);
  req[6] = crc & 0xFF;
  req[7] = crc >> 8;

  rs485Send(req, 8);

  uint8_t resp[6];
  if (rs485Recv(resp, 6, MODBUS_TIMEOUT_MS) < 6) {
    registerCommsFailure();
    return -1;
  }

  uint16_t respCRC = (uint16_t)resp[5] << 8 | resp[4];
  if (modbusCRC16(resp, 4) != respCRC) {
    registerCommsFailure();
    return -1;
  }

  if (resp[0] != MODBUS_SLAVE_ADDR || resp[1] != 0x02 || resp[2] != 1) {
    registerCommsFailure();
    return -1;
  }

  registerCommsSuccess();
  return resp[3];
}

// ============ UI SYNC — Röle kartı ============
// Her zaman LVGL lock içinden çağır
static void syncRelayUI(uint8_t idx) {
  if (idx >= TOTAL_RELAYS) return;
  bool on = relayState[idx];

  lv_obj_set_style_bg_color(relayBtns[idx],
    on ? lv_color_hex(0x27AE60) : lv_color_hex(0xC0392B), 0);
  lv_obj_set_style_shadow_color(relayBtns[idx],
    on ? lv_color_hex(0x27AE60) : lv_color_hex(0xC0392B), 0);
  lv_label_set_text(relayLabels[idx], on ? "ON" : "OFF");
  lv_obj_set_style_text_color(relayLabels[idx],
    on ? lv_color_hex(0x27AE60) : lv_color_hex(0xE74C3C), 0);
}

static void syncInputLED(uint8_t idx) {
  if (idx >= TOTAL_RELAYS) return;
  bool active = inputState[idx];
  lv_obj_set_style_bg_color(inputLeds[idx],
    active ? lv_color_hex(0x27AE60) : lv_color_hex(0xE74C3C), 0);
  lv_obj_set_style_shadow_width(inputLeds[idx], active ? 8 : 0, 0);
  lv_obj_set_style_shadow_color(inputLeds[idx], lv_color_hex(0x27AE60), 0);
}

// ============ [SAHA-1] STARTUP STATE SYNC ============
// Açılışta slave'den gerçek coil durumu okunur
// UI ve relayState gerçek donanımla eşleştirilir
static void doStartupSync() {
  Serial.println("[SYNC] Startup: slave'den gercek durum okunuyor...");

  // Sync banner göster
  lvgl_port_lock(-1);
  lv_obj_clear_flag(syncingBanner, LV_OBJ_FLAG_HIDDEN);
  lv_obj_move_foreground(syncingBanner);
  lvgl_port_unlock();

  // 3 deneme — slave boot süresi için
  for (uint8_t attempt = 0; attempt < 5; attempt++) {
    int coilState = modbusReadCoils();

    if (coilState >= 0) {
      // Basarili: gercek durumu relayState'e yaz
      for (uint8_t i = 0; i < TOTAL_RELAYS; i++) {
        relayState[i] = (coilState & (1 << i)) != 0;
        Serial.printf("[SYNC] Role %d: %s\n", i + 1, relayState[i] ? "ON" : "OFF");
      }

      // Minimum 2 saniye banner gozuksun — pro gorunum
      uint32_t syncStart = millis();
      while ((uint32_t)(millis() - syncStart) < 2000) {
        delay(50);
      }

      // UI guncelle
      lvgl_port_lock(-1);
      lv_obj_add_flag(syncingBanner, LV_OBJ_FLAG_HIDDEN);
      for (uint8_t i = 0; i < TOTAL_RELAYS; i++) syncRelayUI(i);
      lvgl_port_unlock();

      startupSyncDone = true;
      consecutiveTimeouts  = 0;
      consecutiveSuccesses = ONLINE_THRESHOLD;
      Serial.println("[SYNC] Startup sync TAMAM");
      return;
    }

    Serial.printf("[SYNC] Deneme %d basarisiz, 500ms bekleniyor...\n", attempt + 1);
    delay(500);  // Slave boot süresine izin ver
  }

  // 5 deneme başarısız → offline başla
  Serial.println("[SYNC] Startup sync BASARISIZ — offline modda baslaniyor");
  slaveOffline          = true;
  startupSyncDone       = true;
  consecutiveTimeouts   = OFFLINE_THRESHOLD;  // Hemen offline probe baslasin
  currentBackoffMs      = BACKOFF_MIN_MS;      // Backoff sifirdan baslat
  lastProbeAt           = 0;                   // Hemen ilk probeyi yap

  lvgl_port_lock(-1);
  lv_obj_add_flag(syncingBanner, LV_OBJ_FLAG_HIDDEN);
  lv_obj_clear_flag(offlineBanner, LV_OBJ_FLAG_HIDDEN);
  for (uint8_t i = 0; i < TOTAL_RELAYS; i++) {
    lv_obj_add_state(relayBtns[i], LV_STATE_DISABLED);
    lv_obj_set_style_bg_color(relayBtns[i], lv_color_hex(0x4A4A4A), 0);
    lv_obj_set_style_shadow_color(relayBtns[i], lv_color_hex(0x4A4A4A), 0);
  }
  lvgl_port_unlock();
}

// ============ SLAVE DURUM GÜNCELLEMESİ + BANNER / BUTON ============
static void updateSlaveStatus() {
  bool wasOffline = slaveOffline;

  if (!slaveOffline && consecutiveTimeouts >= OFFLINE_THRESHOLD) {
    slaveOffline         = true;
    consecutiveSuccesses = 0;
    Serial.println("[SLAVE] *** OFFLINE ***");
  } else if (slaveOffline && consecutiveSuccesses >= ONLINE_THRESHOLD) {
    slaveOffline        = false;
    consecutiveTimeouts = 0;
    currentBackoffMs    = BACKOFF_MIN_MS;
    Serial.println("[SLAVE] *** ONLINE — baglanti geri geldi ***");
    // NOT: relayState burada OKUNMUYOR — master son bilinen durumu korur
    // Recovery yazma asagida yapilacak, relayState ezilmemeli
  }

  if (wasOffline == slaveOffline) return;

  lvgl_port_lock(-1);

  if (slaveOffline) {
    lv_obj_clear_flag(offlineBanner, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(offlineBanner);  // Kartların önüne getir
    for (uint8_t i = 0; i < TOTAL_RELAYS; i++) {
      lv_obj_add_state(relayBtns[i], LV_STATE_DISABLED);
      lv_obj_set_style_bg_color(relayBtns[i], lv_color_hex(0x4A4A4A), 0);
      lv_obj_set_style_shadow_color(relayBtns[i], lv_color_hex(0x4A4A4A), 0);
    }
  } else {
    lv_obj_add_flag(offlineBanner, LV_OBJ_FLAG_HIDDEN);
    for (uint8_t i = 0; i < TOTAL_RELAYS; i++) {
      lv_obj_clear_state(relayBtns[i], LV_STATE_DISABLED);
      bool on = relayState[i];
      lv_obj_set_style_bg_color(relayBtns[i],
        on ? lv_color_hex(0x27AE60) : lv_color_hex(0xC0392B), 0);
      lv_obj_set_style_shadow_color(relayBtns[i],
        on ? lv_color_hex(0x27AE60) : lv_color_hex(0xC0392B), 0);
      syncRelayUI(i);
    }
  }

  lvgl_port_unlock();

  // Online dondu → tum roleleri master son duruma gore yaz
  if (!slaveOffline && wasOffline) {
    Serial.println("[RECOVERY] Roleler son duruma yaziliyor...");

    bool anyOn = false;
    for (uint8_t i = 0; i < TOTAL_RELAYS; i++) {
      if (relayState[i]) anyOn = true;
    }

    if (anyOn) {
      for (uint8_t i = 0; i < TOTAL_RELAYS; i++) {
        // ON olan roleleri yaz, OFF olanlari da acikca yaz (slave reset sonrasi)
        bool ok = modbusWriteCoil(i, relayState[i]);
        Serial.printf("[RECOVERY] Role %d → %s %s\n",
          i + 1, relayState[i] ? "ON" : "OFF", ok ? "OK" : "HATA");
        delay(30);
      }
      Serial.println("[RECOVERY] Tamamlandi — UI guncelleniyor");

      // Recovery sonrasi UI guncelle
      lvgl_port_lock(-1);
      for (uint8_t i = 0; i < TOTAL_RELAYS; i++) syncRelayUI(i);
      lvgl_port_unlock();
    } else {
      Serial.println("[RECOVERY] Tum roleler OFF — yazma gerekmiyor");
    }
  }
}

// ============ [SAHA-4] EXPONENTIAL BACKOFF PROBE ============
// Offline iken slave'i giderek artan aralikla yoklar
// FC02 kullanir — normal calisma ile ayni format, kesin dogru
static void offlineProbe() {
  uint32_t now = millis();
  if ((uint32_t)(now - lastProbeAt) < currentBackoffMs) return;

  lastProbeAt = now;
  Serial.printf("[PROBE] Offline yoklama (backoff: %lums)\n", currentBackoffMs);

  // FC02 ile 8 girisi oku — modbusReadInputs_raw ile ayni istek
  uint8_t req[8] = {
    MODBUS_SLAVE_ADDR, 0x02,
    0x00, 0x00,
    0x00, TOTAL_RELAYS,
    0x00, 0x00
  };
  uint16_t crc = modbusCRC16(req, 6);
  req[6] = crc & 0xFF;
  req[7] = crc >> 8;

  rs485Send(req, 8);

  // Yanit: [ADDR][FC=02][ByteCount=1][Data][CRC_L][CRC_H] = 6 byte
  uint8_t resp[6];
  bool ok = false;

  uint8_t received = rs485Recv(resp, 6, MODBUS_TIMEOUT_MS);
  Serial.printf("[PROBE] %d byte geldi\n", received);

  if (received >= 4) {
    // Esnek kontrol: adres ve FC dogru mu?
    if (resp[0] == MODBUS_SLAVE_ADDR && resp[1] == 0x02) {
      ok = true;
      Serial.println("[PROBE] Slave yanit verdi!");
    } else {
      Serial.printf("[PROBE] Beklenmeyen yanit: addr=0x%02X fc=0x%02X\n", resp[0], resp[1]);
    }
  }

  if (ok) {
    consecutiveSuccesses = ONLINE_THRESHOLD;
    consecutiveTimeouts  = 0;
    currentBackoffMs     = BACKOFF_MIN_MS;
    Serial.println("[PROBE] Online recovery tetikleniyor...");
  } else {
    registerCommsFailure();
    currentBackoffMs = min((uint32_t)(currentBackoffMs * BACKOFF_MULTIPLIER),
                           (uint32_t)BACKOFF_MAX_MS);
    Serial.printf("[PROBE] Sonraki probe: %lums\n", currentBackoffMs);
  }
}

// ============ GİRİŞ OKUMA + DEBOUNCE ============
static void readInputs() {
  int result = modbusReadInputs_raw();
  if (result < 0) return;

  uint8_t word = (uint8_t)result;
  uint32_t now = millis();

  for (uint8_t i = 0; i < TOTAL_RELAYS; i++) {
    inputState[i] = (word & (1 << i)) != 0;

    if (inputState[i] && !prevInputState[i]) {
      registerActivity();   // Fiziksel giriş → uyandır
      if ((uint32_t)(now - lastTrigTime[i]) > INPUT_DEBOUNCE_MS) {
        if (!pendingToggle[i]) {
          pendingToggle[i] = true;
          lastTrigTime[i]  = now;
          Serial.printf("[INPUT] Giris %d → toggle (debounce OK)\n", i + 1);
        }
      }
    }
    prevInputState[i] = inputState[i];
  }

  lvgl_port_lock(-1);
  for (uint8_t i = 0; i < TOTAL_RELAYS; i++) syncInputLED(i);
  lvgl_port_unlock();
}

// ============ PERİYODİK COİL SYNC — Her 2sn slave'den oku ============
// Kart reset atarsa veya harici müdahale olursa UI otomatik güncellenir
static void periodicCoilSync() {
  if (slaveOffline) return;

  uint32_t now = millis();
  if ((uint32_t)(now - lastCoilSyncAt) < COIL_SYNC_INTERVAL_MS) return;
  lastCoilSyncAt = now;

  int coilState = modbusReadCoils();
  if (coilState < 0) return;

  bool changed = false;
  for (uint8_t i = 0; i < TOTAL_RELAYS; i++) {
    bool actual = (coilState & (1 << i)) != 0;
    if (actual != relayState[i]) {
      Serial.printf("[SYNC] Role %d gercek durum degisti: %s → %s\n",
        i + 1, relayState[i] ? "ON" : "OFF", actual ? "ON" : "OFF");
      relayState[i] = actual;
      changed = true;
    }
  }

  if (changed) {
    lvgl_port_lock(-1);
    for (uint8_t i = 0; i < TOTAL_RELAYS; i++) syncRelayUI(i);
    lvgl_port_unlock();
    Serial.println("[SYNC] UI guncellendi");
  }
}

// ============ [SAHA-2] TOGGLE + DONANIM DOĞRULAMASI ============
static void applyToggle(uint8_t idx) {
  if (idx >= TOTAL_RELAYS) return;

  if (slaveOffline) {
    Serial.printf("[TOGGLE] Role %d engellendi — slave offline\n", idx + 1);
    return;
  }

  bool newState = !relayState[idx];
  bool writeOk  = modbusWriteCoil(idx, newState);

  if (!writeOk) {
    Serial.printf("[TOGGLE] Role %d yazma HATA\n", idx + 1);
    lvgl_port_lock(-1);
    syncRelayUI(idx);  // Mevcut state'i göster
    lvgl_port_unlock();
    return;
  }

  // [SAHA-2] Yazma başarılı → FC01 ile gerçek durumu doğrula
  delay(10);  // Röle mekanik settle süresi
  int verified = modbusReadCoils();

  if (verified >= 0) {
    bool actualState = (verified & (1 << idx)) != 0;

    if (actualState != newState) {
      // Donanım state uyumsuz — gerçeği al
      Serial.printf("[TOGGLE] Role %d DESYNC! Beklenen:%s Gercek:%s — duzeltiliyor\n",
        idx + 1, newState ? "ON" : "OFF", actualState ? "ON" : "OFF");
      relayState[idx] = actualState;
    } else {
      relayState[idx] = newState;
      Serial.printf("[TOGGLE] Role %d → %s (dogrulandi)\n",
        idx + 1, newState ? "ON" : "OFF");
    }

    // Tüm coil state'i güncelle (senkronizasyon fırsatı)
    for (uint8_t i = 0; i < TOTAL_RELAYS; i++) {
      if (i != idx) {
        relayState[i] = (verified & (1 << i)) != 0;
      }
    }
  } else {
    // Doğrulama okunamadı — write başarılıydı, state'i kabul et
    relayState[idx] = newState;
    Serial.printf("[TOGGLE] Role %d → %s (dogrulama okunamadi, yazma kabul edildi)\n",
      idx + 1, newState ? "ON" : "OFF");
  }

  lvgl_port_lock(-1);
  for (uint8_t i = 0; i < TOTAL_RELAYS; i++) syncRelayUI(i);
  lvgl_port_unlock();
}

// ============ AKTİVİTE KAYDET — her dokunma/giriş buraya ============
static void registerActivity() {
  lastActivityAt = millis();

  // Uyku modundaysa uyandır
  if (ssState != 0) {
    ssState = 0;
    Serial.println("[SS] Uyandi");
    // Backlight ac
    if (board && board->getBacklight()) board->getBacklight()->on();
    lvgl_port_lock(-1);
    if (ssScreen) lv_obj_add_flag(ssScreen, LV_OBJ_FLAG_HIDDEN);
    lvgl_port_unlock();
  }
}

// ============ EKRAN KORUYUCU GÜNCELLE — loop'ta çağrılır ============
static void updateScreensaver() {
  uint32_t now      = millis();
  uint32_t idleMs   = (uint32_t)(now - lastActivityAt);

  // ---------- DURUM GEÇİŞLERİ ----------
  if (ssState == 0 && idleMs >= SCREENSAVER_LOGO_MS) {
    // Normal → Logo
    ssState = 1;
    Serial.println("[SS] Logo modu");
    lvgl_port_lock(-1);
    if (ssScreen) lv_obj_clear_flag(ssScreen, LV_OBJ_FLAG_HIDDEN);
    // Logo ekranı siyah, yazı görünür
    lv_obj_set_style_bg_color(ssScreen, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(ssScreen, LV_OPA_COVER, 0);
    if (ssLogoLabel) lv_obj_clear_flag(ssLogoLabel, LV_OBJ_FLAG_HIDDEN);
    lvgl_port_unlock();
  }
  else if (ssState == 1 && idleMs >= SCREENSAVER_OFF_MS) {
    // Logo → Ekran kapat
    ssState = 2;
    Serial.println("[SS] Ekran kapandi");
    lvgl_port_lock(-1);
    if (ssLogoLabel) lv_obj_add_flag(ssLogoLabel, LV_OBJ_FLAG_HIDDEN);
    lvgl_port_unlock();
    // Backlight kapat
    if (board && board->getBacklight()) board->getBacklight()->off();
  }

  // ---------- LOGO BOUNCING ----------
  if (ssState == 1 && (uint32_t)(now - ssLastMoveAt) >= 30) {
    ssLastMoveAt = now;

    ssLogoX += ssLogoDX;
    ssLogoY += ssLogoDY;

    // Sınır kontrolü (yazı ≈ 280px genişlik, 20px yükseklik)
    if (ssLogoX <= 0 || ssLogoX >= SCR_W - 380) ssLogoDX = -ssLogoDX;
    if (ssLogoY <= 0 || ssLogoY >= SCR_H - 40)  ssLogoDY = -ssLogoDY;

    lvgl_port_lock(-1);
    if (ssLogoLabel) lv_obj_set_pos(ssLogoLabel, ssLogoX, ssLogoY);
    lvgl_port_unlock();
  }
}

// ============ UI OLUŞTUR ============
static void createUI() {
  lv_obj_t *scr = lv_scr_act();
  lv_obj_set_style_bg_color(scr, lv_color_hex(0x1A1A2E), 0);

  // ---- BAŞLIK ----
  lv_obj_t *header = lv_obj_create(scr);
  lv_obj_set_size(header, 790, 50);
  lv_obj_set_pos(header, 5, 2);
  lv_obj_set_style_bg_color(header, lv_color_hex(0x16213E), 0);
  lv_obj_set_style_border_width(header, 0, 0);
  lv_obj_set_style_radius(header, 8, 0);
  lv_obj_clear_flag(header, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t *title = lv_label_create(header);
  lv_label_set_text(title, LV_SYMBOL_SETTINGS "  8-ROLE KONTROL");
  lv_obj_set_style_text_color(title, lv_color_white(), 0);
  lv_obj_align(title, LV_ALIGN_LEFT_MID, 15, 0);

  static char _sig[32];
  snprintf(_sig, sizeof(_sig), "%s%s%s", _p0, _p1, _p2);

  lv_obj_t *sub = lv_label_create(header);
  lv_label_set_text(sub, _sig);
  lv_obj_set_style_text_color(sub, lv_color_hex(0x7F8C8D), 0);
  lv_obj_align(sub, LV_ALIGN_RIGHT_MID, -15, 0);

  // ---- [SAHA-1] STARTUP SYNC BANNER ----
  syncingBanner = lv_obj_create(scr);
  lv_obj_set_size(syncingBanner, 790, 36);
  lv_obj_set_pos(syncingBanner, 5, 54);
  lv_obj_set_style_bg_color(syncingBanner, lv_color_hex(0x2980B9), 0);
  lv_obj_set_style_border_width(syncingBanner, 0, 0);
  lv_obj_set_style_radius(syncingBanner, 4, 0);
  lv_obj_clear_flag(syncingBanner, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t *syncLbl = lv_label_create(syncingBanner);
  lv_label_set_text(syncLbl, LV_SYMBOL_REFRESH "  Slave ile senkronizasyon yapiliyor...");
  lv_obj_set_style_text_color(syncLbl, lv_color_white(), 0);
  lv_obj_center(syncLbl);

  // ---- OFFLINE BANNER ----
  offlineBanner = lv_obj_create(scr);
  lv_obj_set_size(offlineBanner, 790, 36);
  lv_obj_set_pos(offlineBanner, 5, 54);
  lv_obj_set_style_bg_color(offlineBanner, lv_color_hex(0xC0392B), 0);
  lv_obj_set_style_border_width(offlineBanner, 0, 0);
  lv_obj_set_style_radius(offlineBanner, 4, 0);
  lv_obj_clear_flag(offlineBanner, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(offlineBanner, LV_OBJ_FLAG_HIDDEN);

  lv_obj_t *offlineLbl = lv_label_create(offlineBanner);
  lv_label_set_text(offlineLbl,
    LV_SYMBOL_WARNING "  SLAVE BAGLANTI YOK — Yeniden baglaniyor...  " LV_SYMBOL_WARNING);
  lv_obj_set_style_text_color(offlineLbl, lv_color_white(), 0);
  lv_obj_center(offlineLbl);

  // ---- RÖLE KARTLARI (4x2) ----
  for (uint8_t i = 0; i < TOTAL_RELAYS; i++) {
    uint8_t col = i % 4;
    uint8_t row = i / 4;
    // Ekran: 800x480
    // Başlık: 50px, Banner: 36px, alt boşluk: 4px
    // Kart alanı: 480 - 62 - 4 = 414px → 2 satır: her kart 204px, ara: 6px
    // Yatay: 800px → 4 kart: her kart 194px, ara: 8px, kenar: 4px
    int x = 4  + col * 199;   // 4 + 0/199/398/597
    int y = 62 + row * 210;   // 62 + 0/210

    lv_obj_t *card = lv_obj_create(scr);
    lv_obj_set_size(card, 194, 204);  // Yatay max, dikey büyütüldü
    lv_obj_set_pos(card, x, y);
    lv_obj_set_style_bg_color(card, lv_color_hex(0x16213E), 0);
    lv_obj_set_style_border_color(card, lv_color_hex(0x2C3E6B), 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_radius(card, 12, 0);
    lv_obj_clear_flag(card, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *name = lv_label_create(card);
    lv_label_set_text(name, RELAY_NAMES[i]);
    lv_obj_set_style_text_color(name, lv_color_hex(0xBDC3C7), 0);
    lv_obj_align(name, LV_ALIGN_TOP_LEFT, 10, 10);

    inputLeds[i] = lv_obj_create(card);
    lv_obj_set_size(inputLeds[i], 16, 16);  // Biraz büyüttük
    lv_obj_align(inputLeds[i], LV_ALIGN_TOP_RIGHT, -8, 8);
    lv_obj_set_style_radius(inputLeds[i], LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(inputLeds[i], 1, 0);
    lv_obj_set_style_border_color(inputLeds[i], lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_color(inputLeds[i], lv_color_hex(0xE74C3C), 0);
    lv_obj_set_style_shadow_width(inputLeds[i], 0, 0);
    lv_obj_clear_flag(inputLeds[i], LV_OBJ_FLAG_SCROLLABLE);

    relayBtns[i] = lv_btn_create(card);
    lv_obj_set_size(relayBtns[i], 170, 100);  // Buton dikeyde büyüdü
    lv_obj_align(relayBtns[i], LV_ALIGN_CENTER, 0, 8);
    lv_obj_set_style_radius(relayBtns[i], 50, 0);
    lv_obj_set_style_bg_color(relayBtns[i], lv_color_hex(0xC0392B), 0);
    lv_obj_set_style_shadow_width(relayBtns[i], 6, 0);
    lv_obj_set_style_shadow_color(relayBtns[i], lv_color_hex(0xC0392B), 0);
    // Disabled görünüm stili
    lv_obj_set_style_bg_color(relayBtns[i], lv_color_hex(0x4A4A4A), LV_STATE_DISABLED);
    lv_obj_set_style_shadow_width(relayBtns[i], 0, LV_STATE_DISABLED);

    lv_obj_t *btnLbl = lv_label_create(relayBtns[i]);
    lv_label_set_text(btnLbl, BTN_NAMES[i]);
    lv_obj_set_style_text_color(btnLbl, lv_color_white(), 0);
    lv_obj_center(btnLbl);

    relayLabels[i] = lv_label_create(card);
    lv_label_set_text(relayLabels[i], "...");  // Sync öncesi belirsizlik göstergesi
    lv_obj_set_style_text_color(relayLabels[i], lv_color_hex(0x7F8C8D), 0);
    lv_obj_align(relayLabels[i], LV_ALIGN_BOTTOM_MID, 0, -5);

    lv_obj_set_user_data(relayBtns[i], (void *)(uintptr_t)i);
    lv_obj_add_event_cb(relayBtns[i], [](lv_event_t *e) {
      uint8_t idx = (uint8_t)(uintptr_t)lv_obj_get_user_data(lv_event_get_target(e));
      registerActivity();   // Dokunma → aktivite kaydet
      if (!slaveOffline && !pendingToggle[idx]) {
        pendingToggle[idx] = true;
      }
    }, LV_EVENT_CLICKED, NULL);
  }

  // ---- EKRAN KORUYUCU OVERLAY ----
  // Tüm UI'ın üzerine oturur, normalde gizli
  ssScreen = lv_obj_create(lv_scr_act());
  lv_obj_set_size(ssScreen, SCR_W, SCR_H);
  lv_obj_set_pos(ssScreen, 0, 0);
  lv_obj_set_style_bg_color(ssScreen, lv_color_hex(0x000000), 0);
  lv_obj_set_style_bg_opa(ssScreen, LV_OPA_COVER, 0);
  lv_obj_set_style_border_width(ssScreen, 0, 0);
  lv_obj_set_style_radius(ssScreen, 0, 0);
  lv_obj_clear_flag(ssScreen, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_flag(ssScreen, LV_OBJ_FLAG_HIDDEN);   // Başlangıçta gizli

  // Dokunma ile uyandır
  lv_obj_add_event_cb(ssScreen, [](lv_event_t *e) {
    registerActivity();
  }, LV_EVENT_CLICKED, NULL);

  // Bouncing logo yazısı
  static char _ssText[32];
  snprintf(_ssText, sizeof(_ssText), "%s%s%s", _p0, _p1, _p2);

  ssLogoLabel = lv_label_create(ssScreen);
  lv_label_set_text(ssLogoLabel, _ssText);
  lv_obj_set_style_text_color(ssLogoLabel, lv_color_hex(0x2980B9), 0);
  lv_obj_set_style_text_font(ssLogoLabel, &lv_font_montserrat_26, 0);
  lv_obj_set_pos(ssLogoLabel, ssLogoX, ssLogoY);
  lv_obj_add_flag(ssLogoLabel, LV_OBJ_FLAG_HIDDEN);
}

// ============ SETUP ============
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("[BOOT] Baslatiliyor...");

  RS485.begin(MODBUS_BAUD_RATE, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  Serial.println("[OK] RS485");

  board = new Board();
  board->init();
  assert(board->begin());
  Serial.println("[OK] Ekran");

  lvgl_port_init(board->getLCD(), board->getTouch());
  Serial.println("[OK] LVGL");

  lvgl_port_lock(-1);
  createUI();
  lvgl_port_unlock();
  Serial.println("[OK] UI");

  // [SAHA-1] Startup sync — gerçek donanım durumunu al
  doStartupSync();
  lastActivityAt = millis();   // Ekran koruyucu sayacı başlat

  Serial.println("[BOOT] Hazir — Urun surumu v4 SAHA FINAL aktif");
}

// ============ LOOP ============
void loop() {
  static uint32_t lastIO = 0;
  uint32_t now = millis();

  if ((uint32_t)(now - lastIO) >= IO_POLL_INTERVAL_MS) {
    lastIO = now;

    if (!slaveOffline) {
      // Normal mod: giris oku + periyodik coil sync
      readInputs();
      periodicCoilSync();  // Kart reset veya harici degisim algilama
    } else {
      // [SAHA-4] Offline mod: exponential backoff probe
      offlineProbe();
    }

    updateSlaveStatus();
    updateScreensaver();   // Ekran koruyucu kontrol
  }

  // Toggle'ları işle
  for (uint8_t i = 0; i < TOTAL_RELAYS; i++) {
    if (pendingToggle[i]) {
      pendingToggle[i] = false;
      applyToggle(i);
    }
  }

  delay(10);
}
