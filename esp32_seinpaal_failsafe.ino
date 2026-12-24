/*
 * ============================================================================
 * Stoomgroep Zuid Breda — Blinde Bocht Seinbeveiliging (Fail-Safe ESP32)
 * ============================================================================
 * Inclusief 2-laags veilig Zelfherstel (geen onnodig geloop voor de baanmeester):
 *   - Laag 1 (Wi-Fi Dip Auto-Heal): Elke Slave houdt een lokale passageCount bij.
 *     Komt Wi-Fi terug met dezelfde bootToken én ongewijzigde passageCount
 *     (100% bewijs dat er 0 treinen gemist zijn), dan herstelt het systeem
 *     direct met behoud van alle bezette blokken!
 *   - Laag 2 (Veegtrein / Geel Knipper): Na een logische fout (spookmelding,
 *     rangeren, reboot) gaan de seinen op ROOD KNIPPER. Zijn alle 4 ESP32's
 *     online én alle 4 sensoren vrij gedurende RECOVERY_WAIT_MS, dan schakelen
 *     de seinen naar GEEL KNIPPER ("Rijden op zicht, max 4 km/u").
 *     De 1e trein (Veegtrein) zet Sein 1 direct op VAST ROOD achter zich en moet
 *     foutloos S1 -> S2 -> S3 -> S4 afleggen. Pas bij staart-vrij op S4
 *     schakelt alles automatisch terug naar NORMAAL BEDRIJF (GROEN)!
 *   - Laag 3: Handmatige Baanmeester Vrijgave blijft altijd beschikbaar op GPIO 13.
 *
 * Gebruik (1 codebase voor alle 4 units):
 *   NODE_ID 0 = Seinpaal 1 (Master / Coördinator + Sensor S1 + Reset-knop)
 *   NODE_ID 1 = Seinpaal 2 (Slave + Sensor S2 + Autonome Watchdog)
 *   NODE_ID 2 = Seinpaal 3 (Slave + Sensor S3 + Autonome Watchdog)
 *   NODE_ID 3 = Sensor 4   (Slave alleen uitrij-eindsensor voorbij Blok 3)
 *
 * Compatibel met Arduino-ESP32 Core 2.x en 3.x (ESP-IDF 4.x & 5.x).
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

// ===================== 1. CONFIGURATIE PER UNIT =============================
#define NODE_ID 0  // <-- Wijzig naar 0 (S1 Master), 1 (S2), 2 (S3) of 3 (S4)!

// GPIO Pinout (aanpassen naar eigen printplaat / MOSFET-driver voor 5V/12V LEDs)
constexpr uint8_t PIN_SENSOR_IN     = 32;   // Lichtsluis / IR-ontvanger (GPIO32 heeft interne INPUT_PULLUP!)
constexpr bool    SENSOR_ACTIVE_LOW = true; // true = LOW wanneer lichtstraal onderbroken is
constexpr uint8_t PIN_LED_RED       = 25;   // Seinlamp ROOD
constexpr uint8_t PIN_LED_YELLOW    = 26;   // Seinlamp GEEL
constexpr uint8_t PIN_LED_GREEN     = 27;   // Seinlamp GROEN
constexpr uint8_t PIN_RESET_BTN     = 13;   // Alleen op Master (NODE_ID 0): Baanmeester vrijgave naar GND

// ===================== 2. FAIL-SAFE & ZELFHERSTEL PARAMETERS ================
constexpr uint32_t GLITCH_FILTER_MS      = 100;   // Minimale blokkeertijd tegen insecten/flitsen
constexpr uint32_t TAIL_CLEAR_MS         = 2000;  // Vrije tijd na laatste wagon (overbrugt wagon-openingen)
constexpr uint32_t MIN_TRANSIT_MS        = 4000;  // Minimale rijtijd door 1 blok (tegen spook-vrijgave)
constexpr uint32_t HEARTBEAT_INTERVAL_MS = 500;   // ESP-NOW heartbeat elke 0,5 seconde
constexpr uint32_t HEARTBEAT_TIMEOUT_MS  = 2500;  // Watchdog: geen contact >2,5s -> autonoom ROOD!
constexpr uint32_t STUCK_SENSOR_WARN_MS  = 18000; // Seriële waarschuwing bij langdurig bezette sensor
constexpr bool     EARLY_CURVE_YELLOW    = false; // true = Sein 1 ook GEEL als Blok 3 (water/kolen) bezet is
constexpr bool     STRICT_LOCKOUT        = true;  // true = Onverwachte sensor-trigger zet hele traject in storing
constexpr bool     FAULT_AS_YELLOW_FLASH = true;   // true = Storing toont GEEL KNIPPER (na Sein 1 Rood-pauze); false = ROOD KNIPPER
constexpr uint32_t FAULT_RED_HOLD_MS     = 60000;  // Sein 1 blijft bij storing eerst 60s (1 minuut) op VAST ROOD om de bocht leeg te laten lopen!
constexpr bool     AUTO_SWEEP_RECOVERY   = true;   // true = Automatisch zelfherstel via Veegtrein (Geel Knipper)
constexpr bool     SWEEP_BLOCK_BY_BLOCK  = true;  // true = Blok-voor-blok vrijgeven (S1 vrij na S2, S2 na S3); false = pas vrij na S4
constexpr uint32_t RECOVERY_WAIT_MS      = 3000;  // Korte stabilisatietijd nadat 4/4 hardware online & sensoren vrij zijn
constexpr uint32_t SWEEP_TIMEOUT_MS      = 45000; // Max tijd per blok tijdens Veegtrein (voorkomt vastgelopen S1=Rood!)
constexpr bool     STALE_BLOCK_TO_SIGHT  = true;   // true = Langdurig vast blok -> Geel Knipper (NOOIT direct Groen!)
constexpr uint32_t STALE_BLOCK_MS        = 120000; // B1/B2 (blinde bocht): op echte baan bijv. 2 minuten
constexpr uint32_t STALE_BLOCK3_MS       = 480000; // B3 (Water/Kolen): op echte baan bijv. 8 minuten (voorkomt eeuwig slot bij ontsporing!)
constexpr bool     AUTO_WIFI_HEAL        = true;  // true = Direct zelfherstel na korte Wi-Fi dip met 0 gemiste passages

uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ===================== 3. ESP-NOW PROTOCOL ==================================
enum Aspect  : uint8_t {
  ASP_RED = 0, ASP_YELLOW = 1, ASP_GREEN = 2,
  ASP_RED_FLASH = 3, ASP_YELLOW_FLASH = 4
};
enum MsgType : uint8_t {
  MSG_HEARTBEAT = 1, MSG_SENSOR_HEAD = 2, MSG_SENSOR_TAIL = 3, MSG_MASTER_STATE = 4
};
enum SysMode : uint8_t {
  MODE_BOOT_INIT = 0, MODE_NORMAL = 1, MODE_FAULT_COMM = 2,
  MODE_FAULT_LOCKOUT = 3, MODE_RECOVERY_READY = 4, MODE_RECOVERY_SWEEP = 5
};

struct __attribute__((packed)) EspPacket {
  uint8_t  magic;         // 0x5A ter validatie
  uint8_t  version;       // Protocolversie (2)
  uint8_t  type;          // MsgType
  uint8_t  nodeId;        // 0..3
  uint32_t bootToken;     // Willekeurige 32-bit ID per opstart (reboot-detectie!)
  uint32_t passageCount;  // Monotone teller per node (bewijst 0 gemiste passages bij Wi-Fi dip!)
  uint8_t  flags;         // bit0 = rawBlocked, bit1 = passageActive
  uint8_t  aspects[3];    // Gecommandeerde seinbeelden S1, S2, S3 (vanaf Master)
  uint8_t  sysMode;       // SysMode (vanaf Master)
  uint8_t  checksum;      // XOR checksum tegen corrupte pakketten
};

uint8_t calcChecksum(const EspPacket& p) {
  const uint8_t* raw = reinterpret_cast<const uint8_t*>(&p);
  uint8_t cs = 0;
  for (size_t i = 0; i < sizeof(EspPacket) - 1; i++) cs ^= raw[i];
  return cs;
}

// ===================== 4. LOKALE SENSOR STATE ===============================
uint32_t myBootToken    = 0;
uint32_t myPassageCount = 0;
uint32_t glitchStartMs  = 0;
uint32_t clearStartMs   = 0;
uint32_t blockedSinceMs = 0;
bool     passageActive  = false;
bool     stuckWarned    = false;
uint32_t lastHbSentMs   = 0;
uint32_t lastMasterRxMs = 0;
Aspect   localAspect    = FAULT_AS_YELLOW_FLASH ? ASP_YELLOW_FLASH : ASP_RED; // Direct veilig opstarten op GEEL KNIPPER (of ROOD)!

QueueHandle_t rxQueue = nullptr;

// ===================== 5. MASTER STATE MACHINE (NODE_ID 0) ==================
#if NODE_ID == 0
SysMode  sysMode = MODE_BOOT_INIT;
SysMode  preCommMode = MODE_NORMAL;
uint16_t blockCount[3] = {0, 0, 0};
bool     blockUnknown[3] = {false, false, false}; // Per blok: true = nog niet fysiek geveegd (toont GEEL KNIPPER)

// Kleine ringbuffer (FIFO) van binnenkomsttijden per blok (max 8 treinen)
uint32_t entryQueue[3][8];
uint8_t  entryHead[3] = {0, 0, 0};
uint8_t  entryLen[3]  = {0, 0, 0};

bool     pendingExitBlock[4]   = {false, false, false, false};
bool     remotePassage[4]      = {false, false, false, false};
bool     remoteRawBlocked[4]   = {false, false, false, false};
bool     nodeEverSeen[4]       = {true, false, false, false};
uint32_t lastSeenHb[4]         = {0, 0, 0, 0};
uint32_t knownBootToken[4]     = {0, 0, 0, 0};
uint32_t syncedPassageCount[4] = {0, 0, 0, 0};
uint32_t latestPassageCount[4] = {0, 0, 0, 0};
uint32_t faultStartedAtMs      = 0;
uint32_t faultHealthySinceMs   = 0;
uint8_t  sweepStep             = 0; // 0=wacht S1, 1=B1, 2=B2, 3=B3, 4=op S4
uint32_t sweepStageMs          = 0;
Aspect   cmdAspect[3]          = {ASP_RED, ASP_RED, ASP_RED};
bool     prevResetBtnLow       = false;

void pushEntryTime(uint8_t b, uint32_t t) {
  if (entryLen[b] < 8) {
    entryQueue[b][(entryHead[b] + entryLen[b]) % 8] = t;
    entryLen[b]++;
  }
}
uint32_t peekOldestEntry(uint8_t b) {
  return (entryLen[b] > 0) ? entryQueue[b][entryHead[b]] : 0;
}
void popOldestEntry(uint8_t b) {
  if (entryLen[b] > 0) {
    entryHead[b] = (entryHead[b] + 1) % 8;
    entryLen[b]--;
  }
}

void enterFault(SysMode m, const char* reason) {
  if (m == MODE_FAULT_COMM && sysMode != MODE_FAULT_COMM) {
    preCommMode = (sysMode == MODE_NORMAL) ? MODE_NORMAL : MODE_FAULT_LOCKOUT;
  }
  if (sysMode != m) {
    Serial.printf("[FAIL-SAFE] VERGRENDELING -> ALLES ROOD! Reden: %s\n", reason);
  }
  sysMode = m;
  faultStartedAtMs = millis();
  faultHealthySinceMs = 0;
  sweepStep = 0;
  sweepStageMs = 0;
}

void onHeadDetected(uint8_t k) {
  uint32_t now = millis();
  syncedPassageCount[k] = latestPassageCount[k];

  // Tijdens actieve storing / opstart: negeer uitrijdende treinen zodat bloktellers & Rood-pauze niet verstoord raken
  if (sysMode == MODE_FAULT_COMM || sysMode == MODE_FAULT_LOCKOUT || sysMode == MODE_BOOT_INIT) {
    Serial.printf("[S%u-UITRIJ] Passage tijdens storing/opstart (bloktellers vergrendeld).\n", k + 1);
    return;
  }

  // === A. HELE-TRAJECT VEEGTREIN (alleen wanneer SWEEP_BLOCK_BY_BLOCK == false) ===
  if (!SWEEP_BLOCK_BY_BLOCK && sysMode == MODE_RECOVERY_READY) {
    if (k == 0) {
      sysMode = MODE_RECOVERY_SWEEP;
      sweepStep = 1;
      sweepStageMs = now;
      Serial.println("[VEEGTREIN] S1 gestart -> Sein 1 blijft VAST ROOD tot S4!");
    } else {
      enterFault(MODE_FAULT_LOCKOUT, "Onverwachte sensor tijdens Geel Knipper (verborgen loc of spook)");
    }
    return;
  }

  if (!SWEEP_BLOCK_BY_BLOCK && sysMode == MODE_RECOVERY_SWEEP) {
    if (k == 0) {
      enterFault(MODE_FAULT_LOCKOUT, "2e trein door ROOD bij S1 tijdens Veegtrein -> Herstel AFGEBROKEN!");
      return;
    }
    if (k != sweepStep) {
      enterFault(MODE_FAULT_LOCKOUT, "Veegtrein volgordefout (blinde sensor of verborgen loc) -> AFGEBROKEN!");
      return;
    }
    if ((now - sweepStageMs) < MIN_TRANSIT_MS) {
      enterFault(MODE_FAULT_LOCKOUT, "Veegtrein te snel bij volgende sensor (spook/verborgen loc) -> AFGEBROKEN!");
      return;
    }
    sweepStep = k + 1;
    sweepStageMs = now;
    Serial.printf("[VEEGTREIN] Sensor S%u geverifieerd (stap %u/4).\n", k + 1, sweepStep);
    return;
  }

  // Blok-voor-blok: 2e trigger op een nog-onbekend bezet blok (SPAD of achteruit) -> directe lockout!
  if (k < 3 && blockUnknown[k] && blockCount[k] > 0) {
    enterFault(MODE_FAULT_LOCKOUT, "2e trigger (door ROOD of achteruit) in onbekend blok -> ROOD KNIPPER!");
    return;
  }

  // === B. NORMALE FAIL-SAFE TELLERLOGICA ===
  if (k < 3 && (cmdAspect[k] == ASP_RED || cmdAspect[k] == ASP_RED_FLASH)) {
    Serial.printf("[SPAD!] WAARSCHUWING: Trein passeert S%u terwijl Sein %u op ROOD staat!\n", k + 1, k + 1);
  }

  if (k == 0) {
    pushEntryTime(0, now);
    blockCount[0]++;
    Serial.printf("[S1-KOP] Blok 1 bezet (teller=%u)\n", blockCount[0]);
    return;
  }

  uint8_t prev = k - 1;
  if (k < 3) {
    pushEntryTime(k, now);
    blockCount[k]++;
  }

  if (blockCount[prev] == 0) {
    pendingExitBlock[k] = false;
    Serial.printf("[ANOMALIE] Onverwachte detectie op S%u terwijl Blok %u leeg was!\n", k + 1, prev + 1);
    if (STRICT_LOCKOUT) enterFault(MODE_FAULT_LOCKOUT, "Onverwachte sensor-trigger");
    return;
  }

  uint32_t elapsed = now - peekOldestEntry(prev);
  if (elapsed < MIN_TRANSIT_MS) {
    pendingExitBlock[k] = false;
    Serial.printf("[ANTI-SPOOK] S%u na %lu ms (< %lu ms) -> Blok %u blijft BEZET!\n",
                  k + 1, (unsigned long)elapsed, (unsigned long)MIN_TRANSIT_MS, prev + 1);
    if (STRICT_LOCKOUT) enterFault(MODE_FAULT_LOCKOUT, "Te snelle transit (mogelijke spookmelding)");
    return;
  }

  pendingExitBlock[k] = true;
  Serial.printf("[S%u-KOP] Kop gedetecteerd; wacht op staart (%lu ms) voor vrijgave Blok %u.\n",
                k + 1, (unsigned long)TAIL_CLEAR_MS, prev + 1);
}

void onTailCleared(uint8_t k) {
  if (sysMode == MODE_FAULT_COMM || sysMode == MODE_FAULT_LOCKOUT || sysMode == MODE_BOOT_INIT) return;

  if (!SWEEP_BLOCK_BY_BLOCK && sysMode == MODE_RECOVERY_SWEEP) {
    if (k == 3 && sweepStep == 4) {
      for (int i = 0; i < 3; i++) {
        if (remoteRawBlocked[i] || remotePassage[i]) {
          enterFault(MODE_FAULT_LOCKOUT, "S1/S2/S3 nog bezet bij einde Veegtrein!");
          return;
        }
      }
      for (int b = 0; b < 3; b++) { blockCount[b] = 0; blockUnknown[b] = false; entryHead[b] = 0; entryLen[b] = 0; }
      for (int i = 0; i < 4; i++) pendingExitBlock[i] = false;
      sweepStep = 0;
      faultHealthySinceMs = 0;
      sysMode = MODE_NORMAL;
      Serial.println("[ZELFHERSTEL] Veegtrein S1->S2->S3->S4 voltooid -> Automatisch NORMAAL (GROEN)!");
    }
    return;
  }

  if (k == 0) {
    Serial.printf("[S1-STAART] Trein volledig in Blok 1 (teller=%u).\n", blockCount[0]);
    return;
  }
  uint8_t prev = k - 1;
  if (pendingExitBlock[k]) {
    pendingExitBlock[k] = false;
    if (blockCount[prev] > 0) {
      blockCount[prev]--;
      popOldestEntry(prev);
      if (blockCount[prev] == 0 && blockUnknown[prev]) {
        blockUnknown[prev] = false; // BLOK-VOOR-BLOK VRIJGAVE!
        Serial.printf("[ZELFHERSTEL] Blok %u fysiek vrijgeveegd -> Sein %u direct vrijgegeven!\n", prev + 1, prev + 1);
      } else {
        Serial.printf("[S%u-STAART] Blok %u teller verlaagd -> %u.\n", k + 1, prev + 1, blockCount[prev]);
      }
    }
  }
}

void computeMasterAspects() {
  if (sysMode == MODE_BOOT_INIT) {
    Aspect b = FAULT_AS_YELLOW_FLASH ? ASP_YELLOW_FLASH : ASP_RED;
    cmdAspect[0] = cmdAspect[1] = cmdAspect[2] = b;
    return;
  }
  if (sysMode == MODE_FAULT_COMM) {
    // Batterij leeg / sensor of Wi-Fi uit -> ALLE overige lampen op ROOD KNIPPER (systeem werkt niet!)
    cmdAspect[0] = cmdAspect[1] = cmdAspect[2] = ASP_RED_FLASH;
    return;
  }
  if (sysMode == MODE_FAULT_LOCKOUT) {
    if (FAULT_AS_YELLOW_FLASH) {
      bool inRedHold = (FAULT_RED_HOLD_MS > 0) && ((millis() - faultStartedAtMs) < FAULT_RED_HOLD_MS);
      cmdAspect[0] = inRedHold ? ASP_RED : ASP_YELLOW_FLASH; // Sein 1 eerst VAST ROOD tijdens herstel-pauze!
      cmdAspect[1] = ASP_YELLOW_FLASH;
      cmdAspect[2] = ASP_YELLOW_FLASH;
    } else {
      cmdAspect[0] = cmdAspect[1] = cmdAspect[2] = ASP_RED_FLASH;
    }
    return;
  }
  if (sysMode == MODE_RECOVERY_READY) {
    cmdAspect[0] = cmdAspect[1] = cmdAspect[2] = ASP_YELLOW_FLASH;
    return;
  }
  if (sysMode == MODE_RECOVERY_SWEEP) {
    cmdAspect[0] = ASP_RED;
    cmdAspect[1] = (sweepStep >= 2) ? ASP_RED : ASP_YELLOW_FLASH;
    cmdAspect[2] = (sweepStep >= 3) ? ASP_RED : ASP_YELLOW_FLASH;
    return;
  }

  bool b0 = (blockCount[0] > 0) || remotePassage[0];
  bool b1 = (blockCount[1] > 0) || remotePassage[1];
  bool b2 = (blockCount[2] > 0) || remotePassage[2] || remotePassage[3];

  cmdAspect[2] = b2 ? ASP_RED : (blockUnknown[2] ? ASP_YELLOW_FLASH : ASP_GREEN);
  cmdAspect[1] = b1 ? ASP_RED : (blockUnknown[1] ? ASP_YELLOW_FLASH : ((cmdAspect[2] == ASP_RED || cmdAspect[2] == ASP_YELLOW_FLASH) ? ASP_YELLOW : ASP_GREEN));
  cmdAspect[0] = b0 ? ASP_RED : (blockUnknown[0] ? ASP_YELLOW_FLASH : ((cmdAspect[1] == ASP_RED || cmdAspect[1] == ASP_YELLOW_FLASH) ? ASP_YELLOW : ASP_GREEN));

  if (EARLY_CURVE_YELLOW && cmdAspect[0] == ASP_GREEN && (cmdAspect[2] == ASP_RED || cmdAspect[2] == ASP_YELLOW_FLASH)) {
    cmdAspect[0] = ASP_YELLOW;
  }
}

void tryMasterReset() {
  uint32_t now = millis();
  for (int k = 1; k < 4; k++) {
    if (!nodeEverSeen[k] || (now - lastSeenHb[k] > HEARTBEAT_TIMEOUT_MS)) {
      Serial.printf("[RESET] GEWEIGERD: Node %d (S%d) is offline!\n", k + 1, k + 1);
      return;
    }
  }
  for (int k = 0; k < 4; k++) {
    if (remoteRawBlocked[k] || remotePassage[k]) {
      Serial.printf("[RESET] GEWEIGERD: Sensor S%d is nog onderbroken!\n", k + 1);
      return;
    }
  }
  for (int b = 0; b < 3; b++) { blockCount[b] = 0; blockUnknown[b] = false; entryHead[b] = 0; entryLen[b] = 0; }
  for (int k = 0; k < 4; k++) {
    pendingExitBlock[k] = false;
    syncedPassageCount[k] = latestPassageCount[k];
  }
  sweepStep = 0;
  faultHealthySinceMs = 0;
  sysMode = MODE_NORMAL;
  Serial.println("[RESET] Baanmeester Vrijgave GEACCEPTEERD -> NORMAAL BEDRIJF.");
}

void printStatusDump() {
  uint32_t now = millis();
  Serial.printf("=== STATUS mode=%u sweep=%u | B1=%u B2=%u B3=%u | S1=%u S2=%u S3=%u ===\n",
                sysMode, sweepStep, blockCount[0], blockCount[1], blockCount[2],
                cmdAspect[0], cmdAspect[1], cmdAspect[2]);
  for (int k = 1; k < 4; k++) {
    Serial.printf("  Node S%d: seen=%d hbAge=%lu ms cnt=%lu/%lu raw=%d pass=%d\n",
                  k + 1, nodeEverSeen[k],
                  nodeEverSeen[k] ? (unsigned long)(now - lastSeenHb[k]) : 99999UL,
                  (unsigned long)latestPassageCount[k], (unsigned long)syncedPassageCount[k],
                  remoteRawBlocked[k], remotePassage[k]);
  }
}
#endif

// ===================== 6. HARDWARE & ESP-NOW ================================
void applySignalPins(Aspect a) {
  if (NODE_ID == 3) return; // Sensor 4 heeft geen seinlampen
  bool flashOn = ((millis() / 450) % 2) == 0;
  bool r = (a == ASP_RED) || (a == ASP_RED_FLASH && flashOn);
  bool y = (a == ASP_YELLOW) || (a == ASP_YELLOW_FLASH && flashOn);
  bool g = (a == ASP_GREEN);
  digitalWrite(PIN_LED_RED,    r ? HIGH : LOW);
  digitalWrite(PIN_LED_YELLOW, y ? HIGH : LOW);
  digitalWrite(PIN_LED_GREEN,  g ? HIGH : LOW);
}

void sendPacket(MsgType type, bool rawBlk) {
  EspPacket pkt{};
  pkt.magic        = 0x5A;
  pkt.version      = 2;
  pkt.type         = type;
  pkt.nodeId       = NODE_ID;
  pkt.bootToken    = myBootToken;
  pkt.passageCount = myPassageCount;
  pkt.flags        = (rawBlk ? 1 : 0) | (passageActive ? 2 : 0);
#if NODE_ID == 0
  for (int i = 0; i < 3; i++) pkt.aspects[i] = cmdAspect[i];
  pkt.sysMode = sysMode;
#endif
  pkt.checksum = calcChecksum(pkt);
  esp_now_send(BROADCAST_MAC, reinterpret_cast<uint8_t*>(&pkt), sizeof(pkt));
}

// Compatibel met zowel Arduino-ESP32 Core 2.x als Core 3.x!
#if defined(ESP_IDF_VERSION) && ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
#else
void onEspNowRecv(const uint8_t* mac, const uint8_t* data, int len) {
#endif
  if (len != sizeof(EspPacket) || rxQueue == nullptr) return;
  EspPacket pkt;
  memcpy(&pkt, data, sizeof(pkt));
  if (pkt.magic != 0x5A || pkt.version != 2 || pkt.nodeId > 3) return;
  if (pkt.checksum != calcChecksum(pkt)) return;
  xQueueSend(rxQueue, &pkt, 0);
}

void processIncomingPackets() {
  EspPacket pkt;
  while (xQueueReceive(rxQueue, &pkt, 0) == pdTRUE) {
#if NODE_ID == 0
    if (pkt.nodeId == 0) continue;
    uint8_t k = pkt.nodeId;
    nodeEverSeen[k]       = true;
    lastSeenHb[k]         = millis();
    remoteRawBlocked[k]   = (pkt.flags & 1) != 0;
    remotePassage[k]      = (pkt.flags & 2) != 0;
    latestPassageCount[k] = pkt.passageCount;

    if (knownBootToken[k] == 0) {
      knownBootToken[k]     = pkt.bootToken;
      syncedPassageCount[k] = pkt.passageCount;
    } else if (knownBootToken[k] != pkt.bootToken) {
      knownBootToken[k]     = pkt.bootToken;
      syncedPassageCount[k] = pkt.passageCount;
      enterFault(MODE_FAULT_LOCKOUT, "Slave ESP32 onverwacht herstart!");
    }

    if (pkt.type == MSG_SENSOR_HEAD) onHeadDetected(k);
    if (pkt.type == MSG_SENSOR_TAIL) onTailCleared(k);
#else
    if (pkt.nodeId == 0 && pkt.type == MSG_MASTER_STATE) {
      lastMasterRxMs = millis();
      if (NODE_ID < 3) localAspect = static_cast<Aspect>(pkt.aspects[NODE_ID]);
    }
#endif
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);
  rxQueue = xQueueCreate(20, sizeof(EspPacket));
  pinMode(PIN_SENSOR_IN, INPUT_PULLUP);

  if (NODE_ID < 3) {
    pinMode(PIN_LED_RED, OUTPUT);
    pinMode(PIN_LED_YELLOW, OUTPUT);
    pinMode(PIN_LED_GREEN, OUTPUT);
    applySignalPins(FAULT_AS_YELLOW_FLASH ? ASP_YELLOW_FLASH : ASP_RED); // Direct veilig opstarten!
  }
#if NODE_ID == 0
  pinMode(PIN_RESET_BTN, INPUT_PULLUP);
#endif

  myBootToken = esp_random();
  if (myBootToken == 0) myBootToken = 1;

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  if (esp_now_init() != ESP_OK) {
    Serial.println("[FOUT] esp_now_init() mislukt! Blijft permanent in storingsstand.");
    while (true) { applySignalPins(FAULT_AS_YELLOW_FLASH ? ASP_YELLOW_FLASH : ASP_RED_FLASH); delay(50); }
  }
  esp_now_register_recv_cb(onEspNowRecv);

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, BROADCAST_MAC, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  Serial.printf("Stoomgroep Zuid Seinpaal Node %d gestart (MAC=%s, BootToken=%lu) -> VEILIGE STAND ROOD.\n",
                NODE_ID + 1, WiFi.macAddress().c_str(), (unsigned long)myBootToken);
#if NODE_ID == 0
  Serial.println("Master actief. Stuur 'R' via Serial (of druk op GPIO 13) voor Baanmeester Vrijgave; 'S' voor status.");
#endif
}

void loop() {
  uint32_t now = millis();
  processIncomingPackets();

  bool raw = (digitalRead(PIN_SENSOR_IN) == (SENSOR_ACTIVE_LOW ? LOW : HIGH));

  // Lokale Glitch-filter + Staart-debounce
  if (raw) {
    clearStartMs = 0;
    if (blockedSinceMs == 0) blockedSinceMs = now;
    if (!stuckWarned && (now - blockedSinceMs >= STUCK_SENSOR_WARN_MS)) {
      stuckWarned = true;
      Serial.printf("[SENSOR-S%d] Al >%lu s geblokkeerd (stilstaande trein of vuile lens) -> blijft ROOD.\n",
                    NODE_ID + 1, (unsigned long)(STUCK_SENSOR_WARN_MS / 1000));
    }
    if (!passageActive) {
      if (glitchStartMs == 0) glitchStartMs = now;
      if (now - glitchStartMs >= GLITCH_FILTER_MS) {
        passageActive = true;
        glitchStartMs = 0;
        myPassageCount++;
#if NODE_ID == 0
        latestPassageCount[0] = myPassageCount;
        onHeadDetected(0);
#else
        sendPacket(MSG_SENSOR_HEAD, raw);
#endif
      }
    }
  } else {
    glitchStartMs = 0;
    blockedSinceMs = 0;
    stuckWarned = false;
    if (passageActive) {
      if (clearStartMs == 0) clearStartMs = now;
      if (now - clearStartMs >= TAIL_CLEAR_MS) {
        passageActive = false;
        clearStartMs = 0;
#if NODE_ID == 0
        onTailCleared(0);
#else
        sendPacket(MSG_SENSOR_TAIL, raw);
#endif
      }
    }
  }

#if NODE_ID == 0
  remoteRawBlocked[0] = raw;
  remotePassage[0]    = passageActive;

  bool btnLow = (digitalRead(PIN_RESET_BTN) == LOW);
  if (btnLow && !prevResetBtnLow) tryMasterReset();
  prevResetBtnLow = btnLow;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'R' || c == 'r') tryMasterReset();
    if (c == 'S' || c == 's') printStatusDump();
  }

  // Heartbeat Watchdog voor alle Slaves (S2, S3, S4)
  bool allOnline = true;
  for (int k = 1; k < 4; k++) {
    if (!nodeEverSeen[k] || (now - lastSeenHb[k] > HEARTBEAT_TIMEOUT_MS)) {
      allOnline = false;
      if (sysMode == MODE_NORMAL || sysMode == MODE_RECOVERY_READY || sysMode == MODE_RECOVERY_SWEEP) {
        enterFault(MODE_FAULT_COMM, "Heartbeat timeout van een seinpaal/sensor!");
      }
    }
  }
  bool allClear = true;
  for (int k = 0; k < 4; k++) if (remoteRawBlocked[k] || remotePassage[k]) allClear = false;

  // LAAG 1: Direct Wi-Fi zelfherstel bij 0 gemiste passages (blokbezetting blijft 100% behouden!)
  if (sysMode == MODE_FAULT_COMM && allOnline) {
    bool zeroMissed = true;
    for (int k = 1; k < 4; k++) {
      if (latestPassageCount[k] != syncedPassageCount[k]) zeroMissed = false;
    }
    if (AUTO_WIFI_HEAL && zeroMissed && allClear && preCommMode == MODE_NORMAL) {
      sysMode = MODE_NORMAL;
      Serial.println("[WIFI-HEAL] Wi-Fi hersteld met 0 gemiste passages -> Direct terug naar NORMAAL!");
    } else {
      for (int k = 1; k < 4; k++) syncedPassageCount[k] = latestPassageCount[k];
      sysMode = MODE_FAULT_LOCKOUT;
      faultHealthySinceMs = 0;
    }
  }

  // LAAG 2: Automatische overgang naar GEEL KNIPPER (Blok-voor-blok of hele traject) zodra 4/4 hardware gezond is
  bool canAutoActivate = (sysMode == MODE_FAULT_LOCKOUT) || (sysMode == MODE_BOOT_INIT && FAULT_AS_YELLOW_FLASH);
  if (AUTO_SWEEP_RECOVERY && canAutoActivate) {
    if (allOnline && allClear) {
      if (faultHealthySinceMs == 0) faultHealthySinceMs = now;
      uint32_t waitMs = (sysMode == MODE_BOOT_INIT) ? 500 : RECOVERY_WAIT_MS;
      bool holdDone = (sysMode == MODE_BOOT_INIT) || ((now - faultStartedAtMs) >= FAULT_RED_HOLD_MS);
      if (holdDone && (now - faultHealthySinceMs >= waitMs)) {
        for (int b = 0; b < 3; b++) { blockCount[b] = 0; blockUnknown[b] = true; entryHead[b] = 0; entryLen[b] = 0; }
        for (int k = 0; k < 4; k++) pendingExitBlock[k] = false;
        faultHealthySinceMs = 0;
        if (SWEEP_BLOCK_BY_BLOCK) {
          sysMode = MODE_NORMAL;
          Serial.println("[ZELFHERSTEL] Hardware 4/4 gezond -> GEEL KNIPPER (Blok-voor-blok herstel actief)!");
        } else {
          sysMode = MODE_RECOVERY_READY;
          sweepStep = 0;
          Serial.println("[ZELFHERSTEL] Hardware 4/4 gezond -> GEEL KNIPPER (wacht op Veegtrein S1->S2->S3->S4)!");
        }
      }
    } else {
      faultHealthySinceMs = 0;
    }
  }

  // VEEGTREIN-TIMEOUT: per blok controleren (eigen 2 sensoren vrij + voorliggend blok niet bezet)
  if (!SWEEP_BLOCK_BY_BLOCK && sysMode == MODE_RECOVERY_SWEEP && sweepStageMs > 0 && (now - sweepStageMs >= SWEEP_TIMEOUT_MS)) {
    enterFault(MODE_FAULT_LOCKOUT, "Veegtrein-timeout (geen volgende sensor) -> herstart Geel Knipper");
  }
  if (SWEEP_BLOCK_BY_BLOCK && sysMode == MODE_NORMAL && allOnline) {
    for (int b = 2; b >= 0; b--) {
      bool blkClear = !remoteRawBlocked[b] && !remotePassage[b] && !remoteRawBlocked[b + 1] && !remotePassage[b + 1];
      bool aheadFree = (b == 2) || (blockCount[b + 1] == 0);
      if (blkClear && aheadFree && blockUnknown[b] && blockCount[b] > 0 && (now - peekOldestEntry(b) >= SWEEP_TIMEOUT_MS)) {
        blockCount[b] = 0; entryHead[b] = 0; entryLen[b] = 0;
        Serial.printf("[TIMEOUT-B%d] Veegtrein bereikte volgende sensor niet -> Sein %d terug naar GEEL KNIPPER!\n", b + 1, b + 1);
      }
    }
  }

  // LANGDURIG VASTZITTEND BLOK (B3 -> B2 -> B1): check per blok alleen de eigen 2 sensoren + vrij voorliggend blok!
  // Voorkomt deadlock wanneer een lange trein voor Sein 2 wacht terwijl zijn staart nog op S1 ligt!
  if (STALE_BLOCK_TO_SIGHT && AUTO_SWEEP_RECOVERY && sysMode == MODE_NORMAL && allOnline) {
    for (int b = 2; b >= 0; b--) {
      uint32_t limitMs = (b == 2) ? STALE_BLOCK3_MS : STALE_BLOCK_MS;
      bool blkClear = !remoteRawBlocked[b] && !remotePassage[b] && !remoteRawBlocked[b + 1] && !remotePassage[b + 1];
      bool aheadFree = (b == 2) || (blockCount[b + 1] == 0);
      if (blkClear && aheadFree && !blockUnknown[b] && blockCount[b] > 0 && (now - peekOldestEntry(b) >= limitMs)) {
        if (SWEEP_BLOCK_BY_BLOCK) {
          blockCount[b] = 0; entryHead[b] = 0; entryLen[b] = 0; blockUnknown[b] = true;
          Serial.printf("[STALE-BLOK] Blok %d langdurig vast -> Sein %d nu op GEEL KNIPPER (op zicht)!\n", b + 1, b + 1);
        } else if (allClear) {
          sysMode = MODE_RECOVERY_READY;
          sweepStep = 0;
          Serial.printf("[STALE-BLOK] Blok %d langdurig vast -> GEEL KNIPPER (op zicht)!\n", b + 1);
        }
        break;
      }
    }
  }

  computeMasterAspects();
  localAspect = cmdAspect[0];

  if (now - lastHbSentMs >= HEARTBEAT_INTERVAL_MS) {
    lastHbSentMs = now;
    sendPacket(MSG_MASTER_STATE, raw);
  }
#else
  if (now - lastHbSentMs >= HEARTBEAT_INTERVAL_MS) {
    lastHbSentMs = now;
    sendPacket(MSG_HEARTBEAT, raw);
  }
  // AUTONOME SLAVE WATCHDOG: geen Master-signaal (batterij/Wi-Fi uit) -> ZELF naar ROOD KNIPPER!
  if (lastMasterRxMs == 0 || (now - lastMasterRxMs > HEARTBEAT_TIMEOUT_MS)) {
    localAspect = ASP_RED_FLASH;
  }
#endif

  applySignalPins(localAspect);
  delay(10);
}
