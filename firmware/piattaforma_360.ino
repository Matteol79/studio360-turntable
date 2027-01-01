/*
 * Piattaforma Girevole Bobina 360° — Firmware v3.2 (Web App Studio Ambra IT/EN + Responsive Orizzontale + Pendolo a Cicli + NimBLE)
 * Hardware: ESP32 30-pin (ESP32 Dev Module) + ULN2003 + 28BYJ-48 5V (senza Expansion Shield)
 * Pin: IN1=D14, IN2=D27, IN3=D26, IN4=D25 | Alimentazione: VIN(5V) + GND
 * Meccanica: rapporto ingranaggi 3:1 (18T -> 54T), ghiera graduata 72 tacche (ogni 5°), 0..315°
 *
 * LIBRERIA DA INSTALLARE IN ARDUINO IDE (1 sola, 2 clic):
 *   Gestore Librerie -> cerca "NimBLE-Arduino" (di h2zero, v2.x) -> Installa
 *   (Libera ~60 KB di RAM rispetto a Bluedroid -> ~100+ KB FreeHeap, coabitazione Wi-Fi + BLE rocciosa!)
 *
 * IMPOSTAZIONE ARDUINO IDE:
 *   Strumenti -> Partition Scheme -> "Huge APP (3MB No OTA/1MB SPIFFS)"
 *
 * Modalita' Wi-Fi:
 *  - Se configurato in scheda Calibra: si collega al Wi-Fi 2.4 GHz di casa -> http://piattaforma360.local (o IP locale)
 *  - Se fuori casa o prima configurazione: apre hotspot Piattaforma360 (pass 12345678) -> http://192.168.4.1
 * Modalita' Scatto Foto & Video Bluetooth:
 *  - Associa iPhone o Android a "Piattaforma360 Cam" (Consumer Control Volume Su: non nasconde la tastiera iPhone!)
 *  - Video 360°: avvia REC, 1s fermo, 1/2/3 giri fluidi con rampa, 1s fermo, ferma REC automatico (o rotazione pura per scanner 3D).
 *  - Pendolo Showcase: 1/2/3/5 cicli completi (0°->+A->-A->0°) con rientro automatico su 0° + stop REC BT, oppure infinito.
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <esp_wifi.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include <math.h>
#include <stdlib.h>

const char* AP_SSID   = "Piattaforma360";
const char* AP_PASS   = "12345678";
const char* MDNS_HOST = "piattaforma360";
const char* BLE_NAME  = "Piattaforma360 Cam";

const int PINS[4] = {14, 27, 26, 25}; // IN1, IN2, IN3, IN4

// Sequenza 8 half-step per 28BYJ-48
const uint8_t SEQ[8][4] = {
  {1, 0, 0, 0},
  {1, 1, 0, 0},
  {0, 1, 0, 0},
  {0, 1, 1, 0},
  {0, 0, 1, 0},
  {0, 0, 1, 1},
  {0, 0, 0, 1},
  {1, 0, 0, 1}
};

// Rapporto reale misurato sul 28BYJ-48 di Matteo (64:1 x 3 ingranaggi 54T/18T) = 12287 passi/giro
const long DEFAULT_PASSI_GIRO = 12287;
const int  RAMP_STEPS         = 160;   // rampa morbida partenza/arresto
const int  RAMP_START_US      = 2800;  // velocita' iniziale rampa (us/passo)

WebServer   server(80);
Preferences prefs;

enum Mode {
  MODE_STOP,
  MODE_CONT,
  MODE_STEPS,
  MODE_SCATTI,
  MODE_VIDEO,
  MODE_PENDOLO
};

enum VideoStage {
  VID_IDLE,
  VID_COUNTDOWN,
  VID_LEAD_IN,
  VID_SPIN,
  VID_LEAD_OUT
};

enum PendoloStage {
  PEND_IDLE,
  PEND_COUNTDOWN,
  PEND_LEAD_IN,
  PEND_RUN,
  PEND_RETURN,
  PEND_LEAD_OUT
};

Mode mode = MODE_STOP;

// Parametri salvati in flash (Preferences)
long passiGiro     = DEFAULT_PASSI_GIRO;
bool invertiDir    = false;
int  backlashPassi = 0;      // compensazione gioco inversione (0..200 passi)
int  ritardoUs     = 1900;   // 900 (veloce) .. 5000 (lento)
long posPassi      = 0;      // 0 .. passiGiro-1 (0 = tacca 0° sul mozzo)
long savedPosFlash = 0;

// Stato movimento corrente
int  dirLogico       = +1;   // +1 angolo crescente (0->45->90), -1 decrescente
int  lastDirMotore   = 0;    // ultimo verso fisico del motore (+1 / -1) per backlash
long backlashRimasti = 0;
long passiRimasti    = 0;
long passiFattiSeg   = 0;

// Stato modalita' Scatti 360° (Step & Pause + Scatto Foto Bluetooth BLE)
int           scattiTot       = 8;
int           scattoCorrente  = 0;
long          scattiBasePos   = 0;
bool          inPausa         = false;
unsigned long pausaStartMs    = 0;
unsigned long pausaDurataMs   = 3000;
unsigned long scattiPausaFotoMs = 3000;
bool          scattiUsaBT     = false;
bool          scattoBTFatto   = false;
bool          scattiAvvioWait = false;  // conto alla rovescia iniziale prima della foto 0°

// NimBLE HID Consumer Control (solo Volume Su/Giu', 1 byte esatto -> non nasconde tastiera iPhone, ~100 KB FreeHeap!)
NimBLEServer*         bleServerPtr     = nullptr;
NimBLEHIDDevice*      bleHid           = nullptr;
NimBLECharacteristic* bleInput         = nullptr;
volatile bool         bleConnected     = false;
volatile bool         needConnParamUpd = false;
unsigned long         connParamAtMs    = 0;
uint16_t              bleConnHandle    = 0;
const unsigned long   SETTLE_BT_MS     = 900; // 0,9 s di fermo assoluto prima di scattare la foto!

// Descrittore Consumer Control standard iOS + Android (1 byte esatto: 7 tasti media + 1 bit padding -> non nasconde tastiera iPhone!)
const uint8_t HID_REPORT_MAP[] = {
  0x05, 0x0C,       // USAGE_PAGE (Consumer Devices)
  0x09, 0x01,       // USAGE (Consumer Control)
  0xA1, 0x01,       // COLLECTION (Application)
  0x85, 0x01,       //   REPORT_ID (1)
  0x15, 0x00,       //   LOGICAL_MINIMUM (0)
  0x25, 0x01,       //   LOGICAL_MAXIMUM (1)
  0x75, 0x01,       //   REPORT_SIZE (1)
  0x95, 0x07,       //   REPORT_COUNT (7)
  0x09, 0xB5,       //   bit 0 (0x01): Scan Next Track
  0x09, 0xB6,       //   bit 1 (0x02): Scan Previous Track
  0x09, 0xB7,       //   bit 2 (0x04): Stop
  0x09, 0xCD,       //   bit 3 (0x08): Play/Pause
  0x09, 0xE2,       //   bit 4 (0x10): Mute
  0x09, 0xE9,       //   bit 5 (0x20): Volume Increment -> SCATTO FOTO / REC VIDEO
  0x09, 0xEA,       //   bit 6 (0x40): Volume Decrement
  0x81, 0x02,       //   INPUT (Data, Var, Abs)
  0x95, 0x01,       //   REPORT_COUNT (1)
  0x81, 0x03,       //   INPUT (Const, Var, Abs) -> 1 bit padding = 1 byte esatto
  0xC0              // END_COLLECTION
};

class ShutterBleCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo) override {
    bleConnected  = true;
    bleConnHandle = connInfo.getConnHandle();
    // Avvia cifratura/abbinamento HID (richiesto da iOS per Volume Su, compatibile Android)
    NimBLEDevice::startSecurity(bleConnHandle);
    connParamAtMs    = millis() + 2000UL;
    needConnParamUpd = true;
    Serial.print("NimBLE Cam: CONNESSO | FreeHeap=");
    Serial.println(ESP.getFreeHeap());
  }
  void onDisconnect(NimBLEServer* pServer, NimBLEConnInfo& connInfo, int reason) override {
    bleConnected     = false;
    needConnParamUpd = false;
    Serial.print("NimBLE Cam: disconnesso (reason=");
    Serial.print(reason);
    Serial.println(") -> riavvio advertising");
    NimBLEDevice::startAdvertising();
  }
  void onAuthenticationComplete(NimBLEConnInfo& connInfo) override {
    if (connInfo.isEncrypted()) {
      Serial.println("NimBLE Pairing/Auth: OK (link cifrato)");
      connParamAtMs    = millis() + 1500UL;
      needConnParamUpd = true;
    } else {
      Serial.println("NimBLE Pairing/Auth: non cifrato");
    }
  }
};

void avviaBleShutter() {
  NimBLEDevice::init(BLE_NAME);
  // Bonding + Secure Connections, senza PIN (Just Works) -> perfetto sia su iPhone che Android!
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  bleServerPtr = NimBLEDevice::createServer();
  bleServerPtr->setCallbacks(new ShutterBleCallbacks());

  bleHid   = new NimBLEHIDDevice(bleServerPtr);
  bleInput = bleHid->getInputReport(1);
  bleHid->setManufacturer("Piattaforma360");
  bleHid->setPnp(0x02, 0xe502, 0xa111, 0x0210); // PnP generico compatibile iOS & Android
  bleHid->setHidInfo(0x00, 0x02);               // Normally Connectable
  bleHid->setReportMap((uint8_t*)HID_REPORT_MAP, sizeof(HID_REPORT_MAP));
  bleHid->setBatteryLevel(100);

  bleServerPtr->start();

  NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
  pAdv->setName(BLE_NAME);
  pAdv->setAppearance(0x03C1); // HID Keyboard/Remote (instrada subito Volume Su su iOS e Android)
  pAdv->addServiceUUID(bleHid->getHidService()->getUUID());
  pAdv->setMinInterval(160);        // 100 ms -> lascia banda al Wi-Fi
  pAdv->setMaxInterval(320);        // 200 ms
  pAdv->setPreferredParams(40, 72); // 50..90 ms
  pAdv->enableScanResponse(true);
  pAdv->start();
  Serial.print("NimBLE attivo: associa 'Piattaforma360 Cam' | FreeHeap=");
  Serial.println(ESP.getFreeHeap());
}

bool scattaFotoBT() {
  if (!bleConnected || bleInput == nullptr) return false;
  uint8_t press[1] = {0x20}; // bit 5 = Volume Increment (0xE9)
  uint8_t rel[1]   = {0x00}; // Rilascio
  bleInput->setValue(press, 1);
  bleInput->notify();
  delay(150); // > 90 ms max connection interval: press e release arrivano sempre in 2 pacchetti distinti!
  bleInput->setValue(rel, 1);
  bleInput->notify();
  Serial.println("CLICK foto BT inviato!");
  return true;
}

// Stato modalita' Video 360° (Continuo / Scanner + REC Bluetooth opzionale)
VideoStage          videoStage    = VID_IDLE;
int                 videoGiri     = 1;
int                 videoDir      = +1;
bool                videoUsaBT    = true;
bool                btRecAttivo   = false;
const unsigned long VIDEO_LEAD_MS = 1000; // 1 s fermo prima di girare e 1 s prima di chiudere REC

// Stato modalita' Pendolo (Showcase video attorno a 0° + cicli completi + REC Bluetooth opzionale)
PendoloStage  pendoloStage      = PEND_IDLE;
int           pendoloGradi      = 45;
unsigned long pendoloPausaMs    = 500;
int           pendoloLato       = +1;    // +1 punta verso +A, -1 punta verso -A
bool          pendoloUsaBT      = false;
int           pendoloCicliTot   = 0;     // 0 = infinito, >0 = cicli completi (0->+A->-A->0)
int           pendoloCicliFatti = 0;

unsigned long lastStepUs      = 0;
int           seqIdx          = 0;
String        statoTesto      = "Pronto";

// Stato Wi-Fi Casa / Hotspot + riavvio ritardato pulito
String        wifiSsid        = "";
String        wifiPass        = "";
String        wifiInfo        = "Hotspot 192.168.4.1";
bool          pendingReboot   = false;
unsigned long rebootAtMs      = 0;

// ---------------------------------------------------------------------------
// UTILITA' POSIZIONE E MOTORE
// ---------------------------------------------------------------------------
inline long normPos(long p) {
  long r = p % passiGiro;
  return (r < 0) ? (r + passiGiro) : r;
}

inline float posToDeg(long p) {
  return (float)normPos(p) * 360.0f / (float)passiGiro;
}

inline long degToSteps(float deg) {
  return lround((double)deg * (double)passiGiro / 360.0);
}

inline long deltaPiuBreve(long fromP, long toP) {
  long d = normPos(toP) - normPos(fromP);
  if (d > passiGiro / 2)  d -= passiGiro;
  if (d < -passiGiro / 2) d += passiGiro;
  return d;
}

inline int dirFisico(int dLog) {
  return invertiDir ? -dLog : dLog;
}

void spegniMotore() {
  for (int i = 0; i < 4; i++) digitalWrite(PINS[i], LOW);
}

void faiUnPassoFisico(int dMot) {
  seqIdx = (seqIdx + dMot + 8) % 8;
  for (int i = 0; i < 4; i++) digitalWrite(PINS[i], SEQ[seqIdx][i]);
}

void salvaPosSeCambiata() {
  posPassi = normPos(posPassi);
  if (posPassi != savedPosFlash) {
    prefs.putLong("pos", posPassi);
    savedPosFlash = posPassi;
  }
}

void salvaCalibrazione() {
  prefs.putLong("pGiro", passiGiro);
  prefs.putBool("inv", invertiDir);
  prefs.putInt("bkl", backlashPassi);
  prefs.putInt("spd", ritardoUs);
  salvaPosSeCambiata();
}

void preparaSegmento(int dLog, long passi) {
  dirLogico = (dLog >= 0) ? +1 : -1;
  int dMot = dirFisico(dirLogico);
  if (lastDirMotore != 0 && dMot != lastDirMotore && backlashPassi > 0) {
    backlashRimasti = backlashPassi;
  } else {
    backlashRimasti = 0;
  }
  lastDirMotore = dMot;
  passiRimasti  = passi;
  passiFattiSeg = 0;
  inPausa       = false;
  lastStepUs    = micros();
}

void fermaRecBTSeAttivo() {
  if (btRecAttivo) {
    btRecAttivo = false;
    scattaFotoBT();
    Serial.println("STOP REC Video BT inviato!");
  }
}

String cicliTxt(int n) { return String(n) + (n == 1 ? " ciclo" : " cicli"); }
String giriTxt(int n)  { return String(n) + (n == 1 ? " giro" : " giri"); }

String pendoloLabel() {
  if (pendoloCicliTot > 0) {
    int cur = pendoloCicliFatti + 1;
    if (cur > pendoloCicliTot) cur = pendoloCicliTot;
    return String(cur) + "/" + String(pendoloCicliTot);
  }
  return "\xE2\x88\x9E";
}

void avviaPrimoSegmentoPendolo() {
  pendoloCicliFatti = 0;
  long targetP = normPos(degToSteps((float)pendoloGradi));
  long d = deltaPiuBreve(posPassi, targetP);
  if (d == 0) {
    pendoloLato = -1;
    preparaSegmento(-1, 2 * degToSteps((float)pendoloGradi));
  } else {
    pendoloLato = +1;
    preparaSegmento((d > 0) ? +1 : -1, labs(d));
  }
  statoTesto = (btRecAttivo ? "REC Pendolo " : "Pendolo ") + pendoloLabel() + " (\xC2\xB1" + String(pendoloGradi) + "\xC2\xB0)";
}

void prossimoPassoPendolo() {
  if (pendoloLato == -1) {
    pendoloCicliFatti++;
    if (pendoloCicliTot > 0 && pendoloCicliFatti >= pendoloCicliTot) {
      pendoloStage = PEND_RETURN;
      long dZero = deltaPiuBreve(posPassi, 0);
      if (dZero == 0) {
        spegniMotore();
        salvaPosSeCambiata();
        if (pendoloUsaBT && btRecAttivo) {
          pendoloStage  = PEND_LEAD_OUT;
          inPausa       = true;
          pausaStartMs  = millis();
          pausaDurataMs = VIDEO_LEAD_MS;
          statoTesto    = "Fine cicli: chiusura REC tra 1s...";
        } else {
          stopTutto("Pendolo (" + cicliTxt(pendoloCicliTot) + ") completato!");
        }
      } else {
        preparaSegmento((dZero > 0) ? +1 : -1, labs(dZero));
        statoTesto = btRecAttivo ? "REC Pendolo: rientro 0\xC2\xB0..." : "Pendolo: rientro 0\xC2\xB0...";
      }
      return;
    }
  }
  long ampPassi = degToSteps((float)pendoloGradi);
  pendoloLato = -pendoloLato;
  // Spazza sempre attraverso 0° (lato frontale): 2 * ampPassi!
  preparaSegmento(pendoloLato, 2 * ampPassi);
  statoTesto = (btRecAttivo ? "REC Pendolo " : "Pendolo ") + pendoloLabel() + " (\xC2\xB1" + String(pendoloGradi) + "\xC2\xB0)";
}

void stopTutto(const String& msg) {
  bool eraRec = btRecAttivo;
  fermaRecBTSeAttivo();
  mode            = MODE_STOP;
  videoStage      = VID_IDLE;
  pendoloStage    = PEND_IDLE;
  passiRimasti    = 0;
  backlashRimasti = 0;
  passiFattiSeg   = 0;
  inPausa         = false;
  scattiAvvioWait = false;
  scattoBTFatto   = false;
  spegniMotore();
  salvaPosSeCambiata();
  statoTesto = (eraRec && msg.startsWith("Fermo")) ? "Fermo (REC salvato!)" : msg;
}

void avviaVaiAngolo(float targetDeg, const String& msg) {
  long targetP = normPos(degToSteps(targetDeg));
  long d = deltaPiuBreve(posPassi, targetP);
  if (d == 0) {
    stopTutto("Gia' a " + String(posToDeg(posPassi), 1) + "\xC2\xB0");
    return;
  }
  preparaSegmento((d > 0) ? +1 : -1, labs(d));
  mode = MODE_STEPS;
  statoTesto = msg;
}

void avviaSpostamentoRelativo(float deltaDeg, const String& msg) {
  long d = degToSteps(deltaDeg);
  if (d == 0) {
    d = (deltaDeg >= 0.0f) ? 1 : -1;
  }
  preparaSegmento((d > 0) ? +1 : -1, labs(d));
  mode = MODE_STEPS;
  statoTesto = msg;
}

unsigned long calcolaRitardoRampa() {
  if (ritardoUs >= RAMP_START_US) return (unsigned long)ritardoUs;
  float fAcc = (passiFattiSeg < RAMP_STEPS) ? ((float)passiFattiSeg / (float)RAMP_STEPS) : 1.0f;
  float f = fAcc;
  if (mode != MODE_CONT && backlashRimasti == 0) {
    float fDec = (passiRimasti < RAMP_STEPS) ? ((float)passiRimasti / (float)RAMP_STEPS) : 1.0f;
    if (fDec < f) f = fDec;
  }
  return (unsigned long)(ritardoUs + (int)((RAMP_START_US - ritardoUs) * (1.0f - f)));
}

void aggiornaMotore() {
  if (mode == MODE_STOP) return;

  // Gestione pause (Scatti 360° + Scatto Foto BT e Pendolo)
  if (inPausa) {
    unsigned long elapsed = millis() - pausaStartMs;

    // Durante la pausa di MODE_SCATTI, dopo SETTLE_BT_MS di fermo assoluto scatta la foto via BT!
    if (mode == MODE_SCATTI && scattiUsaBT && !scattoBTFatto && !scattiAvvioWait && elapsed >= SETTLE_BT_MS) {
      scattoBTFatto = true;
      bool ok = scattaFotoBT();
      statoTesto = ok
        ? ("Foto " + String(scattoCorrente) + "/" + String(scattiTot) + " scattata!")
        : ("Pausa " + String(scattoCorrente) + "/" + String(scattiTot) + " (BT non connesso)");
    }

    if (elapsed < pausaDurataMs) return;
    inPausa = false;

    if (mode == MODE_SCATTI) {
      // Fine conto alla rovescia iniziale: scatta foto 1/N sulla posizione iniziale 0°, poi parte!
      if (scattiAvvioWait) {
        scattiAvvioWait = false;
        scattoCorrente  = 1;
        if (scattiUsaBT) {
          bool ok = scattaFotoBT();
          statoTesto = ok ? ("Foto 1/" + String(scattiTot) + " scattata!") : ("Scatto 1/" + String(scattiTot) + " (BT offline)");
          inPausa       = true;
          scattoBTFatto = true;
          pausaStartMs  = millis();
          pausaDurataMs = scattiPausaFotoMs;
          return;
        }
      }

      if (scattoCorrente >= scattiTot) {
        // Riporta pulito sullo 0° (o chiude se gia' al giro completo)
        if (scattiUsaBT && scattoCorrente == scattiTot) {
          // Ultimo passo di rientro a scattiBasePos dopo l'ultima foto
          long dHome = deltaPiuBreve(posPassi, scattiBasePos);
          if (dHome != 0) {
            scattoCorrente++; // marker: solo rientro finale senza foto
            preparaSegmento((dHome > 0) ? +1 : -1, labs(dHome));
            statoTesto = "Rientro a 0\xC2\xB0...";
            return;
          }
        }
        stopTutto("Sequenza " + String(scattiTot) + " foto completata!");
        return;
      }

      int passoIdx = scattiUsaBT ? scattoCorrente : (scattoCorrente + 1);
      scattoCorrente++;
      long targetNext = normPos(scattiBasePos + lround((double)passoIdx * (double)passiGiro / (double)scattiTot));
      long d = targetNext - posPassi;
      if (d <= 0) d += passiGiro;
      if (!scattiUsaBT && scattoCorrente == scattiTot && targetNext == scattiBasePos) {
        d = passiGiro - lround((double)(scattiTot - 1) * (double)passiGiro / (double)scattiTot);
      }
      preparaSegmento(+1, d);
      statoTesto = "Rotazione verso foto " + String(scattoCorrente) + "/" + String(scattiTot);
    } else if (mode == MODE_VIDEO) {
      if (videoStage == VID_COUNTDOWN) {
        if (videoUsaBT) {
          bool ok = scattaFotoBT();
          btRecAttivo   = ok;
          videoStage    = VID_LEAD_IN;
          inPausa       = true;
          pausaStartMs  = millis();
          pausaDurataMs = VIDEO_LEAD_MS;
          statoTesto    = ok ? "REC avviato! Partenza..." : "Video (BT offline) partenza...";
        } else {
          videoStage = VID_SPIN;
          preparaSegmento(videoDir, (long)videoGiri * passiGiro);
          statoTesto = "Video " + giriTxt(videoGiri) + " in corso...";
        }
      } else if (videoStage == VID_LEAD_IN) {
        videoStage = VID_SPIN;
        preparaSegmento(videoDir, (long)videoGiri * passiGiro);
        statoTesto = btRecAttivo
          ? ("REC Video " + giriTxt(videoGiri) + " in corso...")
          : ("Video " + giriTxt(videoGiri) + " in corso...");
      } else if (videoStage == VID_LEAD_OUT) {
        bool eraRec = btRecAttivo;
        stopTutto(eraRec ? "Video salvato! REC fermato." : "Video 360\xC2\xB0 completato!");
      }
    } else if (mode == MODE_PENDOLO) {
      if (pendoloStage == PEND_COUNTDOWN) {
        if (pendoloUsaBT) {
          bool ok = scattaFotoBT();
          btRecAttivo   = ok;
          pendoloStage  = PEND_LEAD_IN;
          inPausa       = true;
          pausaStartMs  = millis();
          pausaDurataMs = VIDEO_LEAD_MS;
          statoTesto    = ok ? "REC Pendolo avviato!" : "Pendolo (BT offline)...";
        } else {
          pendoloStage = PEND_RUN;
          avviaPrimoSegmentoPendolo();
        }
      } else if (pendoloStage == PEND_LEAD_IN) {
        pendoloStage = PEND_RUN;
        avviaPrimoSegmentoPendolo();
      } else if (pendoloStage == PEND_LEAD_OUT) {
        bool eraRec = btRecAttivo;
        stopTutto(eraRec
          ? ("Pendolo (" + cicliTxt(pendoloCicliTot) + "): REC salvato!")
          : ("Pendolo (" + cicliTxt(pendoloCicliTot) + ") completato!"));
      } else {
        prossimoPassoPendolo();
      }
    }
    return;
  }

  unsigned long now = micros();
  unsigned long waitUs = calcolaRitardoRampa();
  if (now - lastStepUs < waitUs) return;
  lastStepUs = now;

  int dMot = dirFisico(dirLogico);

  // Prima assorbe eventuale gioco d'inversione (backlash) senza spostare posPassi
  if (backlashRimasti > 0) {
    faiUnPassoFisico(dMot);
    backlashRimasti--;
    passiFattiSeg++;
    return;
  }

  if (mode == MODE_CONT) {
    faiUnPassoFisico(dMot);
    posPassi = normPos(posPassi + dirLogico);
    if (passiFattiSeg < RAMP_STEPS) passiFattiSeg++;
    return;
  }

  if (passiRimasti > 0) {
    faiUnPassoFisico(dMot);
    posPassi = normPos(posPassi + dirLogico);
    passiRimasti--;
    passiFattiSeg++;
    return;
  }

  // Fine segmento per MODE_STEPS, MODE_SCATTI, MODE_VIDEO, MODE_PENDOLO
  if (mode == MODE_STEPS) {
    stopTutto("Arrivato a " + String(posToDeg(posPassi), 1) + "\xC2\xB0");
  } else if (mode == MODE_SCATTI) {
    spegniMotore();
    salvaPosSeCambiata();
    if (scattoCorrente > scattiTot || (!scattiUsaBT && scattoCorrente >= scattiTot)) {
      stopTutto("Sequenza " + String(scattiTot) + " foto completata!");
    } else {
      inPausa       = true;
      scattoBTFatto = false;
      pausaStartMs  = millis();
      pausaDurataMs = scattiPausaFotoMs;
      statoTesto    = scattiUsaBT
        ? ("Stabilizzo per foto " + String(scattoCorrente) + "/" + String(scattiTot) + "...")
        : ("Pausa scatto " + String(scattoCorrente) + "/" + String(scattiTot));
    }
  } else if (mode == MODE_VIDEO) {
    spegniMotore();
    salvaPosSeCambiata();
    if (videoUsaBT && btRecAttivo) {
      videoStage    = VID_LEAD_OUT;
      inPausa       = true;
      pausaStartMs  = millis();
      pausaDurataMs = VIDEO_LEAD_MS;
      statoTesto    = "Fine giro: chiusura REC tra 1s...";
    } else {
      stopTutto("Video 360\xC2\xB0 completato!");
    }
  } else if (mode == MODE_PENDOLO) {
    if (pendoloStage == PEND_RETURN) {
      spegniMotore();
      salvaPosSeCambiata();
      if (pendoloUsaBT && btRecAttivo) {
        pendoloStage  = PEND_LEAD_OUT;
        inPausa       = true;
        pausaStartMs  = millis();
        pausaDurataMs = VIDEO_LEAD_MS;
        statoTesto    = "Su 0\xC2\xB0: chiusura REC tra 1s...";
      } else {
        stopTutto("Pendolo (" + cicliTxt(pendoloCicliTot) + ") completato!");
      }
    } else if (pendoloPausaMs > 0) {
      spegniMotore();
      inPausa       = true;
      pausaStartMs  = millis();
      pausaDurataMs = pendoloPausaMs;
      statoTesto    = (btRecAttivo ? "REC Pendolo " : "Pendolo ") + pendoloLabel() + " pausa";
    } else {
      prossimoPassoPendolo();
    }
  }
}

// ---------------------------------------------------------------------------
// INTERFACCIA WEB MOBILE (APP STUDIO 360° v3.2 — AMBRA + IT/EN + LANDSCAPE)
// ---------------------------------------------------------------------------
const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html><html lang="it"><head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<meta name="apple-mobile-web-app-title" content="Studio 360">
<meta name="theme-color" content="#0a0b0e">
<title>Studio 360&deg;</title>
<style>
  :root{--bg:#0a0b0e;--card:#13161c;--card2:#1b2029;--bdr:#262c38;--txt:#f8fafc;--mut:#8e99ad;--acc:#f59e0b;--atxt:#0b0c0f;--asoft:rgba(245,158,11,0.14);--ok:#10b981;--red:#ef4444}
  *{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
  body{font-family:system-ui,-apple-system,sans-serif;background:var(--bg);color:var(--txt);margin:0;padding:10px max(12px,env(safe-area-inset-right)) 24px max(12px,env(safe-area-inset-left));font-size:14px}
  .wrap{max-width:440px;margin:0 auto}
  .topbar{display:flex;align-items:center;justify-content:space-between;gap:8px;margin-bottom:10px;padding:0 2px}
  .brand{display:flex;align-items:center;gap:7px;font-weight:800;font-size:13px;letter-spacing:0.8px;text-transform:uppercase}
  .bdot{width:8px;height:8px;border-radius:50%;background:var(--acc);box-shadow:0 0 8px var(--acc)}
  .badges{display:flex;align-items:center;gap:5px;flex-wrap:wrap}
  .badge{display:inline-flex;align-items:center;gap:4px;padding:4px 8px;border-radius:999px;background:var(--card);border:1px solid var(--bdr);font-size:12px;font-weight:700;color:var(--mut)}
  .badge.ok{color:#34d399;border-color:rgba(16,185,129,0.35);background:rgba(16,185,129,0.10)}
  .badge.ap{color:#fbbf24;border-color:rgba(245,158,11,0.35);background:rgba(245,158,11,0.10)}
  .badge.rec{color:#fca5a5;border-color:rgba(239,68,68,0.5);background:rgba(239,68,68,0.16);animation:prec 1.1s infinite;display:none}
  .badge.lang{color:var(--txt);background:var(--card2);cursor:pointer}
  @keyframes prec{0%,100%{opacity:1}50%{opacity:0.45}}
  .dot{width:6px;height:6px;border-radius:50%;background:currentColor}
  .layout{display:grid;grid-template-columns:1fr;gap:10px;align-items:start}
  .col-l,.col-r{min-width:0}
  .hdr{display:flex;align-items:center;gap:14px;background:linear-gradient(180deg,var(--card) 0%,#101319 100%);border:1px solid var(--bdr);border-radius:18px;padding:12px 13px;margin-bottom:10px}
  .dial-box{position:relative;width:116px;height:116px;flex:0 0 116px}
  .dial-box svg{width:116px;height:116px;display:block}
  #ring{transform-origin:60px 60px;transition:transform 0.18s linear}
  .bglow{transition:stroke 0.25s}
  .hdr.moving .bglow{stroke:var(--acc)}
  .hdr-info{flex:1;min-width:0}
  .deg-row{display:flex;align-items:baseline}
  .deg{font-size:34px;font-weight:800;line-height:1;letter-spacing:-0.8px;font-variant-numeric:tabular-nums}
  .st{font-size:12px;color:var(--mut);margin:6px 0 10px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
  .hdr.moving .st{color:var(--acc)}
  .top-btns{display:grid;grid-template-columns:1.25fr 1fr;gap:7px}
  .spd-strip{background:var(--card);border:1px solid var(--bdr);border-radius:14px;padding:9px 12px}
  .spd-top{display:flex;align-items:center;justify-content:space-between;font-size:12px;margin-bottom:4px}
  .spd-top span{color:var(--mut);font-weight:700;text-transform:uppercase;letter-spacing:0.5px}
  .spd-top b{color:var(--acc);font-variant-numeric:tabular-nums}
  .wrap.in-cal .spd-strip{display:none}
  button{border:1px solid var(--bdr);border-radius:11px;padding:10px 8px;font-size:13px;font-weight:700;color:var(--txt);background:var(--card2);cursor:pointer;display:inline-flex;align-items:center;justify-content:center;gap:6px;transition:transform 0.08s}
  button:active{transform:scale(0.96)}
  button svg{width:15px;height:15px;flex:0 0 15px}
  .b-stop{background:#b91c1c;border-color:#dc2626;color:#fff}
  .hdr.moving .b-stop{background:#dc2626;box-shadow:0 0 14px rgba(239,68,68,0.4)}
  .b-acc{background:var(--acc);border-color:transparent;color:var(--atxt)}
  .b-ok{background:#059669;border-color:#10b981;color:#fff}
  .tabs{display:grid;grid-template-columns:1fr 1fr 1fr;gap:4px;background:var(--card);border:1px solid var(--bdr);padding:4px;border-radius:13px;margin-bottom:10px}
  .tab{background:transparent;border-color:transparent;color:var(--mut);padding:8px 4px;border-radius:9px;font-size:13px}
  .tab.on{background:var(--card2);border-color:var(--bdr);color:var(--acc)}
  .pane{display:none}
  .pane.on{display:block}
  .card{background:var(--card);border:1px solid var(--bdr);border-radius:15px;padding:12px;margin-bottom:10px}
  .lbl{font-size:12px;text-transform:uppercase;letter-spacing:0.55px;color:var(--mut);margin:0 0 10px;font-weight:700;display:flex;align-items:center;justify-content:space-between;gap:8px}
  .lbl .tacc{color:var(--acc);text-transform:none;letter-spacing:0;font-variant-numeric:tabular-nums}
  .g2{display:grid;grid-template-columns:1fr 1fr;gap:7px}
  .g3{display:grid;grid-template-columns:repeat(3,1fr);gap:7px}
  .g4{display:grid;grid-template-columns:repeat(4,1fr);gap:6px}
  .g5{display:grid;grid-template-columns:repeat(5,1fr);gap:6px}
  .full{width:100%}
  .mb8{margin-bottom:8px}
  .mb10{margin-bottom:10px}
  .pill{padding:8px 4px;font-size:12px;background:var(--card2);color:var(--mut)}
  .pill.sel{background:var(--asoft);border-color:var(--acc);color:var(--acc)}
  .row{display:flex;align-items:center;gap:8px}
  .rlbl{font-size:12px;color:var(--mut);flex:0 0 88px;font-weight:600}
  .rval{font-size:12px;font-weight:700;color:var(--txt);flex:0 0 40px;text-align:right;font-variant-numeric:tabular-nums}
  input[type=range]{-webkit-appearance:none;appearance:none;width:100%;height:5px;border-radius:99px;background:var(--card2);outline:none;margin:6px 0}
  input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;appearance:none;width:18px;height:18px;border-radius:50%;background:var(--acc);border:2px solid #0a0b0e;cursor:pointer}
  .sw-row{display:flex;align-items:center;justify-content:space-between;gap:10px;background:var(--card2);border:1px solid var(--bdr);padding:9px 11px;border-radius:11px;margin-bottom:10px;cursor:pointer}
  .sw-txt{font-size:13px;font-weight:700;line-height:1.25}
  .sw-sub{display:block;font-size:12px;font-weight:500;color:var(--mut);margin-top:2px}
  .sw{position:relative;width:42px;height:24px;flex:0 0 42px}
  .sw input{opacity:0;width:0;height:0;position:absolute}
  .sw-tr{position:absolute;inset:0;border-radius:99px;background:#333b4a;transition:background 0.2s}
  .sw-tr:after{content:"";position:absolute;top:3px;left:3px;width:18px;height:18px;border-radius:50%;background:#fff;transition:transform 0.2s}
  .sw input:checked+.sw-tr{background:var(--ok)}
  .sw input:checked+.sw-tr:after{transform:translateX(18px)}
  .hint{font-size:12px;color:var(--mut);line-height:1.4;margin-top:8px}
  .num{background:var(--card2);border:1px solid var(--bdr);color:var(--txt);border-radius:9px;padding:8px;font-size:14px;font-weight:700;width:92px;text-align:center;font-variant-numeric:tabular-nums}
  .inp{width:100%;background:var(--card2);border:1px solid var(--bdr);color:var(--txt);border-radius:10px;padding:9px 11px;font-size:13px;margin-bottom:8px}
  .nets{display:flex;flex-wrap:wrap;gap:6px;margin-bottom:8px}
  .net{padding:6px 10px;font-size:12px;border-radius:8px;background:var(--card2)}
  @media (min-width:600px) and (orientation:landscape),(min-width:720px){
    .wrap{max-width:860px}
    .layout{grid-template-columns:256px 1fr;gap:12px}
    .col-l{position:sticky;top:10px}
    .hdr{flex-direction:column;text-align:center;padding:13px 12px;gap:9px}
    .dial-box,.dial-box svg{width:138px;height:138px;flex:0 0 138px}
    .hdr-info{width:100%}
    .deg-row{justify-content:center}
    .deg{font-size:34px}
    .st{text-align:center;margin:4px 0 9px}
    .wrap.in-cal .spd-strip{display:block}
  }
  @media (min-width:600px) and (max-height:460px) and (orientation:landscape){
    .layout{grid-template-columns:224px 1fr;gap:10px}
    .topbar{margin-bottom:6px}
    .hdr{padding:8px 10px;gap:6px;margin-bottom:7px}
    .dial-box,.dial-box svg{width:100px;height:100px;flex:0 0 100px}
    .deg{font-size:26px}
    .st{margin:2px 0 6px}
    .top-btns button{padding:8px 6px;font-size:12px}
    .spd-strip{padding:7px 10px}
  }
</style></head><body>
<div class="wrap" id="wrap">
  <div class="topbar">
    <div class="brand"><span class="bdot"></span><span>STUDIO 360&deg;</span></div>
    <div class="badges">
      <span class="badge ok" id="wfBadge">
        <svg viewBox="0 0 24 24" width="12" height="12" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round"><path d="M5 12.55a11 11 0 0 1 14.08 0"/><path d="M8.53 16.11a6 6 0 0 1 6.95 0"/><circle cx="12" cy="19.5" r="1" fill="currentColor"/></svg>
        <span id="wfShort">Wi-Fi</span>
      </span>
      <span class="badge" id="btBadge"><span class="dot"></span><span id="btTxt">BT</span></span>
      <span class="badge rec" id="recBadge"><span class="dot"></span>REC</span>
      <button class="badge lang" id="langBtn" onclick="toggleLang()">IT</button>
    </div>
  </div>

  <div class="layout">
    <div class="col-l">
      <div class="hdr" id="hdrCard">
        <div class="dial-box">
          <svg viewBox="0 0 120 120">
            <circle class="bglow" cx="60" cy="60" r="55" fill="#0c0e13" stroke="#283040" stroke-width="2"/>
            <g id="ring"></g>
            <circle cx="60" cy="60" r="22" fill="#13161c" stroke="#283040" stroke-width="1.5"/>
            <circle cx="60" cy="60" r="4" fill="#283040"/>
            <polygon points="60,108 55,118 65,118" fill="#f59e0b"/>
          </svg>
        </div>
        <div class="hdr-info">
          <div class="deg-row"><div class="deg" id="degTxt">0.0&deg;</div></div>
          <div class="st" id="stTxt">Connessione...</div>
          <div class="top-btns">
            <button class="b-stop" onclick="api('/cmd?c=stop')"><svg viewBox="0 0 24 24" fill="currentColor"><rect x="6" y="6" width="12" height="12" rx="2"/></svg><span>STOP</span></button>
            <button onclick="api('/goto?a=0')"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><path d="M3 10.5L12 3l9 7.5"/><path d="M5 9.5V20h14V9.5"/></svg><span>0&deg;</span></button>
          </div>
        </div>
      </div>

      <div class="spd-strip" id="spdStrip">
        <div class="spd-top"><span data-i18n="speed">Velocit&agrave;</span><b id="spdLbl">75% (~23s / giro)</b></div>
        <input id="spdSl" type="range" min="1" max="100" value="75" oninput="updSpdTxt(this.value)" onchange="sendSpd(this.value)">
      </div>
    </div>

    <div class="col-r">
      <div class="tabs">
        <button class="tab on" onclick="openTab(0,this)" data-i18n="tab_man">Manuale</button>
        <button class="tab" onclick="openTab(1,this)" data-i18n="tab_studio">Studio</button>
        <button class="tab" onclick="openTab(2,this)" data-i18n="tab_cal">Calibra</button>
      </div>

      <div class="pane on" id="p0">
        <div class="card">
          <div class="lbl"><span data-i18n="rot_title">Rotazione</span><span>3:1 &middot; 72</span></div>
          <div class="g2 mb8">
            <button class="b-acc" onclick="api('/cmd?c=sx')"><svg viewBox="0 0 24 24" fill="currentColor"><polygon points="16,5 6,12 16,19"/></svg><span data-i18n="cont_ccw">Continuo SX</span></button>
            <button class="b-acc" onclick="api('/cmd?c=dx')"><span data-i18n="cont_cw">Continuo DX</span><svg viewBox="0 0 24 24" fill="currentColor"><polygon points="8,5 18,12 8,19"/></svg></button>
          </div>
          <div class="g3">
            <button onclick="api('/jog?d=-45')">-45&deg;</button>
            <button onclick="api('/jog?d=45')">+45&deg;</button>
            <button class="b-ok" onclick="api('/jog?d=360')" data-i18n="one_turn">1 Giro 360&deg;</button>
          </div>
        </div>

        <div class="card">
          <div class="lbl"><span data-i18n="goto_title">Vai all'angolo</span><b id="freeLbl" class="tacc">0&deg;</b></div>
          <div class="g4 mb10">
            <button onclick="api('/goto?a=0')">0&deg;</button>
            <button onclick="api('/goto?a=45')">45&deg;</button>
            <button onclick="api('/goto?a=90')">90&deg;</button>
            <button onclick="api('/goto?a=135')">135&deg;</button>
            <button onclick="api('/goto?a=180')">180&deg;</button>
            <button onclick="api('/goto?a=225')">225&deg;</button>
            <button onclick="api('/goto?a=270')">270&deg;</button>
            <button onclick="api('/goto?a=315')">315&deg;</button>
          </div>
          <div class="row">
            <input id="angSl" type="range" min="0" max="355" step="5" value="0" oninput="document.getElementById('freeLbl').innerText=this.value+'\u00B0'">
            <button class="b-acc" style="flex:0 0 68px" onclick="api('/goto?a='+document.getElementById('angSl').value)" data-i18n="go">Vai</button>
          </div>
        </div>
      </div>

      <div class="pane" id="p1">
        <div class="card">
          <div class="lbl"><span data-i18n="shots_title">Scatti 360&deg; (Step &amp; Pause)</span><b id="shotDurLbl" class="tacc">~50 s</b></div>
          <div class="g4 mb10" id="shotBtns">
            <button class="pill sel" onclick="selShot(8,this)">8 (45&deg;)</button>
            <button class="pill" onclick="selShot(12,this)">12 (30&deg;)</button>
            <button class="pill" onclick="selShot(24,this)">24 (15&deg;)</button>
            <button class="pill" onclick="selShot(36,this)">36 (10&deg;)</button>
          </div>
          <div class="row mb8">
            <span class="rlbl" data-i18n="pause_photo">Pausa foto</span>
            <input id="pausaSl" type="range" min="2" max="15" value="3" oninput="updAllDurs()">
            <span class="rval" id="pausaLbl">3 s</span>
          </div>
          <div class="row mb10">
            <span class="rlbl" data-i18n="start_delay">Avvio tra</span>
            <input id="delaySl" type="range" min="0" max="10" value="5" oninput="updAllDurs()">
            <span class="rval" id="delayLbl">5 s</span>
          </div>
          <label class="sw-row">
            <span class="sw-txt" data-i18n="bt_shutter">Scatto foto Bluetooth<span class="sw-sub" data-i18n="bt_shutter_sub">0,9 s fermo prima di ogni scatto</span></span>
            <span class="sw"><input id="btChk" type="checkbox" checked><span class="sw-tr"></span></span>
          </label>
          <div class="g2">
            <button onclick="api('/shutter')"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><path d="M23 19a2 2 0 0 1-2 2H3a2 2 0 0 1-2-2V8a2 2 0 0 1 2-2h4l2-3h6l2 3h4a2 2 0 0 1 2 2z"/><circle cx="12" cy="13" r="4"/></svg><span data-i18n="test_bt">Test BT</span></button>
            <button class="b-acc" onclick="avviaScatti()"><svg viewBox="0 0 24 24" fill="currentColor"><polygon points="6,4 20,12 6,20"/></svg><span data-i18n="start_360">Avvia 360&deg;</span></button>
          </div>
          <div class="hint" data-i18n="hint_bt">Associa una volta sola il Bluetooth <b>Piattaforma360 Cam</b>, apri Fotocamera e premi Avvia.</div>
        </div>

        <div class="card">
          <div class="lbl"><span data-i18n="video_title">Video 360&deg; / Scanner 3D</span><b id="vidDurLbl" class="tacc">~23 s</b></div>
          <div class="g3 mb8" id="vidGiriBtns">
            <button class="pill sel" onclick="selVidGiri(1,this)" data-i18n="t1">1 giro</button>
            <button class="pill" onclick="selVidGiri(2,this)" data-i18n="t2">2 giri</button>
            <button class="pill" onclick="selVidGiri(3,this)" data-i18n="t3">3 giri</button>
          </div>
          <div class="g2 mb10" id="vidDirBtns">
            <button class="pill" onclick="selVidDir(-1,this)" data-i18n="dir_ccw">&#9664; Senso SX</button>
            <button class="pill sel" onclick="selVidDir(1,this)" data-i18n="dir_cw">Senso DX &#9654;</button>
          </div>
          <div class="row mb10">
            <span class="rlbl" data-i18n="start_delay">Avvio tra</span>
            <input id="vDelaySl" type="range" min="0" max="10" value="5" oninput="updAllDurs()">
            <span class="rval" id="vDelayLbl">5 s</span>
          </div>
          <label class="sw-row">
            <span class="sw-txt" data-i18n="bt_rec">Avvia / Ferma REC Bluetooth<span class="sw-sub" data-i18n="bt_rec_sub">1 s fermo inizio e fine &middot; OFF per scanner 3D</span></span>
            <span class="sw"><input id="vBtChk" type="checkbox" checked><span class="sw-tr"></span></span>
          </label>
          <button class="b-acc full" onclick="avviaVideo()"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><polygon points="23 7 16 12 23 17 23 7"/><rect x="1" y="5" width="15" height="14" rx="2"/></svg><span data-i18n="start_video">Avvia Video 360&deg;</span></button>
        </div>

        <div class="card">
          <div class="lbl"><span data-i18n="pend_title">Pendolo Showcase (su 0&deg;)</span><b id="pendDurLbl" class="tacc">~24 s</b></div>
          <div class="g4 mb8" id="pendBtns">
            <button class="pill" onclick="selPend(30,this)">&plusmn;30&deg;</button>
            <button class="pill sel" onclick="selPend(45,this)">&plusmn;45&deg;</button>
            <button class="pill" onclick="selPend(60,this)">&plusmn;60&deg;</button>
            <button class="pill" onclick="selPend(90,this)">&plusmn;90&deg;</button>
          </div>
          <div class="row mb8"><span class="rlbl" style="flex:0 0 auto" data-i18n="pend_cycles">Cicli completi (0&rarr;+A&rarr;-A&rarr;0)</span></div>
          <div class="g5 mb10" id="pendCycBtns">
            <button class="pill" onclick="selPendCyc(1,this)">1</button>
            <button class="pill sel" onclick="selPendCyc(2,this)">2</button>
            <button class="pill" onclick="selPendCyc(3,this)">3</button>
            <button class="pill" onclick="selPendCyc(5,this)">5</button>
            <button class="pill" onclick="selPendCyc(0,this)">&infin;</button>
          </div>
          <div class="row mb8">
            <span class="rlbl" data-i18n="edge_pause">Pausa bordi</span>
            <input id="pPausaSl" type="range" min="0" max="30" step="5" value="5" oninput="updAllDurs()">
            <span class="rval" id="pPausaLbl">0.5 s</span>
          </div>
          <div class="row mb10">
            <span class="rlbl" data-i18n="start_delay">Avvio tra</span>
            <input id="pDelaySl" type="range" min="0" max="10" value="5" oninput="updAllDurs()">
            <span class="rval" id="pDelayLbl">5 s</span>
          </div>
          <label class="sw-row">
            <span class="sw-txt" data-i18n="bt_rec">Avvia / Ferma REC Bluetooth<span class="sw-sub" data-i18n="pend_bt_sub">Chiude REC da solo a fine cicli su 0&deg;</span></span>
            <span class="sw"><input id="pBtChk" type="checkbox" checked><span class="sw-tr"></span></span>
          </label>
          <button class="b-acc full" onclick="avviaPendolo()"><svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"><polyline points="17 1 21 5 17 9"/><path d="M3 11V9a4 4 0 0 1 4-4h14"/><polyline points="7 23 3 19 7 15"/><path d="M21 13v2a4 4 0 0 1-4 4H3"/></svg><span data-i18n="start_pend">Avvia Pendolo</span></button>
        </div>
      </div>

      <div class="pane" id="p2">
        <div class="card">
          <div class="lbl"><span data-i18n="cal1">1. Allinea tacca 0&deg; alla freccia</span></div>
          <div class="g4 mb8">
            <button onclick="api('/jog?d=-15')">-15&deg;</button>
            <button onclick="api('/jog?d=-5')">-5&deg;</button>
            <button onclick="api('/jog?d=-1')">-1&deg;</button>
            <button onclick="api('/jog?d=-0.2')">-0.2&deg;</button>
          </div>
          <div class="g4 mb10">
            <button onclick="api('/jog?d=0.2')">+0.2&deg;</button>
            <button onclick="api('/jog?d=1')">+1&deg;</button>
            <button onclick="api('/jog?d=5')">+5&deg;</button>
            <button onclick="api('/jog?d=15')">+15&deg;</button>
          </div>
          <button class="b-ok full" onclick="api('/setzero')" data-i18n="set_zero">&#10003; Imposta posizione attuale come 0&deg;</button>
        </div>

        <div class="card">
          <div class="lbl"><span data-i18n="cal2">2. Senso ghiera (0 &rarr; 45 &rarr; 90)</span><b id="invLbl" class="tacc">Normale</b></div>
          <div class="g2">
            <button onclick="api('/jog?d=45')" data-i18n="try45">Prova +45&deg;</button>
            <button onclick="toggleInv()" data-i18n="invert">&#8644; Inverti senso</button>
          </div>
        </div>

        <div class="card">
          <div class="lbl"><span data-i18n="cal3">3. Precisione 360&deg; e gioco</span></div>
          <div class="g2 mb10">
            <button onclick="api('/jog?d=360')" data-i18n="test1">Test 1 giro</button>
            <button onclick="api('/jog?d=1080')" data-i18n="test3">Test 3 giri</button>
          </div>
          <div class="row mb8">
            <span style="font-size:12px;color:var(--mut);flex:1" data-i18n="steps_rev">Passi / 360&deg;</span>
            <button style="padding:7px 10px" onclick="adjSteps(-10)">-10</button>
            <input id="pGiroIn" class="num" type="number" min="8000" max="16000" value="12287">
            <button style="padding:7px 10px" onclick="adjSteps(10)">+10</button>
          </div>
          <div class="row mb10">
            <span style="font-size:12px;color:var(--mut);flex:1" data-i18n="backlash">Gioco inversione</span>
            <input id="bklIn" class="num" type="number" min="0" max="200" value="0">
          </div>
          <div class="g2">
            <button onclick="document.getElementById('pGiroIn').value=12287">Default 12287</button>
            <button class="b-ok" onclick="salvaCal()" data-i18n="save_esp">Salva in ESP32</button>
          </div>
          <div class="hint" data-i18n="hint_cal">Dopo 1 giro: se si ferma prima dello 0 aumenta i passi; se va oltre diminuiscili (~34 passi = 1&deg;).</div>
        </div>

        <div class="card">
          <div class="lbl"><span data-i18n="cal4">4. Wi-Fi di casa (2.4 GHz)</span><b id="wifiLbl" class="tacc">...</b></div>
          <button class="full mb8" onclick="scanWifi()" data-i18n="scan_wifi">Cerca reti Wi-Fi 2.4 GHz</button>
          <div class="nets" id="netList"></div>
          <input id="wSsid" class="inp" type="text" placeholder="Nome rete Wi-Fi (2.4 GHz)">
          <input id="wPass" class="inp" type="password" placeholder="Password Wi-Fi">
          <div class="g2">
            <button class="b-ok" onclick="salvaWifi()" data-i18n="conn_save">Connetti e Salva</button>
            <button class="b-stop" onclick="dimenticaWifi()" data-i18n="forget_wifi">Dimentica</button>
          </div>
          <div class="hint" id="wifiMsg" data-i18n="hint_wifi">Collegandola al Wi-Fi di casa la apri da http://piattaforma360.local (o IP locale). Fuori casa riapre l'hotspot Piattaforma360.</div>
        </div>
      </div>
    </div>
  </div>
</div>

<script>
const TR={
  it:{
    tab_man:"Manuale",tab_studio:"Studio",tab_cal:"Calibra",
    speed:"Velocit\u00E0",rot_title:"Rotazione",cont_ccw:"Continuo SX",cont_cw:"Continuo DX",
    one_turn:"1 Giro 360\u00B0",goto_title:"Vai all'angolo",go:"Vai",
    shots_title:"Scatti 360\u00B0 (Step & Pause)",pause_photo:"Pausa foto",start_delay:"Avvio tra",
    bt_shutter:"Scatto foto Bluetooth",bt_shutter_sub:"0,9 s fermo prima di ogni scatto",
    test_bt:"Test BT",start_360:"Avvia 360\u00B0",hint_bt:"Associa una volta sola Piattaforma360 Cam, apri Fotocamera e premi Avvia.",
    video_title:"Video 360\u00B0 / Scanner 3D",t1:"1 giro",t2:"2 giri",t3:"3 giri",
    dir_ccw:"\u25C0 Senso SX",dir_cw:"Senso DX \u25B6",
    bt_rec:"Avvia / Ferma REC Bluetooth",bt_rec_sub:"1 s fermo inizio e fine \u00B7 OFF per scanner 3D",
    start_video:"Avvia Video 360\u00B0",
    pend_title:"Pendolo Showcase (su 0\u00B0)",pend_cycles:"Cicli completi (0\u2192+A\u2192-A\u21920)",
    edge_pause:"Pausa bordi",pend_bt_sub:"Chiude REC da solo a fine cicli su 0\u00B0",
    start_pend:"Avvia Pendolo",
    cal1:"1. Allinea tacca 0\u00B0 alla freccia",set_zero:"\u2713 Imposta posizione attuale come 0\u00B0",
    cal2:"2. Senso ghiera (0 \u2192 45 \u2192 90)",try45:"Prova +45\u00B0",invert:"\u21C4 Inverti senso",
    cal3:"3. Precisione 360\u00B0 e gioco",test1:"Test 1 giro",test3:"Test 3 giri",
    steps_rev:"Passi / 360\u00B0",backlash:"Gioco inversione",save_esp:"Salva in ESP32",
    hint_cal:"Dopo 1 giro: se si ferma prima dello 0 aumenta i passi; se va oltre diminuiscili (~34 passi = 1\u00B0).",
    cal4:"4. Wi-Fi di casa (2.4 GHz)",scan_wifi:"Cerca reti Wi-Fi 2.4 GHz",
    conn_save:"Connetti e Salva",forget_wifi:"Dimentica",
    hint_wifi:"Collegandola al Wi-Fi di casa la apri da http://piattaforma360.local (o IP locale). Fuori casa riapre l'hotspot Piattaforma360.",
    turn_s:"giro",turns_s:"giri",cyc_s:"ciclo",cycs_s:"cicli",inf_s:"\u221E continuo",
    norm:"Normale",inv:"Invertito",scan_ing:"Scansione in corso...",scan_none:"Nessuna rete 2.4 GHz trovata",
    ssid_req:"Inserisci il nome della rete Wi-Fi.",wifi_try:"Connessione al Wi-Fi di casa (~8s)...",
    wifi_reb:"Riavvio in corso: ricollegati al Wi-Fi di casa e apri http://piattaforma360.local",
    ph_ssid:"Nome rete Wi-Fi (2.4 GHz)",ph_pass:"Password Wi-Fi"
  },
  en:{
    tab_man:"Manual",tab_studio:"Studio",tab_cal:"Setup",
    speed:"Speed",rot_title:"Rotation",cont_ccw:"Spin CCW",cont_cw:"Spin CW",
    one_turn:"1 Turn 360\u00B0",goto_title:"Go to Angle",go:"Go",
    shots_title:"360\u00B0 Photo Sequence",pause_photo:"Photo pause",start_delay:"Start delay",
    bt_shutter:"Bluetooth Auto Shutter",bt_shutter_sub:"0.9 s settle before each shot",
    test_bt:"Test BT",start_360:"Start 360\u00B0",hint_bt:"Pair Piattaforma360 Cam once, open Camera and tap Start.",
    video_title:"360\u00B0 Video / 3D Scanner",t1:"1 turn",t2:"2 turns",t3:"3 turns",
    dir_ccw:"\u25C0 CCW",dir_cw:"CW \u25B6",
    bt_rec:"Bluetooth Auto Start/Stop REC",bt_rec_sub:"1 s hold start & end \u00B7 OFF for 3D scanner",
    start_video:"Start 360\u00B0 Video",
    pend_title:"Pendulum Showcase (0\u00B0 center)",pend_cycles:"Full cycles (0\u2192+A\u2192-A\u21920)",
    edge_pause:"Edge pause",pend_bt_sub:"Auto-returns to 0\u00B0 & stops REC",
    start_pend:"Start Pendulum",
    cal1:"1. Align physical 0\u00B0 to arrow",set_zero:"\u2713 Set current position as 0\u00B0",
    cal2:"2. Dial direction (0 \u2192 45 \u2192 90)",try45:"Test +45\u00B0",invert:"\u21C4 Invert dir",
    cal3:"3. 360\u00B0 accuracy & backlash",test1:"Test 1 turn",test3:"Test 3 turns",
    steps_rev:"Steps / 360\u00B0",backlash:"Backlash steps",save_esp:"Save to ESP32",
    hint_cal:"After 1 turn: if short of 0\u00B0 increase steps; if past 0\u00B0 decrease steps (~34 steps = 1\u00B0).",
    cal4:"4. Home Wi-Fi (2.4 GHz)",scan_wifi:"Scan 2.4 GHz Wi-Fi",
    conn_save:"Connect & Save",forget_wifi:"Forget",
    hint_wifi:"Connect to home Wi-Fi to access http://piattaforma360.local (or local IP). Away from home it reopens hotspot Piattaforma360.",
    turn_s:"turn",turns_s:"turns",cyc_s:"cycle",cycs_s:"cycles",inf_s:"\u221E loop",
    norm:"Normal",inv:"Inverted",scan_ing:"Scanning...",scan_none:"No 2.4 GHz networks found",
    ssid_req:"Enter a Wi-Fi network name.",wifi_try:"Connecting to home Wi-Fi (~8s)...",
    wifi_reb:"Rebooting: reconnect to home Wi-Fi and open http://piattaforma360.local",
    ph_ssid:"Wi-Fi SSID (2.4 GHz)",ph_pass:"Wi-Fi Password"
  }
};

let lang='it';
try{const s=localStorage.getItem('p360_lang');if(s==='en'||s==='it')lang=s;}catch(e){}
let curPassiGiro=12287,selShots=8,selVGiri=1,selVDir=1,selPendDeg=45,selPendCycVal=2;
let calLoaded=false,dialAngle=0,dialInit=false,lastInv=false,lastRawSt='Connessione...';
let pollTimer=null,pollBusy=false;

function L(k){return TR[lang][k]||k;}
function trSt(s){
  if(lang!=='en'||!s)return s;
  const r=[
    [/^Connessione\.\.\.$/,'Connecting...'],
    [/^Pronto$/,'Ready'],
    [/^Fermo \(motore spento\)$/,'Stopped (motor off)'],
    [/^Fermo \(REC salvato!\)$/,'Stopped (REC saved!)'],
    [/^Continuo DX$/,'Spin CW'],
    [/^Continuo SX$/,'Spin CCW'],
    [/^Spostamento (.+)$/,'Moving $1'],
    [/^Vado a (.+)$/,'Moving to $1'],
    [/^Arrivato a (.+)$/,'Reached $1'],
    [/^Gia' a (.+)$/,'Already at $1'],
    [/^0\u00B0 impostato e salvato!$/,'0\u00B0 set & saved!'],
    [/^Velocita' aggiornata$/,'Speed updated'],
    [/^Avvio foto 360\u00B0 tra (\d+)s \(apri Fotocamera!\)$/,'360\u00B0 photos in $1s (open Camera!)'],
    [/^Scatto (\d+\/\d+) \(pausa (\d+)s\)$/,'Shot $1 ($2s pause)'],
    [/^Scatto (\d+\/\d+) \(BT offline\)$/,'Shot $1 (BT offline)'],
    [/^Foto (\d+\/\d+) scattata!$/,'Photo $1 taken!'],
    [/^Pausa (\d+\/\d+) \(BT non connesso\)$/,'Pause $1 (BT offline)'],
    [/^Pausa scatto (\d+\/\d+)$/,'Shot $1 pause'],
    [/^Stabilizzo per foto (\d+\/\d+)\.\.\.$/,'Settling for photo $1...'],
    [/^Rotazione verso foto (\d+\/\d+)$/,'Moving to photo $1'],
    [/^Rientro a 0\u00B0\.\.\.$/,'Returning to 0\u00B0...'],
    [/^Sequenza (\d+) foto completata!$/,'$1-photo sequence done!'],
    [/^Scatto foto Bluetooth inviato!$/,'Bluetooth shutter sent!'],
    [/^Bluetooth non connesso:.*$/,'BT not connected: pair Piattaforma360 Cam!'],
    [/^Video 1 giro tra (\d+)s \(apri Video!\)$/,'Video (1 turn) in $1s (open Video!)'],
    [/^Video (\d+) giri tra (\d+)s \(apri Video!\)$/,'Video ($1 turns) in $2s (open Video!)'],
    [/^Rotazione 1 giro tra (\d+)s\.\.\.$/,'Spin (1 turn) in $1s...'],
    [/^Rotazione (\d+) giri tra (\d+)s\.\.\.$/,'Spin ($1 turns) in $2s...'],
    [/^REC avviato! Partenza\.\.\.$/,'REC started! Starting...'],
    [/^Video \(BT offline\) partenza\.\.\.$/,'Video (BT offline) starting...'],
    [/^(REC )?Video 1 giro in corso\.\.\.$/,'$1Video (1 turn) running...'],
    [/^(REC )?Video (\d+) giri in corso\.\.\.$/,'$1Video ($2 turns) running...'],
    [/^Fine giro: chiusura REC tra 1s\.\.\.$/,'Turn done: stopping REC in 1s...'],
    [/^Video salvato! REC fermato\.$/,'Video saved! REC stopped.'],
    [/^Video 360\u00B0 completato!$/,'360\u00B0 video complete!'],
    [/^Pendolo REC tra (\d+)s \(apri Video!\)$/,'Pendulum REC in $1s (open Video!)'],
    [/^Pendolo tra (\d+)s\.\.\.$/,'Pendulum in $1s...'],
    [/^REC Pendolo avviato!$/,'REC Pendulum started!'],
    [/^Pendolo \(BT offline\)\.\.\.$/,'Pendulum (BT offline)...'],
    [/^Pendolo \(1 ciclo\): REC salvato!$/,'Pendulum (1 cycle): REC saved!'],
    [/^Pendolo \((\d+) cicli\): REC salvato!$/,'Pendulum ($1 cycles): REC saved!'],
    [/^Pendolo \(1 ciclo\) completato!$/,'Pendulum (1 cycle) complete!'],
    [/^Pendolo \((\d+) cicli\) completato!$/,'Pendulum ($1 cycles) complete!'],
    [/^(REC )?Pendolo: rientro 0\u00B0\.\.\.$/,'$1Pendulum: returning to 0\u00B0...'],
    [/^(?:Su 0\u00B0|Fine cicli): chiusura REC tra 1s\.\.\.$/,'At 0\u00B0: stopping REC in 1s...'],
    [/^(REC )?Pendolo (.+) pausa$/,'$1Pendulum $2 pause'],
    [/^(REC )?Pendolo (.+)$/,'$1Pendulum $2'],
    [/^Senso: Invertito \(salvato\)$/,'Dir: Inverted (saved)'],
    [/^Senso: Normale \(salvato\)$/,'Dir: Normal (saved)'],
    [/^Salvato \((\d+) passi, gioco (\d+)\)$/,'Saved ($1 steps, backlash $2)'],
    [/^Scansione Wi-Fi\.\.\.$/,'Scanning Wi-Fi...'],
    [/^Prova connessione Wi-Fi\.\.\.$/,'Testing Wi-Fi...'],
    [/^Wi-Fi casa rimosso$/,'Home Wi-Fi cleared']
  ];
  for(const [rx,rep] of r){if(rx.test(s))return s.replace(rx,rep);}
  return s;
}
function applyLang(){
  document.querySelectorAll('[data-i18n]').forEach(el=>{
    const k=el.getAttribute('data-i18n');
    const sub=el.querySelector('.sw-sub');
    if(sub){el.childNodes[0].textContent=L(k)+' ';sub.textContent=L(sub.getAttribute('data-i18n'));}
    else el.textContent=L(k);
  });
  document.getElementById('langBtn').textContent=lang.toUpperCase();
  document.getElementById('wSsid').placeholder=L('ph_ssid');
  document.getElementById('wPass').placeholder=L('ph_pass');
  document.getElementById('invLbl').textContent=lastInv?L('inv'):L('norm');
  document.getElementById('stTxt').innerText=trSt(lastRawSt);
  updSpdTxt(document.getElementById('spdSl').value);
}
function toggleLang(){
  lang=(lang==='it')?'en':'it';
  try{localStorage.setItem('p360_lang',lang);}catch(e){}
  applyLang();
}

(function buildDial(){
  const g=document.getElementById('ring');
  let h='';
  for(let d=0;d<360;d+=5){
    const a=(90+d)*Math.PI/180;
    const isMaj=(d%45===0),isMed=(!isMaj&&d%15===0);
    const rOut=52,rIn=isMaj?42.5:(isMed?45.5:48.5);
    const x1=(60+rOut*Math.cos(a)).toFixed(1),y1=(60+rOut*Math.sin(a)).toFixed(1);
    const x2=(60+rIn*Math.cos(a)).toFixed(1),y2=(60+rIn*Math.sin(a)).toFixed(1);
    const col=isMaj?'#f8fafc':(isMed?'#8e99ad':'#3d4657');
    const sw=isMaj?2.2:(isMed?1.4:0.9);
    h+=`<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="${col}" stroke-width="${sw}"/>`;
    if(isMaj){
      const rt=33.5,xt=(60+rt*Math.cos(a)).toFixed(1),yt=(60+rt*Math.sin(a)+3.2).toFixed(1);
      h+=`<text x="${xt}" y="${yt}" text-anchor="middle" fill="#cbd5e1" font-size="8.5" font-weight="700">${d}</text>`;
    }
  }
  g.innerHTML=h;
})();

function openTab(idx,btn){
  document.querySelectorAll('.pane').forEach((p,i)=>p.classList.toggle('on',i===idx));
  document.querySelectorAll('.tab').forEach(b=>b.classList.remove('on'));
  btn.classList.add('on');
  document.getElementById('wrap').classList.toggle('in-cal',idx===2);
}

function valToUs(p){return Math.round(5000-(p-1)*(4100/99));}
function usToVal(u){return Math.max(1,Math.min(100,Math.round(1+(5000-u)*99/4100)));}
function secPerRev(p){
  const pct=(p!==undefined)?parseInt(p):parseInt(document.getElementById('spdSl').value||'75');
  return (curPassiGiro*valToUs(pct))/1000000;
}
function updSpdTxt(p){
  const spr=Math.round(secPerRev(p));
  document.getElementById('spdLbl').innerText=p+'% (~'+spr+'s / '+L('turn_s')+')';
  updAllDurs(p);
}
function updAllDurs(p){
  const spr=secPerRev(p);
  const ps=parseInt(document.getElementById('pausaSl').value);
  const sd=parseInt(document.getElementById('delaySl').value);
  document.getElementById('pausaLbl').innerText=ps+' s';
  document.getElementById('delayLbl').innerText=sd+' s';
  document.getElementById('shotDurLbl').innerText='~'+Math.round(spr+selShots*ps)+' s';

  const vd=parseInt(document.getElementById('vDelaySl').value);
  document.getElementById('vDelayLbl').innerText=vd+' s';
  document.getElementById('vidDurLbl').innerText='~'+Math.round(spr*selVGiri)+' s \u00B7 '+selVGiri+' '+(selVGiri===1?L('turn_s'):L('turns_s'));

  const pp=parseInt(document.getElementById('pPausaSl').value)/10;
  const pd=parseInt(document.getElementById('pDelaySl').value);
  document.getElementById('pPausaLbl').innerText=pp.toFixed(1)+' s';
  document.getElementById('pDelayLbl').innerText=pd+' s';
  if(selPendCycVal===0){
    document.getElementById('pendDurLbl').innerText=L('inf_s');
  }else{
    const pSec=Math.round(((selPendCycVal*4*selPendDeg)/360)*spr+selPendCycVal*2*pp);
    document.getElementById('pendDurLbl').innerText='~'+pSec+' s \u00B7 '+selPendCycVal+' '+(selPendCycVal===1?L('cyc_s'):L('cycs_s'));
  }
}
function sendSpd(p){updSpdTxt(p);api('/spd?v='+valToUs(p));}

function selShot(n,b){selShots=n;document.querySelectorAll('#shotBtns button').forEach(x=>x.classList.remove('sel'));b.classList.add('sel');updAllDurs();}
function avviaScatti(){
  const ps=document.getElementById('pausaSl').value,bt=document.getElementById('btChk').checked?1:0,dl=document.getElementById('delaySl').value;
  api('/scatti?n='+selShots+'&p='+ps+'&bt='+bt+'&dl='+dl);
}
function selVidGiri(g,b){selVGiri=g;document.querySelectorAll('#vidGiriBtns button').forEach(x=>x.classList.remove('sel'));b.classList.add('sel');updAllDurs();}
function selVidDir(d,b){selVDir=d;document.querySelectorAll('#vidDirBtns button').forEach(x=>x.classList.remove('sel'));b.classList.add('sel');}
function avviaVideo(){
  const bt=document.getElementById('vBtChk').checked?1:0,dl=document.getElementById('vDelaySl').value;
  api('/video?g='+selVGiri+'&dir='+selVDir+'&bt='+bt+'&dl='+dl);
}
function selPend(a,b){selPendDeg=a;document.querySelectorAll('#pendBtns button').forEach(x=>x.classList.remove('sel'));b.classList.add('sel');updAllDurs();}
function selPendCyc(c,b){selPendCycVal=c;document.querySelectorAll('#pendCycBtns button').forEach(x=>x.classList.remove('sel'));b.classList.add('sel');updAllDurs();}
function avviaPendolo(){
  const pms=document.getElementById('pPausaSl').value*100,bt=document.getElementById('pBtChk').checked?1:0,dl=document.getElementById('pDelaySl').value;
  api('/pendolo?a='+selPendDeg+'&c='+selPendCycVal+'&p='+pms+'&bt='+bt+'&dl='+dl);
}

function adjSteps(d){const e=document.getElementById('pGiroIn');e.value=Math.max(8000,Math.min(16000,(parseInt(e.value)||12287)+d));}
function toggleInv(){api('/invert');}
function salvaCal(){
  const pg=parseInt(document.getElementById('pGiroIn').value)||12287,bk=parseInt(document.getElementById('bklIn').value)||0;
  api('/savecal?pg='+pg+'&bk='+bk);
}
function scanWifi(){
  const box=document.getElementById('netList');
  box.innerHTML='<span style="font-size:12px;color:#8e99ad">'+L('scan_ing')+'</span>';
  fetch('/scan').then(r=>r.json()).then(arr=>{
    if(!arr.length){box.innerHTML='<span style="font-size:12px;color:#8e99ad">'+L('scan_none')+'</span>';return;}
    box.innerHTML=arr.map(n=>`<button class="net" onclick="document.getElementById('wSsid').value=this.dataset.s" data-s="${n.replace(/"/g,'&quot;')}">${n}</button>`).join('');
  }).catch(()=>{box.innerHTML='';});
}
function salvaWifi(){
  const s=document.getElementById('wSsid').value.trim(),p=document.getElementById('wPass').value;
  if(!s){document.getElementById('wifiMsg').innerText=L('ssid_req');return;}
  document.getElementById('wifiMsg').innerText=L('wifi_try');
  fetch('/savewifi',{method:'POST',body:new URLSearchParams({s:s,p:p})}).then(r=>r.text()).then(t=>{
    document.getElementById('wifiMsg').innerHTML='<b>'+t+'</b>';
  }).catch(()=>{document.getElementById('wifiMsg').innerText=L('wifi_reb');});
}
function dimenticaWifi(){
  fetch('/clearwifi').then(r=>r.text()).then(t=>{document.getElementById('wifiMsg').innerText=t;}).catch(()=>{});
}

function schedulePoll(ms){if(pollTimer)clearTimeout(pollTimer);pollTimer=setTimeout(poll,ms);}
function api(url){
  fetch(url).then(r=>r.text()).then(t=>{lastRawSt=t;document.getElementById('stTxt').innerText=trSt(t);schedulePoll(180);}).catch(()=>{});
}
function poll(){
  if(pollBusy)return;
  pollBusy=true;
  const ctrl=(typeof AbortController!=='undefined')?new AbortController():null;
  const tm=ctrl?setTimeout(()=>ctrl.abort(),3000):null;
  fetch('/status',ctrl?{signal:ctrl.signal}:{}).then(r=>r.json()).then(d=>{
    if(tm)clearTimeout(tm);
    curPassiGiro=d.pg;
    document.getElementById('degTxt').innerText=d.deg.toFixed(1)+'\u00B0';
    lastRawSt=d.st;
    document.getElementById('stTxt').innerText=trSt(d.st);
    document.getElementById('hdrCard').classList.toggle('moving',d.m!==0);
    const targetRot=-d.deg;
    if(!dialInit){dialAngle=targetRot;dialInit=true;}
    else{const diff=(((targetRot-dialAngle)%360)+540)%360-180;dialAngle+=diff;}
    document.getElementById('ring').style.transform='rotate('+dialAngle.toFixed(2)+'deg)';
    lastInv=!!d.inv;
    document.getElementById('invLbl').innerText=lastInv?L('inv'):L('norm');
    if(d.wf){
      document.getElementById('wifiLbl').innerText=d.wf;
      const isAp=d.wf.indexOf('Hotspot')===0;
      const wb=document.getElementById('wfBadge');
      wb.className='badge '+(isAp?'ap':'ok');
      document.getElementById('wfShort').innerText=isAp?'AP':'Wi-Fi';
    }
    const bb=document.getElementById('btBadge');
    bb.className='badge'+(d.bt?' ok':'');
    document.getElementById('btTxt').innerText=d.bt?'BT':'BT off';
    document.getElementById('recBadge').style.display=d.rec?'inline-flex':'none';
    if(!calLoaded){
      document.getElementById('pGiroIn').value=d.pg;
      document.getElementById('bklIn').value=d.bk;
      if(d.ws)document.getElementById('wSsid').value=d.ws;
      const pct=usToVal(d.spd);
      document.getElementById('spdSl').value=pct;
      updSpdTxt(pct);
      calLoaded=true;
    }
    pollBusy=false;
    schedulePoll(d.m?500:1300);
  }).catch(()=>{
    if(tm)clearTimeout(tm);
    pollBusy=false;
    schedulePoll(1500);
  });
}

applyLang();
poll();
</script></body></html>
)rawliteral";

// ---------------------------------------------------------------------------
// ENDPOINT HTTP
// ---------------------------------------------------------------------------
void handleStatus() {
  String st = statoTesto; st.replace("\"", "'");
  String wf = wifiInfo;   wf.replace("\"", "'");
  String ws = wifiSsid;   ws.replace("\"", "'");
  char buf[384];
  snprintf(buf, sizeof(buf),
    "{\"deg\":%.2f,\"pg\":%ld,\"bk\":%d,\"inv\":%s,\"spd\":%d,\"m\":%d,\"wf\":\"%s\",\"ws\":\"%s\",\"bt\":%s,\"rec\":%s,\"st\":\"%s\"}",
    posToDeg(posPassi), passiGiro, backlashPassi,
    invertiDir ? "true" : "false", ritardoUs, (int)mode,
    wf.c_str(), ws.c_str(),
    bleConnected ? "true" : "false",
    btRecAttivo ? "true" : "false",
    st.c_str());
  server.send(200, "application/json", buf);
}

void handleCmd() {
  String c = server.arg("c");
  if (c == "stop") {
    stopTutto("Fermo (motore spento)");
    server.send(200, "text/plain", statoTesto);
  } else if (c == "dx") {
    fermaRecBTSeAttivo();
    preparaSegmento(+1, 0);
    mode = MODE_CONT;
    statoTesto = "Continuo DX";
    server.send(200, "text/plain", statoTesto);
  } else if (c == "sx") {
    fermaRecBTSeAttivo();
    preparaSegmento(-1, 0);
    mode = MODE_CONT;
    statoTesto = "Continuo SX";
    server.send(200, "text/plain", statoTesto);
  } else {
    server.send(400, "text/plain", "Comando sconosciuto");
  }
}

void handleJog() {
  float d = server.arg("d").toFloat();
  if (fabs(d) < 0.05f || fabs(d) > 3600.0f) {
    server.send(400, "text/plain", "Valore non valido");
    return;
  }
  fermaRecBTSeAttivo();
  String sgn = (d > 0) ? "+" : "";
  avviaSpostamentoRelativo(d, "Spostamento " + sgn + String(d, (fabs(d) < 1.0f) ? 1 : 0) + "\xC2\xB0");
  server.send(200, "text/plain", statoTesto);
}

void handleGoto() {
  float a = server.arg("a").toFloat();
  while (a < 0.0f) a += 360.0f;
  while (a >= 360.0f) a -= 360.0f;
  fermaRecBTSeAttivo();
  avviaVaiAngolo(a, "Vado a " + String(a, 0) + "\xC2\xB0");
  server.send(200, "text/plain", statoTesto);
}

void handleSetZero() {
  posPassi = 0;
  stopTutto("0\xC2\xB0 impostato e salvato!");
  server.send(200, "text/plain", statoTesto);
}

void handleSpd() {
  int v = server.arg("v").toInt();
  if (v >= 900 && v <= 5500) {
    ritardoUs = v;
    prefs.putInt("spd", ritardoUs);
  }
  server.send(200, "text/plain", "Velocita' aggiornata");
}

void handleScatti() {
  fermaRecBTSeAttivo();
  int n  = server.arg("n").toInt();
  int p  = server.arg("p").toInt();
  int bt = server.arg("bt").toInt();
  int dl = server.arg("dl").toInt();
  if (n < 2 || n > 72) n = 8;
  if (p < 2 || p > 30) p = 3;
  if (dl < 0 || dl > 20) dl = 5;

  scattiTot         = n;
  scattoCorrente    = 0;
  scattiBasePos     = posPassi;
  scattiPausaFotoMs = (unsigned long)p * 1000UL;
  scattiUsaBT       = (bt == 1);
  scattoBTFatto     = false;

  if (scattiUsaBT) {
    // Attesa iniziale (es. 5 s per aprire la Fotocamera), poi foto 1/N su 0° e rotazione!
    spegniMotore();
    scattiAvvioWait = true;
    inPausa         = true;
    pausaStartMs    = millis();
    pausaDurataMs   = (unsigned long)dl * 1000UL;
    mode            = MODE_SCATTI;
    statoTesto      = "Avvio foto 360\xC2\xB0 tra " + String(dl) + "s (apri Fotocamera!)";
  } else {
    scattiAvvioWait = false;
    scattoCorrente  = 1;
    pausaDurataMs   = scattiPausaFotoMs;
    long firstSteps = lround((double)passiGiro / (double)scattiTot);
    preparaSegmento(+1, firstSteps);
    mode = MODE_SCATTI;
    statoTesto = "Scatto 1/" + String(scattiTot) + " (pausa " + String(p) + "s)";
  }
  server.send(200, "text/plain", statoTesto);
}

void handleShutter() {
  if (!bleConnected) {
    server.send(200, "text/plain", "Bluetooth non connesso: associa 'Piattaforma360 Cam' dal telefono!");
    return;
  }
  scattaFotoBT();
  server.send(200, "text/plain", "Scatto foto Bluetooth inviato!");
}

void handleVideo() {
  fermaRecBTSeAttivo();
  int g   = server.arg("g").toInt();
  int dir = server.arg("dir").toInt();
  int bt  = server.arg("bt").toInt();
  int dl  = server.arg("dl").toInt();
  if (g < 1 || g > 5) g = 1;
  if (dl < 0 || dl > 20) dl = 5;

  videoGiri  = g;
  videoDir   = (dir < 0) ? -1 : +1;
  videoUsaBT = (bt == 1);
  spegniMotore();

  if (dl > 0) {
    videoStage    = VID_COUNTDOWN;
    inPausa       = true;
    pausaStartMs  = millis();
    pausaDurataMs = (unsigned long)dl * 1000UL;
    mode          = MODE_VIDEO;
    statoTesto    = videoUsaBT
      ? ("Video " + giriTxt(videoGiri) + " tra " + String(dl) + "s (apri Video!)")
      : ("Rotazione " + giriTxt(videoGiri) + " tra " + String(dl) + "s...");
  } else if (videoUsaBT) {
    bool ok = scattaFotoBT();
    btRecAttivo   = ok;
    videoStage    = VID_LEAD_IN;
    inPausa       = true;
    pausaStartMs  = millis();
    pausaDurataMs = VIDEO_LEAD_MS;
    mode          = MODE_VIDEO;
    statoTesto    = ok ? "REC avviato! Partenza..." : "Video (BT offline) partenza...";
  } else {
    videoStage = VID_SPIN;
    preparaSegmento(videoDir, (long)videoGiri * passiGiro);
    mode       = MODE_VIDEO;
    statoTesto = "Video " + giriTxt(videoGiri) + " in corso...";
  }
  server.send(200, "text/plain", statoTesto);
}

void handlePendolo() {
  fermaRecBTSeAttivo();
  int a   = server.arg("a").toInt();
  int c   = server.arg("c").toInt();
  int pms = server.arg("p").toInt();
  int bt  = server.arg("bt").toInt();
  int dl  = server.arg("dl").toInt();
  if (a < 10 || a > 90) a = 45;
  if (c < 0 || c > 20) c = 0;
  if (pms < 0 || pms > 5000) pms = 500;
  if (dl < 0 || dl > 20) dl = 3;

  pendoloGradi      = a;
  pendoloCicliTot   = c;
  pendoloCicliFatti = 0;
  pendoloPausaMs    = (unsigned long)pms;
  pendoloLato       = +1;
  pendoloUsaBT      = (bt == 1);

  if (dl > 0) {
    spegniMotore();
    pendoloStage  = PEND_COUNTDOWN;
    inPausa       = true;
    pausaStartMs  = millis();
    pausaDurataMs = (unsigned long)dl * 1000UL;
    mode          = MODE_PENDOLO;
    statoTesto    = pendoloUsaBT
      ? ("Pendolo REC tra " + String(dl) + "s (apri Video!)")
      : ("Pendolo tra " + String(dl) + "s...");
  } else if (pendoloUsaBT) {
    spegniMotore();
    bool ok = scattaFotoBT();
    btRecAttivo   = ok;
    pendoloStage  = PEND_LEAD_IN;
    inPausa       = true;
    pausaStartMs  = millis();
    pausaDurataMs = VIDEO_LEAD_MS;
    mode          = MODE_PENDOLO;
    statoTesto    = ok ? "REC Pendolo avviato!" : "Pendolo (BT offline)...";
  } else {
    pendoloStage = PEND_RUN;
    mode         = MODE_PENDOLO;
    avviaPrimoSegmentoPendolo();
  }
  server.send(200, "text/plain", statoTesto);
}

void handleInvert() {
  stopTutto("Senso ghiera invertito");
  invertiDir = !invertiDir;
  lastDirMotore = 0;
  prefs.putBool("inv", invertiDir);
  statoTesto = invertiDir ? "Senso: Invertito (salvato)" : "Senso: Normale (salvato)";
  server.send(200, "text/plain", statoTesto);
}

void handleSaveCal() {
  long pg = server.arg("pg").toInt();
  int  bk = server.arg("bk").toInt();
  if (pg >= 8000 && pg <= 16000) passiGiro = pg;
  if (bk >= 0 && bk <= 200) backlashPassi = bk;
  posPassi = normPos(posPassi);
  salvaCalibrazione();
  statoTesto = "Salvato (" + String(passiGiro) + " passi, gioco " + String(backlashPassi) + ")";
  server.send(200, "text/plain", statoTesto);
}

void handleScan() {
  stopTutto("Scansione Wi-Fi...");
  int n = WiFi.scanNetworks(false, false, false, 150);
  Serial.printf("Scan Wi-Fi: %d reti trovate\n", n);
  String out = "[";
  bool first = true;
  for (int i = 0; i < n && i < 15; i++) {
    String ss = WiFi.SSID(i);
    if (ss.length() == 0) continue;
    ss.replace("\\", "\\\\");
    ss.replace("\"", "\\\"");
    if (!first) out += ",";
    out += "\"" + ss + "\"";
    first = false;
  }
  out += "]";
  WiFi.scanDelete();
  server.send(200, "application/json", out);
}

void handleSaveWifi() {
  String s = server.arg("s");
  String p = server.arg("p");
  s.trim();
  if (s.length() == 0) {
    server.send(400, "text/plain", "Nome rete vuoto");
    return;
  }
  stopTutto("Prova connessione Wi-Fi...");

  // Mantiene l'hotspot attivo mentre testa la connessione al router di casa!
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setHostname(MDNS_HOST);
  WiFi.begin(s.c_str(), p.c_str());

  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000UL) {
    delay(250);
  }

  if (WiFi.status() == WL_CONNECTED) {
    wifiSsid = s;
    wifiPass = p;
    prefs.putString("wssid", wifiSsid);
    prefs.putString("wpass", wifiPass);
    String ip = WiFi.localIP().toString();
    wifiInfo = "Casa " + ip;
    MDNS.end();
    MDNS.begin(MDNS_HOST);
    MDNS.addService("http", "tcp", 80);
    String msg = "Connesso! Apri http://piattaforma360.local oppure http://" + ip + " (riavvio in modalita' Casa tra 3s)";
    server.send(200, "text/plain", msg);
    pendingReboot = true;
    rebootAtMs = millis() + 3000UL;
  } else {
    Serial.printf("SaveWifi '%s' fallito: status=%d\n", s.c_str(), (int)WiFi.status());
    WiFi.disconnect(false);
    server.send(200, "text/plain", "Connessione fallita: controlla SSID (solo 2.4 GHz) e password. Hotspot Piattaforma360 resta attivo.");
  }
}

void handleClearWifi() {
  stopTutto("Wi-Fi casa rimosso");
  wifiSsid = "";
  wifiPass = "";
  prefs.putString("wssid", "");
  prefs.putString("wpass", "");
  server.send(200, "text/plain", "Wi-Fi casa dimenticato! Riavvio in modalita' hotspot Piattaforma360...");
  pendingReboot = true;
  rebootAtMs = millis() + 1800UL;
}

void avviaWiFi() {
  static bool evReg = false;
  if (!evReg) {
    evReg = true;
    WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
      Serial.printf("\n  [WiFi DISCONNECT reason=%d]\n", (int)info.wifi_sta_disconnected.reason);
    }, WiFiEvent_t::ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  }
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  if (wifiSsid.length() > 0) {
    // Scansiona tutti i nodi mesh con lo stesso SSID e li ordina dal piu' vicino (RSSI migliore)
    WiFi.mode(WIFI_STA);
    esp_wifi_set_ps(WIFI_PS_NONE);
    WiFi.setTxPower(WIFI_POWER_15dBm);
    int ns = WiFi.scanNetworks(false, false, false, 150);

    struct ApCand {
      uint8_t bssid[6];
      int32_t ch;
      int32_t rssi;
    };
    ApCand cands[4];
    int nCand = 0;
    for (int i = 0; i < ns; i++) {
      if (WiFi.SSID(i) == wifiSsid) {
        int32_t r = WiFi.RSSI(i);
        int32_t c = WiFi.channel(i);
        uint8_t* b = WiFi.BSSID(i);
        if (b == nullptr) continue;
        // Inserimento ordinato per RSSI decrescente (prima il nodo piu' vicino!)
        int pos = nCand;
        if (nCand < 4) nCand++;
        else if (r <= cands[3].rssi) continue;
        else pos = 3;
        while (pos > 0 && r > cands[pos - 1].rssi) {
          cands[pos] = cands[pos - 1];
          pos--;
        }
        memcpy(cands[pos].bssid, b, 6);
        cands[pos].ch = c;
        cands[pos].rssi = r;
      }
    }
    WiFi.scanDelete();

    Serial.printf("Nodi '%s' trovati: %d (provo dal piu' vicino)\n", wifiSsid.c_str(), nCand);
    int maxTry = (nCand > 0) ? nCand : 1;
    for (int k = 0; k < maxTry; k++) {
      WiFi.mode(WIFI_OFF);
      delay(120);
      WiFi.mode(WIFI_STA);
      esp_wifi_set_ps(WIFI_PS_NONE);
      WiFi.setTxPower(WIFI_POWER_15dBm);
      WiFi.setHostname(MDNS_HOST);
      if (nCand > 0) {
        Serial.printf("Nodo %d/%d (ch=%d, %d dBm): ", k + 1, nCand, (int)cands[k].ch, (int)cands[k].rssi);
        WiFi.begin(wifiSsid.c_str(), wifiPass.c_str(), cands[k].ch, cands[k].bssid);
      } else {
        Serial.printf("Connessione a '%s': ", wifiSsid.c_str());
        WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
      }
      unsigned long t0 = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - t0 < 6500UL) {
        delay(250);
        Serial.print(".");
      }
      Serial.println();
      if (WiFi.status() == WL_CONNECTED) {
        String ip = WiFi.localIP().toString();
        wifiInfo = "Casa " + ip;
        MDNS.begin(MDNS_HOST);
        MDNS.addService("http", "tcp", 80);
        Serial.print("Connesso! Apri http://piattaforma360.local oppure http://");
        Serial.print(ip);
        Serial.printf(" | ch=%d RSSI=%d dBm\n", WiFi.channel(), WiFi.RSSI());
        return;
      }
      Serial.printf("Nodo %d fallito (WiFi.status=%d)\n", k + 1, (int)WiFi.status());
      WiFi.disconnect(true, false);
      delay(150);
    }
    Serial.println("Wi-Fi di casa non raggiungibile -> fallback su hotspot Piattaforma360");
  }
  WiFi.mode(WIFI_OFF);
  delay(100);
  WiFi.mode(WIFI_AP_STA);
  // Niente WIFI_PS_MIN_MODEM in AP+STA (vietato da Espressif: blocca scanNetworks!)
  WiFi.disconnect(false);
  WiFi.softAP(AP_SSID, AP_PASS);
  MDNS.begin(MDNS_HOST);
  MDNS.addService("http", "tcp", 80);
  wifiInfo = "Hotspot 192.168.4.1";
  Serial.print("Hotspot attivo: Piattaforma360 -> http://");
  Serial.println(WiFi.softAPIP());
}

void handleRoot() {
  auto client = server.client();
  client.setNoDelay(true);
  size_t total = strlen_P(HTML_PAGE);
  server.setContentLength(total);
  server.send(200, "text/html; charset=utf-8", "");

  char chunk[1024];
  size_t sent = 0;
  int retries = 0;
  unsigned long t0 = millis();
  while (sent < total && client.connected()) {
    size_t n = total - sent;
    if (n > sizeof(chunk)) n = sizeof(chunk);
    memcpy_P(chunk, HTML_PAGE + sent, n);
    size_t w = client.write((const uint8_t*)chunk, n);
    if (w == 0) {
      if (++retries > 25) break;
      delay(15);
      continue;
    }
    retries = 0;
    sent += w;
    delay(3);
  }
  Serial.printf("GET /: %u/%u B in %lu ms | RSSI=%d dBm | Heap=%u\n",
                (unsigned)sent, (unsigned)total, millis() - t0, WiFi.RSSI(), ESP.getFreeHeap());
}

// ---------------------------------------------------------------------------
// SETUP & LOOP
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 4; i++) pinMode(PINS[i], OUTPUT);
  spegniMotore();

  // Carica calibrazione e ultima posizione salvata in flash
  prefs.begin("p360", false);
  passiGiro     = prefs.getLong("pGiro", DEFAULT_PASSI_GIRO);
  if (passiGiro < 8000 || passiGiro > 16000) passiGiro = DEFAULT_PASSI_GIRO;
  invertiDir    = prefs.getBool("inv", false);
  backlashPassi = prefs.getInt("bkl", 0);
  ritardoUs     = prefs.getInt("spd", 1900);
  if (ritardoUs < 900 || ritardoUs > 5500) ritardoUs = 1900;
  posPassi      = normPos(prefs.getLong("pos", 0));
  savedPosFlash = posPassi;
  wifiSsid      = prefs.getString("wssid", "");
  wifiPass      = prefs.getString("wpass", "");

  avviaWiFi();
  avviaBleShutter();
  if (WiFi.getMode() == WIFI_STA) {
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM); // Modem sleep SOLO in STA puro (mai in AP+STA!)
  }

  server.on("/",          handleRoot);
  server.on("/status",    handleStatus);
  server.on("/cmd",       handleCmd);
  server.on("/jog",       handleJog);
  server.on("/goto",      handleGoto);
  server.on("/setzero",   handleSetZero);
  server.on("/spd",       handleSpd);
  server.on("/scatti",    handleScatti);
  server.on("/shutter",   handleShutter);
  server.on("/video",     handleVideo);
  server.on("/pendolo",   handlePendolo);
  server.on("/invert",    handleInvert);
  server.on("/savecal",   handleSaveCal);
  server.on("/scan",      handleScan);
  server.on("/savewifi",  HTTP_POST, handleSaveWifi);
  server.on("/clearwifi", handleClearWifi);
  server.begin();
}

void loop() {
  server.handleClient();
  aggiornaMotore();
  if (needConnParamUpd && bleConnected && bleServerPtr != nullptr && millis() >= connParamAtMs) {
    needConnParamUpd = false;
    // Rilassa l'intervallo BLE (50..90 ms + slave latency 4) DOPO che iOS/Android ha completato l'abbinamento HID!
    bleServerPtr->updateConnParams(bleConnHandle, 40, 72, 4, 400);
    Serial.print("NimBLE: intervallo rilassato post-auth | FreeHeap=");
    Serial.println(ESP.getFreeHeap());
  }
  if (pendingReboot && millis() >= rebootAtMs) {
    delay(100);
    ESP.restart();
  }
}
