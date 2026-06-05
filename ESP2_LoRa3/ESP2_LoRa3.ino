/*
 * ESP2_LoRa.ino
 *
 * ESP2 — Remote Node with LoRa Two-Way Communication
 *
 * Transmits:  BAT:X.XX      (simulated battery voltage, every 250 ms)
 * Receives:   GPS:lat,lng   (position from ESP1)
 *
 * Display layout (128x64, ArialMT_Plain_10):
 * ┌────────────────────────────────┐
 * │ MODE 1              * #9999    │  y=0   status bar
 * │ 47.376888  /  8.541694         │  y=14  lat / lng from ESP1
 * │ (reserved)                     │  y=26
 * │ ────────────────────────────── │  y=38  divider
 * │ Bat:3.82V         RSSI:-87     │  y=41  local bat + link quality
 * │ ● Connected  [|||]             │  y=52  link status
 * └────────────────────────────────┘
 */

#include "LoRaWan_APP.h"
#include <Wire.h>
#include "HT_SSD1306Wire.h"

//================ HARDWARE ================//
static SSD1306Wire display(0x3c, 500000, SDA_OLED, SCL_OLED,
                            GEOMETRY_128_64, RST_OLED);

void VextON()  { pinMode(Vext, OUTPUT); digitalWrite(Vext, LOW);  }
void VextOFF() { pinMode(Vext, OUTPUT); digitalWrite(Vext, HIGH); }

//================ LORA CONFIG ================//
#define RF_FREQUENCY                915000000
#define TX_OUTPUT_POWER             5
#define LORA_BANDWIDTH              0
#define LORA_SPREADING_FACTOR       7
#define LORA_CODINGRATE             1
#define LORA_PREAMBLE_LENGTH        8
#define LORA_SYMBOL_TIMEOUT         0
#define LORA_FIX_LENGTH_PAYLOAD_ON  false
#define LORA_IQ_INVERSION_ON        false
#define BUFFER_SIZE                 64

char txpacket[BUFFER_SIZE];
char rxpacket[BUFFER_SIZE];
bool lora_idle = true;

static RadioEvents_t RadioEvents;

//================ LINK STATUS ================//
#define LINK_TIMEOUT_MS  1500

#define LINK_NEVER 0
#define LINK_OK    1
#define LINK_LOST  2

unsigned long lastRxTime = 0;
bool everReceived        = false;

int getLinkStatus(unsigned long now) {
  if (!everReceived)                        return LINK_NEVER;
  if (now - lastRxTime < LINK_TIMEOUT_MS)  return LINK_OK;
  return LINK_LOST;
}

void drawSignalBars(int x, int y, int rssi) {
  int bars = 0;
  if (rssi > -95) bars = 1;
  if (rssi > -80) bars = 2;
  if (rssi > -65) bars = 3;
  for (int i = 0; i < 3; i++) {
    int h  = (i + 1) * 3;
    int bx = x + i * 5;
    int by = y + 9 - h;
    if (i < bars) display.fillRect(bx, by, 3, h);
    else          display.drawRect(bx, by, 3, h);
  }
}

//================ STATE ================//
float rxLat       = 0.0;
float rxLng       = 0.0;
bool  gpsValid    = false;
bool  gpsFix      = false;
int   rxMode      = 0;   // mode received from ESP1 (0 = not yet received)

float localBattery = 0.0;
int   lastRssi     = 0;
int   frameCount   = 0;
int   currentMode  = 1;

unsigned long lastTxTime        = 0;
const unsigned long TX_FLASH_MS = 200;

//================ TIMING ================//
unsigned long lastDisplayUpdate = 0;
unsigned long lastLoraSend      = 0;

const unsigned long DISPLAY_INTERVAL   = 100;
const unsigned long LORA_SEND_INTERVAL = 250;

//============= LORA CALLBACKS =============//
void OnTxDone() {
  lora_idle = true;
  Radio.Rx(0);
}

void OnTxTimeout() {
  Serial.println("LoRa TX timeout");
  lora_idle = true;
  Radio.Rx(0);
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  if (size >= BUFFER_SIZE) size = BUFFER_SIZE - 1;
  memcpy(rxpacket, payload, size);
  rxpacket[size] = '\0';
  lastRssi     = rssi;
  lastRxTime   = millis();
  everReceived = true;
  Serial.printf("RX: \"%s\"  RSSI:%d  SNR:%d\n", rxpacket, rssi, snr);

  String data = String(rxpacket);
  if (data.startsWith("GPS:")) {
    String coords = data.substring(4);
    // Format: "lat,lng,mode"  or  "NO_FIX,mode"
    int lastComma = coords.lastIndexOf(',');
    if (lastComma != -1) {
      rxMode = coords.substring(lastComma + 1).toInt();
      coords = coords.substring(0, lastComma);   // trim mode off
    }
    if (coords == "NO_FIX") {
      gpsFix   = false;
      gpsValid = true;
    } else {
      int comma = coords.indexOf(',');
      if (comma != -1) {
        rxLat    = coords.substring(0, comma).toFloat();
        rxLng    = coords.substring(comma + 1).toFloat();
        gpsFix   = true;
        gpsValid = true;
      }
    }
  }

  lora_idle = true;
  Radio.Rx(0);
}

//================ SETUP ================//
void setup() {
  Serial.begin(115200);
  randomSeed(analogRead(0));

  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  VextON();
  delay(100);
  display.init();
  display.setFont(ArialMT_Plain_10);
  display.clear();
  display.drawString(0, 0,  "ESP2 + LoRa");
  display.drawString(0, 14, "Initialising...");
  display.display();
  delay(1000);

  RadioEvents.TxDone    = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;
  RadioEvents.RxDone    = OnRxDone;
  Radio.Init(&RadioEvents);
  Radio.SetChannel(RF_FREQUENCY);
  Radio.SetTxConfig(MODEM_LORA, TX_OUTPUT_POWER, 0, LORA_BANDWIDTH,
                    LORA_SPREADING_FACTOR, LORA_CODINGRATE,
                    LORA_PREAMBLE_LENGTH, LORA_FIX_LENGTH_PAYLOAD_ON,
                    true, 0, 0, LORA_IQ_INVERSION_ON, 3000);
  Radio.SetRxConfig(MODEM_LORA, LORA_BANDWIDTH, LORA_SPREADING_FACTOR,
                    LORA_CODINGRATE, 0, LORA_PREAMBLE_LENGTH,
                    LORA_SYMBOL_TIMEOUT, LORA_FIX_LENGTH_PAYLOAD_ON,
                    0, true, 0, 0, LORA_IQ_INVERSION_ON, true);

  lora_idle = true;
  Radio.Rx(0);
}

//================ LOOP ================//
void loop() {
  unsigned long now = millis();

  if (now - lastLoraSend >= LORA_SEND_INTERVAL && lora_idle) {
    lastLoraSend = now;
    frameCount++;
    if (frameCount > 9999) frameCount = 1;

    // Simulated battery: 3.50–4.20 V random walk
    // Replace with real ADC when ready:
    //   localBattery = analogRead(BATT_PIN) * (3.3f / 4095.0f) * 2.0f;
    localBattery = 3.50f + (random(0, 701) / 1000.0f);

    snprintf(txpacket, BUFFER_SIZE, "BAT:%.2f", localBattery);
    Serial.printf("TX: \"%s\"\n", txpacket);

    Radio.Send((uint8_t *)txpacket, strlen(txpacket));
    lora_idle  = false;
    lastTxTime = now;
  }

  Radio.IrqProcess();

  if (now - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    lastDisplayUpdate = now;
    displaydraw(now);
  }
}

//================ DISPLAY ================//
void displaydraw(unsigned long now) {
  display.clear();
  display.setFont(ArialMT_Plain_10);

  // ── Row 0: MODE  +  TX flash  +  counter ───────────────
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.drawString(0, 0, "MODE " + (rxMode > 0 ? String(rxMode) : String("?")));
  bool txFlash = (now - lastTxTime) < TX_FLASH_MS;
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 0, (txFlash ? "* " : "  ") + String("#") + String(frameCount));
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Row 14: GPS coords from ESP1 ──────────────────────
  if (!gpsValid) {
    display.drawString(0, 14, "Waiting for ESP1...");
  } else if (!gpsFix) {
    display.drawString(0, 14, "ESP1: No GPS Fix");
  } else {
    display.drawString(0, 14, String(rxLat, 6) + " / " + String(rxLng, 6));
  }

  // ── Row 26: reserved (speed, altitude, etc.) ──────────

  // ── Divider ────────────────────────────────────────────
  display.drawHorizontalLine(0, 38, 128);

  // ── Row 41: Local battery  +  RSSI ────────────────────
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.drawString(0, 41, "Bat:" + String(localBattery, 2) + "V");
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 41, "RSSI:" + String(lastRssi));
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Row 52: Link status ────────────────────────────────
  int status = getLinkStatus(now);
  bool blinkOn = (now / 400) % 2 == 0;

  if (status == LINK_NEVER) {
    display.drawString(0, 52, "\x6f Searching...");
  } else if (status == LINK_OK) {
    display.drawString(0, 52, "\x07 Connected");
    drawSignalBars(104, 52, lastRssi);
  } else {
    if (blinkOn) display.drawString(0, 52, "\x6f Link Lost!");
  }

  display.display();
}
