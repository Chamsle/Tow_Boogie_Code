/*
 * ESP2_LoRa.ino
 *
 * ESP2 — Remote Node with LoRa Two-Way Communication
 *
 * Transmits:  BAT:X.XX      (simulated battery voltage, every 250 ms)
 * Receives:   GPS:lat,lng   (position from ESP1)
 * Displays:   received GPS coords, sats placeholder, local battery, RSSI
 *
 * Display layout (128x64, ArialMT_Plain_10):
 * ┌────────────────────────────────┐
 * │ [MODE 1]          [*] #9999    │  y=0   status bar
 * │ 47.376888  /  8.541694         │  y=14  lat / lng from ESP1
 * │ (reserved)         (reserved)  │  y=26
 * │ ────────────────────────────── │  y=38  divider
 * │ Bat: 3.82V       RSSI: -87     │  y=41  local bat + link quality
 * │ (reserved for future use)      │  y=52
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
// Must match ESP1 exactly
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

//================ STATE ================//
// Received from ESP1
float rxLat       = 0.0;
float rxLng       = 0.0;
bool  gpsValid    = false;   // true once a valid GPS:lat,lng has been received
bool  gpsFix      = false;   // false if last packet was GPS:NO_FIX

// Local (simulated for now)
float localBattery = 0.0;
int   lastRssi     = 0;
int   frameCount   = 0;
int   currentMode  = 1;

// TX flash indicator
unsigned long lastTxTime        = 0;
const unsigned long TX_FLASH_MS = 200; 

//================ TIMING ================//
unsigned long lastDisplayUpdate = 0;
unsigned long lastLoraSend      = 0;

const unsigned long DISPLAY_INTERVAL   = 100;
const unsigned long LORA_SEND_INTERVAL = 250;   // 4 Hz, same as ESP1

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
  lastRssi = rssi;
  Serial.printf("RX: \"%s\"  RSSI:%d  SNR:%d\n", rxpacket, rssi, snr);

  String data = String(rxpacket);

  if (data.startsWith("GPS:")) {
    String coords = data.substring(4);
    if (coords == "NO_FIX") {
      gpsFix   = false;
      gpsValid = true;   // we did receive a packet, just no fix yet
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
  randomSeed(analogRead(0));   // seed RNG from floating ADC pin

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

  // Send battery voltage every 250 ms when radio is free
  if (now - lastLoraSend >= LORA_SEND_INTERVAL && lora_idle) {
    lastLoraSend = now;
    frameCount++;
    if (frameCount > 999) frameCount = 1;

    // Simulated battery: random float between 3.50 V and 4.20 V
    // Replace with a real ADC read when ready:
    //   float raw = analogRead(BATT_PIN) * (3.3f / 4095.0f) * 2.0f;
    localBattery = 3.50f + (random(0, 701) / 1000.0f);

    snprintf(txpacket, BUFFER_SIZE, "BAT:%.2f", localBattery);
    Serial.printf("TX: \"%s\"\n", txpacket);

    Radio.Send((uint8_t *)txpacket, strlen(txpacket));
    lora_idle  = false;
    lastTxTime = now;
  }

  Radio.IrqProcess();

  // OLED redraw every 100 ms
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
  display.drawString(0, 0, "MODE " + String(currentMode));

  bool txFlash = (now - lastTxTime) < TX_FLASH_MS;
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 0, (txFlash ? "* " : "  ") + String("#") + String(frameCount));
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Row 14: GPS coords received from ESP1 ──────────────
  if (!gpsValid) {
    display.drawString(0, 14, "Waiting for ESP1...");
  } else if (!gpsFix) {
    display.drawString(0, 14, "ESP1: No GPS Fix");
  } else {
    String coord = String(rxLat, 6) + " / " + String(rxLng, 6);
    display.drawString(0, 14, coord);
  }

  // ── Row 26: reserved (add speed, altitude, etc. later) ─
  // display.drawString(0, 26, ...);

  // ── Divider ────────────────────────────────────────────
  display.drawHorizontalLine(0, 38, 128);

  // ── Row 41: Local battery (left)  +  RSSI (right) ──────
  String batStr  = String(localBattery, 2) + "V";
  String rssiStr = gpsValid ? "RSSI:" + String(lastRssi) : "RSSI:--";
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.drawString(0, 41, "Bat:" + batStr);
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 41, rssiStr);
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Row 52: reserved ───────────────────────────────────
  // const char* modeLabels[] = {"", "Track", "Alert", "Sleep", "Debug"};
  // display.drawString(0, 52, modeLabels[currentMode]);

  display.display();
}
