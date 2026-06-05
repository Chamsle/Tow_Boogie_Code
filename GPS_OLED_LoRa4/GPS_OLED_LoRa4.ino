/*
 * GPS_OLED_LoRa.ino
 *
 * ESP1 — GPS Tracker with LoRa Two-Way Communication
 *
 * Transmits:  GPS:lat,lng   (every 250 ms)
 * Receives:   BAT:X.XX      (battery voltage from ESP2)
 *
 * Display layout (128x64, ArialMT_Plain_10):
 * ┌────────────────────────────────┐
 * │ MODE 1              * #9999    │  y=0   status bar
 * │ 47.376888  /  8.541694         │  y=14  lat / lng
 * │ Sats:9             Hdg:245°    │  y=26  sats + heading
 * │ ────────────────────────────── │  y=38  divider
 * │ Rem:3.82V         RSSI:-87     │  y=41  remote data
 * │ ● Connected  [|||]             │  y=52  link status
 * └────────────────────────────────┘
 */

#include "Arduino.h"
#include <Wire.h>
#include "HT_SSD1306Wire.h"
#include <HT_TinyGPS++.h>
#include "IST8310.h"
#include "LoRaWan_APP.h"

//================ HARDWARE ================//
static SSD1306Wire display(0x3c, 500000, SDA_OLED, SCL_OLED,
                            GEOMETRY_128_64, RST_OLED);
HardwareSerial gpsSerial(1);
TinyGPSPlus gps;
IST8310 ist8310;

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
// A packet must arrive within this window to be considered "connected".
// 1500 ms = 6 missed packets at 250 ms intervals — tolerates brief RF gaps.
#define LINK_TIMEOUT_MS  1500

#define LINK_NEVER 0
#define LINK_OK    1
#define LINK_LOST  2

unsigned long lastRxTime = 0;
bool everReceived        = false;

int getLinkStatus(unsigned long now) {
  if (!everReceived)                          return LINK_NEVER;
  if (now - lastRxTime < LINK_TIMEOUT_MS)    return LINK_OK;
  return LINK_LOST;
}

// Draw 3 signal-strength bars at (x, y) based on RSSI.
// Each bar is 3 px wide, heights 3 / 6 / 9 px, filled when active.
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
float remoteBattery  = -1.0;
int   lastRssi       = 0;
bool  compassSuccess = false;
int   frameCount     = 0;
int   currentMode    = 1;

unsigned long lastTxTime        = 0;
const unsigned long TX_FLASH_MS = 200;

#define MODE_COUNT 4   // modes 1–4; extend as buttons are added

//================ TIMING ================//
unsigned long lastDisplayUpdate = 0;
unsigned long lastCompassUpdate = 0;
unsigned long lastLoraSend      = 0;
unsigned long lastModeChange    = 0;

const unsigned long DISPLAY_INTERVAL   = 100;
const unsigned long COMPASS_INTERVAL   = 100;
const unsigned long LORA_SEND_INTERVAL = 250;
const unsigned long MODE_CHANGE_INTERVAL = 3000;  // randomise every 3 s for now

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
  lastRssi      = rssi;
  lastRxTime    = millis();
  everReceived  = true;
  Serial.printf("RX: \"%s\"  RSSI:%d  SNR:%d\n", rxpacket, rssi, snr);

  String data = String(rxpacket);
  if (data.startsWith("BAT:")) {
    remoteBattery = data.substring(4).toFloat();
  }

  lora_idle = true;
  Radio.Rx(0);
}

//================ SETUP ================//
void setup() {
  Serial.begin(115200);
  randomSeed(analogRead(0));

  gpsSerial.begin(115200, SERIAL_8N1, 33, 34);
  Wire1.begin(48, 47);
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  VextON();
  delay(100);
  display.init();
  display.setFont(ArialMT_Plain_10);
  display.clear();
  display.drawString(0, 0,  "GPS + LoRa");
  display.drawString(0, 14, "Initialising...");
  display.display();
  delay(1000);

  if (!ist8310.setup(Wire1)) Serial.println("IST8310 setup failed");
  ist8310.set_flip_x_y(false);
  ist8310.set_declination_offset_radians(0.0);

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

  while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());

  if (now - lastCompassUpdate >= COMPASS_INTERVAL) {
    lastCompassUpdate = now;
    compassSuccess = ist8310.update();
  }

  // Randomise mode every 3 s (replace with button logic later)
  if (now - lastModeChange >= MODE_CHANGE_INTERVAL) {
    lastModeChange = now;
    currentMode = random(1, MODE_COUNT + 1);
  }

  if (now - lastLoraSend >= LORA_SEND_INTERVAL && lora_idle) {
    lastLoraSend = now;
    frameCount++;
    if (frameCount > 9999) frameCount = 1;

    if (gps.location.isValid() && gps.location.age() < 5000) {
      snprintf(txpacket, BUFFER_SIZE, "GPS:%.6f,%.6f,%d",
               gps.location.lat(), gps.location.lng(), currentMode);
    } else {
      snprintf(txpacket, BUFFER_SIZE, "GPS:NO_FIX,%d", currentMode);
    }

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
  display.drawString(0, 0, "MODE " + String(currentMode));
  bool txFlash = (now - lastTxTime) < TX_FLASH_MS;
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 0, (txFlash ? "* " : "  ") + String("#") + String(frameCount));
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Row 14: lat / lng ──────────────────────────────────
  if (gps.location.isValid() && gps.location.age() < 2000) {
    display.drawString(0, 14, String(gps.location.lat(), 6) +
                               " / " + String(gps.location.lng(), 6));
  } else {
    display.drawString(0, 14, "-- No GPS Fix --");
  }

  // ── Row 26: Sats  +  Heading ───────────────────────────
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.drawString(0, 26, "Sats:" + String(gps.satellites.isValid()
                                             ? (int)gps.satellites.value() : 0));
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 26, compassSuccess
    ? "Hdg:" + String((int)ist8310.get_heading_degrees()) + "\xb0"
    : "Hdg:N/A");
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Divider ────────────────────────────────────────────
  display.drawHorizontalLine(0, 38, 128);

  // ── Row 41: Remote battery  +  RSSI ───────────────────
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.drawString(0, 41, "Rem:" + (remoteBattery >= 0
    ? String(remoteBattery, 2) + "V" : String("--.-V")));
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 41, "RSSI:" + String(lastRssi));
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Row 52: Link status ────────────────────────────────
  int status = getLinkStatus(now);
  bool blinkOn = (now / 400) % 2 == 0;  // 400 ms blink period

  if (status == LINK_NEVER) {
    display.drawString(0, 52, "\x6f Searching...");   // ○
  } else if (status == LINK_OK) {
    display.drawString(0, 52, "\x07 Connected");       // ● (filled via char 7)
    drawSignalBars(104, 52, lastRssi);
  } else {  // LINK_LOST — blink to demand attention
    if (blinkOn) display.drawString(0, 52, "\x6f Link Lost!");
  }

  display.display();
}
