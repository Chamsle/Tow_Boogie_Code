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
 * │ [MODE 1]          [*] #9999    │  y=0   status bar
 * │ 47.376888  /  8.541694         │  y=14  lat / lng
 * │ Sats:9             Hdg:245°    │  y=26  sats + heading
 * │ ────────────────────────────── │  y=38  divider
 * │ Rem: 3.82V       RSSI: -87     │  y=41  remote data
 * │ (reserved for future use)      │  y=52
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
#define LORA_BANDWIDTH              0         // 125 kHz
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
float remoteBattery  = -1.0;  // < 0 means not yet received
int   lastRssi       = 0;
bool  compassSuccess = false;
int   frameCount     = 0;

// Mode — increment via buttons in a future revision
// 1 = GPS track, 2 = ..., 3 = ..., 4 = ...
int currentMode = 1;

// TX flash: show '*' indicator for TX_FLASH_MS after each send
unsigned long lastTxTime        = 0;
const unsigned long TX_FLASH_MS = 200;

//================ TIMING ================//
unsigned long lastDisplayUpdate = 0;
unsigned long lastCompassUpdate = 0;
unsigned long lastLoraSend      = 0;

const unsigned long DISPLAY_INTERVAL   = 100;   // ~10 fps
const unsigned long COMPASS_INTERVAL   = 1000;
const unsigned long LORA_SEND_INTERVAL = 250;   // 4 Hz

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
  if (data.startsWith("BAT:")) {
    remoteBattery = data.substring(4).toFloat();
  }

  lora_idle = true;
  Radio.Rx(0);
}

//================ SETUP ================//
void setup() {
  Serial.begin(115200);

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

  if (!ist8310.setup(Wire1)) {
    Serial.println("IST8310 setup failed");
  }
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

  // Feed GPS parser continuously
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }

  // Compass: update every 1 s
  if (now - lastCompassUpdate >= COMPASS_INTERVAL) {
    lastCompassUpdate = now;
    compassSuccess = ist8310.update();
  }

  // LoRa: send GPS every 250 ms when radio is free
  if (now - lastLoraSend >= LORA_SEND_INTERVAL && lora_idle) {
    lastLoraSend = now;
    frameCount++;
    if (frameCount > 999) frameCount = 1;

    if (gps.location.isValid() && gps.location.age() < 5000) {
      snprintf(txpacket, BUFFER_SIZE, "GPS:%.6f,%.6f",
               gps.location.lat(), gps.location.lng());
    } else {
      snprintf(txpacket, BUFFER_SIZE, "GPS:NO_FIX");
    }

    Radio.Send((uint8_t *)txpacket, strlen(txpacket));
    lora_idle  = false;
    lastTxTime = now;  // arm the flash indicator
  }

  Radio.IrqProcess();

  // OLED: redraw every 100 ms
  if (now - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    lastDisplayUpdate = now;
    displaydraw(now);
  }
}

//================ DISPLAY ================//
void displaydraw(unsigned long now) {
  display.clear();
  display.setFont(ArialMT_Plain_10);

  // ── Row 0: MODE label  +  TX flash  +  packet counter ──
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.drawString(0, 0, "MODE " + String(currentMode));

  bool txFlash = (now - lastTxTime) < TX_FLASH_MS;
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  // '*' pulses briefly on every packet sent, then disappears
  display.drawString(128, 0, (txFlash ? "* " : "  ") + String("#") + String(frameCount));
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Row 14: lat / lng on one line ──────────────────────
  if (gps.location.isValid() && gps.location.age() < 2000) {
    String coord = String(gps.location.lat(), 6) + " / " +
                   String(gps.location.lng(), 6);
    display.drawString(0, 14, coord);
  } else {
    display.drawString(0, 14, "-- No GPS Fix --");
  }

  // ── Row 26: Sats (left)  +  Heading (right) ────────────
  String satStr = "Sats:" + String(gps.satellites.isValid()
                                   ? (int)gps.satellites.value() : 0);
  String hdgStr = compassSuccess
                  ? "Hdg:" + String((int)ist8310.get_heading_degrees()) + "\xb0"
                  : "Hdg:N/A";
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.drawString(0, 26, satStr);
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 26, hdgStr);
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Divider ────────────────────────────────────────────
  display.drawHorizontalLine(0, 38, 128);

  // ── Row 41: Remote battery (left)  +  RSSI (right) ─────
  String batStr  = (remoteBattery >= 0) ? String(remoteBattery, 2) + "V" : "--.-V";
  String rssiStr = "RSSI:" + String(lastRssi);
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.drawString(0, 41, "Rem:" + batStr);
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 41, rssiStr);
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // ── Row 52: reserved for future mode-specific content ───
  // Uncomment and fill in once modes are defined:
  // const char* modeLabels[] = {"", "Track", "Alert", "Sleep", "Debug"};
  // display.drawString(0, 52, modeLabels[currentMode]);

  display.display();
}
