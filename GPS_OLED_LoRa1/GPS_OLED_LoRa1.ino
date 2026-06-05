/*
 * GPS_OLED_LoRa.ino
 *
 * ESP1 — GPS Tracker with LoRa Two-Way Communication
 *
 * Transmits:  GPS:lat,lng   (every 4 s)
 * Receives:   BAT:X.XX      (battery voltage from ESP2)
 * Displays:   GPS fix, sats, heading, remote battery, LoRa RSSI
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

//================ STATE ================//
float remoteBattery = -1.0;   // battery voltage received from ESP2 (-1 = never received)
int   lastRssi      = 0;

bool compassSuccess = false;
int  frameCount     = 0;

//================ TIMING ================//
unsigned long lastDisplayUpdate = 0;
unsigned long lastCompassUpdate = 0;
unsigned long lastLoraSend      = 0;

const unsigned long DISPLAY_INTERVAL   = 200;
const unsigned long COMPASS_INTERVAL   = 1000;
const unsigned long LORA_SEND_INTERVAL = 4000;

//============= LORA CALLBACKS =============//
void OnTxDone() {
  Serial.println("LoRa TX done — back to RX");
  lora_idle = true;
  Radio.Rx(0);
}

void OnTxTimeout() {
  Serial.println("LoRa TX timeout — back to RX");
  lora_idle = true;
  Radio.Rx(0);
}

void OnRxDone(uint8_t *payload, uint16_t size, int16_t rssi, int8_t snr) {
  if (size >= BUFFER_SIZE) size = BUFFER_SIZE - 1;
  memcpy(rxpacket, payload, size);
  rxpacket[size] = '\0';
  lastRssi = rssi;
  Serial.printf("LoRa RX: \"%s\"  RSSI: %d  SNR: %d\n", rxpacket, rssi, snr);

  // Parse: BAT:X.XX  (battery voltage from ESP2)
  String data = String(rxpacket);
  if (data.startsWith("BAT:")) {
    remoteBattery = data.substring(4).toFloat();
    Serial.printf("Remote battery: %.2f V\n", remoteBattery);
  }

  lora_idle = true;
  Radio.Rx(0);   // stay in receive mode
}

//================ SETUP ================//
void setup() {
  Serial.begin(115200);

  // GPS on UART1 (RX=33, TX=34 — adjust pins for your board if needed)
  gpsSerial.begin(115200, SERIAL_8N1, 33, 34);

  // Compass on Wire1
  Wire1.begin(48, 47);

  // Board MCU init (required by LoRaWan_APP)
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  // OLED power + init
  VextON();
  delay(100);
  display.init();
  display.setFont(ArialMT_Plain_10);
  display.clear();
  display.drawString(0, 0,  "GPS + LoRa");
  display.drawString(0, 14, "Initialising...");
  display.display();
  delay(1000);

  // Compass
  if (!ist8310.setup(Wire1)) {
    Serial.println("IST8310 setup failed");
  }
  ist8310.set_flip_x_y(false);
  ist8310.set_declination_offset_radians(0.0);

  // LoRa radio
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
  Radio.Rx(0);   // start listening
}

//================ LOOP ================//
void loop() {
  unsigned long now = millis();

  // ---- GPS: drain serial buffer continuously ----
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
  }

  // ---- Compass: update every 1 s ----
  if (now - lastCompassUpdate >= COMPASS_INTERVAL) {
    lastCompassUpdate = now;
    compassSuccess = ist8310.update();
  }

  // ---- LoRa: send GPS packet every 4 s ----
  if (now - lastLoraSend >= LORA_SEND_INTERVAL && lora_idle) {
    lastLoraSend = now;

    if (gps.location.isValid() && gps.location.age() < 5000) {
      snprintf(txpacket, BUFFER_SIZE, "GPS:%.6f,%.6f",
               gps.location.lat(), gps.location.lng());
    } else {
      snprintf(txpacket, BUFFER_SIZE, "GPS:NO_FIX");
    }

    Serial.printf("LoRa TX: \"%s\"\n", txpacket);
    Radio.Send((uint8_t *)txpacket, strlen(txpacket));
    lora_idle = false;
  }

  // ---- LoRa IRQ processing ----
  Radio.IrqProcess();

  // ---- OLED: redraw every 200 ms ----
  if (now - lastDisplayUpdate >= DISPLAY_INTERVAL) {
    lastDisplayUpdate = now;
    displaydraw();
  }
}

//================ DISPLAY ================//
/*
  128 x 64 px  |  ArialMT_Plain_10  (~11 px per line)
  ┌──────────────────────────────┐
  │ GPS+LoRa              #999   │  y=0
  │ Lat: 47.376888               │  y=12
  │ Lng:  8.541694               │  y=23
  │ Sats: 9     Hdg: 245°        │  y=34
  │ RemBAT: 3.82V  RSSI:-87      │  y=50
  └──────────────────────────────┘
*/
void displaydraw() {
  frameCount++;
  if (frameCount > 999) frameCount = 1;

  display.clear();
  display.setFont(ArialMT_Plain_10);

  // --- Row 0: title + frame counter ---
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.drawString(0, 0, "GPS+LoRa");
  display.setTextAlignment(TEXT_ALIGN_RIGHT);
  display.drawString(128, 0, "#" + String(frameCount));
  display.setTextAlignment(TEXT_ALIGN_LEFT);

  // --- Rows 12 / 23: GPS coordinates ---
  if (gps.location.isValid() && gps.location.age() < 2000) {
    display.drawString(0, 12, "Lat: " + String(gps.location.lat(), 6));
    display.drawString(0, 23, "Lng: " + String(gps.location.lng(), 6));
  } else {
    display.drawString(0, 12, "No GPS Fix");
    display.drawString(0, 23, "Waiting for signal...");
  }

  // --- Row 34: satellites + heading ---
  String satStr = "Sats:" + String(gps.satellites.isValid()
                                   ? (int)gps.satellites.value() : 0);
  String hdgStr = compassSuccess
                  ? "Hdg:" + String((int)ist8310.get_heading_degrees()) + "\xb0"
                  : "Hdg:N/A";
  display.drawString(0, 34, satStr + "  " + hdgStr);

  // --- Row 50: remote battery + RSSI ---
  String batStr = (remoteBattery >= 0)
                  ? String(remoteBattery, 2) + "V"
                  : "--";
  String rssiStr = lora_idle ? String(lastRssi) : "TX";
  display.drawString(0, 50, "Rem:" + batStr + "  RSSI:" + rssiStr);

  display.display();
}
