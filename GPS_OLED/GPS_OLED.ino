#include "Arduino.h"
#include <Wire.h>
#include "HT_SSD1306Wire.h"
#include <HT_TinyGPS++.h>
#include "IST8310.h"

static SSD1306Wire display(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);

HardwareSerial gpsSerial(1); // UART1 for GPS
TinyGPSPlus gps;
IST8310 ist8310;

void VextON(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
}

void VextOFF(void) {
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, HIGH);
}

void setup() {
  Serial.begin(115200);
  gpsSerial.begin(115200, SERIAL_8N1, 33, 34);
  Wire1.begin(48, 47);  // SDA=48, SCL=47 for compass

  VextON();
  delay(100);
  display.init();
  display.setFont(ArialMT_Plain_10);
  display.clear();
  display.drawString(0, 0, "GPS + OLED");
  display.display();
  delay(1000);

  bool success = ist8310.setup(&Wire1, &Serial);
  if (!success) {
    Serial.println("Failed to setup IST8310");
  }
  ist8310.set_flip_x_y(false);
  ist8310.set_declination_offset_radians(0.0);
}

void loop() {
  // Read GPS data
  bool newGpsData = false;
  while (gpsSerial.available() > 0) {
    gps.encode(gpsSerial.read());
    newGpsData = true;  // New data received
  }

  // Read compass data
  bool compassSuccess = ist8310.update();

  // Display data
  display.clear();
  display.drawString(0, 0, "GPS Data:");

  // Check if GPS data is fresh (received in the last 2 seconds)
  if (gps.location.isValid() && gps.location.age() < 2000) {
    display.drawString(0, 16, "Lat: " + String(gps.location.lat(), 6));
    display.drawString(0, 32, "Lng: " + String(gps.location.lng(), 6));
  } else {
    display.drawString(0, 16, "No GPS Fix");
  }

  display.drawString(0, 48, "Sats: " + String(gps.satellites.value()));

  if (compassSuccess) {
    display.drawString(64, 48, "Head: " + String(ist8310.get_heading_degrees()));
  } else {
    display.drawString(64, 48, "Head: Not avil");
  }

  display.display();
  delay(250);
}