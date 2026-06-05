/* -------------------------------------------------------------
   ESP32 – timed Wi‑Fi trigger for a digital output
   • /on1  → pin HIGH for 1 s
   • /on15 → pin HIGH for 15 s
   • /off  → immediate low (optional safety net)
   ------------------------------------------------------------- */

#include <WiFi.h>
#include <WebServer.h>

const char* ssid       = "Sunrise_AP";       // <- edit
const char* password   = "SgSFDx@thwW*BtRSDA0H";   // <- edit
const uint8_t outPin   = 13;                // GPIO you want to drive (3.3 V logic)
const uint16_t httpPort = 80;

WebServer server(httpPort);

/* ---------- Helper: pulse the pin for `ms` milliseconds ---------- */
void pulsePin(uint32_t ms) {
  digitalWrite(outPin, HIGH);
  Serial.printf("[+] PIN HIGH for %lu ms → %.2f V\n", ms, 3.3);
  delay(ms);                       // blocking is fine for these short bursts
  digitalWrite(outPin, LOW);
  Serial.println("[+] PIN LOW");
}

/* -------------------- HTTP Handlers ----------------------- */
void handleOn1() {
  pulsePin(1000);                  // 1 s = 1000 ms
  server.send(200, "text/plain", "OK – pin HIGH for 1 s");
}

void handleOn15() {
  pulsePin(15000);                 // 15 s = 15000 ms
  server.send(200, "text/plain", "OK – pin HIGH for 15 s");
}

void handleOff() {
  digitalWrite(outPin, LOW);
  server.send(200, "text/plain", "OK – pin forced LOW");
}

void handleNotFound() {
  server.send(404, "text/plain", "Not Found");
}

/* ----------------------- Setup ---------------------------- */
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== ESP32 Timed Output ===");

  pinMode(outPin, OUTPUT);
  digitalWrite(outPin, LOW);      // start safe

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to Wi‑Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print('.');
  }
  Serial.println("\n✅ Wi‑Fi connected");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  // Register routes
  server.on("/on1",  HTTP_GET, handleOn1);
  server.on("/on15", HTTP_GET, handleOn15);
  server.on("/off",  HTTP_GET, handleOff);
  server.onNotFound(handleNotFound);

  server.begin();
  Serial.println("🌐 Server listening – /on1, /on15, /off");
}

/* ------------------------ Loop ---------------------------- */
void loop() {
  server.handleClient();   // keep the web server alive
}