#include <WiFi.h>
void setup() {
  Serial.begin(115200);
  delay(1000);
  if (!WiFi.mode(WIFI_AP_STA)) {
    Serial.println("Radio initialization failed");
    return;
  }
  Serial.print("AP (use for car): ");
  Serial.println(WiFi.softAPmacAddress());
  Serial.print("STA (use for glove): ");
  Serial.println(WiFi.macAddress());
  WiFi.mode(WIFI_OFF);
}
void loop() { delay(1000); }
