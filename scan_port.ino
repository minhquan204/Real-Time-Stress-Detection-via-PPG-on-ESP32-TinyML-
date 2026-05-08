#include <Wire.h>

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(21, 22);
  
  Serial.println("Scanning I2C...");
  int found = 0;
  
  for(byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    byte error = Wire.endTransmission();
    
    if(error == 0) {
      Serial.printf("Thay thiet bi tai dia chi: 0x%02X\n", addr);
      found++;
    }
  }
  
  if(found == 0)
    Serial.println("Khong thay thiet bi nao! Kiem tra lai day.");
  else
    Serial.printf("Tong cong: %d thiet bi\n", found);
}

void loop() {}