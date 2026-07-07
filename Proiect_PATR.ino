#include <Arduino_FreeRTOS.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "max6675.h"

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// ================== CONFIGURARE ==================
const int RELAY_FAN_ON  = LOW;   
const int RELAY_FAN_OFF = HIGH;  

// LIMITE CAMERA 3
const float TEMP_MIN_R3 = 25.0; 
const float TEMP_MAX_R3 = 30.0; 
const int MAX_POWER_R3 = 180; // Putere limitata pt siguranta

// ================== PINI ==================
#define R1 22
int colPins[4] = {30, 31, 32, 33};

// CAMERA 1
const int pinPWM1 = 6;
const int pinFan1 = 7; 
const int pinPot1 = A0;
const int s1_SCK = 4; const int s1_CS = 5; const int s1_SO = 3;

// CAMERA 2
const int pinPWM2 = 8;
const int pinFan2 = 9; 
const int pinPot2 = A1;
const int s2_SCK = 10; const int s2_CS = 11; const int s2_SO = 12;

// CAMERA 3 (AUTO)
// Folosim pini digitali standard pt a evita interferente SPI Hardware
const int pinPWM3 = 44; 
const int pinFan3 = 45; 
const int s3_SCK = 35; 
const int s3_CS  = 36; 
const int s3_SO  = 37;

// Senzori
MAX6675 thermocouple1(s1_SCK, s1_CS, s1_SO);
MAX6675 thermocouple2(s2_SCK, s2_CS, s2_SO);
MAX6675 thermocouple3(s3_SCK, s3_CS, s3_SO);

enum Mode { STANDBY, HEAT, COOL, AUTO }; 
enum Key { NONE, S1, S2, S3, S4 };

struct RoomData {
  Mode mode;
  float currentTemp;
  float targetTemp;
  int pwmOutput;
};

RoomData rooms[3]; 
bool systemPower = false;
int activeRoomView = 0; 
const float Kp = 5.0;

// Variabile pentru filtrare (Smoothing) Camera 3
float tempHistory[10]; // Pastram ultimele 10 valori
int readIndex = 0;
float total = 0;
bool firstRun = true;

// --- KEYPAD ---
Key scanKeypad() {
  digitalWrite(R1, LOW);
  for (int c = 0; c < 4; c++) {
    if (digitalRead(colPins[c]) == LOW) {
      digitalWrite(R1, HIGH);
      return (Key)(c + 1);
    }
  }
  digitalWrite(R1, HIGH);
  return NONE;
}

void handleKey(Key k) {
  switch (k) {
    case S1: 
      systemPower = !systemPower;
      if (!systemPower) {
        for(int i=0; i<3; i++) rooms[i].mode = STANDBY;
        analogWrite(pinPWM1, 0); digitalWrite(pinFan1, RELAY_FAN_OFF); 
        analogWrite(pinPWM2, 0); digitalWrite(pinFan2, RELAY_FAN_OFF); 
        analogWrite(pinPWM3, 0); digitalWrite(pinFan3, RELAY_FAN_OFF);
      } else {
        rooms[2].mode = AUTO; 
      }
      break;
    case S2: 
      if (systemPower && activeRoomView < 2) 
        rooms[activeRoomView].mode = (rooms[activeRoomView].mode == HEAT ? STANDBY : HEAT);
      break;
    case S3: 
      if (systemPower && activeRoomView < 2) 
        rooms[activeRoomView].mode = (rooms[activeRoomView].mode == COOL ? STANDBY : COOL);
      break;
    case S4: 
      if (systemPower) {
        activeRoomView++;
        if (activeRoomView > 2) activeRoomView = 0;
      }
      break;
  }
}

// --- TASK TEMP (CU FILTRARE PT CAMERA 3) ---
void TaskTemperature(void*) {
  // Initializare buffer
  for (int i = 0; i < 10; i++) tempHistory[i] = 0;

  for (;;) {
    if (systemPower) {
      // --- C1 ---
      float t1 = thermocouple1.readCelsius();
      if (!isnan(t1)) rooms[0].currentTemp = t1;
      vTaskDelay(pdMS_TO_TICKS(100));

      // --- C2 ---
      float t2 = thermocouple2.readCelsius();
      if (!isnan(t2)) rooms[1].currentTemp = t2;
      vTaskDelay(pdMS_TO_TICKS(100));

      // --- C3 (FILTRATA) ---
      float t3_raw = thermocouple3.readCelsius();
      
      if (!isnan(t3_raw) && t3_raw > 0.0 && t3_raw < 500.0) {
        // Daca e prima rulare, umplem tot bufferul cu valoarea citita ca sa nu plecam de la 0
        if (firstRun) {
          for(int i=0; i<10; i++) tempHistory[i] = t3_raw;
          total = t3_raw * 10;
          firstRun = false;
        }

        // Scadem valoarea veche din total
        total = total - tempHistory[readIndex];
        // Adaugam valoarea noua
        tempHistory[readIndex] = t3_raw;
        // Adaugam noua valoare la total
        total = total + tempHistory[readIndex];
        // Avansam indexul
        readIndex = readIndex + 1;
        if (readIndex >= 10) readIndex = 0;

        // Calculam media
        rooms[2].currentTemp = total / 10.0;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(400)); 
  }
}

// --- TASK CONTROL ---
void TaskControl(void*) {
  for (;;) {
    if (!systemPower) {
       vTaskDelay(pdMS_TO_TICKS(200));
       continue;
    }

    rooms[0].targetTemp = map(analogRead(pinPot1), 0, 1023, 20, 120);
    rooms[1].targetTemp = map(analogRead(pinPot2), 0, 1023, 20, 120);
    
    // === C1 & C2: PID + AUTO STANDBY ===
    for (int i = 0; i < 2; i++) { 
      if (rooms[i].mode == HEAT && rooms[i].currentTemp >= rooms[i].targetTemp) {
          rooms[i].mode = STANDBY; 
          rooms[i].pwmOutput = 0;
      }
      else if (rooms[i].mode == HEAT) {
        float error = rooms[i].targetTemp - rooms[i].currentTemp;
        int pwmCalc = (int)(Kp * error);
        rooms[i].pwmOutput = constrain(pwmCalc, 0, 255);
      } else {
        rooms[i].pwmOutput = 0;
      }
    }

    // Hardware C1 & C2
    if (rooms[0].mode == HEAT) { analogWrite(pinPWM1, rooms[0].pwmOutput); digitalWrite(pinFan1, RELAY_FAN_OFF); }
    else if (rooms[0].mode == COOL) { analogWrite(pinPWM1, 0); digitalWrite(pinFan1, RELAY_FAN_ON); }
    else { analogWrite(pinPWM1, 0); digitalWrite(pinFan1, RELAY_FAN_OFF); }

    if (rooms[1].mode == HEAT) { analogWrite(pinPWM2, rooms[1].pwmOutput); digitalWrite(pinFan2, RELAY_FAN_OFF); }
    else if (rooms[1].mode == COOL) { analogWrite(pinPWM2, 0); digitalWrite(pinFan2, RELAY_FAN_ON); }
    else { analogWrite(pinPWM2, 0); digitalWrite(pinFan2, RELAY_FAN_OFF); }

    // === C3: LOGICA AUTO CU PROTECTIE ===
    float t3 = rooms[2].currentTemp;

    // Protectie critica: daca media e peste 100 sau sub 1 (senzor deconectat) -> STOP
    if (t3 < 1.0 || t3 > 100.0) {
       analogWrite(pinPWM3, 0);              
       digitalWrite(pinFan3, RELAY_FAN_OFF); 
       rooms[2].pwmOutput = 0; 
    }
    else if (t3 < TEMP_MIN_R3) {
       // HEAT
       analogWrite(pinPWM3, MAX_POWER_R3);            
       digitalWrite(pinFan3, RELAY_FAN_OFF); 
       rooms[2].pwmOutput = MAX_POWER_R3;             
    } 
    else if (t3 > TEMP_MAX_R3) {
       // COOL
       analogWrite(pinPWM3, 0);              
       digitalWrite(pinFan3, RELAY_FAN_ON);  
       rooms[2].pwmOutput = -1;              
    } 
    else {
       // STANDBY (25-30)
       analogWrite(pinPWM3, 0);              
       digitalWrite(pinFan3, RELAY_FAN_OFF); 
       rooms[2].pwmOutput = 0;               
    }

    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// --- TASK OLED ---
void TaskOLED(void*) {
  for (;;) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);

    if (!systemPower) {
      display.setTextSize(2);
      display.setCursor(10, 25);
      display.print("SYS OFF");
    } else {
      display.setTextSize(1);
      display.setCursor(0, 0);
      display.print("ROOM: "); display.print(activeRoomView + 1); 
      
      display.setCursor(60, 0);
      if (activeRoomView == 2) display.print("AUTO");
      else {
          Mode m = rooms[activeRoomView].mode;
          display.print(m == HEAT ? "HEAT" : m == COOL ? "COOL" : "STBY");
      }

      display.setCursor(0, 16);
      display.print("Real: "); display.print(rooms[activeRoomView].currentTemp, 1); display.print(" C");

      display.setCursor(0, 32);
      if (activeRoomView == 2) {
          display.print("Range: 25-30 C");
      } else {
          display.print("Set : "); display.print(rooms[activeRoomView].targetTemp, 0); display.print(" C");
      }

      display.setCursor(0, 48);
      
      if (activeRoomView < 2) {
          display.print("PWR : ");
          int p = rooms[activeRoomView].pwmOutput;
          display.print(p); display.print(" ");
          display.drawRect(70, 48, 50, 8, SSD1306_WHITE);
          display.fillRect(70, 48, map(p, 0, 255, 0, 50), 8, SSD1306_WHITE);
      } else {
          display.print("Sts : ");
          int status = rooms[2].pwmOutput;
          if (rooms[2].currentTemp > 100 || rooms[2].currentTemp < 1.0) display.print("SENSOR ERR");
          else if (status > 0) display.print("HEATING");
          else if (status == -1) display.print("COOLING");
          else display.print("OK (STBY)");
      }
    }
    display.display();
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

void TaskKeys(void*) {
  static Key lastStable = NONE;
  static Key lastRead = NONE;
  static uint32_t tChange = 0;
  for (;;) {
    Key k = scanKeypad();
    if (k != lastRead) { lastRead = k; tChange = millis(); }
    if ((millis() - tChange) > 50) {
      if (k != lastStable) {
        lastStable = k;
        if (k != NONE) handleKey(k);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void setup() {
  pinMode(R1, OUTPUT); digitalWrite(R1, HIGH);
  for (int i = 0; i < 4; i++) pinMode(colPins[i], INPUT_PULLUP);

  pinMode(pinPWM1, OUTPUT); pinMode(pinFan1, OUTPUT); 
  pinMode(pinPWM2, OUTPUT); pinMode(pinFan2, OUTPUT); 
  pinMode(pinPWM3, OUTPUT); pinMode(pinFan3, OUTPUT);

  digitalWrite(pinFan1, RELAY_FAN_OFF); 
  digitalWrite(pinFan2, RELAY_FAN_OFF); 
  digitalWrite(pinFan3, RELAY_FAN_OFF); 
  
  analogWrite(pinPWM1, 0);
  analogWrite(pinPWM2, 0);
  analogWrite(pinPWM3, 0);

  Wire.begin();
  display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  
  for(int i=0; i<3; i++) {
    rooms[i].mode = STANDBY;
    rooms[i].targetTemp = 25.0;
    rooms[i].pwmOutput = 0;
  }
  rooms[2].mode = AUTO;

  xTaskCreate(TaskTemperature, "TEMP", 256, NULL, 2, NULL); 
  xTaskCreate(TaskControl,     "CTRL", 256, NULL, 2, NULL);
  xTaskCreate(TaskOLED,        "OLED", 256, NULL, 1, NULL);
  xTaskCreate(TaskKeys,        "KEYS", 128, NULL, 2, NULL);

  vTaskStartScheduler();
}

void loop() {}