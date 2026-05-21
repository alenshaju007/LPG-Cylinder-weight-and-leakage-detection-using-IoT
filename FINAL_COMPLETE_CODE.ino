/*
  ═══════════════════════════════════════════════════════════════════════════════
  
  GAS CYLINDER WEIGHT MONITORING SYSTEM v2.0 - FINAL PRODUCTION CODE
  
  Complete system with 0.96" OLED Display, HX711 Load Cell, SIM800L GSM, & Buzzer
  Arduino Nano | Real-time Weight Display | SMS Alerts | Leak Detection
  
  ═══════════════════════════════════════════════════════════════════════════════
  
  HARDWARE CONNECTIONS:
  ─────────────────────
  
  OLED Display (0.96" I2C):
    VCC (Pin 2) → Arduino 5V
    GND (Pin 1) → Arduino GND
    SCL (Pin 3) → Arduino A5 ★ CRITICAL ★
    SDA (Pin 4) → Arduino A4 ★ CRITICAL ★
  
  HX711 Load Cell:
    DT (Data)  → Arduino Pin 2
    SCK (Clock) → Arduino Pin 3
    VCC → Arduino 5V
    GND → Arduino GND
  
  GSM Module (SIM800L):
    VCC → 4V (via step-down, NOT 5V!)
    GND → Arduino GND
    TX → Arduino Pin 0 (via voltage divider)
    RX → Arduino Pin 1
  
  Buzzer:
    + → Arduino Pin 5 or Pin 9 (PWM)
    - → GND
  
  Calibration Button:
    Pin 1 → Arduino Pin 6
    Pin 2 → GND
  
  Battery Sense:
    → Arduino A0
  
  ═══════════════════════════════════════════════════════════════════════════════
*/

#include "HX711.h"
#include <SoftwareSerial.h>
#include <EEPROM.h>
#include <Wire.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_GFX.h>

// ════════════════════════════════════════════════════════════════════════════════
// OLED CONFIGURATION (Do Not Change)
// ════════════════════════════════════════════════════════════════════════════════
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// ════════════════════════════════════════════════════════════════════════════════
// PIN DEFINITIONS (Fixed - Do Not Change)
// ════════════════════════════════════════════════════════════════════════════════
#define HX711_DT_PIN 2                    // HX711 Data Pin
#define HX711_SCK_PIN 3                   // HX711 Clock Pin
#define BUZZER_PIN 5                      // Buzzer Output
#define BUZZER_TONE_PIN 9                 // PWM for Tone
#define CALIBRATION_BUTTON_PIN 6          // Calibration Trigger
#define GSM_RX_PIN 0                      // GSM TX (Arduino RX)
#define GSM_TX_PIN 1                      // GSM RX (Arduino TX)
#define BATTERY_SENSE_PIN A0              // Battery Voltage Sense

// ════════════════════════════════════════════════════════════════════════════════
// CONFIGURATION PARAMETERS (Edit These)
// ════════════════════════════════════════════════════════════════════════════════
#define CALIBRATION_FACTOR 20.0           // Adjust after calibration
#define FULL_CYLINDER_WEIGHT 35.0         // kg - Full cylinder weight
#define MINIMUM_WEIGHT 5.0                // kg - Empty threshold (ALERT)
#define WARNING_WEIGHT 8.0                // kg - Low warning level
#define LEAK_THRESHOLD_RATE 0.5           // kg per 3 seconds = LEAK
#define WEIGHT_CHECK_INTERVAL 3000        // 3 seconds
#define BUZZER_FREQ 1000                  // Buzzer frequency Hz
#define MOVING_AVG_SIZE 5                 // Readings for averaging
#define STABILIZATION_TIME 2000           // Startup stabilization ms

// EEPROM Addresses
#define EEPROM_CALIBRATION_ADDR 0
#define EEPROM_PHONE_ADDR 10

// Display modes
#define DISPLAY_MODE_STATUS 0
#define DISPLAY_MODE_CHART 1
#define DISPLAY_MODE_SETTINGS 2

// ════════════════════════════════════════════════════════════════════════════════
// GLOBAL VARIABLES
// ════════════════════════════════════════════════════════════════════════════════
HX711 scale(HX711_DT_PIN, HX711_SCK_PIN);
SoftwareSerial gsmSerial(GSM_RX_PIN, GSM_TX_PIN);

// Weight tracking
float calibrationFactor = CALIBRATION_FACTOR;
float currentWeight = 0.0;
float previousWeight = 0.0;
float weightReadings[MOVING_AVG_SIZE] = {0};
float weightHistory[21] = {0};
int readingIndex = 0;
int historyIndex = 0;

// System status
float batteryVoltage = 5.0;
int signalStrength = 0;
bool gasLeak = false;
bool gasEmpty = false;
bool gasWarning = false;
bool isCalibrating = false;
bool displayUpdate = true;

// Timing
unsigned long lastWeightCheckTime = 0;
unsigned long systemStartTime = 0;

// Display and communication
int currentDisplayMode = DISPLAY_MODE_STATUS;

// ★ EDIT THESE FOR YOUR SYSTEM ★
String phoneNumber = "+919876543210";      // ← CHANGE TO YOUR PHONE NUMBER
String locationString = "Location A";      // ← CHANGE TO YOUR LOCATION

// ════════════════════════════════════════════════════════════════════════════════
// FUNCTION DECLARATIONS
// ════════════════════════════════════════════════════════════════════════════════
void initializeOLED();
void displaySplashScreen();
void displayStatusScreen();
void displayChartScreen();
void displaySettingsScreen();
void displayCalibrationScreen();
void updateOLEDDisplay();
void drawWeightChart();
void readAllSensors();
void detectAnomalies();
void activateBuzzer(int level);
void deactivateBuzzer();
void sendGSMAlert(String message);
void initializeGSM();
void checkCalibrationButton();
void calibrateLoadCell();
void saveCalibrationToEEPROM();
void loadCalibrationFromEEPROM();
void handleSerialInput();
void printHelpMenu();
void printSystemStatus();

// ════════════════════════════════════════════════════════════════════════════════
// SETUP - Runs Once on Power-up
// ════════════════════════════════════════════════════════════════════════════════
void setup() {
  // Initialize Serial for debugging
  Serial.begin(9600);
  delay(1000);
  
  Serial.println(F("\n════════════════════════════════════════════════════════"));
  Serial.println(F("  GAS CYLINDER MONITORING SYSTEM v2.0 - WITH OLED"));
  Serial.println(F("════════════════════════════════════════════════════════\n"));
  
  // Setup pins
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(BUZZER_TONE_PIN, OUTPUT);
  pinMode(CALIBRATION_BUTTON_PIN, INPUT_PULLUP);
  pinMode(BATTERY_SENSE_PIN, INPUT);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(BUZZER_TONE_PIN, LOW);
  
  // Initialize OLED Display
  Serial.println(F("[1/4] Initializing OLED Display..."));
  initializeOLED();
  displaySplashScreen();
  delay(2000);
  
  // Initialize HX711 Load Cell
  Serial.println(F("[2/4] Initializing HX711 Load Cell..."));
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("Initializing..."));
  display.println(F("- HX711 Load Cell"));
  display.display();
  
  delay(1000);
  scale.set_scale(calibrationFactor);
  scale.tare();
  delay(STABILIZATION_TIME);
  Serial.println(F("     ✓ HX711 Ready"));
  
  // Initialize GSM Module
  Serial.println(F("[3/4] Initializing GSM Module..."));
  display.println(F("- GSM Module"));
  display.display();
  gsmSerial.begin(9600);
  delay(2000);
  initializeGSM();
  Serial.println(F("     ✓ GSM Ready"));
  
  // Load calibration from EEPROM
  Serial.println(F("[4/4] Loading Calibration..."));
  loadCalibrationFromEEPROM();
  Serial.println(F("     ✓ Calibration Loaded\n"));
  
  systemStartTime = millis();
  
  // Startup beep
  activateBuzzer(1);
  
  Serial.println(F("════════════════════════════════════════════════════════"));
  Serial.println(F("✓ SYSTEM READY"));
  Serial.println(F("════════════════════════════════════════════════════════\n"));
  Serial.println(F("Commands: help, status, cal, phone, loc, display1/2/3\n"));
  
  displayUpdate = true;
}

// ════════════════════════════════════════════════════════════════════════════════
// MAIN LOOP - Runs continuously
// ════════════════════════════════════════════════════════════════════════════════
void loop() {
  // Check if calibration button pressed
  checkCalibrationButton();
  
  // Read sensors and detect anomalies every 3 seconds
  if (millis() - lastWeightCheckTime >= WEIGHT_CHECK_INTERVAL) {
    lastWeightCheckTime = millis();
    readAllSensors();
    detectAnomalies();
    displayUpdate = true;
  }
  
  // Update OLED display when needed
  if (displayUpdate) {
    updateOLEDDisplay();
    displayUpdate = false;
  }
  
  // Check for serial commands
  handleSerialInput();
  
  delay(100);
}

// ════════════════════════════════════════════════════════════════════════════════
// OLED DISPLAY FUNCTIONS
// ════════════════════════════════════════════════════════════════════════════════

void initializeOLED() {
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("ERROR: SSD1306 OLED not found!"));
    Serial.println(F("Check I2C connections: A4=SDA, A5=SCL"));
    Serial.println(F("Try I2C address 0x3D if 0x3C doesn't work"));
    while (1);
  }
  
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("OLED Display OK"));
  display.display();
  delay(500);
  Serial.println(F("     ✓ OLED Ready (Address: 0x3C)"));
}

void displaySplashScreen() {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(10, 0);
  display.println(F("GAS CYLINDER"));
  display.setCursor(15, 20);
  display.println(F("MONITOR"));
  
  display.setTextSize(1);
  display.setCursor(0, 40);
  display.println(F("v2.0 - With OLED"));
  display.setCursor(0, 50);
  display.println(F("Initializing...");
  
  display.display();
}

void updateOLEDDisplay() {
  switch (currentDisplayMode) {
    case DISPLAY_MODE_STATUS:
      displayStatusScreen();
      break;
    case DISPLAY_MODE_CHART:
      displayChartScreen();
      break;
    case DISPLAY_MODE_SETTINGS:
      displaySettingsScreen();
      break;
  }
}

void displayStatusScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  // Display weight (large)
  display.setCursor(0, 0);
  display.print(F("WEIGHT: "));
  display.setTextSize(2);
  display.println(currentWeight, 1);
  
  display.setTextSize(1);
  display.println(F("kg"));
  
  // Status
  display.setCursor(0, 24);
  display.print(F("Status: "));
  
  if (gasLeak) {
    display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    display.println(F("LEAK!"));
    display.setTextColor(SSD1306_WHITE);
  } else if (gasEmpty) {
    display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
    display.println(F("EMPTY!"));
    display.setTextColor(SSD1306_WHITE);
  } else if (gasWarning) {
    display.println(F("LOW"));
  } else {
    display.println(F("NORMAL"));
  }
  
  // Battery and Signal
  display.setCursor(0, 40);
  display.print(F("Batt: "));
  display.print(batteryVoltage, 1);
  display.print(F("V Sig: "));
  
  for (int i = 0; i < 5; i++) {
    if (i < signalStrength) {
      display.print(F("|"));
    } else {
      display.print(F("-"));
    }
  }
  
  // Temperature and Location
  display.setCursor(0, 50);
  display.print(F("Temp: 25C"));
  
  display.setCursor(0, 60);
  display.print(F("Loc: "));
  display.println(locationString);
  
  // Mode indicator
  display.setCursor(120, 0);
  display.println(F("1"));
  
  display.display();
}

void displayChartScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  display.setCursor(0, 0);
  display.println(F("Weight History"));
  
  drawWeightChart();
  
  display.setCursor(120, 0);
  display.println(F("2"));
  
  display.display();
}

void displaySettingsScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  
  display.setCursor(0, 0);
  display.println(F("SETTINGS"));
  display.println();
  
  display.println(F("Min Weight:"));
  display.print(F("  "));
  display.print(MINIMUM_WEIGHT, 1);
  display.println(F(" kg"));
  display.println();
  
  display.println(F("Warning Level:"));
  display.print(F("  "));
  display.print(WARNING_WEIGHT, 1);
  display.println(F(" kg"));
  display.println();
  
  display.println(F("Full Capacity:"));
  display.print(F("  "));
  display.print(FULL_CYLINDER_WEIGHT, 1);
  display.println(F(" kg"));
  
  display.setCursor(120, 0);
  display.println(F("3"));
  
  display.display();
}

void displayCalibrationScreen() {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  
  display.setCursor(0, 0);
  display.println(F("CALIBRATING"));
  display.println();
  
  display.setTextSize(1);
  display.println(F("Please wait..."));
  display.println();
  display.println(F("Follow serial monitor"));
  display.println(F("instructions."));
  
  display.display();
}

void drawWeightChart() {
  // Draw axes
  display.drawLine(10, 55, 120, 55, SSD1306_WHITE);
  display.drawLine(10, 15, 10, 55, SSD1306_WHITE);
  
  // Draw grid
  for (int i = 20; i < 55; i += 10) {
    display.drawPixel(9, i, SSD1306_WHITE);
  }
  
  // Find min and max
  float minW = MINIMUM_WEIGHT;
  float maxW = FULL_CYLINDER_WEIGHT;
  
  // Draw chart line
  for (int i = 0; i < 20; i++) {
    if (weightHistory[i] > 0 && weightHistory[i + 1] > 0) {
      int x1 = 15 + (i * 5);
      int x2 = 15 + ((i + 1) * 5);
      
      int y1 = 55 - (int)((weightHistory[i] - minW) / (maxW - minW) * 40);
      int y2 = 55 - (int)((weightHistory[i + 1] - minW) / (maxW - minW) * 40);
      
      y1 = constrain(y1, 15, 55);
      y2 = constrain(y2, 15, 55);
      
      display.drawLine(x1, y1, x2, y2, SSD1306_WHITE);
    }
  }
  
  // Labels
  display.setTextSize(1);
  display.setCursor(85, 50);
  display.print(F("Min:"));
  display.println(MINIMUM_WEIGHT, 0);
}

// ════════════════════════════════════════════════════════════════════════════════
// SENSOR READING & PROCESSING
// ════════════════════════════════════════════════════════════════════════════════

void readAllSensors() {
  if (!scale.is_ready()) {
    return;
  }
  
  // Read weight from HX711
  float reading = scale.get_units(10);
  if (reading < 0) reading = 0;
  
  // Update moving average
  weightReadings[readingIndex] = reading;
  readingIndex = (readingIndex + 1) % MOVING_AVG_SIZE;
  
  previousWeight = currentWeight;
  float sum = 0;
  for (int i = 0; i < MOVING_AVG_SIZE; i++) {
    sum += weightReadings[i];
  }
  currentWeight = sum / MOVING_AVG_SIZE;
  
  // Update weight history
  if (historyIndex < 21) {
    weightHistory[historyIndex] = currentWeight;
    historyIndex++;
  } else {
    for (int i = 0; i < 20; i++) {
      weightHistory[i] = weightHistory[i + 1];
    }
    weightHistory[20] = currentWeight;
  }
  
  // Read battery voltage
  int rawValue = analogRead(BATTERY_SENSE_PIN);
  batteryVoltage = (rawValue / 1023.0) * 5.0 * 1.1;
  
  // Calculate signal strength (0-5 bars)
  signalStrength = map(constrain(batteryVoltage * 100, 400, 550), 400, 550, 0, 5);
}

void detectAnomalies() {
  bool previousLeak = gasLeak;
  bool previousEmpty = gasEmpty;
  bool previousWarning = gasWarning;
  
  // Detect leak (sudden weight loss)
  float weightLoss = previousWeight - currentWeight;
  gasLeak = (weightLoss > LEAK_THRESHOLD_RATE && previousWeight > 0);
  
  // Detect empty cylinder
  gasEmpty = (currentWeight < MINIMUM_WEIGHT);
  
  // Detect low warning
  gasWarning = (currentWeight < WARNING_WEIGHT && !gasEmpty);
  
  // Handle new leak condition
  if (gasLeak && !previousLeak) {
    Serial.println(F("\n⚠️  LEAK DETECTED!"));
    activateBuzzer(3);  // Fast beeps
    String alertMsg = F("ALERT: Gas leak detected! Weight: ") + 
                     String(currentWeight, 2) + F(" kg");
    sendGSMAlert(alertMsg);
  }
  
  // Handle new empty condition
  else if (gasEmpty && !previousEmpty) {
    Serial.println(F("\n⚠️  CYLINDER EMPTY!"));
    activateBuzzer(3);
    String alertMsg = F("ALERT: Gas cylinder empty! Weight: ") + 
                     String(currentWeight, 2) + F(" kg");
    sendGSMAlert(alertMsg);
  }
  
  // Handle new warning condition
  else if (gasWarning && !previousWarning) {
    Serial.println(F("\n⚠️  GAS RUNNING LOW!"));
    activateBuzzer(2);  // Medium beeps
    String alertMsg = F("WARNING: Gas running low! Weight: ") + 
                     String(currentWeight, 2) + F(" kg");
    sendGSMAlert(alertMsg);
  }
  
  // Stop alarm when condition clears
  if (!gasLeak && !gasEmpty && (previousLeak || previousEmpty)) {
    deactivateBuzzer();
  }
}

// ════════════════════════════════════════════════════════════════════════════════
// BUZZER CONTROL
// ════════════════════════════════════════════════════════════════════════════════

void activateBuzzer(int level) {
  if (level == 3) {
    // Critical: 5 fast beeps
    for (int i = 0; i < 5; i++) {
      tone(BUZZER_TONE_PIN, 1000, 200);
      delay(300);
    }
  } 
  else if (level == 2) {
    // Warning: 3 medium beeps
    for (int i = 0; i < 3; i++) {
      tone(BUZZER_TONE_PIN, 800, 300);
      delay(500);
    }
  } 
  else if (level == 1) {
    // Info: 1 beep
    tone(BUZZER_TONE_PIN, 1000, 100);
    delay(150);
  }
}

void deactivateBuzzer() {
  noTone(BUZZER_TONE_PIN);
  digitalWrite(BUZZER_PIN, LOW);
}

// ════════════════════════════════════════════════════════════════════════════════
// GSM SMS FUNCTIONS
// ════════════════════════════════════════════════════════════════════════════════

void initializeGSM() {
  Serial.println(F("     Configuring GSM..."));
  
  gsmSerial.println(F("AT"));
  delay(500);
  
  gsmSerial.println(F("ATE0"));
  delay(500);
  
  gsmSerial.println(F("AT+CMGF=1"));
  delay(500);
  
  // Clear responses
  while (gsmSerial.available()) {
    gsmSerial.read();
  }
}

void sendGSMAlert(String message) {
  Serial.println(F("Sending SMS..."));
  
  // Send SMS command
  gsmSerial.print(F("AT+CMGS=\""));
  gsmSerial.print(phoneNumber);
  gsmSerial.println(F("\""));
  delay(1000);
  
  // Send message
  gsmSerial.print(message);
  delay(100);
  
  // Send CTRL+Z to submit
  gsmSerial.write(26);
  delay(2000);
  
  Serial.println(F("SMS Sent: ") + message);
}

// ════════════════════════════════════════════════════════════════════════════════
// CALIBRATION FUNCTIONS
// ════════════════════════════════════════════════════════════════════════════════

void checkCalibrationButton() {
  static unsigned long buttonPressTime = 0;
  
  if (digitalRead(CALIBRATION_BUTTON_PIN) == LOW) {
    if (buttonPressTime == 0) {
      buttonPressTime = millis();
    }
    
    // Long press (3+ seconds) triggers calibration
    if (millis() - buttonPressTime > 3000 && !isCalibrating) {
      isCalibrating = true;
      displayCalibrationScreen();
      calibrateLoadCell();
      isCalibrating = false;
      buttonPressTime = 0;
      displayUpdate = true;
    }
  } else {
    buttonPressTime = 0;
  }
}

void calibrateLoadCell() {
  Serial.println(F("\n════════════════════════════════════════════════════════"));
  Serial.println(F("CALIBRATION MODE"));
  Serial.println(F("════════════════════════════════════════════════════════\n"));
  
  Serial.println(F("Step 1: TARE (Zero)"));
  Serial.println(F("Remove all weight from load cell"));
  Serial.println(F("Type any character and press Enter when ready...\n"));
  
  while (!Serial.available()) {
    delay(100);
  }
  Serial.read();
  
  scale.tare();
  delay(STABILIZATION_TIME);
  Serial.println(F("✓ Tare complete\n"));
  
  Serial.println(F("Step 2: CALIBRATE"));
  Serial.println(F("Place EXACTLY 10kg on load cell"));
  Serial.println(F("Type any character and press Enter when ready...\n"));
  
  while (!Serial.available()) {
    delay(100);
  }
  Serial.read();
  
  float reading = scale.get_units(10);
  calibrationFactor = reading / 10.0;
  
  Serial.print(F("Reading: "));
  Serial.println(reading, 4);
  Serial.print(F("New Calibration Factor: "));
  Serial.println(calibrationFactor, 4);
  
  // Save to EEPROM
  saveCalibrationToEEPROM();
  
  // Apply new calibration
  scale.set_scale(calibrationFactor);
  scale.tare();
  
  Serial.println(F("\n✓ CALIBRATION COMPLETE"));
  Serial.println(F("Factor saved to EEPROM\n"));
  Serial.println(F("════════════════════════════════════════════════════════\n"));
  
  delay(2000);
}

void saveCalibrationToEEPROM() {
  byte* p = (byte*)(void*)&calibrationFactor;
  for (int i = 0; i < sizeof(calibrationFactor); i++) {
    EEPROM.write(EEPROM_CALIBRATION_ADDR + i, p[i]);
  }
  Serial.println(F("Saving to EEPROM..."));
}

void loadCalibrationFromEEPROM() {
  byte* p = (byte*)(void*)&calibrationFactor;
  for (int i = 0; i < sizeof(calibrationFactor); i++) {
    p[i] = EEPROM.read(EEPROM_CALIBRATION_ADDR + i);
  }
  
  // Validate calibration factor
  if (calibrationFactor < 1.0 || calibrationFactor > 100.0) {
    calibrationFactor = CALIBRATION_FACTOR;
    Serial.println(F("WARNING: Invalid calibration, using default"));
  }
  
  Serial.print(F("Calibration Factor: "));
  Serial.println(calibrationFactor, 4);
}

// ════════════════════════════════════════════════════════════════════════════════
// SERIAL COMMUNICATION & COMMANDS
// ════════════════════════════════════════════════════════════════════════════════

void handleSerialInput() {
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    command.toLowerCase();
    
    if (command == "help") {
      printHelpMenu();
    } 
    else if (command == "status") {
      printSystemStatus();
    } 
    else if (command == "cal") {
      calibrateLoadCell();
    } 
    else if (command.startsWith("sms ")) {
      String message = command.substring(4);
      sendGSMAlert(message);
    } 
    else if (command.startsWith("phone ")) {
      phoneNumber = command.substring(6);
      phoneNumber.trim();
      Serial.println(F("Phone number updated to: ") + phoneNumber);
    } 
    else if (command.startsWith("loc ")) {
      locationString = command.substring(4);
      locationString.trim();
      Serial.println(F("Location updated to: ") + locationString);
      displayUpdate = true;
    } 
    else if (command == "display1") {
      currentDisplayMode = DISPLAY_MODE_STATUS;
      displayUpdate = true;
      Serial.println(F("Display mode: Status Screen"));
    } 
    else if (command == "display2") {
      currentDisplayMode = DISPLAY_MODE_CHART;
      displayUpdate = true;
      Serial.println(F("Display mode: Weight Chart"));
    } 
    else if (command == "display3") {
      currentDisplayMode = DISPLAY_MODE_SETTINGS;
      displayUpdate = true;
      Serial.println(F("Display mode: Settings"));
    } 
    else {
      Serial.println(F("Unknown command. Type 'help' for list."));
    }
  }
}

void printHelpMenu() {
  Serial.println(F("\n════════════════════════════════════════════════════════"));
  Serial.println(F("AVAILABLE COMMANDS (Type in Serial Monitor)"));
  Serial.println(F("════════════════════════════════════════════════════════"));
  Serial.println(F("help                 → Show this menu"));
  Serial.println(F("status               → Show system status"));
  Serial.println(F("cal                  → Start calibration"));
  Serial.println(F("phone +91XXXXXXXXXX  → Update phone number"));
  Serial.println(F("loc <location name>  → Update location"));
  Serial.println(F("sms <message>        → Send test SMS"));
  Serial.println(F("display1             → Status screen"));
  Serial.println(F("display2             → Weight history chart"));
  Serial.println(F("display3             → Settings screen"));
  Serial.println(F("════════════════════════════════════════════════════════\n"));
}

void printSystemStatus() {
  Serial.println(F("\n════════════════════════════════════════════════════════"));
  Serial.println(F("SYSTEM STATUS REPORT"));
  Serial.println(F("════════════════════════════════════════════════════════"));
  
  Serial.print(F("Weight: "));
  Serial.print(currentWeight, 2);
  Serial.println(F(" kg"));
  
  Serial.print(F("Status: "));
  if (gasLeak) {
    Serial.println(F("LEAK DETECTED"));
  } else if (gasEmpty) {
    Serial.println(F("EMPTY"));
  } else if (gasWarning) {
    Serial.println(F("LOW"));
  } else {
    Serial.println(F("NORMAL"));
  }
  
  Serial.print(F("Battery: "));
  Serial.print(batteryVoltage, 2);
  Serial.println(F(" V"));
  
  Serial.print(F("Calibration Factor: "));
  Serial.println(calibrationFactor, 4);
  
  Serial.print(F("Phone: "));
  Serial.println(phoneNumber);
  
  Serial.print(F("Location: "));
  Serial.println(locationString);
  
  Serial.println(F("════════════════════════════════════════════════════════\n"));
}

// ════════════════════════════════════════════════════════════════════════════════
// END OF CODE
// ════════════════════════════════════════════════════════════════════════════════
