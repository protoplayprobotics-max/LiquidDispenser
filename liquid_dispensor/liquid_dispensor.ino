#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <EEPROM.h>
#include <avr/wdt.h>

// ------------------ Configuration ------------------
#define DEBUG_MODE true

// ------------------ Pins ------------------
const uint8_t FLOW_PIN = 2;
const uint8_t ENA_PWM_PIN = 9;
const uint8_t IN1_PIN = 7;
const uint8_t IN2_PIN = 6;
const uint8_t BUTTON_PIN = 3;
const uint8_t STOP_BUTTON_PIN = 4;
const uint8_t POT_PIN = A0;
const uint8_t BUZZER_PIN = 5;

// ------------------ LCD ------------------
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ------------------ Constants ------------------
const float PULSES_PER_LITER = 450.0;
const float DEFAULT_CALIBRATION = 1.0;
const float MIN_CALIBRATION = 0.5;
const float MAX_CALIBRATION = 2.0;

const uint8_t START_PWM = 60;
const uint8_t RUN_PWM = 180;
const uint8_t RAMP_STEP = 10;
const unsigned long RAMP_DELAY_MS = 40;
const unsigned long DISPENSE_TIMEOUT_MS = 45000;
const unsigned long FLOW_TIMEOUT_MS = 5000;
const unsigned long ERROR_AUTO_RESET_MS = 5000;

// ------------------ System States ------------------
enum SystemState { 
  STATE_READY, 
  STATE_DISPENSING, 
  STATE_EMERGENCY_STOP, 
  STATE_ERROR_FLOW, 
  STATE_ERROR_TIMEOUT,
  STATE_CALIBRATION 
};

// ------------------ Global Variables ------------------
volatile unsigned long pulseCount = 0;
volatile bool flowDetected = false;
volatile uint32_t isrPulseTimeMarker = 0;

float CALIBRATION_FACTOR = 1.0;
float pulsesPerML;
SystemState currentState = STATE_READY;
unsigned long stateStartTime = 0;
unsigned long lastFlowPulseTime = 0;
unsigned long lastCalibrationSave = 0;

// ------------------ EEPROM ------------------
const int EEPROM_CALIBRATION = 0;
const int EEPROM_SIGNATURE = 10;
const uint32_t EEPROM_VALID_SIGNATURE = 0xDEADBEEF;

// ================== INTERRUPT SERVICE ROUTINE ==================
void pulseISR() { 
  pulseCount++;
  isrPulseTimeMarker++;  // Safe marker for main loop
  flowDetected = true;
}

// ================== SETUP ==================
void setup() {
  wdt_enable(WDTO_2S);
  Serial.begin(115200);
  
  if (DEBUG_MODE) Serial.println(F("Dispensing System Starting..."));

  initializePins();
  initializeEEPROM();
  initializeLCD();
  
  pulsesPerML = PULSES_PER_LITER / 1000.0;
  
  attachInterrupt(digitalPinToInterrupt(FLOW_PIN), pulseISR, RISING);
  
  beep(1, 100);
  wdt_reset();
}

// ================== MAIN LOOP ==================
void loop() {
  wdt_reset();
  
  // Update flow time from ISR marker
  static uint32_t lastIsrMarker = 0;
  if (isrPulseTimeMarker != lastIsrMarker) {
    lastFlowPulseTime = millis();
    lastIsrMarker = isrPulseTimeMarker;
  }
  
  float selectedML = readPotSmooth();
  bool dispensePressed = isButtonPressed(BUTTON_PIN);
  bool stopPressed = isButtonPressed(STOP_BUTTON_PIN);
  
  handleStateMachine(selectedML, dispensePressed, stopPressed);
  
  if (DEBUG_MODE) handleSerial();
  
  safeDelay(50);
}

// ================== SAFE DELAY ==================
void safeDelay(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    wdt_reset();
    delay(1);
  }
}

// ================== INITIALIZATION ==================
void initializePins() {
  pinMode(ENA_PWM_PIN, OUTPUT);
  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  digitalWrite(IN1_PIN, HIGH);
  digitalWrite(IN2_PIN, LOW);
  analogWrite(ENA_PWM_PIN, 0);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(STOP_BUTTON_PIN, INPUT_PULLUP);
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(POT_PIN, INPUT);
}

void initializeEEPROM() {
  uint32_t sig = EEPROM_readULong(EEPROM_SIGNATURE);
  if (sig == EEPROM_VALID_SIGNATURE) {
    CALIBRATION_FACTOR = EEPROM_readFloat(EEPROM_CALIBRATION);
    if (CALIBRATION_FACTOR < MIN_CALIBRATION || CALIBRATION_FACTOR > MAX_CALIBRATION) {
      CALIBRATION_FACTOR = DEFAULT_CALIBRATION;
    }
  } else {
    CALIBRATION_FACTOR = DEFAULT_CALIBRATION;
    saveCalibration();
  }
}

void initializeLCD() {
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Volume: 10-100mL");
  lcd.setCursor(0,1);
  lcd.print("Ready");
}

// ================== STATE MACHINE ==================
void handleStateMachine(float selectedML, bool dispensePressed, bool stopPressed) {
  static float currentDispenseVolume = 0;
  static bool dispensingStarted = false;
  
  switch (currentState) {
    
    case STATE_READY:
      dispensingStarted = false;
      displayReadyState(selectedML);
      
      if (stopPressed) {
        emergencyStop("STOP BUTTON");
        return;
      }
      
      if (dispensePressed) {
        if (selectedML >= 10.0 && selectedML <= 100.0) {
          currentDispenseVolume = selectedML;
          changeState(STATE_DISPENSING);
          beep(2, 80);
        } else {
          displayTemporaryError("INVALID VOLUME");
          safeDelay(2000);
        }
      }
      break;
      
    case STATE_DISPENSING:
      if (stopPressed) {
        emergencyStop("USER STOPPED");
        return;
      }
      
      displayDispensingState(currentDispenseVolume);
      
      if (!dispensingStarted) {
        dispensingStarted = true;
        bool success = dispenseML(currentDispenseVolume, RUN_PWM);
        
        if (success) {
          changeState(STATE_READY);
          beep(1, 200);
        } else {
          // State already changed in dispenseML on error
        }
      }
      break;
      
    case STATE_EMERGENCY_STOP:
      handleEmergencyStop();
      if (DEBUG_MODE && Serial.available()) {
        String cmd = Serial.readString();
        if (cmd.startsWith("RESET")) {
          softReset();
        }
      }
      break;
      
    case STATE_ERROR_FLOW:
    case STATE_ERROR_TIMEOUT:
      displayErrorState();
      stopPumpImmediate();
      
      if (millis() - stateStartTime > ERROR_AUTO_RESET_MS || (dispensePressed && stopPressed)) {
        changeState(STATE_READY);
      }
      break;
      
    case STATE_CALIBRATION:
      handleCalibrationMode();
      break;
  }
}

// ================== EMERGENCY STOP HANDLER ==================
void handleEmergencyStop() {
  stopPumpImmediate();
  
  // Non-blocking beep that works
  static unsigned long lastBeepTime = 0;
  static uint8_t beepCount = 0;
  
  if (millis() - lastBeepTime > 300) {
    digitalWrite(BUZZER_PIN, beepCount % 2 == 0 ? HIGH : LOW);
    lastBeepTime = millis();
    beepCount++;
  }
  
  lcd.setCursor(0,0);
  lcd.print("EMERGENCY STOP  ");
  lcd.setCursor(0,1);
  lcd.print("PRESS RESET     ");
}

// ================== DISPENSING ==================
bool dispenseML(float requested_ml, uint8_t pwm) {
  if (requested_ml < 10.0 || requested_ml > 100.0) {
    changeState(STATE_ERROR_FLOW);
    return false;
  }
  
  float adjusted_ml = requested_ml * CALIBRATION_FACTOR;
  unsigned long targetPulses = (unsigned long)(adjusted_ml * pulsesPerML + 0.5);
  
  if (targetPulses == 0) {
    changeState(STATE_ERROR_FLOW);
    return false;
  }
  
  // Reset flow monitoring
  noInterrupts();
  pulseCount = 0;
  flowDetected = false;
  interrupts();
  
  startPumpRamp(pwm);
  unsigned long dispenseStartTime = millis();
  unsigned long lastDisplayUpdate = 0;
  
  while (true) {
    wdt_reset();
    
    if (isButtonPressed(STOP_BUTTON_PIN)) {
      emergencyStop("DISPENSE STOPPED");
      return false;
    }
    
    // Safe volatile read
    noInterrupts();
    unsigned long currentPulses = pulseCount;
    bool currentFlowDetected = flowDetected;
    interrupts();
    
    // Update display periodically, not every loop
    if (millis() - lastDisplayUpdate > 200) {
      lcd.setCursor(0,1);
      lcd.print("Dispensed:");
      lcd.print((float)currentPulses/pulsesPerML,1);
      lcd.print("mL  ");
      lastDisplayUpdate = millis();
    }
    
    // Completion
    if (currentPulses >= targetPulses) {
      break;
    }
    
    // Timeout
    if (millis() - dispenseStartTime > DISPENSE_TIMEOUT_MS) {
      changeState(STATE_ERROR_TIMEOUT);
      stopPumpImmediate();
      return false;
    }
    
    // Flow failure
    if (millis() - lastFlowPulseTime > FLOW_TIMEOUT_MS && currentPulses > 0) {
      changeState(STATE_ERROR_FLOW);
      stopPumpImmediate();
      return false;
    }
    
    // No flow at start
    if (!currentFlowDetected && (millis() - dispenseStartTime > 2000)) {
      changeState(STATE_ERROR_FLOW);
      stopPumpImmediate();
      return false;
    }
    
    safeDelay(10);
  }
  
  stopPumpImmediate();
  return true;
}

// ================== PUMP CONTROL ==================
void startPumpRamp(uint8_t targetPWM) {
  uint8_t pwm = START_PWM;
  analogWrite(ENA_PWM_PIN, pwm);
  safeDelay(100);
  
  while (pwm < targetPWM) {
    pwm = min((int)pwm + RAMP_STEP, (int)targetPWM);
    analogWrite(ENA_PWM_PIN, pwm);
    safeDelay(RAMP_DELAY_MS);
  }
}

void stopPumpImmediate() {
  analogWrite(ENA_PWM_PIN, 0);
}

// ================== STATE MANAGEMENT ==================
void changeState(SystemState newState) {
  currentState = newState;
  stateStartTime = millis();
  
  if (DEBUG_MODE) {
    Serial.print("State: ");
    Serial.println(newState);
  }
}

void emergencyStop(const char* reason) {
  changeState(STATE_EMERGENCY_STOP);
  if (DEBUG_MODE) {
    Serial.print("EMERGENCY: ");
    Serial.println(reason);
  }
}

// ================== BUTTON HANDLING ==================
bool isButtonPressed(uint8_t pin) {
  const unsigned long DEBOUNCE_DELAY = 100;
  static unsigned long lastPressTime[10] = {0};
  
  if (pin >= 10) return false;
  
  if (digitalRead(pin) == LOW) {
    unsigned long now = millis();
    if (now - lastPressTime[pin] > DEBOUNCE_DELAY) {
      lastPressTime[pin] = now;
      return true;
    }
  }
  return false;
}

// ================== POTENTIOMETER READING ==================
float readPotSmooth() {
  const int NUM_SAMPLES = 10;
  long sum = 0;
  for(int i=0;i<NUM_SAMPLES;i++){
    sum += analogRead(POT_PIN);
  }
  int avg = sum / NUM_SAMPLES;
  return map(avg,0,1023,10,100);
}

// ================== BEEP FUNCTION ==================
void beep(uint8_t count, uint16_t duration) {
  for(uint8_t i=0;i<count;i++){
    digitalWrite(BUZZER_PIN,HIGH);
    safeDelay(duration);
    digitalWrite(BUZZER_PIN,LOW);
    safeDelay(duration);
  }
}

// ================== CALIBRATION SAVE ==================
void saveCalibration() {
  if (millis() - lastCalibrationSave > 5000) { // Prevent EEPROM wear
    EEPROM_writeFloat(EEPROM_CALIBRATION, CALIBRATION_FACTOR);
    EEPROM_writeULong(EEPROM_SIGNATURE, EEPROM_VALID_SIGNATURE);
    lastCalibrationSave = millis();
  }
}

// ================== DISPLAY HELPERS ==================
void displayReadyState(float selectedML){
  lcd.setCursor(0,0);
  lcd.print("Volume:");
  lcd.print(selectedML,0);
  lcd.print("mL   ");
  lcd.setCursor(0,1);
  lcd.print("READY - PRESS GO");
}

void displayDispensingState(float requestedML){
  lcd.setCursor(0,0);
  lcd.print("Target:");
  lcd.print(requestedML,0);
  lcd.print("mL   ");
}

void displayTemporaryError(const char* msg){
  lcd.setCursor(0,1);
  lcd.print(msg);
}

void displayErrorState(){
  lcd.setCursor(0,0);
  if (currentState == STATE_ERROR_FLOW) {
    lcd.print("ERROR: NO FLOW  ");
  } else {
    lcd.print("ERROR: TIMEOUT  ");
  }
  lcd.setCursor(0,1);
  lcd.print("Auto-reset: ");
  lcd.print((ERROR_AUTO_RESET_MS - (millis() - stateStartTime)) / 1000);
  lcd.print("s  ");
}

void handleCalibrationMode(){
  lcd.setCursor(0,1);
  lcd.print("CALIBRATION MODE ");
  // Return to ready after a delay
  if (millis() - stateStartTime > 3000) {
    changeState(STATE_READY);
  }
}

// ================== SERIAL COMMUNICATION ==================
void handleSerial() {
  if(Serial.available()){
    String s = Serial.readStringUntil('\n');
    s.trim();
    if(s.startsWith("C")){ // set calibration factor
      float f = s.substring(1).toFloat();
      if(f>0 && f<2.0){
        CALIBRATION_FACTOR = f;
        saveCalibration();
        Serial.print(F("Calibration factor set: ")); 
        Serial.println(CALIBRATION_FACTOR,3);
      }
    } else if (s == "STATUS") {
      Serial.print(F("State: ")); Serial.println(currentState);
      Serial.print(F("Calibration: ")); Serial.println(CALIBRATION_FACTOR, 4);
      Serial.print(F("Pulse Count: ")); Serial.println(pulseCount);
    } else if (s == "RESET") {
      softReset();
    }
  }
}

// ================== EEPROM HELPERS ==================
void EEPROM_writeFloat(int addr, float val){
  byte *p=(byte*)(void*)&val;
  for(int i=0;i<4;i++) EEPROM.write(addr+i,p[i]);
}

float EEPROM_readFloat(int addr){
  float val;
  byte *p=(byte*)(void*)&val;
  for(int i=0;i<4;i++) p[i]=EEPROM.read(addr+i);
  return val;
}

void EEPROM_writeULong(int addr, uint32_t val){
  for(int i=0;i<4;i++) {
    EEPROM.write(addr+i, (val >> (8*i)) & 0xFF);
  }
}

uint32_t EEPROM_readULong(int addr){
  uint32_t val = 0;
  for(int i=0;i<4;i++) {
    val |= (uint32_t)EEPROM.read(addr+i) << (8*i);
  }
  return val;
}

// ================== SYSTEM RESET ==================
void softReset() {
  wdt_disable();
  asm volatile ("jmp 0");
}
