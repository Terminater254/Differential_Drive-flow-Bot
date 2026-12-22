#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>


//Left Motor
constexpr int EN1 = 9;
constexpr int IN1 = 10;
constexpr int IN2 = 7;

constexpr int trigPin = 4;
constexpr int echoPin = 8;

//Right Motor
constexpr int EN2 = 5;
constexpr int IN3 = 6;
constexpr int IN4 = A2;

//TFT
constexpr int TFT_CS  = 2;
constexpr int TFT_DC  = 3;
constexpr int TFT_RST = 12;

Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);

constexpr unsigned long TFT_MS = 300;      // how often the screen refreshes

constexpr uint8_t ROW_CHARS = 21;          // characters that fit across the screen
constexpr uint8_t LOG_LINES = 8;           // how many log lines are shown

// y positions in pixels
constexpr int Y_TITLE = 0;
constexpr int Y_STATE = 14;
constexpr int Y_DATA  = 80;                // data rows are 10 px apart
constexpr int Y_LINE  = 80;
constexpr int Y_LOG   = 84;                // log lines are 8 px apart

constexpr uint16_t COLOR_GRAY = 0x8410;

char logBuf[LOG_LINES][ROW_CHARS + 1];     // the last few messages
bool logDirty = true;                      // true = log needs redrawing
char shownRow[8][ROW_CHARS + 1];           // what each data row currently shows
int lastShownState = -1;                   // what the state box currently shows


//AS5600(Magnetic encoders)
constexpr int LEFT_ENC = A0;
constexpr int RIGHT_ENC = A1;

//MPU6050
constexpr uint8_t MPU_ADDR = 0x68;


unsigned long prevStateTime = 0;
unsigned long prevGyroTime = 0;
unsigned long prevTftTime = 0;
unsigned long STATE_MS = 2000;

float minDistance = 45.0f;
float alertDistance = 150.0f;
float distance = 0.0f;
float leftDist = 0.0f;
float rightDist = 0.0f;

float gyroAngleZ = 0.0f;
float gyroZ_dps = 0.0f;
float gyroZBias = 0.0f;

float targetAngle = 90.0f;
float dt = 0.0f;
bool turning = false;
float turnTolerance = 2.0f;

//enumeration
enum RobotState{
  MOVING_FORWARD,
  MOVING_BACKWARDS,
  TURN_RIGHT,
  TURN_LEFT,
  STOPPED,
  SCANNING_RIGHT,
  SCANNING_LEFT,
  DECIDING,
  RESUMING
};

RobotState currentState = MOVING_FORWARD;

//Turning state names to string
const char* stateToString(RobotState state){
  switch(state){
    case MOVING_FORWARD: return "MOVING_FORWARD";
    case MOVING_BACKWARDS: return "MOVING_BACKWARDS";
    case TURN_RIGHT: return "TURN_RIGHT";
    case TURN_LEFT: return "TURN_LEFT";
    case STOPPED: return "STOPPED";
    case SCANNING_RIGHT: return "SCANNING_RIGHT";
    case SCANNING_LEFT: return "SCANNING_LEFT";
    case DECIDING: return "DECIDING";
    case RESUMING: return "RESUMING";
  }
  return "UNKNOWN";
}

uint16_t stateColor(RobotState s){
  switch(s){
    case MOVING_FORWARD:   return ST77XX_GREEN;
    case MOVING_BACKWARDS: return ST77XX_ORANGE;
    case TURN_RIGHT:
    case TURN_LEFT:        return ST77XX_CYAN;
    case STOPPED:          return ST77XX_RED;
    case SCANNING_RIGHT:
    case SCANNING_LEFT:    return ST77XX_YELLOW;
    case DECIDING:         return ST77XX_MAGENTA;
    case RESUMING:         return ST77XX_WHITE;
  }
  return ST77XX_WHITE;
}

// For a label + whole number, e.g. logValue("Right dist: ", 45);
void logValue(const char* label, int value){
  char msg[ROW_CHARS + 1];
  snprintf(msg, sizeof(msg), "%s%d", label, value);
  Serial.println(msg);
}

// Draw the parts that never change (run once)
void drawStaticLayout(){
  tft.fillScreen(ST77XX_BLACK);

  tft.fillRect(0, Y_TITLE, tft.width(), 12, ST77XX_BLUE);
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_WHITE, ST77XX_BLUE);
  tft.setCursor(2, Y_TITLE + 2);
  tft.print(F("DIFFERENTIAL FLOW"));

  tft.drawFastHLine(0, Y_LINE, tft.width(), COLOR_GRAY);

  for (uint8_t i = 0; i < 8; i++) shownRow[i][0] = '\0';
  lastShownState = -1;
  logDirty = true;
}

// Big coloured box with the state name. Only redraws when the state changes.
void drawStateBox(){
  if ((int)currentState == lastShownState) return;
  lastShownState = (int)currentState;

  const char* label = stateToString(currentState);
  int textWidth = strlen(label) * 9;                // size 2 = 9 px per character

  tft.fillRect(0, Y_STATE, tft.width(), 20, stateColor(currentState));
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_BLACK);
  tft.setCursor((tft.width() - textWidth) / 2, Y_STATE + 3);
  tft.print(label);
}

// and skips drawing if the text hasn't changed (no flicker, fast).
void drawDataRow(uint8_t i, const char* text, uint16_t color){
  char line[ROW_CHARS + 1];
  snprintf(line, sizeof(line), "%-21s", text);       // 21 = ROW_CHARS
  if (strcmp(line, shownRow[i]) == 0) return;        // nothing changed
  strcpy(shownRow[i], line);

  tft.setTextSize(1);
  tft.setTextColor(color, ST77XX_BLACK);             // text colour + background colour
  tft.setCursor(0, Y_DATA + i * 15);
  tft.print(line);
}

// Call this every loop. It only draws every TFT_MS.
void updateTFT(){
  if (millis() - prevTftTime < TFT_MS) return;
  prevTftTime = millis();

  drawStateBox();

  char row[ROW_CHARS + 1];
  char num[10];

  // Row 0: front distance (green = clear, yellow = getting close, red = too close)
  uint16_t distColor = ST77XX_GREEN;
  if (distance > 0 && distance <= minDistance)        distColor = ST77XX_RED;
  else if (distance > 0 && distance <= alertDistance) distColor = ST77XX_YELLOW;
  snprintf(row, sizeof(row), "Front: %3d cm", (int)distance);
  drawDataRow(0, row, distColor);

  // Row 1: scan results
  snprintf(row, sizeof(row), "L:%3d cm  R:%3d cm", (int)leftDist, (int)rightDist);
  drawDataRow(1, row, ST77XX_WHITE);

  // Row 2: gyro rate (AVR printf can't print floats, so dtostrf makes the text)
  dtostrf(gyroZ_dps, 6, 1, num);
  snprintf(row, sizeof(row), "Gyro Z:%s d/s", num);
  drawDataRow(2, row, ST77XX_CYAN);

  // Row 3: angle turned
  dtostrf(gyroAngleZ, 6, 1, num);
  snprintf(row, sizeof(row), "Angle: %s deg", num);
  drawDataRow(3, row, ST77XX_CYAN);

  //Raw 4: time
    dtostrf(dt, 6, 1, num);
  snprintf(row, sizeof(row), "Time: %s s", num);
  drawDataRow(4, row, ST77XX_CYAN);

  // Message log (only redrawn when a new message arrives)
  if (logDirty){
    logDirty = false;
    tft.setTextSize(1);
    for (uint8_t i = 0; i < LOG_LINES; i++){
      char line[ROW_CHARS + 1];
      snprintf(line, sizeof(line), "%-21s", logBuf[i]);
      // newest message white, older ones gray
      tft.setTextColor(i == LOG_LINES - 1 ? ST77XX_WHITE : COLOR_GRAY, ST77XX_BLACK);
      tft.setCursor(0, Y_LOG + i * 8);
      tft.print(line);
    }
  }
}

// Draw immediately (use during setup, where the loop isn't running yet)
void forceTFT(){
  prevTftTime = millis() - TFT_MS;
  updateTFT();
}


//MPU650 WAKE UP
void writeMPURegisters(uint8_t reg, uint8_t data){
Wire.beginTransmission(MPU_ADDR);
Wire.write(reg);
Wire.write(data);
Wire.endTransmission();

}
//MPU6050 initialization
void initializeMPU6050(){
  writeMPURegisters(0x6B, 0x00);//wake up MPU5060
  writeMPURegisters(0x19, 0x07);//sample rate driver
  writeMPURegisters(0x1A, 0x03);//digital loww-pass filter
  writeMPURegisters(0x1B, 0x00);//gyroscope +-250 degrees/second
  writeMPURegisters(0x1C, 0x00);//accelerometer +-2g
}

//checking MPU6050
bool checkMPU6050(){
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);

  if(Wire.endTransmission(false) != 0){
    return false;
  }
  Wire.requestFrom(MPU_ADDR, (uint8_t)1);
  if(Wire.available()){
    uint8_t identity = Wire.read();

    Serial.print("MPU6050 ID: 0x");
    Serial.println(identity, HEX);

    return identity == 0x68;
  }
  return false;
}

//Read MPU6050 raw data
int16_t readMPURegister(uint8_t reg){
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)2);

  uint8_t highByte = Wire.read();
  uint8_t lowByte = Wire.read();

  int16_t value = (int16_t)(((int16_t)highByte << 8) | lowByte);

  return value;
}

//Reading angle Z in deg/sec
float readGyroZ(){
  int16_t gyroZRaw = readMPURegister(0x47);

  float gyroZ = gyroZRaw/131.0f;

  return gyroZ;
}

//Calibrating angle Z bias
void calibrateGyroZ(){
  long total = 0;

  for (int i = 0; i < 500; i++){
    int16_t reading = readMPURegister(0x47);

    total += reading;
    delay(3);
  }
 gyroZBias = total/(500.0f * 131.0f);

  Serial.print("Gyro Z Bias: ");
  Serial.println(gyroZBias);
}

//Gyroscope Z angle bias correction
float readCorrectedGyroZ(){
  float gyroZ = readGyroZ();

  gyroZ -=  gyroZBias;

  return gyroZ;

}

//Gyroscope Zangle tilt
void updateGyroAngle(){
  unsigned long currentTime = millis();

  dt = (currentTime - prevGyroTime) / 1000.0f;
  gyroZ_dps = readCorrectedGyroZ();

  gyroAngleZ += gyroZ_dps * dt;

  Serial.print("AngularZ: ");
  Serial.println(gyroZ_dps);
  Serial.print("Time: ");
  Serial.println(dt);
  Serial.print("GyroZ: ");
  Serial.println(gyroAngleZ);
  prevGyroTime = currentTime;
}
//reset gyroscope
void resetGyroZ(){
  gyroAngleZ = 0.0f;
  prevGyroTime = micros();
}

//Angle turn
void turnToAngle(){

    if (!turning) {
        return;
    }

    // Keep measuring the rotation
   updateGyroAngle();

    // Calculate how much rotation is remaining
    float turnError = targetAngle - gyroAngleZ;

    // Have we reached the target?
    if (fabs(turnError) <= turnTolerance) {

        stop();

        turning = false;

        Serial.println("Target angle reached!");

        changeState(RESUMING);

    }
    // rotate clockwise
    else if (turnError < 0) {
        changeState(SCANNING_RIGHT);
        Serial.println("Correcting Rotation to the right.");
        Serial.println(turnError);

    }
    //rotate counterclockwise
    else {

        changeState(SCANNING_LEFT);
        Serial.println("Correcting rotation to the left.");
        Serial.println(turnError);

    }
}

void startTurn(float angle) {

    resetGyroZ();

    targetAngle = angle;

    turning = true;
}

//Distance
long getDistance(){
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);
  if(duration == 0) return 0;

  return duration * 0.034f / 2.0f;
}

//Forward
void moveForward(float speed){
  analogWrite(EN1, speed); analogWrite(EN2, speed);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);

  Serial.println("Moving Forward.");
}

//BackWard
void moveBackward(float speed){
  analogWrite(EN1, speed); analogWrite(EN2, speed);
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);

  Serial.println("Moving backwards.");
}

//Turn Right
void turnRight(float speed){
  analogWrite(EN1, speed); analogWrite(EN2, speed);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);

  Serial.println("Turning right.");
}

//turn Left
void turnLeft(float speed){
  analogWrite(EN1, speed); analogWrite(EN2, speed);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);

  Serial.println("Turning left.");
}

//Spin Right
void spinRight(float speed){
  analogWrite(EN1, speed); analogWrite(EN2, speed);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);

  Serial.println("Spinning right.");
}

//Spin Left
void spinLeft(float speed){
  analogWrite(EN1, speed); analogWrite(EN2, speed);
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);

  Serial.println("Spinning Left.");
}

//Stop Robot
void stop(){
  analogWrite(EN1, 0); analogWrite(EN2, 0);
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);

  Serial.println("Robot stopped!");
}

//state switch
void changeState(RobotState newState){
  currentState = newState;
  prevStateTime = millis();

  Serial.print("State: ");
  Serial.println(stateToString(currentState));

  switch(currentState){
    case MOVING_FORWARD: moveForward(240); break;
    case MOVING_BACKWARDS: moveBackward(200); break;
    case TURN_RIGHT: turnRight(200); break;
    case TURN_LEFT: turnLeft(200); break;
    case STOPPED: stop(); break;
    case SCANNING_RIGHT: spinRight(200); break;
    case SCANNING_LEFT: spinLeft(200); break;
    case DECIDING: moveBackward(40); break;
    case RESUMING: moveForward(50); break;
  }
}

//Updating state machine
void updateStateMachine(){
  unsigned long elapsed = millis() - prevStateTime;
  float distance = getDistance();

  switch(currentState){
    case MOVING_FORWARD: 
    if(distance > 0 && distance <= minDistance && targetAngle){
      changeState(STOPPED);
    }
    break;
    case STOPPED:
    if(elapsed >= 2000){
      changeState(MOVING_BACKWARDS);
    }
    break;
    case MOVING_BACKWARDS:
    if(elapsed >= 1000){
      changeState(SCANNING_RIGHT);
    }
    break;
    case SCANNING_RIGHT:
    if(elapsed >= 3000){
      rightDist =getDistance();
      Serial.println("Scanning right!");
      Serial.print("Right distance: ");
      Serial.println(rightDist);
      changeState(SCANNING_LEFT);
    }
    break;
    case SCANNING_LEFT:
     if(elapsed >= 5000){

      leftDist = getDistance();
      Serial.println("Scanning Left!");
      Serial.print("Left distance");
      Serial.println(leftDist);
      changeState(DECIDING);
    }
    break;
    case DECIDING:
    if(elapsed >= 3000){
      if(leftDist <= minDistance && rightDist <= minDistance){
        changeState(STOPPED);
      } else if(rightDist > leftDist || rightDist == leftDist){
        changeState(TURN_RIGHT);
      }else {
        changeState(TURN_LEFT);
      }
    }
    break;
    case TURN_RIGHT:
    case TURN_LEFT:
    if(elapsed >= 2000){
      changeState(RESUMING);
    }
    break;
    case RESUMING:
    if(elapsed >= 3000){
      changeState(MOVING_FORWARD);
    }
  }
}


void setup(){
  Serial.begin(9600);
  Wire.begin();

  tft.initR(INITR_BLACKTAB);  
  tft.setRotation(0);
  drawStaticLayout();

  initializeMPU6050();

  pinMode(EN1, OUTPUT);
  pinMode(EN2, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(LEFT_ENC, INPUT);
  pinMode(RIGHT_ENC, INPUT);

  pinMode(echoPin, INPUT);
  pinMode(trigPin, OUTPUT);

  changeState(MOVING_FORWARD);

  forceTFT();

  calibrateGyroZ();
  startTurn(90);
}

void loop(){

  distance = getDistance();
  updateStateMachine();
  updateTFT();

  if (millis() - prevGyroTime >= 2000){
    turnToAngle();

    prevGyroTime = millis();
  }
}
