/******** Mega: 4-Wheel Motor + Auto-Pause via 3xHC-SR04 + Local Pause(A0)
 * Updated:
 *   - Forward: L=90%, R=87.75%
 *   - Backward: L=81%, R=80%
 *   - Turn: 80%
 *   - Ultrasonic active only in Auto mode
 *   - Pause button A0 toggles Pause/Unpause
 *************************************************************************/
#include <SoftwareSerial.h>
#include <NewPing.h>

/* ---------------- Motor Pins ---------------- */
#define RIGHT_FWD  8
#define RIGHT_REV  9
#define LEFT_FWD   10
#define LEFT_REV   11

/* ---------------- Local Pause Button ---------------- */
#define PAUSE_BTN_PIN A0   // INPUT_PULLUP: pressed -> LOW

/* ---------------- Link to ESP ---------------- */
#define MEGA_RX 12
#define MEGA_TX 13
SoftwareSerial esp(MEGA_RX, MEGA_TX);

/* ---------------- Ultrasonic Sensors ---------------- */
#define TRIG1 2
#define ECHO1 3
#define TRIG2 4
#define ECHO2 5
#define TRIG3 6
#define ECHO3 7
#define MAX_DISTANCE 200

NewPing sonar1(TRIG1, ECHO1, MAX_DISTANCE);
NewPing sonar2(TRIG2, ECHO2, MAX_DISTANCE);
NewPing sonar3(TRIG3, ECHO3, MAX_DISTANCE);

/* ---------------- Speed Configuration ---------------- */
// Forward
const float FWD_LEFT_PCT  = 90.0f;
const float FWD_RIGHT_PCT = 87.75f;
// Backward
const float BACK_LEFT_PCT = 81.0f;
const float BACK_RIGHT_PCT = 80.0f;
// Turn
const float TURN_PCT = 80.0f;

/* ---------------- Timeout ---------------- */
const unsigned long COMMAND_TIMEOUT_MS = 700;
unsigned long lastCmdMs = 0;

/* ---------------- Pause Debounce ---------------- */
bool megaPaused = false;
bool lastBtn = HIGH;
unsigned long lastDebounceMs = 0;
const unsigned long DEBOUNCE_MS = 25;

/* ---------------- Auto Sensor Logic ---------------- */
const unsigned long PING_INTERVAL = 120;
unsigned long lastPing = 0;
// >>> Changed here: obstacle threshold 30cm -> 50cm
const int OBSTACLE_CM = 50;  // <= 50 cm triggers auto-pause
bool autoSensorPaused = false;
unsigned long clearSince = 0;
bool inAutoMode = false;   // 'A' = auto, 'M' = manual

/* ---------------- Helpers ---------------- */
static inline uint8_t pct2pwmf(float pct){
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return (uint8_t)((pct * 255.0f) / 100.0f);
}
static inline void allOff(){
  analogWrite(RIGHT_FWD,0); analogWrite(RIGHT_REV,0);
  analogWrite(LEFT_FWD,0);  analogWrite(LEFT_REV,0);
}

/* ---------------- Motion ---------------- */
void moveForward(){
  uint8_t pwmR = pct2pwmf(FWD_RIGHT_PCT);
  uint8_t pwmL = pct2pwmf(FWD_LEFT_PCT);
  analogWrite(RIGHT_REV,0); analogWrite(LEFT_REV,0);
  analogWrite(RIGHT_FWD,pwmR); analogWrite(LEFT_FWD,pwmL);
}
void moveBackward(){
  uint8_t pwmR = pct2pwmf(BACK_RIGHT_PCT);
  uint8_t pwmL = pct2pwmf(BACK_LEFT_PCT);
  analogWrite(RIGHT_FWD,0); analogWrite(LEFT_FWD,0);
  analogWrite(RIGHT_REV,pwmR); analogWrite(LEFT_REV,pwmL);
}
void turnRight(){
  uint8_t v=pct2pwmf(TURN_PCT);
  analogWrite(RIGHT_FWD,0); analogWrite(LEFT_REV,0);
  analogWrite(RIGHT_REV,v); analogWrite(LEFT_FWD,v);
}
void turnLeft(){
  uint8_t v=pct2pwmf(TURN_PCT);
  analogWrite(RIGHT_REV,0); analogWrite(LEFT_FWD,0);
  analogWrite(RIGHT_FWD,v); analogWrite(LEFT_REV,v);
}
void stopAll(){ allOff(); }

/* ---------------- Command from ESP ---------------- */
void applyCommand(char c){
  switch(c){
    case 'F': moveForward();  break;
    case 'B': moveBackward(); break;
    case 'R': turnRight();    break;
    case 'L': turnLeft();     break;
    case 'S': stopAll();      break;
    case 'A': inAutoMode = true;  Serial.println("[MEGA] AUTO MODE = ON");  break;
    case 'M': inAutoMode = false; Serial.println("[MEGA] AUTO MODE = OFF"); break;
    default: stopAll(); break;
  }
  lastCmdMs = millis();
}

/* ---------------- Pause Button ---------------- */
void readPauseButton(){
  bool raw = digitalRead(PAUSE_BTN_PIN);
  static bool latch=false;
  if(raw!=lastBtn){lastDebounceMs=millis();lastBtn=raw;}
  if(millis()-lastDebounceMs>DEBOUNCE_MS){
    if(raw==LOW && !latch){
      megaPaused=!megaPaused; latch=true;
      if(megaPaused){
        stopAll(); esp.write('P'); esp.flush();
        while(esp.available()) (void)esp.read();
        Serial.println("[MEGA] Local PAUSE=ON");
      }else{
        esp.write('U'); esp.flush();
        Serial.println("[MEGA] Local PAUSE=OFF");
      }
    }else if(raw==HIGH){latch=false;}
  }
}

/* ---------------- Ultrasonic Auto Pause ---------------- */
void checkUltrasonicAutoPause(){
  if(!inAutoMode){ // if not in Auto, keep TRIG LOW and skip measuring
    digitalWrite(TRIG1, LOW);
    digitalWrite(TRIG2, LOW);
    digitalWrite(TRIG3, LOW);
    return;
  }

  if(millis()-lastPing < PING_INTERVAL) return;
  lastPing = millis();

  unsigned int d1 = sonar1.ping_cm();
  unsigned int d2 = sonar2.ping_cm();
  unsigned int d3 = sonar3.ping_cm();
  if(d1==0) d1=MAX_DISTANCE;
  if(d2==0) d2=MAX_DISTANCE;
  if(d3==0) d3=MAX_DISTANCE;

  int minD = min(d1, min(d2, d3));

  if(minD <= OBSTACLE_CM){
    if(!autoSensorPaused){
      autoSensorPaused = true;
      stopAll();
      esp.write('P'); esp.flush();

      Serial.print("[MEGA] AUTO-PAUSE (Obstacle <= ");
      Serial.print(OBSTACLE_CM);
      Serial.println(" cm)");
    }
    clearSince = 0;
  } else {
    if(autoSensorPaused){
      if(clearSince == 0) clearSince = millis();
      else if(millis() - clearSince >= 1000){
        autoSensorPaused = false;
        esp.write('U'); esp.flush();
        Serial.println("[MEGA] AUTO-RESUME (clear)");
        clearSince = 0;
      }
    }
  }
}

/* ---------------- Setup ---------------- */
void setup(){
  Serial.begin(115200);
  esp.begin(38400);
  pinMode(RIGHT_FWD,OUTPUT); pinMode(RIGHT_REV,OUTPUT);
  pinMode(LEFT_FWD,OUTPUT);  pinMode(LEFT_REV,OUTPUT);
  pinMode(PAUSE_BTN_PIN,INPUT_PULLUP);
  pinMode(TRIG1,OUTPUT); pinMode(TRIG2,OUTPUT); pinMode(TRIG3,OUTPUT);
  pinMode(ECHO1,INPUT);  pinMode(ECHO2,INPUT);  pinMode(ECHO3,INPUT);
  allOff();
  Serial.println("[MEGA] Ready (Local Pause + AutoSensor + Mode aware)");
}

/* ---------------- Main Loop ---------------- */
void loop(){
  readPauseButton();
  checkUltrasonicAutoPause();

  if(megaPaused || autoSensorPaused){
    stopAll();
    while(esp.available()) (void)esp.read();
    lastCmdMs=millis();
    delay(2);
    return;
  }

  while(esp.available()){
    applyCommand((char)esp.read());
  }

  if(millis()-lastCmdMs>COMMAND_TIMEOUT_MS) stopAll();
}
