// HW-504 joystick firmware for XIAO ESP32-C3
// Sends <j:x,y> 20 times a second (x, y from -100 to 100)
// Sends <b:1> when the stick is pressed, <b:0> when released

const int joyX  = 3 ;   // D1  (VRx)
const int joyY  = 4 ;   // D2  (VRy)
const int joySW = 9 ;   // D9  (SW) - don't hold pressed at power-up

// ---- settings you can tune ----
const int deadzone = 10 ;                // % around centre treated as 0
const int raw_min = 0 ;                  // lowest reading at full push
const int raw_max = 4095 ;               // highest reading at full push
const bool invertX = false ;             // flip if left/right is backwards
const bool invertY = false ;             // flip if forward/back is backwards
const unsigned long send_period = 50 ;   // ms between messages (20 per s)

int centreX = 2048 ;
int centreY = 2048 ;
unsigned long lastSend = 0 ;
bool wasPressed = false ;

// average several readings to reduce jitter
int readSmooth(int pin) {
  long total = 0 ;
  for (int i = 0 ; i < 8 ; i++) total += analogRead(pin) ;
  return total / 8 ;
}

// raw reading -> -255..255 using the measured centre, with dead zone
int toPercent(int raw, int centre, bool invert) {
  int v ;
  if (raw >= centre) v = map(raw, centre, raw_max, 0, 255) ;
  else               v = map(raw, raw_min, centre, -255, 0) ;
  v = constrain(v, -255, 255) ;

  if (abs(v) < deadzone) return 0 ;
  // rescale so movement starts from 0 just outside the dead zone
  int sign = (v > 0) ? 1 : -1 ;
  v = sign * (abs(v) - deadzone) * 255 / (255 - deadzone) ;

  return invert ? -v : v ;
}

void setup() {
  Serial.begin(115200) ;
  pinMode(joySW, INPUT_PULLUP) ;

  // measure the resting centre - don't touch the stick for the first second
  delay(500) ;
  long sx = 0, sy = 0 ;
  for (int i = 0 ; i < 32 ; i++) {
    sx += analogRead(joyX) ;
    sy += analogRead(joyY) ;
    delay(5) ;
  }
  centreX = sx / 32 ;
  centreY = sy / 32 ;

  Serial.print("Centre X = ") ; Serial.print(centreX) ;
  Serial.print("  Y = ") ; Serial.println(centreY) ;
}

void loop() {
  // 1. send joystick position at a steady rate
  if (millis() - lastSend >= send_period) {
    lastSend = millis() ;
    int x = toPercent(readSmooth(joyX), centreX, invertX) ;
    int y = toPercent(readSmooth(joyY), centreY, invertY) ;
    Serial.print("<j:") ; Serial.print(x) ;
    Serial.print(",") ;   Serial.print(y) ;
    Serial.println(">") ;
  }

  // 2. send button changes only
  bool pressed = (digitalRead(joySW) == LOW) ;
  if (pressed != wasPressed) {
    delay(20) ;                                   // simple debounce
    pressed = (digitalRead(joySW) == LOW) ;
    if (pressed != wasPressed) {
      Serial.println(pressed ? "<b:1>" : "<b:0>") ;
      wasPressed = pressed ;
    }
  }
}