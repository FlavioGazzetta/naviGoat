// Handle firmware: vibration cues + touch sensor + joystick, all on one XIAO ESP32-C3
//
// Receives:  <l:0-255>  <r:0-255>        vibration cues (left / right)
// Sends:     <t:1> / <t:0>               hand on / off the touch sensor
//            <j:x,y>  (-255..255, 20/s)  joystick position
//            <b:1> / <b:0>               joystick button pressed / released

// pins 
const int lmotor = 5 ;      // D3  - both left motors (green wires joined)
const int rmotor = 20 ;     // D7  - both right motors (green wires joined)
const int touchpin1 = 10 ;  // D10 - TTP223 I/O
const int joyX  = 3 ;       // D1  - VRx
const int joyY  = 4 ;       // D2  - VRy
const int joySW = 9 ;       // D9  - SW (don't hold pressed at power-up)

// vibration settings 
const int threshold = 60 ;               // weaker cues are ignored (small steering corrections)
const int min_strength = 120 ;           // buzz for the gentlest turn sent (still easy to feel)
const int max_strength = 255 ;           // buzz for a 90-degree turn or sharper
const unsigned long buzz_time = 3000 ; 
const unsigned long idle_time = 1000 ;  

// joystick settings 
const int deadzone = 10 ;                // around centre treated as 0
const int raw_min = 0 ;                  // lowest reading at full push
const int raw_max = 4095 ;               // highest reading at full push
const bool invertX = false ;             // flip if left/right is backwards
const bool invertY = true ;              // flip if forward/back is backwards
const unsigned long send_period = 50 ;   // ms between <j:..> messages (20 per s)

// vibration state 
unsigned long lastCue = 0 ;  
unsigned long startTime = 0 ;  
char buf[12] ; 
char active = 0 ;  
bool inMsg = false ; 
bool buzzing = false ; 
int len = 0 ;        

// touch state 
bool touch = false ; 

// joystick state 
int centreX = 2048 ;
int centreY = 2048 ;
unsigned long lastSend = 0 ;
bool wasPressed = false ;

// motors 
void allOff() {
  ledcWrite(lmotor, 0) ; 
  ledcWrite(rmotor, 0) ; 
  buzzing = false ; 
}

//fn for motor to vibrate 
void vibrate(char *msg) {
  char side = msg[0] ; 
  if (msg[1] != ':') return ; 

  int value = constrain(atoi(msg + 2), 0, 255);

  if (value < threshold) {
    if (side == active) {
      allOff() ; 
      active = 0 ; 
    }
    return ; 
  }

  lastCue = millis() ;
  // sharper turn -> stronger buzz (navigation sends 255 x turn angle / 90 degrees)
  int strength = map(value, threshold, 255, min_strength, max_strength) ;

  if (side == active) {
    // same turn still coming: follow its sharpness while it buzzes
    if (buzzing) ledcWrite(side == 'l' ? lmotor : rmotor, strength) ;
    return ; 
  }

  if (side == 'l'){
    ledcWrite(rmotor, 0) ; 
    ledcWrite(lmotor, strength) ; 
  }
  else if (side == 'r'){
    ledcWrite(lmotor, 0) ; 
    ledcWrite(rmotor, strength) ; 
  }
  else return ; 

  active = side ; 
  buzzing = true ; 
  startTime = millis() ;     
}

// joystick 
// average several readings to reduce jitter
int readSmooth(int pin) {
  long total = 0 ;
  for (int i = 0 ; i < 8 ; i++) total += analogRead(pin) ;
  return total / 8 ;
}

// raw reading -> -255..255 using the measured centre, with dead zone
int toScaled(int raw, int centre, bool invert) {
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

// setup 
void setup() {
  Serial.begin(115200); 
  ledcAttach(lmotor, 20000, 8);
  ledcAttach(rmotor, 20000, 8); 
  allOff() ; 
  pinMode(touchpin1, INPUT) ; 
  pinMode(joySW, INPUT_PULLUP) ;

  // measure the joystick's resting centre - don't touch the stick (or the touch sensor) for the first second
  delay(500) ;
  long sx = 0, sy = 0 ;
  for (int i = 0 ; i < 32 ; i++) {
    sx += analogRead(joyX) ;
    sy += analogRead(joyY) ;
    delay(5) ;
  }
  centreX = sx / 32 ;
  centreY = sy / 32 ;
}

//  loop 
void loop() {
  // vibration cues coming in
  while (Serial.available()){
    char c = Serial.read(); 

    if (c == '<'){ 
      inMsg = true; 
      len = 0 ; 
    }
    else if (c == '>' && inMsg){
      buf[len] = '\0'; 
      vibrate(buf) ; 
      inMsg = false ; 
    }
    else if (inMsg) {
      if (len < (int)sizeof(buf) - 1) buf[len++] = c;
      else inMsg = false;           
    }
  }

  if (buzzing && millis() - startTime >= buzz_time) {
    allOff() ; 
  }

  if (!buzzing && active != 0 && millis() - lastCue >= idle_time) {
    active = 0 ;
  }

  // touch sensor: send changes only
  bool touched = (digitalRead(touchpin1) == HIGH) ;
  if (touched != touch) {
    Serial.println(touched ? "<t:1>" : "<t:0>") ;
    touch = touched ;
  }

  // joystick position at a steady rate
  if (millis() - lastSend >= send_period) {
    lastSend = millis() ;
    int x = toScaled(readSmooth(joyX), centreX, invertX) ;
    int y = toScaled(readSmooth(joyY), centreY, invertY) ;
    Serial.print("<j:") ; Serial.print(x) ;
    Serial.print(",") ;   Serial.print(y) ;
    Serial.println(">") ;
  }

  // joystick button: send changes only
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