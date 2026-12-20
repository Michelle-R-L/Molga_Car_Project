
#include <Wire.h>
#include <RH_RF69.h>
#include <SPI.h>
#include <string.h>

const int pingLeft  = 7;
const int pingBack  = 6;
const int pingRight = 5;
const int pingFront = 4;
const int LED_PIN   = 8;

//rf tranceiver pins
const int CS_pin  = 9;
const int INT_pin = 3;
const int RST_pin = 10;


//rf frequency and initialize tranceiver
const int freqInMhz = 433;
RH_RF69 rf69(CS_pin, INT_pin);

const uint8_t motor_joystick_address = 0x08; //FIX
const unsigned long delay_us = 200;
const float STOP_CM    = 10.0;  // block below this
const float RELEASE_CM = 12.0;  // unblock above this
const float DANGER_CM = 12.0;   // start proportional slowdown if the front sensor is reading this
const unsigned long JOY_TIMEOUT_MS = 500; //if no packet from joystick for this long set vertical and horiz accelerations to 0
const unsigned long I2C_SEND_INTERVAL = 50; //send i2c packet every 50ms

// setting desired motor joystick to control signal 
const float MAX_VEL_F = 1; //in rps
const float MAX_LATERAL_OFFSET = 0.2*MAX_VEL_F; // in rps
// defining joystick to control signal variables
float set_point_right; //desired right wheels velocity in rps
float set_point_left; //desired left wheels velocity in rps

//joystick inputs
struct JoyPacket {
  float forward;
  float right;
};

//joystick readings
float joyForward = 0.0;
float joyRight = 0.0;

unsigned long lastJoyReceive = 0;
bool rfReady = false;

enum SensorState { IDLE, WAITING_FOR_ECHO, MEASURING_ECHO };

struct UltrasonicSensor {
  int pin;
  float distance;
  SensorState state;
  unsigned long triggerTime;
  unsigned long echoStartTime;
  unsigned long lastAction;
  bool blocked;
  UltrasonicSensor(int p) {
    pin = p;
    distance = -1; // impossible distance
    state = IDLE;
    triggerTime = -1; // impossible times below
    echoStartTime = -1;
    lastAction = -1;
    blocked = false;
  }
};
// set up the US sensors
UltrasonicSensor USLeft(pingLeft);
UltrasonicSensor USBack(pingBack);
UltrasonicSensor USRight(pingRight);
UltrasonicSensor USFront(pingFront);

// [bit0, 1, 2, 3] = left, fwd, right, back
UltrasonicSensor* sensors[4] = { &USLeft, &USFront, &USRight, &USBack };
int active = 0;

uint8_t lastMessage = 0x08;  // the address of the joystick
unsigned long lastSend = 0;
unsigned long lastPrint = 0;

void setup() {
  Wire.begin();  // master
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(LED_PIN, LOW);
  // Configure SPI pins
  pinMode(11, OUTPUT);  // MOSI
  pinMode(12, INPUT);   // MISO
  pinMode(13, OUTPUT);  // SCK

  pinMode(CS_pin, OUTPUT);
  digitalWrite(CS_pin, HIGH);

  Serial.begin(9600);

    // Reset RF69
  pinMode(RST_pin, OUTPUT);

  digitalWrite(RST_pin, HIGH);
  delay(10);

  digitalWrite(RST_pin, LOW);
  delay(10);
  // Initialize RF69
  if (rf69.init()) {
    Serial.println("RF69 initialized");

    if (rf69.setFrequency(freqInMhz)) {
      Serial.println("RF69 frequency set");
      rfReady = true;
    } else {
      Serial.println("RF69 frequency failed");
    }
  } else {
    Serial.println("RF69 initialization failed");
  }
}



void loop() {
  // grab a sensor, one at a time so they don't mess w/ each other's chirps
  UltrasonicSensor &s = *sensors[active];
  // hold prev state
  SensorState prev_state = s.state;
  // update it
  updateUltrasonic(s);

  //if it just now turned idle then evaluate it
  // otw if it's been idle it mightve alrdy fired
  if (prev_state != IDLE && s.state == IDLE) {
    evaluate(s);
    active = (active + 1) % 4;
  }

  //get the joystick signal
  receiveJoystick();
  //get set points from joystick controls and distances
  calculateWheelSetpoints(set_point_left, set_point_right);

  // the message we are gonna send
  uint8_t message = 0;
  bitWrite(message, 0, USLeft.blocked);
  bitWrite(message, 1, USFront.blocked);
  bitWrite(message, 2, USRight.blocked);
  bitWrite(message, 3, USBack.blocked);

// Debug print, throttled to avoid disturbing echo timing
if (millis() - lastPrint > 200) {

    Serial.print("Left RPS: ");
    Serial.print(set_point_left);

    Serial.print(" | Right RPS: ");
    Serial.println(set_point_right);

    lastPrint = millis();
}

// LED lights up if any ultrasonic sensor detects an obstacle
digitalWrite(LED_PIN,
    (USLeft.blocked || USFront.blocked ||
     USRight.blocked || USBack.blocked) ? HIGH : LOW
);

  // send on change, plus a refresh every 100 ms in case the other board reset WIRE STUFFS
  if (millis() - lastSend >= I2C_SEND_INTERVAL) {

    Wire.beginTransmission(motor_joystick_address);

    // Byte 0: obstacle flags
    //Wire.write(message);

    // Bytes 1-4: joystick forward
    Wire.write((uint8_t*)&set_point_left,  sizeof(set_point_left));

    // Bytes 5-8: joystick right
    Wire.write((uint8_t*)&set_point_right, sizeof(set_point_right)); 



    uint8_t err = Wire.endTransmission();

    if (err != 0) {
      Serial.print("I2C error: ");
      Serial.println(err);
    }

    lastSend = millis();
  }
}


// receiving joystick commands
void receiveJoystick() {
  if (!rfReady) return;
  // check if it's free
  if (rf69.available()) {

    uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
    uint8_t len = sizeof(buf);

    // using the exact length receiving, break your message up into the known received parts
    if (rf69.recv(buf, &len)) {
      // Serial.println(len);
      // Only accept packets of the expected size
      if (len == sizeof(JoyPacket)) {

        JoyPacket packet;
        memcpy(&packet, buf, sizeof(packet));

        // Validate received values
        if (isfinite(packet.forward) &&
            isfinite(packet.right) &&
            packet.forward >= -1.0 &&
            packet.forward <= 1.0 &&
            packet.right >= -1.0 &&
            packet.right <= 1.0) {

          joyForward = packet.forward;
          joyRight = packet.right;
          Serial.print(joyForward);
          Serial.print(joyRight);

          lastJoyReceive = millis();
        }
      }
    }
  }

  // Stop movement commands if RF communication is lost
  if (millis() - lastJoyReceive > JOY_TIMEOUT_MS) {
    joyForward = 0.0;
    joyRight = 0.0;
  }
}


// decide what to do based on the US sensor
void evaluate(UltrasonicSensor &s) {
  if (s.distance > 0) {
    // stop if too close
    if (s.distance < STOP_CM) {
      s.blocked = true;
    }
    // require user to exit a bit than the stop distance bbebfore lalowing movement again
    else if (s.distance > RELEASE_CM) {
      s.blocked = false;
    }
  }
  else if (s.distance == -2) {
    s.blocked = false;  // no echo = nothing in range
  }
  // -3  --> keep previous state
}

void updateUltrasonic(UltrasonicSensor &sensor) {
  switch (sensor.state) {
    case IDLE: // ping it!
      if (micros() - sensor.lastAction < delay_us){
        break;}
      pinMode(sensor.pin, OUTPUT);
      digitalWrite(sensor.pin, LOW);
      delayMicroseconds(2);
      digitalWrite(sensor.pin, HIGH);
      delayMicroseconds(10);
      digitalWrite(sensor.pin, LOW);
      pinMode(sensor.pin, INPUT);
      sensor.state = WAITING_FOR_ECHO;
      sensor.triggerTime = micros();
      break;
    case WAITING_FOR_ECHO: // wait for ping back
      if (digitalRead(sensor.pin)) {
        sensor.echoStartTime = micros();
        sensor.state = MEASURING_ECHO;
      } else if (micros() - sensor.triggerTime > 30000) {
        sensor.distance = -2;
        sensor.lastAction = micros();
        sensor.state = IDLE;
      }
      break;
    case MEASURING_ECHO: // do some calculations
      if (digitalRead(sensor.pin) == LOW) {
        unsigned long duration = micros() - sensor.echoStartTime;
        sensor.distance = duration * 0.0343 / 2; //dist in cm
        sensor.lastAction = micros();
        sensor.state = IDLE;
      } else if (micros() - sensor.echoStartTime > 30000) { // nothing received back, stay in previous state
        sensor.distance = -3;
        sensor.lastAction = micros();
        sensor.state = IDLE;
      }
      break;
  }
}

void calculateWheelSetpoints(float &leftRPS, float &rightRPS) {
  float forward = joyForward*MAX_VEL_F;

  float slowdown = 0.0;

  //if we are traveling forward and are in the danger zone apply a forward slowdown
  if (forward > 0 && USFront.distance < DANGER_CM && USFront.distance >= 0) {
    slowdown = constrain((DANGER_CM - USFront.distance)/(DANGER_CM - STOP_CM), 0.0, 1.0);
    if (USFront.blocked) { //hard stop if blocked
      slowdown = 1.0;
    }
  }
  // if we are traveling backward and are in the danger zone apply a backward slowdown
  if (forward < 0 && USBack.distance < DANGER_CM && USBack.distance >= 0) {
    slowdown = constrain((DANGER_CM - USBack.distance)/(DANGER_CM - STOP_CM), 0.0, 1.0);
    if (USBack.blocked) { //hard stop at backing up as well
      slowdown = 1.0;
    }
  }

  forward *= (1.0 - slowdown);

  float turnRPS = joyRight * MAX_LATERAL_OFFSET;
  // what happens if we are laterally blocked;
  // if the user really wants to go forward we will go forward but turn a tiny bit left;
  // if the user really want to turn we will turn off going forward and just turn around our axis;
  if((USRight.blocked && forward > 0) || (USLeft.blocked && forward < 0)) {
    if(abs(joyForward) > 0.9) { // user tries to go orward --> turn a little
      turnRPS = (-0.01 * MAX_LATERAL_OFFSET);
    }
    if(joyRight > 0.7) { // user is trying to go right, ensure they don't keep going forward
      forward = 0;
    }
  }
  // same thing, other side
  if((USLeft.blocked && forward > 0) || (USRight.blocked && forward < 0)) {
    if(abs(joyForward) > 0.9) { 
      turnRPS = 0.01 * MAX_LATERAL_OFFSET;
    }
    if(joyRight < -0.7) {
      forward = 0;
    }
  }

  leftRPS = forward + turnRPS;
  rightRPS = forward - turnRPS;

  //check on maximum wheel speeds
  float largest  = max(abs(leftRPS), abs(rightRPS));

  if (largest > MAX_VEL_F) {
    leftRPS *= MAX_VEL_F/largest;
    rightRPS *= MAX_VEL_F/largest;
  }

}