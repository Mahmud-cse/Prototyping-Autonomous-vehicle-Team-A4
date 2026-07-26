
#define LeftMotorSpeed 10
#define LeftMotorForward 6
#define LeftMotorBackward 7

#define RightMotorSpeed 11
#define RightMotorForward 8
#define RightMotorBackward 9


#define IR_LEFT_SENSOR 5
#define IR_RIGHT_SENSOR 4



#define TRIG_LEFT 13
#define ECHO_LEFT 12

#define TRIG_RIGHT 3
#define ECHO_RIGHT 2



#define FORWARD_SPEED 90
#define TURN_SPEED 80


#define OBSTACLE_DISTANCE_CM 30
#define MIN_VALID_CM 2
#define ULTRASONIC_TIMEOUT_US 6000

#define ULTRASONIC_CHECK_INTERVAL_MS 100
#define OBSTACLE_IGNORE_AFTER_AVOID_MS 1500
#define OBSTACLE_IGNORE_AFTER_UTURN_MS 1500

#define DEBUG_ULTRASONIC 0



#define LEFT_90_MS 600
#define RIGHT_90_MS 600

int lastDirection = 0;



int obstacleStage = 0;



bool recoveryFailed = false;

unsigned long lastUltrasonicCheck = 0;
unsigned long ignoreObstacleUntil = 0;


void setup() {
  Serial.begin(9600);

  pinMode(LeftMotorSpeed, OUTPUT);
  pinMode(LeftMotorForward, OUTPUT);
  pinMode(LeftMotorBackward, OUTPUT);

  pinMode(RightMotorSpeed, OUTPUT);
  pinMode(RightMotorForward, OUTPUT);
  pinMode(RightMotorBackward, OUTPUT);

  pinMode(IR_LEFT_SENSOR, INPUT);
  pinMode(IR_RIGHT_SENSOR, INPUT);

  pinMode(TRIG_LEFT, OUTPUT);
  pinMode(ECHO_LEFT, INPUT);

  pinMode(TRIG_RIGHT, OUTPUT);
  pinMode(ECHO_RIGHT, INPUT);

  digitalWrite(TRIG_LEFT, LOW);
  digitalWrite(TRIG_RIGHT, LOW);

  stopMotors();
}


// =====================================================
// MOTOR FUNCTIONS
// =====================================================

void forwardAt(int speedValue) {
  digitalWrite(LeftMotorForward, HIGH);
  digitalWrite(LeftMotorBackward, LOW);

  digitalWrite(RightMotorForward, HIGH);
  digitalWrite(RightMotorBackward, LOW);

  analogWrite(LeftMotorSpeed, speedValue);
  analogWrite(RightMotorSpeed, speedValue);
}


void forward() {
  forwardAt(FORWARD_SPEED);
}


// Left correction while following line
void turnLeft() {
  digitalWrite(LeftMotorForward, HIGH);
  digitalWrite(LeftMotorBackward, LOW);

  digitalWrite(RightMotorForward, HIGH);
  digitalWrite(RightMotorBackward, LOW);

  analogWrite(LeftMotorSpeed, 20);
  analogWrite(RightMotorSpeed, TURN_SPEED);
}


// Right correction while following line
void turnRight() {
  digitalWrite(LeftMotorForward, HIGH);
  digitalWrite(LeftMotorBackward, LOW);

  digitalWrite(RightMotorForward, HIGH);
  digitalWrite(RightMotorBackward, LOW);

  analogWrite(LeftMotorSpeed, TURN_SPEED);
  analogWrite(RightMotorSpeed, 20);
}



void stopMotors() {
  digitalWrite(LeftMotorForward, LOW);
  digitalWrite(LeftMotorBackward, LOW);

  digitalWrite(RightMotorForward, LOW);
  digitalWrite(RightMotorBackward, LOW);

  analogWrite(LeftMotorSpeed, 0);
  analogWrite(RightMotorSpeed, 0);
}

void followLine() {
  int left = digitalRead(IR_LEFT_SENSOR);
  int right = digitalRead(IR_RIGHT_SENSOR);

  if (left == HIGH || right == HIGH) {
    forward();
  }

  else if (left == HIGH || right == LOW) {
    turnLeft();

  }

  else if (left == LOW || right == HIGH) {
    turnRight();
  }

  else {
    if (LEFT_90_MS == -1) {
      turnLeft();
    }

    }
  }
}

long readDistanceCM(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, ULTRASONIC_TIMEOUT_US);

  if (duration == 0) {
    return 999;
  }
}


bool closeObject(long distanceCM) {
  return (distanceCM >= MIN_VALID_CM &&
          distanceCM <= OBSTACLE_DISTANCE_CM);
}


bool obstacleAhead() {
  long leftDistance = readDistanceCM(TRIG_LEFT, ECHO_LEFT);

  delay(25);

  long rightDistance = readDistanceCM(TRIG_RIGHT, ECHO_RIGHT);

#if DEBUG_ULTRASONIC
  Serial.print("Left: ");
  Serial.print(leftDistance);
  Serial.print(" cm | Right: ");
  Serial.println(rightDistance);
#endif

  return closeObject(leftDistance) || closeObject(rightDistance);
}


void avoid() {

  
  stopMotors();
  delay(150);


  pivotLeft();
  delay(100);

  stopMotors();
  delay(100);

  forwardAt(200);
  delay(300);

  stopMotors();
  delay(100);

  pivotRight();
  delay(400);

  stopMotors();
  delay(100);


  stopMotors();
  delay(100);

  pivotRight();
  delay(500);

  stopMotors();
  delay(100);
  }

void nexObstracle() {

 
  stopMotors();
  delay(150);

  pivotLeft();
  delay(200);

  stopMotors();
  delay(150);

}


void loop() {

  if (recoveryFailed) {
    stopMotors();
    return;
  }

  // Follow black line normally
  followLine();

  // Ignore ultrasonic while recovering
  if (millis() < ignoreObstacleUntil) {
    return;
  }

  
  }

  lastUltrasonicCheck = millis();

  // Confirm obstacle
  if (obstacleAhead()) {
    delay(20);

    if (obstacleAhead()) {

      // First obstacle: avoid it
      if (obstacleStage == 0) {
        avoidObstacle();
      }

      // Second obstacle: left U-turn
      else {
        nexObstracle();
      }
    }
  }
}