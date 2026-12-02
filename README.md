# AUTOPACE-Way-Point
Destination-Based Autonomous and Semi-Autonomous Mobility System

Arduino_Code/autopace_waypoint.ino


#include <WiFi.h>
#include <WebServer.h>

// =============================================
// AUTOPACE - WAY POINT
// 15G ADAPTIVE AUTONOMOUS MOBILITY SYSTEM
// =============================================

// WIFI
const char* ssid = "AUTOPACE_WAYPOINT";
const char* password = "waypoint123";

WebServer server(80);

// =============================================
// SENSOR PIN CONFIGURATION
// =============================================

#define F_TRIG 23
#define F_ECHO 34

#define L_TRIG 18
#define L_ECHO 35

#define R_TRIG 19
#define R_ECHO 32

// =============================================
// MOTOR PIN CONFIGURATION
// =============================================

// LEFT DRIVER
#define L_EN  25
#define L_IN1 26
#define L_IN2 27

// RIGHT DRIVER
#define R_EN  14
#define R_IN1 16
#define R_IN2 17

// =============================================
// 15G SETTINGS
// =============================================

const int BLOCKED_CM = 25;

const int MIN_PWM = 90;
const int MAX_PWM = 115;
const int TURN_PWM = 105;

// =============================================
// TIMING
// =============================================

const unsigned long SENSOR_INTERVAL = 250;
const unsigned long SENSOR_GAP = 60;
const unsigned long HEARTBEAT_TIMEOUT = 2500;
const unsigned long TURN_TIME = 350;

// =============================================
// SYSTEM VARIABLES
// =============================================

bool powerOn = false;
bool automaticMode = true;

bool turning = false;
bool turnPending = false;

int frontDistance = -1;
int leftDistance = -1;
int rightDistance = -1;

int currentPWM = 0;
int currentGear = 1;

String movement = "STOP";
String statusText = "SYSTEM READY";
String turnDirection = "STOP";

unsigned long lastSensorRead = 0;
unsigned long lastHeartbeat = 0;
unsigned long turnStarted = 0;

// =============================================
// MOTOR INITIALIZATION
// =============================================

void setupMotors() {

  pinMode(L_IN1, OUTPUT);
  pinMode(L_IN2, OUTPUT);

  pinMode(R_IN1, OUTPUT);
  pinMode(R_IN2, OUTPUT);

  ledcAttach(L_EN, 5000, 8);
  ledcAttach(R_EN, 5000, 8);

  ledcWrite(L_EN, 0);
  ledcWrite(R_EN, 0);
}

// =============================================
// MOTOR STOP
// =============================================

void stopMotors() {

  ledcWrite(L_EN, 0);
  ledcWrite(R_EN, 0);

  digitalWrite(L_IN1, LOW);
  digitalWrite(L_IN2, LOW);

  digitalWrite(R_IN1, LOW);
  digitalWrite(R_IN2, LOW);

  currentPWM = 0;
  movement = "STOP";
}

// =============================================
// MOTOR MOVEMENT
// =============================================

void moveForward(int pwm) {

  digitalWrite(L_IN1, HIGH);
  digitalWrite(L_IN2, LOW);

  digitalWrite(R_IN1, HIGH);
  digitalWrite(R_IN2, LOW);

  ledcWrite(L_EN, pwm);
  ledcWrite(R_EN, pwm);

  currentPWM = pwm;
  movement = "FORWARD";
}

void moveBackward(int pwm) {

  digitalWrite(L_IN1, LOW);
  digitalWrite(L_IN2, HIGH);

  digitalWrite(R_IN1, LOW);
  digitalWrite(R_IN2, HIGH);

  ledcWrite(L_EN, pwm);
  ledcWrite(R_EN, pwm);

  currentPWM = pwm;
  movement = "REVERSE";
}

void turnLeft(int pwm) {

  digitalWrite(L_IN1, LOW);
  digitalWrite(L_IN2, HIGH);

  digitalWrite(R_IN1, HIGH);
  digitalWrite(R_IN2, LOW);

  ledcWrite(L_EN, pwm);
  ledcWrite(R_EN, pwm);

  currentPWM = pwm;
  movement = "LEFT";
}

void turnRight(int pwm) {

  digitalWrite(L_IN1, HIGH);
  digitalWrite(L_IN2, LOW);

  digitalWrite(R_IN1, LOW);
  digitalWrite(R_IN2, HIGH);

  ledcWrite(L_EN, pwm);
  ledcWrite(R_EN, pwm);

  currentPWM = pwm;
  movement = "RIGHT";
}

// =============================================
// ULTRASONIC SENSOR READING
// =============================================

int readDistance(int trig, int echo) {

  digitalWrite(trig, LOW);
  delayMicroseconds(3);

  digitalWrite(trig, HIGH);
  delayMicroseconds(10);

  digitalWrite(trig, LOW);

  unsigned long duration =
    pulseIn(echo, HIGH, 25000);

  if (duration == 0) {
    return -1;
  }

  int distance = (int)(duration * 0.0343 / 2);

  if (distance < 2 || distance > 400) {
    return -1;
  }

  return distance;
}

// =============================================
// SENSOR UPDATE
// =============================================

void updateSensors() {

  if (millis() - lastSensorRead < SENSOR_INTERVAL) {
    return;
  }

  lastSensorRead = millis();

  frontDistance = readDistance(F_TRIG, F_ECHO);
  delay(SENSOR_GAP);

  leftDistance = readDistance(L_TRIG, L_ECHO);
  delay(SENSOR_GAP);

  rightDistance = readDistance(R_TRIG, R_ECHO);
}

// =============================================
// 15G ADAPTIVE PWM CONTROL
// =============================================

int calculatePWM(int distance) {

  if (distance < 0) {
    currentGear = 1;
    return 0;
  }

  // G1: Safety stop
  if (distance <= 25) {
    currentGear = 1;
    return 0;
  }

  // G2
  else if (distance <= 40) {
    currentGear = 2;
    return 90;
  }

  // G3
  else if (distance <= 55) {
    currentGear = 3;
    return 92;
  }

  // G4
  else if (distance <= 70) {
    currentGear = 4;
    return 94;
  }

  // G5
  else if (distance <= 85) {
    currentGear = 5;
    return 96;
  }

  // G6
  else if (distance <= 100) {
    currentGear = 6;
    return 98;
  }

  // G7
  else if (distance <= 115) {
    currentGear = 7;
    return 100;
  }

  // G8
  else if (distance <= 130) {
    currentGear = 8;
    return 102;
  }

  // G9
  else if (distance <= 145) {
    currentGear = 9;
    return 104;
  }

  // G10
  else if (distance <= 160) {
    currentGear = 10;
    return 106;
  }

  // G11
  else if (distance <= 175) {
    currentGear = 11;
    return 108;
  }

  // G12
  else if (distance <= 190) {
    currentGear = 12;
    return 110;
  }

  // G13
  else if (distance <= 205) {
    currentGear = 13;
    return 111;
  }

  // G14
  else if (distance <= 220) {
    currentGear = 14;
    return 112;
  }

  // G15
  else {
    currentGear = 15;
    return MAX_PWM;
  }
}

// =============================================
// SENSOR VALIDATION
// =============================================

bool sensorsValid() {

  return (
    frontDistance >= 2 &&
    leftDistance >= 2 &&
    rightDistance >= 2
  );
}

// =============================================
// AUTOMATIC CONTROL
// =============================================

void automaticControl() {

  if (!sensorsValid()) {

    stopMotors();

    turning = false;
    turnPending = false;

    currentGear = 1;
    statusText = "SENSOR ERROR";

    return;
  }

  // Complete an already-started turn
  if (turning) {

    if (millis() - turnStarted < TURN_TIME) {

      if (turnDirection == "LEFT") {
        turnLeft(TURN_PWM);
      }
      else if (turnDirection == "RIGHT") {
        turnRight(TURN_PWM);
      }

      statusText = "OBSTACLE AVOIDANCE";
      return;
    }

    turning = false;
    turnPending = false;
    turnDirection = "STOP";

    stopMotors();
    statusText = "RECHECKING PATH";

    return;
  }

  // Obstacle in front
  if (frontDistance <= BLOCKED_CM) {

    stopMotors();

    currentGear = 1;
    statusText = "OBSTACLE DETECTED";

    if (leftDistance > BLOCKED_CM &&
        rightDistance > BLOCKED_CM) {

      if (leftDistance >= rightDistance) {
        turnDirection = "LEFT";
      } else {
        turnDirection = "RIGHT";
      }
    }

    else if (leftDistance > BLOCKED_CM) {
      turnDirection = "LEFT";
    }

    else if (rightDistance > BLOCKED_CM) {
      turnDirection = "RIGHT";
    }

    else {

      turnDirection = "STOP";
      statusText = "NO CLEAR PATH";

      return;
    }

    turning = true;
    turnStarted = millis();

    return;
  }

  // 15G speed selection
  int pwm = calculatePWM(frontDistance);

  if (pwm <= 0) {
    stopMotors();
    statusText = "SAFETY STOP";
    return;
  }

  moveForward(pwm);

  statusText = "AUTO - GEAR " + String(currentGear);
}

// =============================================
// SEMI-AUTONOMOUS CONTROL
// =============================================

void semiAutomaticControl() {

  if (frontDistance < 0) {

    stopMotors();
    statusText = "FRONT SENSOR ERROR";

    return;
  }

  if (movement == "FORWARD" &&
      frontDistance <= BLOCKED_CM) {

    stopMotors();

    currentGear = 1;
    statusText = "OBSTACLE - SELECT DIRECTION";

    return;
  }

  if (movement == "FORWARD") {

    int pwm = calculatePWM(frontDistance);

    if (pwm > 0) {
      moveForward(pwm);
      statusText = "SEMI AUTO - GEAR " +
                   String(currentGear);
    }
  }
}

// =============================================
// MOBILE DASHBOARD
// =============================================

const char webpage[] PROGMEM = R"rawliteral(

<!DOCTYPE html>
<html>

<head>

<meta name="viewport"
content="width=device-width, initial-scale=1">

<title>AUTOPACE - Way Point</title>

<style>

body {
  background:#101827;
  color:white;
  font-family:Arial;
  text-align:center;
  padding:15px;
}

h2 {
  color:#42d9ff;
}

.panel {
  background:#1e293b;
  padding:16px;
  margin:12px auto;
  border-radius:14px;
  max-width:430px;
}

button {
  padding:14px;
  margin:5px;
  border:0;
  border-radius:9px;
  min-width:85px;
  font-weight:bold;
  background:#2563eb;
  color:white;
}

.stop {
  background:#dc2626;
}

.power {
  background:#16a34a;
}

.value {
  color:#42d9ff;
  font-size:22px;
  font-weight:bold;
}

.gear {
  font-size:35px;
  color:#facc15;
  font-weight:bold;
}

.grid {
  display:grid;
  grid-template-columns:repeat(3,1fr);
}

.small {
  color:#94a3b8;
  font-size:12px;
}

</style>

</head>

<body>

<h2>AUTOPACE - Way Point</h2>

<p class="small">
15G Adaptive Autonomous Mobility System
</p>

<div class="panel">

<h3>POWER CONTROL</h3>

<button class="power"
onclick="send('power','ON')">
POWER ON
</button>

<button class="stop"
onclick="send('power','OFF')">
POWER OFF
</button>

</div>

<div class="panel">

<h3>OPERATING MODE</h3>

<button onclick="send('mode','AUTO')">
AUTOMATIC
</button>

<button onclick="send('mode','SEMI')">
SEMI AUTO
</button>

</div>

<div class="panel">

<h3>MANUAL MOVEMENT</h3>

<div class="grid">

<div></div>

<button onclick="send('move','FORWARD')">
▲
</button>

<div></div>

<button onclick="send('move','LEFT')">
◀
</button>

<button class="stop"
onclick="send('move','STOP')">
STOP
</button>

<button onclick="send('move','RIGHT')">
▶
</button>

<div></div>

<button onclick="send('move','REVERSE')">
▼
</button>

<div></div>

</div>

</div>

<div class="panel">

<h3>15G ADAPTIVE CONTROL</h3>

<div class="gear" id="gear">G1</div>

<p>Current PWM:
<span class="value" id="pwm">0</span>
</p>

<p class="small">
PWM range: 90 - 115
</p>

</div>

<div class="panel">

<h3>SENSOR MONITORING</h3>

<p>FRONT:
<span class="value" id="front">--</span> cm
</p>

<p>LEFT:
<span class="value" id="left">--</span> cm
</p>

<p>RIGHT:
<span class="value" id="right">--</span> cm
</p>

</div>

<div class="panel">

<h3>SYSTEM STATUS</h3>

<p>Movement:
<span id="movement">STOP</span>
</p>

<p>Mode:
<span id="mode">AUTO</span>
</p>

<p>Status:
<span id="status">READY</span>
</p>

<p>Power:
<span id="power">OFF</span>
</p>

</div>

<script>

function send(type,value) {

  fetch('/cmd?type='+type+'&value='+value)
  .then(response=>response.text())
  .then(data=>console.log(data))
  .catch(error=>console.log(error));

}

function update() {

  fetch('/data')
  .then(response=>response.json())
  .then(d=>{

    document.getElementById('front').innerText =
      d.front;

    document.getElementById('left').innerText =
      d.left;

    document.getElementById('right').innerText =
      d.right;

    document.getElementById('pwm').innerText =
      d.pwm;

    document.getElementById('gear').innerText =
      'G'+d.gear;

    document.getElementById('movement').innerText =
      d.movement;

    document.getElementById('status').innerText =
      d.status;

    document.getElementById('mode').innerText =
      d.mode;

    document.getElementById('power').innerText =
      d.power;

  })
  .catch(error=>console.log(error));

}

// Polling also acts as the communication heartbeat.
setInterval(update,500);

update();

</script>

</body>
</html>

)rawliteral";

// =============================================
// WEB SERVER ROOT
// =============================================

void handleRoot() {

  server.send_P(
    200,
    "text/html",
    webpage
  );
}

// =============================================
// WEB COMMAND HANDLER
// =============================================

void handleCommand() {

  String type = server.arg("type");
  String value = server.arg("value");

  lastHeartbeat = millis();

  if (type == "power") {

    if (value == "ON") {

      stopMotors();

      powerOn = true;
      turning = false;
      turnPending = false;

      statusText = "POWER ON";

    } else {

      powerOn = false;

      turning = false;
      turnPending = false;

      stopMotors();

      statusText = "POWER OFF";
    }
  }

  else if (type == "mode") {

    stopMotors();

    turning = false;
    turnPending = false;

    if (value == "AUTO") {

      automaticMode = true;
      statusText = "AUTOMATIC MODE";

    } else if (value == "SEMI") {

      automaticMode = false;
      statusText = "SEMI AUTONOMOUS MODE";
    }
  }

  else if (type == "move") {

    if (!powerOn || automaticMode) {

      server.send(
        403,
        "text/plain",
        "Manual control unavailable"
      );

      return;
    }

    turning = false;

    if (value == "FORWARD") {

      if (frontDistance < 0 ||
          frontDistance <= BLOCKED_CM) {

        stopMotors();
        statusText = "FORWARD BLOCKED";

      } else {

        int pwm = calculatePWM(frontDistance);

        moveForward(pwm);

        statusText = "MANUAL FORWARD";
      }
    }

    else if (value == "REVERSE") {

      moveBackward(MIN_PWM);
      statusText = "MANUAL REVERSE";
    }

    else if (value == "LEFT") {

      if (leftDistance < 0 ||
          leftDistance <= BLOCKED_CM) {

        stopMotors();
        statusText = "LEFT BLOCKED";

      } else {

        turnLeft(TURN_PWM);
        statusText = "MANUAL LEFT";
      }
    }

    else if (value == "RIGHT") {

      if (rightDistance < 0 ||
          rightDistance <= BLOCKED_CM) {

        stopMotors();
        statusText = "RIGHT BLOCKED";

      } else {

        turnRight(TURN_PWM);
        statusText = "MANUAL RIGHT";
      }
    }

    else {

      stopMotors();
      statusText = "MANUAL STOP";
    }
  }

  server.send(200, "text/plain", "OK");
}

// =============================================
// LIVE DATA HANDLER
// =============================================

void handleData() {

  // Dashboard polling keeps the heartbeat alive.
  lastHeartbeat = millis();

  String json = "{";

  json += "\"front\":" + String(frontDistance) + ",";
  json += "\"left\":" + String(leftDistance) + ",";
  json += "\"right\":" + String(rightDistance) + ",";

  json += "\"pwm\":" + String(currentPWM) + ",";
  json += "\"gear\":" + String(currentGear) + ",";

  json += "\"movement\":\"" + movement + "\",";
  json += "\"status\":\"" + statusText + "\",";

  json += "\"mode\":\"";
  json += automaticMode ? "AUTO" : "SEMI";
  json += "\",";

  json += "\"power\":\"";
  json += powerOn ? "ON" : "OFF";
  json += "\"";

  json += "}";

  server.send(
    200,
    "application/json",
    json
  );
}

// =============================================
// SETUP
// =============================================

void setup() {

  Serial.begin(115200);

  pinMode(F_TRIG, OUTPUT);
  pinMode(L_TRIG, OUTPUT);
  pinMode(R_TRIG, OUTPUT);

  pinMode(F_ECHO, INPUT);
  pinMode(L_ECHO, INPUT);
  pinMode(R_ECHO, INPUT);

  setupMotors();

  stopMotors();

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);

  bool wifiStarted = WiFi.softAP(
    ssid,
    password,
    6,
    false,
    4
  );

  Serial.println();
  Serial.println("==========================");
  Serial.println(" AUTOPACE - WAY POINT");
  Serial.println(" 15G SYSTEM INITIALIZED");
  Serial.println("==========================");

  if (wifiStarted) {

    Serial.println("WiFi AP STARTED");

    Serial.print("SSID: ");
    Serial.println(ssid);

    Serial.print("PASSWORD: ");
    Serial.println(password);

    Serial.print("IP ADDRESS: ");
    Serial.println(WiFi.softAPIP());

  } else {

    Serial.println("WIFI START FAILED");
  }

  server.on("/", handleRoot);
  server.on("/cmd", handleCommand);
  server.on("/data", handleData);

  server.begin();

  lastHeartbeat = millis();

  Serial.println("WEB SERVER STARTED");
  Serial.println("SYSTEM READY");
}

// =============================================
// MAIN LOOP
// =============================================

void loop() {

  server.handleClient();

  updateSensors();

  // Communication safety
  if (millis() - lastHeartbeat >
      HEARTBEAT_TIMEOUT) {

    powerOn = false;

    turning = false;
    turnPending = false;

    stopMotors();

    statusText = "COMMUNICATION TIMEOUT";

    return;
  }

  if (!powerOn) {

    stopMotors();

    return;
  }

  if (automaticMode) {

    automaticControl();

  } else {

    semiAutomaticControl();
  }
}
