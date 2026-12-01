
#include <WiFi.h>
#include <Wire.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

// ---------------- WIFI ----------------
const char* ssid = "MPU6500-Dashboard";
const char* password = "12345678";

// ---------------- PINS ----------------
#define SDA_PIN 8
#define SCL_PIN 9

// ---------------- MPU6500 ----------------
#define MPU_ADDR 0x68

#define WHO_AM_I       0x75
#define PWR_MGMT_1     0x6B
#define ACCEL_CONFIG   0x1C
#define GYRO_CONFIG    0x1B
#define DATA_START     0x3B

// ---------------- SERVERS ----------------
WebServer server(80);
WebSocketsServer webSocket(81);

// ---------------- CALIBRATION ----------------
float gain[6] = {1,1,1,1,1,1};
float offset[6] = {0,0,0,0,0,0};

// ---------------- FILTER ----------------
// 0 = OFF
// 1 = LOW PASS
// 2 = MOVING AVERAGE

int filterMode = 1;
float alpha = 0.2;
int windowSize = 10;

// ---------------- DATA ----------------
float rawData[6];
float calibrated[6];
float filtered[6];

float history[6][20] = {0};
int historyIndex = 0;

unsigned long lastSample = 0;
unsigned long lastSend = 0;

uint8_t mpuAddress = MPU_ADDR;

// ---------------- HTML ----------------
const char webpage[] PROGMEM = R"rawliteral(

<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">

<title>MPU6500 Dashboard</title>

<style>
body {
  background:#101827;
  color:white;
  font-family:Arial;
  text-align:center;
  margin:15px;
}

h2 { color:#38bdf8; }

.grid {
  display:grid;
  grid-template-columns:repeat(2,1fr);
  gap:10px;
}

.card {
  background:#1e293b;
  padding:15px;
  border-radius:12px;
}

.value {
  font-size:25px;
  color:#38bdf8;
}

input,select,button {
  padding:9px;
  margin:5px;
  border-radius:6px;
  border:none;
  max-width:100%;
}

input { width:75px; }

button {
  background:#0284c7;
  color:white;
  cursor:pointer;
}

canvas {
  width:100%;
  background:#1e293b;
  border-radius:10px;
}
</style>
</head>

<body>

<h2>MPU6500 Dashboard</h2>

<p id="status">Connecting...</p>

<h3>Real Time Data</h3>

<div class="grid" id="values">

<div class="card">Accel X<div class="value" id="v0">0</div></div>
<div class="card">Accel Y<div class="value" id="v1">0</div></div>
<div class="card">Accel Z<div class="value" id="v2">0</div></div>

<div class="card">Gyro X<div class="value" id="v3">0</div></div>
<div class="card">Gyro Y<div class="value" id="v4">0</div></div>
<div class="card">Gyro Z<div class="value" id="v5">0</div></div>

</div>

<h3>Acceleration Graph</h3>
<canvas id="chart" width="600" height="220"></canvas>

<h3>Calibration</h3>

<div id="calibration"></div>

<h3>Filtering</h3>

<select id="filter">
<option value="0">OFF</option>
<option value="1" selected>Low Pass</option>
<option value="2">Moving Average</option>
</select>

<br>

<label>Alpha:</label>
<input id="alpha" type="number" min="0.01"
max="1" step="0.01" value="0.2">

<label>Window:</label>
<input id="window" type="number" min="1"
max="20" value="10">

<br>

<button onclick="applyConfig()">Apply Settings</button>

<script>

let ws;

const names = [
"Accel X","Accel Y","Accel Z",
"Gyro X","Gyro Y","Gyro Z"
];

let gains = [1,1,1,1,1,1];
let offsets = [0,0,0,0,0,0];

let graph = [[],[],[]];

function createInputs() {

let html = "";

for(let i=0;i<6;i++) {

html += `
<div class="card">
<b>${names[i]}</b><br>
Gain:
<input type="number" step="0.01"
id="g${i}" value="1">

Offset:
<input type="number" step="0.01"
id="o${i}" value="0">
</div>
`;

}

document.getElementById("calibration").innerHTML =
'<div class="grid">'+html+'</div>';

}

createInputs();

function connect() {

ws = new WebSocket("ws://"+location.hostname+":81/");

ws.onopen = () => {
document.getElementById("status").innerText =
"Connected";
};

ws.onclose = () => {
document.getElementById("status").innerText =
"Disconnected - Reconnecting";
setTimeout(connect,2000);
};

ws.onmessage = (event) => {

let d = event.data.split(",");

if(d[0] !== "D") return;

for(let i=0;i<6;i++) {

let val = parseFloat(d[i+1]);

document.getElementById("v"+i).innerText =
val.toFixed(3);

if(i<3) {
graph[i].push(val);
if(graph[i].length>100) graph[i].shift();
}

}

drawGraph();

};

}

function applyConfig() {

let data = ["CFG"];

for(let i=0;i<6;i++) {
data.push(document.getElementById("g"+i).value);
}

for(let i=0;i<6;i++) {
data.push(document.getElementById("o"+i).value);
}

data.push(document.getElementById("filter").value);
data.push(document.getElementById("alpha").value);
data.push(document.getElementById("window").value);

if(ws && ws.readyState===WebSocket.OPEN) {
ws.send(data.join(","));
}

}

function drawGraph() {

let c = document.getElementById("chart");
let ctx = c.getContext("2d");

ctx.clearRect(0,0,c.width,c.height);

let colors = ["#38bdf8","#4ade80","#f87171"];

for(let j=0;j<3;j++) {

ctx.beginPath();
ctx.strokeStyle=colors[j];
ctx.lineWidth=2;

for(let i=0;i<graph[j].length;i++) {

let x=i*6;
let y=110-graph[j][i]*50;

if(i===0) ctx.moveTo(x,y);
else ctx.lineTo(x,y);

}

ctx.stroke();

}

}

connect();

</script>

</body>
</html>

)rawliteral";

// ---------------- I2C FUNCTIONS ----------------

void writeRegister(uint8_t reg, uint8_t value) {

  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();

}

uint8_t readRegister(uint8_t reg) {

  Wire.beginTransmission(mpuAddress);
  Wire.write(reg);

  if(Wire.endTransmission(false) != 0)
    return 0xFF;

  Wire.requestFrom(mpuAddress,(uint8_t)1);

  if(Wire.available())
    return Wire.read();

  return 0xFF;
}

// ---------------- MPU INIT ----------------

bool initMPU() {

  Wire.beginTransmission(0x68);
  if(Wire.endTransmission() == 0) {
    mpuAddress = 0x68;
  }
  else {
    Wire.beginTransmission(0x69);
    if(Wire.endTransmission() != 0)
      return false;

    mpuAddress = 0x69;
  }

  writeRegister(PWR_MGMT_1,0x00);
  delay(100);

  uint8_t id = readRegister(WHO_AM_I);

  Serial.print("WHO_AM_I: 0x");
  Serial.println(id,HEX);

  if(id != 0x70) {
    Serial.println("Warning: unexpected MPU ID");
  }

  // Accelerometer: +/- 2g
  writeRegister(ACCEL_CONFIG,0x00);

  // Gyroscope: +/- 250 degree/s
  writeRegister(GYRO_CONFIG,0x00);

  return true;
}

// ---------------- READ SENSOR ----------------

bool readMPU() {

  Wire.beginTransmission(mpuAddress);
  Wire.write(DATA_START);

  if(Wire.endTransmission(false) != 0)
    return false;

  uint8_t count = Wire.requestFrom(mpuAddress,(uint8_t)14);

  if(count != 14)
    return false;

  int16_t ax = Wire.read()<<8 | Wire.read();
  int16_t ay = Wire.read()<<8 | Wire.read();
  int16_t az = Wire.read()<<8 | Wire.read();

  int16_t temp = Wire.read()<<8 | Wire.read();

  int16_t gx = Wire.read()<<8 | Wire.read();
  int16_t gy = Wire.read()<<8 | Wire.read();
  int16_t gz = Wire.read()<<8 | Wire.read();

  rawData[0] = ax / 16384.0;
  rawData[1] = ay / 16384.0;
  rawData[2] = az / 16384.0;

  rawData[3] = gx / 131.0;
  rawData[4] = gy / 131.0;
  rawData[5] = gz / 131.0;

  return true;
}

// ---------------- FILTER ----------------

void applyFilter() {

  for(int i=0;i<6;i++) {

    calibrated[i] =
      (rawData[i]-offset[i])*gain[i];

    if(filterMode == 0) {

      filtered[i] = calibrated[i];

    }

    else if(filterMode == 1) {

      filtered[i] =
        alpha*calibrated[i] +
        (1-alpha)*filtered[i];

    }

    else if(filterMode == 2) {

      history[i][historyIndex] =
        calibrated[i];

      float sum = 0;

      for(int j=0;j<windowSize;j++) {
        sum += history[i][j];
      }

      filtered[i] = sum/windowSize;

    }

  }

  historyIndex =
    (historyIndex+1)%windowSize;

}

// ---------------- WEBSOCKET ----------------

void webSocketEvent(uint8_t client,
                    WStype_t type,
                    uint8_t * payload,
                    size_t length) {

  if(type == WStype_TEXT) {

    char msg[200];

    if(length >= sizeof(msg))
      return;

    memcpy(msg,payload,length);
    msg[length]='\0';

    if(strncmp(msg,"CFG,",4)==0) {

      float values[15];

      char * token = strtok(msg+4,",");

      for(int i=0;i<15;i++) {

        if(token == NULL)
          return;

        values[i] = atof(token);
        token = strtok(NULL,",");

      }

      for(int i=0;i<6;i++)
        gain[i] = values[i];

      for(int i=0;i<6;i++)
        offset[i] = values[i+6];

      filterMode = constrain((int)values[12],0,2);

      alpha = constrain(values[13],0.01f,1.0f);

      windowSize = constrain((int)values[14],1,20);

      historyIndex=0;

      for(int i=0;i<6;i++) {
        for(int j=0;j<20;j++)
          history[i][j]=0;
      }

      Serial.println("Settings Updated!");

    }

  }

}

// ---------------- SEND DATA ----------------

void sendData() {

  char msg[150];

  snprintf(msg,sizeof(msg),
    "D,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f",
    filtered[0],filtered[1],filtered[2],
    filtered[3],filtered[4],filtered[5]);

  webSocket.broadcastTXT(msg);

}

// ---------------- SETUP ----------------

void setup() {

  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN,SCL_PIN);
  Wire.setClock(400000);

  Serial.println("Starting MPU6500...");

  if(!initMPU()) {
    Serial.println("MPU NOT FOUND!");
    while(1) delay(1000);
  }

  Serial.println("MPU initialized!");

  WiFi.softAP(ssid,password);

  Serial.println("WiFi Started");
  Serial.print("IP Address: ");
  Serial.println(WiFi.softAPIP());

  server.on("/",[]() {

    server.send_P(200,"text/html",webpage);

  });

  server.begin();

  webSocket.begin();
  webSocket.onEvent(webSocketEvent);

  Serial.println("Web Server Started");

}

// ---------------- LOOP ----------------

void loop() {

  server.handleClient();
  webSocket.loop();

  unsigned long now = millis();

  // Sampling at 50 Hz
  if(now-lastSample >= 20) {

    lastSample=now;

    if(readMPU()) {

      applyFilter();

    }

  }

  // Sending at 20 Hz
  if(now-lastSend >= 50) {

    lastSend=now;
    sendData();

  }

}
