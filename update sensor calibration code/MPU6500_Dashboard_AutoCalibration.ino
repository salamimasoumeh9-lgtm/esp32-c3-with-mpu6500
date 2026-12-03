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
#define MPU_ADDR       0x68
#define WHO_AM_I       0x75
#define PWR_MGMT_1     0x6B
#define ACCEL_CONFIG  0x1C
#define GYRO_CONFIG   0x1B
#define DATA_START    0x3B

// ---------------- AUTO CALIBRATION ----------------
// 200 samples at 50 Hz = approximately 4 seconds.
// Keep the sensor still and flat, with its Z axis pointing upward.
const int CALIBRATION_SAMPLES = 200;
bool calibrationDone = false;
int calibrationCount = 0;
float calibrationSum[6] = {0, 0, 0, 0, 0, 0};

// ---------------- SERVERS ----------------
WebServer server(80);
WebSocketsServer webSocket(81);

// ---------------- CALIBRATION ----------------
float gain[6] = {1, 1, 1, 1, 1, 1};
float offset[6] = {0, 0, 0, 0, 0, 0};

// ---------------- FILTER ----------------
// 0 = OFF, 1 = LOW PASS, 2 = MOVING AVERAGE
int filterMode = 1;
float alpha = 0.2f;
int windowSize = 10;

// ---------------- DATA ----------------
float rawData[6] = {0};
float calibrated[6] = {0};
float filtered[6] = {0};

float history[6][20] = {0};
int historyIndex = 0;
int historyCount = 0;

unsigned long lastSample = 0;
unsigned long lastSend = 0;

uint8_t mpuAddress = MPU_ADDR;

// Forward declaration: used by auto-calibration before its definition.
void sendOffsets();

// ---------------- HTML ----------------
const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MPU6500 Dashboard</title>
<style>
  * { box-sizing: border-box; }
  body {
    background:#101827; color:white; font-family:Arial,sans-serif;
    text-align:center; margin:15px;
  }
  h2 { color:#38bdf8; }
  h3 { color:#e2e8f0; margin-top:24px; }
  #status { color:#fbbf24; font-weight:bold; }
  .grid {
    display:grid; grid-template-columns:repeat(2,minmax(0,1fr)); gap:10px;
  }
  .card {
    background:#1e293b; padding:14px; border-radius:12px; min-width:0;
  }
  .value { font-size:23px; color:#38bdf8; margin-top:5px; }
  input,select,button {
    padding:9px; margin:5px; border-radius:6px; border:none; max-width:100%;
  }
  input { width:82px; }
  button { background:#0284c7; color:white; cursor:pointer; }
  button:active { background:#0369a1; }
  .chart-card { background:#1e293b; padding:12px; border-radius:12px; margin:12px 0; }
  canvas { display:block; width:100%; height:220px; background:#0f172a; border-radius:8px; }
  .legend { display:flex; justify-content:center; gap:18px; flex-wrap:wrap; margin:8px; font-size:13px; }
  .dot { display:inline-block; width:10px; height:10px; border-radius:50%; margin-right:5px; }
  .raw { background:#fbbf24; }
  .processed { background:#38bdf8; }
  .note { color:#cbd5e1; font-size:13px; line-height:1.5; }
  @media(max-width:600px) {
    body { margin:8px; }
    .grid { grid-template-columns:1fr 1fr; }
    input { width:72px; }
  }
</style>
</head>
<body>
<h2>MPU6500 Dashboard</h2>
<p id="status">Connecting...</p>

<h3>Real Time Data (Calibrated + Filtered)</h3>
<div class="grid" id="values">
  <div class="card">Accel X<div class="value" id="v0">0</div></div>
  <div class="card">Accel Y<div class="value" id="v1">0</div></div>
  <div class="card">Accel Z<div class="value" id="v2">0</div></div>
  <div class="card">Gyro X<div class="value" id="v3">0</div></div>
  <div class="card">Gyro Y<div class="value" id="v4">0</div></div>
  <div class="card">Gyro Z<div class="value" id="v5">0</div></div>
</div>

<h3>Acceleration: Raw vs Calibrated + Filtered</h3>
<div class="chart-card">
  <b>Axis X (g)</b>
  <div class="legend">
    <span><i class="dot raw"></i>Raw</span>
    <span><i class="dot processed"></i>Calibrated + Filtered</span>
  </div>
  <canvas id="chartX" width="700" height="220"></canvas>
</div>
<div class="chart-card">
  <b>Axis Y (g)</b>
  <div class="legend">
    <span><i class="dot raw"></i>Raw</span>
    <span><i class="dot processed"></i>Calibrated + Filtered</span>
  </div>
  <canvas id="chartY" width="700" height="220"></canvas>
</div>
<div class="chart-card">
  <b>Axis Z (g)</b>
  <div class="legend">
    <span><i class="dot raw"></i>Raw</span>
    <span><i class="dot processed"></i>Calibrated + Filtered</span>
  </div>
  <canvas id="chartZ" width="700" height="220"></canvas>
</div>

<h3>Calibration</h3>
<p class="note">
  Offset is calculated automatically at startup. Keep the sensor still and flat
  during the calibration period. You can edit any offset or gain below and press
  Apply Settings.
</p>
<div id="calibration"></div>

<h3>Filtering</h3>
<select id="filter">
  <option value="0">OFF</option>
  <option value="1" selected>Low Pass</option>
  <option value="2">Moving Average</option>
</select>
<br>
<label>Alpha:</label>
<input id="alpha" type="number" min="0.01" max="1" step="0.01" value="0.2">
<label>Window:</label>
<input id="window" type="number" min="1" max="20" value="10">
<br>
<button onclick="applyConfig()">Apply Settings</button>

<script>
let ws;
const names = ["Accel X","Accel Y","Accel Z","Gyro X","Gyro Y","Gyro Z"];
let graphRaw = [[],[],[]];
let graphProcessed = [[],[],[]];
const MAX_POINTS = 100;

function createInputs() {
  let html = "";
  for(let i=0;i<6;i++) {
    html += `
      <div class="card">
        <b>${names[i]}</b><br>
        Gain:<br>
        <input type="number" step="0.01" id="g${i}" value="1"><br>
        Offset:<br>
        <input type="number" step="0.0001" id="o${i}" value="0">
      </div>`;
  }
  document.getElementById("calibration").innerHTML =
    '<div class="grid">'+html+'</div>';
}
createInputs();

function setStatus(message) {
  document.getElementById("status").innerText = message;
}

function updateOffsets(d) {
  for(let i=0;i<6;i++) {
    const field = document.getElementById("o"+i);
    // Do not overwrite a field while the user is editing it.
    if(document.activeElement !== field) {
      field.value = Number(d[i+1]).toFixed(4);
    }
  }
}

function connect() {
  ws = new WebSocket("ws://"+location.hostname+":81/");

  ws.onopen = () => setStatus("Connected - waiting for sensor");
  ws.onclose = () => {
    setStatus("Disconnected - Reconnecting");
    setTimeout(connect,2000);
  };
  ws.onerror = () => setStatus("WebSocket connection error");

  ws.onmessage = (event) => {
    const d = event.data.split(",");

    if(d[0] === "O") {
      updateOffsets(d);
      return;
    }

    if(d[0] === "S") {
      setStatus(d.slice(1).join(","));
      return;
    }

    if(d[0] !== "D" || d.length < 13) return;

    // D, raw[0..5], filtered[0..5]
    for(let i=0;i<6;i++) {
      const raw = parseFloat(d[i+1]);
      const processed = parseFloat(d[i+7]);
      if(!Number.isFinite(raw) || !Number.isFinite(processed)) continue;

      document.getElementById("v"+i).innerText = processed.toFixed(3);

      if(i<3) {
        graphRaw[i].push(raw);
        graphProcessed[i].push(processed);
        if(graphRaw[i].length > MAX_POINTS) graphRaw[i].shift();
        if(graphProcessed[i].length > MAX_POINTS) graphProcessed[i].shift();
      }
    }
    drawAllGraphs();
  };
}

function applyConfig() {
  const data = ["CFG"];

  for(let i=0;i<6;i++) data.push(document.getElementById("g"+i).value);
  for(let i=0;i<6;i++) data.push(document.getElementById("o"+i).value);

  data.push(document.getElementById("filter").value);
  data.push(document.getElementById("alpha").value);
  data.push(document.getElementById("window").value);

  if(ws && ws.readyState === WebSocket.OPEN) {
    ws.send(data.join(","));
    setStatus("Settings sent to ESP32");
  } else {
    setStatus("Not connected - settings were not sent");
  }
}

function drawGraph(canvasId, rawValues, processedValues) {
  const canvas = document.getElementById(canvasId);
  const ctx = canvas.getContext("2d");
  const w = canvas.width, h = canvas.height;
  ctx.clearRect(0,0,w,h);

  // Find a shared vertical range for both lines.
  const all = rawValues.concat(processedValues);
  let min = all.length ? Math.min(...all) : -1;
  let max = all.length ? Math.max(...all) : 1;
  if(max-min < 0.05) { min -= 0.5; max += 0.5; }
  const padding = (max-min)*0.15;
  min -= padding; max += padding;

  // Grid
  ctx.strokeStyle = "#334155";
  ctx.lineWidth = 1;
  for(let k=0;k<=4;k++) {
    const y = 10 + k*(h-20)/4;
    ctx.beginPath(); ctx.moveTo(35,y); ctx.lineTo(w-8,y); ctx.stroke();
  }

  function plot(values, color) {
    if(values.length < 2) return;
    ctx.beginPath();
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    for(let i=0;i<values.length;i++) {
      const x = 35 + i*(w-45)/(MAX_POINTS-1);
      const y = h-10 - ((values[i]-min)/(max-min))*(h-20);
      if(i===0) ctx.moveTo(x,y); else ctx.lineTo(x,y);
    }
    ctx.stroke();
  }

  plot(rawValues, "#fbbf24");
  plot(processedValues, "#38bdf8");
}

function drawAllGraphs() {
  drawGraph("chartX",graphRaw[0],graphProcessed[0]);
  drawGraph("chartY",graphRaw[1],graphProcessed[1]);
  drawGraph("chartZ",graphRaw[2],graphProcessed[2]);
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
  if(Wire.endTransmission(false) != 0) return 0xFF;

  Wire.requestFrom(mpuAddress,(uint8_t)1);
  if(Wire.available()) return Wire.read();
  return 0xFF;
}

// ---------------- MPU INIT ----------------
bool initMPU() {
  Wire.beginTransmission(0x68);
  if(Wire.endTransmission() == 0) {
    mpuAddress = 0x68;
  } else {
    Wire.beginTransmission(0x69);
    if(Wire.endTransmission() != 0) return false;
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
  // Gyroscope: +/- 250 degrees/second
  writeRegister(GYRO_CONFIG,0x00);
  return true;
}

// ---------------- READ SENSOR ----------------
bool readMPU() {
  Wire.beginTransmission(mpuAddress);
  Wire.write(DATA_START);
  if(Wire.endTransmission(false) != 0) return false;

  uint8_t count = Wire.requestFrom(mpuAddress,(uint8_t)14);
  if(count != 14) return false;

  int16_t ax = (int16_t)(Wire.read()<<8 | Wire.read());
  int16_t ay = (int16_t)(Wire.read()<<8 | Wire.read());
  int16_t az = (int16_t)(Wire.read()<<8 | Wire.read());
  int16_t temp = (int16_t)(Wire.read()<<8 | Wire.read());
  (void)temp;
  int16_t gx = (int16_t)(Wire.read()<<8 | Wire.read());
  int16_t gy = (int16_t)(Wire.read()<<8 | Wire.read());
  int16_t gz = (int16_t)(Wire.read()<<8 | Wire.read());

  // Acceleration in g; gyro in degrees/second.
  rawData[0] = ax / 16384.0f;
  rawData[1] = ay / 16384.0f;
  rawData[2] = az / 16384.0f;
  rawData[3] = gx / 131.0f;
  rawData[4] = gy / 131.0f;
  rawData[5] = gz / 131.0f;
  return true;
}

// ---------------- RESET FILTER ----------------
void resetFilterState() {
  historyIndex = 0;
  historyCount = 0;
  for(int i=0;i<6;i++) {
    filtered[i] = 0;
    for(int j=0;j<20;j++) history[i][j] = 0;
  }
}

// ---------------- AUTO OFFSET CALIBRATION ----------------
void startAutoCalibration() {
  calibrationDone = false;
  calibrationCount = 0;
  for(int i=0;i<6;i++) calibrationSum[i] = 0;
  resetFilterState();
  Serial.println("Auto calibration started. Keep MPU still and flat.");
}

void updateAutoCalibration() {
  for(int i=0;i<6;i++) calibrationSum[i] += rawData[i];
  calibrationCount++;

  if(calibrationCount >= CALIBRATION_SAMPLES) {
    float mean[6];
    for(int i=0;i<6;i++) mean[i] = calibrationSum[i] / CALIBRATION_SAMPLES;

    // Assumes the board is flat and +Z points upward:
    // X/Y expected acceleration = 0g, Z expected acceleration = +1g.
    offset[0] = mean[0];
    offset[1] = mean[1];
    offset[2] = mean[2] - 1.0f;

    // A stationary gyroscope should read 0 degrees/second.
    offset[3] = mean[3];
    offset[4] = mean[4];
    offset[5] = mean[5];

    calibrationDone = true;
    resetFilterState();

    Serial.println("Auto calibration completed.");
    for(int i=0;i<6;i++) {
      Serial.print("Offset[");
      Serial.print(i);
      Serial.print("] = ");
      Serial.println(offset[i],6);
    }

    sendOffsets();
    webSocket.broadcastTXT("S,Auto calibration complete - offsets can be edited below");
  }
}

// ---------------- FILTER ----------------
void applyFilter() {
  for(int i=0;i<6;i++) {
    calibrated[i] = (rawData[i] - offset[i]) * gain[i];

    if(filterMode == 0) {
      filtered[i] = calibrated[i];
    }
    else if(filterMode == 1) {
      filtered[i] = alpha * calibrated[i] + (1.0f-alpha) * filtered[i];
    }
    else if(filterMode == 2) {
      history[i][historyIndex] = calibrated[i];
      float sum = 0;
      int count = min(historyCount + 1, windowSize);
      for(int j=0;j<count;j++) sum += history[i][j];
      filtered[i] = sum / count;
    }
  }

  if(filterMode == 2 && historyCount < windowSize) historyCount++;
  historyIndex = (historyIndex + 1) % windowSize;
}

// ---------------- SEND OFFSETS ----------------
void sendOffsetsToClient(uint8_t client) {
  char msg[150];
  snprintf(msg,sizeof(msg),"O,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",
    offset[0],offset[1],offset[2],offset[3],offset[4],offset[5]);
  webSocket.sendTXT(client,msg);
}

void sendOffsets() {
  char msg[150];
  snprintf(msg,sizeof(msg),"O,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",
    offset[0],offset[1],offset[2],offset[3],offset[4],offset[5]);
  webSocket.broadcastTXT(msg);
}

// ---------------- WEBSOCKET ----------------
void webSocketEvent(uint8_t client, WStype_t type, uint8_t * payload, size_t length) {
  if(type == WStype_CONNECTED) {
    sendOffsetsToClient(client);
    if(calibrationDone) {
      webSocket.sendTXT(client,"S,Connected - auto calibration complete");
    } else {
      webSocket.sendTXT(client,"S,Auto calibrating - keep sensor still and flat");
    }
    return;
  }

  if(type != WStype_TEXT) return;

  char msg[200];
  if(length >= sizeof(msg)) return;
  memcpy(msg,payload,length);
  msg[length] = '\0';

  if(strncmp(msg,"CFG,",4) == 0) {
    float values[15];
    char *token = strtok(msg+4,",");

    for(int i=0;i<15;i++) {
      if(token == NULL) return;
      values[i] = atof(token);
      token = strtok(NULL,",");
    }

    for(int i=0;i<6;i++) gain[i] = values[i];
    for(int i=0;i<6;i++) offset[i] = values[i+6];

    filterMode = constrain((int)values[12],0,2);
    alpha = constrain(values[13],0.01f,1.0f);
    windowSize = constrain((int)values[14],1,20);

    resetFilterState();
    sendOffsets();
    webSocket.broadcastTXT("S,Settings updated");
    Serial.println("Settings Updated!");
  }
}

// ---------------- SEND DATA ----------------
void sendData() {
  char msg[300];

  // D, raw[0..5], filtered[0..5]
  snprintf(msg,sizeof(msg),
    "D,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f",
    rawData[0],rawData[1],rawData[2],
    rawData[3],rawData[4],rawData[5],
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

  startAutoCalibration();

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
    lastSample = now;

    if(readMPU()) {
      if(!calibrationDone) {
        updateAutoCalibration();
      } else {
        applyFilter();
      }
    }
  }

  // Sending at 20 Hz
  if(now-lastSend >= 50) {
    lastSend = now;
    sendData();
  }
}
