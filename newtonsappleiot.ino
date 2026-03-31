#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ArduinoJson.h>

const char* AP_SSID = "NewtonsAPPLE";
const char* AP_PASS = "12345678";

#define SDA_PIN            21
#define SCL_PIN            22
#define TOUCH_PIN          T0
#define LED_PIN            2
#define TOUCH_THRESHOLD    500
#define JOLT_THRESHOLD     2.0
#define FREEFALL_THRESHOLD 0.3

const int   MPU     = 0x68;
const float g_const = 9.81;

int16_t ax, ay, az, gx;
float   angle = 0, dt = 0.01, alpha = 0.90;

unsigned long fallStartTime = 0, fallEndTime = 0;
bool freeFallDetected = false;
float lastHeight = 0, lastFallTime = 0;
int   dropCount  = 0;

enum State { IDLE, ARMED, READING, STOPPED };
State currentState = IDLE;

WebServer        server(80);
WebSocketsServer webSocket(81);

// ── Simple Dashboard HTML ─────────────────────────────────────────────
const char DASHBOARD_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>NewtonsAPPLE</title>
<style>
  * { margin:0; padding:0; box-sizing:border-box; }

  body {
    background: #0a0a0a;
    color: #fff;
    font-family: monospace;
    display: flex;
    flex-direction: column;
    align-items: center;
    min-height: 100vh;
    padding: 20px;
  }

  h1 {
    font-size: 28px;
    letter-spacing: 8px;
    color: #00d4ff;
    margin-bottom: 6px;
  }

  .subtitle {
    font-size: 11px;
    color: #444;
    letter-spacing: 3px;
    margin-bottom: 30px;
  }

  /* ── Status Badge ── */
  .status {
    padding: 10px 30px;
    border-radius: 30px;
    font-size: 14px;
    font-weight: bold;
    letter-spacing: 4px;
    margin-bottom: 30px;
    transition: all 0.3s;
  }
  .status.IDLE    { background:#111; color:#555; border:1px solid #333; }
  .status.ARMED   { background:#1a1500; color:#ffd700; border:1px solid #ffd700; }
  .status.READING { background:#001a0d; color:#00ff88; border:1px solid #00ff88; animation: blink 1s infinite; }
  .status.STOPPED { background:#1a0008; color:#ff3355; border:1px solid #ff3355; }

  @keyframes blink {
    0%,100% { opacity:1; }
    50%      { opacity:0.6; }
  }

  /* ── Height Display ── */
  .height-box {
    background: #111;
    border: 1px solid #222;
    border-radius: 16px;
    padding: 30px 50px;
    text-align: center;
    margin-bottom: 20px;
    width: 100%;
    max-width: 400px;
  }

  .height-label {
    font-size: 11px;
    color: #444;
    letter-spacing: 4px;
    margin-bottom: 10px;
  }

  .height-val {
    font-size: 72px;
    font-weight: bold;
    color: #ff6b35;
    line-height: 1;
    transition: all 0.4s;
  }

  .height-unit {
    font-size: 16px;
    color: #555;
    margin-top: 6px;
  }

  .height-cm {
    font-size: 22px;
    color: #888;
    margin-top: 8px;
  }

  .formula {
    font-size: 11px;
    color: #333;
    margin-top: 10px;
    letter-spacing: 2px;
  }

  /* ── Info Cards ── */
  .cards {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 12px;
    width: 100%;
    max-width: 400px;
    margin-bottom: 20px;
  }

  .card {
    background: #111;
    border: 1px solid #222;
    border-radius: 10px;
    padding: 14px;
    text-align: center;
  }

  .card-label {
    font-size: 10px;
    color: #444;
    letter-spacing: 2px;
    margin-bottom: 6px;
  }

  .card-val {
    font-size: 26px;
    color: #00d4ff;
    font-weight: bold;
  }

  .card-unit {
    font-size: 10px;
    color: #333;
    margin-top: 2px;
  }

  /* ── Connection dot ── */
  .conn {
    display: flex;
    align-items: center;
    gap: 8px;
    font-size: 11px;
    color: #444;
    letter-spacing: 2px;
    margin-bottom: 20px;
  }

  .dot {
    width: 8px; height: 8px;
    border-radius: 50%;
    background: #ff3355;
    transition: all 0.3s;
  }
  .dot.on { background: #00ff88; box-shadow: 0 0 8px #00ff88; }

  /* ── Drop count ── */
  .drops {
    font-size: 12px;
    color: #333;
    letter-spacing: 3px;
    margin-bottom: 10px;
  }
  .drops span { color: #00d4ff; }
</style>
</head>
<body>

  <h1>DROPMETER</h1>
  <div class="subtitle">ESP32 · MPU9250 · FREE FALL SENSOR</div>

  <div class="conn">
    <div class="dot" id="dot"></div>
    <span id="connLabel">CONNECTING...</span>
  </div>

  <div class="status IDLE" id="status">IDLE</div>

  <!-- Height -->
  <div class="height-box">
    <div class="height-label">DROP HEIGHT</div>
    <div class="height-val" id="hm">--</div>
    <div class="height-unit">meters</div>
    <div class="height-cm" id="hcm">-- cm</div>
    <div class="formula">h = ½ × 9.81 × t²</div>
  </div>

  <!-- Cards -->
  <div class="cards">
    <div class="card">
      <div class="card-label">FALL TIME</div>
      <div class="card-val" id="ftime">--</div>
      <div class="card-unit">seconds</div>
    </div>
    <div class="card">
      <div class="card-label">G-FORCE</div>
      <div class="card-val" id="gforce">--</div>
      <div class="card-unit">g</div>
    </div>
    <div class="card">
      <div class="card-label">LIVE MAG</div>
      <div class="card-val" id="mag">0.00</div>
      <div class="card-unit">g (now)</div>
    </div>
    <div class="card">
      <div class="card-label">ANGLE</div>
      <div class="card-val" id="angle">--</div>
      <div class="card-unit">degrees</div>
    </div>
  </div>

  <div class="drops">TOTAL DROPS: <span id="drops">0</span></div>

<script>
  let ws, retryTimer;

  function connect() {
    ws = new WebSocket('ws://' + location.hostname + ':81');

    ws.onopen = () => {
      document.getElementById('dot').classList.add('on');
      document.getElementById('connLabel').textContent = 'CONNECTED';
      clearInterval(retryTimer);
    };

    ws.onclose = () => {
      document.getElementById('dot').classList.remove('on');
      document.getElementById('connLabel').textContent = 'RECONNECTING...';
      retryTimer = setInterval(connect, 2000);
    };

    ws.onerror = () => ws.close();

    ws.onmessage = (e) => {
      try {
        const d = JSON.parse(e.data);

        // State
        const el = document.getElementById('status');
        const labels = {
          IDLE:    'IDLE — TOUCH TO ARM',
          ARMED:   '⚡ ARMED — RELEASE TO DROP',
          READING: '▶ READING...',
          STOPPED: '■ IMPACT DETECTED'
        };
        el.textContent = labels[d.state] || d.state;
        el.className   = 'status ' + d.state;

        // Live values always
        document.getElementById('mag').textContent   = parseFloat(d.mag).toFixed(2);
        document.getElementById('angle').textContent = parseFloat(d.angle).toFixed(1);
        document.getElementById('drops').textContent = d.dropCount;

        // Result values on STOPPED
        if (d.state === 'STOPPED' && d.height > 0) {
          document.getElementById('hm').textContent    = parseFloat(d.height).toFixed(3);
          document.getElementById('hcm').textContent   = (d.height * 100).toFixed(1) + ' cm';
          document.getElementById('ftime').textContent = parseFloat(d.fallTime).toFixed(3);
          document.getElementById('gforce').textContent= parseFloat(d.jolt).toFixed(2);
        }

        // Live fall time counter
        if (d.state === 'READING' && d.fallMs > 0) {
          document.getElementById('ftime').textContent = (d.fallMs / 1000).toFixed(3);
        }

      } catch(err) { console.error(err); }
    };
  }

  connect();
</script>
</body>
</html>
)rawliteral";

// ── MPU Init ──────────────────────────────────────────────────────────
void initMPU() {
  Wire.beginTransmission(MPU);
  Wire.write(0x6B); Wire.write(0x00);
  Wire.endTransmission(true);
  delay(100);

  Wire.beginTransmission(MPU);
  Wire.write(0x1C); Wire.write(0x00);
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU);
  Wire.write(0x1B); Wire.write(0x00);
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU);
  Wire.write(0x1A); Wire.write(0x03);
  Wire.endTransmission(true);
}

// ── Read MPU ──────────────────────────────────────────────────────────
void readMPU() {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14, true);
  ax = Wire.read() << 8 | Wire.read();
  ay = Wire.read() << 8 | Wire.read();
  az = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();
  gx = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read();
  Wire.read(); Wire.read();
}

// ── Send JSON ─────────────────────────────────────────────────────────
void sendJSON(String state, float mag, float ang, float height,
              float fallTime, float jolt, unsigned long fallMs) {
  StaticJsonDocument<256> doc;
  doc["state"]     = state;
  doc["mag"]       = mag;
  doc["angle"]     = ang;
  doc["height"]    = height;
  doc["fallTime"]  = fallTime;
  doc["jolt"]      = jolt;
  doc["fallMs"]    = fallMs;
  doc["dropCount"] = dropCount;

  String out;
  serializeJson(doc, out);
  webSocket.broadcastTXT(out);
}

// ── WebSocket Event ───────────────────────────────────────────────────
void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
  if (type == WStype_CONNECTED)
    Serial.printf("Client %u connected\n", num);
}

// ── Setup ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.println("\n══════════════════════════");
  Serial.print("  WiFi : "); Serial.println(AP_SSID);
  Serial.print("  Pass : "); Serial.println(AP_PASS);
  Serial.print("  Open : http://"); Serial.println(WiFi.softAPIP());
  Serial.println("══════════════════════════");

  server.on("/", []() {
    server.send_P(200, "text/html", DASHBOARD_HTML);
  });
  server.begin();

  webSocket.begin();
  webSocket.onEvent(onWsEvent);

  Wire.begin(SDA_PIN, SCL_PIN);
  delay(200);
  initMPU();
  Serial.println("Ready!");
}

// ── Loop ──────────────────────────────────────────────────────────────
void loop() {
  server.handleClient();
  webSocket.loop();

  int  touchValue = touchRead(TOUCH_PIN);
  bool touched    = (touchValue < TOUCH_THRESHOLD);

  switch (currentState) {

    case IDLE:
      if (touched) {
        currentState     = ARMED;
        freeFallDetected = false;
        fallStartTime    = fallEndTime = 0;
        lastHeight       = lastFallTime = 0;
        digitalWrite(LED_PIN, HIGH);
        sendJSON("ARMED", 0, 0, 0, 0, 0, 0);
        Serial.println("[ARMED]");
      }
      break;

    case ARMED:
      if (!touched) {
        currentState     = READING;
        angle            = 0;
        freeFallDetected = false;
        fallStartTime    = fallEndTime = 0;
        sendJSON("READING", 0, 0, 0, 0, 0, 0);
        Serial.println("[READING]");
      }
      break;

    case READING: {
      readMPU();

      // Angle
      float accAngle = atan2((float)ax, (float)az) * 180.0 / PI;
      float gyroRate = gx / 131.0;
      angle = alpha * (angle + gyroRate * dt) + (1.0 - alpha) * accAngle;

      // Magnitude
      float ax_g = ax / 16384.0;
      float ay_g = ay / 16384.0;
      float az_g = az / 16384.0;
      float mag  = sqrt(ax_g*ax_g + ay_g*ay_g + az_g*az_g);

      // Free fall start
      if (mag < FREEFALL_THRESHOLD && !freeFallDetected) {
        freeFallDetected = true;
        fallStartTime    = millis();
        Serial.println("[FREE FALL]");
      }

      unsigned long fallMs = (freeFallDetected && fallStartTime > 0)
                             ? (millis() - fallStartTime) : 0;

      // Jolt = impact
      if (mag > JOLT_THRESHOLD) {
        fallEndTime = millis();
        dropCount++;
        digitalWrite(LED_PIN, LOW);

        float fallTimeSec = 0, height = 0;
        if (fallStartTime > 0) {
          fallTimeSec = (fallEndTime - fallStartTime) / 1000.0;
          height      = 0.5 * g_const * fallTimeSec * fallTimeSec;
        }

        lastHeight   = height;
        lastFallTime = fallTimeSec;
        currentState = STOPPED;

        Serial.printf("[IMPACT] h=%.3fm (%.1fcm) t=%.3fs\n",
                      height, height*100, fallTimeSec);

        sendJSON("STOPPED", mag, angle, height, fallTimeSec, mag, fallMs);
        break;
      }

      // Live update every loop
      sendJSON("READING", mag, angle, lastHeight, lastFallTime, 0, fallMs);
      break;
    }

    case STOPPED:
      if (touched) {
        currentState     = ARMED;
        freeFallDetected = false;
        fallStartTime    = fallEndTime = 0;
        angle            = 0;
        digitalWrite(LED_PIN, HIGH);
        sendJSON("ARMED", 0, 0, lastHeight, lastFallTime, 0, 0);
        Serial.println("[RE-ARMED]");
      }
      break;
  }

  delay(10);
}
