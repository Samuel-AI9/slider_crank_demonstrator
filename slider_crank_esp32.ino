/*
 * Motorized slider-crank demonstrator - ESP32 firmware
 * University of Ibadan, Department of Mechanical Engineering (final-year project, 2026)
 *
 * Target : ESP32 dev module (30-pin), arduino-esp32 core 3.x (uses the 3.x timerBegin/timerAlarm API)
 * Library: "WebSockets" by Markus Sattler (arduinoWebSockets)
 *
 * NOTE FOR AUTHORS: this file was assembled from the Appendix C listing of the project report.
 * The #include lines below were not in that listing and were added to match the classes used.
 * Before publishing, compare this file with the .ino you actually flashed and replace it
 * with the original (after moving the Wi-Fi credentials into secrets.h).
 */
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include "secrets.h"   // copy secrets.example.h to secrets.h and set your own values

// =============================================================
// PIN DEFINITIONS & HARDWARE SETTINGS
// HARDWARE SETTINGS & CORRECTED KINEMATIC CONSTANTS
const int stepPin   = 4;   // A4988 STEP
const int enablePin = 18;  // A4988 ENABLE (active LOW)
// Microstepping Pins (MS1=HIGH, MS2=HIGH, MS3=HIGH -> 1/16 microstepping)
const int ms1Pin = 19;
const int ms2Pin = 21;
const int ms3Pin = 5;
const int stepsPerRev = 3200; // 3200 steps/rev at 1/16 microstepping
// --- KINEMATIC PIVOT-TO-PIVOT MEASUREMENTS (mm) ---
// Note: Always use center-to-center hole distances for vector-loop kinematics.
const float r = 88.0;   // Crank radius (center-to-center pin distance)
const float l = 270.0;  // Connecting rod length (center-to-center pin distance)
const float maxPositionRef = r + l; // Absolute TDC limit (358.0 mm)
// --- RAIL & SLIDER BLOCK PHYSICAL CLEARANCE PARAMETERS ---
const float railOffsetFromAxle = 60.0;  // Distance from motor axle to rail start
const float railLength          = 380.0; // Total physical rail length
const float sliderBlockLength   = 83.0;  // Length of the slider block
// --- WIRELESS HOTSPOT CREDENTIALS (kept out of the repository; see secrets.example.h) ---
const char* ssid = AP_SSID;      // defined in secrets.h (not committed)
const char* password = AP_PASSWORD; // defined in secrets.h (not committed)
// =============================================================
// GLOBAL INSTANCES
WebServer server(80);
WebSocketsServer webSocket = WebSocketsServer(81);
// =============================================================
// HARDWARE-TIMED STEP GENERATION
// Runs independently of loop(), so Wi-Fi/HTTP/WebSocket servicing
// cannot introduce step jitter or missed pulses.
// =============================================================
hw_timer_t *stepTimer = NULL;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool  motorRunning   = false;
volatile long  stepPosition   = 0;      // signed step counter, ISR-owned; "Z" resets this to 0
volatile float stepsPerSecISR = 0;      // current commanded rate
int targetRPM = 20;
unsigned long lastTelemetryTime = 0;
// =============================================================
// ACCELERATION RAMP
// Commanding full speed instantly from a stop exceeds the rotor's
// pull-in frequency and it stalls (buzzes or does nothing) instead of
// turning. Ramping up from a safe starting rate lets it build
// momentum and stay synchronized as the rate climbs.
// =============================================================
const float startRPM = 15.0;           // pull-in-safe starting speed, in RPM
const float rampAccelRPMperSec = 90.0; // RPM gained per second of ramp
// Converted to steps/sec using stepsPerRev, so these stay physically
// meaningful (same real-world RPM behavior) no matter what microstepping
// mode you wire MS1-3 for.
const float startStepsPerSec = (startRPM / 60.0) * stepsPerRev;
const float rampAccelStepsPerSec2 = (rampAccelRPMperSec / 60.0) * stepsPerRev;
float currentStepsPerSec = 0.0;
float targetStepsPerSec  = 0.0;
unsigned long lastRampUpdate = 0;
const unsigned long rampIntervalMs = 20;
void IRAM_ATTR onStepTimer() {
  portENTER_CRITICAL_ISR(&timerMux);
  if (motorRunning) {
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(2);   // satisfies A4988 minimum STEP high time (~1us)
    digitalWrite(stepPin, LOW);
    stepPosition++;
  }
  portEXIT_CRITICAL_ISR(&timerMux);
}
// Reconfigures the timer alarm period to match a target step rate.
void setStepRate(float stepsPerSec) {
  portENTER_CRITICAL(&timerMux);
  stepsPerSecISR = stepsPerSec;
  portEXIT_CRITICAL(&timerMux);
  if (stepsPerSec <= 0.5) {
    timerStop(stepTimer);
    return;
  }
  uint64_t intervalMicros = (uint64_t)(1000000.0 / stepsPerSec);
  if (intervalMicros < 20) intervalMicros = 20;
  timerAlarm(stepTimer, intervalMicros, true, 0);
  timerStart(stepTimer);
}
// =============================================================
// SLIDER-CRANK KINEMATICS (in-line, zero-offset)
//   x(th) = r*cos(th) + sqrt(l^2 - r^2*sin^2(th)),  th = 0 at TDC
// With crank angular speed w and angular acceleration alpha (chain rule):
//   x_dot  = x'(th) * w
//   x_ddot = x''(th) * w^2 + x'(th) * alpha
// The dashboard reports the motion of "Slider Displacement"
// (= maxPositionRef - x), so signs are flipped: positive = slider moving
// TOWARD the axle.
// =============================================================
void sliderKin(float th, float &dxdth, float &d2xdth2) {
  float sn = sinf(th), cs = cosf(th);
  float s = sqrtf(l * l - r * r * sn * sn);
  dxdth   = -r * sn - r * r * sn * cs / s;
  d2xdth2 = -r * cs - r * r * ((cs * cs - sn * sn) / s + r * r * sn * sn * cs * cs / (s * s * s));
}
const float rampAccelRadPerSec2 = (rampAccelRPMperSec / 60.0) * 2.0 * M_PI; // crank alpha during a ramp
// =============================================================
// INTERACTIVE PHONE DASHBOARD INTERFACE
// =============================================================
const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <meta name='viewport' content='width=device-width, initial-scale=1.0'>
    <title>Crank Control Center</title>
    <style>
        body { font-family: 'Segoe UI', Arial, sans-serif; text-align: center; background: #eef2f3; color: #333; margin: 0; padding: 25px; }
        .container { max-width: 500px; margin: auto; background: white; padding: 25px; border-radius: 15px; box-shadow: 0 10px 25px rgba(0,0,0,0.1); }
        h1 { margin-bottom: 5px; font-size: 24px; color: #2c3e50; }
        .status-bar { font-size: 14px; margin-bottom: 25px; color: #7f8c8d; font-weight: bold; }
        .metric-box { display: flex; justify-content: space-between; margin: 12px 0; padding: 15px; background: #f8f9fa; border-radius: 8px; border-left: 5px solid #2ecc71; }
        .metric-label { font-weight: 600; color: #34495e; }
        .metric-value { font-family: monospace; font-size: 20px; font-weight: bold; color: #2c3e50; min-width: 100px; text-align: right; }
        .control-panel { margin: 25px 0; padding: 15px; border-top: 1px solid #eee; }
        .slider { width: 100%; margin: 15px 0; accent-color: #3498db; height: 8px; border-radius: 5px; cursor: pointer; }
        .btn { padding: 15px 25px; font-size: 18px; font-weight: bold; border: none; border-radius: 30px; cursor: pointer; color: white; width: 100%; transition: 0.2s; box-shadow: 0 4px 6px rgba(0,0,0,0.1); margin-bottom: 10px;}
        .btn-start { background: #2ecc71; }
        .btn-stop { background: #e74c3c; }
        .btn-sync { background: #3498db; font-size: 14px; padding: 10px; border-radius: 10px;}
        .btn-record { background: #9b59b6; font-size: 14px; padding: 10px; border-radius: 10px; margin-top: 10px;}
        .chart-title { text-align: left; font-weight: 600; color: #34495e; font-size: 14px; margin: 18px 0 4px; }
        canvas.chart { width: 100%; height: 160px; display: block; background: #f8f9fa; border-radius: 8px; }
        .note { font-size: 11px; color: #7f8c8d; text-align: left; margin: 8px 0 0; line-height: 1.45; }
        .log-box { text-align: left; height: 110px; overflow-y: scroll; background: #2c3e50; color: #2ecc71; font-family: monospace; padding: 12px; border-radius: 8px; font-size: 11px; margin-top: 5px; }
    </style>
</head>
<body>
    <div class="container">
        <h1>Synchronized Crank</h1>
        <div class="status-bar">Link State: <span id="conn-state" style="color:orange;">CONNECTING...</span></div>
        <div class="metric-box"><span class="metric-label">Actual Speed:</span><span class="metric-value" id="val-rpm">0.0 RPM</span></div>
        <div class="metric-box"><span class="metric-label">Crank Angle:</span><span class="metric-value" id="val-ang">0.0&deg;</span></div>
        <div class="metric-box" style="border-left-color: #e67e22;"><span class="metric-label">Distance from Axle:</span><span class="metric-value" id="val-abs">0.00 mm</span></div>
        <div class="metric-box" style="border-left-color: #3498db;"><span class="metric-label">Slider Displacement:</span><span class="metric-value" id="val-pos">0.00 mm</span></div>
        <div class="metric-box" style="border-left-color: #27ae60;"><span class="metric-label">Position on Rail:</span><span class="metric-value" id="val-rail">0.00 mm</span></div>
        <div class="metric-box" style="border-left-color: #8e44ad;"><span class="metric-label">Crank Pin Height (vertical):</span><span class="metric-value" id="val-vy">0.0 mm</span></div>
        <div class="metric-box" style="border-left-color: #c0392b;"><span class="metric-label">Slider Velocity:</span><span class="metric-value" id="val-vel">0.0 mm/s</span></div>
        <div class="metric-box" style="border-left-color: #16a085;"><span class="metric-label">Slider Acceleration:</span><span class="metric-value" id="val-acc">0 mm/s&sup2;</span></div>
        <div class="chart-title">Velocity diagram (mm/s vs crank angle)</div>
        <canvas class="chart" id="chartVel"></canvas>
        <div class="chart-title">Acceleration diagram (mm/s&sup2; vs crank angle)</div>
        <canvas class="chart" id="chartAcc"></canvas>
        <div class="note" id="chartNote">Waiting for mechanism data...</div>
        <div class="control-panel">
            <button class="btn btn-sync" onclick="syncZero()">SET CURRENT POSITION AS 0&deg;</button>
            <hr style="border:0; border-top:1px solid #eee; margin:20px 0;">
            <label class="metric-label">Set Live Target Speed: <span id="slider-val" style="color:#3498db; font-size:22px;">20</span> RPM</label>
            <input type="range" min="20" max="60" value="20" class="slider" id="speedSlider" oninput="updateSpeedText(this.value)" onchange="sendSpeed(this.value)">
            <button id="toggleBtn" class="btn btn-start" onclick="toggleMotor()">START MOTOR RUN</button>
            <button id="recordBtn" class="btn btn-record" onclick="toggleRecording()">START RECORDING (CSV)</button>
        </div>
        <div class="log-box" id="logBox">Data log — press Start Recording to capture timestamped samples...</div>
    </div>
    <script>
        var gateway = `ws://${window.location.hostname}:81/`;
        var websocket;
        var runningState = false;
        var recording = false;
        var recordedData = [];
        var recordStartTime = 0;
        var cfgR = null, cfgL = null;            // pin-to-pin crank / rod lengths, sent by the ESP32 on connect
        var live = { ang: 0, vel: 0, acc: 0 };   // latest telemetry, for the chart markers
        function fmt(v, d) { var s = v.toFixed(d); return (parseFloat(s) === 0) ? (0).toFixed(d) : s; }
        // Same equations as sliderKin() in the firmware. Returns velocity/acceleration of the
        // slider relative to "Slider Displacement" (positive = toward the axle) for a crank
        // turning at constant angular speed w (rad/s).
        function kin(th, w) {
            var sn = Math.sin(th), cs = Math.cos(th);
            var s = Math.sqrt(cfgL * cfgL - cfgR * cfgR * sn * sn);
            var d1 = -cfgR * sn - cfgR * cfgR * sn * cs / s;
            var d2 = -cfgR * cs - cfgR * cfgR * ((cs * cs - sn * sn) / s + cfgR * cfgR * sn * sn * cs * cs / (s * s * s));
            return { vel: -d1 * w, acc: -d2 * w * w };
        }
        function targetOmega() { return 2 * Math.PI * parseFloat(document.getElementById('speedSlider').value) / 60; }
        function drawChart(canvasId, key, color) {
            var cv = document.getElementById(canvasId);
            var dpr = window.devicePixelRatio || 1;
            var W = cv.clientWidth, H = cv.clientHeight;
            if (!W || !H) return;
            if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) {
                cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr);
            }
            var ctx = cv.getContext('2d');
            ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
            ctx.clearRect(0, 0, W, H);
            if (cfgR === null) {
                ctx.fillStyle = '#7f8c8d'; ctx.font = '12px sans-serif'; ctx.textAlign = 'left';
                ctx.fillText('Waiting for mechanism data...', 12, H / 2);
                return;
            }
            var w = targetOmega();
            var vals = [], mn = 0, mx = 0, d, v;
            for (d = 0; d <= 360; d += 2) {
                v = kin(d * Math.PI / 180, w)[key];
                vals.push(v);
                if (v < mn) mn = v;
                if (v > mx) mx = v;
            }
            var lv = live[key];
            if (lv < mn) mn = lv;
            if (lv > mx) mx = lv;
            var span = (mx - mn) || 1;
            mn -= span * 0.08; mx += span * 0.08;
            var L = 52, R = 10, T = 10, B = 24;
            var pw = W - L - R, ph = H - T - B;
            function X(deg) { return L + pw * deg / 360; }
            function Y(val) { return T + ph * (mx - val) / (mx - mn); }
            ctx.lineWidth = 1; ctx.font = '10px sans-serif';
            ctx.strokeStyle = '#dfe6e9'; ctx.fillStyle = '#7f8c8d'; ctx.textAlign = 'center';
            for (var g = 0; g <= 360; g += 90) {
                ctx.beginPath(); ctx.moveTo(X(g), T); ctx.lineTo(X(g), T + ph); ctx.stroke();
                ctx.fillText(g + '\u00B0', X(g), H - 8);
            }
            ctx.strokeStyle = '#95a5a6';
            ctx.beginPath(); ctx.moveTo(L, Y(0)); ctx.lineTo(L + pw, Y(0)); ctx.stroke();
            ctx.textAlign = 'right';
            ctx.fillText(Math.round(mx), L - 4, T + 8);
            ctx.fillText(Math.round(mn), L - 4, T + ph);
            ctx.fillText('0', L - 4, Y(0) + 3);
            ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.beginPath();
            for (var i = 0; i < vals.length; i++) {
                if (i === 0) ctx.moveTo(X(i * 2), Y(vals[i])); else ctx.lineTo(X(i * 2), Y(vals[i]));
            }
            ctx.stroke();
            ctx.strokeStyle = '#2c3e50'; ctx.lineWidth = 1; ctx.setLineDash([4, 3]);
            ctx.beginPath(); ctx.moveTo(X(live.ang), T); ctx.lineTo(X(live.ang), T + ph); ctx.stroke();
            ctx.setLineDash([]);
            ctx.fillStyle = color;
            ctx.beginPath(); ctx.arc(X(live.ang), Y(lv), 5, 0, 2 * Math.PI); ctx.fill();
        }
        function updateNote() {
            if (cfgR === null) return;
            var w = targetOmega(), pv = 0, pa = 0;
            for (var d = 0; d < 360; d++) {
                var k = kin(d * Math.PI / 180, w);
                if (Math.abs(k.vel) > pv) pv = Math.abs(k.vel);
                if (Math.abs(k.acc) > pa) pa = Math.abs(k.acc);
            }
            document.getElementById('chartNote').innerText =
                'Curves: steady-state motion at the target speed (' + document.getElementById('speedSlider').value +
                ' RPM), peak |v| = ' + pv.toFixed(0) + ' mm/s, peak |a| = ' + pa.toFixed(0) +
                ' mm/s\u00B2. Dot: live value. Positive = slider moving toward the axle. ' +
                'Press SET CURRENT POSITION AS 0\u00B0 with the slider fully extended (farthest from the axle) so the angle axis is correct.';
        }
        function redrawCharts() {
            drawChart('chartVel', 'vel', '#c0392b');
            drawChart('chartAcc', 'acc', '#16a085');
            updateNote();
        }
        window.addEventListener('load', initWebSocket);
        window.addEventListener('load', redrawCharts);
        window.addEventListener('resize', redrawCharts);
        function initWebSocket() {
            websocket = new WebSocket(gateway);
            websocket.onopen = function(evt) { document.getElementById('conn-state').innerText = 'ONLINE'; document.getElementById('conn-state').style.color = 'green'; };
            websocket.onclose = function(evt) { document.getElementById('conn-state').innerText = 'OFFLINE'; document.getElementById('conn-state').style.color = 'red'; setTimeout(initWebSocket, 2000); };
            websocket.onmessage = onMessage;
        }
        function onMessage(event) {
            var data = JSON.parse(event.data);
            if (data.cfg) { cfgR = data.r; cfgL = data.l; redrawCharts(); return; }
            document.getElementById('val-rpm').innerText = data.rpm.toFixed(1) + " RPM";
            document.getElementById('val-ang').innerText = data.ang.toFixed(1) + "°";
            document.getElementById('val-abs').innerText = data.abs.toFixed(1) + " mm";
            document.getElementById('val-pos').innerText = data.pos.toFixed(2) + " mm";
            document.getElementById('val-rail').innerText = data.rail.toFixed(1) + " mm";
            document.getElementById('val-vy').innerText = fmt(data.vy, 1) + " mm";
            document.getElementById('val-vel').innerText = fmt(data.vel, 1) + " mm/s";
            document.getElementById('val-acc').innerText = fmt(data.acc, 0) + " mm/s\u00B2";
            live = { ang: data.ang, vel: data.vel, acc: data.acc };
            redrawCharts();
            if (recording) {
                recordedData.push({
                    t: Date.now() - recordStartTime,
                    rpm: data.rpm,
                    ang: data.ang,
                    abs: data.abs,
                    pos: data.pos,
                    rail: data.rail,
                    vy: data.vy,
                    vel: data.vel,
                    acc: data.acc
                });
            }
        }
        function toggleRecording() {
            recording = !recording;
            var btn = document.getElementById('recordBtn');
            var logBox = document.getElementById('logBox');
            if (recording) {
                recordedData = [];
                recordStartTime = Date.now();
                btn.innerText = "STOP & DOWNLOAD CSV";
                logBox.innerHTML = "<div>Recording started — every telemetry sample is being timestamped and logged.</div>";
            } else {
                btn.innerText = "START RECORDING (CSV)";
                downloadCSV();
                logBox.innerHTML += "<div>Saved " + recordedData.length + " samples to CSV.</div>";
            }
        }
        function downloadCSV() {
            var csv = "time_ms,rpm,angle_deg,distance_from_axle_mm,stroke_displacement_mm,position_on_rail_mm,crank_pin_vertical_mm,slider_velocity_mm_s,slider_acceleration_mm_s2\n";
            recordedData.forEach(function(row) {
                csv += row.t + "," + row.rpm + "," + row.ang + "," + row.abs + "," + row.pos + "," + row.rail + "," + row.vy + "," + row.vel + "," + row.acc + "\n";
            });
            var blob = new Blob([csv], { type: 'text/csv' });
            var url = URL.createObjectURL(blob);
            var a = document.createElement('a');
            a.href = url;
            a.download = "crank_data_" + Date.now() + ".csv";
            document.body.appendChild(a);
            a.click();
            document.body.removeChild(a);
            URL.revokeObjectURL(url);
        }
        function updateSpeedText(val) { document.getElementById('slider-val').innerText = val; redrawCharts(); }
        function sendSpeed(val) { websocket.send("S" + val); }
        function syncZero() { websocket.send("Z"); document.getElementById('logBox').innerHTML += "<div>[Calibrated] Locked at 0&deg;!</div>"; }
        function toggleMotor() {
            websocket.send("T");
            runningState = !runningState;
            var btn = document.getElementById('toggleBtn');
            if(runningState) { btn.innerText = "STOP MOTOR"; btn.className = "btn btn-stop"; }
            else { btn.innerText = "START MOTOR"; btn.className = "btn btn-start"; }
        }
    </script>
</body>
</html>
)rawliteral";
// =============================================================
// WIRELESS COMMUNICATION PROCESSING
void handleRoot() {
  server.send_P(200, "text/html", HTML_PAGE);
}
void webSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
    if (type == WStype_TEXT) {
        // Length-aware constructor — don't rely on the payload buffer being null-terminated.
        String msg((char*)payload, length);
        if (msg.startsWith("S")) {
            int newRPM = msg.substring(1).toInt();
            targetRPM = newRPM;
            // Update the ramp's target only — let loop() glide the driver there
            // rather than jumping the rate instantly, which risks a mid-run stall.
            targetStepsPerSec = (targetRPM / 60.0) * stepsPerRev;
        }
        else if (msg.equals("T")) {
            motorRunning = !motorRunning;
            if (!motorRunning) {
                setStepRate(0);
                currentStepsPerSec = 0;
                targetStepsPerSec = 0;
                digitalWrite(enablePin, HIGH); // de-energize coils while idle
            } else {
                digitalWrite(enablePin, LOW);  // energize driver output stage
                targetStepsPerSec = (targetRPM / 60.0) * stepsPerRev;
                currentStepsPerSec = startStepsPerSec; // start at pull-in-safe rate
                setStepRate(currentStepsPerSec);
                lastRampUpdate = millis();
            }
        }
        else if (msg.equals("Z")) {
            // Calibration: declare the current physical position as 0 degrees.
            portENTER_CRITICAL(&timerMux);
            stepPosition = 0;
            portEXIT_CRITICAL(&timerMux);
        }
    }
    else if (type == WStype_CONNECTED) {
        // Send the pin-to-pin geometry once so the phone plots the same mechanism the firmware models.
        String cfg = "{\"cfg\":1,\"r\":" + String(r, 2) + ",\"l\":" + String(l, 2) + "}";
        webSocket.sendTXT(num, cfg);
    }
}
// =============================================================
// MAIN INITIALIZATION
void setup() {
    Serial.begin(115200);
    delay(500);
    pinMode(stepPin, OUTPUT);
    pinMode(enablePin, OUTPUT);
    pinMode(ms1Pin, OUTPUT);
    pinMode(ms2Pin, OUTPUT);
    pinMode(ms3Pin, OUTPUT);
    digitalWrite(enablePin, HIGH);  // start de-energized; enabled only on "T" start command
    digitalWrite(stepPin, LOW);
    // Force 1/16 microstepping (3200 steps/rev) every boot — deterministic,
    // not dependent on a jumper that could be loose, wrong, or disturbed
    // between demos. Must match the stepsPerRev constant above exactly.
    digitalWrite(ms1Pin, HIGH);
    digitalWrite(ms2Pin, HIGH);
    digitalWrite(ms3Pin, HIGH);
    stepTimer = timerBegin(1000000); // 1 MHz tick = 1 microsecond resolution
    timerAttachInterrupt(stepTimer, &onStepTimer);
    timerStop(stepTimer); // stays idle until the first "T" start command
    WiFi.softAP(ssid, password);
    Serial.println("\n--- WIRELESS TELEMETRY DRIVE ONLINE ---");
    Serial.print("Phone URL Link: http://");
    Serial.println(WiFi.softAPIP());
    server.on("/", handleRoot);
    server.begin();
    webSocket.begin();
    webSocket.onEvent(webSocketEvent);
}
// =============================================================
// EXECUTION LOOP
void loop() {
    server.handleClient();
    webSocket.loop();
    // --- Acceleration ramp ---
    if (motorRunning && millis() - lastRampUpdate >= rampIntervalMs) {
        lastRampUpdate = millis();
        float deltaThisTick = rampAccelStepsPerSec2 * (rampIntervalMs / 1000.0);
        if (currentStepsPerSec < targetStepsPerSec) {
            currentStepsPerSec += deltaThisTick;
            if (currentStepsPerSec > targetStepsPerSec) currentStepsPerSec = targetStepsPerSec;
            setStepRate(currentStepsPerSec);
        } else if (currentStepsPerSec > targetStepsPerSec) {
            currentStepsPerSec -= deltaThisTick;
            if (currentStepsPerSec < targetStepsPerSec) currentStepsPerSec = targetStepsPerSec;
            setStepRate(currentStepsPerSec);
        }
    }
    if (millis() - lastTelemetryTime > 100) {
        lastTelemetryTime = millis();
        portENTER_CRITICAL(&timerMux);
        long totalSteps = stepPosition;
        float liveStepsPerSec = stepsPerSecISR;
        portEXIT_CRITICAL(&timerMux);
        int cycleLocation = totalSteps % stepsPerRev;
        if (cycleLocation < 0) cycleLocation += stepsPerRev;
        float thetaDegrees = (cycleLocation / (float)stepsPerRev) * 360.0;
        float thetaRadians = thetaDegrees * (M_PI / 180.0);
        float rawSliderPos = r * cos(thetaRadians) + sqrt(pow(l, 2) - pow(r * sin(thetaRadians), 2));
        float travelDisplacement = maxPositionRef - rawSliderPos; // travel from top dead center
        float railPosition = rawSliderPos - railOffsetFromAxle;   // pin position measured from the rail's own near end
        float liveRPM = motorRunning ? (liveStepsPerSec / stepsPerRev) * 60.0 : 0.0;
        // Vertical height of the crank pin (crank-to-rod joint) relative to the motor shaft.
        // Positive during the first half-turn after "Set 0 deg" (theta = 0 at TDC).
        float crankVertical = r * sinf(thetaRadians);
        // Slider velocity / acceleration from the current crank speed (and ramp acceleration).
        float omega = motorRunning ? (2.0 * M_PI * liveStepsPerSec / stepsPerRev) : 0.0;
        float alpha = 0.0;
        if (motorRunning) {
            if (currentStepsPerSec < targetStepsPerSec)      alpha =  rampAccelRadPerSec2;
            else if (currentStepsPerSec > targetStepsPerSec) alpha = -rampAccelRadPerSec2;
        }
        float dxdth, d2xdth2;
        sliderKin(thetaRadians, dxdth, d2xdth2);
        float sliderVelocity     = motorRunning ? -(dxdth * omega) : 0.0;                          // mm/s
        float sliderAcceleration = motorRunning ? -(d2xdth2 * omega * omega + dxdth * alpha) : 0.0; // mm/s^2
        String jsonPayload = "{";
        jsonPayload += "\"rpm\":" + String(liveRPM, 1) + ",";
        jsonPayload += "\"ang\":" + String(thetaDegrees, 1) + ",";
        jsonPayload += "\"abs\":" + String(rawSliderPos, 1) + ",";
        jsonPayload += "\"pos\":" + String(travelDisplacement, 2) + ",";
        jsonPayload += "\"rail\":" + String(railPosition, 1) + ",";
        jsonPayload += "\"vy\":" + String(crankVertical, 1) + ",";
        jsonPayload += "\"vel\":" + String(sliderVelocity, 1) + ",";
        jsonPayload += "\"acc\":" + String(sliderAcceleration, 1);
        jsonPayload += "}";
        webSocket.broadcastTXT(jsonPayload);
    }
}
