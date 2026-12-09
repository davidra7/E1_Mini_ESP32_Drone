// Web remote server

#if WEB_RC_ENABLED

#include <WebServer.h>
#include <WiFi.h>
#include "web_rc_html.h"
#include "board_config.h"

// Unified flight-control variables (written by protocol adapters, shared with SBUS/MAVLink)
extern float t;
extern float controlTime;
extern float controlRoll, controlPitch, controlYaw, controlThrottle, controlMode;

// ==================== Configuration constants ====================
#define WEB_RC_TIMEOUT_MS    10000          // Connection timeout: no packet for this long (ms) means disconnected; must exceed heartbeat interval
// VBAT_ADC_PIN / VBAT_ADC_SAMPLES / VBAT_DIVIDER moved to battery.ino

// ==================== Connection state flags ====================
bool webRCEnabled    = false;  // Web RC has a valid connection (updated every frame by readWebRC())
bool useWebRC        = false;  // Web RC is currently in control (kept in sync with webRCEnabled)
bool webRCUpdated    = false;  // at least one stick packet received (false before first connection)
bool webConsoleEnabled = false; // Web debug console switch: enabled by POST /console/enable; print() then writes to the buffer
char webRCWarnMsg[64] = ""; // warning message pending for the front-end; cleared after being sent once

// ==================== Last processed request context (used to build the response)====================
static int lastProcType        = 0;   // 1=stick 2=button 4=heartbeat
static int lastProcButtonIdx   = -1;  // button event: button index (0~15), -1 for other requests
static int lastProcButtonState = -1;  // button event: pressed=1/released=0, -1 for other requests

// ==================== Stick staging values (read by the status endpoint)====================
// Units: throttle 0~100 (%), attitude axes ±30 (deg), pressed=1/released=0
float webRCRoll     = 0.0f;
float webRCPitch    = 0.0f;
float webRCYaw      = 0.0f;
float webRCThrottle = 0.0f;
uint16_t webRCButtons    = 0;       // 16-bit button bitmask, bit0=arm bit1=disarm bit2=e-stop bit6=STAB bit7=ACRO bit8=ALTHOLD
unsigned long webRCLastUpdate = 0;  // millis() timestamp of the last received packet

// ==================== Sensitivity scaling ====================
// Final output = processed angle x scale / STICK_MAX, written to control* ([-1,1])
// Lower scale = softer response; higher = more sensitive
float webRCThrottleScale = 1.0f;    // max throttle limit, 1.0=100%, 0.8=throttle capped at 80%
float webRCStickScale    = 0.85f;   // roll/pitch sensitivity, suggested range 0.5~1.0
float webRCYawScale      = 0.68f;   // yaw sensitivity, set lower because yaw inertia is small, suggested range 0.3~0.8

// ==================== Deadzone ====================
// Normalized space (0~1 ratio); stick centering error inside the deadzone outputs 0
// Larger = wider neutral zone, fewer false inputs; smaller = more responsive but drifts easily
float stickDeadzone    = 0.06f;     // shared by roll/pitch/yaw, 6% normalized deadzone
float throttleDeadzone = 0.06f;     // throttle low-end deadzone; output is 0% below this ratio (debounce)

// ==================== Input ranges (do not change casually; must match the front-end)====================
static const float THROTTLE_MIN = 0.0f;    // throttle output minimum (%)
static const float THROTTLE_MAX = 100.0f;  // throttle output maximum (%)
static const float STICK_MAX    = 30.0f;   // max attitude angle (deg), corresponds to full front-end deflection; change PID TILT_MAX together with it
static const float RAW_MAX      = 100.0f;  // front-end stick normalized full-scale value; front-end JS always outputs ±100

// ==================== Internal state (runtime, do not modify manually)====================
static float lastValidThrottle = 0.0f;     // last validated throttle value, used as fallback on error
static float lastValidRoll     = 0.0f;     // last validated roll value
static float lastValidPitch    = 0.0f;     // last validated pitch value
static float lastValidYaw      = 0.0f;     // last validated yaw value
static unsigned long lastDataErrorTime = 0; // last data error time, used to rate-limit error logging

// ==================== Web server ====================
WebServer webRCServer(80);          // main server: port 80 (standard HTTP, no port needed in the URL)

// ------Legacy PCB-printed address :8080 -> 301 redirect to port 80; remove once all legacy addresses are retired------------
// Port 8080 compatibility redirect: heap pointer, constructed dynamically in setupWebRC(), only 4 bytes of BSS
// ESP32-C3 has no legacy users; compiled out to avoid a 200ms spin block on a single core and extra socket usage
#ifndef CONFIG_IDF_TARGET_ESP32C3
static WiFiServer* redirectServer8080 = nullptr;
#endif
// ------Legacy PCB-printed address :8080 -> 301 redirect to port 80; remove once all legacy addresses are retired------------

// ==================== Console log buffer ====================
#define CONSOLE_LINES    BOARD_CONSOLE_LINES    // console line count: C3=20 (saves ~7KB RAM) / ESP32&S3=50
#define CONSOLE_LINE_LEN BOARD_CONSOLE_LINE_LEN  // characters per line: C3=160 / ESP32&S3=240
static char consoleBuf[CONSOLE_LINES][CONSOLE_LINE_LEN];
static int  consoleTail   = 0;
static int  consoleFilled = 0;
static int  consoleTotal  = 0;   // monotonically increasing total line count, for incremental fetch

#define CONSOLE_CMD_QUEUE_SIZE 4
#define CONSOLE_CMD_LEN 64
static char consoleCmdQueue[CONSOLE_CMD_QUEUE_SIZE][CONSOLE_CMD_LEN];
static int  consoleCmdHead  = 0;
static int  consoleCmdTail  = 0;
static int  consoleCmdCount = 0;

bool enqueueConsoleCmd(const char* cmd) {
    if (!cmd || !*cmd) return false;
    if (consoleCmdCount >= CONSOLE_CMD_QUEUE_SIZE) return false;
    strncpy(consoleCmdQueue[consoleCmdTail], cmd, CONSOLE_CMD_LEN - 1);
    consoleCmdQueue[consoleCmdTail][CONSOLE_CMD_LEN - 1] = '\0';
    consoleCmdTail = (consoleCmdTail + 1) % CONSOLE_CMD_QUEUE_SIZE;
    consoleCmdCount++;
    return true;
}

void processConsoleCommandQueue() {
    if (consoleCmdCount <= 0) return;

    String cmd = consoleCmdQueue[consoleCmdHead];
    consoleCmdHead = (consoleCmdHead + 1) % CONSOLE_CMD_QUEUE_SIZE;
    consoleCmdCount--;
    doCommand(cmd, false);
}

void webLog(const char* msg) {
    // Split on \n when writing, so newlines do not corrupt the JSON
    const char* start = msg;
    while (*start) {
        const char* end = strchr(start, '\n');
        int len = end ? (int)(end - start) : (int)strlen(start);
        if (len > 0) {
            int copy = (len < CONSOLE_LINE_LEN - 1) ? len : (CONSOLE_LINE_LEN - 1);
            strncpy(consoleBuf[consoleTail], start, copy);
            consoleBuf[consoleTail][copy] = '\0';
            consoleTail = (consoleTail + 1) % CONSOLE_LINES;
            if (consoleFilled < CONSOLE_LINES) consoleFilled++;
            consoleTotal++;
        }
        if (!end) break;
        start = end + 1;
    }
}

// ==================== Stick processing ====================

// Normalized-space deadzone (input/output both in [-1, 1])
// The part beyond the deadzone is linearly remapped to full range, so full stick = full output
float applyDeadzone(float norm, float deadzone) {
    if (fabsf(norm) < deadzone) return 0.0f;
    float sign = (norm > 0.0f) ? 1.0f : -1.0f;
    return sign * (fabsf(norm) - deadzone) / (1.0f - deadzone);
}

// Process attitude axes (roll/pitch/yaw)
// Input raw ∈ [-100, +100], output ∈ [-STICK_MAX, +STICK_MAX] (deg)
float processAxis(float raw, float& lastValid) {
    if (isnan(raw) || isinf(raw) || fabsf(raw) > 1000.0f) {
        if (millis() - lastDataErrorTime > 2000) lastDataErrorTime = millis();
        return lastValid;
    }
    float norm = constrain(raw, -RAW_MAX, RAW_MAX) / RAW_MAX;
    norm = applyDeadzone(norm, stickDeadzone);
    lastValid = norm * STICK_MAX;
    return lastValid;
}

// Process throttle axis
// Front-end: left stick Y axis, bottom=-100, top=+100
// Output: pct ∈ [0, 100]
float processThrottle(float raw) {
    if (isnan(raw) || isinf(raw) || fabsf(raw) > 1000.0f) return lastValidThrottle;
    raw = constrain(raw, -RAW_MAX, RAW_MAX);
    // Linear mapping: -100→0%, 0→50%, +100→100%
    float pct = (raw + RAW_MAX) / (2.0f * RAW_MAX) * THROTTLE_MAX;
    if (pct < throttleDeadzone * THROTTLE_MAX) pct = 0.0f;
    pct = constrain(pct * webRCThrottleScale, THROTTLE_MIN, THROTTLE_MAX);
    lastValidThrottle = pct;
    return pct;
}

// ==================== Core data processing ====================

void setWebRCInput(float roll, float pitch, float yaw, float throttle, uint16_t buttons) {
    float pThrottle = processThrottle(throttle);
    float pYaw      = processAxis(yaw,   lastValidYaw);
    float pPitch    = processAxis(pitch, lastValidPitch);
    float pRoll     = processAxis(roll,  lastValidRoll);

    // Store processed values (read by the status endpoint)
    webRCThrottle = pThrottle;
    webRCYaw      = pYaw;
    webRCPitch    = pPitch;
    webRCRoll     = pRoll;
    webRCButtons  = buttons;
    webRCLastUpdate = millis();
    webRCUpdated  = true;

    // Write unified control variables (same path as SBUS/MAVLink)
    controlRoll     = constrain(pRoll  * webRCStickScale / STICK_MAX, -1.0f, 1.0f);
    controlPitch    = constrain(pPitch * webRCStickScale / STICK_MAX, -1.0f, 1.0f);
    controlYaw      = constrain(pYaw   * webRCYawScale   / STICK_MAX, -1.0f, 1.0f);
    controlThrottle = pThrottle / THROTTLE_MAX;
    controlMode     = NAN;
    controlTime     = t;

    static float lastPrintedThrottle = -1.0f;
    if (fabsf(pThrottle - lastPrintedThrottle) > 5.0f) {
        print("WebRC T=%.0f%% R=%.1f P=%.1f Y=%.1f Btn=0x%04X\n",
              pThrottle, pRoll, pPitch, pYaw, buttons);
        lastPrintedThrottle = pThrottle;
    }
}

// ==================== JSON protocol handler ====================

const char* findJsonValue(const char* json, const char* key) {
    const char* p = strstr(json, key);
    if (!p) return nullptr;
    p = strchr(p, ':');
    if (!p) return nullptr;
    p++;
    while (*p == ' ' || *p == '"') p++;
    return p;
}

bool handleJSONProtocol(String& body) {
    if (body.length() == 0 || body.indexOf('{') == -1) return false;
    const char* json = body.c_str();
    const char* typePos = strstr(json, "\"t\":");
    if (!typePos) return false;
    int type = atoi(typePos + 4);
    const char* v;

    lastProcType        = type;
    lastProcButtonIdx   = -1;
    lastProcButtonState = -1;

    switch (type) {
        case 1: { // Stick data
            float th = 0, r = 0, p = 0, y = 0;
            uint32_t ts = 0;
            if ((v = findJsonValue(json, "\"th\""))) th = atof(v);
            if ((v = findJsonValue(json, "\"r\"")))  r  = atof(v);
            if ((v = findJsonValue(json, "\"p\"")))  p  = atof(v);
            if ((v = findJsonValue(json, "\"y\"")))  y  = atof(v);
            if ((v = findJsonValue(json, "\"ts\""))) ts = atol(v);
            setWebRCInput(r, p, y, th, webRCButtons);
            break;
        }
        case 2: { // Button event
            int idx = 0, state = 0;
            uint32_t ts = 0;
            if ((v = findJsonValue(json, "\"b\"")))  idx   = atoi(v);
            if ((v = findJsonValue(json, "\"s\"")))  state = atoi(v);
            if ((v = findJsonValue(json, "\"ts\""))) ts    = atol(v);
            if (idx >= 0 && idx < 16) {
                if (state) webRCButtons |=  (1 << idx);
                else       webRCButtons &= ~(1 << idx);
                webRCLastUpdate = millis();
                webRCUpdated    = true;
                lastProcButtonIdx   = idx;
                lastProcButtonState = state;
            }
            break;
        }
        case 4: // Heartbeat
            webRCLastUpdate = millis();
            webRCUpdated    = true;
            break;
    }
    return true;
}

void setWebRCWarn(const char* msg) {
    strncpy(webRCWarnMsg, msg, sizeof(webRCWarnMsg) - 1);
    webRCWarnMsg[sizeof(webRCWarnMsg) - 1] = '\0';
}

// ==================== Last processed request context (used to build the response)====================
// ==================== HTTP request handling ====================

void handleWebRCRequest() {
    if (!webRCServer.hasArg("plain")) {
        webRCServer.send(400, "application/json", "{\"e\":\"no data\"}");
        return;
    }
    String body = webRCServer.arg("plain");
    if (handleJSONProtocol(body)) {
        char resp[320];
        // warn is carried and cleared in button-event (rt=2) and heartbeat (rt=4) responses:
        //   rt=2: user-initiated action (arm rejected, etc.), needs immediate feedback
        //   rt=4: system-triggered (low-battery auto-disarm, etc.), heartbeat period ~2s, delay acceptable
        // Stick packets (rt=1) do not consume warn, so they cannot clear it before the state=0 response
        bool deliverWarn = (lastProcType == 2 || lastProcType == 4) && webRCWarnMsg[0];
        if (deliverWarn) {
            if (lastProcButtonIdx >= 0) {
                snprintf(resp, sizeof(resp),
                    "{\"s\":\"ok\",\"m\":%d,\"arm\":%d,\"rt\":%d,\"bi\":%d,\"bs\":%d,\"warn\":\"%s\"}",
                    mode, (int)armed, lastProcType, lastProcButtonIdx, lastProcButtonState, webRCWarnMsg);
            } else {
                snprintf(resp, sizeof(resp),
                    "{\"s\":\"ok\",\"m\":%d,\"arm\":%d,\"rt\":%d,\"warn\":\"%s\"}",
                    mode, (int)armed, lastProcType, webRCWarnMsg);
            }
            webRCWarnMsg[0] = '\0'; // cleared right after sending
        } else {
            if (lastProcButtonIdx >= 0) {
                snprintf(resp, sizeof(resp),
                    "{\"s\":\"ok\",\"m\":%d,\"arm\":%d,\"rt\":%d,\"bi\":%d,\"bs\":%d}",
                    mode, (int)armed, lastProcType, lastProcButtonIdx, lastProcButtonState);
            } else {
                snprintf(resp, sizeof(resp),
                    "{\"s\":\"ok\",\"m\":%d,\"arm\":%d,\"rt\":%d}",
                    mode, (int)armed, lastProcType);
            }
        }
        webRCServer.send(200, "application/json", resp);
    } else {
        webRCServer.send(400, "application/json", "{\"e\":\"parse failed\"}");
    }
}

// ==================== Connection state ====================

bool isWebRCEnabled() {
    return webRCUpdated && (millis() - webRCLastUpdate < WEB_RC_TIMEOUT_MS);
}

bool isUsingWebRC() {
    return useWebRC && isWebRCEnabled();
}

// ------Legacy PCB-printed address :8080 -> 301 redirect to port 80; remove once all legacy addresses are retired------------
// Legacy remote port: handle 301 redirect requests on port 8080 (raw WiFiServer TCP, HTTP parsed manually)
// ESP32-C3 has no legacy users; compiled out entirely to avoid a 200ms spin block starving the WiFi task on a single core
#ifndef CONFIG_IDF_TARGET_ESP32C3
static void handleRedirect8080() {
    if (!redirectServer8080) return;
    WiFiClient client = redirectServer8080->accept();
    if (!client) return;

    String path = "/";
    String host = "";
    unsigned long t0 = millis();
    while (!client.available() && millis() - t0 < 200) {}

    if (client.available()) {
        // Parse request line: GET /path HTTP/1.1
        String reqLine = client.readStringUntil('\n');
        int s1 = reqLine.indexOf(' ');
        int s2 = reqLine.indexOf(' ', s1 + 1);
        if (s1 >= 0 && s2 > s1) path = reqLine.substring(s1 + 1, s2);

        // Read request headers, extract Host (strip the :8080 port part)
        while (client.available()) {
            String line = client.readStringUntil('\n');
            line.trim();
            if (line.length() == 0) break;
            if (line.startsWith("Host:") || line.startsWith("host:")) {
                host = line.substring(5);
                host.trim();
                int colon = host.indexOf(':');
                if (colon >= 0) host = host.substring(0, colon);
            }
        }
    }

    client.print("HTTP/1.1 301 Moved Permanently\r\nLocation: http://");
    client.print(host);
    client.print(path);
    client.print("\r\nConnection: close\r\nContent-Length: 0\r\n\r\n");
    client.stop();
}
#endif
// ------Legacy PCB-printed address :8080 -> 301 redirect to port 80; remove once all legacy addresses are retired------------

// ==================== Main setup function ====================

void setupWebRC() {
    print("Setup WEB RC\n");
    lastValidThrottle = THROTTLE_MIN;
    lastValidRoll = lastValidPitch = lastValidYaw = 0.0f;

    webRCServer.on("/", HTTP_GET, []() {
        webRCServer.send(200, "text/html", webRCIndexHtml);
    });
    webRCServer.on("/web_rc",           HTTP_POST, handleWebRCRequest);
    webRCServer.on("/web_rc/heartbeat", HTTP_POST, handleWebRCRequest);

    webRCServer.on("/console", HTTP_GET, []() {
        int since = -1;
        int limit = 20;
        if (webRCServer.hasArg("since")) since = webRCServer.arg("since").toInt();
        if (webRCServer.hasArg("limit")) limit = webRCServer.arg("limit").toInt();
        if (limit <= 0) limit = 20;
        if (limit > CONSOLE_LINES) limit = CONSOLE_LINES;

        int availableFrom = max(0, consoleTotal - consoleFilled);
        int sendFrom = (since >= 0) ? since : availableFrom;
        if (sendFrom < availableFrom) sendFrom = availableFrom;
        if (sendFrom > consoleTotal) sendFrom = consoleTotal;
        int sendTo = min(consoleTotal, sendFrom + limit);

        String json = "{\"total\":";
        json += consoleTotal;
        json += ",\"next\":";
        json += sendTo;
        json += ",\"has_more\":";
        json += (sendTo < consoleTotal) ? "true" : "false";
        json += ",\"lines\":[";

        bool first = true;
        for (int i = sendFrom; i < sendTo; i++) {
            int idx = i % CONSOLE_LINES;
            if (!first) json += ",";
            first = false;
            json += "\"";
            String line = consoleBuf[idx];
            line.replace("\\", "\\\\");  // escape backslash
            line.replace("\"", "\\\"");  // escape double quote
            line.replace("\n", "\\n");    // fallback: newline → \n
            line.replace("\r", "\\r");    // fallback: CR   → \r
            json += line + "\"";
        }
        json += "]}";
        webRCServer.send(200, "application/json", json);
    });

    webRCServer.on("/console/cmd", HTTP_POST, []() {
        String cmd = webRCServer.arg("plain");
        cmd.trim();
        if (cmd.length() == 0) {
            webRCServer.send(400, "application/json", "{\"ok\":0,\"e\":\"empty command\"}");
            return;
        }

        char buf[CONSOLE_LINE_LEN];
        snprintf(buf, sizeof(buf), "> %s", cmd.c_str());
        webLog(buf);

        if (!enqueueConsoleCmd(cmd.c_str())) {
            webLog("! command queue is full");
            webRCServer.send(503, "application/json", "{\"ok\":0,\"e\":\"queue full\"}");
            return;
        }

        webRCServer.send(200, "application/json", "{\"ok\":1,\"queued\":1}");
    });

    webRCServer.on("/console/enable", HTTP_POST, []() {
        webConsoleEnabled = true;
        webRCServer.send(200, "application/json", "{\"ok\":1}");
    });

    webRCServer.on("/console/disable", HTTP_POST, []() {
        webConsoleEnabled = false;
        webRCServer.send(200, "application/json", "{\"ok\":1}");
    });

    webRCServer.on("/web_rc/status", HTTP_GET, []() {
        float vbat = readBatteryVoltage();
        if (isnan(vbat) || vbat < 0.0f) vbat = 0.0f;
        char json[384];
        snprintf(json, sizeof(json),
            "{\"enabled\":%s,\"active\":%s,"
            "\"voltage\":%.2f,"
            "\"throttle\":%.1f,\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f}",
            isWebRCEnabled() ? "true" : "false",
            isUsingWebRC()   ? "true" : "false",
            vbat,
            webRCThrottle, webRCRoll, webRCPitch, webRCYaw);
        webRCServer.send(200, "application/json", json);
    });

    webRCServer.begin();

    // ------Legacy PCB-printed address :8080 -> 301 redirect to port 80; remove once all legacy addresses are retired------------
#ifndef CONFIG_IDF_TARGET_ESP32C3
    redirectServer8080 = new WiFiServer(8080); // heap-constructed, no BSS
    redirectServer8080->begin(); // lightweight port 8080 redirect (WiFiServer), for legacy PCB-printed addresses
#endif
    // ------Legacy PCB-printed address :8080 -> 301 redirect to port 80; remove once all legacy addresses are retired------------

    print("✓ Web RC started, URL: http://192.168.4.1\n");
    print("  Deadzone stick=%.0f%% throttle=%.0f%% | scale stick=%.2f yaw=%.2f\n",
          stickDeadzone * 100.0f, throttleDeadzone * 100.0f,
          webRCStickScale, webRCYawScale);
}

// ==================== Main loop function ====================

void readWebRC() {
    webRCServer.handleClient();

    // ------Legacy PCB-printed address :8080 -> 301 redirect to port 80; remove once all legacy addresses are retired------------
#ifndef CONFIG_IDF_TARGET_ESP32C3
    handleRedirect8080(); // handle port 8080 redirect, legacy PCB access
#endif
    // ------Legacy PCB-printed address :8080 -> 301 redirect to port 80; remove once all legacy addresses are retired------------
    
    if (isWebRCEnabled()) {
        webRCEnabled = useWebRC = true;
    } else {
        webRCEnabled = useWebRC = false;
    }
}

#else
void setupWebRC() { print("Web RC disabled\n"); }
void readWebRC()  {}
void processConsoleCommandQueue() {}
#endif
