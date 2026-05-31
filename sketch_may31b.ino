/**
 * ESP32-CAM — WiFi Live Stream + PIR Motion-Triggered SD Capture
 * ──────────────────────────────────────────────────────────────
 * Board   : AI-Thinker ESP32-CAM (OV2640)
 * Features: MJPEG stream at http://<IP>/stream
 *           HTML viewer  at http://<IP>/
 *           PIR motion   → saves JPEG to SD card
 *
 * ── WIRING ──────────────────────────────────────────────────────────────────
 *
 *   HC-SR501 pin   →   ESP32-CAM
 *   ─────────────────────────────────────────────────────────────────────────
 *   VCC            →   3.3V   ← MUST be 3.3V; 5V output would damage GPIO
 *   GND            →   GND
 *   OUT            →   GPIO 13  (free in 1-bit SD_MMC mode)
 *
 *   SD card        : internal slot — no extra wiring (1-bit SDMMC)
 *   Flash LED      : GPIO 4  (active HIGH, pulses on capture)
 *   Status LED     : GPIO 33 (active LOW — on during motion, blinks warm-up)
 *
 * ── LIBRARY DEPENDENCIES ────────────────────────────────────────────────────
 *   Arduino-ESP32 core ≥ 2.0 only (includes esp_camera, esp_http_server,
 *   WiFi, SD_MMC, EEPROM).  Board: "AI Thinker ESP32-CAM".
 *
 * ── NIGHT-VISION / IR NOTE ──────────────────────────────────────────────────
 *   OV2640 has no software-controllable IR-cut filter.
 *   Set NIGHT_VISION_MODE 1 for grayscale + boosted gain (IR LED use).
 *   Set NIGHT_VISION_MODE 0 for normal daylight colour.
 */

// ── Build options ────────────────────────────────────────────────────────────
// IR NOTE: OV2640 has no software IR-cut filter. If your lens has blue-tinted
// glass, physically remove it for true IR. Mode 1 = grayscale + max gain to
// maximise IR sensitivity in software.
#define NIGHT_VISION_MODE   1     // 0 = colour day, 1 = grayscale IR-boost
#define STREAM_FPS         25     // target MJPEG frames per second

// ── WiFi credentials ─────────────────────────────────────────────────────────
#define WIFI_SSID  "input-wifi-ssid-here"
#define WIFI_PASS  "input-wifi-password-here"

// ── Telegram bot ─────────────────────────────────────────────────────────────
// Setup: message @BotFather → /newbot → copy token below.
// Then message your bot once, open:
//   https://api.telegram.org/bot<TOKEN>/getUpdates
// Copy the numeric "id" value from "chat" into TELEGRAM_CHAT_ID.
#define TELEGRAM_BOT_TOKEN  "input-telegram-bot-token-here"
#define TELEGRAM_CHAT_ID    "input-telegram-chat-id-here"
#define TELEGRAM_COOLDOWN_MS  30000   // min ms between Telegram alerts

// ─────────────────────────────────────────────────────────────────────────────
#include "esp_camera.h"
#include "esp_http_server.h"
#include "img_converters.h"
#include "WiFi.h"
#include "FS.h"
#include "SD_MMC.h"
#include <EEPROM.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>

// ── AI-Thinker camera pin map ────────────────────────────────────────────────
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22

// ── Application pins ─────────────────────────────────────────────────────────
#define PIR_PIN         13
#define FLASH_LED_PIN    4
#define STATUS_LED_PIN  33

// ── Capture behaviour ─────────────────────────────────────────────────────────
#define PHOTO_INTERVAL_MS  1000   // minimum gap between SD saves (ms)
#define MOTION_HOLD_MS     3000   // keep saving this long after PIR drops (ms)
#define PIR_WARMUP_S         30   // HC-SR501 stabilisation time (seconds)

// ── EEPROM (persistent image counter across reboots) ──────────────────────────
#define EEPROM_SIZE          4
#define EEPROM_COUNTER_ADDR  0

// ── MJPEG stream constants ────────────────────────────────────────────────────
#define BOUNDARY "gc0p4Jq0M2Yt08jU534c0p"
static const char *STREAM_CT  = "multipart/x-mixed-replace;boundary=" BOUNDARY;
static const char *FRAME_HDR  = "Content-Type:image/jpeg\r\nContent-Length:%u\r\n\r\n";
static const char *FRAME_TAIL = "\r\n--" BOUNDARY "\r\n";

// ── Embedded HTML viewer ──────────────────────────────────────────────────────
// Always renders INFERNO infrared filter (grayscale→invert→INFERNO colormap),
// matching filters.py _infrared(). Processing is client-side canvas only.
static const char INDEX_HTML[] PROGMEM = R"html(
<!DOCTYPE html><html lang="en"><head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>IR Camera</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
:root{
  --bg:#0a0a0f;--surface:#13131a;--border:#1e1e2e;
  --accent:#ff6b35;--accent2:#ff9500;--text:#e0e0e0;--muted:#555;
  --live:#22c55e;--warn:#f59e0b;--danger:#ef4444;
}
body{background:var(--bg);color:var(--text);font-family:'Segoe UI',system-ui,sans-serif;
     min-height:100vh;display:flex;flex-direction:column}

/* ── Header ── */
header{display:flex;align-items:center;justify-content:space-between;
       padding:12px 20px;background:var(--surface);
       border-bottom:1px solid var(--border);flex-shrink:0}
.logo{display:flex;align-items:center;gap:10px}
.logo-icon{width:32px;height:32px;background:linear-gradient(135deg,var(--accent),var(--accent2));
           border-radius:8px;display:flex;align-items:center;justify-content:center;
           font-size:16px}
.logo-text{font-size:1rem;font-weight:600;letter-spacing:.5px}
.logo-sub{font-size:.7rem;color:var(--muted);letter-spacing:1px;text-transform:uppercase}
.header-right{display:flex;align-items:center;gap:12px}
#dot{width:8px;height:8px;border-radius:50%;background:var(--muted);
     transition:background .3s;flex-shrink:0}
#dot.live{background:var(--live);box-shadow:0 0 8px var(--live)}
#dot.err{background:var(--danger)}
#status-text{font-size:.75rem;color:var(--muted)}

/* ── Main ── */
main{flex:1;display:flex;flex-direction:column;align-items:center;
     justify-content:center;padding:16px;gap:12px}

/* ── Canvas wrapper ── */
.cam-wrap{position:relative;border-radius:10px;overflow:hidden;
          border:1px solid var(--border);
          box-shadow:0 0 40px rgba(255,107,53,.08)}
canvas{display:block;max-width:min(100%,800px);width:100%}

/* ── Overlay badge ── */
.badge{position:absolute;padding:3px 8px;border-radius:4px;font-size:.65rem;
       letter-spacing:.8px;text-transform:uppercase;font-weight:600}
.badge-ir{top:10px;left:10px;background:rgba(255,107,53,.85);color:#fff}
.badge-ts{top:10px;right:10px;background:rgba(0,0,0,.6);color:#ccc;
          font-family:monospace;font-size:.7rem;letter-spacing:.5px}

/* ── Alert bars ── */
.alert-bar{width:min(100%,800px);padding:10px 14px;border-radius:8px;
           display:flex;align-items:center;gap:10px;font-size:.82rem;
           opacity:0;transition:opacity .3s;pointer-events:none;font-weight:500}
.alert-bar.show{opacity:1;pointer-events:auto}
#motion-bar{background:#1a0f00;border:1px solid #7c3a00;color:#fbbf24}
#fall-bar{background:#1f0000;border:1px solid #991b1b;color:#fca5a5;
          font-size:.88rem;flex-direction:column;align-items:flex-start;gap:4px}
#fall-bar .fall-title{display:flex;align-items:center;gap:8px;font-size:.95rem;
                       font-weight:700;color:#f87171}
#fall-bar .fall-sub{font-size:.75rem;color:#f87171;opacity:.8;padding-left:20px}
.dot-pulse{width:10px;height:10px;border-radius:50%;flex-shrink:0;animation:dp 1s infinite}
.dot-amber{background:var(--warn)}
.dot-red{background:var(--danger)}
@keyframes dp{0%,100%{opacity:1;transform:scale(1)}50%{opacity:.4;transform:scale(.75)}}

/* ── Stats bar ── */
.stats{display:flex;gap:16px;flex-wrap:wrap;justify-content:center}
.stat{background:var(--surface);border:1px solid var(--border);border-radius:8px;
      padding:8px 16px;text-align:center;min-width:80px}
.stat-val{font-size:1.1rem;font-weight:700;color:var(--accent)}
.stat-lbl{font-size:.65rem;color:var(--muted);text-transform:uppercase;letter-spacing:.5px}

/* ── Footer ── */
footer{padding:10px 20px;text-align:center;font-size:.68rem;
       color:var(--muted);border-top:1px solid var(--border)}
</style></head><body>

<header>
  <div class="logo">
    <div class="logo-icon">🔥</div>
    <div>
      <div class="logo-text">IR Camera</div>
      <div class="logo-sub">Infrared Live Feed</div>
    </div>
  </div>
  <div class="header-right">
    <div id="dot"></div>
    <span id="status-text">Connecting…</span>
  </div>
</header>

<main>
  <div class="cam-wrap">
    <canvas id="cv"></canvas>
    <div class="badge badge-ir">INFRARED</div>
    <div class="badge badge-ts" id="ts">--:--:--</div>
  </div>

  <div id="motion-bar" class="alert-bar">
    <div class="dot-pulse dot-amber"></div>
    <span>Motion detected — monitoring active</span>
  </div>

  <div id="fall-bar" class="alert-bar">
    <div class="fall-title">
      <div class="dot-pulse dot-red"></div>
      🆘 FALL DETECTED — Immediate attention required
    </div>
    <div class="fall-sub" id="fall-sub">Person may be down. Alert sent to Telegram.</div>
  </div>

  <div class="stats">
    <div class="stat"><div class="stat-val" id="fps-val">--</div><div class="stat-lbl">FPS</div></div>
    <div class="stat"><div class="stat-val" id="res-val">--</div><div class="stat-lbl">Resolution</div></div>
  </div>
</main>

<footer>ESP32-CAM · OV2640 · Infrared mode active</footer>

<img id="src" src="/stream" style="display:none" crossorigin="anonymous">

<script>
var src=document.getElementById('src');
var cv=document.getElementById('cv');
var cx=cv.getContext('2d');
var off=document.createElement('canvas');
var ox=off.getContext('2d');
var dot=document.getElementById('dot');
var stxt=document.getElementById('status-text');
var motionBar=document.getElementById('motion-bar');
var fallBar=document.getElementById('fall-bar');
var fallSub=document.getElementById('fall-sub');
var lastFpsTime=performance.now(),fps=0;
var motionTimer=null,fallTimer=null;
var lastFallState=-1;
var reconnectDelay=2000,reconnectTimer=null,watchdogTimer=null,lastWatchdogReset=0;

// INFERNO colormap LUT (256 RGB entries) — cv2.COLORMAP_INFERNO equivalent
var LUT=(function(){
  var stops=[
    [0,  0,  0,  4],[32, 30, 11, 73],[64, 78, 15,107],
    [96,122, 22, 97],[128,165,45, 74],[160,204,87, 45],
    [192,232,142,19],[224,245,200,64],[255,252,255,164]
  ];
  var t=new Uint8Array(768);
  for(var i=0;i<stops.length-1;i++){
    var a=stops[i],b=stops[i+1],n=b[0]-a[0];
    for(var j=0;j<=n;j++){
      var v=a[0]+j,r=j/n;
      t[v*3]  =(a[1]+(b[1]-a[1])*r)|0;
      t[v*3+1]=(a[2]+(b[2]-a[2])*r)|0;
      t[v*3+2]=(a[3]+(b[3]-a[3])*r)|0;
    }
  }
  return t;
})();

function startReconnect(){
  if(reconnectTimer)return;
  streaming=false;
  dot.className='err';
  stxt.textContent='Lost — retry in '+(reconnectDelay/1000|0)+'s…';
  reconnectTimer=setTimeout(function(){
    reconnectTimer=null;
    stxt.textContent='Reconnecting…';
    src.src='/stream?t='+Date.now();
  },reconnectDelay);
  reconnectDelay=Math.min(reconnectDelay*2,15000);
}

// fall state: 0=idle,1=motion,2=stillness_check,3=alerting
function pollStatus(){
  fetch('/status').then(function(r){return r.json();}).then(function(d){
    // Motion banner (amber) — show during active motion window
    if(d.motion){
      motionBar.className='alert-bar show';
      clearTimeout(motionTimer);
      motionTimer=setTimeout(function(){motionBar.className='alert-bar';},5000);
    }

    // Fall banner (red) — react to state transitions
    if(d.fall!==lastFallState){
      lastFallState=d.fall;
      if(d.fall===3){
        // Alerting state — show urgent banner
        fallSub.textContent='Person may be down. Alert sent to Telegram.';
        fallBar.className='alert-bar show';
        clearTimeout(fallTimer);
      } else if(d.fall===2){
        // Stillness check — show softer warning
        fallSub.textContent='Checking for fall — brief motion detected, monitoring…';
        fallBar.className='alert-bar show';
        clearTimeout(fallTimer);
      } else if(lastFallState===3&&d.fall===0){
        // Recovered from alerting — update message then fade
        fallSub.textContent='Movement detected — person appears to be OK.';
        clearTimeout(fallTimer);
        fallTimer=setTimeout(function(){fallBar.className='alert-bar';},8000);
      } else if(d.fall===0||d.fall===1){
        // Back to idle/motion — dismiss
        clearTimeout(fallTimer);
        fallTimer=setTimeout(function(){fallBar.className='alert-bar';},3000);
      }
    }
  }).catch(function(){});
  setTimeout(pollStatus,1000);
}

function updateClock(){
  var n=new Date();
  document.getElementById('ts').textContent=
    n.getHours().toString().padStart(2,'0')+':'+
    n.getMinutes().toString().padStart(2,'0')+':'+
    n.getSeconds().toString().padStart(2,'0');
}
setInterval(updateClock,1000);

var streaming=false,fpsFrames=0;
function tick(){
  requestAnimationFrame(tick);
  if(!src.naturalWidth)return;

  if(cv.width!==src.naturalWidth){
    cv.width=off.width=src.naturalWidth;
    cv.height=off.height=src.naturalHeight;
    document.getElementById('res-val').textContent=src.naturalWidth+'×'+src.naturalHeight;
  }

  if(!streaming){
    streaming=true;
    reconnectDelay=2000;
    dot.className='live';
    stxt.textContent='Live';
  }

  // Stall watchdog: if no tick for 5 s while live, reconnect.
  // Throttled to 1 reset/s to avoid excessive timer churn at 60 fps.
  var wdNow=performance.now();
  if(wdNow-lastWatchdogReset>=1000){
    lastWatchdogReset=wdNow;
    clearTimeout(watchdogTimer);
    watchdogTimer=setTimeout(function(){if(streaming)startReconnect();},5000);
  }

  // Apply INFERNO IR: grayscale → invert → LUT
  ox.drawImage(src,0,0);
  var id=ox.getImageData(0,0,off.width,off.height);
  var d=id.data,n=d.length;
  for(var i=0;i<n;i+=4){
    var g=255-((d[i]*77+d[i+1]*150+d[i+2]*29)>>8);
    d[i]=LUT[g*3];d[i+1]=LUT[g*3+1];d[i+2]=LUT[g*3+2];
  }
  cx.putImageData(id,0,0);

  fpsFrames++;
  var now=performance.now();
  if(now-lastFpsTime>=1000){
    fps=Math.round(fpsFrames*1000/(now-lastFpsTime));
    document.getElementById('fps-val').textContent=fps;
    fpsFrames=0;lastFpsTime=now;
  }
}

src.onerror=function(){startReconnect();};

pollStatus();
tick();
</script>
</body></html>
)html";

// ── Fall detection tuning ─────────────────────────────────────────────────────
// A fall = brief PIR burst then prolonged stillness.
// Adjust these if you get false positives/negatives.
#define FALL_MOTION_MAX_MS   2500   // motion bursts longer than this = normal activity (ms)
#define FALL_STILLNESS_MS    8000   // stillness this long after brief burst = fall alert (ms)
#define FALL_REARM_MS       60000   // lockout after alert before detector rearms (ms)

// ── Globals ───────────────────────────────────────────────────────────────────
static int             g_imageCount        = 0;
static unsigned long   g_lastCaptureMs     = 0;
static unsigned long   g_motionEndMs       = 0;
static httpd_handle_t  g_server            = nullptr;
static bool            g_sdReady           = false;
static unsigned long   g_lastTelegramMs    = 0;

// Fall detection state machine
enum FallState { FS_IDLE, FS_MOTION, FS_STILLNESS_CHECK, FS_ALERTING };
static FallState      g_fallState        = FS_IDLE;
static unsigned long  g_motionStartMs    = 0;
static unsigned long  g_stillnessStart   = 0;
static unsigned long  g_alertedAt        = 0;

// Mutex serialises camera frame grab/return between the HTTP server task
// (running the stream) and the Arduino loop task (running PIR captures).
// With fb_count=2 both tasks can hold a buffer simultaneously; the mutex
// only prevents concurrent calls to esp_camera_fb_get itself.
static SemaphoreHandle_t g_fbMutex = nullptr;

// ─────────────────────────────────────────────────────────────────────────────
// Build INFERNO colormap LUT once — matches filters.py _infrared() / browser JS
// ─────────────────────────────────────────────────────────────────────────────
static const uint8_t* getInfernoLUT() {
  static uint8_t lut[768] = {};
  static bool built = false;
  if (built) return lut;
  const uint8_t stops[9][4] = {
    {0,   0,   0,   4}, {32,  30,  11,  73}, {64,  78,  15, 107},
    {96,  122, 22,  97}, {128, 165, 45,  74}, {160, 204, 87,  45},
    {192, 232, 142, 19}, {224, 245, 200, 64}, {255, 252, 255, 164},
  };
  for (int s = 0; s < 8; s++) {
    int n = stops[s+1][0] - stops[s][0];
    for (int j = 0; j <= n; j++) {
      int v = stops[s][0] + j;
      float t = (float)j / n;
      lut[v*3]   = stops[s][1] + (stops[s+1][1] - stops[s][1]) * t;
      lut[v*3+1] = stops[s][2] + (stops[s+1][2] - stops[s][2]) * t;
      lut[v*3+2] = stops[s][3] + (stops[s+1][3] - stops[s][3]) * t;
    }
  }
  built = true;
  return lut;
}

// ─────────────────────────────────────────────────────────────────────────────
// Temporarily switch to QVGA for a clean low-memory JPEG capture, apply INFERNO
// filter, re-encode. Frame-size change in JPEG mode is safe (DMA stays in JPEG
// mode, just receives shorter frames) — no FB-OVF. Restores VGA before return.
// Caller must free() the returned buffer. Returns nullptr on failure.
// ─────────────────────────────────────────────────────────────────────────────
static uint8_t* buildInfernoJpeg(size_t *outLen) {
  if (!psramFound()) { Serial.println("[IR] No PSRAM"); return nullptr; }

  sensor_t *s = esp_camera_sensor_get();
  if (!s) return nullptr;

  // Block until stream finishes its current frame — no buffer held during switch
  xSemaphoreTake(g_fbMutex, portMAX_DELAY);

  s->set_framesize(s, FRAMESIZE_QVGA);  // 320×240 — ~150 KB rgb565, ~230 KB rgb888

  // Flush VGA-sized frames still in DMA pipeline
  for (int i = 0; i < 2; i++) {
    camera_fb_t *f = esp_camera_fb_get();
    if (f) esp_camera_fb_return(f);
  }

  camera_fb_t *fb = esp_camera_fb_get();

  // Restore VGA for stream before releasing mutex
  s->set_framesize(s, FRAMESIZE_VGA);
  for (int i = 0; i < 2; i++) {
    camera_fb_t *f = esp_camera_fb_get();
    if (f) esp_camera_fb_return(f);
  }

  xSemaphoreGive(g_fbMutex);

  if (!fb) { Serial.println("[IR] QVGA capture failed"); return nullptr; }

  uint16_t w = fb->width, h = fb->height;
  size_t pixels = (size_t)w * h;
  Serial.printf("[IR] captured %ux%u JPEG %u B\n", w, h, fb->len);

  uint8_t *rgb565 = (uint8_t*)ps_malloc(pixels * 2);
  if (!rgb565) {
    esp_camera_fb_return(fb);
    Serial.println("[IR] ps_malloc rgb565 failed");
    return nullptr;
  }

  bool decoded = jpg2rgb565(fb->buf, fb->len, rgb565, JPG_SCALE_NONE);
  esp_camera_fb_return(fb);

  if (!decoded) {
    free(rgb565);
    Serial.println("[IR] JPEG decode failed");
    return nullptr;
  }

  uint8_t *rgb888 = (uint8_t*)ps_malloc(pixels * 3);
  if (!rgb888) {
    free(rgb565);
    Serial.println("[IR] ps_malloc rgb888 failed");
    return nullptr;
  }

  // RGB565 → grayscale → invert → INFERNO → BGR888
  const uint8_t *lut = getInfernoLUT();
  for (size_t i = 0; i < pixels; i++) {
    // jpg2rgb565 outputs little-endian: byte[0]=low(GGGBBBBB), byte[1]=high(RRRRRGGG)
    uint16_t px = (uint16_t)rgb565[i*2] | ((uint16_t)rgb565[i*2+1] << 8);
    uint8_t r = ((px >> 11) & 0x1F) * 255 / 31;
    uint8_t g = ((px >>  5) & 0x3F) * 255 / 63;
    uint8_t b = ( px        & 0x1F) * 255 / 31;
    uint8_t grey = (uint8_t)((r * 77u + g * 150u + b * 29u) >> 8);
    uint8_t v = 255 - grey;
    rgb888[i*3]   = lut[v*3+2];  // B
    rgb888[i*3+1] = lut[v*3+1];  // G
    rgb888[i*3+2] = lut[v*3];    // R
  }
  free(rgb565);

  uint8_t *out = nullptr;
  bool ok = fmt2jpg(rgb888, pixels*3, w, h, PIXFORMAT_RGB888, 92, &out, outLen);
  free(rgb888);

  if (!ok || !out) { Serial.println("[IR] fmt2jpg failed"); return nullptr; }
  Serial.printf("[IR] IR JPEG %u B (%ux%u)\n", *outLen, w, h);
  return out;
}

// ─────────────────────────────────────────────────────────────────────────────
// Send IR-filtered photo + caption to Telegram via sendPhoto (multipart POST).
// Falls back to text-only if image processing fails.
// ─────────────────────────────────────────────────────────────────────────────
static void sendTelegramPhotoAlert(const char *caption) {
  if (WiFi.status() != WL_CONNECTED) { Serial.println("[TG] No WiFi"); return; }

  unsigned long now = millis();
  if (now - g_lastTelegramMs < TELEGRAM_COOLDOWN_MS) return;
  g_lastTelegramMs = now;

  {
    size_t irLen = 0;
    // buildInfernoJpeg handles its own capture in RGB565 mode internally
    uint8_t *irBuf = buildInfernoJpeg(&irLen);

    if (!irBuf) goto text_fallback;

    // Build multipart body in PSRAM
    const char *bnd = "ESP32CAMBnd";
    String h1 = "--"; h1 += bnd;
    h1 += "\r\nContent-Disposition: form-data; name=\"chat_id\"\r\n\r\n";
    h1 += TELEGRAM_CHAT_ID;
    h1 += "\r\n--"; h1 += bnd;
    h1 += "\r\nContent-Disposition: form-data; name=\"caption\"\r\n\r\n";
    h1 += caption;
    h1 += "\r\n--"; h1 += bnd;
    h1 += "\r\nContent-Disposition: form-data; name=\"photo\"; filename=\"ir.jpg\"\r\n";
    h1 += "Content-Type: image/jpeg\r\n\r\n";
    String h2 = "\r\n--"; h2 += bnd; h2 += "--\r\n";

    size_t totalLen = h1.length() + irLen + h2.length();
    uint8_t *body = (uint8_t*)ps_malloc(totalLen);
    if (!body) { free(irBuf); goto text_fallback; }

    memcpy(body,                          h1.c_str(),  h1.length());
    memcpy(body + h1.length(),            irBuf,       irLen);
    memcpy(body + h1.length() + irLen,    h2.c_str(),  h2.length());
    free(irBuf);

    WiFiClientSecure *tls = new WiFiClientSecure;
    tls->setInsecure();
    HTTPClient https;
    String url = "https://api.telegram.org/bot";
    url += TELEGRAM_BOT_TOKEN;
    url += "/sendPhoto";

    if (https.begin(*tls, url)) {
      https.addHeader("Content-Type",
                      String("multipart/form-data; boundary=") + bnd);
      int code = https.POST(body, totalLen);
      Serial.printf("[TG] Photo HTTP %d\n", code);
      if (code != 200) Serial.println("[TG] " + https.getString());
      https.end();
    } else {
      Serial.println("[TG] begin() failed");
    }
    free(body);
    delete tls;
    return;
  }

text_fallback:
  // Send text-only as fallback
  WiFiClientSecure *tls = new WiFiClientSecure;
  tls->setInsecure();
  HTTPClient https;
  String url = "https://api.telegram.org/bot";
  url += TELEGRAM_BOT_TOKEN;
  url += "/sendMessage";
  if (https.begin(*tls, url)) {
    https.addHeader("Content-Type", "application/json");
    String escaped = caption;
    escaped.replace("\\", "\\\\"); escaped.replace("\"", "\\\"");
    String body = "{\"chat_id\":\""; body += TELEGRAM_CHAT_ID;
    body += "\",\"text\":\""; body += escaped; body += "\"}";
    int code = https.POST(body);
    Serial.printf("[TG] Text fallback HTTP %d\n", code);
    https.end();
  }
  delete tls;
}

// ─────────────────────────────────────────────────────────────────────────────
// Send a Telegram message via Bot API (HTTPS).
// Skips silently if WiFi not connected or cooldown not elapsed.
// ─────────────────────────────────────────────────────────────────────────────
static void sendTelegram(const char *msg) {
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[TG] Skip — WiFi not connected");
    return;
  }

  unsigned long now = millis();
  if (now - g_lastTelegramMs < TELEGRAM_COOLDOWN_MS) {
    Serial.printf("[TG] Skip — cooldown %lu ms remaining\n",
                  TELEGRAM_COOLDOWN_MS - (now - g_lastTelegramMs));
    return;
  }
  g_lastTelegramMs = now;

  WiFiClientSecure *tls = new WiFiClientSecure;
  tls->setInsecure();

  HTTPClient https;
  String url = "https://api.telegram.org/bot";
  url += TELEGRAM_BOT_TOKEN;
  url += "/sendMessage";

  if (!https.begin(*tls, url)) {
    Serial.println("[TG] begin() failed");
    delete tls;
    return;
  }

  // POST JSON — avoids emoji/special-char URL-encoding issues
  https.addHeader("Content-Type", "application/json");

  // Escape any double-quotes inside msg to keep JSON valid
  String escaped = msg;
  escaped.replace("\\", "\\\\");
  escaped.replace("\"", "\\\"");

  String body = "{\"chat_id\":\"";
  body += TELEGRAM_CHAT_ID;
  body += "\",\"text\":\"";
  body += escaped;
  body += "\"}";

  int code = https.POST(body);
  Serial.printf("[TG] HTTP %d\n", code);
  if (code != 200) {
    Serial.println("[TG] Response: " + https.getString());
  }
  https.end();
  delete tls;
}

// ─────────────────────────────────────────────────────────────────────────────
static bool initCamera() {
  camera_config_t cfg = {};
  cfg.ledc_channel  = LEDC_CHANNEL_0;
  cfg.ledc_timer    = LEDC_TIMER_0;
  cfg.pin_d0        = Y2_GPIO_NUM;  cfg.pin_d1 = Y3_GPIO_NUM;
  cfg.pin_d2        = Y4_GPIO_NUM;  cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4        = Y6_GPIO_NUM;  cfg.pin_d5 = Y7_GPIO_NUM;
  cfg.pin_d6        = Y8_GPIO_NUM;  cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk      = XCLK_GPIO_NUM;
  cfg.pin_pclk      = PCLK_GPIO_NUM;
  cfg.pin_vsync     = VSYNC_GPIO_NUM;
  cfg.pin_href      = HREF_GPIO_NUM;
  cfg.pin_sscb_sda  = SIOD_GPIO_NUM;
  cfg.pin_sscb_scl  = SIOC_GPIO_NUM;
  cfg.pin_pwdn      = PWDN_GPIO_NUM;
  cfg.pin_reset     = RESET_GPIO_NUM;
  cfg.xclk_freq_hz  = 20000000;
  cfg.pixel_format  = PIXFORMAT_JPEG;

  if (psramFound()) {
    // fb_count=2 lets stream and PIR capture each hold a buffer concurrently.
    cfg.frame_size   = FRAMESIZE_VGA;    // 640×480
    cfg.jpeg_quality = 10;              // 10 = good quality, ~30% smaller than 4 → faster stream
    cfg.fb_count     = 2;
  } else {
    cfg.frame_size   = FRAMESIZE_QVGA;
    cfg.jpeg_quality = 10;
    cfg.fb_count     = 1;
  }

  if (esp_camera_init(&cfg) != ESP_OK) {
    Serial.println("[CAM] Init failed");
    return false;
  }

  sensor_t *s = esp_camera_sensor_get();
  if (!s) { Serial.println("[CAM] Sensor null"); return false; }

  s->set_whitebal(s, 1);  s->set_awb_gain(s, 1);  s->set_wb_mode(s, 0);
  s->set_exposure_ctrl(s, 1);  s->set_aec2(s, 1);
  s->set_gain_ctrl(s, 1);

#if NIGHT_VISION_MODE
  s->set_aec_value(s, 800);
  s->set_gainceiling(s, GAINCEILING_128X);
  s->set_special_effect(s, 2);  // grayscale — better IR sensitivity
  s->set_saturation(s, -2);  s->set_brightness(s, 1);  s->set_contrast(s, 1);
#else
  s->set_aec_value(s, 300);
  s->set_gainceiling(s, GAINCEILING_2X);
  s->set_special_effect(s, 0);  // no effect — full colour
  s->set_saturation(s, 0);  s->set_brightness(s, 0);  s->set_contrast(s, 0);
#endif

  s->set_dcw(s, 1);  s->set_bpc(s, 0);  s->set_wpc(s, 1);
  s->set_raw_gma(s, 1);  s->set_lenc(s, 1);
  s->set_vflip(s, 0);  s->set_hmirror(s, 0);

  Serial.println("[CAM] Ready");
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
static bool initSD() {
  if (!SD_MMC.begin("/sdcard", true)) {  // true = 1-bit mode (frees GPIO 12/13)
    Serial.println("[SD] Mount failed");
    return false;
  }
  if (SD_MMC.cardType() == CARD_NONE) {
    Serial.println("[SD] No card");
    return false;
  }
  Serial.printf("[SD] Ready %.0f MB\n",
                (float)SD_MMC.cardSize() / (1024.0f * 1024.0f));
  return true;
}

// ─────────────────────────────────────────────────────────────────────────────
// MJPEG stream handler — runs on the HTTP server's FreeRTOS task (Core 0)
// ─────────────────────────────────────────────────────────────────────────────
static esp_err_t handleStream(httpd_req_t *req) {
  camera_fb_t *fb  = nullptr;
  esp_err_t    res = ESP_OK;
  char         hdr[64];

  httpd_resp_set_type(req, STREAM_CT);
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "X-Framerate", "25");

  // Send opening boundary before the first frame
  res = httpd_resp_send_chunk(req, FRAME_TAIL, strlen(FRAME_TAIL));

  while (res == ESP_OK) {
    // Take mutex only for get + memcpy, not for the entire HTTP send.
    // This lets buildInfernoJpeg acquire the mutex without waiting on TCP I/O.
    xSemaphoreTake(g_fbMutex, portMAX_DELAY);
    fb = esp_camera_fb_get();
    if (!fb) { xSemaphoreGive(g_fbMutex); res = ESP_FAIL; break; }

    size_t fbLen = fb->len;
    uint8_t *frameBuf = psramFound()
                        ? (uint8_t*)ps_malloc(fbLen)
                        : (uint8_t*)malloc(fbLen);
    if (frameBuf) memcpy(frameBuf, fb->buf, fbLen);
    esp_camera_fb_return(fb);
    fb = nullptr;
    xSemaphoreGive(g_fbMutex);

    if (!frameBuf) { res = ESP_FAIL; break; }

    size_t hdrLen = snprintf(hdr, sizeof(hdr), FRAME_HDR, fbLen);
    res = httpd_resp_send_chunk(req, hdr, hdrLen);
    if (res == ESP_OK)
      res = httpd_resp_send_chunk(req, (const char*)frameBuf, fbLen);
    if (res == ESP_OK)
      res = httpd_resp_send_chunk(req, FRAME_TAIL, strlen(FRAME_TAIL));

    free(frameBuf);
    vTaskDelay(pdMS_TO_TICKS(1000 / STREAM_FPS));
  }

  if (fb) esp_camera_fb_return(fb);
  return res;
}

// ─────────────────────────────────────────────────────────────────────────────
static esp_err_t handleIndex(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, sizeof(INDEX_HTML) - 1);
}

// ─────────────────────────────────────────────────────────────────────────────
static esp_err_t handleStatus(httpd_req_t *req) {
  char buf[80];
  bool motion = (millis() < g_motionEndMs);
  snprintf(buf, sizeof(buf),
           "{\"motion\":%s,\"fall\":%d,\"images\":%d}",
           motion ? "true" : "false",
           (int)g_fallState,   // 0=idle,1=motion,2=checking,3=alerting
           g_imageCount);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, buf, strlen(buf));
}

// ─────────────────────────────────────────────────────────────────────────────
static void startServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port      = 80;
  cfg.max_uri_handlers = 6;

  if (httpd_start(&g_server, &cfg) != ESP_OK) {
    Serial.println("[HTTP] Failed to start");
    return;
  }

  const httpd_uri_t routes[] = {
    { "/",       HTTP_GET, handleIndex,  nullptr },
    { "/stream", HTTP_GET, handleStream, nullptr },
    { "/status", HTTP_GET, handleStatus, nullptr },
  };
  for (auto &r : routes) httpd_register_uri_handler(g_server, &r);

  Serial.printf("[HTTP] Viewer → http://%s/\n",
                WiFi.localIP().toString().c_str());
  Serial.printf("[HTTP] Stream → http://%s/stream\n",
                WiFi.localIP().toString().c_str());
}

// ─────────────────────────────────────────────────────────────────────────────
// PIR-triggered capture — runs in Arduino loop() on Core 1
// ─────────────────────────────────────────────────────────────────────────────
static void captureAndSave() {
  digitalWrite(FLASH_LED_PIN, HIGH);

  xSemaphoreTake(g_fbMutex, portMAX_DELAY);
  camera_fb_t *fb = esp_camera_fb_get();
  xSemaphoreGive(g_fbMutex);

  digitalWrite(FLASH_LED_PIN, LOW);

  if (!fb) { Serial.println("[SNAP] Frame grab failed"); return; }

  char path[32];
  snprintf(path, sizeof(path), "/motion_%05d.jpg", g_imageCount);

  File f = SD_MMC.open(path, FILE_WRITE);
  if (!f) {
    Serial.printf("[SD] Cannot create %s\n", path);
    esp_camera_fb_return(fb);
    return;
  }
  size_t written = f.write(fb->buf, fb->len);
  f.close();
  esp_camera_fb_return(fb);

  g_imageCount++;
  EEPROM.put(EEPROM_COUNTER_ADDR, g_imageCount);
  EEPROM.commit();

  Serial.printf("[SNAP] %s  %u B\n", path, written);
}

// ─────────────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  Serial.println("\n=== ESP32-CAM Stream + PIR ===");

  pinMode(STATUS_LED_PIN, OUTPUT); digitalWrite(STATUS_LED_PIN, HIGH);
  pinMode(FLASH_LED_PIN,  OUTPUT); digitalWrite(FLASH_LED_PIN,  LOW);
  pinMode(PIR_PIN, INPUT_PULLDOWN);

  g_fbMutex = xSemaphoreCreateMutex();

  EEPROM.begin(EEPROM_SIZE);
  EEPROM.get(EEPROM_COUNTER_ADDR, g_imageCount);
  if (g_imageCount < 0 || g_imageCount > 99999) g_imageCount = 0;
  Serial.printf("[EEPROM] Next index: %d\n", g_imageCount);

  if (!initCamera()) { Serial.println("HALTED"); for (;;) delay(1000); }
  g_sdReady = initSD();
  if (!g_sdReady) Serial.println("[SD] No card — stream only, captures skipped");

  Serial.printf("[WiFi] Connecting to %s", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED) {
    if (millis() - wifiStart > 15000) {
      Serial.println("\n[WiFi] Timeout — check credentials. Continuing offline.");
      break;
    }
    delay(500); Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] IP: %s\n", WiFi.localIP().toString().c_str());
    startServer();
  }

  // HC-SR501 warm-up — blink status LED so user knows board is alive
  Serial.printf("[PIR] Warm-up %d s\n", PIR_WARMUP_S);
  for (int i = 0; i < PIR_WARMUP_S * 2; i++) {
    digitalWrite(STATUS_LED_PIN, i % 2 == 0 ? LOW : HIGH);
    delay(500);
  }
  digitalWrite(STATUS_LED_PIN, HIGH);
  Serial.println("[PIR] Ready");
}

// ─────────────────────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();
  bool          pir = (digitalRead(PIR_PIN) == HIGH);

  // ── SD capture window (independent of fall detector) ──────────────────────
  if (pir) {
    g_motionEndMs = now + MOTION_HOLD_MS;
    digitalWrite(STATUS_LED_PIN, LOW);
  }
  if (now >= g_motionEndMs) {
    digitalWrite(STATUS_LED_PIN, HIGH);
  }
  if (g_sdReady && now < g_motionEndMs && (now - g_lastCaptureMs) >= PHOTO_INTERVAL_MS) {
    g_lastCaptureMs = now;
    captureAndSave();
  }

  // ── Fall detection state machine ───────────────────────────────────────────
  switch (g_fallState) {

    case FS_IDLE:
      if (pir) {
        g_motionStartMs = now;
        g_fallState     = FS_MOTION;
        Serial.println("[FALL] IDLE → MOTION");
        sendTelegramPhotoAlert("Motion detected!");
      }
      break;

    case FS_MOTION:
      if (pir) {
        // PIR still firing — extend the observed motion window
        g_motionEndMs = now + MOTION_HOLD_MS;
      }
      if (!pir && now >= g_motionEndMs) {
        // PIR dropped — evaluate duration
        unsigned long dur = g_motionEndMs - MOTION_HOLD_MS - g_motionStartMs;
        if (dur < FALL_MOTION_MAX_MS) {
          // Brief burst — could be a fall; start watching for stillness
          g_stillnessStart = now;
          g_fallState      = FS_STILLNESS_CHECK;
          Serial.printf("[FALL] MOTION → STILLNESS_CHECK (burst %lu ms)\n", dur);
        } else {
          // Long continuous motion — normal activity (walking, exercise)
          g_fallState = FS_IDLE;
          Serial.printf("[FALL] MOTION → IDLE (normal activity %lu ms)\n", dur);
        }
      }
      break;

    case FS_STILLNESS_CHECK:
      if (pir) {
        // Person moved again — they're OK; reset to MOTION
        g_motionStartMs = now;
        g_fallState     = FS_MOTION;
        Serial.println("[FALL] STILLNESS_CHECK → MOTION (person OK)");
      } else if (now - g_stillnessStart >= FALL_STILLNESS_MS) {
        // Still for long enough — trigger fall alert
        g_alertedAt = now;
        g_fallState = FS_ALERTING;
        Serial.println("[FALL] *** FALL DETECTED ***");
        sendTelegramPhotoAlert("FALL DETECTED! Person may be down. Please check immediately.");
      }
      break;

    case FS_ALERTING:
      if (pir) {
        // Person is moving again — they recovered or it was a false positive
        Serial.println("[FALL] Movement after alert — person appears OK");
        sendTelegram("✅ Movement detected after fall alert. Person may be OK.");
        g_fallState = FS_IDLE;
      } else if (now - g_alertedAt >= FALL_REARM_MS) {
        // Re-arm after lockout period with no response
        g_fallState = FS_IDLE;
        Serial.println("[FALL] Detector re-armed");
      }
      break;
  }

  // ── WiFi watchdog ──────────────────────────────────────────────────────────
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Lost — reconnecting");
    WiFi.reconnect();
    delay(5000);
  }

  delay(50);
}
