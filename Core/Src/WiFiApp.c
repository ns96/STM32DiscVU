#include "WiFiApp.h"
#include "ESP8266.h"
#include "VisualizerApp.h"
#include "WebUI_HTML.h"
#include "WebApps.h"
#include "fatfs.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static char g_SSID[64] = DEFAULT_WIFI_SSID;
static char g_Password[64] = DEFAULT_WIFI_PASS;
static char g_DisplayStatus[48] = "WiFi: Offline";

extern UART_HandleTypeDef huart6;
extern int current_cpu_load;
extern float g_BaudRate;

// Streaming raw line message structure & FreeRTOS queue handle
typedef struct {
    char text[64];
} RawLineMsg;

static osMessageQId s_RawLineQueue = NULL;
static int8_t s_RawClientLinkId = -1;
static uint32_t s_LastKeepaliveTick = 0;

// Static response and scratch buffers - dedicated and non-overlapping to avoid aliasing & stack overflow
static char s_HttpTxBuf[4096]; // EXCLUSIVELY used inside SendHTTPResponse
static char s_RxTextRaw[768];
static char s_RxTextJson[600];
static char s_StatsText[128];
static char s_JsonBody[2048];
static char s_InfoBuf[1024];
static char s_LastLineJson[128];
static char s_MetaFileJson[128];

// Case-insensitive string comparison helpers
static int ci_strncasecmp(const char* s1, const char* s2, size_t n) {
    for (size_t i = 0; i < n; i++) {
        unsigned char c1 = (unsigned char)s1[i];
        unsigned char c2 = (unsigned char)s2[i];
        if (c1 >= 'A' && c1 <= 'Z') c1 += ('a' - 'A');
        if (c2 >= 'A' && c2 <= 'Z') c2 += ('a' - 'A');
        if (c1 != c2) return c1 - c2;
        if (c1 == '\0') break;
    }
    return 0;
}

static const char* ci_strstr(const char* haystack, const char* needle) {
    if (!haystack || !needle) return NULL;
    size_t nlen = strlen(needle);
    if (nlen == 0) return haystack;
    while (*haystack) {
        if (ci_strncasecmp(haystack, needle, nlen) == 0) {
            return haystack;
        }
        haystack++;
    }
    return NULL;
}

// Push a newly decoded FSK line to the live streaming queue
void WiFiApp_PushRawLine(const char* line) {
    if (s_RawLineQueue && line && strlen(line) > 0) {
        RawLineMsg msg;
        strncpy(msg.text, line, sizeof(msg.text) - 1);
        msg.text[sizeof(msg.text) - 1] = '\0';
        xQueueSend((QueueHandle_t)s_RawLineQueue, &msg, 0);
    }
}

// Try to load credentials from /WIFI.TXT on SD card
static void LoadWiFiCredentialsFromSD(void) {
    FIL file;
    if (f_open(&file, "/WIFI.TXT", FA_READ) == FR_OK) {
        printf("[WIFI_APP] Found /WIFI.TXT on SD card. Loading credentials...\r\n");
        char line[128];
        while (f_gets(line, sizeof(line), &file)) {
            char* p = line;
            while (*p) {
                if (*p == '\r' || *p == '\n') { *p = '\0'; break; }
                p++;
            }
            if (strncmp(line, "SSID=", 5) == 0) {
                strncpy(g_SSID, line + 5, sizeof(g_SSID) - 1);
                g_SSID[sizeof(g_SSID) - 1] = '\0';
            } else if (strncmp(line, "PASS=", 5) == 0) {
                strncpy(g_Password, line + 5, sizeof(g_Password) - 1);
                g_Password[sizeof(g_Password) - 1] = '\0';
            }
        }
        f_close(&file);
        printf("[WIFI_APP] Configured SSID: '%s'\r\n", g_SSID);
    } else {
        printf("[WIFI_APP] No /WIFI.TXT found. Using default SSID: '%s'\r\n", g_SSID);
    }
}

// Cache validator for the embedded dashboards. __TIME__ belongs to this file, which
// includes the generated WebApps.h, so regenerating the pages always yields a new ETag
// and browsers pick the change up instead of serving a stale copy. The point of caching
// them at all: a page fetch is 5-11 AT+CIPSEND transactions and that is the one shape
// this module fails, while the /data poll it leaves behind is a single reliable one.
#define WEB_ASSET_ETAG    "\"" __TIME__ "\""
#define WEB_CACHE_MAX_AGE 604800u

// Helper to send HTTP Response with CORS enabled in a single atomic AT+CIPSEND transaction
static void SendHTTPResponse(uint8_t link_id, const char* content_type, const char* body) {
    int bodyLen = body ? strlen(body) : 0;
    int headerLen = snprintf(s_HttpTxBuf, sizeof(s_HttpTxBuf),
        "HTTP/1.1 200 OK\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %d\r\n"
        "Connection: close\r\n\r\n",
        content_type ? content_type : "text/plain", bodyLen);

    if (headerLen < 0 || headerLen >= (int)sizeof(s_HttpTxBuf)) return;

    if (bodyLen > 0 && (headerLen + bodyLen < (int)sizeof(s_HttpTxBuf))) {
        memcpy(s_HttpTxBuf + headerLen, body, bodyLen);
        headerLen += bodyLen;
    }

    ESP8266_SendTCPData(link_id, (const uint8_t*)s_HttpTxBuf, (uint16_t)headerLen);
    osDelay(20);
    ESP8266_CloseConnection(link_id);
}

// AT+CIPSEND accepts at most 2048 bytes of payload. s_HttpTxBuf is larger so a
// whole /data response fits in one transaction, so the cap must be explicit:
// sizing the first chunk from sizeof(s_HttpTxBuf) overruns the AT limit and the
// page comes back as an empty reply.
#define ESP_AT_MAX_SEND 1024u

// Helper to send large HTTP Response in chunked AT+CIPSEND packets (with CORS & caching options)
static void SendHTTPResponseLarge(uint8_t link_id, const char* content_type, const char* body, bool cacheable) {
    if (!body) return;
    uint32_t bodyLen = (uint32_t)strlen(body);
    
    // Chunk 1: Combine HTTP Header + first portion of body in a single atomic 2048-byte buffer
    char cacheHdr[96];
    if (cacheable) {
        snprintf(cacheHdr, sizeof(cacheHdr), "ETag: %s\r\nCache-Control: public, max-age=%u\r\n",
                 WEB_ASSET_ETAG, (unsigned)WEB_CACHE_MAX_AGE);
    } else {
        strcpy(cacheHdr, "Cache-Control: no-cache\r\n");
    }

    int headerLen = snprintf(s_HttpTxBuf, sizeof(s_HttpTxBuf),
        "HTTP/1.1 200 OK\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %lu\r\n"
        "%s"
        "Connection: close\r\n\r\n",
        content_type ? content_type : "text/html",
        (unsigned long)bodyLen,
        cacheHdr);

    if (headerLen <= 0 || headerLen >= (int)sizeof(s_HttpTxBuf)) return;

    uint32_t bodyOffset = 0;
    uint32_t firstBodyChunk = ESP_AT_MAX_SEND - (uint32_t)headerLen;
    if (firstBodyChunk > bodyLen) firstBodyChunk = bodyLen;

    memcpy(s_HttpTxBuf + headerLen, body, firstBodyChunk);
    bodyOffset += firstBodyChunk;

    // Send first combined packet (Header + Body start) in 1 AT+CIPSEND
    if (!ESP8266_SendTCPData(link_id, (const uint8_t*)s_HttpTxBuf, (uint16_t)(headerLen + firstBodyChunk))) {
        ESP8266_CloseConnection(link_id);
        return;
    }

    // Send remaining body chunks if any.
    // Each chunk is one AT+CIPSEND transaction (a '>' wait plus a SEND OK wait), so
    // fewer, larger bursts are far more reliable than many small ones. 2048 is the
    // module's documented maximum payload for a single CIPSEND.
    if (bodyOffset < bodyLen) {
        osDelay(15);
        if (!ESP8266_SendTCPDataChunked(link_id, (const uint8_t*)(body + bodyOffset),
                                        bodyLen - bodyOffset, ESP_AT_MAX_SEND)) {
            ESP8266_CloseConnection(link_id);
            return;
        }
    }

    // See SendHTTPResponseBinary: the client closes, not us.
    osDelay(20);
}

// Sanitize string for JSON (escape quotes, slashes, newlines, and filter control codes that break JSON parsing)
static void EscapeForJSON(const char* src, char* dst, uint16_t maxLen) {
    if (!src || !dst || maxLen == 0) return;
    uint16_t d = 0;
    while (*src && d < maxLen - 6) {
        unsigned char c = (unsigned char)*src;
        if (c == '\"') {
            dst[d++] = '\\'; dst[d++] = '\"';
        } else if (c == '\\') {
            dst[d++] = '\\'; dst[d++] = '\\';
        } else if (c == '\n') {
            dst[d++] = '\\'; dst[d++] = 'n';
        } else if (c == '\r') {
            // skip carriage return in json
        } else if (c == '\t') {
            dst[d++] = '\\'; dst[d++] = 't';
        } else if (c >= 32 && c <= 126) {
            dst[d++] = (char)c;
        }
        // silently omit invalid control characters (< 32) and binary noise (> 126)
        src++;
    }
    dst[d] = '\0';
}

// newlib-nano's printf/snprintf has floating-point support DISABLED unless the image is
// linked with `-u _printf_float`. The link line uses --specs=nano.specs and does not pass
// it, so every %f / %.1f / %.2f in this file emitted an EMPTY string rather than a number.
// For /api/status that produced JSON such as "param_measured_baud":, which is invalid, so
// JSON.parse() threw in the browser and the ENTIRE web UI stayed frozen at its initial
// state - "Waiting for incoming FSK audio carrier..." and [NO CARRIER] - even while the
// device was decoding perfectly and reporting "carrier":true with a full rx_text.
// Rendering the decimals with integer maths avoids pulling in the float printf machinery
// (several KB of flash plus a large per-call cost) and keeps the values numerically
// identical to what the client already expects.
static void FmtFixed(char* dst, size_t n, float v, int decimals) {
    if (!dst || n == 0) return;
    long scale = (decimals == 2) ? 100 : 10;
    float scaled = v * (float)scale;
    long rounded = (long)(scaled + ((scaled < 0.0f) ? -0.5f : 0.5f));
    long whole = rounded / scale;
    long frac  = rounded % scale;
    if (frac < 0) frac = -frac;
    if (decimals == 2) snprintf(dst, n, "%ld.%02ld", whole, frac);
    else               snprintf(dst, n, "%ld.%ld",   whole, frac);
}

/* ---- Web dashboards (shared with CardputerMicTalk) --------------------------
   The five dashboards are embedded byte-for-byte in WebApps.h; the only thing
   they need from us is GET /data returning exactly 240 mono samples, which is
   what spectrum.html's FFT bin mapping assumes (bins up to 96 of N/2 = 120).

   Mono, like the Cardputer build: the pages synthesise the second channel
   themselves, so a stereo payload would double the wire cost for a purely
   cosmetic difference.                                                                */
#define WEB_RING_SIZE     1024u          /* 12 kHz -> 85 ms of history */
#define WEB_FRAME_SAMPLES 240
#define WEB_GAIN          16             /* mics sit near -68 dBFS; +24 dB */
#define WEB_MAX_CLIENTS   2
// The tap is skipped entirely when nothing has polled /data for this long, so an
// idle web feature costs no CPU at all. Browsers poll at 20-25 Hz, so any gap this
// large means nobody is watching.
#define WEB_TAP_IDLE_MS   5000u

static int16_t  s_WebRing[WEB_RING_SIZE];
static volatile uint32_t s_WebRingIdx = 0;
static volatile uint32_t s_LastDataRequest = 0;

// 48 kHz TDM -> 12 kHz mono. Averages four consecutive frames to avoid aliasing
// the top octave back into the band the VU meters react to.
void WebAudio_Push(const int16_t* inBuf, uint32_t samples) {
    extern bool g_InputLineIn;
    if (!inBuf) return;

    // Nobody is polling: drop the work rather than decimating every audio buffer
    // forever. The ring refills within one audio buffer (~21 ms) once a client
    // connects, so the first frames after reconnecting are valid almost at once.
    if (s_LastDataRequest == 0 || (HAL_GetTick() - s_LastDataRequest) > WEB_TAP_IDLE_MS) return;

    const uint32_t off = g_InputLineIn ? 0u : 2u; // line-in = slots 0/1, mics = slots 2/3
    for (uint32_t i = 0; i + 16u <= samples; i += 16u) {
        int32_t acc = 0;
        for (uint32_t j = 0; j < 4u; j++) {
            const uint32_t k = i + j * 4u + off;
            acc += (int32_t)inBuf[k] + (int32_t)inBuf[k + 1];
        }
        s_WebRing[s_WebRingIdx & (WEB_RING_SIZE - 1u)] = (int16_t)(acc / 8);
        s_WebRingIdx = s_WebRingIdx + 1u;
    }
}

static size_t AppendInt(char* out, int32_t value) {
    char digits[12];
    size_t len = 0;
    uint32_t magnitude = (value < 0) ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
    do {
        digits[len++] = (char)('0' + (magnitude % 10u));
        magnitude /= 10u;
    } while (magnitude != 0);

    size_t written = 0;
    if (value < 0) out[written++] = '-';
    while (len > 0) out[written++] = digits[--len];
    return written;
}

// Sends a response and keeps the socket open. The dashboards poll at 20-25 Hz and
// each connect/close cycle costs ~55 ms on this module; worse, it will refuse a new
// connection while the previous link is still being reaped, so back-to-back polls
// fail outright. One persistent link per page avoids both.
static void SendHTTPResponseKeepAlive(uint8_t link_id, const char* content_type, const char* body) {
    const int bodyLen = body ? (int)strlen(body) : 0;
    const int headerLen = snprintf(s_HttpTxBuf, sizeof(s_HttpTxBuf),
        "HTTP/1.1 200 OK\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %d\r\n"
        "Cache-Control: no-store\r\n"
        "Connection: keep-alive\r\n\r\n",
        content_type ? content_type : "text/plain", bodyLen);

    if (headerLen <= 0 || headerLen >= (int)sizeof(s_HttpTxBuf)) return;
    if (bodyLen > (int)sizeof(s_HttpTxBuf) - headerLen) return; // would overflow shared buffer
    if (bodyLen > 0) memcpy(s_HttpTxBuf + headerLen, body, (size_t)bodyLen);

    ESP8266_SendTCPData(link_id, (const uint8_t*)s_HttpTxBuf, (uint16_t)(headerLen + bodyLen));
}

// True when the request advertises gzip in its Accept-Encoding header. Only the
// value of that header is scanned, so a "gzip" appearing in a URL or another
// header cannot turn on a compressed reply the client cannot decode.
static bool AcceptsGzip(const char* req) {
    const char* p = ci_strstr(req, "accept-encoding:");
    if (!p) return false;
    const char* end = strstr(p, "\r\n");
    if (!end) end = p + strlen(p);
    for (const char* q = p; q + 4 <= end; q++) {
        if (ci_strncasecmp(q, "gzip", 4) == 0) return true;
    }
    return false;
}

// Sends a body of known length (needed for gzip, which contains NUL bytes and so
// cannot go through strlen). Same chunking rules as SendHTTPResponseLarge.
static void SendHTTPResponseBinary(uint8_t link_id, const char* content_type,
                                   const uint8_t* body, uint32_t bodyLen, bool gzip) {
    if (!body || bodyLen == 0) return;

    char extra[48] = "";
    if (gzip) snprintf(extra, sizeof(extra), "Content-Encoding: gzip\r\n");

    int headerLen = snprintf(s_HttpTxBuf, sizeof(s_HttpTxBuf),
        "HTTP/1.1 200 OK\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "Content-Type: %s\r\n"
        "Content-Length: %lu\r\n"
        "%s"
        "Vary: Accept-Encoding\r\n"
        "ETag: %s\r\n"
        "Cache-Control: public, max-age=%u\r\n"
        "Connection: close\r\n\r\n",
        content_type ? content_type : "text/html",
        (unsigned long)bodyLen, extra,
        WEB_ASSET_ETAG, (unsigned)WEB_CACHE_MAX_AGE);

    if (headerLen <= 0 || headerLen >= (int)sizeof(s_HttpTxBuf)) return;

    uint32_t firstBodyChunk = ESP_AT_MAX_SEND - (uint32_t)headerLen;
    if (firstBodyChunk > bodyLen) firstBodyChunk = bodyLen;

    memcpy(s_HttpTxBuf + headerLen, body, firstBodyChunk);
    if (!ESP8266_SendTCPData(link_id, (const uint8_t*)s_HttpTxBuf,
                             (uint16_t)(headerLen + firstBodyChunk))) {
        ESP8266_CloseConnection(link_id);
        return;
    }

    if (firstBodyChunk < bodyLen) {
        osDelay(15);
        if (!ESP8266_SendTCPDataChunked(link_id, body + firstBodyChunk,
                                        bodyLen - firstBodyChunk, ESP_AT_MAX_SEND)) {
            ESP8266_CloseConnection(link_id);
            return;
        }
    }

    // Deliberately no AT+CIPCLOSE on the success path. The response advertises
    // "Connection: close", so the client closes and the module frees the link from
    // its FIN. Issuing CIPCLOSE as well races that teardown and leaves slots stuck
    // allocated, after which the module refuses new connections - measured as
    // alternating success/refusal across page loads.
    osDelay(20);
}

// Serves one dashboard, gzip when the client will take it. The compressed copy is
// ~4x smaller, which is the difference between ~25 and ~6 AT+CIPSEND transactions
// for the biggest page - and every transaction is a chance for the AT layer to
// desync.
// True when the request is a revalidation carrying the ETag we are already serving.
static bool RequestHasCurrentETag(const char* req) {
    const char* p = ci_strstr(req, "if-none-match:");
    if (!p) return false;
    p += 14;
    while (*p == ' ') p++;
    return strncmp(p, WEB_ASSET_ETAG, strlen(WEB_ASSET_ETAG)) == 0;
}

// 304 with no body: the revalidation path that replaces a multi-chunk page resend.
static void SendNotModified(uint8_t link_id) {
    const int n = snprintf(s_HttpTxBuf, sizeof(s_HttpTxBuf),
        "HTTP/1.1 304 Not Modified\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "ETag: %s\r\n"
        "Cache-Control: public, max-age=%u\r\n"
        "Connection: close\r\n\r\n",
        WEB_ASSET_ETAG, (unsigned)WEB_CACHE_MAX_AGE);

    if (n <= 0 || n >= (int)sizeof(s_HttpTxBuf)) return;
    ESP8266_SendTCPData(link_id, (const uint8_t*)s_HttpTxBuf, (uint16_t)n);
    osDelay(20);
}

static void ServePage(uint8_t link_id, const char* req, const char* raw,
                      const uint8_t* gz, uint32_t gzLen) {
    if (RequestHasCurrentETag(req)) {
        SendNotModified(link_id);
        return;
    }
    if (AcceptsGzip(req)) {
        SendHTTPResponseBinary(link_id, "text/html", gz, gzLen, true);
    } else {
        SendHTTPResponseLarge(link_id, "text/html", raw, true);
    }
}

static void WebServer_ServeData(uint8_t link_id) {
    static char json[WEB_FRAME_SAMPLES * 8 + 24];

    // Stamp demand before reading, so WebAudio_Push() starts running again on the
    // next audio buffer if the tap had been idled out.
    s_LastDataRequest = HAL_GetTick();

    const uint32_t end = s_WebRingIdx;
    memcpy(json, "{\"data\":[", 9);
    size_t n = 9;

    for (uint32_t i = 0; i < WEB_FRAME_SAMPLES; i++) {
        const uint32_t idx = (end - WEB_FRAME_SAMPLES + i) & (WEB_RING_SIZE - 1u);
        int32_t v = (int32_t)s_WebRing[idx] * WEB_GAIN;
        if (v > 32767) v = 32767; else if (v < -32768) v = -32768;
        if (i) json[n++] = ',';
        n += AppendInt(&json[n], v);
    }
    json[n++] = ']';
    json[n++] = '}';
    json[n] = '\0';

    SendHTTPResponseKeepAlive(link_id, "application/json", json);
}

// Exact path match: "GET /vu HTTP/1.1" must not answer /vus or /vuc.
static bool PathIs(const char* req, const char* path) {
    const char* p = req;
    while (*p && *p != ' ') p++;
    if (*p != ' ') return false;
    p++;

    const size_t n = strlen(path);
    if (strncmp(p, path, n) != 0) return false;
    const char c = p[n];
    return (c == ' ' || c == '?' || c == '\r' || c == '\n' || c == '\0');
}

static const char discvu_about_html[] =
    "<!DOCTYPE html><html><head><meta charset=\"utf-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
    "<title>DiscVU - About</title>"
    "<style>body{background:#101418;color:#d8e0e8;font-family:system-ui,sans-serif;"
    "margin:0;padding:24px;line-height:1.55}h1{font-size:20px;color:#7fd4ff}"
    "h2{font-size:13px;color:#7fd4ff;text-transform:uppercase;letter-spacing:1px;"
    "margin-top:26px;border-bottom:1px solid #24303a;padding-bottom:6px}"
    "a{color:#7fd4ff;text-decoration:none}a:hover{text-decoration:underline}"
    "li{margin:6px 0}code{background:#1b232b;padding:1px 5px;border-radius:3px}"
    ".muted{color:#7a8794;font-size:12px}</style></head><body>"
    "<h1>DiscVU &mdash; Audio Visualizer</h1>"
    "<p class=\"muted\">STM32F746G-DISCOVERY &middot; mic/line analysis and FSK tape decoding.</p>"
    "<h2>Dashboards</h2><ul>"
    "<li><a href=\"/vu\">/vu</a> &mdash; Analog and LED VU meters</li>"
    "<li><a href=\"/sv\">/sv</a> &mdash; 64-band spectrum analyser</li>"
    "<li><a href=\"/vus\">/vus</a> &mdash; VU meters and spectrum combined</li>"
    "<li><a href=\"/wf\">/wf</a> &mdash; Waveform display</li>"
    "<li><a href=\"/vuc\">/vuc</a> &mdash; Cassette deck with LED VU meters</li>"
    "</ul>"
    "<h2>Data</h2><ul>"
    "<li><a href=\"/data\">/data</a> &mdash; <code>{\"data\":[...]}</code>, 240 mono samples, "
    "12 kHz, one request in flight per page</li>"
    "<li><a href=\"/api/status\">/api/status</a> &mdash; FSK and system telemetry (JSON)</li>"
    "<li><a href=\"/\">/</a> &mdash; FSK / CassetteFlow console</li>"
    "</ul>"
    "<p class=\"muted\">Dashboards are shared with the CardputerMicTalk project and are "
    "served unmodified; the device supplies mono audio and synthesises nothing.</p>"
    "</body></html>";

// Incoming Packet Dispatcher (Supports /info, /raw, /rawdct, /dct, /api/status, /api/cmd, /api/tx, etc.)
static void WiFiApp_HandleIncomingPacket(uint8_t link_id, const uint8_t* data, uint16_t len) {
    static char req[512];
    uint16_t copyLen = (len < sizeof(req) - 1) ? len : (sizeof(req) - 1);
    memcpy(req, data, copyLen);
    req[copyLen] = '\0';

    // Request arrival log: proves whether a failed client request ever reached us.
    {
        char line[52];
        int n = 0;
        while (n < (int)sizeof(line) - 1 && req[n] && req[n] != '\r' && req[n] != '\n') {
            line[n] = req[n];
            n++;
        }
        line[n] = '\0';
        printf("[HTTP] link=%u bytes=%u '%s'\r\n", link_id, len, line);
    }

    // 1. GET /info (Connection and handshake check for Java CassetteFlow client - case-insensitive)
    if (ci_strncasecmp(req, "GET /info", 9) == 0) {
        if (Visualizer_IsDCTMode()) {
            Visualizer_GetFSKText(s_RxTextRaw, sizeof(s_RxTextRaw));
            if (strlen(s_RxTextRaw) > 0) {
                snprintf(s_InfoBuf, sizeof(s_InfoBuf), "DECODE %s", s_RxTextRaw);
                int l = strlen(s_InfoBuf);
                if (l > 0 && s_InfoBuf[l - 1] != '\n') {
                    s_InfoBuf[l] = '\n';
                    s_InfoBuf[l + 1] = '\0';
                }
            } else {
                snprintf(s_InfoBuf, sizeof(s_InfoBuf), "DECODE \n");
            }
            SendHTTPResponse(link_id, "text/plain", s_InfoBuf);
        } else {
            SendHTTPResponse(link_id, "text/plain", "PASS THROUGH\n");
        }
        return;
    }

    // 2. GET /raw and GET /rawdct (Continuous HTTP live streaming - connection remains open)
    if (ci_strncasecmp(req, "GET /raw", 8) == 0 || ci_strncasecmp(req, "GET /rawdct", 11) == 0) {
        s_RawClientLinkId = link_id;
        s_LastKeepaliveTick = HAL_GetTick();

        // Send initial streaming HTTP 200 Header (do not close connection)
        const char* streamHeader =
            "HTTP/1.1 200 OK\r\n"
            "Access-Control-Allow-Origin: *\r\n"
            "Content-Type: text/plain\r\n"
            "Connection: keep-alive\r\n\r\n";

        ESP8266_SendTCPData(link_id, (const uint8_t*)streamHeader, strlen(streamHeader));
        
        // Flush any stale items from queue so client starts with fresh lines
        if (s_RawLineQueue) {
            RawLineMsg dummy;
            while (xQueueReceive((QueueHandle_t)s_RawLineQueue, &dummy, 0) == pdTRUE);
        }
        return;
    }

    // 3. GET / (Root endpoint - serves WebUI_HTML telemetry & remote dashboard)
    if (strncmp(req, "GET / ", 6) == 0 || strncmp(req, "GET /?", 6) == 0 || ci_strncasecmp(req, "GET /index.html", 15) == 0) {
        if (ci_strstr(req, "mode=decode")) {
            Visualizer_SetDCTMode(true);
        } else if (ci_strstr(req, "mode=pass")) {
            Visualizer_SetDCTMode(false);
        }
        SendHTTPResponseLarge(link_id, "text/html", WEB_UI_HTML, true);
        return;
    }

    // 4. GET /dct (Enable DCT Mode)
    if (ci_strncasecmp(req, "GET /dct", 8) == 0) {
        Visualizer_SetDCTMode(true);
        SendHTTPResponse(link_id, "text/plain", "DCT Mode Enabled\n");
        return;
    }

    // 5. GET /mp3db, /tapedb, /create, /start, /stop, /play (CassetteFlow control stubs)
    if (ci_strncasecmp(req, "GET /mp3db", 10) == 0) {
        SendHTTPResponse(link_id, "text/plain", "MP3DB OK\n");
        return;
    }
    if (ci_strncasecmp(req, "GET /tapedb", 11) == 0) {
        SendHTTPResponse(link_id, "text/plain", "TAPEDB OK\n");
        return;
    }
    if (ci_strncasecmp(req, "GET /create", 11) == 0) {
        SendHTTPResponse(link_id, "text/plain", "CREATE OK\n");
        return;
    }
    if (ci_strncasecmp(req, "GET /start", 10) == 0) {
        SendHTTPResponse(link_id, "text/plain", "START OK\n");
        return;
    }
    if (ci_strncasecmp(req, "GET /stop", 9) == 0) {
        SendHTTPResponse(link_id, "text/plain", "STOP OK\n");
        return;
    }
    if (ci_strncasecmp(req, "GET /play", 9) == 0) {
        SendHTTPResponse(link_id, "text/plain", "PLAY OK\n");
        return;
    }

    // 6. GET /api/status (JSON Telemetry with FSK & System Stats)
    if (ci_strncasecmp(req, "GET /api/status", 15) == 0) {
        TapeStatsSnapshot snapshot;
        Visualizer_GetStatsSnapshot(&snapshot);
        Visualizer_GetFSKText(s_RxTextRaw, sizeof(s_RxTextRaw));
        Visualizer_GetStatsText(s_StatsText, sizeof(s_StatsText));

        // Pre-render the decimal fields - see FmtFixed() for why %f cannot be used here.
        char mBaud[16], sErr[16], aErr[16], bErr[16], snr[16];
        FmtFixed(mBaud, sizeof(mBaud), snapshot.lastMeasuredBaud, 1);
        FmtFixed(sErr,  sizeof(sErr),  snapshot.speedError,       2);
        FmtFixed(snr,   sizeof(snr),   snapshot.lastSNR,          1);
        EscapeForJSON(s_RxTextRaw, s_RxTextJson, sizeof(s_RxTextJson));
        EscapeForJSON(snapshot.lastLine, s_LastLineJson, sizeof(s_LastLineJson));
        EscapeForJSON(snapshot.metaFile, s_MetaFileJson, sizeof(s_MetaFileJson));

        int h = snapshot.lastTotalTime / 3600;
        int m = (snapshot.lastTotalTime % 3600) / 60;
        int s = snapshot.lastTotalTime % 60;
        char timecode[32];
        snprintf(timecode, sizeof(timecode), "%02d:%02d:%02d", h, m, s);

        float sideAPerc = (snapshot.sideALineCount > 0) ? ((float)snapshot.sideAErrors * 100.0f / (float)snapshot.sideALineCount) : 0.0f;
        float sideBPerc = (snapshot.sideBLineCount > 0) ? ((float)snapshot.sideBErrors * 100.0f / (float)snapshot.sideBLineCount) : 0.0f;
        FmtFixed(aErr, sizeof(aErr), sideAPerc, 1);
        FmtFixed(bErr, sizeof(bErr), sideBPerc, 1);

        extern bool g_ShowFSKEncode;

        snprintf(s_JsonBody, sizeof(s_JsonBody),
            "{"
            "\"param_cpu\":%d,\"param_baud\":%d,\"param_measured_baud\":%s,"
            "\"param_speed_error\":%s,\"param_wf_pct\":0.0,\"param_wf_peak\":0.0,\"param_test\":%s,\"param_dct\":%s,"
            "\"param_tape_scale\":%s,\"param_spk\":false,\"param_ip\":\"%s\",\"param_version\":\"v0.7.0\","
            "\"side\":\"%c\",\"timecode\":\"%s\",\"time_seconds\":%d,\"total_recs\":%d,\"data_errors\":%d,"
            "\"len_errors\":%d,\"num_errors\":%d,\"stops\":%d,\"side_a_count\":%d,\"side_a_err\":%s,"
            "\"side_b_count\":%d,\"side_b_err\":%s,\"carrier\":%s,\"snr\":%s,\"mode\":\"%s\","
            "\"has_meta\":%s,\"meta_file\":\"%s\",\"now_playing\":\"%s\",\"meta_hash\":\"%s\",\"meta_dur\":\"%02d:%02d\",\"meta_bitrate\":%d,"
            "\"last_record\":\"%s\",\"rx_text\":\"%s\",\"stats_text\":\"%s\""
            "}",
            current_cpu_load,
            (int)g_BaudRate,
            mBaud,
            sErr,
            g_ShowFSKEncode ? "true" : "false",
            snapshot.isDctMode ? "true" : "false",
            Visualizer_IsProportionalMode() ? "true" : "false",
            ESP8266_GetStatusString(),
            snapshot.currentSide,
            timecode,
            snapshot.lastTotalTime,
            snapshot.logLineCount,
            snapshot.dataErrors,
            snapshot.dataLengthErrors,
            snapshot.invalidCharacterErrors,
            snapshot.totalStops,
            snapshot.sideALineCount,
            aErr,
            snapshot.sideBLineCount,
            bErr,
            snapshot.carrier ? "true" : "false",
            snr,
            snapshot.isDctMode ? "DCT AUTO" : "GENERIC",
            snapshot.hasMetadata ? "true" : "false",
            s_MetaFileJson,
            snapshot.hasMetadata ? s_MetaFileJson : "",
            snapshot.metaHash,
            snapshot.metaDuration / 60,
            snapshot.metaDuration % 60,
            snapshot.metaBitrate,
            s_LastLineJson,
            s_RxTextJson,
            s_StatsText);

        SendHTTPResponse(link_id, "application/json", s_JsonBody);
        return;
    }

    // 7. POST /api/cmd (Commands such as reset, baud, dct_mode, test_mode, macro)
    if (ci_strncasecmp(req, "POST /api/cmd", 13) == 0) {
        if (ci_strstr(req, "\"reset\"")) {
            Visualizer_ResetFSK();
        }
        if (ci_strstr(req, "\"dct_mode\"")) {
            if (ci_strstr(req, "\"val\":1") || ci_strstr(req, "\"val\": 1") || ci_strstr(req, "true")) {
                Visualizer_SetDCTMode(true);
            } else {
                Visualizer_SetDCTMode(false);
            }
        }
        if (ci_strstr(req, "\"baud\"")) {
            if (ci_strstr(req, "300")) {
                Visualizer_SetBaudRate(300.0f);
            } else if (ci_strstr(req, "600")) {
                Visualizer_SetBaudRate(600.0f);
            } else if (ci_strstr(req, "1200")) {
                Visualizer_SetBaudRate(1200.0f);
            }
        }
        if (ci_strstr(req, "\"test_mode\"")) {
            extern bool g_ShowFSKEncode;
            if (ci_strstr(req, "\"val\":1") || ci_strstr(req, "\"val\": 1") || ci_strstr(req, "true")) {
                g_ShowFSKEncode = true;
            } else {
                g_ShowFSKEncode = false;
            }
        }
        if (ci_strstr(req, "\"macro\"")) {
            Visualizer_TransmitFSKText("TEST FSK 1200 BAUD\n");
        }
        SendHTTPResponse(link_id, "text/plain", "OK\n");
        return;
    }

    // 8. POST /api/tx (Send TX text)
    if (ci_strncasecmp(req, "POST /api/tx", 12) == 0) {
        char* body = strstr(req, "\r\n\r\n");
        if (body) {
            body += 4;
            Visualizer_TransmitFSKText(body);
        }
        SendHTTPResponse(link_id, "text/plain", "OK\n");
        return;
    }

    // 9. Web dashboards shared with CardputerMicTalk (pages byte-identical; gzip
    //    when the client offers it, raw otherwise).
    if (PathIs(req, "/data"))      { WebServer_ServeData(link_id); return; }
    if (PathIs(req, "/about"))     { SendHTTPResponseLarge(link_id, "text/html", discvu_about_html, false); return; }
    if (PathIs(req, "/vus"))       { ServePage(link_id, req, vu_spectrum_html, vu_spectrum_html_gz, vu_spectrum_html_gz_len); return; }
    if (PathIs(req, "/vuc"))       { ServePage(link_id, req, vu_cassette_html, vu_cassette_html_gz, vu_cassette_html_gz_len); return; }
    if (PathIs(req, "/vu"))        { ServePage(link_id, req, webapp_html,      webapp_html_gz,      webapp_html_gz_len);      return; }
    if (PathIs(req, "/sv"))        { ServePage(link_id, req, spectrum_html,    spectrum_html_gz,    spectrum_html_gz_len);    return; }
    if (PathIs(req, "/wf"))        { ServePage(link_id, req, waveform_html,    waveform_html_gz,    waveform_html_gz_len);    return; }

    // Default 404
    SendHTTPResponse(link_id, "text/plain", "404 Not Found\n");
}

void WiFiApp_Init(void) {
    LoadWiFiCredentialsFromSD();
    if (s_RawLineQueue == NULL) {
        s_RawLineQueue = (osMessageQId)xQueueCreate(16, sizeof(RawLineMsg));
    }
}

void StartWiFiTask(void const* argument) {
    printf("[WIFI_TASK] Started\r\n");

    // Initialize FreeRTOS live streaming queue
    if (s_RawLineQueue == NULL) {
        s_RawLineQueue = (osMessageQId)xQueueCreate(16, sizeof(RawLineMsg));
    }

    // Initialize ESP8266 Hardware Driver
    if (!ESP8266_Init(&huart6)) {
        printf("[WIFI_TASK] ESP8266 Hardware Init Failed!\r\n");
        snprintf(g_DisplayStatus, sizeof(g_DisplayStatus), "WiFi: Init Error");
        for (;;) {
            osDelay(2000);
        }
    }

    ESP8266_SetPacketCallback(WiFiApp_HandleIncomingPacket);

    for (;;) {
        // Step 1: Connect to Wi-Fi
        snprintf(g_DisplayStatus, sizeof(g_DisplayStatus), "WiFi: Connecting...");
        printf("[WIFI_TASK] Connecting to '%s'...\r\n", g_SSID);

        if (ESP8266_ConnectWiFi(g_SSID, g_Password, 25000)) {
            char ip[32] = "0.0.0.0";
            if (ESP8266_GetIP(ip, sizeof(ip))) {
                snprintf(g_DisplayStatus, sizeof(g_DisplayStatus), "WiFi: %s", ip);
            } else {
                snprintf(g_DisplayStatus, sizeof(g_DisplayStatus), "WiFi: Connected");
            }

            // Step 2: Start TCP Server on Port 80 for FSK API endpoints
            if (ESP8266_StartServer(80)) {
                printf("[WIFI_TASK] FSK HTTP API Server active at http://%s/\r\n", ip);
            }

            // Step 3: Run Server loop & monitor connection
            uint32_t lastHealthCheck = HAL_GetTick();
            uint32_t lastStatDump = HAL_GetTick();
            bool isConnected = true;
            while (isConnected) {
                ESP8266_Process();

                if (HAL_GetTick() - lastStatDump > 5000) {
                    lastStatDump = HAL_GetTick();
                    ESP8266_PrintATStats();
                }

                // A CIPSEND that never completed leaves the module part-way through
                // a payload, where it swallows every following AT command. Only a
                // module reset clears that, so do it here rather than leaving the
                // device dead until someone power-cycles it.
                if (ESP8266_NeedsRecovery()) {
                    ESP8266_ClearRecovery();
                    printf("[WIFI_TASK] AT link desync - resetting module\r\n");
                    s_RawClientLinkId = -1;
                    if (s_RawLineQueue) {
                        RawLineMsg dummy;
                        while (xQueueReceive((QueueHandle_t)s_RawLineQueue, &dummy, 0) == pdTRUE);
                    }
                    if (ESP8266_ResetAndReinit() && ESP8266_StartServer(80)) {
                        snprintf(g_DisplayStatus, sizeof(g_DisplayStatus), "WiFi: %s", ip);
                        printf("[WIFI_TASK] Recovered, server back on http://%s/\r\n", ip);
                        continue;
                    }
                    printf("[WIFI_TASK] Recovery failed, reconnecting\r\n");
                    isConnected = false;
                    break;
                }

                // Live Streaming for /raw client (keeps connection open and streams decoded lines)
                if (s_RawClientLinkId >= 0) {
                    RawLineMsg msg;
                    if (s_RawLineQueue && xQueueReceive((QueueHandle_t)s_RawLineQueue, &msg, 0) == pdTRUE) {
                        char chunk[80];
                        int clen = snprintf(chunk, sizeof(chunk), "%s\n", msg.text);
                        if (!ESP8266_SendTCPData((uint8_t)s_RawClientLinkId, (const uint8_t*)chunk, clen)) {
                            // Client disconnected
                            ESP8266_CloseConnection((uint8_t)s_RawClientLinkId);
                            s_RawClientLinkId = -1;
                        } else {
                            s_LastKeepaliveTick = HAL_GetTick();
                        }
                    } else if (HAL_GetTick() - s_LastKeepaliveTick > 1000) {
                        // 1s idle -> Send NOCARRIER keepalive so client knows immediately when tape stops
                        s_LastKeepaliveTick = HAL_GetTick();
                        const char* keepalive = "### NOCARRIER ###\n";
                        if (!ESP8266_SendTCPData((uint8_t)s_RawClientLinkId, (const uint8_t*)keepalive, strlen(keepalive))) {
                            // Client disconnected
                            ESP8266_CloseConnection((uint8_t)s_RawClientLinkId);
                            s_RawClientLinkId = -1;
                        }
                    }
                }

                osDelay(2);

                if (HAL_GetTick() - lastHealthCheck > 15000) {
                    lastHealthCheck = HAL_GetTick();
                    if (!ESP8266_IsConnected()) {
                        osDelay(500);
                        if (!ESP8266_IsConnected()) {
                            isConnected = false;
                        }
                    }
                }
            }

            s_RawClientLinkId = -1;
            printf("[WIFI_TASK] Wi-Fi Disconnected!\r\n");
            snprintf(g_DisplayStatus, sizeof(g_DisplayStatus), "WiFi: Offline");
        } else {
            s_RawClientLinkId = -1;
            printf("[WIFI_TASK] Wi-Fi Connection failed. Retrying in 10 seconds...\r\n");
            snprintf(g_DisplayStatus, sizeof(g_DisplayStatus), "WiFi: Retry...");
            osDelay(10000);
        }
    }
}

const char* WiFiApp_GetDisplayStatus(void) {
    return g_DisplayStatus;
}

bool WiFiApp_IsConnected(void) {
    return ESP8266_GetStatus() == ESP8266_STATUS_GOT_IP || ESP8266_GetStatus() == ESP8266_STATUS_SERVER_RUNNING;
}

const char* WiFiApp_GetIP(void) {
    return ESP8266_GetStatusString();
}

const char* WiFiApp_GetSSID(void) {
    return g_SSID;
}
