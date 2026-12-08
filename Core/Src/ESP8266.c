#include "ESP8266.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "cmsis_os.h"

// Internal State
static UART_HandleTypeDef* g_hUart = NULL;
static volatile uint8_t g_RxBuffer[ESP8266_RX_BUFFER_SIZE];
static volatile uint16_t g_RxHead = 0;
static volatile uint16_t g_RxTail = 0;

static ESP8266_Status g_CurrentStatus = ESP8266_STATUS_UNINITIALIZED;
static char g_CurrentIP[32] = "0.0.0.0";
static char g_CurrentMAC[32] = "";
static char g_ConnectedSSID[64] = "";
static ESP8266_PacketCallback_t g_PacketCallback = NULL;

// Current link state, recorded by SetUARTBaudAndSwap().
static uint32_t s_linkBaud = 115200;
static bool     s_linkSwapped = false;

// Gap between CIPSEND chunks. The module needs to finish draining one payload
// before it will accept the next; at 10 ms the second chunk of a page reliably
// failed, leaving exactly the first chunk delivered.
#ifndef ESP8266_CHUNK_GAP_MS
#define ESP8266_CHUNK_GAP_MS 200
#endif

// Set when a CIPSEND transaction does not complete. The module may then be stuck
// part-way through a payload, where it treats every following AT command as more
// payload and never answers again - recoverable only by resetting the module.
static volatile bool s_atDesync = false;

// Transport health counters. These answer one question definitively: when a
// transaction fails, was it because bytes never left this side (txTimeouts), bytes
// never arrived (rxErrors), or because the module went silent while the link was
// healthy (noPrompt / noSendOk)? Cumulative for the lifetime of the boot.
typedef struct {
    uint32_t txBytes;
    uint32_t txTimeouts;    // TXE never set inside 100 ms: a byte was never queued
    uint32_t rxErrors;      // framing/overrun flags seen and cleared
    uint32_t promptOk;      // '>' received after AT+CIPSEND
    uint32_t noPrompt;      // '>' never arrived
    uint32_t sendOk;        // SEND OK received
    uint32_t sendOkLate;    // SEND OK arrived >1.2 s after "Recv N bytes" (old code failed these)
    uint32_t recvOnly;      // "Recv N bytes" seen but SEND OK never followed
    uint32_t noSendOk;      // nothing at all came back and the payload stopped mid-way
    uint32_t rejected;      // explicit SEND FAIL / ERROR
    uint32_t resyncOk;
    uint32_t resyncFail;
} ATStats_t;
static ATStats_t s_atStats;

// Ring buffer helpers
static inline uint16_t RxAvailable(void) {
    uint16_t head = g_RxHead;
    uint16_t tail = g_RxTail;
    if (head >= tail) {
        return head - tail;
    } else {
        return (ESP8266_RX_BUFFER_SIZE - tail) + head;
    }
}

static bool RxReadByte(uint8_t* byte) {
    if (g_RxHead == g_RxTail) return false;
    *byte = g_RxBuffer[g_RxTail];
    g_RxTail = (g_RxTail + 1) % ESP8266_RX_BUFFER_SIZE;
    return true;
}

static uint8_t RxPeek(uint16_t offset) {
    uint16_t idx = (g_RxTail + offset) % ESP8266_RX_BUFFER_SIZE;
    return g_RxBuffer[idx];
}

void ESP8266_ClearRxBuffer(void) {
    g_RxTail = g_RxHead;
}

volatile uint32_t g_ESP_RxByteCount = 0;

// Low-level ISR callback
void ESP8266_RxCallback(uint8_t byte) {
    g_ESP_RxByteCount++;
    uint16_t nextHead = (g_RxHead + 1) % ESP8266_RX_BUFFER_SIZE;
    if (nextHead != g_RxTail) {
        g_RxBuffer[g_RxHead] = byte;
        g_RxHead = nextHead;
    }
}

void ESP8266_SetPacketCallback(ESP8266_PacketCallback_t cb) {
    g_PacketCallback = cb;
}

static void PollUARTRegister(void) {
    if (g_hUart && g_hUart->Instance) {
        uint32_t isr = g_hUart->Instance->ISR;
        if (isr & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE)) {
            s_atStats.rxErrors++;
            g_hUart->Instance->ICR = (USART_ICR_ORECF | USART_ICR_NCF | USART_ICR_FECF | USART_ICR_PECF);
        }
        if (isr & USART_ISR_RXNE) {
            uint8_t byte = (uint8_t)(g_hUart->Instance->RDR & 0xFF);
            ESP8266_RxCallback(byte);
        }
    }
}

static void TxByte(uint8_t b) {
    if (g_hUart && g_hUart->Instance) {
        uint32_t start = HAL_GetTick();
        while (!(g_hUart->Instance->ISR & USART_ISR_TXE) && (HAL_GetTick() - start < 100));
        if (!(g_hUart->Instance->ISR & USART_ISR_TXE)) s_atStats.txTimeouts++;
        g_hUart->Instance->TDR = b;
        s_atStats.txBytes++;
    }
}

static void TxString(const char* s) {
    if (!s) return;
    while (*s) {
        TxByte((uint8_t)*s++);
    }
}

// Low-level command send
bool ESP8266_SendCommandResponse(const char* cmd, char* out_resp, uint16_t out_max, uint32_t timeout_ms) {
    if (!g_hUart || !g_hUart->Instance) return false;

    ESP8266_ClearRxBuffer();
    g_hUart->Instance->ICR = 0xFFFFFFFF;
    g_hUart->Instance->CR1 |= USART_CR1_RXNEIE;
    
    // Transmit command using direct register TX
    TxString(cmd);
    TxString("\r\n");

    uint32_t start = HAL_GetTick();
    uint16_t respIdx = 0;
    if (out_resp && out_max > 0) out_resp[0] = '\0';

    while (HAL_GetTick() - start < timeout_ms) {
        PollUARTRegister();
        uint8_t b;
        while (RxReadByte(&b)) {
            if (out_resp && respIdx < (out_max - 1)) {
                out_resp[respIdx++] = (char)b;
                out_resp[respIdx] = '\0';
            }
        }

        if (out_resp) {
            if (strstr(out_resp, "OK") != NULL) return true;
            if (strstr(out_resp, "ready") != NULL) return true;
            if (strstr(out_resp, "ERROR") != NULL) return false;
            if (strstr(out_resp, "FAIL") != NULL) return false;
            if (strstr(out_resp, "ALREADY CONNECTED") != NULL) return true;
            if (strstr(out_resp, "WIFI GOT IP") != NULL) return true;
        }

        osDelay(2);
    }

    return false;
}

bool ESP8266_SendCommand(const char* cmd, const char* expected_resp, uint32_t timeout_ms) {
    char respBuf[ESP8266_LINE_BUF_SIZE];
    respBuf[0] = '\0';

    if (!g_hUart || !g_hUart->Instance) return false;

    ESP8266_ClearRxBuffer();
    g_hUart->Instance->ICR = 0xFFFFFFFF;
    g_hUart->Instance->CR1 |= USART_CR1_RXNEIE;
    
    TxString(cmd);
    TxString("\r\n");

    uint32_t start = HAL_GetTick();
    uint16_t respIdx = 0;

    while (HAL_GetTick() - start < timeout_ms) {
        PollUARTRegister();
        uint8_t b;
        while (RxReadByte(&b)) {
            if (respIdx < (sizeof(respBuf) - 1)) {
                respBuf[respIdx++] = (char)b;
                respBuf[respIdx] = '\0';
            }
        }

        if (expected_resp != NULL) {
            if (strstr(respBuf, expected_resp) != NULL) return true;
        } else {
            if (strstr(respBuf, "OK") != NULL) return true;
        }

        if (strstr(respBuf, "ERROR") != NULL) return false;
        if (strstr(respBuf, "FAIL") != NULL) return false;

        osDelay(2);
    }

    return false;
}

// Reset
bool ESP8266_Reset(void) {
    printf("[ESP8266] Sending AT+RST...\r\n");
    ESP8266_SendCommand("AT+RST", "ready", 3000);
    osDelay(500);
    return true;
}

// Set Echo
bool ESP8266_SetEcho(bool enable) {
    return ESP8266_SendCommand(enable ? "ATE1" : "ATE0", "OK", 1000);
}

// Set Station Mode
bool ESP8266_SetStationMode(void) {
    ESP8266_SendCommand("AT+CWMODE=1", "OK", 1000);
    ESP8266_SendCommand("AT+CWDHCP=1,1", "OK", 1000);
    ESP8266_SendCommand("AT+RFPOWER=50", "OK", 1000);
    return true;
}

// Multiple Connections
bool ESP8266_EnableMultipleConnections(bool enable) {
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "AT+CIPMUX=%d", enable ? 1 : 0);
    return ESP8266_SendCommand(cmd, "OK", 1000);
}

// Connect to Wi-Fi AP
bool ESP8266_ConnectWiFi(const char* ssid, const char* pass, uint32_t timeout_ms) {
    char cmd[160];
    char resp[ESP8266_LINE_BUF_SIZE];
    
    g_CurrentStatus = ESP8266_STATUS_CONNECTING;
    printf("[ESP8266] Connecting to AP: %s...\r\n", ssid);
    
    for (int attempt = 1; attempt <= 3; attempt++) {
        ESP8266_SendCommand("AT+CWQAP", "OK", 500);
        osDelay(300);

        if (attempt == 1) {
            snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"", ssid, pass);
        } else if (attempt == 2) {
            snprintf(cmd, sizeof(cmd), "AT+CWJAP_CUR=\"%s\",\"%s\"", ssid, pass);
        } else {
            // Attempt 3 with explicit BSSID if SA906
            if (strcmp(ssid, "SA906") == 0) {
                snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\",\"20:c0:47:c7:f2:10\"", ssid, pass);
            } else {
                snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"", ssid, pass);
            }
        }

        bool ok = ESP8266_SendCommandResponse(cmd, resp, sizeof(resp), timeout_ms);

        if (ok || strstr(resp, "WIFI CONNECTED") != NULL || strstr(resp, "WIFI GOT IP") != NULL) {
            strncpy(g_ConnectedSSID, ssid, sizeof(g_ConnectedSSID));
            g_CurrentStatus = ESP8266_STATUS_CONNECTED;
            printf("[ESP8266] Wi-Fi Connected!\r\n");
            osDelay(1000);
            ESP8266_GetIP(g_CurrentIP, sizeof(g_CurrentIP));
            return true;
        }

        printf("[ESP8266] Attempt %d Failed: %s\r\n", attempt, resp);
        if (attempt < 3) {
            osDelay(2000);
        }
    }

    // Diagnostic scan if connection failed
    printf("[ESP8266] Scanning available 2.4GHz Wi-Fi networks (AT+CWLAP)...\r\n");
    char scanResp[1024] = {0};
    if (ESP8266_SendCommandResponse("AT+CWLAP", scanResp, sizeof(scanResp), 8000)) {
        printf("[ESP8266] Visible Networks:\r\n%s\r\n", scanResp);
    }

    g_CurrentStatus = ESP8266_STATUS_DISCONNECTED;
    return false;
}

// Disconnect Wi-Fi
bool ESP8266_DisconnectWiFi(void) {
    bool ok = ESP8266_SendCommand("AT+CWQAP", "OK", 2000);
    g_CurrentStatus = ESP8266_STATUS_DISCONNECTED;
    g_CurrentIP[0] = '\0';
    g_ConnectedSSID[0] = '\0';
    return ok;
}

// Get assigned IP address
bool ESP8266_GetIP(char* ip_str, uint16_t max_len) {
    char resp[ESP8266_LINE_BUF_SIZE];
    uint32_t start = HAL_GetTick();
    
    while (HAL_GetTick() - start < 8000) {
        if (ESP8266_SendCommandResponse("AT+CIFSR", resp, sizeof(resp), 1500)) {
            char* pSta = strstr(resp, "STAIP");
            if (pSta) {
                char* pStart = strchr(pSta, '\"');
                if (pStart) {
                    pStart++;
                } else {
                    pStart = strchr(pSta, ':');
                    if (pStart) pStart++;
                }
                while (*pStart == ' ' || *pStart == '\"') pStart++;
                
                char* pEnd = pStart;
                while (*pEnd && *pEnd != '\"' && *pEnd != '\r' && *pEnd != '\n' && *pEnd != ' ') {
                    pEnd++;
                }
                int len = pEnd - pStart;
                if (len > 0 && len < max_len) {
                    char tempIp[32] = {0};
                    strncpy(tempIp, pStart, len);
                    tempIp[len] = '\0';
                    if (strcmp(tempIp, "0.0.0.0") != 0 && strchr(tempIp, '.')) {
                        strncpy(ip_str, tempIp, max_len);
                        strncpy(g_CurrentIP, ip_str, sizeof(g_CurrentIP));
                        g_CurrentStatus = ESP8266_STATUS_GOT_IP;
                        printf("[ESP8266] Got IP: %s\r\n", g_CurrentIP);
                        return true;
                    }
                }
            }
        }
        osDelay(500);
    }
    return false;
}

// Get MAC
bool ESP8266_GetMAC(char* mac_str, uint16_t max_len) {
    char resp[ESP8266_LINE_BUF_SIZE];
    if (ESP8266_SendCommandResponse("AT+CIFSR", resp, sizeof(resp), 2000)) {
        char* pMac = strstr(resp, "+CIFSR:STAMAC,\"");
        if (pMac) {
            pMac += 15;
            char* pEnd = strchr(pMac, '\"');
            if (pEnd) {
                int len = pEnd - pMac;
                if (len < max_len) {
                    strncpy(mac_str, pMac, len);
                    mac_str[len] = '\0';
                    strncpy(g_CurrentMAC, mac_str, sizeof(g_CurrentMAC));
                    return true;
                }
            }
        }
    }
    return false;
}

// Check if currently associated
bool ESP8266_IsConnected(void) {
    char resp[ESP8266_LINE_BUF_SIZE];
    if (ESP8266_SendCommandResponse("AT+CIPSTATUS", resp, sizeof(resp), 1000)) {
        if (strstr(resp, "STATUS:2") || strstr(resp, "STATUS:3") || strstr(resp, "STATUS:4")) {
            return true;
        }
    }
    return false;
}

// Start TCP Server
bool ESP8266_StartServer(uint16_t port) {
    char cmd[32];
    ESP8266_EnableMultipleConnections(true);
    snprintf(cmd, sizeof(cmd), "AT+CIPSERVER=1,%d", port);
    if (ESP8266_SendCommand(cmd, "OK", 2000)) {
        printf("[ESP8266] TCP Server listening on port %d\r\n", port);
        g_CurrentStatus = ESP8266_STATUS_SERVER_RUNNING;
        return true;
    }
    return false;
}

// Close TCP Server
bool ESP8266_CloseServer(void) {
    return ESP8266_SendCommand("AT+CIPSERVER=0", "OK", 2000);
}

// A module that stalled mid-payload is waiting for the rest of a length it was
// told about, and treats everything as payload - including an AT+RST. Feeding it
// `len` filler bytes satisfies whatever remainder is outstanding and returns it to
// command mode, which is a ~1 s in-place recovery instead of a full module reset
// (which drops the Wi-Fi association for several seconds).
static bool ResyncByFillingPayload(uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        TxByte(0x00);
    }

    static char resp[96];
    uint32_t start = HAL_GetTick();
    uint16_t idx = 0;
    resp[0] = '\0';

    while (HAL_GetTick() - start < 1500) {
        PollUARTRegister();
        uint8_t b;
        while (RxReadByte(&b)) {
            if (idx < sizeof(resp) - 1) {
                resp[idx++] = (char)b;
                resp[idx] = '\0';
            }
        }
        if (strstr(resp, "SEND OK") || strstr(resp, "SEND FAIL") || strstr(resp, "ERROR")) {
            ESP8266_ClearRxBuffer();
            return true;
        }
        osDelay(2);
    }
    return false;
}

// How long to wait for SEND OK once the module has said "Recv N bytes". The command
// path answers in milliseconds, but SEND OK is only emitted after the payload has been
// handed to TCP, and on a congested link that legitimately takes seconds. Waiting 1.2 s
// here was the bug: it turned a normal busy module into a "failure", after which the
// recovery path fed filler bytes into an already-complete transaction and forced a full
// module reset (dropping Wi-Fi and truncating the page in flight).
#define ESP8266_SENDOK_PROMPT_MS 1200u
#define ESP8266_SENDOK_LATE_MS   8000u

// Send TCP Data to specific link_id
bool ESP8266_SendTCPData(uint8_t link_id, const uint8_t* data, uint16_t len) {
    if (!g_hUart || !g_hUart->Instance || !data || len == 0) return false;
    // Already desynced: every command would be swallowed as payload anyway, and
    // waiting out the timeouts just delays recovery.
    if (s_atDesync) return false;

    char cmd[32];
    snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%d,%d", link_id, len);

    // The '>' prompt is immediate when the module is healthy, so a long wait only
    // converts a desync into a 5-second stall (and a multi-chunk page into a
    // minute-long hang). Short waits plus the retry in SendTCPDataChunked recover
    // far faster than one long timeout.
    if (ESP8266_SendCommand(cmd, ">", 1000)) {
        s_atStats.promptOk++;
        for (uint16_t i = 0; i < len; i++) {
            TxByte(data[i]);
        }
        
        // Wait for SEND OK
        static char resp[256];
        uint32_t start = HAL_GetTick();
        uint16_t idx = 0;
        resp[0] = '\0';
        bool sawRecv = false;
        uint32_t recvAt = 0;

        while (true) {
            // Before the module confirms receipt there is nothing to wait for, so a
            // short window keeps a desync cheap. After "Recv N bytes" the payload is
            // in the module's hands and SEND OK only follows once it has been handed
            // to TCP, which on a busy air link takes far longer than the command path.
            uint32_t limit = sawRecv ? ESP8266_SENDOK_LATE_MS : ESP8266_SENDOK_PROMPT_MS;
            if (HAL_GetTick() - start >= limit) break;

            PollUARTRegister();
            uint8_t b;
            while (RxReadByte(&b)) {
                if (idx < sizeof(resp) - 1) {
                    resp[idx++] = (char)b;
                    resp[idx] = '\0';
                }
            }
            if (strstr(resp, "SEND OK") != NULL) {
                s_atStats.sendOk++;
                if (sawRecv) {
                    uint32_t late = HAL_GetTick() - recvAt;
                    if (late > ESP8266_SENDOK_PROMPT_MS) {
                        s_atStats.sendOkLate++;
                        printf("[ESP8266] SEND OK %u ms after Recv (old code failed here)\r\n", (unsigned)late);
                    }
                }
                return true;
            }
            if (strstr(resp, "SEND FAIL") != NULL || strstr(resp, "ERROR") != NULL || strstr(resp, "link is not valid") != NULL) {
                s_atStats.rejected++;
                printf("[ESP8266] CIPSEND %d/%u rejected: '%s'\r\n", link_id, len, resp);
                return false;
            }
            if (!sawRecv && strstr(resp, "Recv ") != NULL) { sawRecv = true; recvAt = HAL_GetTick(); }
            osDelay(2);
        }

        if (sawRecv) {
            // "Recv N bytes" means the module already has the whole payload and is
            // NOT waiting for more, so the filler-byte resync below (which assumes a
            // half-sent payload) only corrupts a transaction that had completed. It
            // also never recovered a link in practice: every attempt logged here
            // ended in a module reset anyway. Declare the desync and let the caller
            // reset the module.
            s_atStats.recvOnly++;
            printf("[ESP8266] CIPSEND %d/%u Recv confirmed, no SEND OK in %u ms - link needs reset\r\n",
                   link_id, len, (unsigned)(HAL_GetTick() - start));
            s_atDesync = true;
            return false;
        }

        s_atStats.noSendOk++;
        printf("[ESP8266] CIPSEND %d/%u no SEND OK after %u B unconfirmed, resp:", link_id, len, (unsigned)idx);
        for (uint16_t h = 0; h < idx; h++) printf(" %02X", (uint8_t)resp[h]);
        printf("\r\n");
        // Close out the outstanding payload first; only if that fails is the link
        // actually wedged and in need of a module reset.
        if (ResyncByFillingPayload(len)) {
            s_atStats.resyncOk++;
            printf("[ESP8266] Payload closed by filler, link still in sync\r\n");
            return false;
        }
        s_atStats.resyncFail++;
        s_atDesync = true;
        return false;
    }
    s_atStats.noPrompt++;
    printf("[ESP8266] CIPSEND %d/%u no prompt\r\n", link_id, len);
    ESP8266_ClearRxBuffer();
    s_atDesync = true;
    return false;
}

// Send TCP Data in sequential chunks (handles payloads > 2048 bytes)
void ESP8266_PrintATStats(void) {
    printf("[ATSTAT] tx=%lu txTO=%lu rxErr=%lu | prompt=%lu noPrompt=%lu | sendOK=%lu late=%lu noSendOK=%lu recvOnly=%lu rej=%lu | resync=%lu/%lu\r\n",
           (unsigned long)s_atStats.txBytes, (unsigned long)s_atStats.txTimeouts,
           (unsigned long)s_atStats.rxErrors,
           (unsigned long)s_atStats.promptOk, (unsigned long)s_atStats.noPrompt,
           (unsigned long)s_atStats.sendOk, (unsigned long)s_atStats.sendOkLate,
           (unsigned long)s_atStats.noSendOk, (unsigned long)s_atStats.recvOnly,
           (unsigned long)s_atStats.rejected,
           (unsigned long)s_atStats.resyncOk, (unsigned long)s_atStats.resyncFail);
}

bool ESP8266_SendTCPDataChunked(uint8_t link_id, const uint8_t* data, uint32_t len, uint16_t chunkSize) {
    if (!data || len == 0) return false;
    if (chunkSize == 0 || chunkSize > 2048) chunkSize = 1024;

    const uint32_t promptBefore = s_atStats.promptOk + s_atStats.noPrompt;
    uint32_t offset = 0;
    while (offset < len) {
        uint16_t thisChunk = (uint16_t)((len - offset > chunkSize) ? chunkSize : (len - offset));
        // One retry: a missed '>' or a late SEND OK is recoverable, and without it a
        // single dropped transaction truncates the whole page.
        if (!ESP8266_SendTCPData(link_id, data + offset, thisChunk) &&
            !ESP8266_SendTCPData(link_id, data + offset, thisChunk)) {
            printf("[ATCHUNK] len=%lu ABORT at %lu/%lu after %lu CIPSEND attempts\r\n",
                   (unsigned long)len, (unsigned long)offset, (unsigned long)len,
                   (unsigned long)(s_atStats.promptOk + s_atStats.noPrompt - promptBefore));
            return false;
        }
        offset += thisChunk;
        if (offset < len) {
            // The module needs to finish draining one CIPSEND before it will accept
            // the next; at 10 ms the second chunk of a page reliably failed, leaving
            // exactly the first chunk delivered.
            osDelay(ESP8266_CHUNK_GAP_MS);
        }
    }
    printf("[ATCHUNK] len=%lu OK %lu chunks in %lu attempts\r\n",
           (unsigned long)len, (unsigned long)((len + chunkSize - 1) / chunkSize),
           (unsigned long)(s_atStats.promptOk + s_atStats.noPrompt - promptBefore));
    return true;
}

// Close connection. Retried and logged: if this silently fails the module keeps
// the slot allocated, and after five page loads its server refuses new clients
// (which looks like the network dropping out, not like a close failing).
bool ESP8266_CloseConnection(uint8_t link_id) {
    char cmd[32];
    char resp[96];
    snprintf(cmd, sizeof(cmd), "AT+CIPCLOSE=%d", link_id);

    for (int attempt = 0; attempt < 3; attempt++) {
        resp[0] = '\0';
        if (ESP8266_SendCommandResponse(cmd, resp, sizeof(resp), 400)) {
            return true;
        }
        // "link is not valid" means the peer already closed it - the slot is free,
        // which is the outcome we wanted.
        if (strstr(resp, "link is not valid") != NULL || strstr(resp, "CLOSED") != NULL) {
            return true;
        }
        osDelay(30);
    }
    printf("[ESP8266] CIPCLOSE %d failed: '%s'\r\n", link_id, resp);
    return false;
}

// Process incoming asynchronous packets (+IPD)
void ESP8266_Process(void) {
    PollUARTRegister();
    uint16_t avail = RxAvailable();
    if (avail < 9) return; // Minimum length for "+IPD,0,1:x"

    // Search for "+IPD,"
    for (uint16_t i = 0; i <= avail - 5; i++) {
        if (RxPeek(i) == '+' && RxPeek(i+1) == 'I' && RxPeek(i+2) == 'P' && RxPeek(i+3) == 'D' && RxPeek(i+4) == ',') {
            // Check if ':' delimiter is already present within header bounds
            bool colonFound = false;
            for (uint16_t c = i + 5; c < avail && c < i + 20; c++) {
                if (RxPeek(c) == ':') {
                    colonFound = true;
                    break;
                }
            }
            // If full header prefix hasn't arrived yet, wait for next cycle
            if (!colonFound) return;

            // Discard any bytes before +IPD
            for (uint16_t d = 0; d < i; d++) {
                uint8_t dummy;
                RxReadByte(&dummy);
            }
            
            // Read "+IPD,"
            for (int k = 0; k < 5; k++) {
                uint8_t dummy;
                RxReadByte(&dummy);
            }

            // Read link_id
            uint8_t b;
            if (!RxReadByte(&b)) return;
            uint8_t link_id = b - '0';

            // Next character must be ','
            if (!RxReadByte(&b) || b != ',') return;

            // Read length string until ':'
            char lenStr[8];
            int lIdx = 0;
            while (RxReadByte(&b)) {
                if (b == ':') break;
                if (lIdx < sizeof(lenStr) - 1) lenStr[lIdx++] = (char)b;
            }
            lenStr[lIdx] = '\0';
            uint16_t pktLen = (uint16_t)atoi(lenStr);

            if (pktLen > 0 && pktLen <= 1024) {
                // Static buffer to completely eliminate FreeRTOS task stack overflow
                static uint8_t s_packetData[1024];
                uint16_t readCount = 0;
                uint32_t tStart = HAL_GetTick();

                while (readCount < pktLen && (HAL_GetTick() - tStart < 2000)) {
                    PollUARTRegister();
                    while (RxReadByte(&b) && readCount < pktLen) {
                        s_packetData[readCount++] = b;
                    }
                    if (readCount < pktLen) osDelay(2);
                }

                if (readCount == pktLen && g_PacketCallback) {
                    g_PacketCallback(link_id, s_packetData, pktLen);
                }
            } else if (pktLen > 1024) {
                // Oversized frame: drop its payload rather than leaving it in the
                // ring, which would stall every packet that follows.
                uint16_t dropped = 0;
                uint32_t tStart = HAL_GetTick();
                while (dropped < pktLen && (HAL_GetTick() - tStart < 2000)) {
                    PollUARTRegister();
                    while (RxReadByte(&b) && dropped < pktLen) dropped++;
                    if (dropped < pktLen) osDelay(2);
                }
            }
            return;
        }
    }

    // No +IPD header in the buffer. Everything here is status text ("SEND OK",
    // "0,CLOSED", AT echoes...), which nothing else consumes. Without draining
    // it the 2048-byte ring fills up, RxCallback silently drops new bytes and the
    // server stops answering - which looked like the module losing connections.
    // Keep the last 4 bytes so a header split across reads survives.
    if (avail > 4) {
        while (RxAvailable() > 4) {
            uint8_t dummy;
            if (!RxReadByte(&dummy)) break;
        }
    }
}

static void SetUARTBaudAndSwap(uint32_t baud, bool swap) {
    if (!g_hUart) return;
    HAL_UART_DeInit(g_hUart);
    g_hUart->Init.BaudRate = baud;
    g_hUart->Init.Mode = UART_MODE_TX_RX;
    if (swap) {
        g_hUart->AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_SWAP_INIT;
        g_hUart->AdvancedInit.Swap = UART_ADVFEATURE_SWAP_ENABLE;
    } else {
        g_hUart->AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_SWAP_INIT;
        g_hUart->AdvancedInit.Swap = UART_ADVFEATURE_SWAP_DISABLE;
    }
    HAL_UART_Init(g_hUart);
    if (g_hUart->Instance) {
        g_hUart->Instance->ICR = 0xFFFFFFFF;
        g_hUart->Instance->CR1 |= USART_CR1_RXNEIE;
    }
    // Single choke point for every baud change, so recovery always knows the
    // current state without the caller having to track it.
    s_linkBaud = baud;
    s_linkSwapped = swap;
    osDelay(50);
}

// Puts the module and the STM32 UART back at 115200 from whatever speed they are
// currently at. Probes each candidate so a failed speed change cannot leave the
// link stranded: AT+UART_CUR does not persist, but a stranded boot would still
// need the matching probe entry below.
static void ForceModuleBaud115200(bool swap) {
    static const uint32_t candidates[] = { 921600, 460800, 115200 };
    for (int i = 0; i < 3; i++) {
        SetUARTBaudAndSwap(candidates[i], swap);
        if (ESP8266_SendCommand("AT", "OK", 300)) {
            ESP8266_SendCommand("AT+UART_CUR=115200,8,1,0,0", "OK", 500);
            break;
        }
    }
    SetUARTBaudAndSwap(115200, swap);
    osDelay(50);
}

// Raises the link to the fastest speed the module will hold, then applies the
// session settings. Shared by boot and by runtime recovery so the two cannot drift.
// 460800 is tried first: at 921600 the module's UART receive buffer can be overrun
// during a multi-KB transfer (there is no RTS/CTS on this shield). 460800 still
// gives ~46 KB/s, comfortably more than a dashboard needs.
static void ApplySessionSettings(void) {
    static const uint32_t fastBauds[] = { 460800, 921600 };

    for (int b = 0; b < 2; b++) {
        char bcmd[48];
        char bresp[64] = {0};
        snprintf(bcmd, sizeof(bcmd), "AT+UART_CUR=%lu,8,1,0,0", (unsigned long)fastBauds[b]);

        if (!ESP8266_SendCommand(bcmd, "OK", 1000)) {
            printf("[ESP8266] %lu baud rejected by module\r\n", (unsigned long)fastBauds[b]);
            continue;
        }
        SetUARTBaudAndSwap(fastBauds[b], s_linkSwapped);

        bool confirmed = false;
        for (int t = 0; t < 3 && !confirmed; t++) {
            bresp[0] = '\0';
            confirmed = ESP8266_SendCommandResponse("AT", bresp, sizeof(bresp), 500);
            if (!confirmed) osDelay(30);
        }

        if (confirmed) {
            printf("[ESP8266] Link speed: %lu baud\r\n", (unsigned long)fastBauds[b]);
            break;
        }

        printf("[ESP8266] %lu baud did not confirm, reverting to 115200\r\n", (unsigned long)fastBauds[b]);
        ForceModuleBaud115200(s_linkSwapped);
    }

    ESP8266_SetEcho(false);
    ESP8266_SetStationMode();
    ESP8266_EnableMultipleConnections(true);
}

// Master Initialization
bool ESP8266_Init(UART_HandleTypeDef* huart) {
    g_hUart = huart;
    g_RxHead = 0;
    g_RxTail = 0;
    g_CurrentStatus = ESP8266_STATUS_UNINITIALIZED;

    printf("[ESP8266] Initializing ESP8266 Module on USART6...\r\n");

    // Probing pin orientations (Standard vs Swapped) and baud rates. The two
    // fast rates are only needed as a recovery path: if an earlier speed change
    // succeeded on the module but the UART reset, that is where it will be.
    uint32_t testBauds[] = {115200, 921600, 460800, 9600, 57600, 74880};
    const int numTestBauds = (int)(sizeof(testBauds) / sizeof(testBauds[0]));
    bool syncOk = false;
    uint32_t activeBaud = 115200;
    bool activeSwap = false;

    for (int swap = 0; swap < 2 && !syncOk; swap++) {
        bool isSwapped = (swap == 1);
        printf("[ESP8266] Testing %s pin configuration...\r\n", isSwapped ? "SWAPPED (TX=PC7, RX=PC6)" : "STANDARD (TX=PC6, RX=PC7)");

        for (int b = 0; b < numTestBauds && !syncOk; b++) {
            uint32_t currentTestBaud = testBauds[b];
            printf("[ESP8266] Probing AT at %lu baud (%s) [RxTotal: %lu]...\r\n", currentTestBaud, isSwapped ? "swapped" : "std", g_ESP_RxByteCount);
            SetUARTBaudAndSwap(currentTestBaud, isSwapped);

            for (int retry = 0; retry < 5; retry++) {
                char resp[128] = {0};
                if (ESP8266_SendCommandResponse("AT", resp, sizeof(resp), 800)) {
                    syncOk = true;
                    activeBaud = currentTestBaud;
                    activeSwap = isSwapped;
                    printf("[ESP8266] Sync OK at %lu baud (%s)! Resp: %s\r\n", currentTestBaud, isSwapped ? "swapped" : "std", resp);
                    break;
                } else if (strstr(resp, "busy") != NULL) {
                    printf("[ESP8266] Module reported 'busy' at %lu baud! Waiting for it to settle...\r\n", currentTestBaud);
                    osDelay(1000);
                    ESP8266_ClearRxBuffer();
                    if (ESP8266_SendCommandResponse("AT", resp, sizeof(resp), 1500)) {
                        syncOk = true;
                        activeBaud = currentTestBaud;
                        activeSwap = isSwapped;
                        printf("[ESP8266] Sync OK at %lu baud (%s) after wait! Resp: %s\r\n", currentTestBaud, isSwapped ? "swapped" : "std", resp);
                        break;
                    }
                } else if (strlen(resp) > 0) {
                    printf("[ESP8266] Rx at %lu baud: '%s'\r\n", currentTestBaud, resp);
                }
                osDelay(200);
            }
        }
    }

    if (!syncOk) {
        printf("[ESP8266] ERROR: Module not responding! Check jumper headers on pins 0 & 1 (RB-Mfk-14).\r\n");
        g_CurrentStatus = ESP8266_STATUS_INIT_FAILED;
        return false;
    }

    // Start every boot from a known module state.
    //
    // AT+RST abandons a partial AT+CIPSEND payload. Without it, a module left
    // mid-transfer keeps waiting for the rest of that payload and treats every
    // following AT command as payload bytes, so it never answers again - which is
    // why a wedged module used to need a power cycle rather than a reset. It also
    // frees any TCP link slots leaked by earlier transfers (the module allows 5,
    // and they survive an STM32 reset because this init never reset the module).
    //
    // AT+UART_CUR is current-session only, so the module comes back at its stored
    // default baud: reconfigure USART6 to match and verify before going further.
    printf("[ESP8266] Resetting module to clear stale links...\r\n");
    ESP8266_SendCommand("AT+RST", "ready", 5000);
    osDelay(800);

    activeBaud = 115200;
    SetUARTBaudAndSwap(activeBaud, activeSwap);
    osDelay(100);

    bool resynced = false;
    for (int t = 0; t < 5 && !resynced; t++) {
        char r[64] = {0};
        resynced = ESP8266_SendCommandResponse("AT", r, sizeof(r), 800);
        if (!resynced) osDelay(250);
    }
    if (!resynced) {
        // The stored default is not necessarily 115200 (only AT+UART_DEF changes
        // it, but be defensive): look for whatever the module actually came back on.
        static const uint32_t postResetBauds[] = {9600, 57600, 74880, 115200};
        for (int b = 0; b < 4 && !resynced; b++) {
            SetUARTBaudAndSwap(postResetBauds[b], activeSwap);
            char r[64] = {0};
            if (ESP8266_SendCommandResponse("AT", r, sizeof(r), 800)) {
                activeBaud = postResetBauds[b];
                resynced = true;
            }
        }
    }
    if (!resynced) {
        printf("[ESP8266] ERROR: module did not answer after AT+RST\r\n");
        g_CurrentStatus = ESP8266_STATUS_INIT_FAILED;
        return false;
    }
    printf("[ESP8266] Module reset OK, responding at %lu baud\r\n", (unsigned long)activeBaud);

    if (activeBaud != 115200) {
        printf("[ESP8266] Switching module baud to 115200...\r\n");
        ESP8266_SendCommand("AT+UART_CUR=115200,8,1,0,0", "OK", 1000);
        SetUARTBaudAndSwap(115200, activeSwap);
        osDelay(100);
    }

    // Raise the link speed, then apply echo/station/multiple-connection settings.
    // ApplySessionSettings() is shared with runtime recovery, so the two paths
    // cannot drift apart.
    ApplySessionSettings();

    printf("[ESP8266] AT Communication OK\r\n");
    char gmr[256] = {0};
    if (ESP8266_SendCommandResponse("AT+GMR", gmr, sizeof(gmr), 1000)) {
        printf("[ESP8266 FW]\r\n%s\r\n", gmr);
    }

    g_CurrentStatus = ESP8266_STATUS_DISCONNECTED;
    return true;
}

bool ESP8266_NeedsRecovery(void) {
    return s_atDesync;
}

void ESP8266_ClearRecovery(void) {
    s_atDesync = false;
}

// Runtime recovery. A module left part-way through a CIPSEND payload keeps waiting
// for the missing bytes and treats every following AT command as payload, so it
// never answers again; only a module reset abandons that payload. This performs the
// same reset-and-reinitialise sequence as boot, so a desync costs a couple of
// seconds instead of leaving the device dead until it is power-cycled.
// On success the caller must restart the TCP server: AT+RST drops it.
bool ESP8266_ResetAndReinit(void) {
    printf("[ESP8266] Recovering: AT+RST to abandon a partial payload\r\n");
    s_atDesync = false;

    ESP8266_SendCommand("AT+RST", "ready", 5000);
    osDelay(800);

    SetUARTBaudAndSwap(115200, s_linkSwapped);
    osDelay(100);

    // AT+UART_CUR does not persist, so the module returns at its stored default.
    bool ok = false;
    static const uint32_t postResetBauds[] = {115200, 9600, 57600, 74880};
    for (int b = 0; b < 4 && !ok; b++) {
        if (b > 0) SetUARTBaudAndSwap(postResetBauds[b], s_linkSwapped);
        for (int t = 0; t < 3 && !ok; t++) {
            char r[64] = {0};
            ok = ESP8266_SendCommandResponse("AT", r, sizeof(r), 800);
            if (!ok) osDelay(200);
        }
    }
    if (!ok) {
        printf("[ESP8266] Recovery failed: module silent after reset\r\n");
        return false;
    }

    ApplySessionSettings();

    // AT+RST re-associates from the stored credentials, but that takes a few
    // seconds. Waiting for an address here is what stops the recovery loop from
    // declaring success and then immediately failing the next send.
    char ip[32];
    if (!ESP8266_GetIP(ip, sizeof(ip))) {
        printf("[ESP8266] Recovery: no IP after reset, falling back to reconnect\r\n");
        return false;
    }

    printf("[ESP8266] Recovery complete, link at %lu baud, IP %s\r\n",
           (unsigned long)s_linkBaud, ip);
    return true;
}

ESP8266_Status ESP8266_GetStatus(void) {
    return g_CurrentStatus;
}

const char* ESP8266_GetStatusString(void) {
    switch (g_CurrentStatus) {
        case ESP8266_STATUS_UNINITIALIZED: return "Uninitialized";
        case ESP8266_STATUS_INIT_FAILED:   return "Init Failed";
        case ESP8266_STATUS_DISCONNECTED:  return "Offline";
        case ESP8266_STATUS_CONNECTING:    return "Connecting...";
        case ESP8266_STATUS_CONNECTED:     return "Connected";
        case ESP8266_STATUS_GOT_IP:        return g_CurrentIP;
        case ESP8266_STATUS_SERVER_RUNNING:return g_CurrentIP;
        default:                           return "Unknown";
    }
}
