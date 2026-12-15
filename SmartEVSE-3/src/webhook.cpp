/*
;    Project: Smart EVSE v3
;
;    webhook.cpp - ESP32 glue of the post-session webhook push API
;    Design (see docs/webhook.md):
;      - Session tracking runs in loop() (non time-critical), NEVER in the
;        Timer10ms/Timer1S load balancing loops.
;      - Completed sessions are persisted to LittleFS (/webhook_queue.txt)
;        immediately, so they survive a reboot or network outage.
;      - HTTP delivery runs in its own FreeRTOS task (webhookTask), so the
;        blocking HTTPClient calls cannot stall the firmware.
;      - The partner API uses an OAuth2 client_credentials flow: the client
;        secret is only ever used server-to-server from this device.
;        A record is removed from the queue after HTTP 200/201/202/409.
;        On 401/403/5xx/timeout it stays queued with exponential backoff and
;        the SAME session_id, so the receiving API can deduplicate.
;
;    Permission is hereby granted, free of charge, to any person obtaining a copy
;    of this software and associated documentation files (the "Software"), to deal
;    in the Software without restriction, including without limitation the rights
;    to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
;    copies of the Software, and to permit persons to whom the Software is
;    furnished to do so, subject to the following conditions:
;
;    The above copyright notice and this permission notice shall be included in
;    all copies or substantial portions of the Software.
;
;    THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
;    IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
;    FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
;    AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
;    LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
;    OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
;    THE SOFTWARE.
 */

#include <Arduino.h>
#include <HTTPClient.h>
#include <LittleFS.h>
#include <time.h>
#include <stdio.h>
#include <string.h>

#include "debug.h"
#include "main.h"        // PILOT_12V (pilot == PILOT_12V -> vehicle not connected)
#include "meter.h"       // EVMeter
#include "webhook.h"

// Provided by the rest of the firmware
extern uint8_t pilot;                   // sampled CP voltage (PILOT_12V = not connected)
extern bool LocalTimeSet;              // true once NTP has synced the clock
extern uint32_t serialnr;              // ESP32 serial number

uint8_t WebhookEnabled = WEBHOOK_ENABLED_DEFAULT;
char WebhookUrl[WEBHOOK_URL_MAX + 1] = "";
char WebhookClientId[WEBHOOK_CLIENT_ID_MAX + 1] = "";
char WebhookClientSecret[WEBHOOK_CLIENT_SECRET_MAX + 1] = "";
char WebhookCustomerRef[WEBHOOK_REF_MAX + 1] = "";
char WebhookChargerId[WEBHOOK_REF_MAX + 1] = "";

#define WEBHOOK_QUEUE_FILE      "/webhook_queue.txt"
#define WEBHOOK_HTTP_TIMEOUT_MS 5000
#define WEBHOOK_TASK_STACK     4096

// Partner API endpoints (spec: see docs/webhook.md)
#define WEBHOOK_TOKEN_PATH      "/api/partner/v1/token"
#define WEBHOOK_PUSH_PATH       "/api/partner/v1/sessions:batchPush"

// OAuth token cache (RAM only: re-authenticated after every reboot)
#define WEBHOOK_TOKEN_MAX           512
#define WEBHOOK_TOKEN_REFRESH_S     60      // fetch a new token this many seconds before expiry

static WebhookCore webhook;
static SemaphoreHandle_t webhookMutex = NULL;   // protects the core + queue file
static SemaphoreHandle_t webhookWake = NULL;    // wakes the sender task

// Only accessed from the sender task, so no extra guard needed
static char webhookAccessToken[WEBHOOK_TOKEN_MAX];
static uint32_t webhookTokenExpiry = 0;         // epoch seconds at which the token expires

// ---- persistence ------------------------------------------------------------

// Must be called with webhookMutex held
static void webhookPersistLocked(void) {
    size_t need = webhook.serialize(NULL, 0);
    if (need == 0) {
        LittleFS.remove(WEBHOOK_QUEUE_FILE);
        return;
    }
    char *buf = (char *)malloc(need);
    if (!buf) return;                             // out of memory: keep the in-RAM queue, retry later
    size_t len = webhook.serialize(buf, need);
    File file = LittleFS.open(WEBHOOK_QUEUE_FILE, "w");
    if (file) {
        file.write((const uint8_t *)buf, len);
        file.close();
    }
    free(buf);
}

// Must be called with webhookMutex held
static void webhookLoadQueueLocked(void) {
    if (!LittleFS.exists(WEBHOOK_QUEUE_FILE)) return;
    File file = LittleFS.open(WEBHOOK_QUEUE_FILE, "r");
    if (!file) return;
    size_t len = file.size();
    char *buf = (char *)malloc(len + 1);
    if (buf) {
        file.read((uint8_t *)buf, len);
        buf[len] = '\0';
        size_t restored = webhook.deserialize(buf);
        if (restored) _LOG_A("Webhook: restored %u queued session(s) from storage\n", (unsigned)restored);
        free(buf);
    }
    file.close();
}

void webhookResetQueue(void) {
    if (!webhookMutex) {
        LittleFS.remove(WEBHOOK_QUEUE_FILE);
        return;
    }
    xSemaphoreTake(webhookMutex, portMAX_DELAY);
    webhook.clear();
    LittleFS.remove(WEBHOOK_QUEUE_FILE);
    xSemaphoreGive(webhookMutex);
}

// ---- HTTP -------------------------------------------------------------------

// POST a JSON payload. Returns the HTTP status code (0/negative for
// transport errors). When resp != NULL the (bounded) response body is copied
// into it. authToken/idempotencyKey are optional headers.
static int webhookHttpPost(const char *url, const char *payload, const char *authToken,
                            const char *idempotencyKey, char *resp, size_t resp_len) {
    HTTPClient http;
    if (!http.begin(url)) return -1;
    http.setTimeout(WEBHOOK_HTTP_TIMEOUT_MS);
    http.addHeader("Content-Type", "application/json");
    if (authToken && authToken[0]) {
        static char auth[WEBHOOK_TOKEN_MAX + 8];  // "Bearer " + token, reused across calls
        snprintf(auth, sizeof(auth), "Bearer %s", authToken);
        http.addHeader("Authorization", auth);
    }
    if (idempotencyKey && idempotencyKey[0]) {
        // Same value for both headers: a retry of the same session reuses the
        // same key so the receiver can deduplicate (see the batch push spec).
        http.addHeader("Idempotency-Key", idempotencyKey);
        http.addHeader("X-Request-ID", idempotencyKey);
    }
    int code = http.POST((uint8_t *)payload, strlen(payload));
    if (resp && resp_len) {
        resp[0] = '\0';
        if (code > 0) {
            String body = http.getString();
            size_t n = body.length();
            if (n >= resp_len) n = resp_len - 1;
            memcpy(resp, body.c_str(), n);
            resp[n] = '\0';
        }
    }
    http.end();
    return code;
}

// Extract "access_token" and "expires_in" from a token response body.
static bool webhookParseTokenResponse(const char *body, uint32_t *expires_in) {
    webhookAccessToken[0] = '\0';
    *expires_in = 0;

    const char *p = strstr(body, "\"access_token\"");
    if (!p) return false;
    p = strchr(p + strlen("\"access_token\""), '"');
    if (!p) return false;
    p++;
    const char *e = strchr(p, '"');
    if (!e || (size_t)(e - p) >= sizeof(webhookAccessToken)) return false;
    memcpy(webhookAccessToken, p, (size_t)(e - p));
    webhookAccessToken[e - p] = '\0';

    const char *x = strstr(body, "\"expires_in\"");
    if (x) {
        long v = strtol(strchr(x, ':') + 1, NULL, 10);
        if (v > 0) *expires_in = (uint32_t)v;
    }
    return webhookAccessToken[0] != '\0';
}

// Fetch a fresh OAuth2 client_credentials token (sender task only).
// On success the token is cached with its expiry; on failure it returns false
// and the delivery is retried later with backoff.
static bool webhookFetchToken(uint32_t now) {
    if (!WebhookUrl[0] || !WebhookClientId[0] || !WebhookClientSecret[0]) return false;

    char url[WEBHOOK_URL_MAX + 48];
    char body[512];
    char resp[768];
    int n = snprintf(url, sizeof(url), "%s%s", WebhookUrl, WEBHOOK_TOKEN_PATH);
    if (n <= 0 || n >= (int)sizeof(url)) return false;
    if (buildWebhookTokenRequest(body, sizeof(body), WebhookClientId, WebhookClientSecret) == 0) return false;

    int code = webhookHttpPost(url, body, NULL, NULL, resp, sizeof(resp));
    if (code != 200 && code != 201) {
        _LOG_A("Webhook: token request failed (HTTP %d)\n", code);
        return false;
    }

    uint32_t expires_in = 0;
    if (!webhookParseTokenResponse(resp, &expires_in)) {
        _LOG_A("Webhook: token response without access_token\n");
        return false;
    }
    if (expires_in == 0) expires_in = 3600;   // spec default
    webhookTokenExpiry = now + expires_in;
    _LOG_A("Webhook: OAuth token cached (valid for %u s)\n", (unsigned)expires_in);
    return true;
}

// True when the cached token is still usable, or can be made usable.
// Fetches a new token when the cache is empty or about to expire.
static bool webhookEnsureToken(uint32_t now) {
    if (webhookAccessToken[0] && now + WEBHOOK_TOKEN_REFRESH_S < webhookTokenExpiry) return true;
    return webhookFetchToken(now);
}

static void webhookDropToken(void) {
    webhookAccessToken[0] = '\0';
    webhookTokenExpiry = 0;
}

// ---- delivery (own task, never blocks the load balancing loops) -------------

static void webhookTask(void *parameter) {
    (void)parameter;
    for (;;) {
        // Sleep until there is work, or 1 s passes so backoff deadlines are honoured
        xSemaphoreTake(webhookWake, pdMS_TO_TICKS(1000));

        for (;;) {
            if (!WebhookEnabled || !WebhookUrl[0] || !WebhookClientId[0] || !WebhookClientSecret[0]) break;

            uint32_t now = (uint32_t)time(NULL);
            WebhookSession s;
            bool due;
            if (xSemaphoreTake(webhookMutex, pdMS_TO_TICKS(100)) != pdTRUE) break;
            due = webhook.peekDue(now, &s);
            xSemaphoreGive(webhookMutex);
            if (!due) break;

            // Partner identity from the configuration; external_charger_id
            // falls back to the EVSE serial when not configured.
            WebhookPartnerCfg pc;
            memset(&pc, 0, sizeof(pc));
            strncpy(pc.partner_customer_ref, WebhookCustomerRef, sizeof(pc.partner_customer_ref) - 1);
            if (WebhookChargerId[0]) {
                strncpy(pc.external_charger_id, WebhookChargerId, sizeof(pc.external_charger_id) - 1);
            } else {
                snprintf(pc.external_charger_id, sizeof(pc.external_charger_id), "SE-%u", (unsigned)serialnr);
            }

            static char payload[768];
            size_t need = buildWebhookPayload(NULL, 0, &s, &pc);
            if (need == 0 || need >= sizeof(payload)) {
                // Payload no longer fits: schema changed without raising the
                // buffer. Drop the record instead of entering an error loop.
                if (xSemaphoreTake(webhookMutex, portMAX_DELAY) == pdTRUE) {
                    webhook.drop();
                    webhookPersistLocked();
                    xSemaphoreGive(webhookMutex);
                }
                break;
            }
            buildWebhookPayload(payload, sizeof(payload), &s, &pc);

            char pushUrl[WEBHOOK_URL_MAX + 48];
            snprintf(pushUrl, sizeof(pushUrl), "%s%s", WebhookUrl, WEBHOOK_PUSH_PATH);

            // Delivery attempt. A 401/403 clears the cached OAuth token and
            // retries once with a fresh one; anything else is classified below.
            int code = 0;
            for (int attempt = 0; attempt < 2; attempt++) {
                if (!webhookEnsureToken(now)) {
                    code = -1;   // token endpoint unreachable: temporary failure
                    break;
                }
                code = webhookHttpPost(pushUrl, payload, webhookAccessToken, s.session_id, NULL, 0);
                if (code != 401 && code != 403) break;
                webhookDropToken();      // expired/revoked: one re-auth, then give up
            }

            WebhookResult result = webhook_classify_response(code);
            if (xSemaphoreTake(webhookMutex, portMAX_DELAY) != pdTRUE) break;
            switch (result) {
                case WEBHOOK_RESULT_ACK:
                    webhook.ack(now);
                    _LOG_A("Webhook: session %s delivered (HTTP %d)\n", s.session_id, code);
                    break;
                case WEBHOOK_RESULT_RETRY:
                    webhook.nack(now);
                    _LOG_A("Webhook: session %s failed (HTTP %d), will retry with backoff\n", s.session_id, code);
                    break;
                default:
                    webhook.drop();
                    _LOG_A("Webhook: session %s rejected (HTTP %d), dropped\n", s.session_id, code);
                    break;
            }
            webhookPersistLocked();
            xSemaphoreGive(webhookMutex);

            if (result != WEBHOOK_RESULT_ACK) break;   // respect the backoff window
        }
    }
}

// ---- session tracking (called from loop(), ~1 Hz) ---------------------------

void webhookService(void) {
    if (!webhookMutex) return;                     // not initialised (yet)

    // Only track sessions once the clock is synced, so start_time/end_time are
    // real epoch values (the same requirement OCPP transactions have).
    if (!LocalTimeSet) return;

    uint32_t now = (uint32_t)time(NULL);

    if (xSemaphoreTake(webhookMutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    // Same definition of "connected" as the web UI uses for car_connected
    bool ev_connected = (pilot != PILOT_12V);
    bool changed = webhook.feed(ev_connected, EVMeter.Import_active_energy, now);
    size_t pending = webhook.queued();
    if (changed) webhookPersistLocked();
    xSemaphoreGive(webhookMutex);

    if (changed) _LOG_A("Webhook: charging session completed and queued (%u queued)\n", (unsigned)pending);

    // Wake the sender task whenever there is work to do
    if (WebhookEnabled && WebhookUrl[0] && pending) xSemaphoreGive(webhookWake);
}

// ---- init -------------------------------------------------------------------

void webhookInit(void) {
    if (!webhookMutex) webhookMutex = xSemaphoreCreateMutex();
    if (!webhookWake) webhookWake = xSemaphoreCreateBinary();

    char prefix[24];
    snprintf(prefix, sizeof(prefix), "SE-%u", (unsigned)serialnr);

    xSemaphoreTake(webhookMutex, portMAX_DELAY);
    webhook.reset();
    webhook.set_id_prefix(prefix);
    webhookLoadQueueLocked();
    xSemaphoreGive(webhookMutex);

    xTaskCreate(webhookTask, "WebhookTx", WEBHOOK_TASK_STACK, NULL, 1, NULL);
    _LOG_A("Webhook: init (enabled=%u, queued=%u)\n", (unsigned)WebhookEnabled, (unsigned)webhookQueued());
}

size_t webhookQueued(void) {
    if (!webhookMutex) return 0;
    size_t n = 0;
    if (xSemaphoreTake(webhookMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        n = webhook.queued();
        xSemaphoreGive(webhookMutex);
    }
    return n;
}
