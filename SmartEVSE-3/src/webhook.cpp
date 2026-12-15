/*
;    Project: Smart EVSE v3
;
;    webhook.cpp - ESP32 glue of the post-session webhook push API
;
;    Design (see docs/webhook.md):
;      - Session tracking runs in loop() (non time-critical), NEVER in the
;        Timer10ms/Timer1S load balancing loops.
;      - Completed sessions are persisted to LittleFS (/webhook_queue.txt)
;        immediately, so they survive a reboot or network outage.
;      - HTTP delivery runs in its own FreeRTOS task (webhookTask), so the
;        blocking HTTPClient calls cannot stall the firmware.
;      - A record is removed from the queue after HTTP 200/201/409.
;        On 5xx/timeout it stays queued with exponential backoff and the
;        same session_id, so the receiving API can deduplicate.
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
char WebhookToken[WEBHOOK_TOKEN_MAX + 1] = "";

#define WEBHOOK_QUEUE_FILE      "/webhook_queue.txt"
#define WEBHOOK_HTTP_TIMEOUT_MS 5000
#define WEBHOOK_TASK_STACK     4096

static WebhookCore webhook;
static SemaphoreHandle_t webhookMutex = NULL;   // protects the core + queue file
static SemaphoreHandle_t webhookWake = NULL;    // wakes the sender task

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

// ---- HTTP delivery (own task, never blocks the load balancing loops) --------

static int webhookHttpPost(const char *payload) {
    HTTPClient http;
    if (!http.begin(WebhookUrl)) return -1;
    http.setTimeout(WEBHOOK_HTTP_TIMEOUT_MS);
    http.addHeader("Content-Type", "application/json");
    if (WebhookToken[0]) {
        static char auth[WEBHOOK_TOKEN_MAX + 8];  // "Bearer " + token, reused across calls
        snprintf(auth, sizeof(auth), "Bearer %s", WebhookToken);
        http.addHeader("Authorization", auth);
    }
    int code = http.POST((uint8_t *)payload, strlen(payload));
    http.end();
    return code;
}

static void webhookTask(void *parameter) {
    (void)parameter;
    for (;;) {
        // Sleep until there is work, or 1 s passes so backoff deadlines are honoured
        xSemaphoreTake(webhookWake, pdMS_TO_TICKS(1000));

        for (;;) {
            if (!WebhookEnabled || !WebhookUrl[0]) break;

            uint32_t now = (uint32_t)time(NULL);
            WebhookSession s;
            bool due;
            if (xSemaphoreTake(webhookMutex, pdMS_TO_TICKS(100)) != pdTRUE) break;
            due = webhook.peekDue(now, &s);
            xSemaphoreGive(webhookMutex);
            if (!due) break;

            char serial[16];
            snprintf(serial, sizeof(serial), "%u", (unsigned)serialnr);

            static char payload[512];
            size_t need = buildWebhookPayload(NULL, 0, &s, serial);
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
            buildWebhookPayload(payload, sizeof(payload), &s, serial);

            int code = webhookHttpPost(payload);

            if (xSemaphoreTake(webhookMutex, portMAX_DELAY) != pdTRUE) break;
            WebhookResult result = webhook_classify_response(code);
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
