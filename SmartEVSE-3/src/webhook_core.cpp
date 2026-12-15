/*
;    Project: Smart EVSE v3
;
;    webhook_core.cpp - portable core of the post-session webhook push API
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

#include <stdio.h>
#include <time.h>
#include "webhook_core.h"

void WebhookCore::reset(void) {
    count_ = 0;
    active_ = false;
    was_connected_ = false;
    session_meter_start_ = 0;
    session_start_time_ = 0;
    id_counter_ = 0;
    memset(queue_, 0, sizeof(queue_));
    memset(id_prefix_, 0, sizeof(id_prefix_));
}

bool WebhookCore::feed(bool ev_connected, int32_t meter_wh, uint32_t now_epoch) {
    bool enqueued = false;

    if (ev_connected && !was_connected_) {
        // Vehicle plugged in: start of a new plug-to-plug session.
        // Registers meterStart and start_time; the session is only completed
        // when the plug is removed again (see below).
        active_ = true;
        session_meter_start_ = meter_wh;
        session_start_time_ = now_epoch;
    } else if (!ev_connected && was_connected_) {
        // Plug removed from the vehicle (Unplug): complete the session.
        // Intermediate pauses never changed ev_connected, so they were part
        // of this same session and did NOT split it.
        if (active_) {
            WebhookSession s;
            memset(&s, 0, sizeof(s));
            s.meter_start_wh = session_meter_start_;
            s.meter_stop_wh  = meter_wh;
            s.start_time     = session_start_time_;
            s.end_time       = now_epoch;
            s.attempts       = 0;
            s.next_retry     = 0;
            id_counter_++;
            snprintf(s.session_id, sizeof(s.session_id), "%s-%lu-%lu",
                     id_prefix_, (unsigned long)s.start_time, (unsigned long)id_counter_);

            // 0 kWh filter: ignore sessions where no energy was delivered
            if (s.meter_stop_wh > s.meter_start_wh) {
                enqueue(s);
                enqueued = true;
            }
            active_ = false;
        }
    }

    was_connected_ = ev_connected;
    return enqueued;
}

bool WebhookCore::enqueue(const WebhookSession &session) {
    if (count_ >= WEBHOOK_QUEUE_MAX) {
        // Queue full: drop the OLDEST record to make room for the newest one.
        memmove(&queue_[0], &queue_[1], sizeof(WebhookSession) * (WEBHOOK_QUEUE_MAX - 1));
        count_ = WEBHOOK_QUEUE_MAX - 1;
    }
    queue_[count_++] = session;
    return true;
}

bool WebhookCore::peekDue(uint32_t now_epoch, WebhookSession *out) const {
    if (count_ == 0) return false;
    if (queue_[0].next_retry > now_epoch) return false;
    if (out) *out = queue_[0];
    return true;
}

void WebhookCore::ack(uint32_t /*now_epoch*/) {
    // Delivered (HTTP 200/201/202/409): remove the record from the queue.
    drop();
}

void WebhookCore::drop(void) {
    if (count_ == 0) return;
    memmove(&queue_[0], &queue_[1], sizeof(WebhookSession) * (count_ - 1));
    count_--;
}

void WebhookCore::nack(uint32_t now_epoch) {
    if (count_ == 0) return;
    // Temporary failure (401/403/5xx/timeout): retry with exponential backoff,
    // keeping the SAME session_id so the receiver can deduplicate.
    queue_[0].attempts++;
    queue_[0].next_retry = now_epoch + webhook_backoff_seconds(queue_[0].attempts);
}

void WebhookCore::clear(void) {
    count_ = 0;
    memset(queue_, 0, sizeof(queue_));
}

size_t WebhookCore::serialize(char *buf, size_t buf_len) const {
    // Line format (one record per line, pipe separated):
    //   WQ1 <id_counter>
    //   <session_id>|<meter_start_wh>|<meter_stop_wh>|<start_time>|<end_time>|<attempts>|<next_retry>
    size_t need = 0;
    need += (size_t)snprintf(NULL, 0, "WQ1 %lu\n", (unsigned long)id_counter_);
    for (size_t i = 0; i < count_; i++) {
        const WebhookSession &s = queue_[i];
        need += (size_t)snprintf(NULL, 0, "%s|%ld|%ld|%lu|%lu|%u|%lu\n",
                           s.session_id,
                           (long)s.meter_start_wh, (long)s.meter_stop_wh,
                           (unsigned long)s.start_time, (unsigned long)s.end_time,
                           (unsigned)s.attempts, (unsigned long)s.next_retry);
    }
    need += 1;   // terminating NUL

    if (!buf || buf_len < need) return need;

    char *p = buf;
    p += sprintf(p, "WQ1 %lu\n", (unsigned long)id_counter_);
    for (size_t i = 0; i < count_; i++) {
        const WebhookSession &s = queue_[i];
        p += sprintf(p, "%s|%ld|%ld|%lu|%lu|%u|%lu\n",
                   s.session_id,
                   (long)s.meter_start_wh, (long)s.meter_stop_wh,
                   (unsigned long)s.start_time, (unsigned long)s.end_time,
                   (unsigned)s.attempts, (unsigned long)s.next_retry);
    }
    *p = '\0';
    return (size_t)(p - buf);
}

size_t WebhookCore::deserialize(const char *buf) {
    reset();
    if (!buf) return 0;

    unsigned long counter = 0;
    if (sscanf(buf, "WQ1 %lu", &counter) == 1) {
        id_counter_ = (uint32_t)counter;
    } else {
        return 0;   // not a webhook queue file
    }

    const char *nl = strchr(buf, '\n');
    while (nl != NULL) {
        const char *line = nl + 1;
        nl = strchr(line, '\n');
        size_t len = (nl != NULL) ? (size_t)(nl - line) : strlen(line);
        if (len == 0) break;
        if (len > 200) break;   // corrupt line, stop

        char linebuf[224];
        if (len >= sizeof(linebuf)) len = sizeof(linebuf) - 1;
        memcpy(linebuf, line, len);
        linebuf[len] = '\0';

        char id[WEBHOOK_ID_MAX];
        long ms, me;
        unsigned long t0, t1, nr;
        unsigned att;
        if (sscanf(linebuf, "%47[^|]|%ld|%ld|%lu|%lu|%u|%lu",
                   id, &ms, &me, &t0, &t1, &att, &nr) == 7) {
            WebhookSession s;
            memset(&s, 0, sizeof(s));
            strncpy(s.session_id, id, sizeof(s.session_id) - 1);
            s.meter_start_wh = (int32_t)ms;
            s.meter_stop_wh  = (int32_t)me;
            s.start_time     = (uint32_t)t0;
            s.end_time       = (uint32_t)t1;
            s.attempts       = (uint8_t)att;
            s.next_retry     = (uint32_t)nr;
            enqueue(s);
        }
    }
    return count_;
}

WebhookResult webhook_classify_response(int http_code) {
    // 200/201/202: delivered. 409: the receiver already has this
    // external_session_id, which also counts as delivered.
    if (http_code == 200 || http_code == 201 || http_code == 202 || http_code == 409) return WEBHOOK_RESULT_ACK;
    // 0 or negative: HTTPClient reports -1 for timeout/connection errors
    if (http_code <= 0 || http_code >= 500) return WEBHOOK_RESULT_RETRY;
    // 401/403: token expired or revoked: refresh the OAuth token and retry
    if (http_code == 401 || http_code == 403) return WEBHOOK_RESULT_RETRY;
    // Other client errors (400, 404, ...) are permanent: retrying will not help
    return WEBHOOK_RESULT_DROP;
}

uint32_t webhook_backoff_seconds(uint8_t attempts) {
    uint32_t delay = WEBHOOK_BACKOFF_BASE_S;
    for (uint8_t i = 1; i < attempts; i++) {
        if (delay > WEBHOOK_BACKOFF_MAX_S / 2) {
            delay = WEBHOOK_BACKOFF_MAX_S;
            break;
        }
        delay *= 2;
    }
    if (delay > WEBHOOK_BACKOFF_MAX_S) delay = WEBHOOK_BACKOFF_MAX_S;
    return delay;
}

size_t webhook_format_iso8601(char *buf, size_t buf_len, uint32_t epoch) {
    if (!buf || buf_len < 21) return 21;
    time_t t = (time_t)epoch;
    struct tm tmv;
    if (gmtime_r(&t, &tmv) == NULL) {
        buf[0] = '\0';
        return 0;
    }
    size_t n = strftime(buf, buf_len, "%Y-%m-%dT%H:%M:%SZ", &tmv);
    return n ? n : 0;
}

size_t buildWebhookPayload(char *buf, size_t buf_len, const WebhookSession *session, const WebhookPartnerCfg *partner) {
    // Isolated payload contract (see also docs/webhook.md):
    //   POST /api/partner/v1/sessions:batchPush
    //   {
    //     "idempotency_key": "<session_id>",       <- stable across retries
    //     "request_id": "<session_id>",
    //     "sessions": [{
    //       "partner_customer_ref": "<cfg>",       <- configured customer of this charger
    //       "external_charger_id": "<cfg>",        <- configured charger identity
    //       "external_session_id": "<session_id>",
    //       "session_start": "2026-05-01T08:00:00Z",<- ISO 8601 UTC
    //       "session_end":   "2026-05-01T10:30:00Z",
    //       "kwh": 18.42,                          <- meter delta in kWh
    //       "meter_start_wh": 10000,               <- EVMeter.Import_active_energy (Wh)
    //       "meter_end_wh": 28420
    //     }]
    //   }
    if (!session) return 0;

    char start_iso[24], end_iso[24];
    if (webhook_format_iso8601(start_iso, sizeof(start_iso), session->start_time) == 0) return 0;
    if (webhook_format_iso8601(end_iso, sizeof(end_iso), session->end_time) == 0) return 0;

    const char *customer_ref = partner ? partner->partner_customer_ref : "";
    const char *charger_id  = partner ? partner->external_charger_id : "";

    double kwh = (double)(session->meter_stop_wh - session->meter_start_wh) / 1000.0;

    char body[640];
    int n = snprintf(body, sizeof(body),
        "{"
        "\"idempotency_key\":\"%s\","
        "\"request_id\":\"%s\","
        "\"sessions\":[{"
        "\"partner_customer_ref\":\"%s\","
        "\"external_charger_id\":\"%s\","
        "\"external_session_id\":\"%s\","
        "\"session_start\":\"%s\","
        "\"session_end\":\"%s\","
        "\"kwh\":%.3f,"
        "\"meter_start_wh\":%ld,"
        "\"meter_end_wh\":%ld"
        "}]}",
        session->session_id, session->session_id,
        customer_ref, charger_id, session->session_id,
        start_iso, end_iso, kwh,
        (long)session->meter_start_wh, (long)session->meter_stop_wh);

    if (n < 0 || n >= (int)sizeof(body)) return 0;   // truncated: schema grew beyond the buffer
    size_t need = (size_t)n;
    if (!buf || buf_len <= need) return need + 1;    // caller must retry with a larger buffer
    memcpy(buf, body, need + 1);
    return need;
}

size_t buildWebhookTokenRequest(char *buf, size_t buf_len, const char *client_id, const char *client_secret) {
    // Isolated OAuth2 client_credentials request contract:
    //   POST /api/partner/v1/token
    //   {"grant_type":"client_credentials","client_id":"...","client_secret":"..."}
    char body[512];
    int n = snprintf(body, sizeof(body),
        "{\"grant_type\":\"client_credentials\",\"client_id\":\"%s\",\"client_secret\":\"%s\"}",
        client_id ? client_id : "", client_secret ? client_secret : "");
    if (n < 0 || n >= (int)sizeof(body)) return 0;
    size_t need = (size_t)n;
    if (!buf || buf_len <= need) return need + 1;
    memcpy(buf, body, need + 1);
    return need;
}
