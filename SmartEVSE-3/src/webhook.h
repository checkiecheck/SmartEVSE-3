/*
;    Project: Smart EVSE v3
;
;    webhook.h - ESP32 interface of the post-session webhook push API
;
;    See docs/webhook.md for the full design.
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

#ifndef __EVSE_WEBHOOK
#define __EVSE_WEBHOOK

#include <stdint.h>
#include <stddef.h>
#include "webhook_core.h"

// Safe default: webhook disabled
#define WEBHOOK_ENABLED_DEFAULT 0

// Configuration (persisted in NVS namespace "settings", see read_settings()/write_settings()).
// WebhookUrl is the BASE URL of the partner API (e.g. https://api.example.com);
// the token and session endpoints are appended by webhook.cpp.
extern uint8_t WebhookEnabled;                                // 0 = disabled (default), 1 = enabled
extern char WebhookUrl[WEBHOOK_URL_MAX + 1];                  // partner API base URL (http:// or https://)
extern char WebhookClientId[WEBHOOK_CLIENT_ID_MAX + 1];       // OAuth2 client_id
extern char WebhookClientSecret[WEBHOOK_CLIENT_SECRET_MAX + 1]; // OAuth2 client_secret (server-to-server only)
extern char WebhookCustomerRef[WEBHOOK_REF_MAX + 1];          // partner_customer_ref: customer this charger belongs to
extern char WebhookChargerId[WEBHOOK_REF_MAX + 1];            // external_charger_id (empty = SE-<EVSE serial>)

// Call once from setup(), after LittleFS.begin()
extern void webhookInit(void);

// Call from loop() (the non time-critical 1 s section).
// Tracks the plug-to-plug session, queues completed sessions and wakes the
// sender task. Never blocks the load balancing loops (Timer10ms/Timer1S).
extern void webhookService(void);

// Number of queued (undelivered) sessions, for the web UI
extern size_t webhookQueued(void);

// Drop all queued sessions and remove the queue file (used by /erasesettings)
extern void webhookResetQueue(void);

#endif
