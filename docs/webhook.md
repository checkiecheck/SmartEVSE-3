# Webhook push API

The SmartEVSE-3 firmware can push one HTTP POST to your own API endpoint for
every **completed charging session**. The feature is **disabled by default**.

## Configuration

| Setting | Key (`/settings` API) | NVS key | Default |
|---|---|---|---|
| Enable/disable | `webhook_enabled` (0/1) | `WebhookEnabled` | `0` (disabled) |
| Endpoint URL | `webhook_url` (http:// or https://) | `WebhookUrl` | empty |
| Bearer token | `webhook_token` (optional) | `WebhookToken` | empty |

Configured via the web UI (Settings page, *Webhook* section) or the REST API:

```sh
curl -X POST "http://smartevse-xxxx.lan/settings?webhook_update=1&webhook_enabled=1&webhook_url=https://example.com/api/chargingsession&webhook_token=secret"
```

An empty `webhook_token` in the web UI leaves the stored token unchanged; send
`webhook_token=` (empty) via curl to clear it.

## Session boundary (plug-to-plug)

* Registration **starts at plug-in**: `meterStart` + `start_time` are captured
  when the control pilot leaves 12 V (State A -> B).
* The session **ends at unplug**: `meterStop` + `end_time` are captured when the
  plug is removed from the vehicle (back to State A).
* **Intermediate pauses do not split the session.** Solar charging interruptions,
  deferred/delayed start, PAUSE/OFF access states and B1 stops all keep the EV
  connected, so they are part of the same session. This matches the OCPP
  transaction semantics already used by the firmware (MicroOcpp
  `setMeterStart()` / `setMeterStop()` on `EVMeter.Import_active_energy`).

## 0 kWh filter

Sessions in which no energy was delivered (`meterStop <= meterStart`) are
ignored and never queued or pushed. Without a configured EV meter the
`Import_active_energy` stays 0, so no sessions are pushed either.

## Payload

The payload schema is isolated in a single function,
`buildWebhookPayload()` in `src/webhook_core.cpp`. Adapt that one function when
your API spec requires a different schema.

```json
{
  "session_id": "SE-123456-1700000000-1",
  "evse_serial": "123456",
  "meterStart": 1000,
  "meterStop": 2500,
  "energy_wh": 1500,
  "start_time": 1700000000,
  "end_time": 1700003600,
  "duration_s": 3600
}
```

* `session_id` is stable across retries (`<prefix>-<start_time>-<counter>`),
  so the receiving API can deduplicate.
* `meterStart`/`meterStop` follow OCPP camelCase and are expressed in **Wh**
  (the firmware's `EVMeter.Import_active_energy`, the same source OCPP uses).
* `start_time`/`end_time` are epoch seconds.

The POST is sent with `Content-Type: application/json` and, when a token is
configured, `Authorization: Bearer <token>`.

## Delivery guarantees

* Completed sessions are written to **LittleFS** (`/webhook_queue.txt`)
  immediately, so they survive a reboot or network outage (ring buffer with a
  capacity of 10; when full the oldest record is dropped).
* A record is removed from the queue after an HTTP **200, 201 or 409** response.
  409 counts as delivered because it usually means "session already exists".
* On **5xx, timeout or connection failure** the record stays queued and is
  retried with **exponential backoff** (30 s, 60 s, 120 s, ... capped at 1 h),
  with the **same `session_id`**.
* Other 4xx errors (400, 401, 404) are permanent client errors: the record is
  dropped instead of retried endlessly.
* The HTTP POST runs in its own FreeRTOS task (`WebhookTx`); session tracking
  runs in the non time-critical 1 Hz section of `loop()`. The time-critical
  load balancing loops (Timer10ms/Timer1S) are never blocked.
* `/erasesettings` also clears the pending webhook queue.

## Tests

```sh
pio test -d SmartEVSE-3 -e native -v
```

The PlatformIO `native` environment compiles `src/webhook_core.cpp` on the host
and runs the Unity tests in `test/webhook/` against a mock HTTP server
(POSIX sockets). Covered scenarios:

1. Regular plug-to-plug session including intermediate pauses (yields 1 session)
2. 0 kWh session on plug/unplug without charging (ignored)
3. Queue persistence across a simulated restart; full ring buffer drops the oldest
4. HTTP 200/201/409 (dequeue) vs. 5xx/timeout (backoff retry with identical `session_id`)
5. Safe defaults (`disabled`) and the isolated payload contract

GitHub Actions runs these tests plus a release build with a memory budget check
on every push/PR (`.github/workflows/pio-test.yaml`).
