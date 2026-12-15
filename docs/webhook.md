# Webhook push API (partner sessie-push)

De SmartEVSE-3 kan afgeronde laadsessies automatisch pushen naar een partner API.
De feature staat standaard **uit** (`webhook_enabled`, default 0) en wordt via de
webinterface geconfigureerd. Dit document beschrijft de flow, de instellingen en
het gedrag bij fouten.

## Waarom deze feature

Handmatig uitlezen of polingen zijn niet nodig: de EVSE weet zelf wanneer een
laadsessie compleet is (plug eruit). Omdat het patroon van OCPP in de firmware
al bestaat (transacties met meterStart/meterStop, gestart/gestopt rond de
connect-status van de pilot), volgt de webhook-implementatie datzelfde patroon:

- Sessiegrens: plug-to-plug. De sessie start bij het insteken (pilot wordt
  actief) en eindigt bij het uithalen (pilot = 12 V / niet verbonden).
  Tussenliggende pauzes (zonnepauzes, vertraagde start, B1/PAUSE) splitten de
  sessie niet.
- meterStart/meterStop: `EVMeter.Import_active_energy` in Wh, precies zoals de
  firmware dat ook voor OCPP-transacties gebruikt.
- Tijden: epoch-seconden, alleen gesynchroniseerd via NTP (`LocalTimeSet`),
  geformatteerd als ISO 8601 UTC in de payload.

## Authenticatie: OAuth2 client credentials

De partner API gebruikt een OAuth2-flow, geen statisch bearer-token:

```
POST {webhook_url}/api/partner/v1/token
Content-Type: application/json

{"grant_type":"client_credentials","client_id":"...","client_secret":"..."}
```

Antwoord: `{"access_token":"...","token_type":"Bearer","expires_in":3600,...}`.

De EVSE cachet het token in RAM (niet persistent), haalt 60 s voor het einde van
de geldigheid een nieuw token en vernieuwt ook na een 401/403. Na een herstart
wordt dus altijd opnieuw geauthenticeerd. Het client secret wordt uitsluitend
server-to-server gebruikt: alleen de EVSE praat direct met de token-endpoint.

## Sessies pushen

```
POST {webhook_url}/api/partner/v1/sessions:batchPush
Authorization: Bearer <token>
Content-Type: application/json
Idempotency-Key: <session_id>
X-Request-ID: <session_id>

{
  "idempotency_key": "<session_id>",
  "request_id": "<session_id>",
  "sessions": [{
    "partner_customer_ref": "<partner_customer_ref>",
    "external_charger_id": "<external_charger_id>",
    "external_session_id": "<session_id>",
    "session_start": "2026-05-01T08:00:00Z",
    "session_end": "2026-05-01T10:30:00Z",
    "kwh": 18.420,
    "meter_start_wh": 10000,
    "meter_end_wh": 28420
  }]
}
```

- `session_id` heeft de vorm `SE-<EVSE-serienummer>-<start_time>-<counter>` en
  is stabiel over alle retry-pogingen heen. Daardoor kan de ontvangende API
  duplicaten dedupliceren (idempotency_key = request_id = session_id).
- `kwh` is het meterdelta in kWh (meterStop - meterStart), met 3 decimalen.
- `external_charger_id` is configureerbaar; leeg betekent fallback op
  `SE-<EVSE-serienummer>`.
- Sessies met 0 kWh (meterStop <= meterStart) worden niet gepusht.

**Succes = HTTP 202** (batch geaccepteerd). 200/201/409 worden ook als succes
geclassificeerd (409 = sessie bestaat al bij de ontvanger).

## Instellingen (web UI / settings API)

| Instelling | Max | Betekenis |
| --- | --- | --- |
| `webhook_enabled` | 0/1 | feature aan/uit, default 0 (uit) |
| `webhook_url` | 192 | base URL van de partner API, bijv. `https://api.example.com` |
| `webhook_client_id` | 96 | OAuth2 client_id |
| `webhook_client_secret` | 128 | OAuth2 client_secret (niet uitleesbaar; alleen "set"-status) |
| `webhook_customer_ref` | 64 | `partner_customer_ref`: de klant waar deze lader bij hoort |
| `webhook_charger_id` | 64 | `external_charger_id`; leeg = `SE-<EVSE-serienummer>` |

In de webinterface vult een leeg secret-veld "unchanged" in: het bestaande
secret blijft dan staan. De statuspagina toont `secret_set` (true/false) in plaats
van het secret zelf.

## Foutafhandeling en persistentie

- Elke afgeronde sessie wordt direct weggeschreven naar LittleFS
  (`/webhook_queue.txt`, max 10 sessies). Bij een volle queue valt de oudste
  sessie weg. De queue overleeft reboot, WiFi-uitval en stroomuitval.
- HTTP 200/201/202/409: record verwijderd uit de queue.
- 401/403: cached token laten vallen, eenmalig opnieuw authenticeren en
  opnieuw proberen. Blijft het fout, dan geldt de backoff hieronder.
- 5xx/timeout/connectiefout: record blijft in de queue, exponentiele backoff
  (30 s, 60 s, 120 s, ... max 1 uur), met dezelfde `session_id`.
- Andere 4xx (400, 404, ...): permanent, record wordt verwijderd.
- `/erasesettings` leegt ook de webhook-queue.

De HTTP-verwerking draait in een eigen FreeRTOS-taak, buiten de
tijd-kritische lussen (Timer10ms/Timer1S): de laadregeling merkt er niets van.

## Tests

De portable core (`src/webhook_core.*`) heeft geen Arduino-afhankelijkheden en
is unit-getest in de PlatformIO `native`-omgeving (`test/test_webhook/`, Unity).
De GitHub Actions workflow `.github/workflows/pio-test.yaml` draait deze tests
plus een ESP32 release-build met geheugenbudget-check op elke push.
