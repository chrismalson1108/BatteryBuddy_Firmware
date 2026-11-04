# WiFi uplink on a 16 MB DevKit - plan, contract and test plan

**Update 2026-11-03 (0.42.0): `batterybuddy_wifi16` is the only build.** Chris
retired the 4 MB build; every board going forward is a 16 MB
ESP32-WROOM-32E-N16 (IC2 on the V2.8 PCB). The `batterybuddy` env,
`partitions_ota.csv` and the `PUBLISH_WIFI16` variable are gone, and each merge
publishes to `stable-wifi16` unconditionally. The channel names stay, because the
app asks a board with CHR_WIFI for that channel. The text below keeps the
original 0.35.0 plan; where it describes two builds, this note wins. The bench
steps in section 9 are still the only measurement of heap, power and range.

Status 2026-10-22: **firmware 0.35.0 written and host-tested; nothing flashed.**
The cloud half is LIVE: migration `20261022120000_wifi_uplink.sql` pushed and
both edge functions deployed (probed: no-auth 401, unknown token 401, bad body
400, GET 405; the token function demands a user JWT). The app half is app PR
#65 (chrismalson1108/BatteryBuddy), shipped as a JS OTA.
Asked for by Chris on 2026-10-22: "take this V1 PCB and throw in a 16 MB flash
dev kit so it can connect to WiFi so that when there is no mobile app connection
and WiFi is set up, we can get live data if it's viable. Plan out everything
with the mobile app so we can set up WiFi with the mobile app."

## 1. What this is, and what it is not

**Is:** a board with a 16 MB module, running a separate `wifi16` build, posts
one live snapshot to Supabase over HTTPS, then switches the radio off:

- every 15 min while parked;
- every 60 s while the engine runs;
- soon after an engine stop, a crank, or the phone leaving.

The app shows the newest snapshot when it has no BLE link, and sets the WiFi
up over BLE from a new setup screen.

**Is not (yet):**

- **No full sync over WiFi.** Cranks, waveforms and log rows still reach the
  cloud only through the phone. The phone is still the transport of record.
  A board-side sync over WiFi is phase 2 (section 11): it needs the
  `SetDurableSeq` authority redesigned, because the board would then vouch for
  its own durability.
- **No OTA over WiFi.**
- **No NTP.** The board's clock trust model (Clock.cpp: "a phone synced this
  boot") is unchanged. The server's time comes back in each response and is
  only logged.

**The 4 MB boards were unaffected in 0.35.0** (that build was retired in 0.42.0,
see the note at the top). On Luke's car and the bench boards, the `batterybuddy`
env built the same sources with `BB_WIFI=0`. That build:

- has no radio code and no new characteristic;
- does not handle the WiFi opcodes;
- uses the same partition table;
- comes out at the same image size as 0.34.1, to within a few bytes (measured
  in section 8).

## 2. Hardware - Chris, before anything is flashed

1. **Module: ESP32-WROOM-32E-N16 on a DevKitC footprint (38 pins, two 19-pin
   rows). Not a WROVER.**
   - On WROVER modules, GPIO16 and GPIO17 drive the PSRAM. They are not
     brought out to the headers.
   - This board drives the status LED's red channel on GPIO16
     (`main.cpp` `PIN_LED_R`), so a WROVER loses red.
   - With a PSRAM build, driving GPIO16 would also fight the PSRAM chip-select.
   - The firmware does not support PSRAM. Pick a no-PSRAM N16.
2. **Check the 5 V rail first.**
   - `docs/HARDWARE_FINDINGS.md` section 1: the LM65625's PG pin collapses its
     strap, and the "5 V" rail can sit at 12 V. That rail feeds the DevKit's
     5V/VIN pin.
   - The DevKit's own 3.3 V LDO then drops 8.7 V. With BLE alone that is about
     0.3 W. With WiFi it is about 1 W on average and about 3 W during a TX
     burst (~350 mA). That will overheat a SOT-223 LDO in an engine bay.
   - **Probe `+5v1` and confirm ~5.0 V** before running the wifi16 build on
     the car.
3. **The first flash of the wifi16 build must be over USB.** The partition
   table and the bootloader's flash size cannot arrive by OTA:

   ```bash
   pio run -e batterybuddy_wifi16 -t erase    # new module: wipe it
   pio run -e batterybuddy_wifi16 -t upload
   ```

   After that, wifi16 updates can go over BLE like any other.
4. **The core dump moves.** On wifi16 the `coredump` partition is at 0x6F0000,
   not 0x3F0000:

   ```bash
   esptool.py --chip esp32 read_flash 0x6F0000 0x10000 coredump.bin
   ```

## 3. Firmware (this repo, branch `feat/wifi-uplink`)

### 3.1 Two builds from one tree (0.35.0-0.41.0; one build since 0.42.0)

| env | flash | app slots | spiffs (LittleFS) | WiFi | publishes to |
|---|---|---|---|---|---|
| `batterybuddy` (retired 0.42.0) | 4 MB | 2 x 1.5 MiB | 0x310000, 896 KB | no (`BB_WIFI` 0) | `stable` / `beta` (frozen at 0.41.0) |
| `batterybuddy_wifi16` | 16 MB | 2 x 3 MiB | 0x610000, 896 KB | yes (`BB_WIFI=1`) | `stable-wifi16` / `beta-wifi16` |

`partitions_wifi16.csv`:

| partition | offset | size |
|---|---|---|
| nvs | 0x9000 | 0x5000 |
| otadata | 0xE000 | 0x2000 |
| app0 | 0x10000 | 0x300000 |
| app1 | 0x310000 | 0x300000 |
| spiffs | 0x610000 | 0xE0000 |
| coredump | 0x6F0000 | 0x10000 |

- About 9 MB above 0x700000 is left unallocated on purpose, for a larger log
  or a third slot later.
- spiffs stays at **896 KB**, so `FlashLayout.h`'s worst case and the
  storage harness still describe it exactly.
  `scripts/test_partitions.py` pins both tables.

### 3.2 The radio policy - `src/WifiPolicy.h` (pure, `test/wifipolicy_vectors.cpp`)

**When an attempt runs:**

- Every 15 min while parked, 60 s with the engine running.
- Parked below 12.2 V: every 60 min.
- **Parked below 11.8 V: never.** The radio waits for the engine; a monitor
  must not be what flattens the battery.
- 60 s after boot.
- 30 s after an engine stop, a crank, or the phone disconnecting
  (`Scheduler::noteEvent`).
- Never two attempts within 20 s of each other.

**Backoff after failures:**

- Parked: 15 → 30 → 60 min (cap).
- Engine running: 1 → 2 → 4 → 8 → 10 min (cap).
- An abort is not counted as a failure.

**Holds, in order:**

1. OTA in progress.
2. BLE bulk transfer.
3. Key-on or a crank in progress.
4. **A phone connected.** The phone is the transport.
5. Low battery (parked).
6. **Heap.** Free heap under 72 KB, or the largest free block under 20 KB.

On the heap thresholds:

- **They are PROVISIONAL.** 733a reported 61,720 B free with a phone connected.
  WiFi plus one TLS session (mbedTLS 2.28, 16 KB record buffers each way,
  prebuilt) is commonly 70-90 KB.
- `wifi heap <free> <block>` overrides them for a bench session.
- Every attempt reports the heap before it and the lowest heap seen during it.
- The first bench run (B3 below) produces the real numbers.

**The app's "test" (`WifiTestNow`, or after new credentials):**

- Runs with a phone connected.
- Ignores the boot delay, the backoff and the parked low-battery hold.
- Still waits for an OTA, a bulk transfer or a crank.
- On too little heap it completes with `LowMemory` rather than waiting.

**Abort.** A running attempt aborts at its next step on:

- key-on or a crank;
- an OTA beginning;
- a phone connecting (unless the attempt is the app's own test).

**Credential parsing (`parseSetWifi`) refuses rather than truncates:**

- SSID 1-32 bytes, no NUL.
- Password: 0 bytes (open network), 8-63 printable ASCII, or exactly 64 hex
  digits.
- No trailing bytes.

The token is exactly 32 bytes and not all zero.

### 3.3 The uplink - `src/WifiLink.cpp` (Arduino, compiled only with `BB_WIFI`)

**Split between tasks:**

- **loopTask** (`wifi::poll`):
  - decides, using the policy above;
  - snapshots the three sealed BLE frames: Telemetry 28 B, RawState 124 B and
    Status 40 B;
  - starts a one-shot FreeRTOS task: core 1, priority 1, 10 KB stack. The
    stack is freed when the attempt ends, so no heap is held between attempts.
- **The uplink task:**
  1. Associates (15 s timeout).
  2. Resolves DNS.
  3. Opens TLS to `nykujnarummkpzvabcqc.supabase.co`, pinned to three roots
     (`src/CaRoots.h`, fingerprints re-derived in `test/uplinkpayload_vectors.cpp`).
  4. POSTs the JSON (`src/UplinkPayload.h`) to `/functions/v1/device-ingest`
     with `Authorization: Bearer <64 hex>`, 10 s timeout.
  5. Disconnects and switches the radio **off**.
  6. Hands the result back through a spinlock-guarded struct.
- **loopTask** applies the result and publishes CHR_WIFI.

**What the task is not:**

- It is **not** on the task watchdog: it legitimately blocks in network calls.
  Every call has its own timeout instead.
- It is not on core 0, so it cannot starve IDLE0, which the watchdog *does*
  watch.

**Credentials** live in NVS namespace `wifi`:

- `ssid` (string), `psk` (string), `tok` (32-byte blob).
- They are written on loopTask, never from a BLE callback.
- `ForgetWifi` removes all three keys.
- **The password and the token are never readable back over BLE.**

**Console** (wifi16):

- `wifi` - status: state, last result, heap figures, schedule.
- `wifi ssid <name...>` and `wifi psk <password...>` - each takes the rest of
  the line, so names with spaces work.
- `wifi token <64 hex>`.
- `wifi test`.
- `wifi scan`.
- `wifi forget`.
- `wifi heap <free> <block>`.

The boot report gains a `WiFi` section and a summary row.

### 3.4 BLE contract additions (wifi16 only; `lib/Ble/src/BleWire.h`, `Opcodes.h`)

**Commands.** All take the existing command frame `[op][argLen][arg][crc16]`.

| op | name | arg | effect |
|---|---|---|---|
| 0x06 | StartWifiProv | none | scan; results on CHR_WIFI_SCAN |
| 0x07 | SetWifi | `u8 ssidLen, ssid, u8 pskLen, psk` (contract.ts's declared form) | store SSID and password; reset failures; test in 2 s |
| 0x0F | ForgetWifi | none | erase SSID, password and token; radio off |
| 0x11 | SetUplinkToken | 32 raw bytes | store the token; clear AuthRejected; test in 2 s |
| 0x12 | WifiTestNow | none | one attempt now, even with a phone connected |

- The "test in 2 s" is a debounce: the app sends the token and SetWifi back
  to back, and one test covers both.
- Older 4 MB firmware still logs `unhandled command` for all five.

**CHR_WIFI `b0a7000c-9e1f-4b3a-8c2d-1f4e5a6b7c8d`, READ | NOTIFY, 84 bytes.**
It is repacked on every read and notified on every change. Its *presence* is
how the app knows the board runs a wifi16 build.

| bytes | field |
|---|---|
| 0 | version 1 |
| 1 | variant (1 = wifi16) |
| 2 | state |
| 3 | result |
| 4 | flags |
| 5 | rssi i8 |
| 6-7 | last HTTP status |
| 8-11 | s since last attempt (0xFFFFFFFF never) |
| 12-15 | s since last success |
| 16-19 | ok this boot |
| 20-23 | failed this boot |
| 24-25 | consecutive failures |
| 26-27 | s to next attempt (0xFFFF none) |
| 28-31 | IPv4, first octet in the low byte |
| 32-35 | running app slot bytes |
| 36-39 | free heap before last attempt |
| 40-43 | min free heap during it |
| 44-45 | radio-on deciseconds |
| 46 | hold |
| 47 | ssidLen |
| 48-79 | SSID |
| 80-81 | reserved 0 |
| 82-83 | CRC-16/CCITT-FALSE |

Enum values:

| field | values |
|---|---|
| state | 0 Unconfigured, 1 Idle, 2 Scanning, 3 Connecting, 4 Uploading, 5 Held, 6 AuthRejected |
| result | 0 None, 1 Ok, 2 NoSsid, 3 AuthFail, 4 ConnectTimeout, 5 DnsFail, 6 TlsFail, 7 HttpError, 8 Timeout, 9 LowMemory, 10 TokenRejected, 11 Aborted |
| hold | 0 None, 1 Ble, 2 Ota, 3 Crank, 4 LowBattery, 5 LowMemory, 6 Bulk |
| flags | bit0 SSID set, bit1 token set, bit2 test pending, bit3 scan ready, bit4 associated now, bit5 uplink build (always 1) |

**CHR_WIFI_SCAN `b0a7000d-...`, READ, 184 bytes.**

| bytes | field |
|---|---|
| 0 | version 1 |
| 1 | scan state: 0 never, 1 scanning, 2 done, 3 failed |
| 2 | count packed |
| 3 | networks seen |
| 4.. | entries `[rssi i8][auth u8][ssidLen u8][ssid]`, back to back |
| 182-183 | CRC |

- Entries are strongest first, one per SSID, hidden networks dropped.
- `auth` is ESP-IDF's `wifi_auth_mode_t`.
- 184 bytes is one ATT read at iOS's MTU of 185.

**Goldens** (`test/wire_vectors.cpp`, copied into the app's
`firmware_vectors.json`): `wifiLinkOk`, `wifiLinkUnconfigured`, `wifiScan3`.

The **Status characteristic is unchanged.** Its WiFi bytes stay zero, so
`statusReset6` stays the golden. The duty-cycled radio is "off" most of the
time, and Status's old Disabled/Connected enum would have described it wrongly.

### 3.5 What every 4 MB build kept (0.35.0-0.41.0)

`#if BB_WIFI` around:

- the two characteristics;
- the five command cases;
- every WiFi call.

The 4 MB GATT table, wire bytes and behaviour are those of 0.34.1. Only the
version moves to 0.35.0, because the release gate refuses an unchanged
version.

## 4. Cloud (app repo, `supabase/`)

### 4.1 Migration `20261022120000_wifi_uplink.sql`

- **`firmware_releases.channel`** accepts `stable`, `beta`, `stable-wifi16`
  and `beta-wifi16`.
  - Old apps query `channel = 'stable'` with no variant filter. A wifi16
    image on its own channel can therefore never be offered to a 4 MB board
    by an app that predates this change.
- **`device_uplink_tokens`**:
  - columns: `id`, `owner_id`, `device_id`, `token_sha256` (unique),
    `created_at`, `revoked_at`, `last_used_at`;
  - at most one active token per `(owner_id, device_id)`;
  - RLS on, with **no** client policies, and every privilege revoked from
    anon and authenticated. Only the edge functions (service role) touch it.
- **`device_live`**:
  - primary key `(owner_id, device_id)`; the newest snapshot only;
  - columns: `received_at`, `firmware`, `variant`, `uplink_seq`, `boots`,
    `uptime_ms`, `device_epoch_s`, `time_synced`, `rssi`, `free_heap`,
    `consecutive_fails`;
  - decoded convenience columns: `volts`, `amps`, `temp_c`, `soc_pct`,
    `soh_pct`, `telemetry_flags`, `crank_count`;
  - the three frames as base64 text: `telemetry_b64`, `raw_state_b64`,
    `status_b64`;
  - RLS: the owner may select; nobody may write except the service role.

### 4.2 Edge functions

**`device-uplink-token`** (verify_jwt = true):

1. POST `{device_id}` from the signed-in app.
2. Confirms, with the caller's own JWT, that a `devices` row
   `(auth.uid(), device_id)` exists.
3. Revokes that pair's active tokens.
4. Stores `sha256(token)` for 32 fresh random bytes.
5. Returns `{token: <64 hex>, device_id}`.

The plaintext token is never stored.

**`device-ingest`** (verify_jwt = false; the token *is* the auth):

1. POST the JSON from `UplinkPayload.h` with `Authorization: Bearer <64 hex>`.
2. Rejects a body over 4 KB, malformed JSON, and wrong frame lengths or CRCs
   (400).
3. Hashes the token and looks up the active row. Unknown or revoked: 401.
4. A `dev` that is not the token's device: 409.
5. More than one post per 5 s per device: 429.
6. Upserts `device_live`, stamps `last_used_at`, and returns
   `{ok: true, server_epoch}`.

`_shared/uplink.ts` holds the pure validation and decoding, which the deno
tests drive with this repo's `kUplinkJson`.

## 5. App (app repo, `src/`)

1. **contract.ts / codec.ts:**
   - `GATT.WIFI`, `GATT.WIFI_SCAN`;
   - `Command.SetUplinkToken = 0x11`, `Command.WifiTestNow = 0x12`;
   - `SIZE.WIFI_LINK = 84`, `SIZE.WIFI_SCAN = 184`;
   - `decodeWifiLink`, `decodeWifiScan`, `argSetWifi(ssid, psk)`,
     `argUplinkToken(bytes)`;
   - the WiFi state, result and hold enums.

   Goldens come from `firmware_vectors.json`. The opcode table is extended in
   commandOpcodes.test.ts.
2. **Transport:**
   - `readWifiLink()` and `readWifiScan()` return `null` when the
     characteristic is absent, i.e. a 4 MB build;
   - the simulator implements both, so the screen runs with no hardware.
3. **Setup screen** (`src/app/wifi.tsx`, reached from the vehicle screen and
   Diagnostics when connected):
   - Board support.
   - Scan: the networks the *board* hears, with signal words. This is the
     viability answer.
   - SSID and password form.
   - Connect:
     1. mint a token through the edge function;
     2. `SetUplinkToken`;
     3. `SetWifi`;
     4. poll CHR_WIFI until the test ends;
     5. explain the result in words.
   - Test again.
   - Forget.
4. **Live without BLE:**
   - When the vehicle screen has no BLE link, it reads `device_live` (every
     30 s while focused) and decodes the telemetry frame with `codec.ts`.
   - It shows a "Via WiFi" card with the snapshot's age. The qualifier is the
     age; nothing is shown as live that is not.
5. **OTA gated by variant:**
   - `firmwareUpdate.ts` picks `stable-wifi16` when the board exposes CHR_WIFI
     with variant 1, and `stable` otherwise.
   - It refuses an image larger than CHR_WIFI's reported slot.

## 6. Release pipeline (this repo)

**Firmware tests:**

- `firmware-test.yml` builds `batterybuddy_wifi16` on every PR.
- `release_publish.py` publishes that env's bin against its 3 MiB slot, and
  refuses any channel but `stable-wifi16` / `beta-wifi16`.

**Publish (`firmware-release.yml`):**

- Publishes the build to `<channel>-wifi16` on every merge that bumps the
  version. A push always means `stable-wifi16`; a manual run can pick
  `beta-wifi16`.

## 7. Security - what this adds to the accepted BLE risk (CLAUDE.md D2)

- **The GATT server is still unauthenticated.** Anyone in BLE range can:
  - set a different SSID or token, or forget the WiFi;
  - flash firmware, which could read the stored password back out of NVS.
- The password and token are never exposed on a read characteristic. That
  stops a casual reader, not an attacker with OTA.
- **Provisioning sends the WiFi password in clear over BLE.** A passive
  sniffer within range *at the moment of setup* can capture it.
  - App-layer X25519 + AES-GCM (mbedTLS has both) would stop that, but it is
    worth little until D2's signed OTA exists, because OTA can dump NVS.
    Listed as follow-up F2.
  - **This is Chris's call.**
- **The bearer token travels only inside TLS**, pinned to three roots.
  - A stolen token can only overwrite that one device's `device_live` row,
    at most every 5 s.
  - Re-running setup in the app revokes it.
- Minting needs a `devices` row under the caller's account, and nothing proves
  possession of the board. Someone who can create such a row can also reach
  the board over BLE and point its uplink at their own account. That is the
  existing D2 risk class, not a new one.

## 8. Measured so far (host only)

Measured with `pio run`, espressif32 7.1.3, on 2026-10-22:

| build | image | of its slot | static RAM (.data + .bss) |
|---|---|---|---|
| `batterybuddy` 0.34.1 (`origin/main`, for reference) | 1,405,817 B | 89.4 % of 1,572,864 B | 85,076 B |
| `batterybuddy` 0.35.0 | 1,406,373 B (+556 B) | 89.4 % | 85,076 B |
| `batterybuddy_wifi16` 0.35.0 | 1,999,933 B | 63.6 % of 3,145,728 B | 108,600 B (+23,524 B) |

**Where the wifi16 static RAM goes:**

- About 21 KB is the WiFi driver, lwIP and WPA supplicant's own statics.
  The largest are `g_cnxMgr` 3.8 KB, `dns_table` 1.2 KB and `s_wifi_nvs` 1.2 KB.
- About 2.3 KB is WifiLink: the scan lists and the 768-byte body buffer.
- The pinned roots and mbedTLS's cipher tables are in flash, not RAM.

**⚠️ THE HEAP IS THE RISK THIS PLAN CANNOT RETIRE FROM A DESK.**

- 733a reported **61,720 B free** with a phone connected (0.34.1, `devices.free_heap`).
- The wifi16 build starts with 23.5 KB less static RAM, and takes the 32.9 KB
  waveform scratch at boot (section 3.3).
- It wins back the BR/EDR controller's reserved DRAM: classic memory is
  released and the controller started BLE-only. The boot report prints the
  gain.
- WiFi plus one TLS session usually wants 70-90 KB.

So on a no-PSRAM N16 module it may not fit. If it does not, the board stays
healthy and says so: `Held` / `LowMemory`, with the numbers on the console and
on CHR_WIFI bytes 36-43. B3 measures it.

**If B3 shows it does not fit, in order of cost:**

1. Lower the thresholds, if B3's "lowest during" shows margin (`wifi heap`, then
   a constant change).
2. Free the waveform scratch only while an upload runs and retake it after.
   This risks the 32.9 KB block not being found again, so it is measured
   first.
3. A WROVER-E N16R8 module with the build's PSRAM support turned on. This
   moves the scratch and LittleFS's buffers off-chip, but costs the LED's red
   channel (GPIO16) and needs a firmware change: never drive GPIO16 when
   `psramFound()`.

Nothing about power, heap or range is measured: no board was available to this
session.

## 9. Test plan

### 9.1 Automated (run in this session; CI repeats them)

**Firmware:**

- `scripts/run_host_tests.sh`. New suites:
  - `wifipolicy_vectors` (schedule, holds, test semantics, millis wrap,
    credential parser, scan dedup);
  - `uplinkpayload_vectors` (RFC 4648 base64, JSON golden, bearer, server
    epoch, CA fingerprints re-derived from the PEM);
  - `wire_vectors`: `wifiLinkOk`, `wifiLinkUnconfigured`, `wifiScan3`;
  - `opcodes_vectors`: five WiFi opcodes and the collision check;
  - `scripts/test_partitions.py` (both tables);
  - the new pure headers in the gnu++11 list.
- `pio run -e batterybuddy_wifi16`.

**App:**

- `npx tsc --noEmit && npx jest`:
  - codec goldens;
  - opcode table;
  - setup flow against the simulator;
  - live fallback selection;
  - OTA channel selection.
- `deno test` on `supabase/functions` (validation, CRC, decoding the
  firmware's `kUplinkJson`, the handlers against a fake database).

### 9.2 On the bench - only Chris can do these

| step | what | pass |
|---|---|---|
| B0 | Probe `+5v1` on the PCB | ~5.0 V (section 2.2) |
| B1 | USB flash `batterybuddy_wifi16` onto the N16 module; boot report | `WiFi` section reads `variant wifi16, not configured`; summary row WARN "not configured"; `ble` and the sampler come up as before |
| B2 | App: connect, open WiFi setup, Scan | the board lists your network with an RSSI |
| B3 | Connect with the right password | CHR_WIFI result `Ok` within ~20 s. **Record `wifi` on the console: heap before, min during, radio-on time.** These replace the provisional thresholds |
| B4 | Wrong password | result `AuthFail` (3), and the screen says so |
| B5 | Phone away (airplane mode) for 20 min | `device_live.received_at` advances on each interval; the app (on cellular) shows the "Via WiFi" card |
| B6 | Current meter in series, parked, 1 h | average draw vs the BLE-only figure. The 15-min cadence is set on that number |
| B7 | Crank the car mid-attempt | the crank is recorded intact (waveform present); the attempt reports `Aborted` |
| B8 | Phone reconnects during an attempt | the attempt aborts; the BLE sync runs normally; no reset (`crash`) |
| B9 | Engine bay, hood closed, car in its usual spot | RSSI and success rate over a day. **This is the viability answer** |
| B10 | `wifi forget`, reboot | state Unconfigured, no radio activity |
| B11 | OTA the wifi16 build to itself over BLE | the app offers the `stable-wifi16` release only to this board |

## 10. Rollout order

1. **Merge the app PR's migration:** `supabase db push`, then deploy both
   functions:

   ```bash
   supabase functions deploy device-uplink-token
   supabase functions deploy device-ingest --no-verify-jwt
   ```
2. **Publish the app OTA** (JS only, no native dependency). It is harmless
   with no wifi16 board in the field: the setup entry appears only when
   CHR_WIFI exists.
3. **Bench B0-B4 and B7-B8** on a USB-flashed wifi16 board.
4. **Merge the firmware PR.** (Done in 0.35.0.)
5. **Publishing to `stable-wifi16`** is unconditional since 0.42.0. The
   `PUBLISH_WIFI16` gate this step used to set is gone.
6. **B5, B6 and B9 on the car.**

## 11. Follow-ups, not built

| | follow-up |
|---|---|
| F1 | Board-side sync over WiFi: log rows and cranks when no phone has synced for N hours. Needs the durable-seq authority moved server side |
| F2 | Encrypted provisioning (X25519 + AES-GCM), once D2 makes OTA authentic |
| F3 | NTP or server time as a clock source, as an explicit change to Clock.cpp's trust model |
| F4 | Push alerts from the cloud when a parked snapshot crosses a threshold (low voltage while away) |
| F5 | Tune the heap thresholds and the parked interval from B3/B6 |
| F6 | A `device_live` history (one row per post) if the parked trend turns out to be wanted |
