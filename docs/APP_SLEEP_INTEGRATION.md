# Sleeping monitor: app integration guide (firmware 0.48.0)

For whoever adds sleep support to the app (`chrismalson1108/BatteryBuddy`). App files
and line numbers refer to app `main` at 0bb5f87. How the firmware does it is in
`docs/SLEEP_BACKBONE.md`; the app does not need it.

**Status: tested on a computer, never run on a monitor.** The code in this guide was
type-checked against the app's source and run against the firmware's own test bytes. It has
not run on a phone.

**Automatic sleep is on by default.** A monitor that installs 0.48.0 will start sleeping,
whatever version of the app is on the phone. So the app changes here should reach phones
**before** that firmware is released.

## 1. What the app has to handle

A parked monitor can now go into deep sleep to save the battery. While it is asleep its
Bluetooth is off. Once a minute it wakes for **5 seconds in all**: it restarts, checks the
battery voltage, advertises and goes back to sleep. A phone that connects before then keeps
it awake.

A phone gets what the restart leaves of the 5 seconds. That is probably 3 to 4 seconds (an
estimate; nobody has timed it yet), and never less than 2.

Today's app gets four things wrong with a sleeping monitor:

| # | today | needed | section |
|---|---|---|---|
| 1 | A connection attempt gives up after 12 s (`CONNECT_MS`, `bleTransport.ts:275`). The monitor can be reached for about 3-4 s in every 60, so most attempts fail and the user reads "Couldn't connect". | Allow about two minutes, and say the monitor is asleep. | 5, 6 |
| 2 | Every wake is a restart. Three connections in 6 hours raise "the monitor keeps restarting". | Leave reset reason 8 out of that count. | 7.1 |
| 3 | The app connects by itself when it is opened near the car or the phone comes home. Each time, the 48-hour wait before the first sleep starts again, so a car parked at home may never sleep. | Leave a parked car alone unless someone asks for it. | 5.4 |
| 4 | An engine start while the monitor is asleep is not recorded. | Say so, instead of showing a trip with no start. | 7.4 |

## 2. How the monitor behaves

The numbers are the defaults. The app can change them (section 4.2), except the 1 hour.

| state | when | can a phone connect? |
|---|---|---|
| Awake | until there have been 48 hours with no phone connected and no change in the car's state. A phone, a door, the key, a charger or a start each begin the 48 hours again. | yes, as today |
| Asleep | between wakes | no |
| Window | once a minute while sleeping, for 5 s in all: it restarts, averages the battery voltage for half a second, and advertises every 100-150 ms until the 5 s are up | yes, for about 3-4 s |
| Armed | awake again after a sleep, until the car is next used | yes. It sleeps again after 1 hour with no phone and no load. |

While it is armed, a phone or a door begins the 1 hour again, not the 48. The hour counts
from when the phone disconnects or the door light goes out: the monitor never sleeps with a
phone connected or something drawing 0.5 A or more.
**Using the car brings the 48 hours back:** the key on, a start, the engine running or a
charger. The monitor sees only voltage and current, so it tells a door from the key by the
draw: 0.5 A to under 2 A is a door or a light, 2 A or more is the key.

These end the sleep:

- a phone connects during a window;
- the battery voltage has moved 10 mV or more, up or down, since the previous wake;
- 0.5 A or more is flowing, or the voltage is 13.2 V or higher (engine running or a charger);
- the voltage reading failed, or the car's state changed during the window.

**A phone or a voltage change is noticed at the next timed wake, not at once.** In deep
sleep the radio is off and nothing on this circuit board can interrupt it. Expect up to
60 s, about 30 s on average, plus the usual connection time.

The app can also send **SleepNow**, which starts the sleep straight away. It works with
automatic sleep off; the monitor then stays awake after the first thing that wakes it.

## 3. Does this monitor support sleep?

It does if it publishes the characteristic `b0a7000f-9e1f-4b3a-8c2d-1f4e5a6b7c8d`. Check
that the way `wifiPublished()` does (`bleTransport.ts:798`).

Do not go by the version number: at least three different builds have called themselves
0.47.0. Do not send either sleep command to a monitor without the characteristic.

## 4. The interface

All numbers are little-endian. Checksums are the app's existing `crc16`.

### 4.1 Sleep state: read, 26 bytes

| bytes | field | notes |
|---|---|---|
| 0 | version | 1. Refuse any other value, as `decodeWifiLink` does. |
| 1 | state | 0 awake, 1 window, 2 armed. A connected phone reads 0 or 2, because connecting ends the window. |
| 2 | flags | bit 0: automatic sleep is on. Bit 1: the last sleep was a bench test. |
| 3 | why the last sleep ended | table below |
| 4-5 | quiet hours before the first sleep | u16. Quiet: no phone, no change in the car's state. |
| 6-7 | seconds between wakes | u16 |
| 8 | seconds on per wake, the restart included | u8 |
| 9 | voltage change that wakes it, mV | u8 |
| 10-13 | seconds until it sleeps **if this phone disconnected now** | u32. `0xFFFFFFFF`: nothing scheduled, and byte 22 says why. |
| 14-17 | the last sleep: seconds spent asleep | u32 |
| 18-21 | the last sleep: number of timed wakes | u32 |
| 22 | what an automatic sleep is waiting for | table below |
| 23 | reserved | 0 |
| 24-25 | checksum of bytes 0-23 | u16 |

It is refreshed about once a second. There is no notification, so read it: once after
connecting, after sending a sleep command, and while a sleep screen is open. Bytes 3 and
14-21 are cleared by a power cut or a restart that is not a sleep wake.

| byte 3 | why the last sleep ended |
|---|---|
| 0 | it has not slept since it last restarted |
| 1 | a phone connected |
| 2 | the battery voltage changed |
| 3 | something drew 0.5 A or more |
| 4 | 13.2 V or more: engine running, or a charger |
| 5 | no usable voltage reading, so it stayed up |
| 6 | the car's state changed during a window |
| 7 | someone used the USB console |
| 8 | Bluetooth did not start advertising, so it stayed up |
| 9 | it restarted during the sleep for another reason, such as a voltage dip in an engine start |
| 10 | an update or a transfer blocked going back to sleep |

| byte 22 | what an automatic sleep is waiting for |
|---|---|
| 0 | nothing |
| 1 | automatic sleep is off |
| 2 | something is on: a door light, the key, the engine |
| 3 | the monitor is not measuring |
| 4 | a phone is connected (not seen in practice: bytes 10-13 and 22 already assume this phone leaves) |
| 5 | one quiet hour (after a wake or a restart). Up to 67 minutes when a door or a voltage step began the car's rest again: the monitor waits for its 65-minute resting reading. Bytes 10-13 give the seconds either way. |
| 6 | the quiet hours in bytes 4-5 |
| 7 | a Bluetooth start failed since the last drive |
| 8 | an update, a transfer or a held log |

Later firmware may add codes to either table. Show an unknown one as "other".

### 4.2 Commands

Send them on the command characteristic (`b0a70005`) with `encodeCommand`.

**SetSleepConfig, `0x1D`, 7 bytes.** All five settings go together:

| bytes | field | allowed | default |
|---|---|---|---|
| 0 | automatic sleep | 0 or 1 | 1 |
| 1-2 | quiet hours before the first sleep | 1-720 | 48 |
| 3-4 | seconds between wakes | 20-600, and at least the window + 10 | 60 |
| 5 | seconds on per wake, the restart included | 3-30 | 5 |
| 6 | wake on a change of, mV, up or down | 5-200 | 10 |

If any field is out of range the monitor ignores the whole command, and it sends no
reply. So read the state 500 ms later and compare all five values. Retry the read for up
to 3 s before telling the user it failed. The settings survive power loss.

**SleepNow, `0x1E`, no argument.** If the monitor accepts it, the link drops about 1.5 s
later. **If the link is still up after 5 s, it was refused.** It is refused while the car
is in use, during an update or a transfer, and for about 90 s after a firmware update.

### 4.3 The "asleep" mark in the advertisement

During each timed wake the scan response carries 8 bytes of manufacturer data next to the
name. An awake monitor does not send them; it advertises what it does today.

| bytes | value |
|---|---|
| 0-1 | `FF FF` (no company) |
| 2 | `B5` (BatteryBuddy) |
| 3 | 1 (version) |
| 4 | bit 1: **asleep**, always set. Bit 0: automatic sleep is on; clear only when SleepNow started the sleep with it off. |
| 5-6 | seconds between wakes |
| 7 | seconds on per wake, the restart included |

`react-native-ble-plx` gives it as `device.manufacturerData`, in base64.

**No mark does not mean awake.** The scan response can arrive after the first
advertisement, or not at all (iOS in the background, for example). `BleScanner` drops
every later event for a monitor it has already listed (`seen`, `bleTransport.ts:1035`), so
let a later event add the mark to the existing entry.

### 4.4 Test bytes

These are pinned in the firmware's tests, so the app's tests should use the same ones.

| what | bytes |
|---|---|
| Sleep state: armed, on, last woken by a phone, 48 h / 60 s / 5 s / 10 mV, sleeps in 3600 s, slept 7200 s in 136 wakes, waiting for the quiet hour | `0102010130003c00050a100e0000201c000088000000050074e8` |
| SetSleepConfig with the defaults: on, 48 h, 60 s, 5 s, 10 mV | `1d070130003c00050a2e78` |
| SleepNow | `1e00733d` |
| Mark, asleep | `ffffb501033c0005` |
| Mark, asleep after SleepNow with automatic sleep off | `ffffb501023c0005` |

## 5. Connecting to a sleeping monitor

### 5.1 Knowing it is probably asleep

Between windows a sleeping monitor and one that is out of range look the same: silence. So
keep a small record per monitor (`SleepMemory` in the appendix), saved each time the sleep
state is read and closed when the link ends. `likelyAsleep()` turns it into a guess:

- this phone sent SleepNow and the link then dropped: asleep;
- automatic sleep is on, and the time in bytes 10-13 has passed since the link ended: probably
  asleep. If they said "nothing scheduled" because a door light was on, say, the time is 1 hour
  when the state was armed and the 48 hours otherwise;
- a scan saw the mark with bit 1 set: asleep for certain.

It is a guess because the car may have been driven since, so word it that way. Clear the
record on the next connection.

### 5.2 iOS

An iOS connection request does not expire. For the household's cars the app already keeps
one open after its own 12 s limit (`bleWatch.ts`, `join`), so the connection completes at
the monitor's next window and the app adopts it. What is wrong today is the wait and the
words: replace `CONNECT_MS` with `connectBudgetMs()` for that attempt, and show "Waking
the monitor" until it completes.

### 5.3 Android

Android gives up on a direct connection by itself after about 30 s, so a longer timeout
alone does not help. Scan first, then connect inside the window:

1. Start one scan filtered on the service UUID, in low-latency mode, for up to
   `connectBudgetMs()`. Keep that one scan running: Android blocks an app that starts more
   than 5 scans in 30 s.
2. When the monitor's id appears, stop the scan and connect at once with the usual 12 s
   limit. It advertises for only 3-4 s, so do nothing in between.
3. If the connection fails, go back to step 1 until the time is used up.

Tell `bleWatch` about the scan with `noteForeignScan(true)` and `(false)`, as `BleScanner` does.

Today's retry loop (12 s attempts, up to 60 s apart) finds a sleeping monitor only by luck.

### 5.4 Letting go

The monitor never sleeps while a phone is connected. Any connection counts, including one
the app makes by itself:

- **before the first sleep,** it begins the 48 hours again;
- **after a sleep,** it keeps the monitor awake for an hour after the phone leaves.

Today's app connects by itself every time it is opened near the car (`autoConnectNearby`).
On iOS, leaving the parked spot without the car also opens a connection request
(`keeper.wake`) that completes when the phone comes home. **With either one happening daily,
a car parked at home never gets its 48 hours.** So, for a car that is parked:

- **Opening the app:** connect only when the user opens that car's screen or taps Connect,
  not for every car in range at launch.
- **Leaving the parked spot (iOS):** close the request again if nothing has connected after
  about 10 minutes. The phone left without the car.
- **iOS in the background:** the 10-minute release of a parked car (`PARKED_REST_AFTER_MS`)
  is right as it is. But a request may reopen by itself after 24 h (`REST_MAX_MS`) or 12 h
  (`RELEASE_MAX_MS`). Wait for the user or a departure instead.
- **Android:** nothing releases a parked car today. Add the same 10-minute rule.
- **After SleepNow:** treat the drop as a disconnect the user asked for. Any automatic
  reconnect finds the next window and wakes the monitor again.
- **App open on the car's screen:** staying connected is correct. Someone is looking at it.

### 5.5 The add-a-monitor screen

A sleeping monitor shows up within a minute and is gone 3-4 s later. Keep scanning for at
least 75 s before saying nothing was found. If the user taps an entry whose window has
closed, use the long time limit, not 12 s.

## 6. What to show

| situation | chip | second line | button |
|---|---|---|---|
| not connected, probably asleep | Asleep | The monitor is probably asleep to save the battery. Connecting can take up to a minute, near the car. | Connect |
| connecting | Waking the monitor… | It is asleep to save the battery. This can take up to a minute. Stay near the car. | Stop |
| the long attempt failed | Couldn't connect | same as the first row | Try again |

"Up to a minute" comes from the monitor's own setting (`wakeWaitWords`). The grey chip used
for "Looking for the monitor" fits: this is not a fault.

This change to `connectionWords.ts` does it. Every case without `asleepWait` is unchanged:

```diff
--- a/src/ui/vehicle/connectionWords.ts
+++ b/src/ui/vehicle/connectionWords.ts
@@ -36,5 +36,5 @@
 
 export type ConnectionKind = 'live' | 'connecting' | 'reconnecting' | 'bluetooth-off' | 'bluetooth-denied' | 'bluetooth-unavailable'
-  | 'failed' | 'idle' | 'no-monitor';
+  | 'failed' | 'idle' | 'no-monitor' | 'asleep' | 'waking';
 export type ConnectionAction = 'stop' | 'open-settings' | 'try-again' | 'connect' | 'add-monitor' | null;
 
@@ -62,4 +62,6 @@
   /** The monitor's own label, never its hardware ID (that is under Technical details > For testers). */
   monitorLabel: string | null;
+  /** wakeWaitWords(periodS) when likelyAsleep() says so or a scan showed the mark; null otherwise. */
+  asleepWait?: string | null;
 }
 
@@ -67,4 +69,10 @@
   if (o.isLive) {
     return { kind: 'live', chip: 'Live', action: null, actionLabel: null, line: o.monitorLabel ? `Live from ${o.monitorLabel}` : 'Live from the monitor' };
+  }
+  if (o.asleepWait && o.hasMonitor && (o.phase === 'connecting' || o.phase === 'scanning' || o.reconnecting)) {
+    return {
+      kind: 'waking', chip: 'Waking the monitor…', action: 'stop', actionLabel: 'Stop',
+      line: `It is asleep to save the battery. This can take ${o.asleepWait}. Stay near the car.`,
+    };
   }
   if (CONNECTING_PHASES.has(o.phase)) return { kind: 'connecting', chip: 'Connecting…', action: null, actionLabel: null, line: null };
@@ -92,4 +100,10 @@
     };
   }
+  if (o.asleepWait) {
+    return {
+      kind: 'asleep', chip: err ? "Couldn't connect" : 'Asleep', action: err ? 'try-again' : 'connect', actionLabel: err ? 'Try again' : 'Connect',
+      line: `The monitor is probably asleep to save the battery. Connecting can take ${o.asleepWait}, near the car.`,
+    };
+  }
   if (err) {
     return {
```

In `vehicle/[id].tsx:1218`, set `asleepWait` to `wakeWaitWords(periodS)` when
`likelyAsleep()` is true or the last scan showed the mark, and to `null` otherwise. Stop
must cancel the attempt.

## 7. After connecting

### 7.1 The restart

Each wake is a restart, so a phone that has just woken the monitor sees an uptime of a few
seconds and **reset reason 8**. `resetReason.ts` already calls that "deep-sleep wake" and
not a fault. The monitor's own restart counter goes up by **one per sleep**, however many
times it woke.

| where | today | change |
|---|---|---|
| `countRecentBoots`, `db/index.ts` | three connections to a sleeping monitor in 6 h raise "the monitor keeps restarting" | add `AND (reset_reason IS NULL OR reset_reason <> 8)` to the query |
| `restartEntry`, `domain/problems.ts:272` | lists "Board restarted: deep-sleep wake" | say "The monitor woke from sleep", or leave it out |
| `missedRestarts`, `domain/problems.ts` | a sleep that ended with no phone there counts as "restarted while no phone was connected", a warning | with automatic sleep on, say "restarted or slept" and make it information |
| `rebootSpansFrom`, `domain/history.ts:613` | breaks the charge band where the counter rises | keep. The monitor did not measure current while asleep. |
| `sampleFetchSince`, `domain/link.ts:101` | re-downloads the last 6 h of log after a restart | keep. It also covers the clock error in 7.3. |

### 7.2 State of charge

The monitor counts no current while it is asleep. It takes its state of charge down with
it and brings it back at every wake, so a wake normally has a figure from the start:

- **Parked over 12 hours:** each wake takes a new resting-voltage reading in its first
  second, and that figure is what the next wake starts with. A phone that wakes the monitor
  sees first the carried figure, marked **restored** (RawState byte 1, kind bit 0), then
  within a few seconds the new reading, marked as a 12-hour anchor taken this boot.
- **Woken by a door, the key or a charger:** no new resting reading is possible, because
  the car is no longer at rest. The monitor starts the drive with the figure from its last
  quiet wake, a minute earlier, marked restored. Its age code is 63 (unknown) when the
  monitor's clock had not been synced for over a day when that reading was taken: the
  monitor does not stamp an anchor on a clock that old.
- **Not anchored** only when nothing was carried: the monitor never had an anchored figure,
  or it has slept over 12 hours in all since that figure was anchored with no resting
  reading since (no temperature, for example). Time awake does not count against it. The
  time asleep stays with the figure through a restart of the monitor as well, so a figure
  refused for it does not reappear after one.

**For the first few seconds after connecting, keep showing the last known charge** instead
of "unknown".

The time at rest carries on through the sleep. If a voltage change or a load ended the
sleep, the 12 hours of rest begin again.

### 7.3 Log and clock

- One log row per wake. At the default minute that is the same rate as an awake, parked
  monitor, and the log holds about 7 days. At 20 s between wakes it holds about 2 days, so
  do not offer very short periods.
- The monitor's clock is less accurate while asleep (not measured on this hardware). Send
  the time on connecting, as today. Rows it already stored keep the times they were given.
- **The park figures go on through a sleep** (RawState bytes 104-115: amp-seconds since the
  engine stopped, of them at rest, and the seconds each covers). They cover the time the
  monitor was awake to measure, not the time asleep, so `parkSeconds` is no longer the
  length of the park: after six days parked it may read a little over two days.
- **Every log row carries the state of charge**, including the one row each timed wake
  writes.
- **TIME_SYNCED (telemetry flag, bit 6) now survives a sleep.** It used to mean "a phone
  set the clock since this boot". Every wake is a boot, so it would have been clear after
  every sleep. The monitor now carries its last sync through deep sleep, because its clock
  ran the whole time: the flag means "a phone has set this clock and it has run without a
  break since". After any other restart it is clear until a phone connects, as before.

### 7.4 Engine starts it slept through

If the engine starts between two wakes with no earlier sign, the start is not measured. If
an earlier wake noticed a door or the key, the monitor was already awake and records it as
usual. With the defaults that is about one time in three when the car is started 20 s after
the door opens, so the first start after a sleep will often be missing. A start in the first
10 s after a wake is recorded with the existing "resting voltage uncertain" flag.

When a trip has no engine start, read byte 3. A 4 (woke to a running engine) or a 9
(restarted during the sleep) supports saying: "The monitor was asleep when the engine
started, so this start was not measured." Do not count it as a failed or missing test.

## 8. A settings screen

Show it only when the characteristic is there (section 3).

- **Sleep when parked:** on (default) or off. Under it: "Saves the car battery. When asleep,
  the monitor can take up to a minute to connect, and it can miss an engine start."
- **After:** 1 day, 2 days (default), 1 week.
- **Check every:** 1 minute (default), 2 minutes, 5 minutes. Longer saves more battery and
  takes longer to connect.
- **Sleep now:** a button, with "You will be disconnected. The monitor stays asleep until
  you reconnect or the battery voltage changes."
- Leave the window length and the voltage threshold to Developer Mode.
- **Status line,** from the sleep state: "Sleeps after 2 days without a phone or the car
  being used", or "Sleeps about 1 hour after you disconnect" while it is armed, or what it is
  waiting for (byte 22). Then "Last sleep: 9 h, ended when you connected".

## 9. Files to change

| file | change |
|---|---|
| `src/device/contract.ts` | the characteristic and two commands (diff below) |
| `src/device/sleep.ts` | new: the appendix, as it is |
| `src/device/transport.ts` | `readSleepState(): Promise<SleepState \| null>` on `Transport`; `sleep?: SleepAdvert \| null` on `DiscoveredDevice` |
| `src/device/bleTransport.ts` | `readSleepState()`, a copy of `readWifiLink()`: null when the characteristic is absent, otherwise a decode error is passed on; reset the cached answer in `openLink`; the time limit (5.2, 5.3); the mark in `BleScanner` |
| `src/device/simTransport.ts`, `simEngine.ts` | a monitor that sleeps: accept both commands, drop the link 1.5 s after SleepNow, then be reachable for 3 s in every 60 |
| `src/state/store.ts` | read the state after connecting, save the `SleepMemory`, close it when the link ends |
| `src/state/linkKeeper.ts` | section 5.4 |
| `src/ui/vehicle/connectionWords.ts`, `src/app/vehicle/[id].tsx` | section 6 |
| `src/db/index.ts`, `src/domain/problems.ts` | section 7.1 |
| a settings screen; `src/app/diagnostics.tsx` | section 8; every field of the state, for testers |

```diff
--- a/src/device/contract.ts
+++ b/src/device/contract.ts
@@ -129,4 +129,6 @@
    */
   CONSOLE_OUT: B('000e'),
+  /** READ - the sleep cycle, 26 bytes (device/sleep.ts). Firmware 0.48.0. Its presence is the capability check. */
+  SLEEP: B('000f'),
 } as const;
 
@@ -1020,4 +1022,8 @@
    */
   CalTemp = 0x1c,
+  /** Firmware 0.48.0. Only to a board that publishes GATT.SLEEP. Argument: sleep.argSleepConfig. */
+  SetSleepConfig = 0x1d,
+  /** Firmware 0.48.0. No argument. The link drops about 1.5 s later if the board accepts it. */
+  SleepNow = 0x1e,
 }
 
```

Release this version of the app before the firmware, because the firmware sleeps by default.
Older app versions still work with a sleeping monitor, with the problems in section 1.

## 10. Tests to add in the app

- `contractVectors.test.ts`: every row of section 4.4, both ways, plus one flipped bit
  refused.
- `commandOpcodes.test.ts`: `SetSleepConfig` 0x1d and `SleepNow` 0x1e. That file fails until
  each new command has a row.
- `argSleepConfig` refuses each field just outside its limits, and a 20 s period with an
  11 s window.
- `likelyAsleep`: off, never read, just before and just after the time, a door open at the
  last read (armed and not armed), after SleepNow.
- `connectionWords`: the three rows in section 6. Live and "Bluetooth is off" still win.
- `countRecentBoots`: five connections with reset reason 8 count as none.
- Simulator: connect to a sleeping monitor and check that it takes one attempt.

On a real monitor, set a short cycle from Developer Mode with `sleep auto now` (parked car)
or `sleep auto now force` (bench), then time ten connections on each platform with the
screen on and with it locked. **Whether 3-4 s of advertising is long enough for iOS in the
background is not known.** If it is not, raise the seconds per wake with SetSleepConfig; no
firmware change is needed. The console command `sleep auto` shows how long the last wake
really took.

## 11. Not proven yet

- Nothing here has run on a monitor: not the sleep, the wake, the restart time (and so how
  much of the 5 s is left for a phone), nor advertising after a wake.
- The battery saving has not been measured.
- How often a car's own electronics will wake it. At rest, one real car's voltage moved
  1 mV or less from one reading to the next, but it also had brief dips of 6-11 mV when
  something on the car switched on for a moment. A wake that catches one of 10 mV or more
  keeps the monitor up for an hour. If that happens too often, raise the threshold.
- The Bluetooth link has no authentication. As with every other command, any phone in range
  can change these settings or send SleepNow.

## Appendix: `src/device/sleep.ts`

```ts
/**
 * The monitor's sleep cycle (firmware 0.48.0+): GATT.SLEEP, the two sleep
 * commands, the "asleep" mark in the advertisement, and what to tell the user.
 * Byte layouts: the firmware repo's docs/APP_SLEEP_INTEGRATION.md. Pure.
 */
import { ContractError, base64ToBytes, crc16 } from './codec';

export const SLEEP_STATE_BYTES = 26;
export const SLEEP_STATE_VERSION = 1;

/** Byte 1. A phone reads Awake or Armed: connecting ends a sleep window. */
export enum SleepPhase { Awake = 0, Window = 1, Armed = 2 }

/** Byte 3: what ended the last sleep. A later firmware may add codes. */
export enum SleepWake {
  None = 0, Phone = 1, Voltage = 2, Load = 3, Charging = 4, NoReading = 5,
  CarChanged = 6, Console = 7, NoAdvertising = 8, Reset = 9, Blocked = 10,
}

/** Byte 22: what an automatic sleep is waiting for. A later firmware may add codes. */
export enum SleepHold {
  None = 0, Off = 1, SomethingOn = 2, NotMeasuring = 3, Phone = 4,
  QuietTime = 5, ParkedTime = 6, NoAdvertising = 7, Busy = 8,
}

export interface SleepConfig {
  enabled: boolean;
  /** Hours with no phone and no change in the car's state, before the first sleep. 1..720 */
  afterHours: number;
  /** One wake per this many seconds. 20..600, and at least windowS + 10 */
  periodS: number;
  /** Seconds on per wake, the restart included. 3..30 */
  windowS: number;
  /** A battery voltage change between two wakes, up or down, that ends the sleep, mV. 5..200 */
  changeMv: number;
}

export interface SleepState extends SleepConfig {
  phase: SleepPhase;
  /** The last sleep was a bench one (`sleep auto now force`). */
  benchCycle: boolean;
  lastWake: SleepWake;
  /** Seconds until it sleeps if this phone left now and nothing else happened. null: not scheduled, see hold. */
  sleepsInS: number | null;
  /** The last cycle: seconds spent asleep, and timed wakes. */
  sleptS: number;
  wakes: number;
  hold: SleepHold;
}

export function decodeSleepState(b: Uint8Array): SleepState {
  if (b.length < SLEEP_STATE_BYTES) throw new ContractError('SleepState', `expected ${SLEEP_STATE_BYTES} bytes, got ${b.length}`);
  const dv = new DataView(b.buffer, b.byteOffset, b.byteLength);
  if (crc16(b, 0, SLEEP_STATE_BYTES - 2) !== dv.getUint16(SLEEP_STATE_BYTES - 2, true)) throw new ContractError('SleepState', 'CRC mismatch');
  if (dv.getUint8(0) !== SLEEP_STATE_VERSION) throw new ContractError('SleepState', `version ${dv.getUint8(0)} from device. Update the app.`);
  const flags = dv.getUint8(2);
  const inS = dv.getUint32(10, true);
  return {
    phase: dv.getUint8(1),
    enabled: (flags & 1) !== 0,
    benchCycle: (flags & 2) !== 0,
    lastWake: dv.getUint8(3),
    afterHours: dv.getUint16(4, true),
    periodS: dv.getUint16(6, true),
    windowS: dv.getUint8(8),
    changeMv: dv.getUint8(9),
    sleepsInS: inS === 0xffffffff ? null : inS,
    sleptS: dv.getUint32(14, true),
    wakes: dv.getUint32(18, true),
    hold: dv.getUint8(22),
  };
}

/** The same limits as the board, which refuses the whole command if one field is out of range. */
export function sleepConfigValid(c: SleepConfig): boolean {
  const whole = (v: number, lo: number, hi: number) => Number.isInteger(v) && v >= lo && v <= hi;
  return whole(c.afterHours, 1, 720) && whole(c.periodS, 20, 600) && whole(c.windowS, 3, 30)
    && whole(c.changeMv, 5, 200) && c.periodS >= c.windowS + 10;
}

/** Command.SetSleepConfig's argument, 7 bytes. */
export function argSleepConfig(c: SleepConfig): Uint8Array {
  if (!sleepConfigValid(c)) throw new RangeError('sleep settings out of range');
  const b = new Uint8Array(7);
  const dv = new DataView(b.buffer);
  dv.setUint8(0, c.enabled ? 1 : 0);
  dv.setUint16(1, c.afterHours, true);
  dv.setUint16(3, c.periodS, true);
  dv.setUint8(5, c.windowS);
  dv.setUint8(6, c.changeMv);
  return b;
}

/** The mark in the scan response, sent only while asleep. null: another device's data. */
export interface SleepAdvert { autoOn: boolean; asleep: boolean; periodS: number; windowS: number }

export function parseSleepAdvert(manufacturerData: string | null | undefined): SleepAdvert | null {
  if (!manufacturerData) return null;
  const b = base64ToBytes(manufacturerData);
  // FF FF = no company, B5 = ours, then the version.
  if (b.length < 8 || b[0] !== 0xff || b[1] !== 0xff || b[2] !== 0xb5 || b[3] !== 1) return null;
  return { autoOn: (b[4] & 1) !== 0, asleep: (b[4] & 2) !== 0, periodS: b[5] | (b[6] << 8), windowS: b[7] };
}

/** After a wake, until the car is used, the monitor sleeps again after this long without a phone or a load. */
export const QUIET_HOUR_S = 3600;

/** Kept per monitor, so the app has something to say while no link is up. */
export interface SleepMemory {
  enabled: boolean;
  afterHours: number;
  periodS: number;
  /** From the last read before the link ended: phase was Armed, so one quiet hour is enough. */
  armed: boolean;
  /** From the same read. null if something was on at that moment, such as a door light. */
  sleepsInS: number | null;
  linkEndedMs: number;
  /** This phone sent SleepNow and the link then dropped. */
  sentToSleep: boolean;
}

/** A guess: nothing on the air says "asleep" between two windows. Clear the memory on the next connect. */
export function likelyAsleep(m: SleepMemory | null, nowMs: number): boolean {
  if (!m) return false;
  if (m.sentToSleep) return true;
  if (!m.enabled) return false;
  const waitS = m.sleepsInS ?? (m.armed ? QUIET_HOUR_S : m.afterHours * 3600);
  return nowMs - m.linkEndedMs >= waitS * 1000;
}

/** How long one attempt may take: the usual 12 s, or two wakes and a margin, so one missed window is not a failure. */
export function connectBudgetMs(m: SleepMemory | null, nowMs: number): number {
  return m && likelyAsleep(m, nowMs) ? (2 * m.periodS + 15) * 1000 : 12_000;
}

/** "up to a minute", "up to 5 minutes". */
export function wakeWaitWords(periodS: number): string {
  return periodS <= 60 ? 'up to a minute' : `up to ${Math.ceil(periodS / 60)} minutes`;
}
```
