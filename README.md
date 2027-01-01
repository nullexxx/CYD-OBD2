# Honda OBD

[CYD-OBD2](https://github.com/Grey-Lancaster/CYD-OBD2) by Grey-Lancaster, tailored to two cars: a **2007 Honda
Element SC (5-speed manual)** and a **2009 Honda Accord (automatic)**. OBD-II gauges and a trouble-code reader on a
2.8" "Cheap Yellow Display" (ESP32-2432S028R), talking to a **Bluetooth Classic ELM327** adapter. It reads the VIN and
sets itself up for the car it is plugged into.

> **Status (tested with v0.5.8-honda.20):** in use in a real 2007 Element (CAN 29 bit, 500k) on a `cyd2usb` board, with cheap
> ELM327 clones. Confirmed there: setup by itself from the VIN, live values (~12 readings/s), gear, MPG, range,
> readiness monitors, a code read with no codes stored, and home WiFi with the web page.
> Not confirmed on hardware yet: the Accord, reading and clearing actual trouble codes, the phone setup hotspot, and
> firmware update over WiFi and rollback in this version. Those are tested in the simulator (`test/sim`) as far as it
> can.

| | |
|---|---|
| ![Gauges with estimated gear](docs/img/element-gauges.png) | ![Element: fuel economy](docs/img/element-more.png) |
| ![Accord: fuel economy and transmission fluid](docs/img/accord-more.png) | ![Readiness monitors](docs/img/element-ready.png) |

(Pictures drawn by the simulator.)

## What is different from CYD-OBD2

| | Element SC 5MT | Accord LX / LX-P | Accord EX / EX-L, 4-cyl coupe | Accord V6 |
|---|---|---|---|---|
| VIN starts | `5J6YH` | `1HGCP263`, `264` | `1HGCP267`, `268`, `1HGCS12` | `1HGCP36`, `1HGCS22` |
| Gears | manual | automatic | automatic | automatic |
| Redline | 6500 | 6800 | 7100 | 6800 |
| Tyres assumed | 225/55R18 | 215/60R16 | 225/50R17 | 225/50R17 |

- **Gear display**, worked out from RPM and speed with Honda's published ratios. "-" means no gear matches: clutch in,
  stopped, or an automatic's torque converter slipping, as when pulling away. On manuals the digit also works as a shift
  light: amber 500 rpm below the redline, red at it — and while the engine is cold (coolant under 140 F) the amber hint
  comes early at 4000 rpm, as a "rev it gently" reminder. Other tyre size: change `revsPerMile` in `src/cars.h`.
- **RPM bar** scaled to the car, red from its redline (amber early when cold, as above).
- **Alerts:** a blinking red bar along the bottom of the screen when the coolant reaches 230 F, or when the car reports
  under 11.8 V for 15 s with the engine running (charging system?). The GAUGES tiles colour themselves too — coolant red
  at 230+, battery red under 11.8 — so the bar only says "something is up". Hondas drop charging voltage on purpose at
  light load, hence the low, sustained threshold.
- **MORE:** current and trip MPG, estimated from the airflow sensor (or manifold pressure if there is none). To
  calibrate at the pump: RESET TRIP at one fill-up, drive as usual, then tap the MPG trip tile at the next fill-up and
  enter the MPG you got. The correction is saved and applied to both tiles. Hondas also get a **range estimate** (fuel
  level × trip MPG, rounded to 10 mi) under the fuel tile.
- **Codes that set mid-drive:** the monitor status (check-engine light + stored-code count) is re-checked about once a
  minute while driving; the CODES tab tints red when the light comes on or a new code appears.
  Opening the tab then reads the codes again.
- **Transmission fluid temperature** on the Accord (experimental: Honda Mode 22 PID 2201, worked out by owners of other
  Hondas of that age). Read-only.
- **READY tab:** emissions readiness monitors, plus miles and warm-ups since the codes were cleared. The verdict
  follows the federal rule for 2001 and newer cars (at most one monitor not ready); your state may be stricter.
- **Honda code descriptions** (P1xxx, VTEC, VTC) and a "check this first" tip on common ones.
- **Two adapters** are remembered, so each car can keep its own. Add the second with NEW ADAPTER; after that the CYD
  finds whichever is in range. (NEW ADAPTER right after a working connection restarts the CYD first: the Bluetooth
  library refuses to scan while it still holds the connected adapter's address.)
- **Long replies fetched by hand.** Many ELM327 clones never tell the car to send the rest of a long reply (VIN, more
  than two codes, transmission fluid temperature). When that happens the firmware does that part of the protocol
  itself. Confirmed on the real Element and clone (VIN by hand, engine running); with the key on and the engine off
  the clone may drop the continuation frames — run the adapter test with the engine running to check.
- **No VIN?** Some cars don't report one, and cheap ELM327 clones can drop the long reply it comes in. The CYD then asks
  once which car it is and recognises it from then on by the list of values its engine computer supports. Change the
  answer by tapping Vehicle on the LINK page.
- **Clone adapter help:** tap VIN on the LINK page to see the adapter's raw replies; tap Battery to correct a wrong
  voltage against a multimeter (used only if the car does not report its own; the 2007 Element does). CODES warns when the adapter passes on
  fewer codes than the car says it has.
- Upstream takes any CAN car without a VIN for a Silverado and sends it
  GM transmission requests.
- Each car has its own code history. The home mode web page is at `http://honda-obd.local`.

Other vehicles still work: they get CYD-OBD2's own profiles.

## Install

There are no release downloads yet. The files for all four boards are attached to each successful run on the repo's
**Actions** tab, under *Artifacts* (`firmware-<build>`; needs a GitHub login, kept for about 90 days). Or build it
yourself, see [Build / flash](#build--flash).

Use the `*-factory.bin` for your board with the [ESP web flasher](https://espressif.github.io/esptool-js/) (Chrome or
Edge): Connect, set the flash address to `0x0`, choose the file, Program, then press the board's reset button.
This erases saved settings and code history. **CYD-OBD2's own web installer installs the original, not this version.**

| Build | Board |
|---|---|
| `cyd` | 2.8" ILI9341, normal colours (standard CYD, try first) |
| `cyd2usb` | 2.8" ST7789 (many "2 USB" boards; panel marked TPM408-2.8 works) |
| `cyd2b` | 2.8" ILI9341, inverted colours |
| `cyd35` | 3.5" ST7796 480x320, layout drawn centred |

Wrong build = white screen or odd colours. Nothing is damaged, try the next one.
Two USB ports do not settle it, both chips are used. On an ST7789 board `cyd` typically shows a white background.

## Tests

`pio run -e cyd` once (downloads the libraries), then `test/sim/run.sh`. It runs the real firmware code on a PC against
a simulated ELM327, Element and Accord, and saves the screens in `test/sim/out`. CI runs it on every push: a failing
test fails the build.

## Credit

Nearly all of this is Grey-Lancaster's work. The original has no licence file, so ask its author before
redistributing it beyond a GitHub fork.

---

# Original CYD-OBD2 documentation

OBD-II gauges and trouble-code reader for a **2006 Hummer H3** and a **2011 Chevy Silverado**, running on a 2.8" "Cheap Yellow Display" (ESP32-2432S028, ILI9341) and talking to a **Bluetooth Classic ELM327** adapter. The same CYD and dongle move between trucks.

| Truck | Bus | Notes |
|---|---|---|
| 2006 Hummer H3 | SAE J1850 VPW (slow, 10.4 kbit/s) | Inline 5: bank 1 only |
| 2011 Silverado | CAN 11-bit 500k | V8: bank 1 + 2 trims, transmission temp (experimental) |

**Auto-detect:** after connecting, the CYD reads the VIN (Mode 09). `5GT…` is the Hummer, and a GM truck VIN (`1GC`/`1GT`/`2GC`/`3GC`…) on CAN is the Silverado. If the VIN can't be read, J1850 VPW means the H3; anything else this fork takes for the Element (the older of the two Hondas) and asks once which car it is (see above). The ELM327 auto-detects the protocol, so other vehicles work too.

> Only the original ESP32 has Bluetooth Classic. ESP32-S3 / C3 boards (e.g. the Freenove 4") cannot connect to a Classic ELM327. They would need a BLE or WiFi adapter.

## Screens

Photos from the 2006 Hummer H3 (engine idling, one stored misfire code):

| | |
|---|---|
| ![Gauges: RPM, MPH, coolant, intake air, battery, load, throttle, fuel trims](docs/img/gauges.jpg) | ![Codes: check engine light on, P0305 cylinder 5 misfire with a freeze frame](docs/img/codes.jpg) |
| **GAUGES** while idling | **CODES**: a stored P0305 on the H3 (FF = freeze frame saved) |
| ![Clear codes confirmation](docs/img/clear-confirm.jpg) | ![Codes cleared, check engine light off](docs/img/cleared.jpg) |
| **CLEAR** asks first | After clearing: light off, history keeps the code |


| Tab | What it shows |
|---|---|
| **GAUGES** | Big RPM (with bar) and MPH, then coolant °F, intake air °F, battery volts, engine load %, throttle %, fuel trims (short/long term, bank 1). Values turn amber or red when out of range. The screen is always at full brightness. |
| **MORE** | Bank 2 fuel trims (V8 only; "n/a" on the H3), transmission temp °F (GM CAN trucks: Mode 22 PID 1940 from the TCM at 7E2, **experimental**), timing advance, MAF g/s, manifold pressure kPa, fuel level %. These are only polled while this page is open. |
| **CODES** | Codes are read automatically each time the CYD connects, when you open the tab after they changed, and with **READ**. Shows the check-engine-light status, stored codes (red) and pending codes (amber). The tab label turns red or amber when codes are present. **Tap a code** for its full SAE description, its history and its freeze frame. **HISTORY** lists every code saved for this vehicle. **CLEAR** asks for confirmation first; clear with the engine off and the key on, and the CYD refuses while the car is moving. |
| **READY** | Emissions readiness monitors: which are ready and which are not, the check-engine-light status, and miles / warm-ups since the codes were cleared. The verdict follows the federal rule for 2001 and newer cars (at most one monitor not ready); your state may be stricter. **REFRESH** re-reads. |
| **LINK** | Detected vehicle and VIN, adapter name and address, connection status, detected protocol, ELM version, readings per second, battery volts. Buttons: Reconnect, New adapter, Touch calibration. |

**What the vehicle supports:** after connecting, the CYD asks the engine computer which live values it reports (Mode 01 PIDs 00/20/40). Anything it doesn't report shows **n/a** instead of a bogus number and isn't polled.

**Diesels:** detected from the compression-ignition flag in PID 01, the Ford VIN engine code (7.3L / 6.0L / 6.4L Power Stroke), or no fuel trims and no O2 sensors. On a diesel the fuel-trim tile becomes **Boost (psi)** (manifold pressure minus barometric), and the RPM bar tops out at 4000. Untested on a real diesel yet.

### Trouble code details and history

- **Descriptions:** 2,068 SAE generic powertrain codes (P0, P2, P3) are built in, so no internet is needed. They come from [fabiovila/OBDIICodes](https://github.com/fabiovila/OBDIICodes) (MIT License, Copyright (c) 2023 Fabio) via `tools/make_dtc_db.py`, plus short names for common codes and a few network (U) codes. Manufacturer-specific codes (P1xxx, most B/C/U) only get a category.
- **History survives power-off.** It is stored in the ESP32's NVS, one entry per vehicle and code (up to 40; the oldest is dropped when full). Each entry keeps the first and last drive it was seen on, how many drives, and when codes were cleared. Clearing codes on the CYD does not delete the history: the codes stay, marked **Cleared**. A saved code the vehicle stops reporting for any other reason (cleared by another scan tool, battery disconnected, or dropped by the engine computer after clean drives) is marked **Gone**, with the drive it was noticed on. If it comes back it is Stored or Pending again. **ERASE** on the history screen does, after a confirmation.
- **Drives, not dates:** there is no clock, so a "drive" is one power-up during which the vehicle answered. The counter is kept per vehicle (by VIN, or by profile when the VIN isn't reported).
- **Freeze frame:** when stored codes are present, the CYD reads the snapshot the engine computer saved when the code set (Mode 02: RPM, MPH, coolant, intake air, load, fuel trims) and keeps it with that code. "FF" in the list marks codes that have one.

The dot at the top right is green when data is arriving, amber when the adapter is connected but the vehicle isn't answering (key off), and red when Bluetooth is down.

## Home mode (WiFi)

Bring the CYD into the house to read its saved code history on your phone or computer, or to update it.

- **When it starts:** the CYD always tries the vehicle's adapter first. If it can't reach it after two full rounds of connection tries (a round walks six ways in: open/locked, SDP/discovered channel, both PINs — the screen lists what each way saw), or you tap **WIFI** on the connect or adapter screen, it switches to home mode. **RETRY** gives it another round. Bluetooth is shut down and WiFi starts in home mode.
- **WiFi setup:** from your phone, no on-screen keyboard. With nothing saved, the CYD opens a WPA2-protected hotspot
  (**Honda-OBD-Setup**, password on the screen); join it and your phone is offered a setup page at
  `http://192.168.4.1` that scans for networks and takes your home WiFi's name and password (a typed name works too,
  for hidden networks). A network the form names is saved only once it actually joins — one mistyped password can't
  evict the list that was working. The CYD remembers up to 5 networks (the same NVS storage the old on-screen picker
  used, so an update keeps them and needs no re-entry) and tries them strongest-first. If none of them joins, the
  screen says so and waits; the **WIFI** button then opens the setup page. (While connected, or after a lost
  connection, **WIFI** goes through the saved networks again.) The WiFi radio is never touched while driving or
  dongle-connected — it only comes up in home mode.
- **Web page:** `http://honda-obd.local` (or the IP shown on screen). It lists the saved code history for every vehicle, with full descriptions, status, drives and freeze frames. `/api/history` returns the same data as JSON.
- **Drive dates:** the CYD has no clock, so each vehicle's card has a **Date a drive** form: pick the drive number from the dropdown and its date from the calendar. Dates then show next to the drive numbers (first/last seen, cleared/gone) and in the JSON (`firstDate`, `lastDate`, `endedDate`). An empty date removes it.
- **Firmware updates over WiFi:** `http://honda-obd.local/update` (ElegantOTA). Upload the `Honda-OBD-<build>-firmware.bin` for your board (see [Install](#install); the app only, not a `*-factory.bin`). Settings and history are kept. An interrupted upload leaves the old firmware installed: after about 30 seconds the CYD says so, and you can try again (should the screen stay frozen, power-cycle it first). **Previous firmware** on the web page (`/rollback`) — or the home screen's **PREVIOUS** button, which asks ROLL BACK / CANCEL — boots the other OTA slot, so a bad update can be undone from a phone, or from the screen itself when the WiFi is the broken part. The web pages are not offered while the setup hotspot is up; the on-screen **PREVIOUS** button still is.
- **Back to the vehicle:** tap **VEHICLE**, or just power the CYD up in the vehicle. If WiFi never joins, the home
  screen waits and **WIFI** opens the setup page; after 3 minutes with no WiFi, no tap and no phone on the setup page, the CYD
  restarts into vehicle mode on its own and tries the vehicle again.
- **Display settings** (on the web page): **Invert colours** (for a panel that shows a negative picture) and **Rotate 180°** (USB on the left; touch follows, no recalibration needed). They take effect at once and are remembered.

Flash layout (`partitions.csv`): two 1.94 MB app slots, so `/update` can install a new version while the current one runs.

## First start

1. **Touch calibration:** tap the 5 crosshairs. Hold a finger on the screen during startup to redo it later.
2. **Adapter scan:** with the ELM327 plugged in and the key ON, the CYD scans for 10 s. If exactly one device looks like an OBD adapter it is used automatically. Otherwise, tap yours in the list. The choice is remembered.
3. It pairs using PIN `1234` or `0000` (both are tried on secured links; plain links go first, since some older adapters refuse them). The way your adapter answered on is remembered and tried first from then on. Disconnect the adapter from your phone first: it accepts one connection at a time.
4. The first protocol search can take up to 30 s. The protocol the car answers on is remembered, so later starts skip
   the search and connect right away.

On the H3, J1850 VPW is slow (10.4 kbit/s), so expect roughly 5–10 readings per second shared between all values. The Silverado's CAN bus is much faster; the ELM327 clone is then the limit. RPM and speed are polled every other request. PIDs the vehicle doesn't support are skipped and retried once a minute.

## Build / flash

PlatformIO (`platform = espressif32@6.10.0`, Arduino-ESP32 2.0.17, `partitions.csv`: two OTA app slots):

```
pio run -e cyd -t upload
```

Use your own build name from the [table](#install) instead of `cyd`, for example `pio run -e cyd2usb -t upload`.
Uploading this way keeps the saved settings and code history.

The prebuilt files in `bin/` are for the **`cyd` display only**. On Windows, `.\flash.ps1` finds the CH340 port and
flashes them with esptool. Don't use either on a `cyd2usb`, `cyd2b` or `cyd35` board.

Libraries: `bodmer/TFT_eSPI@2.5.43`, `powerbroker2/ELMDuino@3.4.1`, ElegantOTA (pinned by commit). The WiFi setup
portal is built in — no extra libraries. Trouble codes are parsed by this
project rather than by ELMduino, because ELMduino's parser assumes the CAN reply layout and misreads J1850 replies.

## Power

Plug the CYD into a USB socket or 12V USB adapter in the vehicle. Don't wire it to the OBD port's 12V pin without a proper automotive buck converter.

Many cars cut that socket's power while the engine cranks and shortly after the key is turned off. The CYD then
switches off and starts again by itself when the power is back. That is normal.
