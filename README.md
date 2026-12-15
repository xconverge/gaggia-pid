# gaggia-pid

ESP8266 PID controller for a Gaggia Classic espresso machine: MAX31865 + PT100
RTD for temperature, SSR on the heater, HTTP + MQTT for control and telemetry.
All temperatures are in °F.

## Building

Arduino IDE (or arduino-cli) with the ESP8266 core and these libraries:

- Adafruit MAX31865
- ArduinoJson (v6 or v7)
- MQTT by Joel Gaehwiler (256dpi/arduino-mqtt)

v2 no longer uses the `PID` or `PID_AutoTune` libraries.

Copy `project/secrets.h.template` to `project/secrets.h` and fill it in.

The controller is reachable at `http://espresso.local` (mDNS) or its IP.

The first flash has to be over USB. After that, firmware can be uploaded over
WiFi (see below).

## Firmware updates over WiFi

With `OTA_PASSWORD` set in `secrets.h`, the controller accepts firmware at
`/update` (user `admin`). In the Arduino IDE use *Sketch → Export Compiled
Binary*, then:

```
curl -u admin:<OTA_PASSWORD> -F "firmware=@project/build/esp8266.esp8266.nodemcuv2/project.ino.bin" \
  http://<controller ip>/update
```

or open `http://<controller ip>/update` in a browser. The exact build folder
depends on the board selected. The heater is switched off while the image is
written, and the controller reboots into the new firmware; check `Version`
in `/json`.

This needs only HTTP access to the controller, so it works across
subnets/VLANs where ArduinoOTA's mDNS discovery and callback connection
don't. A build that crashes on boot can't be fixed this way; that needs USB
again, so run the tests (below) before uploading. The board's flash layout
must leave room for a second image (any 4 MB ESP8266 option does).

## HTTP API

Status:

```
curl espresso.local/json
```

Change settings. Any subset of parameters; all are validated and nothing is
applied if any is invalid. Changes are live immediately but not persisted:

```
curl -d "setpoint=200" -X POST espresso.local/set
curl -d "kp=4.5&ki=0.037&kd=0.68" -X POST espresso.local/set
curl -d "beta=0.3" -X POST espresso.local/set           # 0 = P on measurement, 1 = P on error
curl -d "boost=1&boostslope=0.5&boostms=3000" -X POST espresso.local/set
curl -d "warmup=15" -X POST espresso.local/set          # minutes before Ready (0-60)
curl -d "steamsetpoint=295&steamtime=300" -X POST espresso.local/set  # steam defaults
```

Save current settings to EEPROM:

```
curl -X POST espresso.local/save
```

Temporary steam temperature (duration in seconds, max 20 minutes), or cancel.
Either argument can be left out to use the saved `steamsetpoint` /
`steamtime` (default 295 °F for 300 s):

```
curl -X POST espresso.local/steam
curl -d "setpoint=295&duration=120" -X POST espresso.local/steam
curl -d "cancel=1" -X POST espresso.local/steam
```

Autotune (start from steady state at the brew setpoint; gains are applied when
it finishes, then `/save` to keep them):

```
curl -d "step=25&noise=0.5" -X POST espresso.local/autotunestart
curl -X POST espresso.local/autotunestop
```

Clear a latched fault:

```
curl -X POST espresso.local/reset
```

## Status fields

`/json` and the `espresso/status` MQTT topic (published every second):

| Field | Meaning |
| --- | --- |
| `ActualTemp`, `Setpoint`, `BrewSetpoint` | Boiler temp, active setpoint (steam target while steaming), brew setpoint |
| `Output`, `Heater` | Heater duty 0–100 % and current SSR state |
| `P`, `I`, `D` | PID terms (with `beta = 0`, the proportional action lives in `I`) |
| `Mode` | `pid`, `brew_boost`, `steam`, `autotune`, `fault`, `sensor_fault` |
| `Ready` | Within 2 °F of the brew setpoint for 60 s, and warm-up done |
| `WarmupRemaining`, `WarmupMin` | Seconds of warm-up left; warm-up setting in minutes |
| `SteamSetpoint`, `SteamTime` | Saved steam target and duration (s) |
| `Shots`, `LastShotDrop`, `LastShotRecoverS`, `LastShotOvershoot` | Shots since power-on and the last shot's summary |
| `Slope` | Temperature rate of change, °F/s |
| `Fault`, `SensorFault` | Latched fault reason; MAX31865 fault code (255 = implausible reading) |
| `TuneState`, `TuneKu`, `TunePu` | Autotune state and measured ultimate gain/period |
| `LoopMaxMs`, `Rssi`, `Settings`, `Version` | Diagnostics; `Settings` is `eeprom` or `defaults` |

`espresso/availability` is `online`/`offline` (retained, with last will) so
Home Assistant shows the entities as unavailable when the machine is off.

`espresso/shot` gets one message per shot, sent once the boiler has recovered
and been watched for overshoot for 90 s (or after 5 minutes if it never
recovers):

```json
{"Shot":3,"Uptime":1508,"Setpoint":216,"StartTemp":213.5,"MinTemp":201.2,
 "Drop":12.3,"RecoverS":95.5,"Overshoot":1.0,"Boosted":true,"BoostS":3}
```

`RecoverS` is the time from detection until the boiler is back within 1 °F of
the setpoint (-1 if it never was). Shots aren't counted across power cycles;
use a Home Assistant counter on this topic for backflush/descale reminders.

## Home Assistant

The controller announces itself through MQTT discovery each time it connects
to the broker, so with the MQTT integration set up there is no YAML to add:
an **Espresso** device appears with these entities.

| Entity | |
| --- | --- |
| `sensor.espresso_boiler_temperature` | Boiler temperature |
| `sensor.espresso_setpoint` | Active setpoint (steam target while steaming) |
| `sensor.espresso_heater_output` | Heater duty, % |
| `sensor.espresso_mode` | `pid`, `brew_boost`, `steam`, ... |
| `binary_sensor.espresso_ready` | Ready to brew |
| `sensor.espresso_shots`, `sensor.espresso_last_shot_drop` | Shots since power-on; last shot's drop, with the full shot event as attributes |
| `number.espresso_brew_setpoint` | Brew setpoint control. Saved to EEPROM straight away, unlike `/set` (this also saves any unsaved `/set` changes) |
| `switch.espresso_steam` | On starts a steam cycle with the saved `steamsetpoint`/`steamtime`, off cancels it; shows on while steaming |
| `sensor.espresso_uptime`, `sensor.espresso_wifi_signal`, `sensor.espresso_fault` | Diagnostics |

The controls use the `espresso/set/setpoint` (°F) and `espresso/set/steam`
(`ON`/`OFF`) topics, which anything else can publish to as well. Don't
publish them retained: a retained `ON` would start steam on every reconnect.

`homeassistant/card.yaml` is a dashboard card for these entities.

## Behaviour

**Control loop.** The RTD is read once every 500 ms and the PID runs with the
real elapsed time, so Ki (1/s) and Kd (s) mean what they say. The SSR is
time-proportioned over a 5 s window.

**Shot detection and brew boost.** A shot is detected when the boiler is
within 15 °F below to 2 °F above the setpoint and the temperature falls
faster than `boostslope` °F/s (cold water coming in). The slope is measured
over one 5 s heater window, so the heater's own on/off ripple doesn't count.
One pull is one shot: no new shot starts within 60 s of the last. Back-to-back
shots further apart each count.

Brew boost is **off by default**. With `boost=1`, the heater runs at 100 % for
up to `boostms` (default 3 s) when a shot is detected, ending early once the
boiler is rising fast enough to reach the setpoint on the element's stored
heat, then hands back to the PID at its pre-shot output. On a Gaggia Classic
the boiler reacts within seconds: the original 10 s boost overshot by ~10 °F
and, with water still flowing, retriggered itself up to 234 °F. Without boost
the PID recovers on its own; only turn it on after checking a few
`espresso/shot` events.

If a pump/brew-switch input is wired (e.g. an optocoupler, active low), set
`BREW_SENSE_PIN` in the sketch or `#define` it in `secrets.h`. Each time the
pump switches on is then one shot, and the temperature slope isn't used.

**Ready and warm-up.** The boiler gets to temperature well before the group
head does. `Ready` stays false until `warmup` minutes (default 15) after
power-on, unless the boiler was already within 30 °F of the setpoint at
power-on (the machine was on recently).

**Steam.** `/steam` and the Home Assistant switch run bang-bang control with 5 °F hysteresis and turns the
heater off early based on the rise rate. The machine's physical steam switch
bypasses the SSR entirely, so when it's used the controller just watches.

**Safety.**

- Heater off at or above 315 °F, on any sensor fault, and on readings outside 32–400 °F.
- If the heater runs at ≥ 90 % for 5 minutes and the temperature rises less
  than 5 °F, the sensor is assumed detached and the heater is latched off
  until `/reset` or a power cycle. A continuous 5-minute hot-water draw could
  also trip this.
- WiFi and MQTT never block temperature control; both reconnect on their own.
- Settings in EEPROM carry a magic number, version and CRC, and are range
  checked; anything invalid falls back to defaults.

**Hardware note.** The relay is on GPIO0 (D3), a boot-mode strapping pin that
is pulled high during reset. With an active-high SSR the heater can be on for
the moment between reset and `setup()`.

## First boot

v2 uses a new EEPROM format (magic number, version, CRC). Anything else in
EEPROM, including v1 data, is ignored and the defaults are used: setpoint
216 °F, Kp 4.5, Ki 0.037, Kd 0.68, beta 0, brew boost off, warm-up 15 min,
steam 295 °F for 300 s. Those gains match how v1 actually behaved (v1 never
applied stored gains, and ran its PID with a ~170 ms loop while configured for
50 ms). Nothing is written to EEPROM until `POST /save` or a setpoint change
from Home Assistant.

If you used the v1 Home Assistant YAML (`espresso_sensor_mqtt.yaml` /
`espresso_sensor_rest.yaml`), remove those sensors from `configuration.yaml`;
the discovered entities replace them, under new entity ids.

## Tuning

`plot.py` plots temperature, output and PID terms live from MQTT and can log
to CSV:

```
pip install paho-mqtt matplotlib
python plot.py --host <broker ip> --csv run.csv
```

Suggested order:

1. Let the boiler settle at the brew setpoint (`Ready` true), then run
   `/autotunestart`. Don't pull water while it runs. It needs 4–5 oscillation
   cycles; on a Gaggia Classic (30 s period) that's about 3 minutes. `Mode`
   goes back to `pid` and `TuneState` to `done` when finished. Check the new
   gains in `/json`, then `POST /save`.
2. Optionally try a small `beta` (0.1–0.3) for a faster final approach, and
   watch for overshoot.
3. Pull a few shots (or water) and check the `espresso/shot` events. If the
   drop is too deep, try `boost=1` with a short `boostms` and work up; the
   goal is a lower `Drop` with `Overshoot` near 0.

## Tests

`test/` compiles the real sketch on your computer against small stand-ins
for the Arduino libraries and runs it against a thermal model of the boiler:
heat-up, warm-up, shots with and without boost, a water pull with boost
(the real-machine retrigger), back-to-back shots,
pump-sense shots, steam (endpoint and physical switch), runaway and sensor
faults, autotune, settings validation and the firmware-upload heater cut-off.

```
make -C test
```

Takes a few seconds and needs only a C++17 compiler. The model is fitted to
one real Gaggia Classic (relay autotune period and gain, holding duty, a
heat-up and a water pull), so it catches logic mistakes and gross tuning
problems rather than predicting exact temperatures.

GitHub Actions (`.github/workflows/build.yml`) runs these and an
`arduino-cli` compile for the ESP8266 on every push. That compile uses the
template `secrets.h` and is only a build check; no binary is published.
