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
curl -d "boost=1&boostslope=0.5&boostms=10000" -X POST espresso.local/set
```

Save current settings to EEPROM:

```
curl -X POST espresso.local/save
```

Temporary steam temperature (duration in seconds, max 20 minutes), or cancel:

```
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
| `Ready` | Within 2 °F of the brew setpoint for 60 s |
| `Slope` | Temperature rate of change, °F/s |
| `Fault`, `SensorFault` | Latched fault reason; MAX31865 fault code (255 = implausible reading) |
| `TuneState`, `TuneKu`, `TunePu` | Autotune state and measured ultimate gain/period |
| `LoopMaxMs`, `Rssi`, `Settings`, `Version` | Diagnostics; `Settings` is `eeprom` or `defaults` |

`espresso/availability` is `online`/`offline` (retained, with last will) so
Home Assistant shows the sensors as unavailable when the machine is off.

## Behaviour

**Control loop.** The RTD is read once every 500 ms and the PID runs with the
real elapsed time, so Ki (1/s) and Kd (s) mean what they say. The SSR is
time-proportioned over a 5 s window.

**Brew boost.** When the boiler is near the setpoint and the temperature
falls faster than `boostslope` °F/s (a shot pulling cold water in), the heater
runs at 100 % for up to `boostms`, then hands back to the PID at its pre-shot
output. Set `BREW_SENSE_PIN` to use a pump/brew-switch input (e.g. an
optocoupler, active low) instead of slope detection. Disable with `boost=0`.

**Steam.** `/steam` runs bang-bang control with 5 °F hysteresis and turns the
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
216 °F, Kp 4.5, Ki 0.037, Kd 0.68, beta 0, brew boost on. Those gains match
how v1 actually behaved (v1 never applied stored gains, and ran its PID with a
~170 ms loop while configured for 50 ms). Nothing is written to EEPROM until
`POST /save`.

## Tuning

`plot.py` plots temperature, output and PID terms live from MQTT and can log
to CSV:

```
pip install paho-mqtt matplotlib
python plot.py --host <broker ip> --csv run.csv
```

Suggested order:

1. Let the boiler settle at the brew setpoint (`Ready` true), then run
   `/autotunestart`. It needs 4–5 oscillation cycles, typically 5–15 minutes,
   with `Mode` back to `pid` and `TuneState` `done` when finished. Check the
   new gains in `/json`, then `POST /save`.
2. Optionally try `beta` around 0.1–0.2 for a faster final approach (in
   simulation 0.2 reached temperature ~2 min sooner without overshoot, 0.3
   overshot ~2 °F and 0.5 ~8 °F).
3. Adjust `boostslope`/`boostms` against a few shots.
