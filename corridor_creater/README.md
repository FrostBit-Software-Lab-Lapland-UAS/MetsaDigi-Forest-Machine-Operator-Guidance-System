# Corridor creator button (ESP32)

Firmware for the physical corridor start/stop button. Built with PlatformIO and
micro-ROS over WiFi, following the same shape as
[AI.R-Autonomous_Robot/Firmware/Trigger](https://github.com/Lapland-Robotics/AI.R-Autonomous_Robot/tree/main/Firmware/Trigger).

## What it does

| Direction | Topic | Type | Meaning |
|---|---|---|---|
| publish | `/corridor_creator` | `std_msgs/String` | `"start"` or `"end"` on each button press |
| subscribe | `/corridor_ack` | `std_msgs/Bool` | 5 Hz state heartbeat from path-assistant; drives the LED |

A press sends `"end"` if the ack says a corridor is being recorded, otherwise
`"start"`. The decision comes from the ack rather than a local toggle flag, so
the button re-syncs by itself after a reset or a dropped connection instead of
drifting out of phase with the server.

LED: **solid** while recording, **off** while idle, **blinking** when no ack has
arrived for 1 s (five missed beats) — i.e. the agent or the server is down.

## Wiring

Four wires total: two for the switch, two for the lamp. Pins are `#define`s at
the top of `include/main.hpp`.

### Button — 2 wires, no polarity

| Wire | Goes to |
|---|---|
| 1 | GPIO 21 |
| 2 | GND |

That is the whole circuit. `INPUT_PULLUP` holds the pin at 3.3 V while the
switch is open, and pressing shorts it to GND — which is why the firmware treats
`LOW` as pressed. No external pull-up or pull-down resistor is needed.

### LED — 2 wires, polarity matters

**If it is a plain 3.3 V LED** — drive it straight from the pin:

| Wire | Goes to |
|---|---|
| anode (+, longer leg) | GPIO 22 via a 220 Ohm resistor |
| cathode (-) | GND |

### Pin choice

GPIO 21 and 22 are ordinary I/O on the ESP32 — not strapping pins, so they do
not affect boot. If you move them, avoid GPIO 0, 2, 12 and 15 (strapping) and
GPIO 34-39 (input-only, and they have no internal pull-up, so the button would
need an external one).

## Setup

```bash
cp include/wifi_secrets.h.example include/wifi_secrets.h
# then edit SSID, password, and the agent's IP
```

`include/wifi_secrets.h` is git-ignored so real credentials are never committed.

## Build and flash

```bash
pio run                 # build
pio run --target upload # flash
pio device monitor       # serial log at 115200
```

## Running the agent

On the machine running path-assistant (`agent_ip` must point at it):

```bash
docker run -it --rm --net=host microros/micro-ros-agent:humble udp4 --port 8888
```

## Checking it works

```bash
ros2 topic echo /corridor_ack       # steady false, flips to true after a press
ros2 topic echo /corridor_creator   # "start" then "end" on alternate presses
ros2 topic hz /corridor_ack         # should read ~5
```
