# Browser ground station

`gs_web.py` talks to the SAMD21 LoRa bridge over USB and serves the ground station at http://localhost:8000.
Python standard library only.

```
python3 gs_web.py                  # first /dev/ttyACM* it finds, or pick the port in the page
python3 gs_web.py /dev/ttyACM0
```

## Before going to the lake: cache the map

The satellite map comes from Esri World Imagery and is cached in `tiles/`. There is usually no internet at the
lake, so download the area at home (latitude, longitude, radius in metres):

```
python3 gs_web.py --prefetch 44.5646,-123.2620,800
```

Without cached tiles the map still works, on a plain grid.

## The three tabs

Laid out like QGroundControl or Mission Planner: one view per job, and a toolbar on every tab with the link state,
the boat's mode and **SAFE**.

- **Boat**: the map beside one scrolling panel: mode buttons (with a second SAFE), wind and sail, heading and
  attitude, the manual rudder and sail commands (only while the boat is in a manual mode), then the boat's status
  and control. The map only views here.
- **Plan**: the same map, now editable. The panel shows the route status (what the boat is doing on its route: leg,
  next waypoint, off the line, LTP, speed), the route plan, then control. While the plan is the boat's route, its
  waypoint list fades the waypoints already reached and outlines the one the boat is sailing to.
- On **Boat** and **Plan** the command list floats over the map's top right; click its title to fold it away.
- **System**: the boat's status and control, every sensor's status (the battery with its voltage loss rate and time
  to 13.5 V), packet counts, the LoRa link, the history charts (heading, speed, wind, roll, signal and SNR at the boat
  and at the ground station, battery), the GPS track on the satellite map, and the last raw packet.

**Speed** is speed over ground worked out from the GPS fixes (the telemetry carries no speed): the distance from the
fix about 5 s earlier. GPS jitter makes it read a few tenths of a m/s when the boat is still.

The **battery estimate** fits a straight line to the pack voltage over the last 10 minutes of telemetry (2 minutes
at least) and gives its slope as the voltage loss in V/h, and the time until that line reaches 13.5 V
(`BATTERY_FLOOR_V` in `index.html`, 3.375 V a cell). LiPo voltage falls faster near empty, so treat it as a best case.

The address keeps the tab (`#boat`, `#plan`, `#system`), so a reload stays where you were. The page font is Saira,
served from `fonts/` so it works offline (SIL Open Font License, `fonts/OFL.txt`).

## Sending a route

1. On the **Plan** tab, click the map to add waypoints, in order. Drag one to move it, right-click (or ✕) to remove it.
2. Set each waypoint's **margin**: how far LTP may let the boat drift off the line on the leg that ends at that
   waypoint. It tacks back at 80% of it. **Arrive** is how close counts as reaching a waypoint. **Warning** is extra
   room past the margin: beyond margin + warning the boat gives up and switches to SAFE.
3. **Send route + AUTO**. Leg 1 starts wherever the boat is when AUTO picks the route up (the dashed line).
   **Send only** loads the route without changing the mode, so you can switch to AUTO later.

The corridor turns green once the boat has confirmed the route, and the leg it is on is highlighted.
The plan is kept in the browser, so a reload keeps it.

## How commands go out

Every command is a real command packet (`boatlink.py`). The ground station sends one packet per telemetry cycle,
right after a telemetry packet arrives, because that is when the boat's radio is listening. It resends a command
with the same seq until the boat's telemetry reports that seq in `last_cmd_seq` (up to 5 tries), and shows the
result (OK, WRONG_MODE, ...) in the Commands list. A route upload is start, one command per waypoint, commit (with a
CRC), then AUTO if asked. If the boat was busy reading the route (NONE) only the commit is sent again; if the commit
fails any other way the whole route is uploaded again, up to 3 times. The boat (ltp) reports a resent command with its
first result instead of running it twice.

**SAFE** (the red button at the toolbar's right end or under the mode buttons, or **Esc** on any tab) skips the line: it cancels every queued
command, any route upload (including its AUTO) and the command waiting for its ack, and goes out next.

The manual rudder and sail keys (q a z e d c, w s x r f v) work only on the **Boat** tab while the boat is in a mode
with manual in it (Manual, or a half-manual mode set from gs_term), the same time their buttons show. A stray key
anywhere else moves nothing.

The radio framing lives in `boatlink.build_packet()`, so error correction only needs to change that function.
Command numbers come from `../terminal/commands.h` and the telemetry layout from `../terminal/telemetry.h`.

## Testing without the boat

`sim_cm4.py` is a fake boat behind a pseudo serial port. It applies the same mode rules and route checks as the
CM7 Commander, sails a simple version of LTP, and can lose packets on purpose:

```
python3 sim_cm4.py --drop 0.2          # prints e.g. "sim serial port: /dev/pts/3"
python3 gs_web.py /dev/pts/3
```

Options: `--at LAT,LON` start position, `--wind DEG` true wind direction, `--boot-mode STANDBY|AUTO|...`.
