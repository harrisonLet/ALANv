# Product

<!-- impeccable:product-schema 1 -->

## Platform

web

## Users

- **Operator at the lake (primary).** A team member on a laptop at the shore, with the SAMD21 LoRa bridge plugged in over USB, running `ground_station/web/gs_web.py` (or `ground_station/terminal/gs_term`). They work live while the boat is moving: check that the boat is healthy, plan and send a route, switch modes, take manual control, and decide when to stop and send SAFE.
- **Teammates debugging after a field test.** They read the saved logs (`ground_station/*/log/`) and the plot and report pages that `plot_field_log.py` and `plot_log.py` produce, to find what went wrong. The LoRa range study in `LORA_LINK_TEST_PLAN.md` is an example.
- **Advisors and judges.** People outside the team who watch demos and read session reports as part of the capstone review. They were not at the lake and do not know the internals.

## Product Purpose

ALANv is an autonomous sailboat built as a senior capstone project. The ground station is how the team commands it, watches it and shows what it did. Success means:

- the boat sails a planned route on its own in AUTO;
- the operator always knows the boat's real state and whether each command reached it;
- every field test leaves evidence that teammates can debug from and advisors can understand.

## Positioning

The boat sails a wing with a tail servo. In AUTO, the Live Tack Planner (LTP) sails a corridor between waypoints that the operator sets on the map, and it falls back to SAFE when the boat leaves the corridor. Every command over LoRa is tracked: the ground station resends it until the boat reports that seq as received, and then shows the result. Both ends of the link measure each other's signal.

## Operating Context

- **Before a test:** cache satellite map tiles at home (`gs_web.py --prefetch LAT,LON,RADIUS_M`), because there is usually no internet at the lake.
- **At the lake:** plug the bridge into the laptop, run `gs_web.py` and pick the serial port in the page. Then: check the subsystems, place waypoints and set margin, arrive and warning, use "Send route + AUTO", and watch the leg, drift and command results. Each session is logged to a file.
- **After a test:** run the plot scripts on the log to get PNGs and an `index.html` session report.
- **Without the boat:** `sim_cm4.py` is a fake boat on a pseudo serial port. It can drop packets on purpose.
- **The link is lossy and asymmetric.** On 2026-11-24, telemetry reached about 250 m but commands stopped at about 150–190 m on the water. A command can fail silently, so the UI has to show whether the boat heard it.

## Capabilities and Constraints

- **Hard constraints (confirmed):**
  - Works offline at the lake once tiles are cached.
  - Readable on a laptop screen in bright sun.
  - Commands are fast to send and hard to get wrong. Sending the wrong mode (e.g. AUTO instead of SAFE) to a moving boat is costly.
- **Current implementation (not confirmed as a hard constraint):** a Python standard-library server, with a single `index.html` plus `map.js` and no build step. Command and telemetry layouts are read from `ground_station/terminal/commands.h` and `telemetry.h`, so those C headers stay the single source of truth.
- **Terminology:**
  - **Modes:** STANDBY, AUTO, SAFE, FULL_MAN, FULL_SEMI and the mixed modes (e.g. AUTO_SAIL_MAN_RUDDER, SEMI_RUDDER_AUTO_SAIL).
  - **Route terms:** LTP, leg, route segment, waypoint, margin (corridor half-width), arrive, warning, drift (off the line), point of sail.
  - **Command terms:** seq and `last_cmd_seq`. Command results are OK, NONE, UNSUPPORTED, BAD_LEN, BAD_VALUE, TOO_MANY, INCOMPLETE, BAD_CRC and WRONG_MODE.
  - **Subsystems:** battery, sail encoder, wind vane, GPS, IMU, orientation, LoRa link.

## Brand Commitments

The name is **ALANv** ("ALANv Ground Station"; session reports say "ALAN session"). There is no logo or other identity asset in the repo, and no voice was confirmed.

The team's colours are **white and orange** (confirmed by the team, 2026-12-07). No exact orange is specified. The ground station uses `--brand: #b54f00`, the deepest orange that still reads at 4.5:1 on its panels in sun. It is the colour of the "ALANv" wordmark, the active-tab underline, the section titles and the boat itself. Purple stays the colour for the desired heading and primary actions, and red is for SAFE.

The typeface is **Saira**, self-hosted for offline use (confirmed by the team, 2026-12-07). Its stencil cut, Saira Stencil One, is used only for the ALANv wordmark, like lettering on a hull.

## Evidence on Hand

- Field logs: `ground_station/web/log/gs_log_20261124_*.txt`, `ground_station/terminal/log/gs_log_20261118_160241/`.
- Plots from the 2026-11-24 field test: `ground_station/web/log/plots_20261124/` (34 PNGs: route map, cross-track error, heading tracking, link and coverage).
- A session report page: `ground_station/terminal/log/gs_log_20261118_160241/gs_log_20261118_160241_plots/index.html`.
- The LoRa link measurements and suspects: `LORA_LINK_TEST_PLAN.md`.
- **Not on hand, do not fabricate:** a full autonomous route completion, range or speed figures beyond what the logs show, team photos, and sponsor or university branding.

## Product Principles

1. **The boat's state beats the plan.** Show what the boat reported, how old that report is, and whether it heard the last command, before showing what we intended.
2. **A wrong command costs more than a slow one.** The controls for a moving boat make the dangerous action deliberate, while SAFE stays immediate.
3. **Built for the shore, not the desk.** It has to work offline, in sun glare, on one laptop, with a lossy radio.
4. **Every session leaves evidence.** Logs, plots and reports should let someone who wasn't there understand what happened.

## Accessibility & Inclusion

- Readable in direct sunlight on a laptop: contrast and type size have to hold up outdoors.
- State is never shown by color alone (ok/warn/fail, link health, command results), because glare washes out hue.
