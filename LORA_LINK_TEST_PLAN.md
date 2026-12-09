# LoRa link test plan

Why commands stop reaching the boat long before telemetry stops reaching the ground station, and the tests that find out.

## What the 2026-11-24 field test showed

From the gs_web logs (`ground_station/web/log/gs_log_20261124_151620.txt` on the water, `..._160953.txt` on land):

- Telemetry (boat → ground station) kept arriving to about 210–260 m. Commands (ground station → boat) stopped at about 150–190 m on the water and 20–50 m on land.
- The signal the boat measured from the ground station, against what healthy hardware should give with these settings (17 dBm, 2 dBi antennas, 1 m and 1.5 m above water):

  | Distance | Expected at the boat | Measured | Missing |
  |---|---|---|---|
  | 10 m | about −31 dBm | −87 dBm | ~56 dB |
  | 50 m | about −43 dBm | −85 dBm | ~42 dB |
  | 150 m | about −63 dBm | −115 dBm | ~52 dB |
  | 250 m | about −71 dBm | −120 dBm | ~49 dB |

  With healthy hardware this link should reach about 4 km over water. The missing 40–55 dB (more, with the 10 dBi boat whip) cuts that to the ~250 m we saw. It is already missing at 10 m, so it is the hardware, not the water or the distance.
- The boat's receiver noise floor: −110 to −117 dBm on the bench, a median of −103 dBm on the water and −90 dBm on land, all on LiPo power. It did not change with distance from the ground station or with servo movement. Every dB of noise needs a dB more signal, and it only hurts commands, which is why they fail first.
- The boat's radio reset itself 3 times on the water (15:30, 15:41, 15:42). The CM4 re-init recovered it each time; the cause (power or connection to the module) is still there.

## Suspects

1. **Ground station antenna.** An unknown stock-room antenna. A wrong-band antenna (2.4 GHz WiFi, 433 MHz) still works at short range, just 10–30+ dB down. WiFi antennas are usually RP-SMA, which on an SMA jack makes no centre contact at all.
2. **Boat noise from the mast coax.** The coax to the mast-top whip runs beside the tail servo cable for half its length. A whip with no ground plane uses the outside of the coax shield as half of the antenna, so noise coupled onto the shield goes straight into the receiver.
3. **Ground station placement.** The bridge plugs straight into a laptop USB 3.0 port with the antenna beside the laptop. USB 3.0 and the laptop are noise sources, and the laptop body detunes a nearby antenna.
4. **Settings.** The bridge sent with coding rate 4/5 (the boat uses 4/7). Both radios send at 17 dBm, the most the radio allows continuously (see Test 5).

## Where to read the numbers

The boat reports the ground station's signal in every telemetry packet (gs_web shows the raw values; the log has every packet):

| Field | Meaning | Healthy |
|---|---|---|
| `rx_last_rssi` | Signal of the last ground station packet the boat heard, dBm | better than −50 at 3 m |
| `rx_last_snr` | Its SNR, dB (tops out around +10) | above −5 at the edge of range |
| `rx_noise` | Boat's noise floor, sampled once a second, dBm | −108 or lower |
| `rx_ok`, `rx_crc_err` | Good and corrupted packets the boat received (counters) | `rx_ok` +1 per heartbeat |
| `rx_age_s` | Seconds since the boat last heard the ground station | 0–1 |

The bridge reports the other direction: after each packet it forwards, it adds its own RSSI, SNR and noise floor for it (bridge firmware from the commit that added this, so reflash it). gs_web shows both ends in the **LoRa link** card, "at boat" and "at GS", and `plot_field_log.py` draws both on graphs 24 and 31.

## Setup for every bench test

- Boat on LiPo, fully assembled, mast and coax routed exactly as in the field.
- gs_web running with heartbeats on, boat in STANDBY (no link timeout, so it can't drop to SAFE).
- Boat and ground station 3 m apart, clear line of sight, the same spots every time.
- For each step, read `rx_last_rssi` and `rx_noise` for about 20 s and write down the median. Change one thing per step.

## Test 1: ground station antenna

1. Look inside the antenna's connector. A **pin** in the middle is SMA (correct). A **hole** is RP-SMA (wrong for an SMA jack).
2. Look for markings: "2.4G", "WiFi", "2400" or "433" mean the wrong band; "868/915", "LoRa" or "GSM 900" are fine.
3. Unscrew the antenna and read `rx_last_rssi` again. A working antenna path drops it by 20–40 dB. If it barely changes, the antenna (or its connector or pigtail) isn't doing anything.
4. Free reference antenna: push an 8.2 cm straight piece of solid wire into the SMA jack's centre hole (a rough quarter-wave 915 MHz antenna) and read again.

**Pass:** the antenna beats the wire, and `rx_last_rssi` at 3 m is better than −50 dBm.
**Fix if not:** a known 915 MHz antenna, 3–6 dBi.

## Test 2: boat antenna path

1. Same removal test as Test 1 step 3, on the boat's antenna.
2. Check the u.FL plug on the radio module is clicked fully home, and the SMA has a pin on one side and a hole on the other.
3. Take the mast coax out and test it with a multimeter: centre to centre should beep, centre to shield should be open. Flex the cable along its length while measuring.

**Pass:** removing the boat antenna drops `rx_last_rssi` by 20 dB or more, and the coax tests clean while flexed.

## Test 3: boat noise source

1. With everything as in the field, write down `rx_noise`.
2. Unplug the tail servo, then read again. Plug it back in, unplug the rudder servo, then read again.
3. If either drops `rx_noise` by 10 dB or more: move the coax away from the servo cable (cross it at right angles where they must meet), clip ferrites onto the servo cable and onto the coax just below the antenna, and measure again.
4. If nothing changes it on the bench, the field noise comes from the site. Check it at the launch site before the next run: boat assembled and still, read `rx_noise`.

**Pass:** `rx_noise` at −108 dBm or lower with both servos connected.

## Test 4: ground station placement

1. Put the bridge on a 1–2 m USB extension, from a USB 2.0 port if the laptop has one.
2. Mount the antenna vertically on a pole, 2–3 m up and away from the laptop.
3. Measure at 3 m as before, then use this setup for the range test.

Height helps both directions: about +6 dB each time it doubles.

## Test 5: bridge firmware settings

Done: the bridge sends with coding rate 4/7, matching the boat (`LoRa.setCodingRate4(7)` in `src/main.cpp`).

Keep transmit power at 17 dBm on both radios: `LoRa.setTxPower(17)` on the bridge, `RegPaConfig` = 0xFF in the boat's `CM4/App/Src/lora.c` (on master). The SX1276 datasheet (Rev. 7, section 3.4.3, Table 35) allows continuous transmission only up to +17 dBm on PA_BOOST; +20 dBm is limited to a 1% duty cycle and a VSWR of 3:1 at most. The bridge's heartbeat (5 bytes every second, about 35 ms on air) is a 3.5% duty cycle and the boat's telemetry (81 bytes every second, about 171 ms) about 17%, so 20 dBm would be out of spec on both.

## Test 6: range test (repeatable)

1. Ground station fixed, antenna on its pole. Note the time.
2. Boat in STANDBY, carried or driven away along a line with clear line of sight to the ground station.
3. Stop every 50 m for 30 s. gs_web logs everything automatically.
4. Afterwards, from the log: the share of ground station packets the boat received (`rx_ok` gain against packets sent), `rx_last_rssi`, `rx_last_snr` and `rx_noise` against distance.

**Pass:** commands acknowledged at 500 m or more (healthy hardware should manage several km).
**Baseline (2026-11-24):** commands failed at about 150–190 m on the water and 20–50 m on land.

## Order

Test 1 → 2 → 3 → 4 → 5 → 6. Each one changes a single thing, so its effect can be read off on its own.

## Results

| Date | Test / step | Change | `rx_last_rssi` (dBm) | `rx_noise` (dBm) | Notes |
|---|---|---|---|---|---|
| 2026-12-03 | Test 1 (fix) | GS antenna: u.FL→RP-SMA adapter + SMA antenna replaced with an RP-SMA whip. Lab, 1 m | −56 (median) | −110 | SNR +11.5. 361/368 heartbeats, 368/368 telemetry; the 7 losses were a burst of CRC errors at full SNR (likely lab interference) |
| 2026-12-03 | Walk test, on land | Same, outdoors, boat carried away and back, max ~100 m | ~100 m: −85 to −95 · 45 m: −70 · 19 m: −67 | −95 to −104 | 290/292 heartbeats, 307/310 telemetry, no radio resets. Commands now work at ~100 m on land (baseline 20–50 m) but RSSI is still ~30 dB below the model (−56 at 100 m). Noise is 6–15 dB above the lab |
| 2026-12-08 | Water, run 1 (10:56–11:14), out to 132 m | GS antenna taped to the back of the laptop, 1.5 m up | 50–75 m: −87 · 75–100 m: −109 · 100–125 m: −112 · 125–150 m: −113 | −111 (median) | Boat SNR about 0 dB past 75 m (lowest −12). GS heard the boat at −79 to −103. 1068/1073 heartbeats, 9/9 commands acknowledged. Turned back at ~130 m as the signal faded |
| 2026-12-08 | Water, run 2 (11:14–11:36), out to 195 m | GS antenna tucked in a beanie, not touching metal, 1.5 m up | 50–75 m: −71 · 75–100 m: −82 · 100–125 m: −77 · 125–150 m: −86 · 150–200 m: −90 | −112 (median) | 16–35 dB better than run 1 at the same distance, in both directions; boat SNR never below +3. 1254/1255 heartbeats, 35/35 commands acknowledged. In both runs the boat heard the GS ~10 dB weaker than the GS heard the boat, even up close, with both radios at 17 dBm |
| 2026-12-08 | Drive test, on land (15:06–15:21) | Boat parked at the bottom of Presidents Circle, GS driven toward 400 S & University St twice: once with the antenna on the laptop, once off it (which drive was which isn't recorded) | about −100 at both ends when the link dropped | −102 (median; GS −103) | Link lost at the same spot on both drives (76 s, then ~47 s), at SNR −4 to −9 at both ends: a line-of-sight block. No GPS on the GS, so no distances |

## Later, once the hardware is fixed

- **More margin on both sides:** 125 kHz bandwidth (+3 dB, twice the airtime) or SF9 (+2.5 dB, about 1.8× the airtime). Both radios must change together.
- **Boat antenna:** a 10 dBi omni has a flat pattern only about 10–15° thick, so when the boat heels 15–20° the shore can fall outside it. A 3–5 dBi whip is usually better on a sailboat.
- **Ground station antenna upgrade:** a 5–8 dBi omni, or a Yagi aimed at the lake, on the pole.
