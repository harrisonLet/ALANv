# ALAN: Autonomous Long-Range Aquatic Navigation

ALAN is an autonomous sailboat. It sails between waypoints sent from a laptop ground station over a 915 MHz LoRa
link. Manual and semi-autonomous modes let an operator take over the rudder, the sail or both at any time. The boat
has a fiberglass hull, a bulbed fin keel, a spade rudder and a self-trimming rigid wingsail with a tail. A dual-core
STM32H755 runs it.

In field tests the boat held its heading targets with a mean error of 4 to 8°. It delivered 95.9% of telemetry
packets at ranges up to 228 m, and the tack planner sailed it to four waypoints without operator input.

**The project is complete and this repository is no longer maintained.** For the full design and test results, read
the final report: [`docs/4710_final_report/ALAN_Autonomous_Long_Range_Aquatic_Navigation_Vessel_Final_Report.pdf`](docs/4710_final_report/ALAN_Autonomous_Long_Range_Aquatic_Navigation_Vessel_Final_Report.pdf).

## How it works

```
Ground station ⇄ LoRa bridge ⇄ CM4 (bare-metal) ⇄ IPC ⇄ CM7 (FreeRTOS)
```

- **LoRa bridge:** a SparkFun SAMD21 Pro RF that passes bytes between the laptop's USB port and the 915 MHz radio link.
  Its firmware is in `ground_station/bridge/`. All protocol logic runs on the laptop.
- **CM4 (bare-metal):** only runs the LoRa radio. It sends one telemetry packet per second and passes received
  commands to the CM7.
- **Inter-Processor Communication (IPC):** the cores share SRAM4, laid out in `Common/Inc/ipc.h`. The CM7 writes a
  telemetry record there and the CM4 reads it. The CM4 pushes commands into a ring there and the CM7 pops them.
- **CM7 (FreeRTOS):** does all the sailing. It runs the sensor tasks, orientation fusion, the heading and sail PIDs,
  the live sail planner (LSP) and live tack planner (LTP). It also runs one arbiter per servo, fault handling, and the
  commander that switches operating modes.

## Repository map

| Path | Contents |
|---|---|
| `CM7/App/` | Main firmware. File names give the role: `sensor*`, `fusion*`, `pid*`, `servo*`, `arbiter*`, `navigation*`, `commander`, `telemetry`, `console` (serial debug commands) |
| `CM7/Test/navigation/` | Unit tests for the navigation code that run on a PC |
| `CM4/App/` | LoRa driver, telemetry transmit, and the CM4 side of the IPC |
| `Common/` | Code and data types shared by both cores. `Inc/shared_configuration.h` holds the compile-time switches (which sensors run, debug output) |
| `CM4/Core/`, `CM7/Core/` | STM32CubeMX startup code, `main.c`, and `stm32h7xx_hal_conf.h` (which HAL modules are compiled) |
| `Drivers/`, `Middlewares/` | Vendor code: ST HAL, CMSIS, FreeRTOS |
| `ground_station/web/` | Browser ground station (`gs_web.py`), field-test log plotter, a simulated boat for testing without hardware, and the field-test logs in `log/`. See [its README](ground_station/web/README.md) |
| `ground_station/bridge/` | Firmware for the SAMD21 LoRa bridge (PlatformIO project) |
| `ground_station/terminal/` | Terminal ground station (`gs_term.c`), its log plotter, and the packet headers both ground stations decode with |
| `sim/` | Simulator: the real CM7 firmware in Renode, a boat physics model, and a 3D browser dashboard. See [its README](sim/README.md) |
| `Console/` | Browser viewer for the board's serial debug output, with plug-in parsers in `extractors/` |
| `hardware/` | KiCad schematic and PCB |
| `docs/` | Final report (`4710_final_report/`), project proposal (`3992_final/`), component datasheets (`Manuals/`) |
| `PROJECT.md`, `softwareplan.txt` | Original project plan and goals, kept for history |
| `build.sh`, `CMakeLists.txt`, `*.cmake`, `Autonomous_Sailboat.ioc` | Build system and the CubeMX project |

## Build and flash

### Boat

`build.sh` is a bash script. Its setup step uses `apt`, so it expects Debian or Ubuntu. Connect the board's ST-LINK
over USB before flashing.

```bash
./build.sh -s              # install the toolchain and configure both cores (run once)
./build.sh cm4 cm7 -b -f   # build and flash both cores
./build.sh --help          # all options
```

If a build fails on a missing HAL function, enable that module in the core's `Core/Inc/stm32h7xx_hal_conf.h`.

### LoRa bridge

The bridge firmware builds with [PlatformIO](https://platformio.org), which fetches the board support and libraries
on the first build.

1. Install PlatformIO: `pip install platformio` (or `brew install platformio`).
2. Connect the SparkFun SAMD21 Pro RF over USB, turn it on, and press its `RST` button twice to enter the bootloader.
3. Build and flash:

```bash
pio run -d ground_station/bridge -t upload
```

## Running the other tools

```bash
make -C CM7/Test/navigation                  # navigation unit tests (any host gcc)
python3 ground_station/web/gs_web.py         # ground station at http://localhost:8000
python3 sim/dashboard/server.py              # simulator at http://localhost:8080
```

## Debug output

The ST-LINK USB connection also provides a serial port at 115200 baud:

```bash
screen $(ls /dev/ttyACM* | head -1) 115200   # quit with Ctrl-A, k, y
python3 Console/console.py /dev/ttyACM0      # or the browser viewer at http://localhost:8001 (needs pyserial)
```
