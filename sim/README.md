# Link simulator

Runs a MurmurLRS (or stock ExpressLRS) transmitter and receiver against each other on a PC, slot by slot, over a simulated radio channel, and measures what reaches the flight controller. It reproduces issue #26: when telemetry stops for 5 seconds, MurmurLRS stops sending sticks; stock ExpressLRS does not.

## What is real and what is modelled

| Part | Source |
| --- | --- |
| Channel packing, CRC, packet layouts | Real: `src/lib/OTA/OTA.cpp`, `src/lib/CRC` |
| Encryption, tags, counter/epoch acquisition, replay window | Real: `OTA.cpp` MurmurLRS hooks, `src/lib/MurmurEncrypt` |
| Session handshake, fragment mailboxes, the 5 s downlink rule | Real: `src/lib/MurmurLink`, `src/lib/MurmurSession` |
| Packet interval, telemetry ratio, hop interval, packet size, time on air, sensitivity, timeouts | Real tables from `src/src/common.cpp`, extracted by `gen_tables.py` |
| Which packet goes out in each slot, SYNC timing, telemetry slots, RX connection states and failsafe | Modelled in `endpoint.cpp`, following `tx_main.cpp` and `rx_main.cpp`; each rule names its firmware function |
| Radio channel | Modelled in `linksim.cpp`: free-space path loss plus environment loss, shared shadowing, per-packet fading, a logistic packet-error curve around the rate's sensitivity |

Each endpoint is a shared library with its own copy of the firmware globals, so TX and RX run in one process without touching each other's state. Every decoded RC frame is compared with what the TX sent; a mismatch is counted as a channel error.

Not modelled: CPU time (so the ESP8285 interrupt budget is not tested), PFD timing drift, RF mode cycling (lock-on-first-connection is the ELRS default), dynamic power, Gemini, DVDA, MSP/MAVLink traffic, flight-controller failsafe delays, and physical boot time.

## Build and run

Needs `g++`, `make` and `python3`; no PlatformIO.

```
cd sim
make
./build/linksim --list
./build/linksim --preset v12-xr4-900 --scenario blackout --length 8
make bench          # full matrix, writes results/benchmark.md
```

The encryption key comes from `MURMUR_BINDING_PHRASE`, default the public CI fixture `ci-only-not-a-secret`. Changes under `src/` are picked up by the next `make`, so the same scenarios can check a fix.

## Presets

| Preset | Hardware | Rate |
| --- | --- | --- |
| `v12-xr4-900` | HelloRadio V12 Max (LR1121, 1 W) to RadioMaster XR4 (LR1121, 100 mW telemetry) | 900 MHz 200Hz Full |
| `v12-xr4-2g4` | same pair | 2.4 GHz 333Hz Full |
| `v12-whoop-2g4` | V12 Max at 250 mW to a whoop's onboard ELRS receiver (SX128x, 50 mW assumed) | 2.4 GHz 333Hz Full |
| `v12-xr4-900-250` | V12 Max to XR4 | 900 MHz 250Hz (8-byte packets) |

## Scenarios

| Scenario | What happens | Main options |
| --- | --- | --- |
| `blackout` | Perfect uplink; downlink cut completely for a while | `--start`, `--length` |
| `range` | Out-and-back flight to 1.3 times the uplink's 50% point | `--max-km`, `--env-loss`, `--tx-dbm`, `--rx-dbm`, `--seed` |
| `rxreboot`, `txreboot` | One endpoint restarts | `--start` |
| `downlink-loss` | Fixed random loss per direction for 10 minutes | `--dl-loss`, `--ul-loss`, `--seed` |

Common options: `--firmware murmur|stock|both`, `--tlm N` (telemetry ratio enum, 0 = Std, 5 = 1:16), `--duration`, `--csv FILE` (timeline every 100 ms), `--json`.
