# Test plan for one test session (about 45 minutes)

**Before anything:** tag the current working state on GitHub (`good-1`, see HANDOFF.md "Versioning"), then upload the new files.

## Setup
1. Build both workflows (Inferno + ASIO). Download **result** and **asio/stageB**.
2. Close OSM/Smaart and the bridge. `uninstall.bat` (old stageB) -> `install.bat` (new stageB), as Administrator.
3. PA muted, scene saved, direct cable, Wi-Fi off. Run `firewall.bat` once.

## Run 0 - smoke test (5 min, defaults)
Start the bridge (ASIO mode), PTP green, subscribe RX 1, generator on in OSM.
Expected: "ASIO host connected", RX meters move, `blocks` grows, `silent` stays close to 0.
Press **Copy diagnostics** and paste it in the chat.

## Run 1..3 - change ONE setting per run (10 min each), then Copy diagnostics
| Run | Setting changed (Settings panel) | What it tests |
|---|---|---|
| 1 | defaults (poll) | baseline |
| 2 | ASIO reader wake-up = **event** (restart the bridge) | TX timing jitter |
| 3 | Dante -> ASIO drift = **legacy** (restart) | RX drift algorithm |

## What to read
- `timing error` (ms) and `peak`: after 1 minute press *Reset counters*; at the end the peak should be < 3 ms.
- `input queue`, `underruns`, `rate`: should vary a little around 0 / a few ppm; `silent / blocks` < 0.1 %.
- `estimated delay`: input and output path in ms (estimate, excludes network and console).
- Any `tx lag` or `blocked for` line in `dante_bridge.log`.

## If something breaks
Set the changed option back to the previous value (they are independent switches), or reinstall the tagged version.
