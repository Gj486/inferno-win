# HANDOFF - read this first (for any engineer or AI assistant continuing the project)

## 1. Goal
Let a Windows 10 laptop act like "Dante Virtual Soundcard", **without Audinate software**:
a Yamaha **QL5 / CL5** (Dante card: Dante-MY16-AUD) <-> laptop over one Ethernet cable,
as a **4 in / 4 out ASIO device** that **Smaart** and **Open Sound Meter (OSM)** can use.
Built on **Inferno** (https://github.com/teodly/inferno), an open-source reverse-engineered Dante stack (Rust, Linux).
The owner has no programming experience and no build tools: **everything is built on GitHub Actions** (windows-latest);
the owner downloads artifacts, runs them, and pastes logs back. Owner speaks Arabic; keep instructions short, numbered, and Windows-10 specific.

## 2. Repository map (this repo = Gj486/inferno-win)
| Path | What |
|---|---|
| `.github/workflows/inferno.yml` | Clones Inferno into `inferno-src/`, applies our patches, builds `dante_bridge.exe` |
| `.github/workflows/asio.yml` | CMake build of the ASIO drivers (Stage A tones / Stage B real) |
| `windows/usrvclock_lib.rs`, `usrvclock_Cargo.toml` | Replaces Inferno's Linux-only `usrvclock-rs`: a **PTPv1 follower** (Dante clock) |
| `bridge/dante_bridge_main.rs` | The app: egui window + engine (RX, TX, ASIO bridge). Copied to `inferno-src/dante_bridge/src/main.rs` |
| `bridge/shm.rs` | Shared-memory ring buffers (also re-implemented in C++ in `asio/dante_asio.cpp`) |
| `bridge/dante_bridge.toml` | Settings file (also written by the GUI) |
| `asio/dante_asio.cpp` | **Stage B** ASIO driver (C++, COM, x64): reads/writes shared memory |
| `asio/stageA/dante_asio_stageA.cpp` | **Stage A** ASIO driver: 4 test tones on the INPUTS, no bridge needed |
| `asio/install.bat`, `uninstall.bat` | `regsvr32` register/unregister (run as Administrator) |

Workflow patches applied to the cloned Inferno (see `inferno.yml`): replace `usrvclock-rs/src/lib.rs`+`Cargo.toml`,
replace `inferno_aoip/src/util/os.rs` (thread priority on non-unix), add crate `dante_bridge` to the workspace,
remove `alsa_pcm_inferno` from the workspace (ALSA `links` conflict with `cpal`).

## 3. Architecture
```
 QL5/CL5 --Dante(UDP RTP, PTPv1)--> inferno_aoip --RX callback--> [A] Windows output devices (cpal, e.g. VB-Matrix In n)
                                                              \-> [B] shm "In" ring  -> dante_asio.dll -> Smaart/OSM (ASIO inputs)
 Smaart/OSM (ASIO outputs) -> dante_asio.dll -> shm "Out" ring -> asio_reader thread -> TxWriter -> inferno external TX ring -> Dante
 Windows input devices (cpal) -> TxWriter -> inferno external TX ring -> Dante            [alternative to ASIO]
```
Shared memory: memory-mapped file `%PUBLIC%\DanteBridge\asio_shm.bin`; header 128 B (in_write@16, out_write@24, bridge_beat@32,
driver_beat@40), then two rings of 32768 frames x 4 ch x f32. Writer publishes the write position with Release; readers use Acquire.

## 4. Facts learned about Inferno (verified in its source)
- Audio sample type `Sample = i32`, 24-bit left-justified (+-2^31). Convert: `s as f32 / 2147483648.0`.
- RX: `DeviceServer::receive_with_callback(Box<dyn FnMut(usize, &Vec<Vec<Sample>>)+Send>)`.
- TX: `transmit_from_external_buffer(Vec<ExternalBufferParameters<Sample>>, oneshot::Receiver<Clock>, Arc<AtomicUsize>, Option<..>)`.
  The transmitter reads ring index `(media_time - start_time - tx_latency)`; rings must be power-of-two sized; reads are
  **unconditional** (stale data is re-sent if nobody writes) -> always keep writing (silence when idle).
- Clock: Inferno needs a `usrvclock::ClockOverlay {clock_id,last_sync,shift,freq_scale}`; `now_ns = local + shift + ...`.
  Until the first overlay arrives, the media clock is "not ready". **If the clock does not match the Dante clock, RX packets are
  silently discarded (meters stay at -90 dB).**
- Settings keys (env prefix `INFERNO_`): `NAME`, `ALT_PORT`, `TX_LATENCY_NS`, `BIND_IP`...
- Ports: UDP 4440, 4455, 8700, 8800, 5353 (mDNS); PTPv1 multicast 224.0.1.129 UDP 319 (event) / 320 (general).
  Dante Virtual Soundcard's `conmon_cmm_service` may hold 8700/8800 -> we use `alt_port = 14400`.
- Windows Firewall: allow the **program** (any UDP port) - audio flows come from OS-assigned ports (`bridge/firewall.bat`).
- **mDNS on Windows**: a socket bound to the adapter's unicast IP never receives multicast replies; searchfire must bind `0.0.0.0`
  (patched in `inferno.yml`). Symptom of the bug: `resolving [...]` followed by `TimedOut`.
- **PTPv1 (verified with real QL5 packets)**: header 40 bytes; Sync (control 0) origin time at 40 (sec) / 44 (ns); Follow_Up (control 2, port 320)
  has the *precise* time at 44 (sec) / 48 (ns) and the associated Sync sequence at 42. The Sync's own stamp is ~325 us early -> use Follow_Up.
- The Dante clock drifts ~50 ppm against the PC clock, so every consumer of the clock (TX writer) must refresh the overlay continuously.
- Inferno derives the device identity from the bound IP (state dir `...\inferno_aoip\0000a9fe3a13` = 169.254.58.19): if the IP changes,
  Dante Controller sees a *new* device and subscriptions are lost -> give the laptop's Ethernet a fixed address.
- QL5 sends `cmc_server` opcode 0x3010 every ~10 s (status info). Inferno logs it as ERROR; we silence that module in the log filter.
- Sample rate of the console must be 48 kHz.

## 5. Current status (update this table in every change)
| Item | Status |
|---|---|
| Inferno builds on Windows (CI) | OK |
| GUI app, tone test | OK |
| Device visible in Dante Controller, subscriptions | OK |
| PTP follower (Sync + Follow_Up), clock indicator | OK |
| mDNS channel resolution (searchfire patch) | OK |
| RX from QL5 -> ASIO inputs -> OSM | OK (owner: measurement good, 10+ min). `[rx]` metric lines looked frozen in one log photo -> to verify |
| TX: OSM generator -> ASIO outputs -> QL5 | OK; 16.5 min log: resyncs 0, timing error +-1.7 ms, rate -10..-71 ppm (smooth mode) |
| ASIO driver Stage A (tones) | OK |
| ASIO driver Stage B (v2: smooth RX drift, stopped-bridge silence fix) | OK in OSM |
| Smaart (64-bit) with the driver | **not tested yet** |
| 30-60 min soak test, ASIO buffer 128/256/512 | not done |
| Unit tests | PTP parsers/filter only (`cargo test -p usrvclock`) |

Known-good configuration: bridge v0.5 defaults (`perf_boost=true`, `tx_drift_mode="smooth"`, `rx_drift_mode="smooth"`, `tx_latency_ms=40`),
ASIO driver v2 (shm layout 2), fixed laptop IP, `firewall.bat` run once, QL5 at 48 kHz. Tag this commit `good-1`.

## 6. Next steps (in order; do not skip ahead)
1. Check the RX metrics (`[rx]` / "input queue" line) while OSM is receiving: lead should fluctuate around 0, rate a few ppm.
2. 30-60 min soak with generator on; press *Reset counters* after 1 min and read the TX timing peak at the end (expect < 3 ms).
3. Smaart test (64-bit ASIO "Dante Bridge ASIO", 48 kHz): two-channel measurement, compare with OSM.
4. Optional latency work: lower `tx_latency_ms` 40 -> 25 -> 15 with a smaller ASIO buffer; one change per run; watch `tx lag` in the log.
5. Phase 2 (one batch each, separate shm layout versions): dynamic channel count (8/16), routing matrix in the GUI, latency indicator.
6. Housekeeping: mutex in the RX audio callback, event-based wakeup instead of the 2 ms poll, `unknown opcode 0x3010`, clean-code refactor (docs/CLEAN_CODE_REVIEW.md).

## 6b. Versioning (do this before every risky change)
Tag the working state: GitHub repo -> **Releases** -> **Create a new release** -> *Choose a tag* -> type `good-2` -> *Create new tag* ->
Target `main` -> title -> **Publish release**. To go back: open the release, *Source code (zip)*, or restore those files.
Naming: `good-N` = tested on hardware. Never tag untested code as `good-*`.

## 7. Rules for contributors (humans and AIs)
- **Mixer safety**: speakers/PA muted, scene backed up, direct cable, QL5 not clock-follower of our app, start RX-only with ONE channel.
- Never claim something "works" unless the owner ran it; label code as untested. Cannot compile locally? Say so.
- **One change per commit**; never rewrite whole files to fix one bug; give diffs. Keep the status table above current.
- Do not mix refactoring with debugging. Do not add features before the previous step passes its acceptance test.
- Keep Windows x64 only, 48 kHz only, 4 channels, until the basics are stable.
- Legal: Inferno is GPL/AGPL; Dante is proprietary/patented (Audinate). Personal use only unless a lawyer says otherwise.
- Don't reverse-engineer Audinate binaries; analysing our own network traffic (Wireshark) is fine.

## 7b. Test protocol (copy results into the issue/PR)
Send: screenshot of the app window, `dante_bridge.log` (first 200 lines + any WARN/ERROR), Dante Controller screenshots
(Routing + Clock Status of both devices), and `ipconfig` output.
