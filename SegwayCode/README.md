# SegwayCode

Firmware for the self-balancing Segway on an Arduino Nano ESP32 (ESP32-S3). It is written in Rust (std) on ESP-IDF v5.5.3, the same stack as `esp32-s3-testing/hello_esp32`.

## Architecture

```
          CORE 0 - networking, best effort              CORE 1 - control, hard real time
 ┌──────────────────────────────────────────┐   ┌──────────────────────────────────────────┐
 │ ESP-IDF: WiFi, lwIP, esp_timer, events   │   │ "control" thread, prio 20                │
 │                                          │   │                                          │
 │ main thread: comm::setpoints             │   │ every MPU INT pulse (200 Hz):            │
 │   long-poll GET /device/segway ──────┐   │   │   read IMU -> Kalman filter              │
 │                    SHARED.commands ══╪═══╪══▶│   latest Command (try_lock, never waits) │
 │   LQR design on tuning ═ SHARED.lqr ═╪═══╪══▶│   safety FSM -> LQR -> volts -> TB6612   │
 │ "net-tx" thread: comm::telemetry     │   │   │                                          │
 │   POST /device/telemetry ◀═ channel ═╪═══╪═══│   every 4th tick: try_send(Telemetry)    │
 │   logs control status ◀═ SHARED.status ══╪═══│   once a second: Status                  │
 │   any HTTP success ═▶ SHARED.link ═══════╪══▶│   link stale > 1 s -> speed/turn = 0     │
 │                                          │   │   new ToF range -> wall distance (wall.rs)│
 │                                          │   │        ▲ TOF_RAW (try_read)              │
 │                                          │   │ "tof" thread, prio 10: VL53L4CX on I2C1, │
 │                                          │   │   ST bare driver, ~40 Hz                 │
 └──────────────────────────────────────────┘   └──────────────────────────────────────────┘
```

- **Core 0** runs everything network related, plus all ESP-IDF system tasks (pinned there in `sdkconfig.defaults`). Errors on this core are logged and retried, never returned, so a network problem can't reboot the chip and drop the robot.
- **Core 1** runs the control thread and, below it, the `tof` thread. The VL53L4CX readout takes several ms (ST's driver processes a histogram on the host), so it can't run inside the 5 ms tick. The control thread preempts it on every IMU sample, and the hand-off between them is a `try_read` mailbox. The control thread creates its own drivers (I2C, GPIO interrupt, LEDC), so their interrupts also land on core 1. Inside the loop it never blocks on core 0, never logs and never allocates. Core 0 does the logging, from the `Status` that the control thread publishes.
- **The cores share only [`src/shared.rs`](src/shared.rs)** (two latest-value mailboxes and an atomic heartbeat) plus the telemetry channel.

### Safety modes (`shared::Mode`)

| Mode | Motors | Leaves when |
|---|---|---|
| `Calibrating` | standby | gyro bias measured (2 s, keep the robot still) |
| `Disabled` | standby | server sends `enabled: true` |
| `Armed` | standby | robot lifted to within 5° of the target → `Balancing` |
| `Balancing` | LQR | \|pitch\| > 45° → `Fallen`; `enabled: false` → `Disabled` |
| `Fallen` | standby | lifted upright again → `Balancing` |
| `Fault` | standby | IMU silent or a motor write failed; latched until `enabled: false` |

When the server link is lost, the robot **keeps balancing** in place with speed and turn set to zero. Turning `enabled` off always stops the motors, and the robot will fall.

## Files

| Path | What |
|---|---|
| `src/main.rs` | Boot, the **PIN BLOCK** (all GPIOs), and core assignment |
| `src/config.rs` | Every tuning constant: loop rate, IMU mounting, limits, timeouts |
| `src/shared.rs` | Everything the cores share: `Command`, `Telemetry`, `Status`, `Mailbox`, `Link` |
| `src/control/` | `mod.rs` loop and FSM, `imu.rs` MPU-6050, `motors.rs` TB6612, `estimator.rs` complementary filter (safety FSM), `wall.rs` ToF geometry and rejection |
| `src/control/` (controller) | `model.rs` linearised model, `lqr.rs` discrete LQR design, `kalman.rs` Kalman filter, `controller.rs` LQR + reference + delay compensation, `linalg.rs` fixed-size matrices |
| `host_tests/` | Host tests for the controller against a nonlinear simulation of the robot (see below) |
| `src/control/tof/` | VL53L4CX thread (`mod.rs`) and the Rust platform layer (I2C, delays) for ST's driver (`platform.rs`) |
| `components/vl53l4cx/` | ESP-IDF component that builds ST's VL53L4CX bare driver (STSW-IMG029, unmodified in `components/STSW-IMG029/`) and generates its bindings |
| `src/comm/` | `wifi.rs`, `setpoints.rs` (long-poll in), `telemetry.rs` (batched POST out), `sound.rs` (piano notes in) |
| `src/buzzer.rs` | Passive buzzer on A2 (GPIO3): a tune per event and the piano page's notes, on core 0 |
| `src/led.rs`, `src/comm/leds.rs`, `src/led_frame.rs` | WS2812 LED strip on A7 (GPIO14): RMT driver, the threads that long-poll the server's LED strip page and draw it, and the wall distance modes (host-tested) |
| `src/music.rs` | What the buzzer sounds when: status tunes, melodies, live notes and their timing (host-tested) |

## Controller

The balance controller is the LQR from the `segway-math` branch (`segway.tex`, `segway_LQR.m`), with its mistakes fixed. The header of `src/control/model.rs` lists them: grams used as kilograms, the wheel width in mm, the wrong wheel spin inertia, the wheel track, 12 V instead of 9 V, a double-counted force in the tex, a missing term in the simulation, and an ideal motor (no gearbox losses, no rotor inertia, too low a winding resistance) that made the motors look about 3x stronger than the robot's N20 gear motors.

- **Model:** q = [θ_wL, θ_wR, θ_b] (absolute wheel angles, body pitch), input = motor volts. It is linearised upright and discretised with a zero-order hold at the 200 Hz loop rate. Parameters are in `config::ROBOT`.
- **LQR:** weights by Bryson's rule from five limits (position, pitch, speed, pitch rate, volts), set on the web page. Core 0 solves the discrete Riccati equation (doubling algorithm, a few ms) at boot and on every tuning change, and hands the gains to core 1 through `SHARED.lqr`.
- **Kalman filter:** the robot has no encoders, so the wheel angles and speeds are estimated from the model and the applied voltage. Four measurements correct it:
  - gyro pitch rate
  - the complementary filter's pitch (gyro + accelerometer, independent of the motor model)
  - yaw rate, which gives the wheel speed difference
  - ToF wall distance, which gives position. It is compared with where the robot was when the ToF measured (~25 ms earlier). If the ToF keeps disagreeing, a turned robot is taken to see a different wall (re-latched, the position kept), and an unturned one to have been pushed or to have drifted (the position is pulled back to the ToF). The server can switch this one off (`use_tof`), for tests without it

  Its process noise is mostly an unknown motor torque, scaled with the applied voltage. When the body moves differently than the model predicts, it moves the wheel speeds by the motor-free momentum balance, so the estimate follows the real motors. The first version also fed the raw accelerometer in, with the acceleration predicted from the voltage. On the robot the motors were weaker than modelled, the missing acceleration was read as lean, and it fell over.
- **Delay compensation:** the MPU-6050's low-pass filter makes readings about 5 ms old. The filter estimates the state at that time, and the LQR acts on it predicted forward through the voltages applied since. Without this the loop limit-cycles.
- **Driving:** the web page's buttons command a speed and a turn rate. These move the LQR's reference, and releasing them holds the position.

`host_tests/controller.rs` checks all of this against the full nonlinear model (RK4, simulated sensor noise and delay, 9 V limit):

```sh
rustc --edition 2024 --test -O host_tests/controller.rs -o /tmp/controller && /tmp/controller --nocapture
```

It covers balancing from 5°, position hold with and without the ToF, speed tracking, turning, and ±20–30 % model error. It also runs a grid of 3–7 ms sensor delay against motors 0.4–1.6x as strong and 0–3x the rotor inertia (`robust_to_motor_errors`), which is what the Kalman noise settings in `config::KF_NOISE` and the default LQR tuning were chosen with. A different controller plugs in as another `controller::Controller`, swapped in `control::run`.

## Buzzer

A passive piezo on A2 (GPIO3) plays a short tune for each event. The "buzzer" thread on core 0 owns it. It watches `SHARED.status` and `SHARED.link` for mode and link changes, and core 0 code adds events with `buzzer::notify`. The control core is unchanged.

| Sound | Meaning |
|---|---|
| Rising four-note arpeggio | Booted |
| Two short high beeps | Gyro calibrated, the robot may be moved |
| Two notes up / down | WiFi connected / lost |
| Three quick notes up / down | Server link up / lost (no exchange for 3 s) |
| One medium beep | Armed: enabled, lift it upright to start |
| Two quick high notes | Balancing |
| One low beep | Disabled from the web page |
| Slow falling "wah-wah", every 5 s | Fallen: lift it upright again |
| High-low siren, every 5 s | Fault: IMU or motor failure, turn `enabled` off to clear |

Volume, the repeat interval and a mute switch are under "Buzzer" in `config.rs`.

### Piano

The server's **/piano** page plays the buzzer from the browser:

- **Keyboard:** on-screen keys, or the computer keyboard. The bottom row (`Z S X D C …`) is the lower octave, the top row (`Q 2 W 3 E …`) the upper one, and `-` / `=` shift the octave. Up to 3 keys sound together.
- **Music from an audio file:** the browser decodes an MP3 (or any format it plays) and turns it into up to 4000 steps of up to 3 notes each. You can preview it in the browser before sending it. There are two methods:
  - **Chords:** runs Spotify's Basic Pitch, loaded from the jsDelivr CDN, on the file in the browser, to find the notes of every instrument. At each moment it keeps the highest note (the melody), then the lowest (the bass), then the loudest of the rest, up to the chosen number of voices (`chordsFromNotes` in `server/static/pitch.js`).
  - **Single voice:** follows only the main pitch with YIN pitch detection. It needs no download.

The buzzer makes one tone at a time, so a chord plays as an arpeggio: its notes take turns, low to high, 20 ms each (`PIANO_ARP_MS`). That's the "chiptune" chord.

The "net-sound" thread long-polls `/device/segway/sound` for the page's events and hands them to the buzzer thread. Each key press carries the page's own timestamp. The robot plays it at that time plus a fixed delay (the network delay plus 40 ms), so network jitter doesn't change the rhythm. A note left on for 10 s turns off.

Fault and Fallen cut off the music. The other status tunes wait until the piano has been quiet for 1 s.

```sh
rustc --edition 2024 --test src/music.rs -o /tmp/music && /tmp/music
```

## LED strip

A WS2812 strip with its data line on A7 (GPIO14) shows what the server's **LED strip** page sets (`/`): strip length, brightness, fill, rainbow or a hand-painted frame.

- **Threads:** "net-led" on core 0 long-polls `GET /device/led`, and "led" owns the strip and draws it.
- **Modes** (chosen on the page):
  - **Frame:** the page's painted frame.
  - **Wall distance, colour:** the whole strip green, dark at 0 m and full at the full-scale distance (8 m by default).
  - **Wall distance, bar:** LEDs lit from the first one: none at 0 m, all at full scale.

  The robot draws the distance modes itself every 50 ms, from the validated ToF wall distance the control core leaves in `SHARED.wall` (two atomic stores per reading; nothing else changes on the control core). Only validated readings count, which with the robot upright means up to about 1 m (the floor enters the sensor's view beyond that). With no reading for 1 s, only the first LED glows dim red. Sending a frame, Fill, Rainbow or Off on the page switches back to Frame.
- **Driver:** `src/led.rs` is the RMT driver from `esp32-s3-testing/hello_esp32` (with its "led fixing" bit timings). The RMT peripheral produces the waveform from a DMA buffer, so WiFi interrupts can't disturb it.
- **Server unreachable:** the strip keeps its last frame.
- **Memory:** an 8 KB thread stack and a 4 KB DMA buffer, plus about 30 bytes per LED while a frame is parsed.
- **Wiring:** WS2812 data from a 3.3 V pin usually works over a short wire; use a level shifter if the strip flickers.
- **Off switch:** `LED_ENABLED` in `config.rs`.

## Before the first run

1. **Pins:** set the real GPIOs in the PIN BLOCK in `src/main.rs`. They are placeholders now.
2. **IMU mounting:** set `IMU_FORWARD` / `IMU_LEFT` / `IMU_UP` in `src/config.rs`. Tilt the robot forward and check that the logged pitch goes positive.
3. **Motor direction:** with the wheels in the air, positive duty must drive the robot forward. Use `MOTOR_LEFT_INVERT` / `MOTOR_RIGHT_INVERT` to correct it.
4. **ToF mounting:** check `TOF_HEIGHT_M`, `TOF_X_OFFSET_M` and `TOF_FACING_FORWARD` in `src/config.rs`. With the robot upright and facing a wall, `tof_x_m` must match a tape measure from the axle to the wall.
5. **Model:** check `config::ROBOT`, especially the wheel track (`WHEEL_TRACK_M`, marked VERIFY) and the motor's winding resistance (`rm`, marked MEASURE: multimeter across a motor's terminals, turning the shaft a little between readings and taking the lowest). `MOTOR_SUPPLY_V` must match the motor supply.
6. **First balance:** hold the robot with the wheels free, enable it and tilt it by hand. The wheels must drive towards the lean. Check that `kf_pitch_deg` follows `pitch_deg` in the telemetry before letting go.
7. **WiFi:** `cp wifi.env.example wifi.env` and fill it in, or copy the one from `hello_esp32`.

## Build and flash

Tool setup is the same as for `hello_esp32` (`cargo install espup ldproxy espflash`, then `espup install`).

**Memory:** `sdkconfig.defaults` turns on the board's 8 MB PSRAM. Blocks over 16 KB go there, such as the telemetry batch buffer, melodies and LED frames. Thread stacks, DMA buffers and small allocations stay in internal RAM, so the control loop isn't affected. Without the PSRAM the internal RAM alone (~330 KB) ran out and the robot rebooted.

**Telemetry memory is fixed** (`comm/telemetry.rs`):
- the newest 250 samples are kept for upload, oldest dropped first
- one 35 KB batch buffer is reserved at start and never grows; a batch that doesn't fit is dropped instead of crashing
- nothing is uploaded until WiFi has an IP address

The boot log should show the PSRAM in its `heap_init` lines.

```sh
cargo build --release
cargo run --release     # flash and open the monitor
```

## Tests for measured results

The **Tests** section of the server's `/segway` page runs scripted tests while the robot balances:

- **Drive** a distance at a set speed, **turn** an angle at a set rate, or **stand still** for a time.
- A drive or turn test stands still, moves, then stands still again. The start and the end are each averaged over 1 s.
- **Use ToF in the controller** switches `use_tof` for all tests and for manual driving. With it off, the robot dead-reckons, but the ToF is still measured and logged, so it checks the Kalman position either way. That needs a wall in front, within about 1 m.
- A test aborts if the robot falls, telemetry stops, or on STOP or Abort. While one runs, the server refuses manual driving and tuning changes.

Each run is saved in the server's `segway_tests/` folder:
- `results.jsonl`: the spec and metrics
- `run_<id>_<kind>.csv`: every sample, with its phase
- `/api/segway/tests/summary.csv` gives one row per run, for plotting.

The metrics:
- the reference, Kalman and ToF travel
- the gyro-integrated yaw
- the errors against the command and the overshoot
- the pitch spread and motor duty
- for stand still, the drift and spread

The phases are split by `cmd_version` in the telemetry, which the current firmware sends.

## Server contract

**`GET {SERVER_URL}/device/segway[?since=<version>]`** is a long-poll: when `since` equals the current version, the server holds the request for up to 10 s. It returns:

```json
{"version": 3, "enabled": true, "trim_deg": 1.5, "speed_mps": 0.0, "yaw_rate_dps": 0.0, "use_tof": true,
 "lqr": {"max_position_m": 0.3, "max_pitch_deg": 20.0, "max_speed_mps": 0.5,
         "max_pitch_rate_dps": 150.0, "max_volts": 9.0}}
```

- Every field is optional and defaults to 0 / false; a missing or invalid `lqr` uses the values above.
- `use_tof` (missing = true): whether the Kalman filter uses the ToF wall distance. Off, the position is dead-reckoned from the model and the gyro, and the ToF is still measured and sent in the telemetry, as an independent check. Turned back on, the filter takes the wall up again. If the robot hasn't turned, it pulls the position back to where the ToF says, which can be a few cm of drift, so toggle it before a test, not during one (the server refuses that anyway).
- `speed_mps` (±0.3) and `yaw_rate_dps` (±90, positive turns left) drive the robot; the server zeroes them when the page stops sending (dead-man).
- `lqr` holds the LQR weights as the largest acceptable deviation of each quantity. The robot designs new gains whenever they change.

**`POST {SERVER_URL}/device/telemetry`** has the body `{"samples": [...]}`, sent every 250 ms. Samples come at 50 Hz, and each one looks like:

```json
{"t_us": 12345678, "mode": "balancing", "pitch_deg": 0.4, "pitch_rate_dps": -2.1,
 "yaw_rate_dps": 0.0, "yaw_deg": 12.5, "target_deg": 1.5, "u_left": 0.12, "u_right": 0.12,
 "accel": [0.0, 0.0, 1.0], "gyro": [0.1, -2.0, 0.0], "loop_us": 180, "rate_hz": 199.8, "dropped": 0,
 "link_ok": true, "cmd_version": 3, "use_tof": true, "tof_t_us": 12340000, "tof_range_mm": 512, "tof_status": 0, "tof_sigma_mm": 2.5,
 "tof_signal_mcps": 4.1, "tof_pitch_deg": 0.4, "tof_x_m": 0.515, "tof_result": "valid",
 "kf_x_m": 0.004, "kf_v_mps": 0.01, "kf_pitch_deg": 0.3, "kf_wall_m": 0.519, "ref_x_m": 0.0, "ref_v_mps": 0.0}
```

`yaw_deg` is the heading: the yaw rate integrated on the robot every tick since boot, positive left, not wrapped (it drifts slowly with the gyro bias). The yaw rate comes from `IMU_YAW`, the sensor axis that is vertical on the robot.

`cmd_version` is the version of the command the robot acted on in that tick, and `use_tof` that command's ToF setting. The server's test runner uses them to find where a test's move started and stopped, in robot time.

The `tof_*` fields are the latest ToF measurement and repeat until the next one arrives; a new one has a new `tof_t_us`. `tof_x_m` is the horizontal distance from the wheel axle to the wall, and it is `null` unless `tof_result` is `valid`. Otherwise `tof_result` says why the measurement was rejected: `sensor_down`, `stale`, `no_target`, `status`, `sigma`, `signal`, `floor` (the floor may be in the beam at that range: about 1.1 m when upright, less when leaning forward), `pitch`, `pitch_spread` (the robot rotated during the measurement) or `jump` (needs a second measurement to confirm).

The `kf_*` and `ref_*` fields are the controller's Kalman estimate (axle position since balancing started, speed, pitch relative to the trim, wall position in the same frame) and its reference. They are `null` while the robot isn't balancing.

**`GET {SERVER_URL}/device/led[?since=<version>]`** is the LED strip long-poll. When `since` is the current version, the server waits up to 25 s. It returns:

```json
{"version": 7, "mode": "frame", "num_leds": 460, "brightness": 255, "max_distance_m": 8.0,
 "leds": [{"r": 128, "g": 32, "b": 0}, ...]}
```

- `mode` is `frame`, `distance_color` or `distance_bar`.
- In `frame` mode, `leds` is exactly the strip's length with the brightness already applied.
- In the distance modes `leds` is empty: the robot draws the strip itself from `num_leds`, `brightness` and `max_distance_m`.

**`GET {SERVER_URL}/device/segway/sound[?since=<seq>]`** is the piano long-poll. When `since` is the latest seq, the server waits up to 10 s. It returns the events after `since`:

```json
{"seq": 5, "events": [
  {"seq": 3, "kind": "note", "t_ms": 81234, "hz": [262, 330, 392]},
  {"seq": 4, "kind": "melody", "id": 2, "len": 812},
  {"seq": 5, "kind": "stop"}]}
```

- `note`: play the chord `hz` (up to 3 notes, low to high) from `t_ms` on (the page's clock); `[]` is off.
- `melody`: fetch **`GET /device/segway/melody/<id>`**, which returns `len` steps of 8 bytes. Each is a little-endian `u16` for ms, then 3 `u16` Hz (0 = unused; all 0 is a rest).
- `stop`: silence.

Without `since`, or with one the server no longer has (robot or server restarted), the reply is the current seq and no events, so old notes are never replayed.
