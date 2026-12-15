# Fault-Tolerant Cooperative Platooning on QNX 8.0

Two small robot cars follow a lane-marked track. The **leader** broadcasts its speed command over V2V (Wi-Fi UDP, 50 Hz). The **follower** keeps a gap behind it:

- **CACC** while V2V is alive: leader speed feed-forward + ultrasonic gap control, target gap **25 cm**
- **ACC** when V2V is lost (no packet for 500 ms): ultrasonic only, target gap **40 cm**
- back to **CACC** after 5 consecutive packets; the switch is **bumpless** (integrator pre-loaded, target gap ramps at 15 cm/s)

One binary (`platoon`) runs on both cars; `role=leader` / `role=follower` selects the behaviour.

**QNX version:** QNX SDP 8.0 · **Target:** Raspberry Pi 5 (aarch64le) on a Yahboom Raspbot V1 chassis, ×2 · **Toolchain:** QNX Momentics IDE / `qcc`

Demo video: `https://youtu.be/RT544fp8vls`

![Overhead camera next to the follower's replayed log, during the V2V cut](docs/demo_v2v_cut.jpg)

---

## Results (real track, V2V cut experiment)

Leader started with `cut_at=8000 cut_ms=4000` (V2V dropped for 4 s). From the follower log [`docs/logs/follower_v2v_cut_experiment.csv`](docs/logs/follower_v2v_cut_experiment.csv):

| | |
|---|---|
| Last V2V packet → `CACC -> ACC` | **514 ms** (design timeout 500 ms) |
| Link back → `ACC -> CACC` | **~80 ms** (5 packets in a row) |
| Minimum gap during the 4 s outage | **18 cm** (emergency stop is at 12 cm) |
| Control-loop lateness (20 ms period) | mean **0.99 ms**, max **1.22 ms**, unchanged during the outage |

Open `tools/telemetry_dashboard.html` in a browser and load the CSV (and optionally a video) to replay the run.

---

## How it uses QNX (evidence for reviewers)

| What | Where |
|---|---|
| **Process isolation** — `fork()` into a drive process and an ultrasonic process before any thread starts; if the sensor process dies, the drive process stops the car | `platoon.cpp` · `startObstacleProcess()`, `stopChild()` |
| **QNX message passing** — `ChannelCreate` / `ConnectAttach` / `MsgSend` / `MsgReceive` / `MsgReply` between the two processes | `obstacle.cpp` (sender), `platoon.cpp` · `ipcThread()` (receiver), `ipc_msg.hpp` |
| **Priority inheritance** — the ipc thread (prio 25) runs at the sender's priority (35) while it handles a message | `platoon.cpp` · `ipcThread()` |
| **Priority-based real-time threads** — `SCHED_FIFO`/`SCHED_RR` with explicit priorities; V2V runs *below* control | `platoon.cpp` · `startThread()`, `main()` |
| **Drift-free periodic loop** — `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` for the 20 ms control period; lateness logged as `late_us` | `platoon.cpp` · `controlThread()` |
| **Camera** — QNX Camera API (`libcamapi`): `camera_open`, `camera_start_viewfinder` | `platoon.cpp` · `startCamera()`, `onFrame()`; `lane.cpp` |
| **GPIO** — ultrasonic sensor through the `/dev/gpio/msg` resource manager with pulses (`MsgReceivePulse`) | `obstacle.cpp`, `gpio_client.hpp` |
| **V2V** — UDP sockets (`libsocket`), 32-byte message | `v2v.cpp`, `v2v.hpp`, `platoon.cpp` · `v2vTxThread()`, `v2vRxThread()` |

Thread layout:

| Thread / process | Priority | Period | Job |
|---|---|---|---|
| obstacle process | 35 FIFO | 60 ms | ultrasonic, median filter, `MsgSend` |
| control | 30 FIFO | 20 ms | steering + CACC/ACC speed, I²C motors |
| ipc | 25 FIFO | event | `MsgReceive` from the obstacle process |
| v2v_tx / v2v_rx | 22 FIFO | 20 ms | V2V send / receive + timeout |
| lane | 20 RR | camera frame | lane detection |
| debug | 8 OTHER | 1 s | status, snapshots, logs |

---

## Build

1. Install QNX SDP 8.0 and QNX Momentics IDE (free non-commercial licence via QNX Everywhere).
2. *File → Import → Existing Projects into Workspace* → select the `platoon/` folder.
3. Build (variant `aarch64/o-le-g`). Output: `platoon/aarch64/o-le-g/platoon_g`.
   `LIBS+=camapi socket` is set in `common.mk` and `aarch64/o-le-g/Makefile` (without it you get `camera_*` / socket link errors).

Command line alternative (with the SDP environment sourced): `cd platoon && make`

## Run

Hardware per car: Raspberry Pi 5 running QNX 8.0, Raspbot V1 motor/servo board (I²C), camera, ultrasonic sensor (Trig GPIO 23, Echo GPIO 24). Both cars on the same Wi-Fi network. Run as root (GPIO, channels).

Place both cars in the same lane about 30 cm apart. **Start the follower first**, then the leader (`peer` = follower's IP):

```sh
# follower
./platoon_g role=follower go=1 obst=1 base=65 kp=20 near_w=1 bias=0.1 fslow=0.2 inmin=35 th_max=140 max_br=0.3 tilt=110 pan=95 kc=40

# leader
./platoon_g role=leader go=1 obst=0 peer=<FOLLOWER_IP> base=65 kp=20 near_w=1 bias=0.1 slow=0.2 inmin=35 fast=0 th_max=140 max_br=0.3 tilt=110 pan=95 kc=40
```

- Communication-only test: use `go=0` on both (motors off). The follower prints `ACC -> CACC` and a rising `V2V rx` count.
- `./platoon_g help` lists every parameter. Parameters are always `key=value`.
- `tilt`/`pan` are camera servo angles and differ per car; check with `dump=1` → `/tmp/lane_snap.bmp`.

### Experiments (append to the leader's arguments)

```sh
cut_at=8000 cut_ms=4000                         # drop V2V for 4 s, 8 s after start
prof=1 base2=40 prof_ms=3000                    # leader speed 65 <-> 40 every 3 s
prof=2 cut_at=5000 cut_ms=3000 cut_per=10000    # leader stop/start + periodic V2V cuts
```

Ctrl+C saves the log: `/tmp/platoon_follower.csv` or `/tmp/platoon_leader.csv`, one row every 20 ms:

`t_ms, late_us, state, mode, cut, L, R, v_cmd, v_lead, v2v_age_ms, gap_cm, gap_ref_cm, gap_rate, lane_err`

---

## Files

| Path | Content |
|---|---|
| `platoon/platoon.cpp` | main, `key=value` config, threads (lane / control / ipc / v2v / debug), CACC/ACC controller, logging |
| `platoon/v2v.hpp/.cpp` | V2V message (32 bytes, magic `PLT1`) and UDP socket |
| `platoon/obstacle.hpp/.cpp` | ultrasonic process (60 ms, median of `ob_win`) |
| `platoon/lane.hpp/.cpp` | lane detection (Otsu on luminance + yellow from Cb) |
| `platoon/motor.hpp/.cpp` | I²C motor/servo board |
| `platoon/ipc_msg.hpp` | drive ↔ obstacle process messages |
| `platoon/gpio_client.hpp` | `/dev/gpio/msg` client |
| `docs/logs/` | follower log of the V2V cut experiment |
| `tools/telemetry_dashboard.html` | replays a log next to a video |

## Limitations

- Raspbot V1 has no wheel encoders, so PWM is used as speed.
- The ultrasonic sensor sees straight ahead only (60 ms, median of 3 → ~0.1–0.2 s delay) and loses the leader in corners.
- V2V is emulated with Wi-Fi UDP (hotspot latency 130–400 ms, hence the 500 ms timeout).

## Next steps

Wheel encoders · wider-angle ranging for ACC in corners · more than two vehicles · leader/follower logic in QNX Hypervisor guests.

## License

MIT — see [LICENSE](LICENSE).
