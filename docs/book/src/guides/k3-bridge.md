<!-- SPDX-License-Identifier: BSD-3-Clause -->
# The K3 MAVLink bridge (Gemstone O1)

On the K3 family the flight controller runs on the AM67A's MAIN R5F and
talks MAVLink over one RPMsg endpoint (ADR-0059 Decision 7). `tools/k3-bridge`
runs on the board's Linux and forwards it to UDP, where a ground station,
mavproxy or MAVROS connects.

## Build

On the board (Debian on the A53 cores, with a Rust toolchain):

```
cargo build --release -p k3-bridge
```

From another machine it needs the `aarch64-unknown-linux-gnu` target and
an aarch64 linker (`aarch64-linux-gnu-gcc`, set as the target's linker in
`.cargo/config.toml` of that machine). The tool has no dependencies.

## Run

The R5F must be running the firmware (`r5f-run`, docs/bench/gemstone-o1.md)
and the `rpmsg_ctrl` module loaded.

```
k3-bridge                                  # /dev/rpmsg_ctrl0, address 14, UDP 0.0.0.0:14550
k3-bridge --to 192.168.1.20:14550          # also send to a ground station that only listens
k3-bridge --ctrl /dev/rpmsg_ctrl1 --addr 14 --bind 0.0.0.0:14551
k3-bridge --log /var/log/oxipilot          # also write the flight log there
```

It creates an endpoint to the flight controller's address through
`rpmsg_ctrl` (`RPMSG_CREATE_EPT_IOCTL`), then:

- **down:** each RPMsg message (one MAVLink frame) goes as one datagram to
  the peer: the `--to` address until a datagram arrives, then the sender
  of the latest one;
- **up:** each datagram is split into whole MAVLink frames (v1 or v2,
  signed or not; bytes before a start byte are skipped, a cut frame is
  dropped), one RPMsg message each.

The bridge does not check frames: the ends do. It ends with an error when
the endpoint fails (the core was stopped); restart it after `r5f-run`.

**The log (`--log DIR`).** With the board's log destination `host` (the
Gemstone O1's default), the bridge also opens the log endpoint (address
15, `oxi-log`), sends it one message (the flight controller then starts
its log stream from the header), and writes the records into
`DIR/<unix seconds>-<n>.oxl`: a header record starts a new file, so one
file per boot of the flight controller and per start of the bridge. Each
message is one LOGGING_DATA frame, packed as the USB stream packs it; a
lost message (the board gave a send up) drops the record it cut and
nothing else. Until the bridge's first message the stream is off: the
writer discards its frames without counting them (as the USB stream with
no host reading), and the file begins at the header sent on connection.
The file is what `logdec` reads:

```
cargo run --release -p logdec -- /var/log/oxipilot/1765300000-1.oxl --summary
```

## Code

`src/frames.rs` (frame boundaries), `src/forward.rs` (both directions,
behind the `FcRx` / `FcTx` traits) and `src/log_file.rs` (the log files;
`tests/log_file.rs` decodes what it writes with `logdec`) are tested on
any host
(`cargo test -p k3-bridge`); only `src/rpmsg.rs` (the endpoint device and
its one ioctl) is Linux's.
