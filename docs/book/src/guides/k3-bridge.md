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

From another machine (a Windows or Linux host, no Rust on the board) it
builds as a static binary with the musl target and Rust's own linker, so
no aarch64 C toolchain is needed. The tool has no dependencies:

```
rustup target add aarch64-unknown-linux-musl
CARGO_TARGET_AARCH64_UNKNOWN_LINUX_MUSL_LINKER=rust-lld   cargo build --release -p k3-bridge --target aarch64-unknown-linux-musl
scp target/aarch64-unknown-linux-musl/release/k3-bridge gemstone:   # then chmod +x on the board
```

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
`rpmsg_ctrl` (`RPMSG_CREATE_EPT_IOCTL`) and sends one first message up
(`k3-bridge`, not a MAVLink frame; the firmware's parser skips it): the
flight controller's endpoint learns the bridge's address only from a
message it receives, so without it a ground station that only listens
would see nothing. Then:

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

## Start at boot

`tools/k3-bridge/systemd/oxipilot-k3.service` is a systemd user unit of the
board's login user. It loads the image on the MAIN R5F through the
passwordless `sudo -n r5f-run`, waits for `/dev/rpmsg_ctrl0`, runs the
bridge, and stops the R5F when it stops. No root unit and no sudoers change
are needed. Install it once, as that user:

```
loginctl enable-linger                  # user units start at boot, without a login
mkdir -p ~/.config/systemd/user ~/.config/oxipilot
cp oxipilot-k3.service ~/.config/systemd/user/
echo 'K3_BRIDGE_ARGS=--to 192.168.137.1:14550 --log /home/gemstone/oxi/logs' > ~/.config/oxipilot/k3.env
systemctl --user daemon-reload && systemctl --user enable --now oxipilot-k3
```

`k3.env` is optional. It holds `K3_FIRMWARE` (default `~/oxi/firmware`) and
`K3_BRIDGE_ARGS` (default `--log ~/oxi/logs`), for example the ground
station's address. `systemctl --user stop oxipilot-k3` frees the R5F for
another image, and `journalctl --user -u oxipilot-k3` shows the bridge's
lines.

## Code

`src/frames.rs` (frame boundaries), `src/forward.rs` (both directions,
behind the `FcRx` / `FcTx` traits) and `src/log_file.rs` (the log files;
`tests/log_file.rs` decodes what it writes with `logdec`) are tested on
any host
(`cargo test -p k3-bridge`); only `src/rpmsg.rs` (the endpoint device and
its one ioctl) is Linux's.
