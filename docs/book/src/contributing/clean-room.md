# Clean-room policy

Full policy: `docs/temiz-oda-politikasi.md` (plan §8.1). Oxipilot is
written from scratch so that its licensing and certification story is
clean.

- **No code is copied** from other autopilots (PX4, ArduPilot, Betaflight,
  INAV) or other projects.
- Public specifications, datasheets, reference manuals and papers are the
  sources. Facts such as a register sequence published by a chip vendor
  are knowledge, not code.
- Reading another project's source is allowed only for a stated purpose
  (for example which pin a board wires a sensor to, or how others handle a
  chip quirk) and is **recorded in the reading log** in that document:
  date, who, what was read, where it was used, what was taken.
- Reference sources are kept outside the repository and only read.
