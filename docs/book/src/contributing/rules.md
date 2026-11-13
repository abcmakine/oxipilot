# Binding rules

These are CI gates, not recommendations (plan §5.4, §6.4). A pull request
that breaks one is not merged.

1. **The core cannot see the HAL.** No `oxi-hal`, `platform-*` or
   `embassy-*` in the dependency tree of a `core-*` crate (ADR-0003). In
   the other direction, Apache-2.0 interface crates (`oxi-hal`,
   `oxi-board`) cannot depend on a GPL crate; the HAL therefore uses `u64`
   microseconds, not `Timestamp` (ADR-0010).
2. **Time is an argument.** No `now()`, `Instant::now()`, `millis()` in the
   core; time enters `step()` as a parameter.
3. **No global mutable state.** No `static mut`, singletons or
   `lazy_static`: two autopilots must run side by side in one process.
4. **No allocation after init.** A crate that uses `alloc` does not enter
   the core.
5. **No `f64`.** The F405 FPU is single precision. Latitude and longitude
   are scaled integers (`lat_1e7`).
6. **No panics in the core.** An out-of-range index returns `None`,
   division by zero gives a neutral value, a `NaN` input is pulled to the
   safe side.
7. **F405 size budget.** Exceeding it rejects the PR; every measurement is
   in `docs/is-paketleri.md` ("Boyut ölçüm geçmişi").
8. **The control loop is not async** (ADR-0002); async is for I/O only.
