# Keeping this guide true

The guide is worth something only while it matches the code.

1. **Update the page with the change.** A pull request that changes a
   subsystem updates that subsystem's page in the same pull request; a new
   decision gets an ADR and a line in [Decisions](decisions.md). The phase
   table in the [Introduction](../introduction.md) moves with the work.
2. **Generated pages are never edited by hand.** The parameter reference is
   generated from the code:

   ```sh
   cargo run -p paramgen -- --write docs/book/src/reference/parameters.md
   ```

3. **The `docs` CI gate** fails when a generated page differs from the
   code or when the guide does not build.
4. **One fact, one place.** Stable knowledge lives here; the history of
   work packages and measurements stays in `docs/work-packages.md`; the
   reasons stay in the ADRs. This guide links to them instead of copying.

Build and read locally:

```sh
cargo install mdbook --locked --version 0.4.40
mdbook serve docs/book        # http://localhost:3000
```
