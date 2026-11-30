# Working in this repo

A Zephyr module (`zephyr/module.yml`, also a `board_root` and `dts_root`). `rosterloh/zephyr-applications` pulls it in at `deps/modules/lib/rosterloh-drivers`, tracking `main`, so an API change here can break those apps: build the affected ones there before merging.

## Workspace and tests

There is no workspace in this repo. CI builds one with Zephyr `main`:

```bash
cp .github/west.yml west.yml        # from the repo root
cd .. && west init -l zephyr-drivers && west update
west twister -T zephyr-drivers/tests -T zephyr-drivers/samples --integration   # PRs
west twister -T zephyr-drivers/tests -T zephyr-drivers/samples --all           # push to main, weekly
```

- Without `--integration` or `-p`, twister uses default platforms only. Suites that list a board only in `platform_allow` (such as `qemu_cortex_m3`) run only under `--all`. A sample without `platform_allow` fans out to every QEMU board.
- `qemu_cortex_m3` in a suite's platform list is deliberate: it runs the suite on macOS, where `native_sim` can't build. Keep it.
- Inside a zephyr-applications workspace instead, point twister at this checkout: `mise x -- west twister -p native_sim -T <this repo>/tests/... -x=ZEPHYR_EXTRA_MODULES=<this repo>`.
- The Espressif `/qemu` platforms need Espressif's QEMU on `ESPRESSIF_QEMU_PATH` (see the workflow's install step).

## CI checks

- clang-format (`pip install clang-format`, i.e. the latest release) on every tracked `.c`/`.h`.
- Zephyr's dts-linter on `.dts`/`.dtsi`/`.overlay`, with the flags in `.github/workflows/build.yml`.
- A `hello_world` build on every board in `boards/` when `boards/`, `dts/` or `.github/` change.

## Other

- `docs/superpowers/plans/` are old implementation plans, not current design.
