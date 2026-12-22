<p align="center">
  <img src="docs/assets/ruststa-wordmark.svg" alt="RustSTA" width="360">
</p>

# RustSTA

Static timing, implemented in Rust. Read Liberty and SDC, apply parasitics and inspect timing paths.

[Documentation](docs/index.md) · [RustEDA](https://github.com/lab-emi/RustEDA) · [License](LICENSE)

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="docs/assets/ruststa-banner.svg">
  <img src="docs/assets/ruststa-banner.gif" alt="RustSTA workflow for static timing" width="1200">
</picture>

## Scope

<!-- facts:RustSTA -->
All 24 retained timing reports across the two December implementation batches have `drv_status=partial`. Examine unconstrained endpoints, missing limits and unevaluated checks before using the reported slack.
<!-- /facts:RustSTA -->

Check constrained endpoints and the coverage of transition, capacitance and fanout limits at each corner.

## Quick start

Build the command-line tool from a recursive checkout and inspect its
supported options before selecting a backend or process.

```sh
cargo build --locked --release --bin ruststa
target/release/ruststa --help
```

With the two local binaries on your PATH, start a fresh workspace.

```console
$ rusteda init -w ./ws
$ ruststa run --help
```

To download the pinned inputs and check the PDK fixtures, run from the RustSTA checkout with network access.

```console,lab
$ cargo xtask pdk fetch
$ cargo xtask verify pdk --profile pr --require
```

## Documentation

- [Quickstart](docs/guide/quickstart.md)
- [Checking](docs/guide/checking.md)
- [Timing](docs/guide/timing.md)

## Acknowledgments

Use OpenSTA as an external reference with the same netlist, SDC, libraries, parasitics and corner.

## License

See the [Apache license](LICENSE), [project notice](NOTICE) and
[third-party notices](THIRD_PARTY_NOTICES.md).
