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

## What it does

RustSTA estimates whether data arrives in time at the endpoints of a digital
circuit. It builds a timing graph, propagates arrival times and compares them with
the required times imposed by clocks and constraints. A path report helps
distinguish a slow logic cone from a long connection or a poorly specified boundary.

## Try it

Build the local tools with `cargo build --locked --bin rusteda --bin ruststa`.
Add the build directory to your path. These commands need no PDK.

```console
$ rusteda init -w ./ws
$ ruststa run --help
```

Start in a new directory so an existing workspace stays untouched. The first command
initializes storage. The second shows where to supply the netlist, libraries and
constraints.

The following optional lab commands download and verify process inputs.
Run them only in a configured environment with network access.

```console,lab
$ cargo xtask pdk fetch
$ cargo xtask verify pdk --profile pr --require
```

## Use it with other tools

Use the mapped Verilog from a synthesis tool, Liberty files for a consistent corner
and the SDC for that design. Add SPEF from RustRCX after routing. Check that
hierarchical names and escaped identifiers refer to the same pins across files.
Missing parasitic annotations can make a long wire look inexpensive.

## How it is checked

Inspect a path from launch to capture, including clock latency and uncertainty.
Check setup and hold separately. Review unconstrained endpoints, disabled arcs,
pulse-width coverage and the number of drivers without limits. Compare a small path
against a hand calculation before interpreting differences with another analyzer.

See the [Quickstart](docs/guide/quickstart.md) for details.

## Results

<!-- facts:RustSTA -->
All 24 retained timing reports across the two December implementation batches have `drv_status=partial`. Examine unconstrained endpoints, missing limits and unevaluated checks before using the reported slack.
<!-- /facts:RustSTA -->

## Limits

A nonnegative slack applies only to the paths analyzed under the given models. A
partial electrical report can omit an entire limit class. An additional process
corner or a change to the extracted network can change both the critical path and
the verdict.

## Acknowledgements

Use OpenSTA as an external reference with the same netlist, SDC, libraries, parasitics and corner.

## Contribute and license

Attach a minimal path, units, timing corner and expected arrival time. Include the
relevant Liberty arc and SDC fragment when permitted. Sign off contributions with
`git commit -s`. See the [Apache license](LICENSE), [project notice](NOTICE) and
[third-party notices](THIRD_PARTY_NOTICES.md).
