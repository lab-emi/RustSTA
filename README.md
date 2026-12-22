<p align="center">
  <img src="docs/assets/ruststa-wordmark.svg" alt="RustSTA — Multi-corner static timing" width="360">
</p>

<p align="center">
  <strong>Clean-room, deterministic pure-Rust static timing analysis (STA), Exact CPPR, crosstalk/SI, CCS driver modeling, and VCD/SAIF power analysis.</strong><br>
  1.73×–2.61× faster 3-corner signoff vs OpenSTA 3.2.0 on Apple M6 (0% GPU E2E) · ≤ 0.30 ps Phase 10 parity · Zero-clone <code>Arc&lt;TimingLib&gt;</code> ECO engine<br><br>
  <a href="https://lab-emi.github.io/RustEDA/modules/ruststa/">Documentation</a> ·
  <a href="https://github.com/lab-emi/RustEDA">RustEDA Suite</a> ·
  <a href="https://lab-emi.github.io/RustEDA/benchmarks/multi-design/">Apple M6 Benchmarks</a> ·
  <a href="docs/development-status.md">Development Status</a> ·
  <a href="LICENSE">Apache-2.0</a>
</p>

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="docs/assets/ruststa-banner.svg">
  <img src="docs/assets/ruststa-banner.gif" alt="RustSTA pipeline: gate netlist, Liberty, SDC and SPEF inputs feeding a timing graph to report bounded critical paths" width="1200">
</picture>

## Why RustSTA?

In traditional RTL-to-GDS flows, **OpenSTA** is launched multiple times per corner via process restarts and full file reloads. **RustSTA** is a clean-room, **100% pure-Rust** replacement for OpenSTA delivering **sub-picosecond Phase 10 setup parity** at **1.73×–2.61× faster same-host 3-corner signoff** (`1.09–3.13 s` vs `2.66–6.52 s` in `3× OpenSTA 3.2.0` on Apple M6 12T on identical voltage corners, **`0% GPU / 100% CPU`**) and **3.04×–3.15× faster incremental resizer loops**:

- **Sub-Picosecond OpenSTA 3.2.0 Parity (`≤ 0.30 ps` Phase 10 TT/SS)**: Matches `OpenSTA 3.2.0` within **`≤ 0.2978 ps`** across all **20 / 20** live Phase 10 clocked TT/SS corners across IHP SG13G2, SKY130A, and GF180MCU D.
- **Full Signoff Timing & Signal Integrity**: Supports multi-corner NLDM + **CCS high-resistance driver modeling**, **Exact Common Path Pessimism Removal (CPPR)**, **generated clocks** (`create_generated_clock`), **decoupled PVT × RC scenario matrices**, and **Crosstalk / Signal Integrity (SI)** — all verified `< 1 ps` against OpenSTA 3.2.0.
- **Pure-Rust VCD/SAIF Power Engine (`ruststa power`)**: Streams VCD (directly from `RustSim`) and SAIF switching activity into internal/switching/leakage power reports and binary `power.rbin` tables consumed directly by `RustROAD ir-drop` and `rustroad pdn`.
- **Zero-Clone Incremental `Arc<TimingLib>` Engine**: Shares parsed Liberty tables across incremental ECO sessions, powering `RustROAD`'s in-memory `rustroad-resizer` at **3.04×–3.15× speedup** (single-thread SKY130 incremental session benchmark) with bit-identical results across `1 / 2 / 4 / 8` threads.
- **Explicit CPU vs. Apple Metal GPU Participation (`--device auto`)**: Standard single-pass signoff STA and all E2E RTL-to-GDS flows run **100% pure-Rust CPU (`0% GPU`)** under `--device auto` to avoid host-to-GPU upload overhead; for large resident timing graphs (`722k` nodes / `1M` arcs, `K = 128`), Apple M6 **Metal DF64 / F32** propagation runs the kernel in **`8.1 ms` DF64 / `5.6 ms` F32** vs `9.2 ms` 12T / `54.4 ms` 1T CPU (**`1.14× / 1.64×` vs 12T kernel**, **`6.72× / 9.71×` vs 1T kernel**; one-shot totals incl. upload/readback are `48.3 / 43.3 ms` vs `39.6 ms` 12T CPU).

---

## Verified Same-Host Apple M6 Benchmarks & Oracle Parity

All measurements come from live same-host Apple M6 (`12` cores, `32 GiB` UMA, `macOS 27.3 arm64`) comparisons against `OpenSTA 3.2.0` on identical voltage corners ([Same-Host Multi-Design](https://lab-emi.github.io/RustEDA/benchmarks/multi-design/) · [Phase 10 Campaign](https://lab-emi.github.io/RustEDA/benchmarks/phase10-pure-rust-campaign/)):

| Benchmark / Verification Gate (Same Apple M6 Host) | RustSTA | Reference (`OpenSTA 3.2.0`) | RustSTA Delta | Compute / GPU |
| --- | ---: | ---: | --- | :---: |
| **`sky130_sha256_core` 3-corner signoff** (SS+TT+FF, 12T) | **1.09 s** | `2.85 s` (`3× OpenSTA 3.2.0`) | **2.61× faster** | **CPU (0% GPU)** |
| **`ihp_aes_core` 3-corner signoff** (SS+TT+FF, 12T) | **3.13 s** | `6.52 s` (`3× OpenSTA 3.2.0`) | **2.08× faster** | **CPU (0% GPU)** |
| **`ihp_picorv32_top` 3-corner signoff** (SS+TT+FF, 12T) | **2.63 s** | `5.17 s` (`3× OpenSTA 3.2.0`) | **1.97× faster** | **CPU (0% GPU)** |
| **`ihp_sha256_core` 3-corner signoff** (SS+TT+FF, 12T) | **1.54 s** | `2.66 s` (`3× OpenSTA 3.2.0`) | **1.73× faster** | **CPU (0% GPU)** |
| **Phase 10 3-PDK live parity** (20/20 TT/SS corners, incl. SRAM) | **≤ 0.2978 ps max Δ** | OpenSTA 3.2.0 | **20 / 20 PASS (< 1 ps)** | **CPU (0% GPU)** |
| **CPPR, Generated Clocks, SI/Crosstalk, CCS, Power** | **All verified** | OpenSTA 3.2.0 / `RustSpice` | **Phase 2 gates PASSED** | **CPU (0% GPU)** |
| **Zero-clone `Arc<TimingLib>` incremental ECO** | **3.04×–3.15×** | Cold session reload (SKY130 1T) | **Powers `rustroad resize`** | **CPU (0% GPU)** |
| **Resident Metal DF64 / F32 propagation kernel** (`722k` nodes / `1M` arcs) | **8.1 ms / 5.6 ms** kernel | `54.4 ms` (1T) / `9.2 ms` (12T) CPU | **1.14× / 1.64× vs 12T kernel** *(one-shot `48.3/43.3` vs `39.6 ms` CPU)* | **Apple M6 Metal GPU** |

---

## Core Capabilities

- **NLDM + CCS + SPEF RC Waveforms**: 1D–3D Liberty lookup tables, CCS high-R driver receiver models, SRAM macro timing, early/late OCV derates, Exact CPPR, generated clocks, decoupled PVT × RC scenarios, crosstalk/SI delta-delay, Elmore/effective-capacitance (`f64`) charge fitting, and propagated clocks.
- **Deterministic Parallel Timing Graph**: Contiguous SoA/CSR buffers (`rusteda-compute`) with level-parallel Rayon CPU, Apple Silicon Metal DF64/F32, and NVIDIA CUDA backends, `O(V + E)` topological DP, heap-bounded top-K path extraction (`--max-paths`, `--max-expansions`), and SCC cycle detection.
- **Streaming Power & SDF Export**: `ruststa power` (vectorless, streaming VCD, SAIF → human-readable `--format text` or `rusteda.v1` JSON + `power.rbin`) and IEEE 1497 SDF export for `RustSim` gate-level timing verification.
- **Agent-Ready Workspace CLI**: Shared mmap workspace (`--workspace`, `--base-rev`), unified global `--device <auto|cpu|gpu|metal|cuda>` (default `auto`), `--threads 0`, `--format <text|json>`, shell-safe handles (`path1`, `rev3`), and explicit scope fields (`corner`, `wire_model`, `unconstrained_endpoints`).

## Quick Start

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

For your own design, substitute your file names in this template.

```sh
# Build the CLIs (or via superproject: ./dev build RustSTA --release)
cargo build --locked --release -p rusteda-cli -p ruststa-cli

# Import design, run multi-corner STA (--device auto default), inspect summary & VCD power
WS=.work/timing_ws
rusteda init --workspace "$WS" --format json
rusteda import --workspace "$WS" --base-rev rev0 \
  --lib cells_tt.lib --corner tt --spef routed.spef --spef-corner tt \
  --netlist routed.v --sdc design.sdc --format json
ruststa --device auto run --workspace "$WS" --base-rev rev1 \
  --threads 0 --max-paths 10 --max-state-gib 2 --format json
ruststa report --workspace "$WS" --rev rev2 --section summary --format text
ruststa power --workspace "$WS" --rev rev2 --lib cells_tt.lib \
  --vcd activity.vcd --vcd-scope tb/dut --out-rbin power.rbin --format json
```

See [Quickstart](docs/guide/quickstart.md), [Backends & `--device auto`](docs/guide/backends.md), [CLI Reference](docs/reference/cli.md), and [SPEF & RC Waveforms](docs/guide/spef.md).

## Honest Scope & Known Limits

- **Explicit diagnostics on edge cases**: ECSM current models and exotic SDC exceptions outside the supported subset emit explicit coded diagnostics rather than silent approximations.
- **CPU baseline & GPU scheduling**: Deterministic Rayon `f64` CPU execution is the signoff baseline (`0% GPU` for all single-pass and E2E runs under `--device auto`), while large resident GPU sessions can engage Apple Metal DF64/F32 or NVIDIA CUDA (falling back safely to CPU if no GPU is available).

## License

Apache-2.0 — see [LICENSE](LICENSE).
