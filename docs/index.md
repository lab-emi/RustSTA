---
title: RustSTA
description: "Read Liberty and SDC, apply parasitics and inspect timing paths."
---

# RustSTA

Read Liberty and SDC, apply parasitics and inspect timing paths. Check constrained endpoints and the coverage of transition, capacitance and fanout limits at each corner.

## Scope

<!-- facts:RustSTA -->
All 24 retained timing reports across the two December implementation batches have `drv_status=partial`. Examine unconstrained endpoints, missing limits and unevaluated checks before using the reported slack.
<!-- /facts:RustSTA -->

## Read the guides

- [Quickstart](guide/quickstart.md)
- [Checking](guide/checking.md)
- [Timing](guide/timing.md)

## Acknowledgments

Use OpenSTA as an external reference with the same netlist, SDC, libraries, parasitics and corner.
