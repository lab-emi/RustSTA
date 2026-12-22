---
title: RustSTA
description: "Read Liberty and SDC, apply parasitics and inspect timing paths."
---

# RustSTA

Read Liberty and SDC, apply parasitics and inspect timing paths. Check constrained endpoints and the coverage of transition, capacitance and fanout limits at each corner.

## Scope

A timing report can have positive slack and still have `drv_status=partial`. Check how many endpoints are unconstrained, which pins lack limits and whether any checks were unevaluated. Keep these fields when comparing design revisions.

## Read the guides

- [Quickstart](guide/quickstart.md)
- [Checking](guide/checking.md)
- [Timing](guide/timing.md)

## Acknowledgments

Use OpenSTA as an external reference with the same netlist, SDC, libraries, parasitics and corner.
