// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! Tag-independent f64 waveform preparation (STA-REQ-0723).
use crate::engine::delay::{nldm, rc_fast};
pub(crate) mod reuse;
pub(crate) mod solves;
use super::*;
use crate::engine::delay::ccs::CcsDrive;
use rusteda_compute::rc::{self, Pi};
use rusteda_compute::timing::{ArcClass, ArcValues, lut::lookup};

/// The worst slew, its driver waveform and that waveform's root crossing at one node, per
/// [tr * 2 + an].
type NodeWave = ([f64; 4], [Option<(f64, f64)>; 4], [Option<DriveRoot>; 4]);

/// The root crossing of the output trip point of a driver waveform, with the pi load and the
/// output trip point it was solved for (`STA-REQ-0729`). A net arc of that driver whose pi and
/// output trip point are bit-identical takes it instead of solving the same crossing again.
#[derive(Debug, Clone, Copy)]
pub(crate) struct DriveRoot {
    pi: Pi,
    output: f64,
    crossing: f64,
    ccs_far: Option<[f64; 2]>,
}

impl DriveRoot {
    fn ccs(drive: CcsDrive, output: f64) -> Self {
        Self {
            pi: drive.pi,
            output,
            crossing: drive.timing.root.delay,
            ccs_far: Some([drive.timing.far.delay, drive.timing.far.slew]),
        }
    }

    /// Whether this crossing was solved for the pi `pi` and the output trip point `output`.
    fn solves(&self, pi: Pi, output: f64) -> bool {
        self.pi.near.to_bits() == pi.near.to_bits()
            && self.pi.far.to_bits() == pi.far.to_bits()
            && self.pi.resistance.to_bits() == pi.resistance.to_bits()
            && self.output.to_bits() == output.to_bits()
    }
}

/// [`rc::wire_from_driver`] of a net wire after the driver waveform `(res, duration)` into `pi`,
/// taking the driver's root crossing `root` when it was solved for the same pi and output trip
/// point: the crossing is a function of them, the resistance and the duration alone, so taking it
/// changes no bit (`STA-REQ-0729`). Any other root is solved again.
fn wire_after_driver(
    pi: Pi,
    res: f64,
    duration: f64,
    root: Option<DriveRoot>,
    tau: f64,
    t: rc::Thresholds,
) -> Result<(f64, f64), ComputeError> {
    let solved = root.filter(|r| r.solves(pi, t.output)).map(|r| r.crossing);
    rc_fast::wire(pi, res, duration, solved, tau, t)
}

/// The tag-independent RC values of every arc of `lowered` under `wire` (`STA-REQ-0723`), and,
/// with `wire_records`, the first moment of every extracted net arc in its wire record.
#[allow(clippy::too_many_arguments)]
pub(crate) fn prepare(
    lowered: &mut LoweredCorner<'_>,
    graph: &TimingGraph,
    view: &NetlistView<'_>,
    wire: &dyn WireModel,
    lib: &TimingLib,
    max_bytes: u64,
    wire_records: bool,
    prior: Option<reuse::Prior<'_>>,
) -> Result<(), Diag> {
    let extracted = wire.scope_name() == "spef_rc";
    if !extracted && !lib.has_mixed_thresholds() && lowered.derates.is_identity() {
        return Ok(());
    }
    let n = lowered.csr.nodes();
    let arcs = lowered.csr.in_arcs.len();
    // The arcs that a cone lowering left out are charged as if they were prepared, so that the
    // budgets decide, and report, as for the whole graph (STA-REQ-0713).
    let charged_arcs = (arcs as u64).saturating_add(lowered.pruned.arcs());
    // The sweep also holds the per-node rows and finished wave, plus one load
    // entry per arc while it runs.
    let bytes = (n as u64)
        .saturating_mul(32 + 96 + 56 + 128)
        .saturating_add(charged_arcs.saturating_mul(192));
    if bytes > max_bytes {
        return Err(Diag::error("T0023", "RC arc state budget exceeded"));
    }
    let charge_evaluations = rc::charge::Budget::default().max_evaluations as u64;
    let has_ccs = lib.has_ccs();
    let arc_work = |cls: &ArcClass| {
        // A wire: three bracketed sink crossings (64 doublings, 100 bisections, two cascades
        // each) and one root crossing (STA-REQ-0729); a cell arc: bounded charge callback work
        // (two table + five ramp evaluations each), one duration fit and three root crossings.
        // STA-REQ-0733, STA-REQ-0734. Keep the per-job work rejection before allocation.
        let mut evaluations = if !extracted {
            1
        } else if cls.is_wire() {
            3 * (64 + 100) * 2 + 80
        } else {
            7 * charge_evaluations + 56 * 48 * 2 + 3 * 80
        };
        if extracted
            && !cls.is_wire()
            && has_ccs
            && let Some(models) = &lib.ccs
        {
            let ccs_steps = (models.limits.max_ccs_steps as u64)
                .saturating_mul(models.limits.max_ccs_iterations as u64);
            evaluations = evaluations.saturating_add(ccs_steps);
        }
        let mut work = 0u64;
        for ti in 0..2 {
            for to in 0..2 {
                if cls.allows(ti, to) {
                    work = work.saturating_add(2 * evaluations);
                }
            }
        }
        work
    };
    // Every term is non-negative, so the saturating sum is the same in any order.
    let mut work = 0u64;
    for a in lowered.csr.in_arcs.iter() {
        work = work.saturating_add(arc_work(&lowered.luts.classes[a.class as usize]));
    }
    for &(flags, count) in lowered.pruned.by_flags() {
        let cls = ArcClass {
            flags,
            ..ArcClass::default()
        };
        work = work.saturating_add(arc_work(&cls).saturating_mul(count));
    }
    if work > max_bytes.saturating_mul(8) {
        return Err(Diag::error(
            "T0078",
            format!(
                "RC numeric work budget exceeded: {work} > {}; --max-state-gib also bounds waveform work",
                max_bytes.saturating_mul(8)
            ),
        ));
    }
    let start = Instant::now();
    // The preparation is a function of the CSR, the tables, the loads and the starts alone: a
    // previous preparation of this problem (the clock propagation prepares it again for every
    // clock and launch stage) is released before the next one is allocated, so that the two
    // never coexist (AGENTS rule 9).
    lowered.arc_values = Vec::new();
    lowered.wires = Vec::new();
    lowered.drives = Vec::new();
    lowered.rc_cache = Default::default();
    let mut arc_values = vec![ArcValues::default(); arcs];
    // The arc values hold every delay and transition; the wire records only keep the first
    // moments for the callers that compare or report them.
    let mut wires = vec![WireRec::default(); if wire_records { arcs } else { 0 }];
    let shared: &LoweredCorner<'_> = lowered;
    let mut cache = reuse::Cache::default();
    let ordered = sources_precede(shared);
    // Library-dependent CCS aggressor and mixed-trip-point models require a
    // fresh sweep. Back edges also invalidate the prefix dependency invariant.
    let retain =
        extracted && wire_records && ordered && !lib.has_mixed_thresholds() && !lib.has_ccs();
    if retain {
        // Charge the additional input snapshots, root indices and a
        // conservative upper bound for the sparse output roots.
        let snapshots = (n as u64)
            .saturating_mul(112 + size_of::<[Option<DriveRoot>; 4]>() as u64)
            .saturating_add(
                (view.num_nets() as u64)
                    .saturating_mul(size_of::<([Option<DriverLoad>; 4], bool)>() as u64),
            );
        if bytes.saturating_add(snapshots) > max_bytes {
            return Err(Diag::error("T0023", "RC waveform cache budget exceeded"));
        }
        cache.save_inputs(graph, view, wire, lib);
        // Only standard immutable library tables are eligible. Synthetic
        // latch tables are rebuilt on each analysis and can reuse indices.
        if std::ptr::eq(shared.luts.luts.as_ref(), lib.lut_bank.luts.as_slice())
            && std::ptr::eq(shared.luts.data.as_ref(), lib.lut_bank.data.as_slice())
        {
            cache.solve_budget = max_bytes - bytes - snapshots;
        }
    }
    let prior = prior.filter(|p| retain && p.compatible(shared, &cache, lib));
    if let Some(old) = prior
        && old
            .lowered
            .rc_cache
            .library
            .upgrade()
            .is_some_and(|p| std::ptr::eq(p.as_ref(), lib))
        && let Some(solves) =
            solves::Solves::for_problem(&old.lowered.rc_cache.solves, arcs, cache.solve_budget)
    {
        let _ = cache.solves.set(solves.clone());
    }
    // Grow the numerical memo lazily when sparse edits begin. Cold
    // sweeps and broad post-placement rebinds would populate it with
    // one-off solutions and evict those used by the next checkpoint.
    if prior.is_some_and(|p| p.live.is_none()) {
        lowered.rc_cache.solves.clone_from(&cache.solves);
    }
    let shared: &LoweredCorner<'_> = lowered;
    let mut evaluated = n;
    // Clock propagation has very few starts and only reaches a small
    // part of the levelized graph. Avoid a task and two synchronization
    // objects per unused node. This selection never changes arc order.
    let sparse_starts = !wire_records && shared.starts.slew.len() < n / 16;
    let drives = if ordered && !sparse_starts && arcs >= n / 8 && rayon::current_num_threads() > 1 {
        sweep_levels(
            shared,
            graph,
            view,
            wire,
            lib,
            &mut arc_values,
            &mut wires,
            retain.then_some(&mut cache),
            prior,
            &mut evaluated,
        )?
    } else {
        sweep_in_order(
            shared,
            graph,
            view,
            wire,
            lib,
            &mut arc_values,
            &mut wires,
            &mut cache,
            prior,
            &mut evaluated,
        )?
    };
    lowered.rc_evaluated = evaluated;
    if retain {
        lowered.rc_cache = cache;
    }
    lowered.arc_values = arc_values;
    lowered.wires = wires;
    lowered.drives = drives;
    lowered.lower_s += start.elapsed().as_secs_f64();
    Ok(())
}

/// Whether every lowered arc reads a node that precedes its destination in the topological order,
/// so that the finished state of a node's sources is final when the node is prepared.
fn sources_precede(lowered: &LoweredCorner<'_>) -> bool {
    let in_ptr = &lowered.csr.in_ptr;
    lowered.csr.level_ptr.windows(2).all(|pair| {
        let first = pair[0] as usize;
        lowered.csr.in_arcs[in_ptr[first] as usize..in_ptr[pair[1] as usize] as usize]
            .iter()
            .all(|arc| (arc.src as usize) < first)
    })
}

/// The finished waves of the sources that [`node_wave`] reads.
trait Sources {
    /// The worst slew, its driver waveform and that waveform's root crossing at `src` for
    /// [tr * 2 + an] = `j`.
    fn wave(&self, src: usize, j: usize) -> (f64, Option<(f64, f64)>, Option<DriveRoot>);
}

/// The waves of an in-order sweep: a node not yet swept reads as absent.
struct Swept<'s> {
    slews: &'s [[f64; 4]],
    drives: &'s [[Option<(f64, f64)>; 4]],
    /// `root_of[v]` indexes `roots` for a node with any root crossing.
    root_of: &'s [u32],
    roots: &'s [[Option<DriveRoot>; 4]],
}

impl Sources for Swept<'_> {
    fn wave(&self, src: usize, j: usize) -> (f64, Option<(f64, f64)>, Option<DriveRoot>) {
        let root = self
            .roots
            .get(self.root_of.get(src).copied().unwrap_or(u32::MAX) as usize)
            .and_then(|r| r[j]);
        (self.slews[src][j], self.drives[src][j], root)
    }
}

/// The finished wave of one node in a dependency-ordered sweep.
#[derive(Debug, Default)]
struct Wave {
    unchanged: bool,
    reused: bool,
    slew: [f64; 4],
    drive: [Option<(f64, f64)>; 4],
    /// The root crossings, only for a node with any.
    root: Option<Box<[Option<DriveRoot>; 4]>>,
}

impl Sources for [Wave] {
    fn wave(&self, src: usize, j: usize) -> (f64, Option<(f64, f64)>, Option<DriveRoot>) {
        let w = &self[src];
        (w.slew[j], w.drive[j], w.root.as_ref().and_then(|r| r[j]))
    }
}

/// [`node_wave`] of every node in topological order, one at a time: the sweep when an arc reads a
/// node that does not precede its destination. Returns the driver waveforms of the nodes, or the
/// first error in that order.
#[allow(clippy::too_many_arguments)]
fn sweep_in_order(
    lowered: &LoweredCorner<'_>,
    graph: &TimingGraph,
    view: &NetlistView<'_>,
    wire: &dyn WireModel,
    lib: &TimingLib,
    arc_values: &mut [ArcValues],
    wires: &mut [WireRec],
    cache: &mut reuse::Cache,
    prior: Option<reuse::Prior<'_>>,
    evaluated: &mut usize,
) -> Result<Vec<[Option<(f64, f64)>; 4]>, Diag> {
    let n = lowered.csr.nodes();
    cache.slews = vec![[absent(0), absent(1), absent(0), absent(1)]; n];
    cache.root_of.reserve(n);
    let mut drives = vec![[None; 4]; n];
    let mut unchanged = vec![false; n];
    for v in 0..n {
        let range = reuse::range(lowered, v);
        // A sparse clock problem has many isolated, unseeded positions.
        // Leave their preinitialized absent state intact.
        if prior.is_none()
            && lowered.start_ccs_drives.is_empty()
            && (range.is_empty()
                || wires.is_empty()
                    && lowered.csr.in_arcs[range.clone()].iter().all(|e| {
                        let s = cache.slews[e.src as usize];
                        s == [absent(0), absent(1), absent(0), absent(1)]
                    }))
            && lowered.starts.find(v as u32).is_none()
        {
            cache.root_of.push(u32::MAX);
            continue;
        }
        let mapped = prior.and_then(|old| old.position(graph.order()[v]).map(|p| (old, p)));
        if let Some((old, p)) = mapped
            && let Some((slew, drive, root)) = old.reuse(
                lowered,
                graph,
                cache,
                |src| unchanged[src],
                v,
                p,
                &mut arc_values[range.clone()],
                &mut wires[range.clone()],
            )
        {
            cache.slews[v] = slew;
            drives[v] = drive;
            cache.push_root(root);
            unchanged[v] = true;
            *evaluated -= 1;
            continue;
        }
        let swept = Swept {
            slews: &cache.slews,
            drives: &drives,
            root_of: &cache.root_of,
            roots: &cache.roots,
        };
        let root;
        (cache.slews[v], drives[v], root) = node_wave(
            lowered,
            graph,
            view,
            wire,
            lib,
            v,
            &mut arc_values[range.clone()],
            wires.get_mut(range).unwrap_or_default(),
            &swept,
        )?;
        cache.push_root(root);
        unchanged[v] =
            mapped.is_some_and(|(old, p)| old.same_wave(p, cache.slews[v], &drives[v], root));
    }
    Ok(drives)
}

/// Each level reads an immutable prefix and writes contiguous, disjoint
/// slices of the CSR arc table. No per-node locks, work queues or atomic
/// fan-in counters are needed. Merge errors in topological order.
struct Sweep<'a> {
    lowered: &'a LoweredCorner<'a>,
    graph: &'a TimingGraph,
    view: &'a NetlistView<'a>,
    wire: &'a dyn WireModel,
    lib: &'a TimingLib,
    prior: Option<(reuse::Prior<'a>, &'a reuse::Cache)>,
}

impl Sweep<'_> {
    fn run(
        &self,
        done: &[Wave],
        first: usize,
        level: &mut [Wave],
        values: &mut [ArcValues],
        records: &mut [WireRec],
    ) -> Result<(), Diag> {
        let offsets = &self.lowered.csr.in_ptr;
        let base = offsets[first] as usize;
        if level.len() >= 24 {
            let mid = level.len() / 2;
            let split = offsets[first + mid] as usize - base;
            let (left, right) = level.split_at_mut(mid);
            let (a, b) = values.split_at_mut(split);
            let (x, y) = records.split_at_mut(split.min(records.len()));
            let (lo, hi) = rayon::join(
                || self.run(done, first, left, a, x),
                || self.run(done, first + mid, right, b, y),
            );
            lo?;
            return hi;
        }
        for (i, out) in level.iter_mut().enumerate() {
            let v = first + i;
            let range = offsets[v] as usize - base..offsets[v + 1] as usize - base;
            let arcs = &mut values[range.clone()];
            let wires = records.get_mut(range).unwrap_or_default();
            let mapped = self
                .prior
                .and_then(|(old, cache)| Some((old, cache, old.position(self.graph.order()[v])?)));
            let saved = mapped.and_then(|(old, cache, p)| {
                old.reuse(
                    self.lowered,
                    self.graph,
                    cache,
                    |src| done[src].unchanged,
                    v,
                    p,
                    arcs,
                    wires,
                )
            });
            let (slew, drive, root) = match saved {
                Some(w) => w,
                None => node_wave(
                    self.lowered,
                    self.graph,
                    self.view,
                    self.wire,
                    self.lib,
                    v,
                    arcs,
                    wires,
                    done,
                )?,
            };
            let reused = saved.is_some();
            let unchanged =
                reused || mapped.is_some_and(|(old, _, p)| old.same_wave(p, slew, &drive, root));
            *out = Wave {
                unchanged,
                reused,
                slew,
                drive,
                root: root.iter().any(Option::is_some).then(|| Box::new(root)),
            };
        }
        Ok(())
    }
}

#[allow(clippy::too_many_arguments)]
fn sweep_levels(
    lowered: &LoweredCorner<'_>,
    graph: &TimingGraph,
    view: &NetlistView<'_>,
    wire: &dyn WireModel,
    lib: &TimingLib,
    arc_values: &mut [ArcValues],
    wires: &mut [WireRec],
    mut cache: Option<&mut reuse::Cache>,
    prior: Option<reuse::Prior<'_>>,
    evaluated: &mut usize,
) -> Result<Vec<[Option<(f64, f64)>; 4]>, Diag> {
    let n = lowered.csr.nodes();
    let mut waves = Vec::with_capacity(n);
    let sweep = Sweep {
        lowered,
        graph,
        view,
        wire,
        lib,
        prior: prior.zip(cache.as_deref()),
    };
    for bound in lowered.csr.level_ptr.windows(2) {
        let first = bound[0] as usize;
        let last = bound[1] as usize;
        if first == last {
            continue;
        }
        waves.resize_with(last, Wave::default);
        let (done, level) = waves.split_at_mut(first);
        let range = lowered.csr.in_ptr[first] as usize..lowered.csr.in_ptr[last] as usize;
        sweep.run(
            done,
            first,
            level,
            &mut arc_values[range.clone()],
            wires.get_mut(range).unwrap_or_default(),
        )?;
    }
    if let Some(c) = cache.as_deref_mut() {
        c.slews.reserve(n);
        c.root_of.reserve(n);
    }
    Ok(waves
        .into_iter()
        .map(|wave| {
            *evaluated -= usize::from(wave.reused);
            if let Some(c) = cache.as_deref_mut() {
                c.slews.push(wave.slew);
                c.push_root(wave.root.map_or([None; 4], |r| *r));
            }
            wave.drive
        })
        .collect())
}

/// A bound's driving waveform. Include the optional crossing, even when
/// the delay routine can also derive it from a pi and the driver.
pub(crate) type InputWave = (f64, Option<(f64, f64)>, Option<DriveRoot>);

pub(crate) fn load_bits(load: DriverLoad) -> [u64; 4] {
    match load {
        DriverLoad::Lumped { c } => [0, c.to_bits(), 0, 0],
        DriverLoad::Pi { c_near, r, c_far } => [1, c_near.to_bits(), r.to_bits(), c_far.to_bits()],
    }
}

fn root_bits(r: Option<DriveRoot>) -> Option<([u64; 5], Option<[u64; 2]>)> {
    r.map(|r| {
        (
            [r.pi.near, r.pi.far, r.pi.resistance, r.output, r.crossing].map(f64::to_bits),
            r.ccs_far.map(|a| a.map(f64::to_bits)),
        )
    })
}

/// Only extracted NLDM has a complete, bound-independent solver once these
/// arguments are fixed. In particular a generic wire load model can use the
/// bound directly, and CCS can use bound-specific aggressors. The caller
/// applies any early/late delay factors *after* this unscaled solve.
pub(crate) fn same_bound_inputs(
    early: InputWave,
    late: InputWave,
    caps: [f64; 2],
    raw: &GraphArc,
    target: NetTarget,
    tr: Tr,
    wire: &dyn WireModel,
) -> bool {
    let drive = |v: Option<(f64, f64)>| v.map(|(r, t)| (r.to_bits(), t.to_bits()));
    if early.0.to_bits() != late.0.to_bits()
        || caps[0].to_bits() != caps[1].to_bits()
        || drive(early.1) != drive(late.1)
        || root_bits(early.2) != root_bits(late.2)
        || wire.scope_name() != "spef_rc"
    {
        return false;
    }
    let net = match raw.kind {
        ArcKind::Net { net } => {
            let moment = |an| wire.elmore(raw.dst, tr, an).map(f64::to_bits);
            if moment(An::Early) != moment(An::Late) {
                return false;
            }
            net
        }
        _ => match target {
            NetTarget::Net(net) => net,
            _ => return true,
        },
    };
    let load = |an| wire.physical_load(net, tr, an).map(load_bits);
    load(An::Early) == load(An::Late)
}

/// The arcs into the node `v`, from the finished state of its sources. Writes only this node's
/// rows of the arc tables (`wires` empty without wire records) and returns its wave; no other
/// node reads them before this level ends.
#[allow(clippy::too_many_arguments)]
fn node_wave(
    lowered: &LoweredCorner<'_>,
    graph: &TimingGraph,
    view: &NetlistView<'_>,
    wire: &dyn WireModel,
    lib: &TimingLib,
    v: usize,
    arc_values: &mut [ArcValues],
    wires: &mut [WireRec],
    sources: &(impl Sources + ?Sized),
) -> Result<NodeWave, Diag> {
    let node = graph.order()[v];
    let mut own_slew = [absent(0), absent(1), absent(0), absent(1)];
    let mut own_drive = [None; 4];
    let mut own_root = [None; 4];
    if let Some(k) = lowered.starts.find(v as u32) {
        own_slew.copy_from_slice(&lowered.starts.slew[k * 4..k * 4 + 4]);
        if let Some(d) = lowered.start_drives.get(&node) {
            own_drive = *d;
        }
    }
    if let Some(drives) = lowered.start_ccs_drives.get(&node) {
        for (i, drive) in drives.iter().enumerate() {
            if let Some(drive) = drive {
                let t = lib.node_thresholds(view, node).rc(i >= 2);
                own_root[i] = Some(DriveRoot::ccs(*drive, t.output));
            }
        }
    }
    let first = lowered.csr.in_ptr[v] as usize;
    let target = view.node_net(node);
    let nldm = !lib.has_ccs();
    for (offset, values) in arc_values.iter_mut().enumerate() {
        let k = first + offset;
        let mut record = wires.get_mut(offset);
        let in_arc = lowered.csr.in_arcs[k];
        let cls = lowered.luts.classes[in_arc.class as usize];
        let raw = lowered.csr_raw_arc(graph, k);
        debug_assert_eq!(raw.dst, node);
        for ti in 0..2 {
            for to in 0..2 {
                if !cls.allows(ti, to) {
                    continue;
                }
                let mut early = None;
                let caps = [lowered.load[v][to * 2], lowered.load[v][to * 2 + 1]];
                for an in 0..2 {
                    let input @ (s, drive, root) = sources.wave(in_arc.src as usize, ti * 2 + an);
                    if s == absent(an) {
                        continue;
                    }
                    let value = if let Some((prev, value)) = early
                        && nldm
                        && same_bound_inputs(prev, input, caps, &raw, target, Tr::ALL[to], wire)
                    {
                        value
                    } else {
                        bound_arc_value(
                            &lowered.luts,
                            &cls,
                            &raw,
                            Some(view),
                            lib.node_thresholds(view, raw.src),
                            lib.node_thresholds(view, raw.dst),
                            target,
                            lowered.rc_cache.solves.get().map(AsRef::as_ref),
                            wire,
                            lib,
                            lowered.load[v][to * 2 + an],
                            s,
                            to,
                            an,
                            drive,
                            root,
                        )?
                    };
                    if an == 0 {
                        early = Some((input, value));
                    }
                    if let (Some(tau), Some(record)) = (value.tau, record.as_deref_mut()) {
                        record.delay[to * 2 + an] = tau;
                    }
                    let j = (ti * 2 + to) * 2 + an;
                    let q = value.slew;
                    values.delay[j] = value.delay * lowered.derates.for_bound(An::ALL[an]);
                    values.slew[j] = q;
                    let dst = &mut own_slew[to * 2 + an];
                    if an == 0 && q < *dst || an == 1 && q > *dst {
                        *dst = q;
                        own_drive[to * 2 + an] = value.drive;
                        own_root[to * 2 + an] = value.root;
                    }
                }
            }
        }
    }
    Ok((own_slew, own_drive, own_root))
}

/// The value of one extracted arc for one input transition, output transition and bound.
#[derive(Debug, Clone, Copy)]
pub(crate) struct RcArcValue {
    pub delay: f64,
    pub slew: f64,
    /// The extracted first moment of a net arc.
    pub tau: Option<f64>,
    /// The driver waveform (Thevenin resistance in kOhm, source ramp duration in ns) of a cell
    /// arc into a pi load outside the lumped regime; the net's wires follow it (`STA-REQ-0729`).
    pub drive: Option<(f64, f64)>,
    /// The root crossing of `drive`.
    pub root: Option<DriveRoot>,
}

/// The value of the arc `raw` with the class `cls` for the input transition `s`, the output
/// transition `to` and the bound `an` under the extracted wire model `wire` (`STA-REQ-0723`).
/// `lumped_load` is the load of the arc's destination when its net has no extracted driver load;
/// `drive` is the driver waveform of the transition `s` at a net arc's source and `root`, when
/// known, the root crossing that waveform was solved with. The only
/// evaluation of an extracted arc: the waveform preparation of the propagation and the
/// transitions of the design rules (`STA-REQ-0809`) both use it. A cell arc into a pi load
/// follows the driver rule of `STA-REQ-0728` and `STA-REQ-0727`; a net arc whose driver has such
/// a waveform follows `STA-REQ-0729`, any other net arc `STA-REQ-0722`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn arc_value(
    luts: &CompiledLutBank<'_>,
    cls: &ArcClass,
    raw: &GraphArc,
    view: &NetlistView<'_>,
    wire: &dyn WireModel,
    lib: &TimingLib,
    lumped_load: f64,
    s: f64,
    to: usize,
    an: usize,
    drive: Option<(f64, f64)>,
    root: Option<DriveRoot>,
) -> Result<RcArcValue, Diag> {
    bound_arc_value(
        luts,
        cls,
        raw,
        Some(view),
        lib.node_thresholds(view, raw.src),
        lib.node_thresholds(view, raw.dst),
        view.node_net(raw.dst),
        None,
        wire,
        lib,
        lumped_load,
        s,
        to,
        an,
        drive,
        root,
    )
}

/// With fixed NLDM thresholds and a patched net row no frozen view is needed.
/// The full engine supplies the view for CCS and mixed-library boundaries.
#[allow(clippy::too_many_arguments)]
pub(crate) fn bound_arc_value(
    luts: &CompiledLutBank<'_>,
    cls: &ArcClass,
    raw: &GraphArc,
    view: Option<&NetlistView<'_>>,
    source: crate::engine::input::libview::CornerThresholds,
    destination: crate::engine::input::libview::CornerThresholds,
    target: NetTarget,
    solves: Option<&solves::Solves>,
    wire: &dyn WireModel,
    lib: &TimingLib,
    lumped_load: f64,
    s: f64,
    to: usize,
    an: usize,
    drive: Option<(f64, f64)>,
    root: Option<DriveRoot>,
) -> Result<RcArcValue, Diag> {
    let (tr, bound) = (Tr::ALL[to], An::ALL[an]);
    if let ArcKind::Net { net } = raw.kind {
        let converted_slew = source.convert_slew(destination, s, to == 1);
        if wire.scope_name() != "spef_rc" {
            let value = wire.load_delay(net, raw.dst, tr, bound, converted_slew);
            return Ok(RcArcValue {
                delay: value.delay + source.net_reference_shift(destination, s, to == 1),
                slew: value.slew,
                tau: None,
                drive: None,
                root: None,
            });
        }
        // RC keeps the driver waveform's slew convention. NLDM presents its
        // resulting abstract slew to the receiving library by interval/derate
        // conversion; remeasuring a curved RC waveform at the receiver's slew
        // thresholds would change the characterized-ramp model at a boundary.
        let mut t = source.rc(to == 1);
        t.input = destination.rc(to == 1).input;
        let tau = wire
            .elmore(raw.dst, tr, bound)
            .ok_or_else(|| Diag::error("T0077", "extracted first moment absent"))?;
        let primary = wire.primary_input(net);
        if let Some(root) = root
            && let Some([far_delay, far_slew]) = root.ccs_far
        {
            let far_tau = root.pi.resistance * root.pi.far;
            let share = (tau / far_tau).max(0.0);
            let slew = (s + share * (far_slew - s)).max(0.0);
            return Ok(RcArcValue {
                delay: share * (far_delay - root.crossing)
                    + source.net_reference_shift(destination, slew, to == 1),
                slew: source.convert_slew(destination, slew, to == 1),
                tau: Some(tau),
                drive: None,
                root: None,
            });
        }
        let pi = match (drive, wire.physical_load(net, tr, bound)) {
            (Some(drive), Some(DriverLoad::Pi { c_near, c_far, r })) if r > 0.0 => Some((
                drive,
                Pi {
                    near: c_near,
                    far: c_far,
                    resistance: r,
                },
            )),
            _ => None,
        };
        let solve = || match pi {
            // The driver solved this net's root crossing already when its pi and output trip
            // point are the same.
            Some(((res, duration), pi)) => wire_after_driver(pi, res, duration, root, tau, t),
            None => rc::wire(tau, s, t, primary),
        };
        let (d, q) = match solves {
            Some(cache) => cache.sink(to, s, pi, root, tau, t, primary, solve),
            None => solve(),
        }
        .map_err(|e| Diag::error("T0077", e.to_string()))?;
        return Ok(RcArcValue {
            delay: d,
            slew: source.convert_slew(destination, q, to == 1),
            tau: Some(tau),
            drive: None,
            root: None,
        });
    }
    let t = destination.rc(to == 1);
    let load = match target {
        NetTarget::Net(net) => wire.physical_load(net, tr, bound),
        _ => None,
    };
    let eval = |c| {
        let args = [s, c, c];
        (
            lookup(&luts.luts, &luts.data, cls.delay[to], args),
            lookup(&luts.luts, &luts.data, cls.slew[to], args),
        )
    };
    if let Some(DriverLoad::Pi { c_near, c_far, r }) = load {
        let pi = Pi {
            near: c_near,
            far: c_far,
            resistance: r,
        };
        let table = nldm::Pair::new(luts, cls, to, s);
        let eval = |cap| match &table {
            Some(pair) => {
                let (delay, q, ds) = pair.lookup_with_slope(cap);
                (delay, q, Some(ds))
            }
            None => {
                let (delay, q) = eval(cap);
                (delay, q, None)
            }
        };
        if let Some(cache) = solves {
            return cache
                .gate(cls, to, s, pi, t, eval)
                .map_err(|e| Diag::error("T0077", e.to_string()));
        }
        if lib.has_ccs()
            && let Some(view) = view
            && let Some((inst, local)) = raw.kind.inst_and_lib_arc()
            && let NetTarget::Net(net) = target
        {
            let cell = view.frozen().instances[inst as usize].cell;
            let compiled = lib.cell(view.cell_name(cell)).expect("timing graph cell");
            let global = compiled.arcs[local.index()];
            if let Some(ccs) = lib.ccs_pi(global, tr, s, pi, Some((view, net, bound)))? {
                return Ok(RcArcValue {
                    delay: ccs.root.delay,
                    slew: ccs.root.slew,
                    tau: None,
                    drive: None,
                    root: Some(DriveRoot::ccs(CcsDrive { pi, timing: ccs }, t.output)),
                });
            }
        }
        let p = crate::engine::delay::driver::with_derivative(pi, t, eval)
            .map_err(|e| Diag::error("T0077", e.to_string()))?;
        Ok(RcArcValue {
            delay: p.delay,
            slew: p.slew,
            tau: None,
            drive: p.drive,
            root: p.root_crossing.map(|crossing| DriveRoot {
                pi,
                output: t.output,
                crossing,
                ccs_far: None,
            }),
        })
    } else {
        let (d, q) = eval(lumped_load);
        Ok(RcArcValue {
            delay: d,
            slew: q.max(0.0),
            tau: None,
            drive: None,
            root: None,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn trips(output: f64) -> rc::Thresholds {
        rc::Thresholds {
            lower: 0.2,
            upper: 0.8,
            input: 0.5,
            output,
            derate: 1.0,
        }
    }

    // STA-REQ-0722, STA-REQ-0729. Compare with two independent scalar
    // calls. A one-bit change must force a solve even if both solves happen
    // to round to the same value.
    #[test]
    fn early_late_reuse_requires_the_same_wave_load_and_sink_moment() {
        use crate::engine::types::DelaySlew;
        struct Split {
            load: [DriverLoad; 2],
            tau: [f64; 2],
        }
        impl WireModel for Split {
            fn scope_name(&self) -> &'static str {
                "spef_rc"
            }
            fn physical_load(&self, _: NetRow, _: Tr, a: An) -> Option<DriverLoad> {
                Some(self.load[a.index()])
            }
            fn elmore(&self, _: NodeId, _: Tr, a: An) -> Option<f64> {
                Some(self.tau[a.index()])
            }
            fn driver_load(&self, _: NetRow, a: An, _: f64) -> DriverLoad {
                self.load[a.index()]
            }
            fn load_delay(&self, _: NetRow, _: NodeId, _: Tr, _: An, _: f64) -> DelaySlew {
                unreachable!()
            }
        }
        let net = NetRow(0);
        let edge = GraphArc {
            src: NodeId(0),
            dst: NodeId(1),
            kind: ArcKind::Net { net },
            sense: ArcSense::NonUnate,
        };
        let load = DriverLoad::Pi {
            c_near: 0.004,
            r: 0.7,
            c_far: 0.011,
        };
        let mut wire = Split {
            load: [load; 2],
            tau: [0.006; 2],
        };
        let t = trips(0.5);
        let mut derates = crate::engine::delay::derate::TimingDerate::default();
        derates.set(An::Early, 0.9).unwrap();
        derates.set(An::Late, 1.1).unwrap();
        let same = |wire: &Split, a: InputWave, b: InputWave, caps| {
            same_bound_inputs(a, b, caps, &edge, NetTarget::Net(net), Tr::Rise, wire)
        };
        let early = (0.03_f64, None, None);
        let check = |wire: &Split, late: f64, expected: bool| {
            let reuse = same(wire, early, (late, None, None), [0.015; 2]);
            assert_eq!(reuse, expected);
            let fresh = |an: An, s| rc::wire(wire.tau[an.index()], s, t, false).unwrap();
            let raw = fresh(An::Early, early.0);
            let actual = if reuse { raw } else { fresh(An::Late, late) };
            let reference = fresh(An::Late, late);
            let bits =
                |(d, s): (f64, f64), an| [(d * derates.for_bound(an)).to_bits(), s.to_bits()];
            assert_eq!(bits(actual, An::Late), bits(reference, An::Late));
            if reuse {
                assert_ne!(bits(raw, An::Early), bits(actual, An::Late));
            }
        };
        check(&wire, early.0, true);
        check(&wire, early.0.next_up(), false);
        check(&wire, 0.042, false);
        assert!(!same(&wire, early, early, [0.015, 0.015_f64.next_up()]));
        let drive = (early.0, Some((1.0, 0.02)), None);
        assert!(!same(
            &wire,
            drive,
            (early.0, Some((1.0, 0.02_f64.next_up())), None),
            [0.015; 2]
        ));
        let root = DriveRoot {
            pi: Pi {
                near: 0.004,
                far: 0.011,
                resistance: 0.7,
            },
            output: 0.5,
            crossing: 0.018,
            ccs_far: None,
        };
        let other = DriveRoot {
            crossing: root.crossing.next_up(),
            ..root
        };
        assert!(!same(
            &wire,
            (drive.0, drive.1, Some(root)),
            (drive.0, drive.1, Some(other)),
            [0.015; 2]
        ));
        wire.tau[1] = 0.008;
        check(&wire, early.0, false);
        wire.tau[1] = wire.tau[0];
        wire.load[1] = DriverLoad::Pi {
            c_near: 0.004,
            r: 0.7_f64.next_up(),
            c_far: 0.011,
        };
        check(&wire, early.0, false);
    }

    // STA-REQ-0729: a net wire takes its driver's root crossing only when that crossing was
    // solved for its own pi and output trip point; for any other pi or trip point it solves the
    // crossing itself, so its value is the plain solve's bit for bit.
    #[test]
    fn a_wire_takes_only_the_root_crossing_of_its_own_pi() {
        let pi = Pi {
            near: 0.004,
            far: 0.011,
            resistance: 0.7,
        };
        let t = trips(0.5);
        // The driver waveform of a cell arc into `pi` and its root crossing, as the cell arc's
        // value records them.
        let gate = rc::charge::gate(pi, t, 1.3, |c| (0.02 + 2.0 * c, 0.03 + 4.0 * c)).unwrap();
        let (res, duration, tau) = (gate.resistance, gate.duration, 0.006);
        assert!(res > 0.0 && duration > 0.0);
        let own = DriveRoot {
            pi,
            output: t.output,
            crossing: gate.root_crossing,
            ccs_far: None,
        };
        let bits = |v: (f64, f64)| (v.0.to_bits(), v.1.to_bits());
        let plain = |pi: Pi, t: rc::Thresholds| {
            bits(rc::wire_from_driver(pi, res, duration, tau, t).unwrap())
        };
        let given = |pi: Pi, root: Option<DriveRoot>, t: rc::Thresholds| {
            bits(wire_after_driver(pi, res, duration, root, tau, t).unwrap())
        };
        assert_eq!(given(pi, Some(own), t), plain(pi, t));
        assert_eq!(given(pi, None, t), plain(pi, t));
        // A crossing of another pi, or of another trip point, is not taken.
        let other = DriveRoot {
            crossing: own.crossing * 1.5,
            ..own
        };
        let near = Pi {
            near: f64::from_bits(pi.near.to_bits() + 1),
            ..pi
        };
        for p in [
            near,
            Pi { far: 0.012, ..pi },
            Pi {
                resistance: 0.71,
                ..pi
            },
        ] {
            assert!(!other.solves(p, t.output));
            assert_eq!(given(p, Some(other), t), plain(p, t));
        }
        let t2 = trips(0.45);
        assert!(!other.solves(pi, t2.output));
        assert_eq!(given(pi, Some(other), t2), plain(pi, t2));
        // Taken, the wrong crossing would show: the check is what keeps the bits.
        assert_ne!(
            bits(rc::wire_from_driver_root(pi, res, duration, other.crossing, tau, t).unwrap()),
            plain(pi, t)
        );
    }
}
