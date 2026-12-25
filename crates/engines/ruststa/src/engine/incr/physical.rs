// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! Persistent physical data-path ECOs. The immutable levelized problem is the
//! checkpoint. Editable fan-in, levels, waveforms and arc delays supersede its
//! rows until the next checkpoint. Clocks, sequential checks and tag identities
//! are invariant. Unsupported edits request an independent full analysis.
//!
//! The caller owns the netlist journal. Supply both ends of each rewire and all
//! incident nets of resized/inserted instances. An ECO cannot delete nodes or
//! change clock connectivity. New nodes follow the existing node order.

use super::{CornerBackwardState, SessionNodeKey};
use crate::engine::analysis::{AnalysisOptions, CornerAnalysis};
use crate::engine::delay::wire::{DriverLoad, ResolvedWireModel, WireModel};
use crate::engine::graph::{ArcKind, ArcSense, GraphArc, TimingGraph};
use crate::engine::input::NetTarget;
use crate::engine::input::constr::{CompiledConstraints, DrcConstraintKind, ResolvedObj};
use crate::engine::input::libview::{CellPin, PropArcKind, TimingLib};
use crate::engine::limits::{LimitKind, LimitRow, LimitSource};
use crate::engine::prop::clocks::ClockModel;
use crate::engine::prop::cppr::ExactCppr;
use crate::engine::prop::lower::{LoweredCorner, NodeOrdered};
use crate::engine::types::{An, NetRow, NodeId, Tr};
use rustc_hash::{FxHashMap, FxHashSet};
use rusteda_compute::timing::{NO_PRED, NONE, absent};
use rusteda_core::job::Diag;
use rusteda_core::netlist::{GateNetlist, NetId};
use rusteda_formats::spef::Net;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

mod bind;
mod checks;
mod propagate;

type Roots = [Option<crate::engine::prop::lower::rc::DriveRoot>; 4];
type Drive = [Option<(f64, f64)>; 4];
type Pins = FxHashMap<SessionNodeKey, NodeId>;

/// Scheduling policy for a physical trial. Both screened modes give the
/// validator a primary-only vote, then a vote covering all corners. With
/// concurrent evaluation the validator must ignore non-primary rows in
/// its first vote. All work, including speculative work, is charged.
#[derive(Debug, Clone, Copy)]
pub enum Screening {
    /// Evaluate only the indicated corner first, or all if absent.
    Sequential(Option<usize>),
    /// Overlap all corner steps, adjudicating this corner first.
    Concurrent(usize),
}

impl From<Option<usize>> for Screening {
    fn from(primary: Option<usize>) -> Self {
        Self::Sequential(primary)
    }
}

/// One complete physical RC replacement, in SPEF connection order.
#[derive(Debug)]
pub struct NetPatch<'a> {
    pub id: NetId,
    pub net: &'a Net,
    pub terminals: Vec<SessionNodeKey>,
}

/// Stable topology between full refreshes. The cell arcs of a replacement
/// are compatible by pin name, never by a numeric Liberty row from another cell.
#[derive(Clone, Default)]
struct Node {
    level: u32,
    net: usize,
    inputs: Vec<usize>,
    outputs: Vec<usize>,
}

#[derive(Clone, Copy)]
struct Edge {
    src: usize,
    class: u32,
    slew_only: bool,
    delay: [f64; 8],
    // Per-input slew for unchanged siblings. Only a new winner needs its
    // own driver waveform. The previous winners already have it in Row.
    slew: [f64; 8],
    winners: u8,
}

/// A wire and most buffers have just one predecessor. Store that arc
/// alongside the row so checkpoints and rollbacks need no per-pin heap
/// allocation. Larger rows still reuse their journal buffers.
#[derive(Clone, Default)]
enum Edges {
    #[default]
    Empty,
    One(Edge),
    Many(Vec<Edge>),
}

impl Edges {
    fn push(&mut self, edge: Edge) {
        match self {
            Self::Empty => *self = Self::One(edge),
            Self::One(prev) => *self = Self::Many(vec![*prev, edge]),
            Self::Many(v) => v.push(edge),
        }
    }

    fn copy_edges(&mut self, other: &Self) {
        if let (Self::Many(dst), Self::Many(src)) = (&mut *self, other) {
            dst.clone_from(src);
        } else {
            *self = other.clone();
        }
    }
}

impl std::ops::Deref for Edges {
    type Target = [Edge];

    fn deref(&self) -> &[Edge] {
        match self {
            Self::Empty => &[],
            Self::One(e) => std::slice::from_ref(e),
            Self::Many(v) => v,
        }
    }
}

impl std::ops::DerefMut for Edges {
    fn deref_mut(&mut self) -> &mut [Edge] {
        match self {
            Self::Empty => &mut [],
            Self::One(e) => std::slice::from_mut(e),
            Self::Many(v) => v,
        }
    }
}

#[derive(Default, Clone)]
struct Row {
    edges: Edges,
    drive: Drive,
    // Keep roots only on drivers with a solved pi. A single crossing
    // serves every fanout with identical waveform thresholds.
    roots: Option<Box<Roots>>,
}

/// Indexed sequential and electrical checks for a single corner.
struct Lane {
    rows: Vec<Row>,
    events: propagate::Events,
    scratch: propagate::Scratch,
    limits: Vec<[Option<usize>; 3]>,
    // At a checkpoint the limit table is sorted by kind and slack. The
    // first unchanged entry and the edited rows give the exact new minimum.
    first: [std::ops::Range<usize>; 3],
    changed_limits: FxHashSet<usize>,
    records: FxHashMap<usize, Vec<usize>>,
    cppr: ExactCppr,
}

pub struct PhysicalSession {
    nodes: Vec<Node>,
    nets: FxHashMap<NetId, usize>,
    lanes: Vec<Lane>,
    checks: FxHashMap<usize, Vec<usize>>,
    launches: FxHashMap<usize, Vec<usize>>,
    rules: [Option<f64>; 3],
    max_rows: usize,
    max_bytes: u64,
    disconnected: usize,
}

#[derive(Default, Debug, Clone, Copy)]
pub struct Work {
    pub wave: u64,
    pub forward: u64,
    pub nodes: u64,
    pub backward: u64,
    pub bindings: u64,
}

/// Patches are published only after the caller validates candidate checks.
/// On rejection or error the journal restores every modified lane.
#[derive(Default)]
pub struct Journal {
    topology: Vec<(usize, Node)>,
    levels: Vec<(usize, u32)>,
    new_nets: Vec<NetId>,
    lanes: Vec<Undo>,
    old_nodes: usize,
    old_nets: usize,
    pub work: Work,
}

#[derive(Default)]
struct Undo {
    nets: Vec<bind::OldNet>,
    moments: Vec<(usize, [f64; 4])>,
    rows: Vec<(usize, Row)>,
    values: Vec<(usize, [f64; 4])>,
    arrivals: Vec<f64>,
    preds: Vec<u32>,
    limits: Vec<(usize, LimitRow)>,
    old_limit_count: usize,
    original_nodes: usize,
    limit_counts: [crate::engine::limits::KindSummary; 6],
    summary: Option<crate::engine::scope::CornerSummary>,
    endpoints: Vec<(usize, crate::engine::prop::endpoints::EndpointRecord)>,
    records: Vec<(usize, crate::engine::prop::checks::SlackRecord)>,

    changed: Vec<usize>,
    electrical: Vec<usize>,
    drv: Vec<usize>,
    work: Work,
}

impl Journal {
    /// Indices in the live limit table whose values were replaced or appended.
    pub fn limits(&self, corner: usize) -> &[usize] {
        &self.lanes[corner].drv
    }
    /// Indices in the sorted endpoint table whose records were replaced.
    pub fn endpoints(&self, corner: usize) -> impl Iterator<Item = usize> + '_ {
        self.lanes[corner].endpoints.iter().map(|(i, _)| *i)
    }
}

/// A checkpoint and its append-only pin map. The original graph continues
/// to describe clock launches and checks. Data edges live in the session.
#[derive(Debug)]
pub struct EcoView<'a> {
    pub netlist: &'a GateNetlist,
    pub keys: &'a [SessionNodeKey],
    pub ids: &'a Pins,
    pub graph: &'a TimingGraph,
    pub constraints: &'a CompiledConstraints,
}

impl EcoView<'_> {
    fn pin<'l>(
        &self,
        lib: &'l TimingLib,
        v: usize,
    ) -> Option<(&'l crate::engine::input::libview::TimingCell, usize)> {
        let SessionNodeKey::Pin(p) = self.keys[v] else {
            return None;
        };
        let nl = self.netlist;
        let pin = nl.pin(p).ok()?;
        let cell = nl.cell(nl.instance(pin.inst).ok()?.cell).ok()?;
        let tc = lib.cell(nl.resolve(cell.name))?;
        Some((
            tc,
            tc.pin(nl.resolve(cell.pins[pin.cell_pin as usize].name))?,
        ))
    }
    fn cp<'l>(&self, lib: &'l TimingLib, v: usize) -> Option<&'l CellPin> {
        let (cell, p) = self.pin(lib, v)?;
        Some(&cell.pins[p])
    }
}

impl PhysicalSession {
    /// Current physical row of a driver, including inserted instances.
    #[must_use]
    pub fn net_row(&self, node: NodeId) -> Option<NetRow> {
        self.nodes.get(node.index()).map(|n| NetRow(n.net as u32))
    }

    /// Start a session at a complete, validated CPU NLDM analysis. None
    /// leaves callers on the general engine for other analysis modes.
    pub fn new(
        view: &EcoView<'_>,
        corners: &[CornerAnalysis],
        lowered: &[LoweredCorner<'_>],
        options: &AnalysisOptions,
    ) -> Option<Self> {
        let graph = view.graph;
        let sdc = view.constraints;
        let n = graph.num_nodes();
        if options.backend != rusteda_compute::BackendKind::Cpu
            || options.crosstalk
            || !sdc.exceptions.is_empty()
            || !sdc.case_analysis.is_empty()
            || !sdc.disabled_timing.is_empty()
            || !sdc.net_loads.is_empty()
            || !sdc.timing_derate.is_identity()
            || sdc.clocks.iter().any(|c| c.generated)
            || graph
                .arcs()
                .iter()
                .any(|a| a.kind.is_latch_data() || a.kind.is_tristate())
            || corners.len() != lowered.len()
            || corners.is_empty()
            || view.keys.len() != n
            || !view.netlist.assigns().is_empty()
            || corners.iter().zip(lowered).any(|(c, l)| {
                !matches!(c.wire_model, ResolvedWireModel::Extracted(_))
                    || c.lib.has_mixed_thresholds()
                    || c.lib.has_ccs()
                    || !c.gating_sites.is_empty()
                    || !l.csr.maps.is_empty()
                    || l.drives.len() != n
                    || l.arc_values.len() != l.csr.in_arcs.len()
                    || c.limits.kinds.iter().any(|k| k.truncated() != 0)
            })
        {
            return None;
        }
        let mut rules = [None; 3];
        for dc in &sdc.drc_constraints {
            if !dc
                .objects
                .iter()
                .all(|obj| matches!(obj, ResolvedObj::Design(_)))
            {
                return None;
            }
            match dc.kind {
                DrcConstraintKind::MaxTransition { value_ns, .. } => rules[0] = Some(value_ns),
                DrcConstraintKind::MaxCapacitance { value_pf, .. } => rules[1] = Some(value_pf),
                DrcConstraintKind::MaxFanout { value } => rules[2] = Some(value),
                _ => return None,
            }
        }
        let nets: FxHashMap<_, _> = view
            .netlist
            .nets()
            .enumerate()
            .map(|(i, (id, _))| (id, i))
            .collect();
        let mut nodes = vec![Node::default(); n];
        for (i, key) in view.keys.iter().enumerate() {
            nodes[i].level = graph.level(NodeId(i as u32));
            if let SessionNodeKey::Pin(pin) = key
                && let Some(rusteda_core::netlist::Conn::Net(id)) =
                    view.netlist.pin(*pin).ok()?.conn
            {
                nodes[i].net = nets[&id];
            }
        }
        for (id, port) in view
            .netlist
            .ports()
            .iter()
            .flat_map(|p| &p.bits)
            .enumerate()
        {
            nodes[id].net = nets[port];
        }
        let mut checks = FxHashMap::<usize, Vec<usize>>::default();
        for (i, ch) in graph.checks().iter().enumerate() {
            if !graph.is_check_disabled(i) {
                checks.entry(ch.data_pin.index()).or_default().push(i);
            }
        }
        let mut launches = FxHashMap::<usize, Vec<usize>>::default();
        for (i, l) in graph.launches().iter().enumerate() {
            if !graph.is_launch_disabled(i) {
                launches.entry(l.out_pin.index()).or_default().push(i);
            }
        }
        let first = &lowered[0];
        for (p, node) in graph.order().iter().enumerate() {
            let v = node.index();
            let range = first.csr.in_ptr[p] as usize..first.csr.in_ptr[p + 1] as usize;
            nodes[v].inputs.reserve_exact(range.len());
            for a in &first.csr.in_arcs[range] {
                let src = graph.order()[a.src as usize].index();
                if !nodes[v].inputs.contains(&src) {
                    nodes[v].inputs.push(src);
                    nodes[src].outputs.push(v);
                }
            }
        }
        use rayon::prelude::*;
        let lanes = corners
            .par_iter()
            .zip(lowered)
            .map(|(c, l)| {
                let _ = crate::engine::prop::lower::rc::solves::Solves::for_problem(
                    &l.rc_cache.solves,
                    l.csr.in_arcs.len(),
                    l.rc_cache.solve_budget,
                );
                let mut rows = vec![Row::default(); n];
                for (p, node) in graph.order().iter().enumerate() {
                    let v = node.index();
                    let row = &mut rows[v];
                    row.drive = l.drives[p];
                    let roots = l.rc_cache.root(p);
                    row.roots = roots.iter().any(Option::is_some).then(|| Box::new(roots));
                    let mut winners = [false; 4];
                    let range = l.csr.in_ptr[p] as usize..l.csr.in_ptr[p + 1] as usize;
                    if range.len() > 1 {
                        row.edges = Edges::Many(Vec::with_capacity(range.len()));
                    }
                    for k in range {
                        let a = l.csr.in_arcs[k];
                        let src = graph.order()[a.src as usize].index();
                        let class = l.luts.classes[a.class as usize];
                        let mut won = 0;
                        if !class.is_wire() {
                            for ti in 0..2 {
                                for (dest, selected) in winners.iter_mut().enumerate() {
                                    let j = 4 * ti + dest;
                                    if !*selected
                                        && class.allows(ti, dest / 2)
                                        && c.node_values.slew[4 * src + 2 * ti + dest % 2]
                                            .is_finite()
                                        && l.arc_values[k].slew[j].to_bits()
                                            == c.node_values.slew[4 * v + dest].to_bits()
                                    {
                                        *selected = true;
                                        won |= 1 << j;
                                    }
                                }
                            }
                        }
                        row.edges.push(Edge {
                            src,
                            winners: won,
                            slew: l.arc_values[k].slew,
                            class: a.class,
                            slew_only: a.map != NONE,
                            delay: l.arc_values[k].delay,
                        });
                    }
                }
                let mut records = FxHashMap::<usize, Vec<usize>>::default();
                for (i, r) in c.endpoints.records.iter().enumerate() {
                    records.entry(r.endpoint.index()).or_default().push(i);
                }
                let mut limits = vec![[None; 3]; n];
                for (i, r) in c.limits.rows.iter().enumerate() {
                    if r.kind.is_drv() {
                        limits[r.node.index()][r.kind.index()] = Some(i);
                    }
                }
                let first = std::array::from_fn(|k| {
                    let rows = &c.limits.rows;
                    let start = rows.partition_point(|r| r.kind.index() < k);
                    start..rows.partition_point(|r| r.kind.index() <= k)
                });
                Lane {
                    events: Default::default(),
                    scratch: Default::default(),
                    first,
                    changed_limits: FxHashSet::default(),
                    rows,
                    limits,
                    records,
                    cppr: ExactCppr::new(
                        c.clock_model.propagated().filter(|_| options.cppr).cloned(),
                        options.cppr_mode,
                        options
                            .resources
                            .max_cppr_cache_entries
                            .min((options.max_state_bytes / 4096) as usize),
                    ),
                }
            })
            .collect();
        Some(Self {
            disconnected: (view.netlist.pin_count() + view.graph.num_port_bits()).checked_sub(n)?,
            nodes,
            nets,
            lanes,
            checks,
            launches,
            rules,
            max_bytes: options.max_state_bytes,
            max_rows: options.max_limit_rows,
        })
    }
}

/// Read-only access to the committed, node-ordered overlay. This is
/// separate from the immutable, topologically ordered checkpoint.
#[derive(Clone, Copy)]
pub(crate) struct WaveView<'a> {
    nodes: &'a [Node],
    rows: &'a [Row],
    corner: &'a CornerAnalysis,
}

impl PhysicalSession {
    pub(crate) fn wave_view<'a>(
        &'a self,
        i: usize,
        corners: &'a [CornerAnalysis],
        lib: &TimingLib,
    ) -> Option<WaveView<'a>> {
        let corner = corners.get(i)?;
        let rows = &self.lanes.get(i)?.rows;
        (std::ptr::eq(lib, corner.lib.as_ref())
            && rows.len() == self.nodes.len()
            && corner.node_values.slew.len() == 4 * rows.len())
        .then_some(WaveView {
            nodes: &self.nodes,
            rows,
            corner,
        })
    }
}

impl<'a> WaveView<'a> {
    pub(crate) fn output(self, i: usize) -> Option<([f64; 4], Drive, Roots)> {
        let row = self.rows.get(i)?;
        let slew = self.corner.node_values.slew[4 * i..4 * i + 4]
            .try_into()
            .ok()?;
        Some((
            slew,
            row.drive,
            row.roots.as_deref().copied().unwrap_or([None; 4]),
        ))
    }

    pub(crate) fn load(self, i: usize) -> Option<([DriverLoad; 4], bool, [f64; 4])> {
        let ResolvedWireModel::Extracted(w) = &self.corner.wire_model else {
            return None;
        };
        let net = self.nodes.get(i)?.net;
        Some((
            *w.pi_loads.get(net)?,
            *w.primary.get(net)?,
            *w.delay_ns.get(i)?,
        ))
    }

    pub(crate) fn edges(
        self,
        i: usize,
    ) -> impl ExactSizeIterator<Item = (usize, u32, bool, &'a [f64; 8], &'a [f64; 8])> {
        self.rows[i]
            .edges
            .iter()
            .map(|e| (e.src, e.class, e.slew_only, &e.delay, &e.slew))
    }
}

/// Result of a transaction. Rebuild and rejection both leave the checkpoint
/// and every previously committed sparse row intact.
#[derive(Debug)]
pub enum Decision {
    Rebuild,
    Rejected(Work),
    Accepted(Work),
}

impl PhysicalSession {
    /// Apply a data-path edit. The validator sees a primary corner first if
    /// requested, then all corners. Backward propagation is deferred until
    /// acceptance. The returned work includes any vetoed corner.
    #[allow(clippy::too_many_arguments)]
    pub fn trial(
        &mut self,
        view: &EcoView<'_>,
        corners: &mut [CornerAnalysis],
        lowered: &[LoweredCorner<'_>],
        backward: &mut [CornerBackwardState],
        patch: &[NetPatch<'_>],
        screening: impl Into<Screening>,
        mut accept: impl FnMut(&[CornerAnalysis], &Journal, Option<usize>) -> bool,
    ) -> Result<Decision, Diag> {
        let screening = screening.into();
        let primary = match screening {
            Screening::Sequential(i) => i,
            Screening::Concurrent(i) => Some(i),
        };
        let n = self.lanes.len();
        if corners.len() != n
            || lowered.len() != n
            || backward.len() != n
            || primary.is_some_and(|i| i >= n)
            || view.keys.len() != view.ids.len()
        {
            return Ok(Decision::Rebuild);
        }
        let mut journal = Journal {
            old_nodes: self.nodes.len(),
            old_nets: self.nets.len(),
            lanes: (0..self.lanes.len()).map(|_| Undo::default()).collect(),
            ..Journal::default()
        };
        let result = (|| {
            let Some(bindings) = self.topology(view, patch, corners, &mut journal) else {
                return Ok(Decision::Rebuild);
            };
            let seeds: Vec<_> = bindings
                .iter()
                .flat_map(|b| b.order.iter().map(|(v, _)| *v))
                .collect();
            let nodes = &self.nodes;
            let n = nodes.len();
            if n as u64 * 2048 > self.max_bytes {
                return Ok(Decision::Rebuild);
            }
            let step = |i: usize,
                        lane: &mut Lane,
                        c: &mut CornerAnalysis,
                        undo: &mut Undo|
             -> Result<bool, Diag> {
                undo.work.nodes = n as u64;
                undo.original_nodes = journal.old_nodes;
                undo.limit_counts = c.limits.kinds;
                undo.old_limit_count = c.limits.rows.len();
                let ResolvedWireModel::Extracted(w) = &mut c.wire_model else {
                    unreachable!()
                };
                w.delay_ns.resize(n, [0.; 4]);
                for b in &bindings {
                    b.bind(view, c, undo, self.max_bytes)?;
                }
                let ok = lane.forward(view, nodes, &self.launches, c, &lowered[i], &seeds, undo)?
                    && lane.check_limits(view, nodes, self.rules, c, undo)
                    && c.limits.rows.len() <= self.max_rows
                    && lane.check_endpoints(view, &self.checks, c, undo)?;
                Ok(ok)
            };
            let accumulate = |work: &mut Work, other: Work| {
                work.nodes += other.nodes;
                work.forward += other.forward;
                work.wave += other.wave;
                work.bindings += other.bindings;
            };
            let screened = match screening {
                Screening::Sequential(i) => i,
                Screening::Concurrent(_) => None,
            };
            if let Some(i) = screened {
                if !step(
                    i,
                    &mut self.lanes[i],
                    &mut corners[i],
                    &mut journal.lanes[i],
                )? {
                    return Ok(Decision::Rebuild);
                }
                accumulate(&mut journal.work, journal.lanes[i].work);
                if !accept(corners, &journal, primary) {
                    return Ok(Decision::Rejected(journal.work));
                }
            }
            use rayon::prelude::*;
            let mut ok: Vec<_> = self
                .lanes
                .par_iter_mut()
                .zip(corners.par_iter_mut())
                .zip(journal.lanes.par_iter_mut())
                .enumerate()
                .map(|(i, ((lane, c), undo))| {
                    if Some(i) == screened {
                        Ok(true)
                    } else {
                        step(i, lane, c, undo)
                    }
                })
                .collect();
            for (i, u) in journal.lanes.iter().enumerate() {
                if Some(i) != screened {
                    accumulate(&mut journal.work, u.work);
                }
            }
            // A veto must also discard any speculative diagnostics from
            // corners which the serial screen would never have evaluated.
            if let Screening::Concurrent(i) = screening {
                if !std::mem::replace(&mut ok[i], Ok(true))? {
                    return Ok(Decision::Rebuild);
                }
                if !accept(corners, &journal, primary) {
                    return Ok(Decision::Rejected(journal.work));
                }
            }
            for result in ok {
                if !result? {
                    return Ok(Decision::Rebuild);
                }
            }
            if !accept(corners, &journal, None) {
                return Ok(Decision::Rejected(journal.work));
            }
            self.lanes
                .par_iter_mut()
                .zip(corners.par_iter())
                .zip(backward.par_iter_mut())
                .zip(journal.lanes.par_iter_mut())
                .enumerate()
                .for_each(|(i, (((lane, c), b), u))| lane.backward(nodes, c, &lowered[i], b, u));
            journal.work.backward = journal.lanes.iter().map(|u| u.work.backward).sum();
            for (lane, delta) in self.lanes.iter_mut().zip(&mut journal.lanes) {
                for (_, row) in delta.rows.drain(..) {
                    lane.scratch.recycle(row);
                }
                lane.changed_limits.extend(delta.drv.iter().copied());
            }
            Ok(Decision::Accepted(journal.work))
        })();
        if !matches!(result, Ok(Decision::Accepted(_))) {
            for (i, old) in journal.levels {
                self.nodes[i].level = old;
            }
            for (i, old) in journal.topology {
                self.nodes[i] = old;
            }
            self.nodes.truncate(journal.old_nodes);
            for id in journal.new_nets {
                self.nets.remove(&id);
            }
            for ((undo, lane), c) in journal.lanes.into_iter().zip(&mut self.lanes).zip(corners) {
                if undo.work.nodes != 0 {
                    undo.restore(c, lane, journal.old_nodes, journal.old_nets);
                }
            }
        }
        result
    }
}

impl Undo {
    fn restore(self, c: &mut CornerAnalysis, lane: &mut Lane, n: usize, m: usize) {
        self.restore_wires(c, n, m);
        for (i, old) in self.rows {
            let discarded = std::mem::replace(&mut lane.rows[i], old);
            lane.scratch.recycle(discarded);
        }
        lane.rows.truncate(n);
        let vals = &mut c.node_values;
        let w = vals.ntags as usize * 4;
        for (j, (v, old)) in self.values.into_iter().enumerate() {
            vals.slew[v * 4..v * 4 + 4].copy_from_slice(&old);
            vals.arr[v * w..v * w + w].copy_from_slice(&self.arrivals[j * w..j * w + w]);
            vals.pred[v * w..v * w + w].copy_from_slice(&self.preds[j * w..j * w + w]);
        }
        vals.slew.truncate(n * 4);
        vals.arr.truncate(n * w);
        vals.pred.truncate(n * w);
        for (i, row) in self.limits {
            c.limits.rows[i] = row;
        }
        for r in c.limits.rows.drain(self.old_limit_count..) {
            lane.limits[r.node.index()][r.kind.index()] = None;
        }
        lane.limits.truncate(n);
        c.limits.kinds = self.limit_counts;
        if let Some(s) = self.summary {
            c.endpoints.summary = s;
        }
        for (i, r) in self.endpoints {
            c.endpoints.endpoints.records[i] = r;
        }
        for (i, r) in self.records {
            c.endpoints.records[i] = r;
        }
    }
}

impl std::fmt::Debug for PhysicalSession {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PhysicalSession")
            .field("nodes", &self.nodes.len())
            .field("nets", &self.nets.len())
            .field("corners", &self.lanes.len())
            .finish_non_exhaustive()
    }
}
impl std::fmt::Debug for Journal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Journal")
            .field("work", &self.work)
            .field("old_nodes", &self.old_nodes)
            .field("old_nets", &self.old_nets)
            .finish_non_exhaustive()
    }
}
