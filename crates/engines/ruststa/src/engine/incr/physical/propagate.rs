// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! Event-driven NLDM in live node coordinates. The input order is exactly
//! (source level, source node, library arc), including for ties.

use super::*;
use crate::engine::prop::lower::rc::{self, load_bits, same_bound_inputs};
use crate::engine::prop::{clocks::source_edges_for_pin_tr, starts};
use crate::engine::types::LibArc;

fn zero(x: f64) -> f64 {
    if x == 0. { 0. } else { x }
}
fn better(an: usize, x: f64, y: f64) -> bool {
    if an == 0 { x < y } else { x > y }
}

struct Values {
    arr: Vec<f64>,
    pred: Vec<u32>,
    slew: [f64; 4],
    drive: Drive,
    roots: Roots,
}

impl Values {
    fn empty(w: usize) -> Self {
        Self {
            arr: (0..w).map(|k| absent(k % 2)).collect(),
            pred: vec![NO_PRED; w],
            slew: std::array::from_fn(|k| absent(k % 2)),
            drive: [None; 4],
            roots: [None; 4],
        }
    }
    fn start(&mut self, tag: usize, k: usize, arrival: f64, slew: f64, drive: Option<(f64, f64)>) {
        let s = &mut self.arr[tag * 4 + k];
        if better(k % 2, arrival, *s) {
            *s = arrival;
        }
        if better(k % 2, slew, self.slew[k]) {
            self.slew[k] = slew;
            self.drive[k] = drive;
        }
    }

    fn launch(
        &mut self,
        view: &EcoView<'_>,
        c: &CornerAnalysis,
        v: usize,
        node: &Node,
        launches: Option<&Vec<usize>>,
    ) -> bool {
        let id = NodeId(v as u32);
        let Some(load) = c.net_loads.physical[node.net] else {
            return false;
        };
        let sdc = view.constraints;
        if v < view.graph.num_port_bits() {
            let mut effects = FxHashMap::default();
            if let Some(specs) = sdc.driving_cells.get(&id) {
                let mut values = [[None; 2]; 2];
                for spec in specs {
                    let evaluated = starts::eval_driving_cell_loads(
                        spec,
                        id,
                        &c.lib,
                        &sdc.timing_derate,
                        [[load[0], load[1]], [load[2], load[3]]],
                    );
                    for tr in Tr::ALL {
                        for an in An::ALL {
                            if starts::edge_matches(spec.edge, tr)
                                && starts::minmax_matches(spec.min_max, an)
                                && let Some(e) = evaluated[tr.index()][an.index()]
                            {
                                values[tr.index()][an.index()] = Some(e);
                            }
                        }
                    }
                }
                effects.insert(id, values);
            }
            for tr in Tr::ALL {
                for an in An::ALL {
                    let k = tr.index() * 2 + an.index();
                    let (incr, s) = starts::resolve_port_drive(&effects, sdc, id, tr, an);
                    self.slew[k] = s;
                    self.drive[k] = effects
                        .get(&id)
                        .and_then(|x| x[k / 2][k % 2])
                        .and_then(|e| e.drive);
                    for d in sdc.input_delays.iter().filter(|d| d.node == id) {
                        if let Some(clock) = d.clock
                            && let Some(t) =
                                c.exceptions.start_tag(&c.tags, id, tr, clock, d.clock_edge)
                            && let Some(delay) = d.delay_ns[an.index()][tr.index()]
                        {
                            let latency = c.clock_model.io_latency(
                                clock,
                                d.clock_edge,
                                an,
                                d.source_latency_included,
                                d.network_latency_included,
                            );
                            self.start(t.index(), k, latency + delay + incr, s, self.drive[k]);
                        }
                    }
                }
            }
            return true;
        }
        let Some(indices) = launches else {
            return false;
        };
        let Some((cell, _)) = view.pin(&c.lib, v) else {
            return false;
        };
        for &li in indices {
            let l = &view.graph.launches()[li];
            let global = cell.arcs[l.lib_arc.index()];
            let arc = c.lib.arc(global);
            for &(cid, bits) in c.clock_model.pin_clocks(l.clock_pin) {
                for edge in source_edges_for_pin_tr(l.edge, bits) {
                    let Some(t) = c
                        .exceptions
                        .start_tag(&c.tags, l.clock_pin, l.edge, cid, edge)
                    else {
                        continue;
                    };
                    let mut early = [None; 2];
                    for an in An::ALL {
                        let Some(ck) = c.clock_model.arrival(cid, edge, l.clock_pin, l.edge, an)
                        else {
                            continue;
                        };
                        for tr in Tr::ALL {
                            if arc.delay[tr.index()] == NONE && arc.slew[tr.index()] == NONE {
                                continue;
                            }
                            let k = tr.index() * 2 + an.index();
                            let (ds, drive) = if let Some((s, value)) = early[tr.index()]
                                && s == ck.slew.to_bits()
                                && load_bits(load[k - 1]) == load_bits(load[k])
                            {
                                value
                            } else {
                                let Ok(value) = c
                                    .lib
                                    .arc_delay_drive_checked(global, tr, ck.slew, load[k], 0.)
                                else {
                                    return false;
                                };
                                early[tr.index()] = Some((ck.slew.to_bits(), value));
                                value
                            };
                            self.start(t.index(), k, ck.latency + ds.delay, ds.slew.max(0.), drive);
                        }
                    }
                }
            }
        }
        true
    }
}

impl Edge {
    /// Before scheduling an arrival-only update, compare just the
    /// changed input transitions against the current winning arrivals.
    /// A losing arc that remains strictly worse cannot cause an event.
    /// Equalities always go through the ordinary ordered tie-break.
    fn competes(
        &self,
        l: &LoweredCorner<'_>,
        old: &[f64],
        new: &[f64],
        winning: &[f64],
        pred: &[u32],
    ) -> bool {
        if self.slew_only {
            return false;
        }
        let class = &l.luts.classes[self.class as usize];
        for (k, (&a, &b)) in old.iter().zip(new).enumerate() {
            if a.to_bits() == b.to_bits() {
                continue;
            }
            let ti = (k / 2) % 2;
            let an = k % 2;
            for to in 0..2 {
                if !class.allows(ti, to) {
                    continue;
                }
                let dest = 2 * to + an;
                let idx = (k & !3) + dest;
                if pred[idx] == self.src as u32 | ((ti as u32) << 31) {
                    return true;
                }
                if b != absent(an) && !better(an, winning[idx], b + self.delay[ti * 4 + dest]) {
                    return true;
                }
            }
        }
        false
    }

    #[inline]
    fn propagate(
        &self,
        c: &CornerAnalysis,
        out: &mut Values,
        width: usize,
        ti: usize,
        dest: usize,
    ) {
        let an = dest % 2;
        for tag in (0..width).step_by(4) {
            let a = c.node_values.arr[self.src * width + tag + ti * 2 + an];
            if a != absent(an) {
                let candidate = a + self.delay[ti * 4 + dest];
                if better(an, candidate, out.arr[tag + dest]) {
                    out.arr[tag + dest] = candidate;
                    out.pred[tag + dest] = self.src as u32 | ((ti as u32) << 31);
                }
            }
        }
    }
}

impl Row {
    /// Resolve changed wire sources and rebind replacement arcs by Liberty pin
    /// identity. Non-combinational or conditionally disabled replacements use
    /// full constant propagation instead.
    fn rebind(&mut self, view: &EcoView<'_>, c: &CornerAnalysis, v: usize, n: &Node) -> bool {
        if n.inputs.is_empty() {
            return true;
        }
        let lib = &c.lib;
        if v < view.graph.num_port_bits() || view.cp(lib, v).is_some_and(|p| p.input) {
            if n.inputs.len() != 1 || self.edges.iter().any(|e| e.slew_only) {
                return false;
            }
            self.edges = Edges::One(Edge {
                src: n.inputs[0],
                class: lib.wire_class,
                slew_only: false,
                delay: [0.; 8],
                winners: 0,
                slew: [0.; 8],
            });
            return true;
        }
        let Some((cell, output)) = view.pin(lib, v) else {
            return false;
        };
        if !self.edges.is_empty()
            && self.edges.iter().all(|e| {
                lib.arcs
                    .get(e.class as usize)
                    .is_some_and(|a| lib.cells[a.cell].name == cell.name)
            })
        {
            return true;
        }
        if cell.is_sequential || self.edges.iter().any(|e| e.slew_only) {
            return false;
        }
        let mut edges = Edges::default();
        for &global in &cell.arcs {
            let a = lib.arc(global);
            if a.to != output {
                continue;
            }
            if !matches!(a.kind, PropArcKind::Combinational { .. }) {
                return false;
            }
            let Some(&src) = n
                .inputs
                .iter()
                .find(|&&s| view.pin(lib, s).is_some_and(|(_, p)| p == a.from))
            else {
                return false;
            };
            edges.push(Edge {
                src,
                class: global.0,
                slew_only: false,
                delay: [0.; 8],
                winners: 0,
                slew: [0.; 8],
            });
        }
        if edges.is_empty() || n.inputs.iter().any(|s| !edges.iter().any(|e| e.src == *s)) {
            return false;
        }
        self.edges = edges;
        true
    }

    /// An arrival-only event never touches drive, roots or arc values.
    /// Use the committed edge slice directly when it is still ordered.
    fn arrivals(&self, c: &CornerAnalysis, l: &LoweredCorner<'_>, out: &mut Values) {
        let w = out.arr.len();
        for e in self.edges.iter().filter(|e| !e.slew_only) {
            let class = &l.luts.classes[e.class as usize];
            for ti in 0..2 {
                for to in 0..2 {
                    if class.allows(ti, to) {
                        for an in 0..2 {
                            let input = ti * 2 + an;
                            let dest = to * 2 + an;
                            if c.node_values.slew[4 * e.src + input] != absent(an) {
                                e.propagate(c, out, w, ti, dest);
                            }
                        }
                    }
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn evaluate(
        &mut self,
        v: usize,
        nodes: &[Node],
        c: &CornerAnalysis,
        l: &LoweredCorner<'_>,
        rows: &[Row],
        out: &mut Values,
        wave: u8,
        changed: Option<&Events>,
    ) -> Result<(), Diag> {
        let values = &c.node_values;
        let w = out.arr.len();
        let net = NetRow(nodes[v].net as u32);
        let caps = c.net_loads.totals[net.index()];
        let lib = &c.lib;
        let mut source = lib.thresholds;
        self.edges.sort_by_key(|e| (nodes[e.src].level, e.src));
        let mut winners = [None; 4];
        let mut recover = [false; 4];
        for (index, e) in self.edges.iter_mut().enumerate() {
            let src = e.src;
            let source_change = changed.map_or(0b1111, |events| events.delta(src));
            let previous = e.winners;
            e.winners &= !(wave | (wave << 4));
            let class = &l.luts.classes[e.class as usize];
            let raw = GraphArc {
                src: NodeId(src as u32),
                dst: NodeId(v as u32),
                sense: ArcSense::NonUnate,
                kind: if class.is_wire() {
                    ArcKind::Net { net }
                } else {
                    ArcKind::Comb {
                        inst: 0,
                        lib_arc: LibArc(e.class),
                        outs: [true; 2],
                    }
                },
            };
            if src < l.csr.nodes() && class.is_wire() && c.wire_model.primary_input(net) {
                source.output_threshold_pct_rise = source.input_threshold_pct_rise;
                source.output_threshold_pct_fall = source.input_threshold_pct_fall;
            }
            for ti in 0..2 {
                for to in 0..2 {
                    if !class.allows(ti, to) {
                        continue;
                    }
                    let mut early = None;
                    for an in 0..2 {
                        let input = ti * 2 + an;
                        let dest = to * 2 + an;
                        let slew = values.slew[src * 4 + input];
                        if slew == absent(an) {
                            continue;
                        }
                        let j = ti * 4 + to * 2 + an;
                        if wave & (1 << dest) != 0 {
                            // A clean fan-in keeps its exact arc delay and slew even
                            // if another input changed the output. Preserve the same
                            // order of comparisons, including ties. Recover a driver
                            // only when such an input could become a new winner.
                            let solve = source_change & (1 << input) != 0;
                            let value = if solve {
                                let incoming = (
                                    slew,
                                    rows[src].drive[input],
                                    rows[src].roots.as_ref().and_then(|r| r[input]),
                                );
                                let value = if let Some((prev, value)) = early
                                    && same_bound_inputs(
                                        prev,
                                        incoming,
                                        caps[to],
                                        &raw,
                                        NetTarget::Net(net),
                                        Tr::ALL[to],
                                        &c.wire_model,
                                    ) {
                                    value
                                } else {
                                    rc::bound_arc_value(
                                        &l.luts,
                                        class,
                                        &raw,
                                        None,
                                        source,
                                        lib.thresholds,
                                        NetTarget::Net(net),
                                        l.rc_cache.solves.get().map(AsRef::as_ref),
                                        &c.wire_model,
                                        lib,
                                        caps[to][an],
                                        slew,
                                        to,
                                        an,
                                        incoming.1,
                                        incoming.2,
                                    )?
                                };
                                if an == 0 {
                                    early = Some((incoming, value));
                                }
                                e.delay[j] = value.delay;
                                e.slew[j] = value.slew;
                                Some(value)
                            } else {
                                None
                            };
                            if better(an, e.slew[j], out.slew[dest]) {
                                winners[dest] = Some((index, j));
                                recover[dest] = !solve && previous & (1 << j) == 0;
                                out.slew[dest] = e.slew[j];
                                if let Some(value) = value {
                                    out.drive[dest] = value.drive;
                                    out.roots[dest] = value.root;
                                } else {
                                    out.drive[dest] = rows[v].drive[dest];
                                    out.roots[dest] = rows[v].roots.as_ref().and_then(|r| r[dest]);
                                }
                            }
                        }
                        if !e.slew_only {
                            e.propagate(c, out, w, ti, dest);
                        }
                    }
                }
            }
        }
        // Clean inputs already hold the exact delay and slew. Only a
        // final winner that used to lose needs its driver reconstructed.
        // A wire sink never carries a driver into the following cell.
        for (dest, winner) in winners.into_iter().enumerate() {
            let Some((edge, j)) = winner else { continue };
            let e = &mut self.edges[edge];
            e.winners |= 1 << j;
            let class = &l.luts.classes[e.class as usize];
            if recover[dest] && !class.is_wire() {
                let (to, an) = (dest / 2, dest % 2);
                let raw = GraphArc {
                    src: NodeId(e.src as u32),
                    dst: NodeId(v as u32),
                    sense: ArcSense::NonUnate,
                    kind: ArcKind::Comb {
                        inst: 0,
                        lib_arc: LibArc(e.class),
                        outs: [true; 2],
                    },
                };
                let value = rc::bound_arc_value(
                    &l.luts,
                    class,
                    &raw,
                    None,
                    source,
                    lib.thresholds,
                    NetTarget::Net(net),
                    l.rc_cache.solves.get().map(AsRef::as_ref),
                    &c.wire_model,
                    lib,
                    caps[to][an],
                    values.slew[e.src * 4 + j / 4 * 2 + an],
                    to,
                    an,
                    None,
                    None,
                )?;
                out.drive[dest] = value.drive;
                out.roots[dest] = value.root;
            }
        }
        Ok(())
    }
}

/// A generation tag makes resetting the per-node event table constant
/// time on commit, veto and fallback. An arrival-only event has mask zero.
#[derive(Default, Clone, Copy)]
struct Event {
    epoch: u32,
    wave: u8,
    delta: u8,
    seed: bool,
}

#[derive(Default)]
pub(super) struct Events {
    epoch: u32,
    nodes: Vec<Event>,
}

impl Events {
    fn begin(&mut self, n: usize) {
        self.nodes.resize(n, Event::default());
        self.epoch = self.epoch.wrapping_add(1);
        if self.epoch == 0 {
            self.nodes.fill(Event::default());
            self.epoch = 1;
        }
    }
    fn delta(&self, v: usize) -> u8 {
        let event = self.nodes[v];
        if event.epoch == self.epoch {
            event.delta
        } else {
            0
        }
    }
    fn schedule(
        &mut self,
        v: usize,
        wave: u8,
        seed: bool,
        level: u32,
        todo: &mut std::collections::BTreeMap<u32, Vec<usize>>,
    ) {
        let event = &mut self.nodes[v];
        if event.epoch == self.epoch {
            event.wave |= wave;
        } else {
            *event = Event {
                epoch: self.epoch,
                wave,
                delta: 0,
                seed,
            };
            todo.entry(level).or_default().push(v);
        }
    }
}

struct Visit {
    node: usize,
    wave: u8,
    seed: bool,
    data: Row,
    value: Values,
    result: Result<bool, Diag>,
}

/// Tag width is invariant until the next complete analysis. Retain the
/// largest tile's tag vectors, and a bounded pool of small edge rows for
/// the journal. Both commit and rollback return only displaced rows.
#[derive(Default)]
pub(super) struct Scratch {
    visits: Vec<Visit>,
    spare: [Vec<Row>; 4],
}

impl Scratch {
    pub(super) fn recycle(&mut self, row: Row) {
        let n = row.edges.len();
        if (1..=4).contains(&n)
            && matches!(&row.edges, Edges::Many(e) if e.capacity() <= 4)
            && self.spare[n - 1].len() < 2048
        {
            self.spare[n - 1].push(row);
        }
    }
}

impl Lane {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn forward(
        &mut self,
        view: &EcoView<'_>,
        nodes: &[Node],
        launches: &FxHashMap<usize, Vec<usize>>,
        c: &mut CornerAnalysis,
        l: &LoweredCorner<'_>,
        seeds: &[usize],
        undo: &mut Undo,
    ) -> Result<bool, Diag> {
        let n = nodes.len();
        let w = l.ntags as usize * 4;
        let values = &mut c.node_values;
        values.arr.resize(n * w, 0.);
        values.slew.resize(n * 4, 0.);
        values.pred.resize(n * w, NO_PRED);
        self.rows.resize_with(n, Row::default);
        self.limits.resize(n, [None; 3]);
        let events = &mut self.events;
        events.begin(n);
        let mut todo = std::collections::BTreeMap::new();
        for &v in seeds {
            events.schedule(v, 0b1111, true, nodes[v].level, &mut todo);
        }
        // A node reads only earlier levels. Compute wide fronts on the
        // shared pool and publish in (level, node) order. Tile large fanout
        // nets so scratch stays bounded even at a very wide level.
        let Scratch { visits, spare } = &mut self.scratch;
        while let Some((_, mut level)) = todo.pop_first() {
            level.sort_unstable();
            for tile in level.chunks(512) {
                let mut size = 0;
                let mut work = 0;
                for &v in tile {
                    let Event { wave, seed, .. } = events.nodes[v];
                    work += usize::from(wave != 0);
                    if visits.len() == size {
                        visits.push(Visit {
                            node: v,
                            wave,
                            seed: false,
                            data: Row::default(),
                            value: Values::empty(w),
                            result: Ok(true),
                        });
                    }
                    let task = &mut visits[size];
                    task.node = v;
                    task.wave = wave;
                    task.seed = seed;
                    let count = self.rows[v].edges.len();
                    if wave != 0
                        && (2..=4).contains(&count)
                        && let Some(row) = spare[count - 1].pop()
                    {
                        task.data = row;
                    }
                    size += 1;
                }
                let evaluate = |task: &mut Visit| -> Result<bool, Diag> {
                    let v = task.node;
                    let row = &mut task.value;
                    for (j, a) in row.arr.iter_mut().enumerate() {
                        *a = absent(j % 2);
                    }
                    row.pred.fill(NO_PRED);
                    let old = &self.rows[v];
                    if task.wave == 0
                        && !old.edges.is_empty()
                        && old.edges.is_sorted_by_key(|e| (nodes[e.src].level, e.src))
                    {
                        old.arrivals(c, l, row);
                        return Ok(true);
                    }
                    let data = &mut task.data;
                    data.edges.copy_edges(&old.edges);
                    if task.seed && !data.rebind(view, c, v, &nodes[v]) {
                        return Ok(false);
                    }
                    row.slew = std::array::from_fn(|j| absent(j % 2));
                    row.drive = [None; 4];
                    row.roots = [None; 4];
                    if data.edges.is_empty() {
                        return Ok(row.launch(view, c, v, &nodes[v], launches.get(&v)));
                    }
                    data.evaluate(
                        v,
                        nodes,
                        c,
                        l,
                        &self.rows,
                        row,
                        task.wave,
                        (!task.seed).then_some(&*events),
                    )?;
                    Ok(true)
                };
                let front = &mut visits[..size];
                if work >= 8 && rayon::current_num_threads() > 1 {
                    use rayon::prelude::*;
                    // Read failures back in node order, as in the serial sweep.
                    front.par_iter_mut().with_min_len(2).for_each(|task| {
                        task.result = evaluate(task);
                    });
                    for task in &mut *front {
                        if !std::mem::replace(&mut task.result, Ok(true))? {
                            return Ok(false);
                        }
                    }
                } else {
                    for task in &mut *front {
                        if !evaluate(task)? {
                            return Ok(false);
                        }
                    }
                }
                for task in front {
                    let (v, wave, seed) = (task.node, task.wave, task.seed);
                    let (data, row) = (&mut task.data, &mut task.value);
                    let vals = &mut c.node_values;
                    let slew = &mut vals.slew[v * 4..v * 4 + 4];
                    let arr = &mut vals.arr[v * w..v * w + w];
                    let pred = &mut vals.pred[v * w..v * w + w];
                    undo.work.forward += 1;
                    undo.work.wave += u64::from(wave != 0);
                    let old: [f64; 4] = (*slew).try_into().unwrap();
                    let mut new = old;
                    let mut changed_wave = 0u8;
                    if wave != 0 {
                        let prior = &self.rows[v];
                        let old_drive = drive_bits(prior.drive);
                        let new_drive = drive_bits(row.drive);
                        for k in 0..4 {
                            if wave & (1 << k) == 0 {
                                row.drive[k] = prior.drive[k];
                                row.roots[k] = prior.roots.as_ref().and_then(|r| r[k]);
                            } else {
                                new[k] = zero(row.slew[k]);
                                if old[k].to_bits() != new[k].to_bits()
                                    || old_drive[k] != new_drive[k]
                                {
                                    changed_wave |= 1 << k;
                                }
                            }
                        }
                    }
                    let changed_arr = !super::super::cone::slice_bitwise_eq(arr, &row.arr);
                    if changed_wave != 0 || seed {
                        undo.electrical.push(v);
                    }
                    if changed_wave != 0 || changed_arr || pred != row.pred || seed {
                        undo.values.push((v, old));
                        undo.arrivals.extend_from_slice(arr);
                        undo.preds.extend_from_slice(pred);
                        slew.copy_from_slice(&new);
                        for (a, b) in arr.iter_mut().zip(&row.arr) {
                            *a = zero(*b);
                        }
                        pred.copy_from_slice(&row.pred);
                        undo.changed.push(v);
                    }
                    if wave != 0 {
                        data.drive = row.drive;
                        if row.roots.iter().any(Option::is_some) {
                            if let Some(root) = data.roots.as_mut() {
                                **root = row.roots;
                            } else {
                                data.roots = Some(Box::new(row.roots));
                            }
                        } else {
                            data.roots = None;
                        }
                        undo.rows.push((
                            v,
                            std::mem::replace(&mut self.rows[v], std::mem::take(data)),
                        ));
                    }
                    if changed_wave != 0 || changed_arr {
                        events.nodes[v].delta = changed_wave;
                        for &dst in &nodes[v].outputs {
                            // Preserve early/late independently. A rise can
                            // invalidate fall through a negative or non-unate
                            // arc. All competing slews are compared again.
                            let mut mask = 0u8;
                            if changed_wave != 0 {
                                for edge in self.rows[dst].edges.iter().filter(|e| e.src == v) {
                                    let class = &l.luts.classes[edge.class as usize];
                                    for ti in 0..2 {
                                        let bounds = (changed_wave >> (2 * ti)) & 3;
                                        for to in 0..2 {
                                            if class.allows(ti, to) {
                                                mask |= bounds << (2 * to);
                                            }
                                        }
                                    }
                                }
                            }
                            if mask == 0
                                && events.nodes[dst].epoch != events.epoch
                                && self.rows[dst].edges.len() > 1
                            {
                                let edges = &self.rows[dst].edges;
                                if edges.is_sorted_by_key(|e| (nodes[e.src].level, e.src))
                                    && !edges.iter().filter(|e| e.src == v).any(|e| {
                                        e.competes(
                                            l,
                                            &undo.arrivals[undo.arrivals.len() - w..],
                                            &vals.arr[v * w..v * w + w],
                                            &vals.arr[dst * w..dst * w + w],
                                            &vals.pred[dst * w..dst * w + w],
                                        )
                                    })
                                {
                                    continue;
                                }
                            }
                            events.schedule(dst, mask, false, nodes[dst].level, &mut todo);
                        }
                    }
                }
            }
        }
        Ok(true)
    }
}
fn drive_bits(d: Drive) -> [Option<(u64, u64)>; 4] {
    d.map(|x| x.map(|(r, t)| (r.to_bits(), t.to_bits())))
}

impl Lane {
    pub(super) fn backward(
        &mut self,
        nodes: &[Node],
        c: &CornerAnalysis,
        l: &LoweredCorner<'_>,
        b: &mut CornerBackwardState,
        undo: &mut Undo,
    ) {
        let w = b.ntags as usize * 4;
        let n = nodes.len();
        let empty = |i: usize| {
            if i.is_multiple_of(2) {
                f64::NEG_INFINITY
            } else {
                f64::INFINITY
            }
        };
        let old = b.pin_slack.len();
        b.node_req.extend((old * w..n * w).map(empty));
        b.endpoint_req.extend((old * w..n * w).map(empty));
        b.pin_required
            .resize(n, crate::engine::store::layout::ABSENT_REQUIRED);
        b.pin_slack
            .resize(n, crate::engine::store::layout::ABSENT_SLACK);
        // A backward pass follows a successful forward pass. Its event
        // marks are dead, so use a new generation of the same table.
        // Changes only travel to strictly lower levels. No two nodes
        // within one level observe each other's required times.
        let events = &mut self.events;
        events.begin(n);
        let mut queue = std::collections::BTreeMap::new();
        let mut push = |v: usize, q: &mut std::collections::BTreeMap<u32, Vec<usize>>| {
            if events.nodes[v].epoch != events.epoch {
                events.nodes[v].epoch = events.epoch;
                q.entry(nodes[v].level).or_default().push(v);
            }
        };
        for &(i, _) in &undo.endpoints {
            let v = c.endpoints.endpoints.records[i].node.index();
            push(v, &mut queue);
            let ep = &mut b.endpoint_req[v * w..(v + 1) * w];
            for (j, a) in ep.iter_mut().enumerate() {
                *a = empty(j);
            }
            for &i in &self.records[&v] {
                let rec = &c.endpoints.records[i];
                let an = rec.kind.data_bound().index();
                let k = rec.tag.index() * 4 + rec.data_tr.index() * 2 + an;
                if better(1 - an, rec.required, ep[k]) {
                    ep[k] = rec.required;
                }
            }
        }
        for &(v, ref before) in &undo.rows {
            for e in before.edges.iter().chain(self.rows[v].edges.iter()) {
                push(e.src, &mut queue);
            }
        }
        let mut result = vec![0.; w];
        while let Some((_, level)) = queue.pop_last() {
            for v in level {
                undo.work.backward += 1;
                result.copy_from_slice(&b.endpoint_req[v * w..(v + 1) * w]);
                for &dst in &nodes[v].outputs {
                    for e in self.rows[dst]
                        .edges
                        .iter()
                        .filter(|e| e.src == v && !e.slew_only)
                    {
                        let cls = &l.luts.classes;
                        let Some(class) = cls.get(e.class as usize) else {
                            continue;
                        };
                        for ti in 0..2 {
                            for to in 0..2 {
                                if !class.allows(ti, to) {
                                    continue;
                                }
                                for an in 0..2 {
                                    if !c.node_values.slew[v * 4 + ti * 2 + an].is_finite() {
                                        continue;
                                    }
                                    for j in (0..w).step_by(4) {
                                        let r = b.node_req[dst * w + j + to * 2 + an];
                                        if !r.is_finite() {
                                            continue;
                                        }
                                        let slot = &mut result[j + ti * 2 + an];
                                        let val = zero(r - e.delay[ti * 4 + to * 2 + an]);
                                        if better(1 - an, val, *slot) {
                                            *slot = val;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                let req = &mut b.node_req[v * w..(v + 1) * w];
                if !super::super::cone::slice_bitwise_eq(req, &result) {
                    req.copy_from_slice(&result);
                    for &src in &nodes[v].inputs {
                        push(src, &mut queue);
                    }
                }
                (b.pin_required[v], b.pin_slack[v]) = super::super::cone::compute_pin_req_and_slack(
                    v,
                    w / 4,
                    &c.node_values,
                    &b.node_req,
                );
            }
        }
        for &v in &undo.changed {
            if events.nodes[v].epoch == events.epoch {
                continue;
            }
            (b.pin_required[v], b.pin_slack[v]) = super::super::cone::compute_pin_req_and_slack(
                v,
                w / 4,
                &c.node_values,
                &b.node_req,
            );
        }
    }
}
