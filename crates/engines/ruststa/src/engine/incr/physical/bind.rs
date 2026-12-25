// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! Patch load membership and RC moments, without rebinding a chip-wide SPEF.
use super::*;

pub(super) struct OldNet {
    i: usize,
    cap: f64,
    physical: [DriverLoad; 4],
    primary: bool,
    pins: [[f64; 2]; 2],
    totals: [[f64; 2]; 2],
    drivers: [[DriverLoad; 2]; 2],
}

pub(super) struct Binding<'a> {
    pub net: &'a Net,
    pub index: usize,
    pub source: usize,
    pub order: Vec<(usize, usize)>,
    pub root: usize,
}

impl PhysicalSession {
    pub(super) fn topology<'a>(
        &mut self,
        view: &EcoView<'_>,
        patch: &[NetPatch<'a>],
        corners: &[CornerAnalysis],
        journal: &mut Journal,
    ) -> Option<Vec<Binding<'a>>> {
        let old = self.nodes.len();
        let n = view.keys.len();
        let lib = &corners[0].lib;
        if n < old
            || n > u32::MAX as usize
            || view.netlist.pin_count() + view.graph.num_port_bits() != n + self.disconnected
            || patch.is_empty()
        {
            return None;
        }
        self.nodes.resize_with(n, Node::default);
        let mut seen = FxHashSet::default();
        let mut bindings = Vec::with_capacity(patch.len());
        let mut changed = Vec::new();
        for p in patch {
            let net = p.net;
            if p.terminals.len() != net.connections.len() || net.connections.is_empty() {
                return None;
            }
            let next = self.nets.len();
            let index = *self.nets.entry(p.id).or_insert_with(|| {
                journal.new_nets.push(p.id);
                next
            });
            let mut root = None;
            let mut order = Vec::with_capacity(net.connections.len());
            for (conn, key) in net.connections.iter().zip(&p.terminals) {
                let v = view.ids.get(key)?.index();
                if !seen.insert(v)
                    || conn.node as usize >= net.nodes.len()
                    || !corners[0]
                        .clock_model
                        .node_clocks(NodeId(v as u32))
                        .is_empty()
                    || !corners[0]
                        .clock_model
                        .logic_network_clocks(NodeId(v as u32))
                        .is_empty()
                {
                    return None;
                }
                if v < old {
                    journal.topology.push((v, self.nodes[v].clone()));
                }
                if conn.port == (conn.direction == 'I')
                    && root.replace((v, conn.node as usize)).is_some()
                {
                    return None;
                }
                order.push((v, conn.node as usize));
                self.nodes[v].net = index;
            }
            let (source, root) = root?;
            order.sort_unstable();
            let outputs = order
                .iter()
                .map(|(v, _)| *v)
                .filter(|v| *v != source)
                .collect::<Vec<_>>();
            if source < old && self.nodes[source].outputs.is_empty() && !outputs.is_empty() {
                return None;
            }
            self.nodes[source].outputs = outputs;
            for &(v, _) in &order {
                if v != source && self.nodes[v].inputs != [source] {
                    if v < old && self.nodes[v].inputs.len() != 1 {
                        return None;
                    }
                    self.nodes[v].inputs = vec![source];
                    changed.push(v);
                }
            }
            bindings.push(Binding {
                net,
                index,
                source,
                order,
                root,
            });
        }
        // Only append pure combinational instances. Pin swaps and load moves
        // change incoming wire edges, never an existing gate's pin identities.
        for v in old..n {
            if !seen.contains(&v) {
                return None;
            }
            if self.nodes[v].inputs.is_empty() {
                let (cell, pin) = view.pin(lib, v)?;
                if cell.is_sequential || !cell.pins[pin].output {
                    return None;
                }
                let SessionNodeKey::Pin(key) = view.keys[v] else {
                    return None;
                };
                let nl = view.netlist;
                let id = nl.pin(key).ok()?.inst;
                for &a in &cell.arcs {
                    let a = lib.arc(a);
                    if !matches!(a.kind, PropArcKind::Combinational { .. }) {
                        return None;
                    }
                    if a.to != pin {
                        continue;
                    }
                    let input = nl.find_pin(id, cell.pins[a.from].name.as_str()).ok()?;
                    let src = view.ids.get(&SessionNodeKey::Pin(input))?.index();
                    if src < old {
                        return None;
                    }
                    if !self.nodes[v].inputs.contains(&src) {
                        self.nodes[src].outputs.push(v);
                        self.nodes[v].inputs.push(src);
                    }
                }
                if self.nodes[v].inputs.is_empty() {
                    return None;
                }
                changed.push(v);
            }
        }
        if self.nets.len() != view.netlist.net_count()
            || journal.topology.iter().any(|(v, node)| {
                node.outputs
                    .iter()
                    .any(|w| !seen.contains(w) && self.nodes[*v].outputs != node.outputs)
            })
        {
            return None;
        }
        // Propagate level changes to a fixed point. Only changed depths can
        // affect a downstream tie break. Reject cycles instead of chasing them.
        // Coalesce reconvergent fanout before charging the cycle guard.
        // Old levels prioritize sources. A newly inserted source can move
        // earlier or later and will reschedule its consumers if necessary.
        let mut saved = FxHashSet::default();
        let mut queued = FxHashSet::default();
        let mut queue = BinaryHeap::new();
        for v in changed {
            if queued.insert(v) {
                queue.push(Reverse((self.nodes[v].level, v)));
            }
        }
        let mut budget = n.saturating_mul(4);
        while let Some(Reverse((_, v))) = queue.pop() {
            queued.remove(&v);
            budget = budget.checked_sub(1)?;
            let depth = self.nodes[v]
                .inputs
                .iter()
                .map(|&u| self.nodes[u].level + 1)
                .max()
                .unwrap_or_default();
            if depth as usize >= n {
                return None;
            }
            if self.nodes[v].level != depth {
                if v < old && saved.insert(v) {
                    journal.levels.push((v, self.nodes[v].level));
                }
                self.nodes[v].level = depth;
                for &w in &self.nodes[v].outputs {
                    if queued.insert(w) {
                        queue.push(Reverse((self.nodes[w].level, w)));
                    }
                }
            }
        }
        Some(bindings)
    }
}

impl Binding<'_> {
    pub(super) fn bind(
        &self,
        view: &EcoView<'_>,
        c: &mut CornerAnalysis,
        undo: &mut Undo,
        bytes: u64,
    ) -> Result<(), Diag> {
        let ResolvedWireModel::Extracted(w) = &mut c.wire_model else {
            unreachable!()
        };
        let loads = &mut c.net_loads;
        let i = self.index;
        let mut caps: Vec<_> = self.net.nodes.caps().iter().map(|&c| [c; 4]).collect();
        let mut sum = [0.0; 4];
        let mut external = [0.0; 2];
        for &(v, k) in &self.order {
            if v < view.graph.num_port_bits() {
                let load = view
                    .constraints
                    .port_loads
                    .get(&NodeId(v as u32))
                    .filter(|pl| pl.pin_load || !pl.wire_load)
                    .map_or([0.; 2], |pl| pl.load_pf);
                for j in 0..4 {
                    caps[k][j] += load[j % 2];
                }
                for j in 0..2 {
                    external[j] += load[j];
                }
            } else {
                let cp = view
                    .cp(&c.lib, v)
                    .ok_or_else(|| Diag::error("T0005", "unknown physical pin"))?;
                for (j, s) in sum.iter_mut().enumerate() {
                    let cap = cp.cap[j / 2][j % 2];
                    *s += cap;
                    caps[k][j] += cap;
                }
            }
        }
        let (physical, delays) =
            crate::engine::delay::spef::reduce_edit(self.net, self.root as u32, &caps, bytes)?;
        let cap = self.net.nodes.caps().iter().sum::<f64>();
        let pins = std::array::from_fn(|t| std::array::from_fn(|a| sum[t * 2 + a] + external[a]));
        let totals = pins.map(|x| x.map(|p| p + cap));
        let drivers = totals.map(|x| x.map(|c| DriverLoad::Lumped { c }));
        let primary = self.source < view.graph.num_port_bits();
        if i == w.primary.len() {
            w.primary.push(primary);
            w.pi_loads.push(physical);
            w.wire_cap_pf.push(cap);
            loads.pin_loads.push(pins);
            loads.driver_loads.push(drivers);
            loads.totals.push(totals);
            loads.physical.push(Some(physical));
        } else {
            undo.nets.push(OldNet {
                i,
                cap: w.wire_cap_pf[i],
                physical: w.pi_loads[i],
                primary: w.primary[i],
                pins: loads.pin_loads[i],
                totals: loads.totals[i],
                drivers: loads.driver_loads[i],
            });
            w.primary[i] = primary;
            w.pi_loads[i] = physical;
            w.wire_cap_pf[i] = cap;
            loads.pin_loads[i] = pins;
            loads.driver_loads[i] = drivers;
            loads.totals[i] = totals;
            loads.physical[i] = Some(physical);
        }
        for &(v, k) in &self.order {
            undo.moments.push((v, w.delay_ns[v]));
            w.delay_ns[v] = delays[k];
        }
        undo.work.bindings += 1;
        Ok(())
    }
}

impl Undo {
    pub(super) fn restore_wires(&self, c: &mut CornerAnalysis, n: usize, m: usize) {
        let ResolvedWireModel::Extracted(w) = &mut c.wire_model else {
            unreachable!()
        };
        let l = &mut c.net_loads;
        for old in &self.nets {
            let i = old.i;
            w.primary[i] = old.primary;
            w.pi_loads[i] = old.physical;
            w.wire_cap_pf[i] = old.cap;
            l.pin_loads[i] = old.pins;
            l.driver_loads[i] = old.drivers;
            l.totals[i] = old.totals;
            l.physical[i] = Some(old.physical);
        }
        for &(v, values) in &self.moments {
            w.delay_ns[v] = values;
        }
        w.delay_ns.truncate(n);
        w.primary.truncate(m);
        w.pi_loads.truncate(m);
        w.wire_cap_pf.truncate(m);
        l.pin_loads.truncate(m);
        l.driver_loads.truncate(m);
        l.totals.truncate(m);
        l.physical.truncate(m);
    }
}
