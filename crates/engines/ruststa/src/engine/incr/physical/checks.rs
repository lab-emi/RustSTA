// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! Keep row membership stable over a batch. Departures from the compiled
//! clock, constraint or endpoint domain trigger a fresh analysis.

use super::*;
use crate::engine::prop::checks::{EndpointCheckKind, evaluate_selected_checks};
use crate::engine::prop::endpoints::keep_worse;

impl Lane {
    pub(super) fn check_endpoints(
        &self,
        view: &EcoView<'_>,
        checks: &FxHashMap<usize, Vec<usize>>,
        c: &mut CornerAnalysis,
        undo: &mut Undo,
    ) -> Result<bool, Diag> {
        let mut selected = Vec::new();
        let mut output = FxHashSet::default();
        let mut touched = Vec::new();
        for &v in &undo.changed {
            if let Some(ids) = checks.get(&v) {
                let Some((cell, _)) = view.pin(&c.lib, v) else {
                    return Ok(false);
                };
                selected.extend(ids.iter().map(|&i| (i, cell)));
            } else if v < view.graph.num_port_bits() {
                output.insert(NodeId(v as u32));
            } else {
                continue;
            }
            if let Some(rows) = self.records.get(&v) {
                touched.extend_from_slice(rows);
            }
        }
        if selected.is_empty() && output.is_empty() {
            return Ok(true);
        }
        selected.sort_unstable_by_key(|x| x.0);
        let mut records = evaluate_selected_checks(
            selected.into_iter(),
            Some(&output),
            false,
            view.graph,
            &c.lib,
            view.constraints,
            &c.clock_model,
            &self.cppr,
            &c.tags,
            &mut c.exceptions,
            &[],
            &NodeOrdered(&c.node_values),
            &mut crate::engine::delay::lut::RangeTracker::new(),
        )?;
        if records.len() != touched.len() {
            return Ok(false);
        }
        touched.sort_unstable();
        let endpoints = &mut c.endpoints;
        let mut visited = FxHashSet::default();
        for (i, new) in touched.into_iter().zip(records.drain(..)) {
            let old = &mut endpoints.records[i];
            if (old.endpoint, old.kind, old.tag, old.data_tr)
                != (new.endpoint, new.kind, new.tag, new.data_tr)
            {
                return Ok(false);
            }
            let v = new.endpoint;
            if visited.insert(v) {
                let Ok(e) = endpoints
                    .endpoints
                    .records
                    .binary_search_by_key(&v, |e| e.node)
                else {
                    return Ok(false);
                };
                let ep = &mut endpoints.endpoints.records[e];
                undo.endpoints.push((e, ep.clone()));
                ep.setup = None;
                ep.hold = None;
                ep.recovery = None;
                ep.removal = None;
            }
            undo.records.push((i, std::mem::replace(old, new)));
        }
        for &(i, _) in &undo.endpoints {
            let ep = &mut endpoints.endpoints.records[i];
            for &r in &self.records[&ep.node.index()] {
                let rec = &endpoints.records[r];
                if rec.kind.is_setup_family() {
                    keep_worse(&mut ep.setup, rec);
                } else {
                    keep_worse(&mut ep.hold, rec);
                }
                if rec.kind == EndpointCheckKind::Recovery {
                    keep_worse(&mut ep.recovery, rec);
                }
                if rec.kind == EndpointCheckKind::Removal {
                    keep_worse(&mut ep.removal, rec);
                }
            }
        }
        // Preserve the full report's node-order addition, including the last
        // bit of TNS. Adding a delta to the previous sum loses that guarantee.
        let s = &mut endpoints.summary;
        undo.summary = Some(s.clone());
        s.wns_setup_ns = None;
        s.wns_hold_ns = None;
        s.tns_setup_ns = 0.;
        s.tns_hold_ns = 0.;
        s.violating_setup = 0;
        s.violating_hold = 0;
        for ep in endpoints.endpoints.values() {
            if let Some(r) = &ep.setup {
                s.wns_setup_ns = Some(s.wns_setup_ns.map_or(r.slack, |x| x.min(r.slack)));
                if r.slack < 0. {
                    s.violating_setup += 1;
                    s.tns_setup_ns += r.slack;
                }
            }
            if let Some(r) = &ep.hold {
                s.wns_hold_ns = Some(s.wns_hold_ns.map_or(r.slack, |x| x.min(r.slack)));
                if r.slack < 0. {
                    s.violating_hold += 1;
                    s.tns_hold_ns += r.slack;
                }
            }
        }
        Ok(true)
    }

    fn set_limit(&mut self, c: &mut CornerAnalysis, undo: &mut Undo, row: LimitRow) {
        let kind = row.kind.index();
        let summary = &mut c.limits.kinds[kind];
        let index = &mut self.limits[row.node.index()][kind];
        let i = if let Some(i) = *index {
            let old = std::mem::replace(&mut c.limits.rows[i], row);
            undo.limits.push((i, old));
            summary.violating -= u64::from(old.slack < 0.);
            i
        } else {
            let i = c.limits.rows.len();
            c.limits.rows.push(row);
            *index = Some(i);
            summary.stored += 1;
            summary.checked += 1;
            i
        };
        summary.violating += u64::from(row.slack < 0.);
        undo.drv.push(i);
    }

    pub(super) fn check_limits(
        &mut self,
        view: &EcoView<'_>,
        nodes: &[Node],
        rules: [Option<f64>; 3],
        c: &mut CornerAnalysis,
        undo: &mut Undo,
    ) -> bool {
        for j in 0..undo.electrical.len() {
            let v = undo.electrical[j];
            let node = NodeId(v as u32);
            let slew = &c.node_values.slew[4 * v..4 * v + 4];
            let port = v < view.graph.num_port_bits();
            let pin = view.cp(&c.lib, v);
            let driver = pin.map_or_else(|| !nodes[v].outputs.is_empty(), |p| p.output);
            let liberty = [
                pin.and_then(|p| p.max_transition),
                pin.and_then(|p| p.max_capacitance),
                pin.and_then(|p| p.max_fanout),
            ];
            let transition = [slew[1], slew[3]];
            for kind in LimitKind::ALL.into_iter().take(if driver { 3 } else { 1 }) {
                let k = kind.index();
                let bound = match (liberty[k], rules[k]) {
                    (Some(a), Some(b)) if b < a => Some((b, LimitSource::SdcDesign)),
                    (Some(a), _) => Some((a, LimitSource::Liberty)),
                    (None, b) => b.map(|x| (x, LimitSource::SdcDesign)),
                };
                let Some((limit, source)) = bound else {
                    if self.limits[v][k].is_some() {
                        return false;
                    }
                    if v >= view.graph.num_nodes() && v >= undo.original_nodes {
                        c.limits.kinds[k].unlimited += 1;
                    }
                    continue;
                };
                let (value, tr) = match kind {
                    LimitKind::MaxTransition | LimitKind::MaxCapacitance => {
                        let values = if k == 0 {
                            transition
                        } else {
                            c.net_loads.totals[nodes[v].net].map(|p| p[0].max(p[1]))
                        };
                        let t = usize::from(limit - values[1] < limit - values[0]);
                        if !values[t].is_finite() {
                            return false;
                        }
                        (values[t], Some(Tr::ALL[t]))
                    }
                    LimitKind::MaxFanout => {
                        let mut loads = nodes[v].outputs.clone();
                        loads.sort_unstable();
                        let count = loads
                            .into_iter()
                            .map(|w| view.cp(&c.lib, w).map_or(0., |p| p.fanout_load))
                            .sum();
                        (count, None)
                    }
                    _ => unreachable!(),
                };
                if port && !driver && k > 0 {
                    return false;
                }
                if v < undo.original_nodes && self.limits[v][k].is_none() {
                    // A change in whether a pin is timed or has a limit
                    // needs a full reclassification of the design rules.
                    return false;
                }
                self.set_limit(
                    c,
                    undo,
                    LimitRow {
                        node,
                        kind,
                        clock: None,
                        tr,
                        value,
                        limit,
                        slack: limit - value,
                        source,
                    },
                );
            }
        }
        let replaced: FxHashSet<_> = undo.drv.iter().copied().collect();
        let mut worst: [Option<f64>; 3] = std::array::from_fn(|k| {
            self.first[k]
                .clone()
                .find(|i| !self.changed_limits.contains(i) && !replaced.contains(i))
                .map(|i| c.limits.rows[i].slack)
        });
        for &i in self.changed_limits.iter().chain(&undo.drv) {
            let row = &c.limits.rows[i];
            let slot = &mut worst[row.kind.index()];
            *slot = Some(slot.map_or(row.slack, |x| x.min(row.slack)));
        }
        for (k, min) in worst.into_iter().enumerate() {
            c.limits.kinds[k].worst_slack = min;
        }
        true
    }
}
