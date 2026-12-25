// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! Exact inputs and outputs of the tag-independent waveform sweep. Never infer
//! equality from a net name or the caller's edit list: parasitics can change
//! independently of the netlist, even with an unchanged total capacitance.
use super::*;
use crate::engine::incr::{NodeMapping, cone};
use crate::engine::input::libview::CornerThresholds;
use std::sync::OnceLock;

type Drive = [Option<(f64, f64)>; 4];
type Roots = [Option<DriveRoot>; 4];

#[derive(Default, Debug, Clone)]
pub(crate) struct Cache {
    // A weak reference prevents address reuse. Arc::make_mut on the
    // originating library disassociates the handle on mutation.
    pub(crate) library: std::sync::Weak<TimingLib>,
    pub(crate) solves: OnceLock<std::sync::Arc<solves::Solves>>,
    pub(crate) solve_budget: u64,
    pub(super) slews: Vec<[f64; 4]>,
    pub(super) root_of: Vec<u32>,
    pub(super) roots: Vec<Roots>,
    nets: Vec<Option<NetRow>>,
    pi: Vec<([Option<DriverLoad>; 4], bool)>,
    moments: Vec<[Option<f64>; 4]>,
    thresholds: Option<CornerThresholds>,
}

impl Cache {
    pub(super) fn save_inputs(
        &mut self,
        graph: &TimingGraph,
        view: &NetlistView<'_>,
        wire: &dyn WireModel,
        lib: &TimingLib,
    ) {
        self.thresholds = Some(lib.thresholds);
        self.pi = (0..view.num_nets())
            .map(|i| {
                let net = NetRow(i as u32);
                (
                    std::array::from_fn(|j| {
                        wire.physical_load(net, Tr::ALL[j / 2], An::ALL[j % 2])
                    }),
                    wire.primary_input(net),
                )
            })
            .collect();
        for &node in graph.order() {
            self.nets.push(match view.node_net(node) {
                NetTarget::Net(net) => Some(net),
                NetTarget::Const(_) => None,
            });
            self.moments.push(std::array::from_fn(|j| {
                wire.elmore(node, Tr::ALL[j / 2], An::ALL[j % 2])
            }));
        }
    }

    fn same_wire(&self, v: usize, old: &Self, p: usize) -> bool {
        let pi = |c: &Self, i: usize| {
            c.nets[i].map(|net| {
                let (loads, primary) = c.pi[net.index()];
                (loads.map(|v| v.map(load_bits)), primary)
            })
        };
        self.moments[v].map(|x| x.map(f64::to_bits)) == old.moments[p].map(|x| x.map(f64::to_bits))
            && pi(self, v) == pi(old, p)
    }

    pub(crate) fn root(&self, v: usize) -> Roots {
        self.roots
            .get(self.root_of.get(v).copied().unwrap_or(u32::MAX) as usize)
            .copied()
            .unwrap_or([None; 4])
    }
    pub(super) fn push_root(&mut self, root: Roots) {
        if root.iter().any(Option::is_some) {
            self.root_of.push(self.roots.len() as u32);
            self.roots.push(root);
        } else {
            self.root_of.push(u32::MAX);
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct Prior<'p> {
    pub graph: &'p TimingGraph,
    pub lowered: &'p LoweredCorner<'p>,
    pub mapping: &'p NodeMapping,
    pub live: Option<crate::engine::incr::physical::WaveView<'p>>,
}

impl Prior<'_> {
    pub(super) fn compatible(
        &self,
        new: &LoweredCorner<'_>,
        cache: &Cache,
        lib: &TimingLib,
    ) -> bool {
        let old = self.lowered;
        old.rc_cache.thresholds.is_some()
            && old.rc_cache.thresholds == cache.thresholds
            && old.derates == new.derates
            && old.ntags == new.ntags
            && (old
                .rc_cache
                .library
                .upgrade()
                .is_some_and(|shared| std::ptr::eq(shared.as_ref(), lib))
                || (old.luts.luts == new.luts.luts
                    && cone::slice_bitwise_eq(&old.luts.data, &new.luts.data)))
            && old.csr.in_arcs.len() == old.arc_values.len()
            && old.wires.len() == old.arc_values.len()
    }
    pub(super) fn position(&self, node: NodeId) -> Option<usize> {
        let old = self
            .mapping
            .new_to_old
            .get(node.index())
            .copied()
            .flatten()?;
        if let Some(live) = self.live {
            return live.load(old.index()).map(|_| old.index());
        }
        (old.index() < self.graph.num_nodes()).then(|| self.graph.topo_rank(old) as usize)
    }
    #[allow(clippy::too_many_arguments)]
    pub(super) fn reuse(
        &self,
        new: &LoweredCorner<'_>,
        graph: &TimingGraph,
        cache: &Cache,
        unchanged: impl Fn(usize) -> bool,
        v: usize,
        p: usize,
        values: &mut [ArcValues],
        records: &mut [WireRec],
    ) -> Option<NodeWave> {
        let old = self.lowered;
        let Some(live) = self.live else {
            if !self.clean(new, graph, cache, unchanged, v, p) {
                return None;
            }
            let src = range(old, p);
            values.copy_from_slice(&old.arc_values[src.clone()]);
            records.copy_from_slice(&old.wires[src]);
            return Some((old.rc_cache.slews[p], old.drives[p], old.rc_cache.root(p)));
        };
        // Starts (including clock-to-Q) must always see the new clock
        // model. Match data inputs in comparison order, including ties.
        if values.is_empty()
            || new.starts.find(v as u32).is_some()
            || !new.derates.is_identity()
            || !new.csr.maps.is_empty()
            || !new.start_ccs_drives.is_empty()
        {
            return None;
        }
        let (loads, primary, moments) = live.load(p)?;
        let (pi, input) = cache.pi[cache.nets[v]?.index()];
        if input != primary
            || pi.map(|c| c.map(load_bits)) != loads.map(|c| Some(load_bits(c)))
            || cache.moments[v].map(|x| x.map(f64::to_bits)) != moments.map(|x| Some(x.to_bits()))
        {
            return None;
        }
        let edges = live.edges(p);
        if edges.len() != values.len() {
            return None;
        }
        let incoming = &new.csr.in_arcs[range(new, v)];
        for ((src, class, only, _, _), a) in edges.zip(incoming) {
            let from = a.src as usize;
            if !unchanged(from)
                || only
                || a.map != NONE
                || self.mapping.new_to_old[graph.order()[from].index()] != Some(NodeId(src as u32))
                || old.luts.classes.get(class as usize)? != &new.luts.classes[a.class as usize]
            {
                return None;
            }
        }
        // A missing transition has no arc value in a complete sweep.
        // An edit can make a previously reachable transition absent.
        // In that case explicitly restore the empty arc slots instead
        // of copying a stale delay or discarding the other three lanes.
        let wave = live.output(p)?;
        for (k, (src, class, _, delay, slew)) in live.edges(p).enumerate() {
            let cls = &old.luts.classes[class as usize];
            let signals = live.output(src)?.0;
            if signals.iter().all(|s| s.is_finite()) {
                values[k].delay = *delay;
                values[k].slew = *slew;
                if cls.is_wire() {
                    records[k].delay = moments;
                }
                continue;
            }
            for (i, &s) in signals.iter().enumerate() {
                if s == absent(i % 2) {
                    continue;
                }
                if !s.is_finite() {
                    return None;
                }
                for to in 0..2 {
                    let ti = i / 2;
                    if cls.allows(ti, to) {
                        let j = 2 * to + i % 2;
                        let slot = 4 * ti + j;
                        values[k].delay[slot] = delay[slot];
                        values[k].slew[slot] = slew[slot];
                        if cls.is_wire() {
                            records[k].delay[j] = moments[j];
                        }
                    }
                }
            }
        }
        Some(wave)
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn clean(
        &self,
        new: &LoweredCorner<'_>,
        graph: &TimingGraph,
        cache: &Cache,
        unchanged: impl Fn(usize) -> bool,
        v: usize,
        p: usize,
    ) -> bool {
        let old = self.lowered;
        let node = graph.order()[v];
        let before = self.graph.order()[p];
        if self.mapping.directly_dirty[node.index()]
            || !cache.same_wire(v, &old.rc_cache, p)
            || new.load[v].map(f64::to_bits) != old.load[p].map(f64::to_bits)
            || !cone::start_row_bitwise_eq(
                &old.starts,
                old.starts.find(p as u32).map_or(NONE, |i| i as u32),
                &new.starts,
                new.starts.find(v as u32).map_or(NONE, |i| i as u32),
                new.ntags,
            )
            || old.start_drives.get(&before).map(drive_bits)
                != new.start_drives.get(&node).map(drive_bits)
        {
            return false;
        }
        let a = &old.csr.in_arcs[range(old, p)];
        let b = &new.csr.in_arcs[range(new, v)];
        a.len() == b.len()
            && a.iter().zip(b).all(|(x, y)| {
                unchanged(y.src as usize)
                    && self.mapping.new_to_old[graph.order()[y.src as usize].index()]
                        == Some(self.graph.order()[x.src as usize])
                    && old.luts.classes[x.class as usize] == new.luts.classes[y.class as usize]
                    && cone::tag_maps_eq(&old.csr, x.map, &new.csr, y.map)
            })
    }

    pub(super) fn same_wave(&self, p: usize, slew: [f64; 4], drive: &Drive, root: Roots) -> bool {
        if let Some(live) = self.live {
            return live.output(p).is_some_and(|(s, d, r)| {
                slew.map(f64::to_bits) == s.map(f64::to_bits)
                    && drive_bits(drive) == drive_bits(&d)
                    && root.map(root_bits) == r.map(root_bits)
            });
        }
        let old = self.lowered;
        slew.map(f64::to_bits) == old.rc_cache.slews[p].map(f64::to_bits)
            && drive_bits(drive) == drive_bits(&old.drives[p])
            && root.map(root_bits) == old.rc_cache.root(p).map(root_bits)
    }
}

fn drive_bits(d: &Drive) -> [Option<(u64, u64)>; 4] {
    d.map(|x| x.map(|(r, t)| (r.to_bits(), t.to_bits())))
}
pub(super) fn range(l: &LoweredCorner<'_>, v: usize) -> std::ops::Range<usize> {
    l.csr.in_ptr[v] as usize..l.csr.in_ptr[v + 1] as usize
}
