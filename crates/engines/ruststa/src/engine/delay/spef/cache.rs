// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! A source row is only a lookup hint. Reuse requires equality of all
//! numerical inputs in physical node order, including pin/SDC loads.
use super::{format, tree};
use rusteda_core::diag::Diag;
use std::sync::Mutex;

/// Optional per-corner storage for repeated binding of edited extractions.
/// A mismatch replaces the entry. Sharing a cache across revisions, including
/// failed/reverted trials, does not require the caller to invalidate anything.
#[derive(Debug, Default)]
pub struct ReductionCache(pub(super) Mutex<Vec<Option<Entry>>>);

#[derive(Debug)]
pub(super) struct Entry {
    root: u32,
    caps: Vec<[f64; 4]>,
    edges: Vec<format::Resistor>,
    reduced: tree::Reduced,
}

impl Entry {
    fn matches(&self, net: &format::Net, root: u32, caps: &[[f64; 4]]) -> bool {
        self.root == root
            && self.caps.len() == caps.len()
            && self.edges.len() == net.resistors.len()
            && self
                .caps
                .iter()
                .zip(caps)
                .all(|(a, b)| a.map(f64::to_bits) == b.map(f64::to_bits))
            && self
                .edges
                .iter()
                .zip(&net.resistors)
                .all(|(a, b)| a.a == b.a && a.b == b.b && a.kohm.to_bits() == b.kohm.to_bits())
    }
}

pub(super) fn reduce(
    net: &format::Net,
    root: u32,
    caps: Vec<[f64; 4]>,
    budget: tree::Budget,
    entry: Option<&mut Option<Entry>>,
) -> Result<tree::Reduced, Diag> {
    let Some(slot) = entry else {
        return tree::reduce(net, root, &caps, budget);
    };
    if let Some(old) = slot
        && old.matches(net, root, &caps)
    {
        return Ok(old.reduced.clone());
    }
    let reduced = tree::reduce(net, root, &caps, budget)?;
    // A mesh must always recheck its scratch/work budget. Plain trees
    // are fully described by the root and ordered arrays above.
    *slot = (reduced.loops == 0 && reduced.detached.is_empty()).then(|| Entry {
        root,
        caps,
        edges: net.resistors.clone(),
        reduced: reduced.clone(),
    });
    Ok(reduced)
}
