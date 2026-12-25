// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! Numerical memoization for one homogeneous NLDM corner. A timing update
//! or a fresh reduction can invalidate an entire row when just one driver
//! input changes. Index individual *unscaled* solves by their actual inputs.
//! No graph identity, dirty hint or rounded key participates in equality.

use std::hash::BuildHasher;
use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use super::*;

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Key {
    // At fixed corner thresholds, the destination transition selects
    // the trip points. The two table indices identify the NLDM evaluator.
    Cell {
        to: usize,
        tables: [u32; 2],
        slew: u64,
        pi: [u64; 3],
    },
    // The input to a driven sink is the Thevenin waveform, not its slew.
    Driven {
        to: usize,
        output: u64,
        drive: [u64; 2],
        pi: [u64; 3],
        tau: u64,
        root: Option<u64>,
    },
    Wire {
        to: usize,
        slew: u64,
        tau: u64,
        primary: bool,
    },
}

#[derive(Clone, Copy)]
struct Value {
    delay: f64,
    slew: f64,
    // pi and output trip point are known from the key.
    driver: Option<(f64, f64, f64)>,
}

#[derive(Default)]
struct Set {
    // Reject misses using just the first cache line. A fingerprint
    // match still requires the entire unrounded numerical key.
    tags: [u32; 4],
    next: u8,
    slots: [Option<(Key, Value)>; 4],
}

pub(crate) struct Solves {
    sets: Vec<Mutex<Set>>,
}

impl std::fmt::Debug for Solves {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Solves")
            .field("sets", &self.sets.len())
            .finish()
    }
}

fn bits(pi: Pi) -> [u64; 3] {
    [pi.near, pi.far, pi.resistance].map(f64::to_bits)
}

impl Solves {
    /// Bounded even across arbitrarily many rejected edits. The table
    /// stays local to the immutable library and never evicts timing state.
    pub(crate) fn for_problem(
        slot: &OnceLock<Arc<Self>>,
        arcs: usize,
        bytes: u64,
    ) -> Option<&Arc<Self>> {
        // Retain a working set across setup batches and their independent
        // refresh. Bound it both by graph size and the remaining state budget.
        let bytes = (bytes / 256).min(48 << 20) as usize;
        let len = (bytes / size_of::<Mutex<Set>>()).min(arcs.saturating_mul(2));
        if len < 32 {
            return None;
        }
        // The size limit is a hard bound, so round down.
        let len = 1usize << len.ilog2();
        let table = slot.get_or_init(|| {
            Arc::new(Self {
                sets: (0..len).map(|_| Mutex::default()).collect(),
            })
        });
        (table.sets.len() <= len).then_some(table)
    }

    fn resolve<E>(&self, key: Key, eval: impl FnOnce() -> Result<Value, E>) -> Result<Value, E> {
        let hash = rustc_hash::FxBuildHasher.hash_one(key);
        let tag = (hash >> 32) as u32;
        let i = hash as usize & (self.sets.len() - 1);
        let set = &self.sets[i];
        {
            let entries = set.lock().unwrap_or_else(PoisonError::into_inner);
            for (slot, &candidate) in entries.tags.iter().enumerate() {
                if tag == candidate
                    && let Some((stored, value)) = &entries.slots[slot]
                    && stored == &key
                {
                    return Ok(*value);
                }
            }
        }
        // No worker holds a lock across the solve. A concurrent duplicate
        // changes only the replacement policy, never a result.
        let value = eval()?;
        let mut entries = set.lock().unwrap_or_else(PoisonError::into_inner);
        let at = entries.next as usize;
        entries.tags[at] = tag;
        entries.slots[at] = Some((key, value));
        entries.next = (entries.next + 1) % 4;
        Ok(value)
    }

    pub(super) fn gate(
        &self,
        cls: &ArcClass,
        to: usize,
        s: f64,
        pi: Pi,
        t: rc::Thresholds,
        mut eval: impl FnMut(f64) -> rc_fast::Sample,
    ) -> Result<RcArcValue, ComputeError> {
        use crate::engine::delay::driver;
        let (lumped, res, slope) = driver::sensitivity(pi, t, &mut eval)?;
        if pi.resistance < driver::LUMPED_RESISTANCE_RATIO * res && lumped.slew > 0. {
            return Ok(RcArcValue {
                delay: lumped.delay,
                slew: lumped.slew,
                tau: None,
                drive: None,
                root: None,
            });
        }
        let key = Key::Cell {
            to,
            tables: [cls.delay[to], cls.slew[to]],
            slew: s.to_bits(),
            pi: bits(pi),
        };
        let value = self.resolve(key, || {
            let p = driver::fit(pi, t, res, lumped, slope, eval)?;
            Ok::<_, ComputeError>(Value {
                delay: p.delay,
                slew: p.slew,
                driver: p.drive.zip(p.root_crossing).map(|((r, d), x)| (r, d, x)),
            })
        })?;
        Ok(RcArcValue {
            delay: value.delay,
            slew: value.slew,
            tau: None,
            drive: value.driver.map(|(r, d, _)| (r, d)),
            root: value.driver.map(|(_, _, crossing)| DriveRoot {
                pi,
                output: t.output,
                crossing,
                ccs_far: None,
            }),
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn sink(
        &self,
        to: usize,
        s: f64,
        pi: Option<((f64, f64), Pi)>,
        root: Option<DriveRoot>,
        tau: f64,
        t: rc::Thresholds,
        primary: bool,
        eval: impl FnOnce() -> Result<(f64, f64), ComputeError>,
    ) -> Result<(f64, f64), ComputeError> {
        let key = match pi {
            Some(((r, d), pi)) => Key::Driven {
                to,
                output: t.output.to_bits(),
                drive: [r.to_bits(), d.to_bits()],
                pi: bits(pi),
                tau: tau.to_bits(),
                root: root
                    .filter(|x| x.solves(pi, t.output))
                    .map(|r| r.crossing.to_bits()),
            },
            None => Key::Wire {
                to,
                slew: s.to_bits(),
                tau: tau.to_bits(),
                primary,
            },
        };
        let v = self.resolve(key, || {
            let (delay, slew) = eval()?;
            Ok::<_, ComputeError>(Value {
                delay,
                slew,
                driver: None,
            })
        })?;
        Ok((v.delay, v.slew))
    }
}
