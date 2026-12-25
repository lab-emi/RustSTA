// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! A charge fit keeps the input slew fixed while probing nearby loads.
//! For matched two-dimensional NLDM grids, find the slew bracket once
//! and search for each load only once for both tables. Preserve the
//! compute backend's load-then-slew interpolation order and extrapolation.
use rusteda_compute::timing::{ArcClass, CompiledLutBank};

pub(crate) struct Pair<'a> {
    rows: [[&'a [f64]; 2]; 2],
    axis: &'a [f64],
    weight: f64,
}

fn bracket(axis: &[f64], x: f64) -> (usize, f64) {
    let mut i = 0;
    while i + 2 < axis.len() && x > axis[i + 1] {
        i += 1;
    }
    (i, (x - axis[i]) / (axis[i + 1] - axis[i]))
}

impl<'a> Pair<'a> {
    pub(crate) fn new(
        bank: &'a CompiledLutBank<'_>,
        cls: &ArcClass,
        to: usize,
        s: f64,
    ) -> Option<Self> {
        Self::from_ids(bank, cls.delay[to], cls.slew[to], s)
    }

    pub(crate) fn from_ids(
        bank: &'a CompiledLutBank<'_>,
        delay: u32,
        slew: u32,
        s: f64,
    ) -> Option<Self> {
        let delay = bank.luts.get(delay as usize)?;
        let slew = bank.luts.get(slew as usize)?;
        if delay.n[0] < 2
            || delay.n[1] < 2
            || delay.n[2] != 0
            || delay.arg[0] != 0
            || delay.arg[1] != 1
            || delay.n != slew.n
            || delay.arg != slew.arg
        {
            return None;
        }
        let axis = |k: usize| {
            let at = |offset: u32| &bank.data[offset as usize..][..delay.n[k] as usize];
            let points = at(delay.off[k]);
            (delay.off[k] == slew.off[k]
                || crate::engine::incr::cone::slice_bitwise_eq(points, at(slew.off[k])))
            .then_some(points)
        };
        let (i, weight) = bracket(axis(0)?, s);
        let axis = axis(1)?;
        let rows = [delay, slew].map(|table| {
            let n = axis.len();
            let start = table.voff as usize + n * i;
            let block = &bank.data[start..start + 2 * n];
            [&block[..n], &block[n..]]
        });
        Some(Self { rows, axis, weight })
    }

    #[inline(always)]
    pub(crate) fn lookup_with_slope(&self, cap: f64) -> (f64, f64, f64) {
        let (j, w) = bracket(self.axis, cap);
        let at = |row: &[f64]| row[j] + (row[j + 1] - row[j]) * w;
        let interpolate = |[a, b]: [&[f64]; 2]| {
            let lo = at(a);
            lo + (at(b) - lo) * self.weight
        };
        let [a, b] = self.rows[1];
        let lo = a[j + 1] - a[j];
        let hi = b[j + 1] - b[j];
        let slope = (lo + (hi - lo) * self.weight) / (self.axis[j + 1] - self.axis[j]);
        (interpolate(self.rows[0]), interpolate(self.rows[1]), slope)
    }
}

#[test]
fn paired_interpolation_preserves_slew_and_load_axis_order() {
    use rusteda_compute::timing::{LutDesc, lut::lookup};
    let grid = LutDesc {
        n: [3, 3, 0],
        arg: [0, 1, 0],
        off: [0, 3, 0],
        voff: 6,
    };
    let mut data = vec![0.01, 0.06, 0.3, 0.033, 0.17, 0.83];
    data.extend((0..18).map(|k| (k * k + 19) as f64 / 151.));
    let mut bank = CompiledLutBank {
        luts: vec![grid, LutDesc { voff: 15, ..grid }].into(),
        data: data.into(),
        ..Default::default()
    };
    let class = ArcClass {
        delay: [0; 2],
        slew: [1; 2],
        ..Default::default()
    };
    for s in [0., 0.01, 0.041, 0.06, 0.117, 0.3, 0.47] {
        let pair = Pair::new(&bank, &class, 0, s).unwrap();
        for c in [0.002, 0.033, 0.13, 0.17, 0.81, 0.83, 1.56] {
            let (d, q, slope) = pair.lookup_with_slope(c);
            let eps = 1e-6;
            // Exact knots belong to the segment on their left.
            let prior = pair.lookup_with_slope(c - eps).1;
            assert!(((q - prior) / eps - slope).abs() < 2e-8);
            let fresh = [0, 1].map(|i| lookup(&bank.luts, &bank.data, i, [s, c, c]).to_bits());
            assert_eq!([d.to_bits(), q.to_bits()], fresh);
        }
    }
    bank.luts.to_mut()[1].off[1] = 0;
    assert!(Pair::new(&bank, &class, 0, 0.03).is_none());
}
