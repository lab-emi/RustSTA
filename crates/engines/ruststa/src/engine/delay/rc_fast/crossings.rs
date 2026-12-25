// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! Replay the exact bisection decisions of the shared RC model. A probe
//! is information about all three thresholds, even when it misses the
//! one that selected it. Only a certified prefix may be taken in bulk.

use super::{ComputeError, Pi, Poles, Thresholds, decay, invalid, rc, series};
use std::hint::select_unpredictable;
use std::sync::OnceLock;

#[inline]
fn verify() -> bool {
    static CHECK: OnceLock<bool> = OnceLock::new();
    *CHECK.get_or_init(|| {
        std::env::var_os("RUSTEDA_RC_VERIFY").is_some_and(|s| !s.is_empty() && s != "0")
    })
}

fn modelled(x: f64) -> bool {
    x == 0.0 || (1e-30..=1e30).contains(&x)
}

#[derive(Clone, Copy)]
struct Ramp {
    tau: f64,
    late: f64,
}

impl Ramp {
    fn new(tau: f64, d: f64) -> Self {
        Self {
            tau,
            late: if tau > 0.0 && d > 0.0 {
                tau / d * decay(d / tau)
            } else {
                0.0
            },
        }
    }

    #[inline]
    fn curvature(self, x: f64, d: f64, s: f64) -> f64 {
        if self.tau == 0.0 {
            return 0.0;
        }
        if x <= d && d > 0.0 {
            (1.0 / d - s) / self.tau
        } else {
            -s / self.tau
        }
    }

    /// Keep the shared ramp's order of operations. The derivative
    /// merely steers a probe. Plain evaluations omit it entirely.
    #[inline(always)]
    fn at<const SLOPE: bool>(self, x: f64, d: f64) -> (f64, f64) {
        if self.tau == 0.0 {
            return if x < d {
                (x / d, if SLOPE { 1.0 / d } else { 0.0 })
            } else {
                (1.0, 0.0)
            };
        }
        if d == 0.0 {
            let v = -decay(x / self.tau);
            return (v, if SLOPE { (1.0 - v) / self.tau } else { 0.0 });
        }
        if x <= d {
            let z = x / self.tau;
            if !SLOPE && z < 1e-3 {
                return (x / d * series(z), 0.0);
            }
            let e = decay(z);
            let g = if z < 1e-3 { series(z) } else { 1.0 + e / z };
            (x / d * g, if SLOPE { -e / d } else { 0.0 })
        } else {
            let z = (d - x) / self.tau;
            // The late scale is at most one. Below exp(-40) the sum rounds to one.
            let v = if z < -40.0 { 0.0 } else { self.late * z.exp() };
            (1.0 + v, if SLOPE { -v / self.tau } else { 0.0 })
        }
    }
}

struct Wave {
    d: f64,
    a: Ramp,
    b: Ramp,
    w: f64,
    sink: Ramp,
}

impl Wave {
    fn new(p: Poles, d: f64, tau: f64) -> Self {
        Self {
            d,
            a: Ramp::new(p.a, d),
            b: Ramp::new(p.b, d),
            w: p.w,
            sink: Ramp::new(tau, d),
        }
    }

    #[inline(always)]
    fn at<const SINK: bool, const SLOPE: bool>(&self, x: f64) -> (f64, f64, f64) {
        let (mut va, mut sa) = self.a.at::<SLOPE>(x, self.d);
        let (mut vb, mut sb) = self.b.at::<SLOPE>(x, self.d);
        let mut ca = if SLOPE {
            self.a.curvature(x, self.d, sa)
        } else {
            0.0
        };
        let mut cb = if SLOPE {
            self.b.curvature(x, self.d, sb)
        } else {
            0.0
        };
        if SINK {
            let tau = self.sink.tau;
            let (v, s) = if tau == 0.0 {
                (0.0, 0.0)
            } else {
                self.sink.at::<SLOPE>(x, self.d)
            };
            let cascade = |t: f64, y: f64, z: f64| (t * y - tau * z) / (t - tau);
            // Even at zero sink moment the multiplication and division
            // by each pole matter for the last bit of the bisection.
            va = cascade(self.a.tau, va, v);
            vb = cascade(self.b.tau, vb, v);
            if SLOPE {
                let cs = self.sink.curvature(x, self.d, s);
                ca = cascade(self.a.tau, ca, cs);
                cb = cascade(self.b.tau, cb, cs);
                sa = cascade(self.a.tau, sa, s);
                sb = cascade(self.b.tau, sb, s);
            }
        }
        (
            self.w * va + (1.0 - self.w) * vb,
            if SLOPE {
                self.w * sa + (1.0 - self.w) * sb
            } else {
                0.0
            },
            self.w * ca + (1.0 - self.w) * cb,
        )
    }

    /// The rounded waveform is within E of the monotone exact response
    /// in the shared model's domain. A 3E margin covers both evaluations
    /// and rounding the boundary. For distinct cascaded poles the gain
    /// in absolute error is (pole+tau)/abs(pole-tau). Budget 24 eps
    /// absolute before amplification. For a normalized ramp both terms
    /// are bounded by one. The two ratios, expm1, the late exponential
    /// and the final product/sum use at most 12 eps (including 2 eps
    /// per transcendental and |x exp(-x)| <= 1). Allow as much again
    /// for the cascade differences, weights and slope projection.
    fn margin(&self) -> f64 {
        let gain = |p: f64| (p + self.sink.tau) / (p - self.sink.tau).abs();
        3.0 * 24.0
            * f64::EPSILON
            * (self.w.abs() * gain(self.a.tau) + (1.0 - self.w).abs() * gain(self.b.tau))
    }

    fn plain<const SINK: bool>(&self, p: f64, mut hi: f64) -> f64 {
        let mut lo = 0.0;
        let tol = tolerance(hi);
        for _ in 0..if SINK { 100 } else { 80 } {
            if hi - lo <= tol {
                break;
            }
            let m = lo + 0.5 * (hi - lo);
            if self.at::<SINK, false>(m).0 < p {
                lo = m;
            } else {
                hi = m;
            }
        }
        lo + 0.5 * (hi - lo)
    }
}

#[inline]
fn tolerance(hi: f64) -> f64 {
    (hi * 1e-13).max(1e-16)
}

#[derive(Clone, Copy)]
struct Band {
    p: f64,
    below: f64,
    above: f64,
}

/// All evaluations update the three open uncertainty bands. Outside a
/// band, the comparison is proven even allowing the model's full error.
struct Samples<'a, const SINK: bool> {
    wave: &'a Wave,
    margin: f64,
    bands: [Band; 3],
}

impl<'a, const SINK: bool> Samples<'a, SINK> {
    fn new(wave: &'a Wave, trips: [f64; 3]) -> Self {
        Self {
            wave,
            margin: wave.margin(),
            bands: trips.map(|p| Band {
                p,
                below: 0.0,
                above: f64::INFINITY,
            }),
        }
    }

    #[inline(always)]
    fn eval<const SLOPE: bool>(&mut self, x: f64) -> (f64, f64, f64) {
        let (v, s, curvature) = self.wave.at::<SINK, SLOPE>(x);
        for band in &mut self.bands {
            let below = (v < band.p - self.margin) & (x > band.below);
            let above = (v >= band.p + self.margin) & (x < band.above);
            band.below = select_unpredictable(below, x, band.below);
            band.above = select_unpredictable(above, x, band.above);
        }
        (v, s, curvature)
    }

    /// One doubling sequence, but retain the *first* matching upper
    /// endpoint for each trip. A larger common endpoint changes the grid.
    fn brackets(&mut self, start: f64) -> Result<[f64; 3], ComputeError> {
        let mut x = start.max(1e-15);
        let mut hi = [0.0; 3];
        for _ in 0..=64 {
            if !x.is_finite() {
                break;
            }
            let v = self.eval::<false>(x).0;
            for (bound, b) in hi.iter_mut().zip(self.bands) {
                if *bound == 0.0 && v >= b.p {
                    *bound = x;
                }
            }
            if !hi.contains(&0.0) {
                return Ok(hi);
            }
            x *= 2.0;
        }
        Err(invalid("RC load crossing not bracketed"))
    }

    /// Return the last tangent for extrapolation to the other two trips.
    fn probe(&mut self, i: usize, hi: f64, guess: f64) -> (f64, f64, f64) {
        let p = self.bands[i].p;
        let tol = tolerance(hi);
        let (mut left, mut right) = (self.bands[i].below, self.bands[i].above.min(hi));
        let mut x = if guess > left && guess < right {
            guess
        } else {
            left + 0.5 * (right - left)
        };
        let mut tangent = (x, p, 0.0);
        for _ in 0..12 {
            let b = self.bands[i];
            if b.above - b.below <= tol {
                break;
            }
            let (v, s, curvature) = self.eval::<true>(x);
            tangent = (x, v, s);
            let diff = v - p;
            // An affine estimate can certify both sides with one sample.
            // A pole on a linear ramp has |V''| <= 1/(tau*d), including
            // both one-sided limits at the knee. A passive sink is a
            // nonnegative unit-mass convolution and preserves the bound.
            if diff.abs() < 1e-7 && s > 0.0 && self.wave.d > 0.0 {
                let w = self.wave.w;
                let bound = w.abs() / self.wave.a.tau + (1.0 - w).abs() / self.wave.b.tau;
                let center = x - diff / s;
                let width = 1.5 * self.margin / s;
                let dx = (center - x).abs() + width;
                // Include voltage, slope and time rounding on both sides.
                if dx * (self.margin + dx * bound) <= self.margin * 0.25 * self.wave.d
                    && width > x * 1e-14
                {
                    let b = &mut self.bands[i];
                    b.below = b.below.max(center - width);
                    b.above = b.above.min(center + width);
                    break;
                }
            }
            if diff.abs() <= self.margin {
                if !(s > 0.0 && s.is_finite()) {
                    break;
                }
                let step = (2.0 * self.margin / s).max(tol * 0.25);
                for sign in [-1.0, 1.0] {
                    let b = self.bands[i];
                    if (sign < 0.0 && x - b.below <= tol) || (sign > 0.0 && b.above - x <= tol) {
                        continue;
                    }
                    let y = x + sign * step;
                    if y > 0.0 && y < hi {
                        self.eval::<false>(y);
                    }
                }
                break;
            }
            if diff < 0.0 {
                left = x;
            } else {
                right = x;
            }
            // The same exponentials give the second derivative on
            // either side of the ramp knee. Keep every Halley probe in
            // its bracket. Failure only increases the exact replay work.
            let denom = s * s - 0.5 * diff * curvature;
            let next = x - diff * s / denom;
            x = if denom > 0.0 && next > left && next < right {
                next
            } else {
                left + (right - left) * 0.5
            };
        }
        tangent
    }

    fn solve(&mut self, hi: [f64; 3], guess: f64) -> [f64; 3] {
        // Once the faster poles have settled the on-ramp response is
        // (x-m+a*q*exp(-x/a))/d. Shifting x/a by ln(q) reduces it
        // to h. Use this only to plant a probe. Every comparison still
        // uses the full unmodified voltage, including all fast poles.
        let w = self.wave;
        let a = w.a.tau;
        let tau = w.sink.tau;
        let q = w.w * a / (a - tau);
        let m = w.w * a + (1.0 - w.w) * w.b.tau + tau;
        let log = if q > 0.0 { q.ln() } else { f64::NAN };
        let plant = |p: f64, fallback: f64| {
            if !log.is_finite() || w.d <= 0.0 {
                return fallback;
            }
            let late = -q * w.a.late;
            if late > 1.0 - p {
                w.d + a * (late / (1.0 - p)).ln()
            } else {
                let j = (p * w.d + m) / a - 1.0 - log;
                if j > 0.0 {
                    a * (super::duration::estimate(j) + log)
                } else {
                    fallback
                }
            }
        };
        let (x, v, s) = self.probe(0, hi[0], plant(self.bands[0].p, guess));
        for (i, &upper) in hi.iter().enumerate().skip(1) {
            let p = self.bands[i].p;
            let next = if s > 0.0 && p > v && x > w.d {
                x + ((1.0 - v) / s) * ((1.0 - v) / (1.0 - p)).ln()
            } else if s > 0.0 {
                x + (p - v) / s
            } else {
                x
            };
            self.probe(i, upper, plant(p, next));
        }
        let bands = self.bands;
        // Predict all branch decisions from the lower certificate. The
        // predicted decisions need not be exact: we validate both ends of
        // the resulting interval before relying on any prefix. Bisection
        // only raises its lower bound or lowers its upper bound, so those
        // two certificates cover every interior decision that led here.
        // None of the first 39 steps can meet the stopping tolerance at
        // this scale, and all values stay in the normal exponent range.
        let mut left = [0.0; 3];
        let mut right = hi;
        const STEPS: usize = 39;
        const SCALE: f64 = (1u64 << STEPS) as f64;
        let mut prefix = 0;
        if hi.iter().all(|&h| h >= 1e-3) {
            prefix = STEPS;
            let paths: [u64; 3] = std::array::from_fn(|i| {
                ((bands[i].below / hi[i] * SCALE) as u64).min((1u64 << STEPS) - 1)
            });
            // Scaling both endpoints by two each step turns the
            // midpoint into one addition. Until the first lower update,
            // lo=0. Afterwards hi-lo is exact by Sterbenz's lemma.
            for step in (0..STEPS).rev() {
                for j in 0..3 {
                    let mid = left[j] + right[j];
                    let below = paths[j] & (1 << step) != 0;
                    left[j] = select_unpredictable(below, mid, left[j] + left[j]);
                    right[j] = select_unpredictable(below, right[j] + right[j], mid);
                }
            }
            for j in 0..3 {
                left[j] /= SCALE;
                right[j] /= SCALE;
            }
        }
        std::array::from_fn(|i| {
            let p = bands[i].p;
            let tol = tolerance(hi[i]);
            let (mut lo, mut up, done) =
                if (right[i] >= bands[i].above || right[i] == hi[i]) && left[i] <= bands[i].below {
                    (left[i], right[i], prefix)
                } else {
                    (0.0, hi[i], 0)
                };
            for _ in done..if SINK { 100 } else { 80 } {
                if up - lo <= tol {
                    break;
                }
                let mid = (lo + up) * 0.5;
                let b = self.bands[i];
                let lower = if (mid > b.below) & (mid < b.above) {
                    // Each trip now has its own certified prefix. Tail
                    // comparisons need only the exact scalar voltage.
                    self.wave.at::<SINK, false>(mid).0 < p
                } else {
                    mid <= b.below
                };
                lo = select_unpredictable(lower, mid, lo);
                up = select_unpredictable(lower, up, mid);
            }
            let answer = lo + (up - lo) * 0.5;
            if verify() {
                assert_eq!(
                    answer.to_bits(),
                    self.wave.plain::<SINK>(p, hi[i]).to_bits(),
                    "RC threshold replay diverged at {p} for width {}",
                    hi[i]
                );
            }
            answer
        })
    }
}

impl Poles {
    fn supports_replay(self, d: f64) -> bool {
        modelled(d)
            && modelled(self.a)
            && modelled(self.b)
            && self.a > 0.0
            && self.b > 0.0
            && ((0.0..=1.0).contains(&self.w)
                || (self.w > 1.0
                    && self.a > self.b
                    && self.w * self.b > (self.w - 1.0) * self.a * (1.0 + 1e-9)))
    }

    pub(super) fn crossings(self, d: f64, trips: [f64; 3]) -> [f64; 3] {
        let wave = Wave::new(self, d, 0.0);
        let hi = trips.map(|p| d - self.a * (1.0 - p).ln());
        if !self.supports_replay(d) || hi.iter().any(|&v| !(v > 0.0 && v <= 1e30)) {
            return std::array::from_fn(|i| wave.plain::<false>(trips[i], hi[i]));
        }
        let k = self.w * wave.a.late;
        let late = d + self.a * (-k / (1.0 - trips[0])).ln();
        let guess = if k < 0.0 && late > d {
            late
        } else {
            trips[0] * d + self.w * self.a + (1.0 - self.w) * self.b
        };
        Samples::<false>::new(&wave, trips).solve(hi, guess)
    }
}

/// For coincident poles, nonphysical inputs and extreme scales, retain
/// the shared kernel's equal-pole limiting form and diagnostics.
pub(crate) fn wire(
    pi: Pi,
    r: f64,
    d: f64,
    root: Option<f64>,
    tau: f64,
    t: Thresholds,
) -> Result<(f64, f64), ComputeError> {
    let p = Poles::new(pi, r);
    let distinct = |a: f64| (a - tau).abs() > 1e-6 * a.max(tau);
    let shared = || match root {
        Some(x) => rc::wire_from_driver_root(pi, r, d, x, tau, t),
        None => rc::wire_from_driver(pi, r, d, tau, t),
    };
    if !(p.supports_replay(d)
        && modelled(tau)
        && distinct(p.a)
        && distinct(p.b)
        && r > 0.0
        && pi.far > 0.0
        && pi.resistance > 0.0
        && pi.near >= 0.0)
    {
        return shared();
    }
    t.validate()?;
    // Clock launches may carry R and duration without retaining the
    // output crossing. Recover it on exactly the gate's bisection grid.
    let root = root.unwrap_or_else(|| p.crossings(d, [t.output, t.upper, t.lower])[0]);
    let wave = Wave::new(p, d, tau);
    let mut samples = Samples::<true>::new(&wave, [t.input, t.upper, t.lower]);
    let hi = samples.brackets(d + p.a + p.b + tau)?;
    if hi.iter().any(|&x| x > 1e30) {
        return shared();
    }
    let [input, upper, lower] = samples.solve(hi, root + tau);
    let delay = input - root;
    let slew = (upper - lower) / t.derate;
    if !(delay.is_finite() && slew.is_finite()) {
        return Err(invalid("RC threshold solve overflow"));
    }
    Ok((delay, slew.max(0.0)))
}
