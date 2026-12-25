// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! Scalar pi-load timing for STA-REQ-0727 through 0735.
//!
//! The load experiment, finite-ramp fit and threshold replay have separate
//! stopping rules. Only the first uses NLDM derivatives. A voltage probe
//! can accelerate the last, but cannot select a different bisection grid.

use rusteda_compute::ComputeError;
use rusteda_compute::rc::{
    self, GateResponse, Pi, Thresholds,
    charge::{Budget, Solution},
};

mod crossings;
mod duration;
#[cfg(test)]
mod tests;

pub(crate) use crossings::wire;
use duration::fit_duration;

/// Fixed-slew NLDM point. An unpaired table supplies its values alone.
pub(crate) type Sample = (f64, f64, Option<f64>);

#[derive(Clone, Copy)]
struct Poles {
    a: f64,
    b: f64,
    w: f64,
}

impl Poles {
    fn new(pi: Pi, r: f64) -> Self {
        let wire = pi.resistance * pi.far;
        let sum = r * pi.total() + wire;
        let product = r * pi.resistance * pi.near * pi.far;
        let a = (sum + (sum * sum - 4.0 * product).max(0.0).sqrt()) * 0.5;
        let b = if a > 0.0 { product / a } else { 0.0 };
        let w = if a > b { (a - wire) / (a - b) } else { 1.0 };
        Self { a, b, w }
    }
}

fn invalid(message: &str) -> ComputeError {
    ComputeError::Invalid(message.to_owned())
}

/// exp(-x)-1 rounds to -1 beyond 40. Keeping this branch also avoids
/// underflow work on the fast pole of a strongly separated pair.
#[inline]
fn decay(x: f64) -> f64 {
    if x > 40.0 { -1.0 } else { (-x).exp_m1() }
}

#[inline]
fn series(x: f64) -> f64 {
    x * (0.5 + x * (-1.0 / 6.0 + x * (1.0 / 24.0 + x * (-1.0 / 120.0 + x / 720.0))))
}

/// g(d/tau), dg/dd. For e=expm1(-x), x g'(x) = -e/x - (1+e).
/// The series avoids subtracting two almost equal numbers at small x.
#[inline]
fn charge_rate(d: f64, tau: f64) -> (f64, f64) {
    if tau == 0.0 {
        return (1.0, 0.0);
    }
    let x = d / tau;
    if x < 1e-3 {
        let slope = 0.5 + x * (-1.0 / 3.0 + x * (1.0 / 8.0 + x * (-1.0 / 30.0 + x / 144.0)));
        return (series(x), slope / tau);
    }
    let e = decay(x);
    let loss = e / x;
    (1.0 + loss, (-loss - (1.0 + e)) / d)
}

struct Model {
    total: f64,
    r: f64,
    t: Thresholds,
    poles: Poles,
    ca: f64,
    cb: f64,
}

impl Model {
    fn new(pi: Pi, t: Thresholds, r: f64) -> Self {
        let poles = Poles::new(pi, r);
        let Poles { a, b, w } = poles;
        let (ca, cb) = if a == b {
            (pi.total(), 0.0)
        } else {
            (
                pi.near * w + pi.far * a / (a - b),
                pi.near * (1.0 - w) - pi.far * b / (a - b),
            )
        };
        Self {
            total: pi.total(),
            r,
            t,
            poles,
            ca,
            cb,
        }
    }

    /// The two charges and their derivatives share all three exponentials.
    /// Use the dimensional charge difference. Its derivative is already
    /// normalized for the condition test because both axes scale by Ctotal.
    #[inline]
    fn residual(&self, c: f64, slew: f64, ds: f64) -> (f64, f64) {
        let span = self.t.upper - self.t.lower;
        let d = slew * self.t.derate / span;
        let dd = ds * self.t.derate / span;
        let (nominal, gn) = charge_rate(d, self.r * c);
        let (a, ga) = charge_rate(d, self.poles.a);
        let (b, gb) = charge_rate(d, self.poles.b);
        let q = c * nominal - (self.ca * a + self.cb * b);
        let slope = nominal + gn * (c * dd - d) - dd * (self.ca * ga + self.cb * gb);
        (q, slope)
    }
}

struct Tables<F> {
    eval: F,
    used: usize,
    limit: usize,
    step: f64,
    bounds: (f64, f64),
}

impl<F: FnMut(f64) -> Sample> Tables<F> {
    #[inline]
    fn sample(&mut self, c: f64) -> Result<Sample, ComputeError> {
        if self.used >= self.limit {
            return Err(ComputeError::TooLarge(
                "RC charge evaluation budget exceeded".into(),
            ));
        }
        self.used += 1;
        let sample = (self.eval)(c);
        if !sample.0.is_finite() || !sample.1.is_finite() {
            return Err(invalid("RC NLDM nonfinite"));
        }
        Ok(sample)
    }

    #[inline]
    fn slope(&mut self, c: f64, sample: Sample) -> Result<f64, ComputeError> {
        if let Some(ds) = sample.2 {
            return Ok(ds);
        }
        // One additional lookup in the passive interval for arbitrary or
        // unmatched tables, including three-dimensional launch tables.
        let other = if c - self.step >= self.bounds.0 {
            c - self.step
        } else {
            (c + self.step).min(self.bounds.1)
        };
        if other == c {
            return Err(invalid("RC charge residual is ill-conditioned"));
        }
        Ok((self.sample(other)?.1 - sample.1) / (other - c))
    }
}

fn passive_bracket(low: f64, high: f64, tolerance: f64) -> Result<(), ComputeError> {
    if low.is_finite() && high.is_finite() && low <= tolerance && high >= -tolerance {
        Ok(())
    } else {
        Err(invalid("RC charge root outside passive load bracket"))
    }
}

/// Caller has validated the pi, trip points and total-load lookup during
/// sensitivity evaluation. Charge the latter to the callback budget once.
pub(crate) fn solve(
    pi: Pi,
    t: Thresholds,
    r: f64,
    initial: Sample,
    budget: Budget,
    eval: impl FnMut(f64) -> Sample,
) -> Result<Solution, ComputeError> {
    if budget.max_aux_bytes < 512
        || budget.max_iterations == 0
        || budget.max_evaluations < 2
        || budget.max_line_search == 0
    {
        return Err(ComputeError::TooLarge(
            "RC charge insufficient work or workspace".into(),
        ));
    }
    let total = pi.total();
    let (delay, slew, _) = initial;
    if !delay.is_finite() || !slew.is_finite() {
        return Err(invalid("RC NLDM nonfinite"));
    }
    if pi.far == 0.0 || pi.resistance == 0.0 || slew <= 0.0 {
        let duration = slew.max(0.0) * t.derate / (t.upper - t.lower);
        return Ok(Solution {
            response: GateResponse {
                delay,
                slew: slew.max(0.0),
                capacitance: total,
                resistance: 0.0,
                duration,
                root_crossing: t.output * duration,
            },
            iterations: 0,
            evaluations: 1,
            condition: 1.0,
            normalized_charge_residual: 0.0,
        });
    }
    if !r.is_finite() || r <= 0.0 {
        return Err(invalid("RC driver has no positive finite resistance"));
    }
    let model = Model::new(pi, t, r);
    let mut table = Tables {
        eval,
        used: 1,
        limit: budget.max_evaluations.min(512),
        step: (total * 1e-5).max(f64::MIN_POSITIVE),
        bounds: (pi.near, total),
    };
    let tolerance = budget.normalized_charge_tolerance.min(1e-12) * model.total;
    let cap_tol = budget.relative_cap_tolerance.min(1e-11) * total;
    let mut lo = pi.near;
    let mut hi = total;
    let left = table.sample(lo)?;
    if left.1 <= 0.0 {
        return Err(invalid("RC charge NLDM value is not positive"));
    }
    let low = model.residual(lo, left.1, 0.0).0;
    let mut c = hi;
    let mut point = initial;
    let (mut value, mut slope) = model.residual(c, point.1, table.slope(c, point)?);
    passive_bracket(low, value, tolerance)?;
    for iteration in 1..=budget.max_iterations.min(64) {
        let condition = slope.abs().recip();
        if !slope.is_finite()
            || !condition.is_finite()
            || condition > budget.max_condition.min(1e12)
        {
            return Err(invalid("RC charge residual is ill-conditioned"));
        }
        let correction = value / slope;
        if value.abs() <= tolerance && correction.abs() <= cap_tol {
            let duration = fit_duration(point.1, c, r, t)?;
            let [root_crossing, upper, lower] = model
                .poles
                .crossings(duration, [t.output, t.upper, t.lower]);
            let slew = (upper - lower) / t.derate;
            if !slew.is_finite() || !root_crossing.is_finite() || !duration.is_finite() {
                return Err(invalid("RC fitted waveform overflow"));
            }
            return Ok(Solution {
                response: GateResponse {
                    delay: point.0,
                    slew,
                    capacitance: c,
                    resistance: r,
                    duration,
                    root_crossing,
                },
                iterations: iteration,
                evaluations: table.used,
                condition,
                normalized_charge_residual: value / total,
            });
        }
        if value > 0.0 {
            hi = c;
        } else {
            lo = c;
        }
        let mut next = c - correction;
        let mut attempts = if next > lo && next < hi {
            budget.max_line_search.min(8)
        } else {
            0
        };
        loop {
            if attempts == 0 {
                next = lo + (hi - lo) * 0.5;
            }
            let probe = table.sample(next)?;
            if probe.1 <= 0.0 {
                return Err(invalid("RC charge NLDM value is not positive"));
            }
            let (q, gradient) = model.residual(next, probe.1, table.slope(next, probe)?);
            if !q.is_finite() {
                return Err(invalid("RC charge residual overflow"));
            }
            if attempts == 0 || q.abs() < value.abs() {
                c = next;
                point = probe;
                value = q;
                slope = gradient;
                break;
            }
            attempts -= 1;
            next = (next + c) * 0.5;
        }
    }
    Err(ComputeError::TooLarge(
        "RC charge iteration budget exceeded".into(),
    ))
}
