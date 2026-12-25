// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! Fit the source in units of its single-pole time constant. If both
//! crossings are after the ramp their interval equals the step response.
//! Otherwise the lower crossing is on the ramp. Eliminate the other time
//! from the two equations so no step needs a nested crossing solve.

use super::{ComputeError, Thresholds, decay, invalid, series};

/// Integrated step response h(z) and its derivative.
#[inline]
fn integral(z: f64) -> (f64, f64) {
    let e = decay(z);
    (if z < 1e-3 { z * series(z) } else { z + e }, -e)
}

pub(super) fn fit_duration(
    slew: f64,
    cap: f64,
    r: f64,
    t: Thresholds,
) -> Result<f64, ComputeError> {
    let delta = t.output - t.lower;
    let target = slew * t.derate * delta / (t.upper - t.lower);
    let tau = r * cap;
    let minimum = tau * ((1.0 - t.lower) / (1.0 - t.output)).ln();
    if target <= minimum || !target.is_finite() || !tau.is_finite() || tau < 0.0 {
        return Err(invalid(
            "NLDM transition incompatible with Thevenin resistance",
        ));
    }
    let y = target / tau;
    let offset = t.lower * y / delta;
    if tau == 0.0 || offset > 40.0 {
        // At the lower threshold the remaining exponential is smaller
        // than a unit of roundoff. Check that the output is on-ramp too.
        let d = target / delta;
        if tau == 0.0 || d * (1.0 - t.output) >= tau {
            return Ok(d);
        }
    }

    // Try the reference's interval stopping rule first. This root
    // iteration uses two closed inverse estimates per step. If a probe
    // crosses a branch boundary or stalls, solve the bracketed on-ramp
    // and mixed cases directly instead.
    match compatible(t, tau, target) {
        Some(duration) => Ok(duration),
        None => direct(t, tau, y, delta, offset),
    }
}

fn direct(t: Thresholds, tau: f64, y: f64, delta: f64, offset: f64) -> Result<f64, ComputeError> {
    // On-ramp case. Solve h(z+y)*lower = h(z)*output. The positive
    // root z is between offset and 1+offset and lies on the increasing
    // branch of this convex function. The form using h avoids cancellation
    // at a small lower trip point.
    let gain = -t.lower * decay(y) / delta;
    let mut lo = offset;
    let mut hi = offset + 1.0;
    let mut z = hi;
    let mut u = None;
    for _ in 0..20 {
        let (h, dz) = integral(z);
        let exp = 1.0 - dz;
        let f = h + gain * exp - offset;
        let gradient = dz - gain * exp;
        let next = z - f * gradient / (gradient * gradient - 0.5 * f * (1.0 + gain) * exp);
        if f.abs() <= 4.0 * f64::EPSILON * offset || (next - z).abs() <= 4.0 * f64::EPSILON * z {
            u = Some(h / t.lower);
            break;
        }
        if f > 0.0 {
            hi = z;
        } else {
            lo = z;
        }
        z = if next > lo && next < hi {
            next
        } else {
            lo + 0.5 * (hi - lo)
        };
    }
    let Some(mut u) = u else {
        return Err(invalid("RC source-duration fit did not converge"));
    };
    if u >= z + y {
        return Ok(u * tau);
    }

    // Mixed case. Stopping the ramp delays the output crossing, so
    // the on-ramp solution bounds the physical duration from above.
    // The settling tail gives z_out analytically. Solve h(z_out-y)=lower*u
    // on the branch with 0 < z_out-y <= u. There is only one such root.
    let mut lo = 0.0;
    let mut hi = u;
    for _ in 0..36 {
        let one_minus_exp = -decay(u);
        let lower = u + (one_minus_exp / ((1.0 - t.output) * u)).ln() - y;
        if lower > u || lower <= 0.0 {
            lo = u;
            u = lo + (hi - lo) * 0.5;
            continue;
        }
        let (h, sl) = integral(lower);
        let f = h - t.lower * u;
        let du = if u < 1e-3 {
            0.5 + u * (1.0 / 12.0 - u * u / 720.0)
        } else {
            one_minus_exp.recip() - u.recip()
        };
        let slope = sl * du - t.lower;
        if f.abs() <= 8.0 * f64::EPSILON * (t.lower * u).max(f64::MIN_POSITIVE)
            || hi - lo <= 4.0 * f64::EPSILON * u
        {
            return Ok(u * tau);
        }
        if f > 0.0 {
            hi = u;
        } else {
            lo = u;
        }
        let next = u - f / slope;
        u = if next > lo && next < hi {
            next
        } else {
            lo + 0.5 * (hi - lo)
        };
    }
    Err(invalid("RC source-duration fit did not converge"))
}

/// Positive inverse of h(z)=z+exp(-z)-1. These are diagonal Padé
/// approximants of two convergent inverse series, evaluated only on
/// their respective short intervals. The coefficients are mathematical,
/// independent of cell or technology data. For small j, substitute
/// z=q*P(q)/Q(q) into h(z)=q^2/2 and cancel terms through q^14.
/// For j>=1 invert z=1+j-v, v*exp(-v)=exp(-1-j) using the [4/4]
/// approximant of v/e = sum_{k>=1} k^(k-1)*e^(k-1)/k!.
#[inline]
pub(super) fn estimate(j: f64) -> f64 {
    if j < 1.0 {
        let q = (2.0 * j).sqrt();
        let p = 1.0
            + q * (-0.7291889398441781
                + q * (0.2453533407491438
                    + q * (-0.042315610768784206
                        + q * (0.0036459332550110787
                            + q * (-9.835737762628076e-5 + q * 1.062509094781761e-7)))));
        let den = 1.0
            + q * (-0.8958556065108447
                + q * (0.3668848307231735
                    + q * (-0.08228190830104891
                        + q * (0.010254841586989763
                            + q * (-0.0006145588539222151 + q * 1.0366820956483367e-5)))));
        return q * p / den;
    }
    if j > 40.0 {
        return j + 1.0;
    }
    let e = (-1.0 - j).exp();
    let p = 1.0
        + e * (-4.649846742671621
            + e * (6.503423363430353 + e * (-2.6832488373123247 + e * 0.10375309520816774)));
    let den = 1.0
        + e * (-5.649846742671621
            + e * (10.653270106101974 + e * (-7.528415496073533 + e * 1.5101880792530633)));
    1.0 + j - e * p / den
}

/// One Halley correction for the duration stopping test. The crossing
/// replay uses the raw estimate only to choose the first probe.
#[inline]
fn inverse(j: f64) -> f64 {
    let z = estimate(j);
    if j > 2.5 {
        return z;
    }
    let (h, d) = integral(z);
    let f = h - j;
    z - f * d / (d * d - 0.5 * f * (1.0 - d))
}

/// The reference stops on an absolute *time interval* residual. Near
/// the step limit this can be several tens of ulps of relative duration.
/// Accept an iterate only after it satisfies that rule. Inverting h directly
/// avoids a crossing iteration inside each step.
fn compatible(t: Thresholds, tau: f64, target: f64) -> Option<f64> {
    let initial = target / (t.output - t.lower);
    let tol = ((initial + 2.0 * tau) * 1e-12).max(1e-15);
    let mut duration = initial;
    for _ in 0..12 {
        let u = duration / tau;
        if !(u > 0.0 && u.is_finite()) {
            break;
        }
        let l = t.lower * u;
        let z = inverse(l);
        if z > u {
            break;
        }
        let tail = -decay(u);
        let (out, gradient) = if t.output * u < u - tail {
            let at = t.output * u;
            let x = inverse(at);
            (x, t.output / (x - at))
        } else {
            (
                u + (tail / ((1.0 - t.output) * u)).ln(),
                tail.recip() - u.recip(),
            )
        };
        let residual = (out - z) * tau - target;
        if residual.abs() <= tol {
            return Some(duration);
        }
        let slope = gradient - t.lower / (z - l);
        let step = residual / slope;
        if !(step.is_finite() && step.abs() > duration * 4e-15) {
            break;
        }
        duration -= step;
    }
    None
}
