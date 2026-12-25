// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

use super::*;

struct Random(u64);
impl Random {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn scale(&mut self, decades: f64) -> f64 {
        10f64.powf(self.unit() * decades)
    }
    fn trips(&mut self) -> Thresholds {
        Thresholds {
            lower: 0.08 + 0.24 * self.unit(),
            output: 0.38 + 0.22 * self.unit(),
            input: 0.2 + 0.6 * self.unit(),
            upper: 0.66 + 0.28 * self.unit(),
            derate: 0.5 + 0.5 * self.unit(),
        }
    }
    fn pi(&mut self) -> Pi {
        Pi {
            near: 0.0002 * self.scale(1.7),
            far: 0.0002 * self.scale(1.8),
            resistance: 0.001 * self.scale(3.5),
        }
    }
}

fn root_reference(p: Poles, d: f64, threshold: f64) -> f64 {
    let mut lo = 0.0;
    let mut hi = d - p.a * (1.0 - threshold).ln();
    let tol = (hi * 1e-13).max(1e-16);
    for _ in 0..80 {
        if hi - lo <= tol {
            break;
        }
        let x = lo + (hi - lo) * 0.5;
        let v = p.w * rc::ramp_voltage(x, d, p.a) + (1.0 - p.w) * rc::ramp_voltage(x, d, p.b);
        if v < threshold {
            lo = x;
        } else {
            hi = x;
        }
    }
    lo + (hi - lo) * 0.5
}

#[test]
fn shared_crossings_replay_every_root_and_wire_bit() {
    let mut rng = Random(230118);
    for i in 0..4096 {
        let t = rng.trips();
        let mut pi = rng.pi();
        if i % 29 == 0 {
            pi.near = 0.0;
        }
        let r = 0.01 * rng.scale(3.5);
        let d = if i % 17 == 0 {
            0.0
        } else {
            1e-6 * rng.scale(7.)
        };
        let p = Poles::new(pi, r);
        let tau = match i % 13 {
            0 => 0.0,
            1 => p.a,
            2 => p.b * (1.0 + 1e-7),
            3 => p.b * (1.0 + 1.01e-6),
            _ => 1e-7 * rng.scale(7.0),
        };
        let trips = [t.output, t.upper, t.lower];
        let roots = p.crossings(d, trips);
        assert_eq!(
            roots.map(f64::to_bits),
            trips.map(|x| root_reference(p, d, x).to_bits()),
            "root {i}"
        );
        let bits = |(x, y): (f64, f64)| [x.to_bits(), y.to_bits()];
        let sink = wire(pi, r, d, Some(roots[0]), tau, t).unwrap();
        let shared = rc::wire_from_driver_root(pi, r, d, roots[0], tau, t).unwrap();
        assert_eq!(bits(sink), bits(shared), "sink {i} {pi:?} {d} {r} {tau}");
        assert_eq!(
            bits(sink),
            bits(rc::wire_from_driver(pi, r, d, tau, t).unwrap()),
            "driver {i}"
        );
    }
}

#[test]
fn charge_and_duration_against_shared_solver() {
    let mut rng = Random(71236);
    let mut worst = [0.0_f64; 6];
    let mut counts = [0usize; 5];
    let mut calls = [0usize; 2];
    for i in 0..4096 {
        let t = rng.trips();
        let pi = rng.pi();
        let r = 0.05 * rng.scale(1.7);
        let total = pi.total();
        let delta = t.output - t.lower;
        let step = ((1.0 - t.lower) / (1.0 - t.output)).ln();
        let scale = (t.upper - t.lower) / t.derate;
        let y = step * (1.0001 + rng.unit() * rng.scale(2.4));
        let base = total * r * y * scale / delta;
        let slope = 0.7 * rng.unit() * base / total;
        let knee = total * (0.6 + 0.4 * rng.unit());
        let law = |c: f64| {
            let x = (c - knee).min(0.0);
            let slew = base + slope * (c - total - 0.25 * x);
            let ds = if c < knee { 0.75 * slope } else { slope };
            (0.02 + r * c, slew, Some(ds))
        };
        let shared = rc::charge::solve(pi, t, r, Budget::default(), |c| {
            let v = law(c);
            (v.0, v.1)
        })
        .unwrap();
        let fast = solve(pi, t, r, law(total), Budget::default(), law)
            .unwrap_or_else(|e| panic!("charge {i}: {pi:?}, {t:?}, r={r}, y={y}, {e:?}"));
        let a = fast.response;
        let b = shared.response;
        let duration = fit_duration(law(b.capacitance).1, b.capacitance, r, t).unwrap();
        let d = law(a.capacitance).1 * t.derate / (t.upper - t.lower);
        let p = Poles::new(pi, r);
        let va = rc::ramp_voltage(d, d, p.a);
        let vb = rc::ramp_voltage(d, d, p.b);
        let nominal = a.capacitance * rc::ramp_voltage(d, d, a.capacitance * r);
        let physical =
            pi.near * (p.w * va + (1.0 - p.w) * vb) + pi.far * (p.a * va - p.b * vb) / (p.a - p.b);
        let error = [
            (a.capacitance - b.capacitance).abs() / b.capacitance,
            (nominal - physical).abs() / total,
            (a.delay - b.delay).abs(),
            (a.slew - b.slew).abs(),
            (duration - b.duration).abs() / b.duration,
            fast.normalized_charge_residual.abs(),
        ];
        for (m, x) in worst.iter_mut().zip(error) {
            *m = m.max(x);
        }
        for (j, &x) in error[..5].iter().enumerate() {
            if x > if j == 0 { 1e-11 } else { 1e-12 } {
                counts[j] += 1;
            }
        }
        calls[0] += fast.evaluations;
        calls[1] += shared.evaluations;
    }
    eprintln!("4096 charges worst {worst:?} failed {counts:?} NLDM calls {calls:?}");
    assert_eq!(counts, [0; 5]);
    assert!(worst[5] <= 1e-12);
    assert!(calls[0] < calls[1]);
}

#[test]
fn charge_gradient_matches_finite_differences() {
    for x in [1e-8, 1e-4, 0.001, 0.01, 0.2, 0.5, 1.0, 12.0, 100.0] {
        let (_, ds) = charge_rate(x, 1.0);
        let h = x * 1e-4;
        let numeric =
            (rc::charged_fraction(x + h, 1.0) - rc::charged_fraction(x - h, 1.0)) / (2.0 * h);
        assert!((numeric - ds).abs() < 2e-8, "{x} {numeric} {ds}");
    }
}

fn thresholds() -> Thresholds {
    Thresholds {
        lower: 0.2,
        output: 0.5,
        input: 0.5,
        upper: 0.8,
        derate: 1.0,
    }
}

#[test]
fn budget_condition_and_bracket_are_enforced() {
    let pi = Pi {
        near: 0.016,
        far: 0.145,
        resistance: 0.32,
    };
    let t = thresholds();
    let law = |c: f64| (0.08 + 0.6 * c, 0.014 + 0.85 * c, Some(0.85));
    let run = |budget| solve(pi, t, 0.4, law(pi.total()), budget, law);
    assert!(run(Budget::default()).is_ok());
    for budget in [
        Budget {
            max_aux_bytes: 511,
            ..Budget::default()
        },
        Budget {
            max_iterations: 1,
            ..Budget::default()
        },
        Budget {
            max_evaluations: 2,
            ..Budget::default()
        },
        Budget {
            max_line_search: 0,
            ..Budget::default()
        },
    ] {
        assert!(matches!(run(budget), Err(ComputeError::TooLarge(_))));
    }
    assert!(
        matches!(run(Budget{max_condition:1.01,..Budget::default()}),Err(ComputeError::Invalid(e)) if e.contains("ill-conditioned"))
    );
    assert!(passive_bracket(-0.2, 0.3, 1e-12).is_ok());
    for (lo, hi) in [
        (0.01, 0.1),
        (-0.1, -0.01),
        (f64::NAN, 0.01),
        (-1.0, f64::INFINITY),
    ] {
        assert!(passive_bracket(lo, hi, 1e-12).is_err());
    }
}

#[test]
fn invalid_table_and_physical_fallback_are_distinct() {
    use super::super::driver::{pi_drive, with_derivative};
    let t = thresholds();
    let pi = Pi {
        near: 0.016,
        far: 0.145,
        resistance: 0.32,
    };
    let total = pi.total();
    let invalid = pi_drive(pi, t, |c| (c, if c < total { f64::NAN } else { 0.12 }));
    assert!(invalid.is_err());
    for law in [|c: f64| (c, 1e-6), |_: f64| (0.2, 0.3)] {
        let result = pi_drive(pi, t, law).unwrap();
        assert_eq!((result.delay, result.slew), law(total));
        assert_eq!(result.capacitance, total);
        assert!(result.drive.is_none() && result.root_crossing.is_none());
    }
    let mut total_probes = 0;
    let paired = with_derivative(pi, t, |c| {
        total_probes += usize::from(c == total);
        (0.08 + 0.6 * c, 0.014 + 0.85 * c, Some(0.85))
    })
    .unwrap();
    assert_eq!(total_probes, 1);
    let unpaired = pi_drive(pi, t, |c| (0.08 + 0.6 * c, 0.014 + 0.85 * c)).unwrap();
    assert!(paired.drive.is_some() && unpaired.drive.is_some());
    assert!((paired.slew - unpaired.slew).abs() < 1e-12);
}

#[test]
fn duration_regime_boundaries_and_extreme_scales() {
    let t = thresholds();
    let fit = |y: f64, t: Thresholds| {
        fit_duration(y * (t.upper - t.lower) / (t.output - t.lower), 1.0, 1.0, t)
    };
    let step = ((1.0 - t.lower) / (1.0 - t.output)).ln();
    for below in [0.0, step * 0.99, -1.0, f64::NAN] {
        assert!(fit(below, t).is_err());
    }
    assert!(fit_duration(0.0, 0.0, 1.0, t).is_err());
    assert_eq!(
        fit_duration(0.6, 0.0, 1.0, t).unwrap(),
        0.6 / (t.upper - t.lower)
    );
    for (t, u) in [
        (t, 0.5),
        (t, 1.0),
        (t, 1.593_624_260_040_04),
        (t, 1.593_624_260_040_041),
        (t, 3.0),
        (t, 1e10),
        (Thresholds { lower: 1e-8, ..t }, 1.6),
        (
            Thresholds {
                lower: 1e-5,
                output: 1e-4,
                ..t
            },
            0.01,
        ),
    ] {
        let crossing = |p: f64| {
            let mut lo = 0.0;
            let mut hi = u - (1.0 - p).ln();
            for _ in 0..80 {
                let x = (lo + hi) * 0.5;
                if rc::ramp_voltage(x, u, 1.0) < p {
                    lo = x;
                } else {
                    hi = x;
                }
            }
            (lo + hi) * 0.5
        };
        let y = crossing(t.output) - crossing(t.lower);
        let fitted = fit(y, t).unwrap_or_else(|e| panic!("fit {u} {t:?} {y} {e:?}"));
        assert!((fitted - u).abs() <= 1e-12 * u, "{u} vs {fitted}");
    }
}
