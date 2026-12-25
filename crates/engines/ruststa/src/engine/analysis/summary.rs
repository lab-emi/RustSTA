// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

//! Scope diagnostics and deterministic aggregation of per-corner results.

use super::{CornerAnalysis, EngineAnalysis};
use crate::engine::graph::TimingGraph;
use crate::engine::input::NetlistView;
use crate::engine::input::constr::{CompiledConstraints, ExceptionKind};
use crate::engine::prop::clocks::ClockModel;
use crate::engine::scope::{
    AnalysisScope, CornerSummary, ScopeCompleteness, ScopeExceptions, StaStatusValue, StaSummary,
    UnconstrainedCounts,
};
use rusteda_core::job::Diag;
use rusteda_formats::sdc::AnalysisType;

/// Warnings for constraint options that the analysis accepts but does not model, so that none is
/// dropped silently (STA-REQ-0022): `-level_sensitive` input and output delays (`T0041`),
/// `set_load -subtract_pin_load` (`T0042`) and minimum/maximum operating conditions (`T0043`).
pub(super) fn unmodelled_constraint_diags(
    netview: &NetlistView<'_>,
    constraints: &CompiledConstraints,
) -> Vec<Diag> {
    let mut diags = Vec::new();
    for (cmd, delays) in [
        ("set_input_delay", &constraints.input_delays),
        ("set_output_delay", &constraints.output_delays),
    ] {
        for d in delays.iter().filter(|d| d.level_sensitive) {
            diags.push(Diag::warning(
                "T0041",
                format!(
                    "{cmd} -level_sensitive on '{}' is timed as an edge-triggered delay; \
                     level-sensitive launch and capture are not analysed (STA-REQ-0022)",
                    netview.node_name_str(d.node)
                ),
            ));
        }
    }
    let port_loads = constraints
        .port_loads
        .values()
        .filter(|l| l.subtract_pin_load)
        .map(|l| netview.node_name_str(l.port).into_owned());
    let net_loads = constraints
        .net_loads
        .values()
        .filter(|l| l.subtract_pin_load)
        .map(|l| netview.net_name_str(l.net).into_owned());
    for name in port_loads.chain(net_loads) {
        diags.push(Diag::warning(
            "T0042",
            format!(
                "set_load -subtract_pin_load on '{name}' is applied as a plain load: the pin \
                 loads of the net are not subtracted (STA-REQ-0022)"
            ),
        ));
    }
    for oc in &constraints.operating_conditions {
        let min_max = oc.min.is_some()
            || oc.max.is_some()
            || oc.min_library.is_some()
            || oc.max_library.is_some()
            || matches!(
                oc.analysis_type,
                Some(AnalysisType::BcWc | AnalysisType::OnChipVariation)
            );
        if min_max {
            diags.push(Diag::warning(
                "T0043",
                "set_operating_conditions with minimum and maximum conditions or libraries is \
                 not applied: each corner is analysed with its own libraries (STA-REQ-0022)",
            ));
        }
    }
    diags
}

fn count_applied_exceptions(constraints: &CompiledConstraints) -> ScopeExceptions {
    let mut exc = ScopeExceptions {
        clock_groups: constraints.clock_groups.len() as u32,
        ..ScopeExceptions::default()
    };
    for e in &constraints.exceptions {
        match e.kind {
            ExceptionKind::FalsePath { .. } => exc.false_path += 1,
            ExceptionKind::MulticyclePath { .. } => exc.multicycle_path += 1,
            ExceptionKind::MaxDelay { .. } => exc.max_delay += 1,
            ExceptionKind::MinDelay { .. } => exc.min_delay += 1,
        }
    }
    exc
}

pub(super) fn assemble_analysis<'a>(
    netview: NetlistView<'a>,
    graph: TimingGraph,
    constraints: CompiledConstraints,
    corners: Vec<CornerAnalysis>,
    diags: Vec<Diag>,
) -> EngineAnalysis<'a> {
    let first = &corners[0];
    let wire_scope = first.wire_model.scope();
    let corner_names: Vec<String> = corners.iter().map(|c| c.corner_name.clone()).collect();

    let max_unanalyzed = corners
        .iter()
        .map(|c| c.unanalyzed_arcs as u32)
        .max()
        .unwrap_or(0);
    let merged_unconstrained = corners
        .iter()
        .fold(UnconstrainedCounts::default(), |acc, c| {
            acc.max_with(c.endpoints.unconstrained)
        });
    let completeness = ScopeCompleteness {
        unanalyzed_arcs: max_unanalyzed,
        unconstrained_endpoints: merged_unconstrained,
    };

    let scope = AnalysisScope {
        corners: corner_names,
        wire_model: wire_scope.wire_model.to_string(),
        clock_model: first.clock_model.scope_name().to_string(),
        cppr: if first.cppr_enabled { "exact" } else { "off" }.to_string(),
        pocv: "none".to_string(),
        crosstalk: if corners.iter().any(|c| !c.crosstalk.is_empty()) {
            "miller"
        } else {
            "none"
        }
        .to_string(),
        exceptions_applied: count_applied_exceptions(&constraints),
        completeness,
    };

    let corner_summaries: Vec<CornerSummary> = corners
        .iter()
        .map(|c| c.endpoints.summary.clone())
        .collect();
    let sta_summary = StaSummary::from_corners(&corner_summaries);
    let sta_status = StaStatusValue::compute(&sta_summary, &completeness);

    EngineAnalysis {
        netview,
        graph,
        constraints,
        corners,
        scope,
        completeness,
        sta_summary,
        sta_status,
        diags,
    }
}
