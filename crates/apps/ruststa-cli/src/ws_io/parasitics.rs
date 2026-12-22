// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

use super::*;

pub(super) fn load_run_parasitics(
    rev: &Revision,
    corners: &[String],
    inputs: &RunInputs,
    resources: &ruststa::engine::analysis::ResourceLimits,
) -> Result<Vec<std::sync::Arc<ruststa::engine::delay::spef::ParasiticInput>>, Error> {
    use ruststa::engine::delay::spef::ParasiticInput;
    use std::sync::Arc;
    let remaining: Vec<_> = corners
        .iter()
        .filter(|name| !inputs.spef.contains_key(*name))
        .cloned()
        .collect();
    let mut parasitics = if remaining.is_empty() {
        Vec::new()
    } else {
        load_parasitics_with(rev, &remaining, true, inputs.crosstalk.then_some(resources))?
    };
    let limits = rusteda_formats::spef::Limits::default();
    for (name, path) in &inputs.spef {
        if !corners.contains(name) {
            return Err(Error::usage(format!("unused RC corner '{name}'")));
        }
        let source = read_spef(path, limits)?;
        let normalized = crate::run_inputs::normalize_spef_cap_records(&source);
        let parsed = rusteda_formats::spef::read(&normalized, limits)
            .map_err(|e| Error::input_rejected(format!("{}: {e}", path.display())))?;
        let mut input = ParasiticInput::released_after_bind(name, Arc::new(parsed));
        if inputs.crosstalk {
            let caps = ruststa::engine::delay::crosstalk::extract_spef_couplings(
                source.as_bytes(),
                resources,
            )
            .map_err(|e| Error::input_rejected(format!("{}: {}", e.code, e.message)))?;
            input = input.with_couplings(caps);
        }
        parasitics.push(Arc::new(input));
    }
    Ok(parasitics)
}

/// The extracted parasitics of the corners `corners` of `rev`, from its `PARASIT` table: a
/// version 1 table binds one corner, a version 2 table one source per corner (STA-REQ-0700,
/// `STA-REQ-0820`, RCLI-REQ-0075). Only the requested corners are parsed; a requested corner
/// without a source is left out, and the analysis then rejects it (`T0070`). No table: empty.
/// The parse is a pure function of the source and its limits, so corners whose sources and
/// limits are byte-identical share one parse.
pub fn load_parasitics(
    rev: &Revision,
    corners: &[String],
) -> Result<Vec<std::sync::Arc<ruststa::engine::delay::spef::ParasiticInput>>, Error> {
    load_parasitics_with(rev, corners, false, None)
}

/// [`load_parasitics`] for one analysis, which releases each parsed extraction once it has
/// bound the corners that share it (`ParasiticInput::released_after_bind`).
pub fn load_parasitics_for_one_analysis(
    rev: &Revision,
    corners: &[String],
) -> Result<Vec<std::sync::Arc<ruststa::engine::delay::spef::ParasiticInput>>, Error> {
    load_parasitics_with(rev, corners, true, None)
}

/// Parses a large standard SPEF across Rayon threads by splitting independent
/// `*D_NET` blocks while sharing the `*SPEF`/`*NAME_MAP`/`*PORTS` header.
/// Falls back to exact serial `spef::read` on small inputs, non-standard syntax,
/// or any diagnostic/limit error so diagnostics and line numbers remain identical.
fn read_spef_parallel(
    source: &str,
    limits: rusteda_formats::spef::Limits,
) -> Result<rusteda_formats::spef::Spef, rusteda_formats::spef::Error> {
    use rayon::prelude::*;
    let serial = || rusteda_formats::spef::read(source, limits);
    let threads = rayon::current_num_threads();
    if source.len() < 1_000_000 || threads <= 1 {
        return serial();
    }
    let bytes = source.as_bytes();
    if bytes.windows(2).any(|w| w == b"/*") {
        return serial();
    }
    let mut dnet_starts: Vec<usize> = Vec::new();
    let mut i = 0usize;
    while i + 8 < bytes.len() {
        if bytes[i] == b'\n' && bytes[i + 1] == b'*' {
            let rest = &bytes[i + 2..];
            if rest.starts_with(b"D_NET") && rest.get(5).is_some_and(|b| matches!(b, b' ' | b'\t'))
            {
                dnet_starts.push(i + 1);
            } else if rest.starts_with(b"R_NET") {
                return serial();
            }
        }
        i += 1;
    }
    if dnet_starts.len() < 64 {
        return serial();
    }
    let header_end = dnet_starts[0];
    if header_end > source.len() / 2 {
        return serial();
    }
    let header = &source[..header_end];
    let num_chunks = threads.clamp(2, 12).min(dnet_starts.len() / 16);
    let nets_per_chunk = dnet_starts.len().div_ceil(num_chunks);
    let mut ranges: Vec<(usize, usize)> = Vec::with_capacity(num_chunks);
    let mut idx = 0usize;
    while idx < dnet_starts.len() {
        let start = dnet_starts[idx];
        let next_idx = (idx + nets_per_chunk).min(dnet_starts.len());
        let end = if next_idx < dnet_starts.len() {
            dnet_starts[next_idx]
        } else {
            source.len()
        };
        ranges.push((start, end));
        idx = next_idx;
    }
    let parts: Result<Vec<rusteda_formats::spef::Spef>, rusteda_formats::spef::Error> = ranges
        .par_iter()
        .map(|&(start, end)| {
            let body = &source[start..end];
            let mut buf = String::with_capacity(header.len() + body.len());
            buf.push_str(header);
            buf.push_str(body);
            rusteda_formats::spef::read(&buf, limits)
        })
        .collect();
    let Ok(mut parts) = parts else {
        return serial();
    };
    let mut iter = parts.drain(..);
    let Some(mut merged) = iter.next() else {
        return serial();
    };
    let extra_nets: usize = iter.as_slice().iter().map(|p| p.nets.len()).sum();
    merged.nets.reserve(extra_nets);
    for mut part in iter {
        merged.nets.append(&mut part.nets);
        merged.coupling_records = merged
            .coupling_records
            .saturating_add(part.coupling_records);
        merged.node_count = merged.node_count.saturating_add(part.node_count);
        merged.element_count = merged.element_count.saturating_add(part.element_count);
    }
    if merged.validate(limits).is_err() {
        return serial();
    }
    Ok(merged)
}

fn load_parasitics_with(
    rev: &Revision,
    corners: &[String],
    release_after_bind: bool,
    si: Option<&ruststa::engine::analysis::ResourceLimits>,
) -> Result<Vec<std::sync::Arc<ruststa::engine::delay::spef::ParasiticInput>>, Error> {
    use rusteda_formats::spef::{CornerSetMetadata, Limits, Metadata};
    use ruststa::engine::delay::spef::ParasiticInput;
    use std::sync::Arc;
    if !rev.has_table("parasitics") {
        return Ok(Vec::new());
    }
    // `(corner, limits, section, earlier)` of every requested corner, `earlier` the position of
    // an earlier one with the same limits and byte-identical source.
    let requested: Vec<(String, Limits, u32, Option<usize>)>;
    let content_hash;
    {
        let rbin = rev.open_rbin("parasitics", "PARASIT", 1..=2)?;
        rbin.verify_hash()?;
        content_hash = rbin.content_hash();
        let bad_meta = |e: String| Error::input_rejected(format!("invalid PARASIT metadata: {e}"));
        // `(corner, limits, section)` of every corner of the table.
        let entries: Vec<(String, Limits, u32)> = if rbin.format_version() == 1 {
            let metadata = rbin.section_bytes(2)?;
            if metadata.len() > 4096 {
                return Err(Error::input_rejected(
                    "T0072: parasitic metadata budget exceeded",
                ));
            }
            let meta: Metadata =
                serde_json::from_slice(metadata).map_err(|e| bad_meta(e.to_string()))?;
            vec![(meta.corner, meta.limits, 1)]
        } else {
            let metadata = rbin.section_bytes(1)?;
            if metadata.len() > 64 * 4096 {
                return Err(Error::input_rejected(
                    "T0072: parasitic metadata budget exceeded",
                ));
            }
            let set: CornerSetMetadata =
                serde_json::from_slice(metadata).map_err(|e| bad_meta(e.to_string()))?;
            set.corners
                .into_iter()
                .enumerate()
                .map(|(i, c)| (c.corner, c.limits, i as u32 + 2))
                .collect()
        };
        let mut planned: Vec<(String, Limits, u32, Option<usize>)> = Vec::new();
        for (corner, limits, section) in entries {
            if !corners.is_empty() && !corners.contains(&corner) {
                continue;
            }
            // A section that cannot be read shares nothing; the parse below reports it.
            let bytes = rbin.section_bytes(section).ok();
            let earlier = planned.iter().position(|(_, l, s, _)| {
                *l == limits && bytes.is_some() && rbin.section_bytes(*s).ok() == bytes
            });
            planned.push((corner, limits, section, earlier));
        }
        requested = planned;
        // The map is released here, so that its pages no longer count towards this process
        // while the sources are parsed.
    }
    let mut out: Vec<Arc<ParasiticInput>> = Vec::with_capacity(requested.len());
    for (corner, limits, section, earlier) in requested {
        let data = match earlier.and_then(|i| out[i].data()) {
            Some(data) => data,
            None => {
                // The table verified above, mapped again for the pages of this section only.
                let rbin = rev.open_rbin("parasitics", "PARASIT", 1..=2)?;
                if rbin.content_hash() != content_hash {
                    return Err(Error::input_rejected(
                        "the PARASIT table changed while it was read",
                    ));
                }
                let source = std::str::from_utf8(rbin.section_bytes(section)?)
                    .map_err(|_| Error::input_rejected("SPEF table is not UTF-8"))?;
                let parsed = read_spef_parallel(source, limits);
                Arc::new(parsed.map_err(|e| Error::input_rejected(e.to_string()))?)
            }
        };
        let mut input = if release_after_bind {
            ParasiticInput::released_after_bind(corner, data)
        } else {
            ParasiticInput::new(corner, data)
        };
        if let Some(resources) = si
            && input.coupling_records() > 0
        {
            let rbin = rev.open_rbin("parasitics", "PARASIT", 1..=2)?;
            if rbin.content_hash() != content_hash {
                return Err(Error::input_rejected(
                    "the PARASIT table changed while it was read",
                ));
            }
            let caps = ruststa::engine::delay::crosstalk::extract_spef_couplings(
                rbin.section_bytes(section)?,
                resources,
            )
            .map_err(|e| Error::input_rejected(format!("{}: {}", e.code, e.message)))?;
            input = input.with_couplings(caps);
        }
        out.push(Arc::new(input));
    }
    Ok(out)
}
