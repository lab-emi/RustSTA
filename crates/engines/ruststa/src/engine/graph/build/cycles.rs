// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: 2026 RustSTA contributors

use super::*;

/// Finds all non-trivial strongly connected components via iterative Tarjan's algorithm and breaks
/// combinational cycles inside each non-trivial SCC via name-ordered DFS (STA-REQ-0102).
pub(super) fn break_cycles_in_sccs(
    netview: &NetlistView<'_>,
    n_nodes: usize,
    arcs: &[GraphArc],
    out_off: &[u32],
    out_arcs: &[u32],
    disabled: &mut [Option<DisableReason>],
    diagnostics: &mut Vec<GraphDiagnostic>,
) {
    let mut index = vec![u32::MAX; n_nodes];
    let mut lowlink = vec![0u32; n_nodes];
    let mut on_stack = vec![false; n_nodes];
    let mut scc_stack: Vec<u32> = Vec::new();
    let mut dfs_stack: Vec<(u32, u32)> = Vec::new();
    let mut next_idx = 0u32;
    let mut non_trivial_sccs: Vec<Vec<u32>> = Vec::new();

    for start in 0..n_nodes as u32 {
        if index[start as usize] != u32::MAX {
            continue;
        }
        index[start as usize] = next_idx;
        lowlink[start as usize] = next_idx;
        next_idx += 1;
        scc_stack.push(start);
        on_stack[start as usize] = true;
        dfs_stack.push((start, out_off[start as usize]));

        while let Some(&mut (v, ref mut cursor)) = dfs_stack.last_mut() {
            let end = out_off[v as usize + 1];
            if *cursor < end {
                let ai = out_arcs[*cursor as usize];
                *cursor += 1;
                if disabled[ai as usize].is_some() {
                    continue;
                }
                let w = arcs[ai as usize].dst.0;
                if index[w as usize] == u32::MAX {
                    index[w as usize] = next_idx;
                    lowlink[w as usize] = next_idx;
                    next_idx += 1;
                    scc_stack.push(w);
                    on_stack[w as usize] = true;
                    dfs_stack.push((w, out_off[w as usize]));
                } else if on_stack[w as usize] {
                    lowlink[v as usize] = lowlink[v as usize].min(index[w as usize]);
                }
            } else {
                dfs_stack.pop();
                if let Some(&(parent, _)) = dfs_stack.last() {
                    lowlink[parent as usize] = lowlink[parent as usize].min(lowlink[v as usize]);
                }
                if lowlink[v as usize] == index[v as usize] {
                    let mut scc = Vec::new();
                    while let Some(u) = scc_stack.pop() {
                        on_stack[u as usize] = false;
                        scc.push(u);
                        if u == v {
                            break;
                        }
                    }
                    let is_non_trivial = if scc.len() > 1 {
                        true
                    } else {
                        let u = scc[0];
                        (out_off[u as usize]..out_off[u as usize + 1]).any(|k| {
                            let ai = out_arcs[k as usize] as usize;
                            disabled[ai].is_none() && arcs[ai].dst.0 == u
                        })
                    };
                    if is_non_trivial {
                        non_trivial_sccs.push(scc);
                    }
                }
            }
        }
    }

    // Break cycles in name order inside each non-trivial SCC.
    let mut in_scc = vec![u32::MAX; n_nodes];
    let mut broken_records: Vec<(String, String, u32)> = Vec::new();

    for scc in &non_trivial_sccs {
        let m = scc.len();
        let mut names: Vec<Cow<'_, str>> = Vec::with_capacity(m);
        for (local_idx, &u) in scc.iter().enumerate() {
            in_scc[u as usize] = local_idx as u32;
            names.push(netview.node_name_str(NodeId(u)));
        }

        let mut local_start: Vec<usize> = (0..m).collect();
        local_start.sort_by(|&a, &b| names[a].cmp(&names[b]));

        let mut local_out: Vec<Vec<u32>> = vec![Vec::new(); m];
        for (local_idx, &u) in scc.iter().enumerate() {
            let lo = out_off[u as usize] as usize;
            let hi = out_off[u as usize + 1] as usize;
            for &ai in &out_arcs[lo..hi] {
                if disabled[ai as usize].is_none() {
                    let w = arcs[ai as usize].dst.0 as usize;
                    if in_scc[w] != u32::MAX {
                        local_out[local_idx].push(ai);
                    }
                }
            }
            local_out[local_idx].sort_by(|&a, &b| {
                let wa = in_scc[arcs[a as usize].dst.index()] as usize;
                let wb = in_scc[arcs[b as usize].dst.index()] as usize;
                names[wa].cmp(&names[wb]).then(a.cmp(&b))
            });
        }

        let mut color = vec![0u8; m];
        let mut stack: Vec<(usize, usize)> = Vec::new();
        for s_local in local_start {
            if color[s_local] != 0 {
                continue;
            }
            color[s_local] = 1;
            stack.push((s_local, 0));
            while let Some(&mut (u_local, ref mut pos)) = stack.last_mut() {
                if *pos < local_out[u_local].len() {
                    let ai = local_out[u_local][*pos];
                    *pos += 1;
                    let w_local = in_scc[arcs[ai as usize].dst.index()] as usize;
                    match color[w_local] {
                        0 => {
                            color[w_local] = 1;
                            stack.push((w_local, 0));
                        }
                        1 => {
                            disabled[ai as usize] = Some(DisableReason::LoopBreak);
                            broken_records.push((
                                names[u_local].to_string(),
                                names[w_local].to_string(),
                                ai,
                            ));
                        }
                        _ => {}
                    }
                } else {
                    color[u_local] = 2;
                    stack.pop();
                }
            }
        }

        for &u in scc {
            in_scc[u as usize] = u32::MAX;
        }
    }

    // Sort broken cycle records by (src_name, dst_name, arc_idx) so diagnostics across multiple
    // SCCs are emitted in a canonical statement-order-independent sequence.
    broken_records.sort();
    for (u_name, w_name, _) in broken_records {
        diagnostics.push(GraphDiagnostic {
            code: "T0012",
            message: format!(
                "combinational cycle broken at arc {u_name} -> {w_name} (STA-REQ-0102)"
            ),
        });
    }
}
