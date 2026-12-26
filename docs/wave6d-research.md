# Routing experiments after Wave 6D

These are proposed clean-room experiments. Published results below are the authors’ measurements. No third-party implementation, checkpoint or board is required.

## 1. Route the pair through the escape

[Matching-Based Escape Routing, IEEE TCAD 2025](https://ieeexplore.ieee.org/document/11003110) treats single pins and differential pairs under variable design rules with congestion-aware initialization and rerouting. H616 identifies 13 pairs in the first 6D high-speed run, yet none finishes coupled. First separate unmatched multi-terminal endpoints from geometric failures. Generate paired port candidates at both ends, recording polarity, compatible layers, drill spacing and via room. Reserve both ports atomically. Compare with independent assignment under the same search budget. Record pairs eligible, assigned, routed, coupled length, gap violations and skew separately. Reject any candidate that disconnects copper or introduces a clearance violation.

## 2. Plan a byte lane before laying copper

[Haas, October 2026 preprint](https://arxiv.org/abs/2610.35601) jointly plans crossing order and layer changes, then feeds placement conflicts back to planning. The reported 51-net H3 and 43-net Zynq cases are bus subsets with two routing layers. Neither establishes whole-board performance on H616 or PolarFire.

Start with one DDR byte group between two escape boundaries. Enumerate a bounded set of port orders and price inversions, legal transition sites and available channel width. Pass the best ordering to the existing detail router. Cache infeasible crossing sites only for the current obstacle state. Compare H616, PolarFire and Jetson against fixed-round K=0, including runtime spent planning. Track opens outside the group to catch congestion displaced to other nets.

## 3. Allocate tuning space before inserting meanders

[Fang et al.](https://arxiv.org/abs/2407.19195) distinguish assigning non-overlapping regions from fitting detours around obstacles. [Tseng et al.](https://arxiv.org/abs/1705.04984) explain why tight self-coupling can reduce effective delay. Rank traces by available legal delay gain divided by remaining deficit. Allocate scarce intervals first, then fit staggered bumps while retaining the existing same-net and foreign-copper checks. Compare delay residual, groups within tolerance, KiCad skew errors, minimum pitch and total added copper. A larger bump count alone does not establish improved timing.

## Evaluation

Use identical prepared inputs and three interleaved runs per arm. Report each board, median time, timeout count and strict clean passes. Use KiCad refill and physical drill audit for acceptance. Keep the high-speed switches opt-in until actual rule errors improve. For the speed target compare completed pairs with equivalent quality and separately report all timeouts. [PCBWorld](https://arxiv.org/abs/2607.05915) motivates DRC feedback after a candidate edit. Its [benchmark protocol and licensing](https://github.com/LGAI-Research/PCBWorld/blob/main/README.md) differ from this single-run KiCad CLI comparison. Do not mix its multi-attempt scores with these results.
