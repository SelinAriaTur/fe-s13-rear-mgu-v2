# Upstream defect: GetDP B-H table is passed in the wrong layout

**For:** the agent maintaining `EM-Design-Workflow`
**From:** downstream project `fe-s13-rear-mgu-v2`, 2026-12-23
**Checked against:** upstream `5e01cc6`, GetDP `4.0.0-git-e24b034a` (macOS arm64)
**Status:** root cause confirmed. Nothing has been fixed in either repo.

## Summary

The scaffold passes the reluctivity table to GetDP as `{BH_B2(), BH_Nu()}`: all B² values, then all ν values. `InterpolationLinear` and `dInterpolationLinear` read their list as alternating `x, y, x, y` pairs. GetDP raises no error and uses meaningless ν values, so the steel barely saturates.

The toolchain guide tells users to write it this way, and the scaffold smoke test uses it and passes. The downstream Stage 6 solver has the same lines, and its Gate 6 PASS is not valid.

## What to change upstream

1. **`templates/project_scaffold/src/fea/toolchain_smoke.py:244-245`**: interleave the table with `ListAlt`. In the Python f-string:

   ```
   BH_B2 = List[{{{b2_list_str}}}];
   BH_Nu = List[{{{nu_list_str}}}];
   BH_B2Nu = ListAlt[BH_B2(), BH_Nu()];
   nu_iron[] = InterpolationLinear[SquNorm[$1]]{{BH_B2Nu()}};
   dnudb2_iron[] = dInterpolationLinear[SquNorm[$1]]{{BH_B2Nu()}};
   ```

2. **`workflow/guides/open_source_python_toolchain.md:99` (gotcha 6)**: this says two separate lists are required and that a single interleaved list triggers `syntax error (,)`. Both statements are wrong on the GetDP version above. `ListAlt`, a named interleaved `List` and a literal interleaved list all parse and interpolate correctly. Replace the text with the form in item 1.

3. **Same guide, line 83 (benchmark C) and line 85 (benchmark E)**: re-run these nonlinear benchmarks. I could not tell which table layout produced the published numbers.

4. **Smoke test and `tests/test_fea_smoke.py`**: add a check that fails on this bug (next section). The current pass criteria are return code, mesh quality, element count and Newton residual. None of them looks at the material law.

5. **Prompts 6.3a and 6.3b, and the Gate 6 criteria**: require the material-law check below before a flux map is accepted.

## Checks that would have caught it

- **Table probe (cheap, no motor needed):** have GetDP evaluate `nu_iron` at several B values between table points, including above the knee, and compare with `numpy.interp` on the same table.
- **Material law on the solution:** export H as GetDP computed it, along with B, in the iron elements. Compare each pair with the source `B_gross(H)` curve. Recomputing H from B in Python would not catch this bug.
- **Ampère check on a saturated case:** the MMF drop implied by B and the source curve must be consistent with the ampere-turns supplied.

Do not use a simple cap such as "B_steel must stay below 2.4 T". With the correct table, a few corner elements still reach about 3.0 T at 540 A.

Convergence, mesh independence, Park/Arkkio agreement and reciprocity cannot detect this. They all passed because the solver solved the wrong material consistently.

## Evidence

**1. GetDP evaluating the project's own table** (VACOFLUX 48, `k_st = 0.93`, 28 pairs). B is `B_gross`, ν is in m/H.

| B (T) | ν, current layout | ν, interleaved | ν, `numpy.interp` |
|---|---|---|---|
| 1.5 | 2.77 | 40.9 | 40.9 |
| 2.1 | 4.50 | 1,336.5 | 1,336.5 |
| 2.5 | 7.45 | 113,940 | 113,950 |
| 5.0 | 62.1 | 444,920 | 444,920 |

At 2.1 T the current layout gives a relative permeability of about 177,000 instead of about 595.

**2. The downstream motor, re-solved with only the table layout changed** (200 °C, `i_d = 0`, one rotor position, patched in memory). All solves converged below 1e-6.

| i_q (A peak) | Layout | ψ_q, 2D (Wb) | Park torque (N·m) | Max B_steel (T) | P99 B_steel (T) |
|---|---|---|---|---|---|
| 180 | current | 0.0305 | 161.7 | 2.86 | 2.06 |
| 180 | interleaved | 0.0305 | 161.5 | 2.57 | 1.99 |
| 540 | current | 0.0916 | 485.1 | 4.77 | 3.20 |
| 540 | interleaved | 0.0807 | 437.2 | 3.03 | 2.52 |
| 1,612 | current | 0.2727 | 1,445.0 | 10.63 | 7.44 |
| 1,612 | interleaved | 0.1282 | 750.1 | 3.36 | 2.96 |

**3. Ampère check at 540 A.** Each slot supplies 2.7 kA-turns (5 turns × 2 layers × 540 A / 2 parallel paths). By the source curve, the flux in the worst tooth would need roughly 11 kA with the current layout and 0.4 kA with the interleaved one.

**4. The smoke test cannot tell the two apart.** With its default inputs it passes with either layout.

## Effect downstream

The same lines were copied into `src/fea/solver_runner.py:650-651` (sector solver) and `:1272-1273` (full-360° fault solver).

- **Must be regenerated after the fix:** `docs/flux_map_lut.csv`, and the 6.3b results that depend on it or on these solvers: short-circuit transients, torque, iron loss, NVH, thermal closure and demagnetization margins.
- **Size of the error:** small at low current. At about peak current (540 A), torque is overstated by about 11% at the one rotor position tested. I have not estimated the change in fault currents or demagnetization margins.
- **Not implicated:** the B-H source CSV, the homogenization, the ν(B²) table built in Python and the `B_steel` recovery. The fault is only in how the table is handed to GetDP.

## Still open

- With the interleaved table, Park and Arkkio torque differ by about 7% at 1,075 A and 4% at 1,612 A, against 0.4% at 540 A. These are single rotor positions, not cycle averages. Re-check with the full stepping plan before judging the 1% limit.
- Other projects generated from this scaffold may have the same lines. Search for `{BH_B2(), BH_Nu()}`. I found none in the `.py`, `.pro` or `.md` files of the two `fe-gen4-rear-mgu` projects on this machine.
