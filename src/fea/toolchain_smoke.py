"""Reusable Stage 4 / Gate 4 synthetic toolchain smoke tests (Gmsh + GetDP + pymoo)."""

from __future__ import annotations

import csv
import math
import re
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np

from src.fea.em_analysis import check_bh_saturation_extrapolation
from src.materials.helpers import MU_0, bh_steel_to_gross


@dataclass(frozen=True)
class FeaSmokeResult:
    """Measured Gate 4 synthetic Gmsh + GetDP nonlinear MovingBand2D smoke-test metrics."""

    mesh_elements: int
    min_sicn: float
    newton_iterations: int
    final_residual: float
    moving_band_steps: int
    mesh_time_s: float
    solve_time_s: float
    passed: bool


@dataclass(frozen=True)
class ParetoSmokeResult:
    """Measured pymoo NSGA-II synthetic multi-objective optimization smoke-test metrics."""

    pareto_count: int
    runtime_s: float
    feasible_fraction: float
    passed: bool


def _load_or_synthetic_bh(bh_csv_path: Path | None) -> tuple[list[float], list[float]]:
    if bh_csv_path is not None:
        h_vals: list[float] = []
        b_vals: list[float] = []
        with bh_csv_path.open("r", encoding="utf-8", newline="") as f:
            reader = csv.DictReader(f)
            first_ht: str | None = None
            for row in reader:
                ht = row.get("heat_treatment", "")
                if first_ht is None:
                    first_ht = ht
                elif ht != first_ht:
                    continue
                h_vals.append(float(row["h_a_m"]))
                b_vals.append(float(row["b_t"]))
        if h_vals[0] > 0.0:
            h_vals.insert(0, 0.0)
            b_vals.insert(0, 0.0)
        return h_vals, b_vals

    # Synthetic saturating ferromagnetic curve (strictly increasing, asymptotic to mu_0)
    h_vals = [0.0, 50.0, 150.0, 400.0, 1200.0, 4000.0, 15000.0, 50000.0]
    b_vals = [0.0, 0.35, 0.95, 1.45, 1.78, 1.98, 2.15, 2.24]
    return h_vals, b_vals


def _build_homogenized_nu_table(
    h_vals: Sequence[float],
    b_steel_vals: Sequence[float],
    k_st: float,
    h_ext_max: float = 200000.0,
) -> list[tuple[float, float]]:
    """Build strictly increasing (B_gross^2, nu) pairs with nu(0) = nu(B1^2)."""
    _, (h_ext, b_ext) = check_bh_saturation_extrapolation(h_vals, b_steel_vals, h_ext_max)
    h_full = list(h_vals)
    b_full = list(b_steel_vals)
    if h_ext > h_full[-1]:
        h_full.append(h_ext)
        b_full.append(b_ext)

    b2_nu: list[tuple[float, float]] = []
    for h_val, b_steel in zip(h_full, b_full):
        b_gross = bh_steel_to_gross(h_val, b_steel, k_st)
        if b_gross <= 0.0 or h_val <= 0.0:
            continue
        nu = h_val / b_gross
        b2_nu.append((b_gross**2, nu))

    if not b2_nu:
        raise ValueError("No positive B-H points available for reluctivity table.")
    return [(0.0, b2_nu[0][1]), *b2_nu]


def _add_circle_ring_geo(
    geo: object,
    r_val: float,
    lc: float,
    n_arc: int | None = None,
) -> tuple[list[int], list[int]]:
    """Create 4 quadrant arcs for a closed circle centered at origin in gmsh.model.geo."""
    pts = [
        geo.addPoint(r_val, 0.0, 0.0, lc),
        geo.addPoint(0.0, r_val, 0.0, lc),
        geo.addPoint(-r_val, 0.0, 0.0, lc),
        geo.addPoint(0.0, -r_val, 0.0, lc),
    ]
    c0 = 1  # Origin point tag 1 created upfront
    arcs = [
        geo.addCircleArc(pts[0], c0, pts[1]),
        geo.addCircleArc(pts[1], c0, pts[2]),
        geo.addCircleArc(pts[2], c0, pts[3]),
        geo.addCircleArc(pts[3], c0, pts[0]),
    ]
    if n_arc is not None:
        for arc in arcs:
            geo.mesh.setTransfiniteCurve(arc, n_arc + 1)
    return pts, arcs


def run_gmsh_getdp_smoke_test(
    work_dir: Path,
    bh_csv_path: Path | None = None,
    k_st: float = 0.92,
    n_steps: int = 3,
    j_source_a_m2: float = 2.5e6,
) -> FeaSmokeResult:
    """Run synthetic 2D Gmsh + GetDP nonlinear B_gross(H) + MovingBand2D smoke test."""
    try:
        import gmsh
        import meshio
    except ImportError as exc:
        raise ImportError(
            "gmsh and meshio are required for the 2D FEA smoke test. "
            "Install optional extra: pip install -e '.[fea]' (or '.[all]')."
        ) from exc

    if n_steps < 1:
        raise ValueError("n_steps must be >= 1.")

    work = Path(work_dir)
    work.mkdir(parents=True, exist_ok=True)
    msh_path = work / "smoke_cyl.msh"
    pro_path = work / "smoke_cyl.pro"

    t0 = time.perf_counter()
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    try:
        gmsh.model.add("synthetic_moving_band_smoke")
        geo = gmsh.model.geo
        geo.addPoint(0.0, 0.0, 0.0, 0.005, tag=1)  # Center origin tag=1

        n_quad = 18  # 72 nodes around full circle (5 deg/node)
        p0, c0 = _add_circle_ring_geo(geo, 0.020, 0.004)
        p1, c1 = _add_circle_ring_geo(geo, 0.038, 0.003, n_arc=n_quad)
        p2, c2 = _add_circle_ring_geo(geo, 0.0392, 0.002, n_arc=n_quad)
        p3, c3 = _add_circle_ring_geo(geo, 0.0398, 0.002, n_arc=n_quad)
        p4, c4 = _add_circle_ring_geo(geo, 0.0410, 0.003, n_arc=n_quad)
        p5, c5 = _add_circle_ring_geo(geo, 0.0440, 0.003)
        p6, c6 = _add_circle_ring_geo(geo, 0.0500, 0.003)
        p7, c7 = _add_circle_ring_geo(geo, 0.0560, 0.004)

        def _ring_surf(c_in: list[int], c_out: list[int]) -> int:
            cl_out = geo.addCurveLoop(c_out)
            cl_in = geo.addCurveLoop(c_in)
            return geo.addPlaneSurface([cl_out, cl_in])

        s_rotor_iron = _ring_surf(c0, c1)
        s_rotor_gap = _ring_surf(c1, c2)
        # MovingBand2D annulus c2..c3 intentionally left unmeshed
        s_stator_gap = _ring_surf(c3, c4)
        s_stator_in = _ring_surf(c4, c5)

        # Split coil annulus c5..c6 into right (+Jz) and left (-Jz) halves via vertical line
        l_top = geo.addLine(p5[1], p6[1])
        l_bot = geo.addLine(p6[3], p5[3])
        cl_coil_pos = geo.addCurveLoop([c5[3], c5[0], l_top, -c6[0], -c6[3], l_bot])
        cl_coil_neg = geo.addCurveLoop([c5[1], c5[2], -l_bot, -c6[2], -c6[1], -l_top])
        s_coil_pos = geo.addPlaneSurface([cl_coil_pos])
        s_coil_neg = geo.addPlaneSurface([cl_coil_neg])
        s_stator_out = _ring_surf(c6, c7)

        geo.synchronize()
        gmsh.model.addPhysicalGroup(2, [s_rotor_iron], tag=1, name="RotorIron")
        gmsh.model.addPhysicalGroup(2, [s_rotor_gap], tag=2, name="RotorAirgap")
        gmsh.model.addPhysicalGroup(2, [s_stator_gap], tag=3, name="StatorAirgap")
        gmsh.model.addPhysicalGroup(2, [s_stator_in, s_stator_out], tag=4, name="StatorIron")
        gmsh.model.addPhysicalGroup(2, [s_coil_pos], tag=5, name="CoilPos")
        gmsh.model.addPhysicalGroup(2, [s_coil_neg], tag=6, name="CoilNeg")
        gmsh.model.addPhysicalGroup(1, c2, tag=10, name="RotorBndMB")
        gmsh.model.addPhysicalGroup(1, c3, tag=11, name="StatorBndMB")
        gmsh.model.addPhysicalGroup(1, c7, tag=12, name="OuterBnd")
        gmsh.model.addPhysicalGroup(1, c0, tag=13, name="InnerBnd")

        gmsh.option.setNumber("Mesh.MshFileVersion", 2.2)
        gmsh.model.mesh.generate(2)
        _, elem_tags, _ = gmsh.model.mesh.getElements(2)
        tri_tags = elem_tags[0] if len(elem_tags) > 0 else []
        qualities = gmsh.model.mesh.getElementQualities(tri_tags, "minSICN")
        min_sicn = float(np.min(qualities))
        gmsh.write(str(msh_path))
    finally:
        gmsh.finalize()
    mesh_time = time.perf_counter() - t0

    msh = meshio.read(msh_path)
    n_elems = int(sum(len(c.data) for c in msh.cells if c.type == "triangle"))

    h_vals, b_steel_vals = _load_or_synthetic_bh(bh_csv_path)
    b2_nu = _build_homogenized_nu_table(h_vals, b_steel_vals, k_st)
    b2_list_str = ", ".join(f"{b2:.10e}" for b2, _ in b2_nu)
    nu_list_str = ", ".join(f"{nu:.10e}" for _, nu in b2_nu)
    nu0 = 1.0 / MU_0
    step_rad = math.radians(5.0)

    pro_text = f"""
Group {{
  RotorIron = Region[1];
  RotorAirgap = Region[2];
  StatorAirgap = Region[3];
  StatorIron = Region[4];
  CoilPos = Region[5];
  CoilNeg = Region[6];
  RotorBndMB = Region[10];
  StatorBndMB = Region[11];
  OuterBnd = Region[12];
  InnerBnd = Region[13];

  MovingBand_PhysicalNb = Region[99];
  MB = MovingBand2D[ MovingBand_PhysicalNb, StatorBndMB, RotorBndMB, 1 ];
  Rotor_Moving = Region[{{RotorIron, RotorAirgap, RotorBndMB}}];

  Domain_Iron = Region[{{RotorIron, StatorIron}}];
  Domain_Air = Region[{{RotorAirgap, StatorAirgap, MovingBand_PhysicalNb, CoilPos, CoilNeg}}];
  Domain_Mag = Region[{{Domain_Iron, Domain_Air}}];
}}

Function {{
  BH_B2 = List[{{{b2_list_str}}}];
  BH_Nu = List[{{{nu_list_str}}}];
  nu_iron[] = InterpolationLinear[SquNorm[$1]]{{BH_B2(), BH_Nu()}};
  dnudb2_iron[] = dInterpolationLinear[SquNorm[$1]]{{BH_B2(), BH_Nu()}};
  h_iron[] = nu_iron[$1] * $1;
  dhdb_iron[] = TensorDiag[1., 1., 1.] * nu_iron[$1] + 2. * dnudb2_iron[$1] * SquDyadicProduct[$1];

  nu[Domain_Air] = {nu0:.10e};
  nu[Domain_Iron] = nu_iron[$1];
  dhdb[Domain_Iron] = dhdb_iron[$1];
  h_nl[Domain_Iron] = h_iron[$1];

  Jz[CoilPos] = Vector[0., 0., {j_source_a_m2:.6e}];
  Jz[CoilNeg] = Vector[0., 0., {-j_source_a_m2:.6e}];
}}

Jacobian {{
  {{ Name Vol; Case {{ {{ Region All; Jacobian Sur; }} }} }}
}}

Integration {{
  {{ Name Int_Mag; Case {{ {{ Type Gauss; Case {{ {{ GeoElement Triangle; NumberOfPoints 3; }} }} }} }} }}
}}

Constraint {{
  {{ Name Mag_Dirichlet; Type Assign;
    Case {{
      {{ Region OuterBnd; Value 0.; }}
      {{ Region InnerBnd; Value 0.; }}
    }}
  }}
}}

FunctionSpace {{
  {{ Name Hcurl_a; Type Form1P;
    BasisFunction {{
      {{ Name se; NameOfCoef ae; Function BF_PerpendicularEdge; Support Domain_Mag; Entity NodesOf[ All ]; }}
    }}
    Constraint {{
      {{ NameOfCoef ae; EntityType NodesOf; NameOfConstraint Mag_Dirichlet; }}
    }}
  }}
}}

Formulation {{
  {{ Name MagSta_nl; Type FemEquation;
    Quantity {{
      {{ Name a; Type Local; NameOfSpace Hcurl_a; }}
    }}
    Equation {{
      Galerkin {{ [ nu[] * Dof{{d a}}, {{d a}} ]; In Domain_Air; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ JacNL [ dhdb[{{d a}}] * Dof{{d a}}, {{d a}} ]; In Domain_Iron; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ h_nl[{{d a}}], {{d a}} ]; In Domain_Iron; Jacobian Vol; Integration Int_Mag; }}
      Galerkin {{ [ -Jz[], {{a}} ]; In Region[{{CoilPos, CoilNeg}}]; Jacobian Vol; Integration Int_Mag; }}
    }}
  }}
}}

Resolution {{
  {{ Name MagSta_nl;
    System {{
      {{ Name A; NameOfFormulation MagSta_nl; }}
    }}
    Operation {{
      InitMovingBand2D[MB];
      MeshMovingBand2D[MB];
      IterativeLoop[25, 1e-7, 1.0] {{ GenerateJac[A]; SolveJac[A]; }}
      For k In {{1:{n_steps}}}
        ChangeOfCoordinates[NodesOf[Rotor_Moving], Rotate[XYZ[], 0, 0, {step_rad:.12f}]];
        MeshMovingBand2D[MB];
        IterativeLoop[25, 1e-7, 1.0] {{ GenerateJac[A]; SolveJac[A]; }}
      EndFor
    }}
  }}
}}
"""
    pro_path.write_text(pro_text, encoding="utf-8")

    t1 = time.perf_counter()
    proc = subprocess.run(
        ["getdp", str(pro_path), "-msh", str(msh_path), "-solve", "MagSta_nl", "-v", "3"],
        cwd=work,
        capture_output=True,
        text=True,
        check=False,
    )
    solve_time = time.perf_counter() - t1

    log = proc.stdout + "\n" + proc.stderr
    # Parse convergence lines emitted by GetDP IterativeLoop at -v 3
    res_matches = re.findall(
        r"IterativeLoop\s+converged\s+\((\d+)\s+iterations?,\s+residual\s+([0-9.eE+-]+)\)",
        log,
        flags=re.IGNORECASE,
    )
    if res_matches:
        niters = max(int(m[0]) for m in res_matches)
        final_res = max(float(m[1]) for m in res_matches)
    else:
        niters = 1
        final_res = 1.0

    passed = (
        proc.returncode == 0
        and min_sicn >= 0.45
        and final_res < 1e-6
        and n_elems > 100
    )
    return FeaSmokeResult(
        mesh_elements=n_elems,
        min_sicn=min_sicn,
        newton_iterations=niters,
        final_residual=final_res,
        moving_band_steps=n_steps,
        mesh_time_s=mesh_time,
        solve_time_s=solve_time,
        passed=passed,
    )


def run_pymoo_nsga2_smoke_test(
    pop_size: int = 24,
    n_gen: int = 15,
    seed: int = 42,
) -> ParetoSmokeResult:
    """Run synthetic constrained 2-objective pymoo NSGA-II smoke test (non-motor)."""
    try:
        from pymoo.algorithms.moo.nsga2 import NSGA2
        from pymoo.core.problem import ElementwiseProblem
        from pymoo.optimize import minimize
    except ImportError as exc:
        raise ImportError(
            "pymoo is required for the Pareto NSGA-II smoke test. "
            "Install optional extra: pip install -e '.[opt]' (or '.[all]')."
        ) from exc

    class _SyntheticProblem(ElementwiseProblem):
        def __init__(self) -> None:
            super().__init__(
                n_var=4,
                n_obj=2,
                n_ieq_constr=1,
                xl=np.array([0.0, 0.0, 0.0, 0.0]),
                xu=np.array([1.0, 1.0, 1.0, 1.0]),
            )

        def _evaluate(self, x: np.ndarray, out: dict, *args: object, **kwargs: object) -> None:
            f1 = float(x[0] ** 2 + x[1] ** 2)
            f2 = float((x[0] - 1.0) ** 2 + x[2] ** 2 + 0.5 * (x[3] ** 2))
            g1 = float(0.4 - (x[0] + x[1]))  # Require x0 + x1 >= 0.4
            out["F"] = [f1, f2]
            out["G"] = [g1]

    t0 = time.perf_counter()
    res = minimize(
        _SyntheticProblem(),
        NSGA2(pop_size=pop_size),
        ("n_gen", n_gen),
        seed=seed,
        verbose=False,
    )
    elapsed = time.perf_counter() - t0

    f_mat = np.atleast_2d(res.F)
    g_mat = np.atleast_2d(res.G)
    feas = np.all(g_mat <= 1e-8, axis=1)
    feas_frac = float(np.mean(feas))
    pareto_count = int(np.sum(feas)) if f_mat.size > 0 else 0
    finite_ok = bool(np.all(np.isfinite(f_mat)))
    passed = finite_ok and pareto_count >= 5 and feas_frac > 0.5

    return ParetoSmokeResult(
        pareto_count=pareto_count,
        runtime_s=elapsed,
        feasible_fraction=feas_frac,
        passed=passed,
    )
