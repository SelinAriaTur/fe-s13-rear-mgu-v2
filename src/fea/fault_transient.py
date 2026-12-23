"""Deterministic SI dynamic short-circuit transient ODE solvers (CASE-04/05/07, DEC-019)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Literal

import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import brentq


@dataclass(frozen=True)
class AscBrakingCurveResult:
    """Steady-state ASC braking torque vs. speed envelope (low-speed peak torque)."""

    t_brake_peak_nm: float
    speed_at_peak_brake_rpm: float
    i_ch_max_pk_a: float
    speeds_rpm: tuple[float, ...]
    torques_nm: tuple[float, ...]


@dataclass(frozen=True)
class ShortCircuitTransientResult:
    """Dynamic 3-phase symmetrical ASC transient current, torque, and I^2*t peak summary."""

    i_d_min_pk_a: float
    i_q_at_id_min_pk_a: float
    i_phase_pk_a: float
    i_ch_steady_pk_a: float
    t_sc_pk_nm: float
    i2t_a2_s: float
    t_peak_current_s: float
    t_eval_s: tuple[float, ...]


@dataclass(frozen=True)
class LineToLineScResult:
    """Asymmetrical 2-phase L-L short-circuit inception-angle sweep summary (CASE-05)."""

    worst_inception_angle_elec_deg: float
    i_sc_pk_a: float
    i_d_min_pk_a: float
    t_sc_pk_nm: float
    i2t_a2_s: float


@dataclass(frozen=True)
class SixPhaseScResult:
    """Asymmetric 6-phase single-channel 3-phase SC transient summary (CASE-07)."""

    channel2_mode: str
    i_phase_pk_a: float
    i_d1_min_pk_a: float
    t_sc_pk_nm: float
    v_ll_healthy_pk_v: float
    i2t_a2_s: float
    v_ll_healthy_induced_pk_v: float = 0.0
    channel2_voltage_saturated: bool = False
    channel2_diode_rectifying: bool = False


def _invert_flux_map(
    psi_d_target: float,
    psi_q_target: float,
    flux_map_fn: Callable[[float, float], tuple[float, float]],
    i_guess: np.ndarray,
    max_iters: int = 30,
    tol_wb: float = 1e-7,
) -> np.ndarray:
    """Invert (psi_d, psi_q) = flux_map_fn(i_d, i_q) using backtracking damped Newton-Raphson."""
    i_vec = i_guess.astype(float, copy=True)
    for _ in range(max_iters):
        pd, pq = flux_map_fn(float(i_vec[0]), float(i_vec[1]))
        res = np.array([psi_d_target - pd, psi_q_target - pq], dtype=float)
        err = float(np.max(np.abs(res)))
        if err < tol_wb:
            return i_vec
        di = max(0.5, 1e-4 * float(np.max(np.abs(i_vec))))
        pd_d, pq_d = flux_map_fn(float(i_vec[0] + di), float(i_vec[1]))
        pd_q, pq_q = flux_map_fn(float(i_vec[0]), float(i_vec[1] + di))
        jac = np.array(
            [
                [(pd_d - pd) / di, (pd_q - pd) / di],
                [(pq_d - pq) / di, (pq_q - pq) / di],
            ],
            dtype=float,
        )
        step = np.linalg.solve(jac, res)
        accepted = False
        for alpha in (1.0, 0.5, 0.25, 0.125, 0.0625):
            cand = i_vec + alpha * step
            cpd, cpq = flux_map_fn(float(cand[0]), float(cand[1]))
            cand_err = max(abs(psi_d_target - cpd), abs(psi_q_target - cpq))
            if cand_err < err:
                i_vec = cand
                accepted = True
                break
        if not accepted:
            i_vec = i_vec + 0.0625 * step
    pd_end, pq_end = flux_map_fn(float(i_vec[0]), float(i_vec[1]))
    final_err = max(abs(psi_d_target - pd_end), abs(psi_q_target - pq_end))
    if final_err > max(100.0 * tol_wb, 1e-4):
        raise RuntimeError(f"Flux-map inversion did not converge (residual={final_err:.3e} Wb).")
    return i_vec


def _build_ode_time_grid(
    omega_e: float,
    duration_s: float,
    n_output_points: int,
    min_points_per_elec_cycle: int = 36,
    max_output_points: int = 25001,
) -> tuple[np.ndarray, float]:
    """Build anti-aliased time grid and ODE max_step resolving high-frequency electrical cycles."""
    f_e = max(omega_e / (2.0 * math.pi), 1.0)
    n_pts = max(
        n_output_points,
        min(max_output_points, int(math.ceil(f_e * duration_s * min_points_per_elec_cycle)) + 1),
    )
    max_step = min(duration_s / 100.0, 1.0 / (min_points_per_elec_cycle * f_e))
    return np.linspace(0.0, duration_s, n_pts), max_step


def _worst_phase_dq_i2t(
    t_arr: np.ndarray,
    id_arr: np.ndarray,
    iq_arr: np.ndarray,
    omega_e: float,
    n_angles: int = 12,
) -> float:
    """Compute worst-case stationary phase I^2*t across electrical inception angles."""
    i2t_worst = 0.0
    for k in range(n_angles):
        theta_arr = (2.0 * math.pi * k / n_angles) + omega_e * t_arr
        ia = id_arr * np.cos(theta_arr) - iq_arr * np.sin(theta_arr)
        val = float(np.trapezoid(ia**2, t_arr))
        if val > i2t_worst:
            i2t_worst = val
    return i2t_worst


def solve_3phase_asc_transient(
    pole_pairs: int,
    speed_rpm: float,
    r_phase_ohm: float,
    l_d_total_h: float,
    l_q_total_h: float,
    psi_f_wb: float,
    i_d0_pk_a: float = 0.0,
    i_q0_pk_a: float = 0.0,
    duration_s: float = 0.05,
    num_phases: Literal[3, 6] = 3,
    flux_map_fn: Callable[[float, float], tuple[float, float]] | None = None,
    n_output_points: int = 400,
    subtransient_ld_scale: float = 1.0,
    tau_d_subtransient_s: float = 0.005,
) -> ShortCircuitTransientResult:
    """Integrate 3-phase symmetrical ASC transient ODE via Radau (hot or cold R_s/psi_f).

    Note: for ``num_phases == 6``, pass per-phase synchronous ``l_d_total_h`` / ``l_q_total_h``
    inclusive of mutual coupling ``M_d12`` between the two 3-phase sets. ``subtransient_ld_scale < 1``
    models a decaying rotor damper / metallic-sleeve subtransient shielding state (``L_d'' -> L_d``
    over ``tau_d_subtransient_s``) while preserving steady-state ``I_ch = psi_f / L_d``.
    """
    if pole_pairs < 1 or speed_rpm <= 0.0 or r_phase_ohm <= 0.0 or duration_s <= 0.0:
        raise ValueError("pole_pairs >= 1 and positive speed, resistance, and duration required.")
    if l_d_total_h <= 0.0 or l_q_total_h <= 0.0 or psi_f_wb <= 0.0 or num_phases not in (3, 6):
        raise ValueError("Positive inductances, psi_f_wb, and num_phases in (3, 6) required.")
    if not (0.2 <= subtransient_ld_scale <= 1.0) or tau_d_subtransient_s <= 0.0:
        raise ValueError("subtransient_ld_scale must be in [0.2, 1.0] and tau_d_subtransient_s > 0.")

    omega_e = pole_pairs * speed_rpm * 2.0 * math.pi / 60.0
    sigma_d = subtransient_ld_scale
    has_damper = sigma_d < 1.0 - 1e-9
    tau_d0 = tau_d_subtransient_s / sigma_d

    if flux_map_fn is None:
        psi_d0 = psi_f_wb + l_d_total_h * i_d0_pk_a
        psi_q0 = l_q_total_h * i_q0_pk_a
        z_d0 = (1.0 - sigma_d) * l_d_total_h * i_d0_pk_a
    else:
        psi_d0, psi_q0 = flux_map_fn(i_d0_pk_a, i_q0_pk_a)
        z_d0 = (1.0 - sigma_d) * (psi_d0 - psi_f_wb)

    y0 = (
        np.array([psi_d0, psi_q0, z_d0], dtype=float)
        if has_damper
        else np.array([psi_d0, psi_q0], dtype=float)
    )
    last_i = np.array([i_d0_pk_a, i_q0_pk_a], dtype=float)

    def _currents_from_state(state: np.ndarray) -> tuple[float, float, float]:
        nonlocal last_i
        psi_d = float(state[0])
        psi_q = float(state[1])
        if not has_damper:
            if flux_map_fn is None:
                id_a = (psi_d - psi_f_wb) / l_d_total_h
                iq_a = psi_q / l_q_total_h
                return id_a, iq_a, 0.0
            sol_i = _invert_flux_map(psi_d, psi_q, flux_map_fn, last_i)
            last_i = sol_i
            return float(sol_i[0]), float(sol_i[1]), 0.0

        z_d = float(state[2])
        if flux_map_fn is None:
            id_a = (psi_d - psi_f_wb - z_d) / (sigma_d * l_d_total_h)
            iq_a = psi_q / l_q_total_h
            return id_a, iq_a, (1.0 - sigma_d) * l_d_total_h * id_a

        # Map psi_d = psi_f + sigma_d * (psi_d_map - psi_f) + z_d back to target psi_d_map
        psi_d_map_target = psi_f_wb + (psi_d - psi_f_wb - z_d) / sigma_d
        sol_i = _invert_flux_map(psi_d_map_target, psi_q, flux_map_fn, last_i)
        last_i = sol_i
        z_eq = (1.0 - sigma_d) * (psi_d_map_target - psi_f_wb)
        return float(sol_i[0]), float(sol_i[1]), z_eq

    def _rhs(_t: float, state: np.ndarray) -> np.ndarray:
        id_a, iq_a, z_eq = _currents_from_state(state)
        dpsi_d = -r_phase_ohm * id_a + omega_e * float(state[1])
        dpsi_q = -r_phase_ohm * iq_a - omega_e * float(state[0])
        if not has_damper:
            return np.array([dpsi_d, dpsi_q], dtype=float)
        dz_d = -(float(state[2]) - z_eq) / tau_d0
        return np.array([dpsi_d, dpsi_q, dz_d], dtype=float)

    t_eval, max_step = _build_ode_time_grid(omega_e, duration_s, n_output_points)
    sol = solve_ivp(
        _rhs, (0.0, duration_s), y0, method="Radau", t_eval=t_eval, max_step=max_step, rtol=1e-6, atol=1e-8
    )
    if not sol.success:
        raise RuntimeError(f"3-phase ASC ODE failed: {sol.message}")

    id_hist = np.empty(len(sol.t), dtype=float)
    iq_hist = np.empty(len(sol.t), dtype=float)
    te_hist = np.empty(len(sol.t), dtype=float)
    last_i = np.array([i_d0_pk_a, i_q0_pk_a], dtype=float)
    for k in range(len(sol.t)):
        state_k = sol.y[:, k]
        id_k, iq_k, _ = _currents_from_state(state_k)
        id_hist[k] = id_k
        iq_hist[k] = iq_k
        te_hist[k] = 0.5 * num_phases * pole_pairs * (float(state_k[0]) * iq_k - float(state_k[1]) * id_k)

    i_mag = np.hypot(id_hist, iq_hist)
    idx_pk = int(np.argmax(i_mag))
    idx_id_min = int(np.argmin(id_hist))
    idx_te_pk = int(np.argmax(np.abs(te_hist)))
    i2t = _worst_phase_dq_i2t(sol.t, id_hist, iq_hist, omega_e)
    i_ch_steady = float(math.hypot(id_hist[-1], iq_hist[-1]))

    return ShortCircuitTransientResult(
        i_d_min_pk_a=float(id_hist[idx_id_min]),
        i_q_at_id_min_pk_a=float(iq_hist[idx_id_min]),
        i_phase_pk_a=float(i_mag[idx_pk]),
        i_ch_steady_pk_a=i_ch_steady,
        t_sc_pk_nm=float(te_hist[idx_te_pk]),
        i2t_a2_s=i2t,
        t_peak_current_s=float(sol.t[idx_pk]),
        t_eval_s=tuple(float(t) for t in sol.t),
    )


def solve_2phase_ll_sc_transient(
    pole_pairs: int,
    speed_rpm: float,
    r_phase_ohm: float,
    l_d_total_h: float,
    l_q_total_h: float,
    psi_f_wb: float,
    duration_s: float = 0.04,
    n_inception_angles: int = 12,
    n_output_points: int = 350,
    i_d0_pk_a: float = 0.0,
    i_q0_pk_a: float = 0.0,
    flux_map_fn: Callable[[float, float], tuple[float, float]] | None = None,
    winding_connection: Literal["star_isolated", "star_grounded", "delta"] = "star_isolated",
    num_phases: Literal[3, 6] = 3,
) -> LineToLineScResult:
    """Sweep inception angles for asymmetrical 2-phase L-L short-circuit transient (CASE-05)."""
    if pole_pairs < 1 or speed_rpm <= 0.0 or r_phase_ohm <= 0.0 or duration_s <= 0.0:
        raise ValueError("Invalid pole_pairs, speed_rpm, r_phase_ohm, or duration_s.")
    if (
        l_d_total_h <= 0.0
        or l_q_total_h <= 0.0
        or psi_f_wb <= 0.0
        or n_inception_angles < 1
        or num_phases not in (3, 6)
    ):
        raise ValueError("Positive inductances, psi_f_wb, num_phases in (3, 6), and n_inception_angles >= 1 required.")
    if winding_connection not in ("star_isolated", "star_grounded", "delta"):
        raise ValueError(f"Unsupported winding_connection: {winding_connection!r}")

    omega_e = pole_pairs * speed_rpm * 2.0 * math.pi / 60.0
    t_eval, max_step = _build_ode_time_grid(omega_e, duration_s, n_output_points)
    is_delta = winding_connection == "delta"
    # 2-phase L-L SC faults only a single 3-phase winding set even in a dual-3-phase machine
    torque_scale = 1.5 * pole_pairs

    best_i_pk = -1.0
    best_angle_deg = 0.0
    best_id_min = float("inf")
    best_te_pk = 0.0
    best_i2t = 0.0

    # Star L-L shorts two phases in series (psi_ab = sqrt(3)*psi_park, R_loop = 2*R_s);
    # Delta L-L shorts branch a in parallel with series (b+c): R_loop = R_s || 2*R_s = (2/3)*R_s for terminal line I_sc.
    flux_scale = 1.0 if is_delta else math.sqrt(3.0)
    park_proj = (2.0 / 3.0) if is_delta else (2.0 / math.sqrt(3.0))
    r_loop = ((2.0 / 3.0) * r_phase_ohm) if is_delta else (2.0 * r_phase_ohm)

    def _psi_ab_nonlinear(i_sc_val: float, phi_val: float) -> tuple[float, float, float]:
        assert flux_map_fn is not None
        id_v = park_proj * i_sc_val * math.cos(phi_val)
        iq_v = -park_proj * i_sc_val * math.sin(phi_val)
        pd_v, pq_v = flux_map_fn(id_v, iq_v)
        psi_ab_v = flux_scale * (pd_v * math.cos(phi_val) - pq_v * math.sin(phi_val))
        return psi_ab_v, pd_v, pq_v

    def _invert_isc_from_psi_ab(psi_ab_val: float, phi_val: float, i_guess_v: float) -> float:
        if flux_map_fn is None:
            l_ab = flux_scale * park_proj * (
                l_d_total_h * (math.cos(phi_val) ** 2) + l_q_total_h * (math.sin(phi_val) ** 2)
            )
            psi_fab = flux_scale * psi_f_wb * math.cos(phi_val)
            return (psi_ab_val - psi_fab) / l_ab

        def _f_res(i_sc_v: float) -> float:
            return _psi_ab_nonlinear(i_sc_v, phi_val)[0] - psi_ab_val

        span = max(500.0, 2.0 * abs(i_guess_v) + 2000.0)
        lo, hi = i_guess_v - span, i_guess_v + span
        f_lo, f_hi = _f_res(lo), _f_res(hi)
        for _ in range(10):
            if f_lo * f_hi <= 0.0:
                break
            span *= 2.0
            lo, hi = i_guess_v - span, i_guess_v + span
            f_lo, f_hi = _f_res(lo), _f_res(hi)
        return float(brentq(_f_res, lo, hi, xtol=1e-4, rtol=1e-7))

    for k in range(n_inception_angles):
        theta0 = math.pi * k / n_inception_angles
        phi0 = theta0 if is_delta else (theta0 + math.pi / 6.0)
        if flux_map_fn is None:
            psi_d0 = psi_f_wb + l_d_total_h * i_d0_pk_a
            psi_q0 = l_q_total_h * i_q0_pk_a
        else:
            psi_d0, psi_q0 = flux_map_fn(i_d0_pk_a, i_q0_pk_a)
        psi_ab0 = flux_scale * (psi_d0 * math.cos(phi0) - psi_q0 * math.sin(phi0))

        last_isc = [0.0]

        def _rhs(t: float, y: np.ndarray, _phi0: float = phi0) -> np.ndarray:
            phi = _phi0 + omega_e * t
            i_sc = _invert_isc_from_psi_ab(float(y[0]), phi, last_isc[0])
            last_isc[0] = i_sc
            return np.array([-r_loop * i_sc], dtype=float)

        sol = solve_ivp(
            _rhs, (0.0, duration_s), np.array([psi_ab0]), method="Radau", t_eval=t_eval, max_step=max_step, rtol=1e-6, atol=1e-8
        )
        if not sol.success:
            raise RuntimeError(f"2-phase L-L SC ODE failed at theta0={theta0:.3f}: {sol.message}")

        phi_arr = phi0 + omega_e * sol.t
        if flux_map_fn is None:
            l_ab_arr = flux_scale * park_proj * (
                l_d_total_h * (np.cos(phi_arr) ** 2) + l_q_total_h * (np.sin(phi_arr) ** 2)
            )
            psi_fab_arr = flux_scale * psi_f_wb * np.cos(phi_arr)
            i_sc_arr = (sol.y[0, :] - psi_fab_arr) / l_ab_arr
            id_arr = park_proj * i_sc_arr * np.cos(phi_arr)
            iq_arr = -park_proj * i_sc_arr * np.sin(phi_arr)
            te_arr = torque_scale * (psi_f_wb * iq_arr + (l_d_total_h - l_q_total_h) * id_arr * iq_arr)
        else:
            i_sc_arr = np.empty(len(sol.t), dtype=float)
            id_arr = np.empty(len(sol.t), dtype=float)
            iq_arr = np.empty(len(sol.t), dtype=float)
            te_arr = np.empty(len(sol.t), dtype=float)
            guess = 0.0
            for idx_t in range(len(sol.t)):
                phi_v = float(phi_arr[idx_t])
                isc_v = _invert_isc_from_psi_ab(float(sol.y[0, idx_t]), phi_v, guess)
                guess = isc_v
                i_sc_arr[idx_t] = isc_v
                id_v = park_proj * isc_v * math.cos(phi_v)
                iq_v = -park_proj * isc_v * math.sin(phi_v)
                id_arr[idx_t] = id_v
                iq_arr[idx_t] = iq_v
                pd_v, pq_v = flux_map_fn(id_v, iq_v)
                te_arr[idx_t] = torque_scale * (pd_v * iq_v - pq_v * id_v)

        i_pk = float(np.max(np.abs(i_sc_arr)))
        if i_pk > best_i_pk:
            best_i_pk = i_pk
            best_angle_deg = math.degrees(theta0)
        best_id_min = min(best_id_min, float(np.min(id_arr)))
        te_k = float(te_arr[int(np.argmax(np.abs(te_arr)))])
        if abs(te_k) > abs(best_te_pk):
            best_te_pk = te_k
        best_i2t = max(best_i2t, float(np.trapezoid(i_sc_arr**2, sol.t)))

    return LineToLineScResult(
        worst_inception_angle_elec_deg=best_angle_deg,
        i_sc_pk_a=best_i_pk,
        i_d_min_pk_a=best_id_min,
        t_sc_pk_nm=best_te_pk,
        i2t_a2_s=best_i2t,
    )


def solve_6phase_single_channel_sc_transient(
    pole_pairs: int,
    speed_rpm: float,
    r_phase_ohm: float,
    l_d1_h: float,
    l_q1_h: float,
    m_d12_h: float,
    m_q12_h: float,
    psi_f_per_set_wb: float,
    channel2_mode: Literal["open", "active_controlled"] = "open",
    i_d2_pk_a: float = 0.0,
    i_q2_pk_a: float = 0.0,
    l_d2_h: float | None = None,
    l_q2_h: float | None = None,
    i_d1_0_pk_a: float = 0.0,
    i_q1_0_pk_a: float = 0.0,
    duration_s: float = 0.05,
    n_output_points: int = 350,
    flux_map_ch1_fn: Callable[[float, float], tuple[float, float]] | None = None,
    v_ll_healthy_limit_pk_v: float | None = None,
    v_dc_clamp_v: float | None = None,
) -> SixPhaseScResult:
    """Integrate asymmetric 6-phase single-channel 3-phase SC with mutual coupling (CASE-07)."""
    if pole_pairs < 1 or speed_rpm <= 0.0 or r_phase_ohm <= 0.0 or duration_s <= 0.0:
        raise ValueError("Invalid pole_pairs, speed_rpm, r_phase_ohm, or duration_s.")
    if l_d1_h <= 0.0 or l_q1_h <= 0.0 or psi_f_per_set_wb <= 0.0:
        raise ValueError("Positive l_d1_h, l_q1_h, and psi_f_per_set_wb required.")
    if channel2_mode not in ("open", "active_controlled"):
        raise ValueError(f"Unsupported channel2_mode: {channel2_mode!r}")

    ld2 = l_d1_h if l_d2_h is None else l_d2_h
    lq2 = l_q1_h if l_q2_h is None else l_q2_h
    id2_const = 0.0 if channel2_mode == "open" else i_d2_pk_a
    iq2_const = 0.0 if channel2_mode == "open" else i_q2_pk_a
    omega_e = pole_pairs * speed_rpm * 2.0 * math.pi / 60.0

    if flux_map_ch1_fn is None:
        psi1_0 = np.array(
            [
                psi_f_per_set_wb + l_d1_h * i_d1_0_pk_a + m_d12_h * id2_const,
                l_q1_h * i_q1_0_pk_a + m_q12_h * iq2_const,
            ],
            dtype=float,
        )
    else:
        pd1_0, pq1_0 = flux_map_ch1_fn(i_d1_0_pk_a, i_q1_0_pk_a)
        psi1_0 = np.array([pd1_0 + m_d12_h * id2_const, pq1_0 + m_q12_h * iq2_const], dtype=float)

    last_i1 = np.array([i_d1_0_pk_a, i_q1_0_pk_a], dtype=float)

    def _i1_from_psi1(psi1: np.ndarray) -> tuple[float, float]:
        nonlocal last_i1
        if flux_map_ch1_fn is None:
            return (
                (float(psi1[0]) - psi_f_per_set_wb - m_d12_h * id2_const) / l_d1_h,
                (float(psi1[1]) - m_q12_h * iq2_const) / l_q1_h,
            )
        sol_i1 = _invert_flux_map(
            float(psi1[0]) - m_d12_h * id2_const,
            float(psi1[1]) - m_q12_h * iq2_const,
            flux_map_ch1_fn,
            last_i1,
        )
        last_i1 = sol_i1
        return float(sol_i1[0]), float(sol_i1[1])

    def _rhs(_t: float, psi1: np.ndarray) -> np.ndarray:
        id1, iq1 = _i1_from_psi1(psi1)
        return np.array(
            [-r_phase_ohm * id1 + omega_e * float(psi1[1]), -r_phase_ohm * iq1 - omega_e * float(psi1[0])],
            dtype=float,
        )

    t_eval, max_step = _build_ode_time_grid(omega_e, duration_s, n_output_points)
    sol = solve_ivp(
        _rhs, (0.0, duration_s), psi1_0, method="Radau", t_eval=t_eval, max_step=max_step, rtol=1e-6, atol=1e-8
    )
    if not sol.success:
        raise RuntimeError(f"6-phase single-channel SC ODE failed: {sol.message}")

    id1_arr = np.empty(len(sol.t), dtype=float)
    iq1_arr = np.empty(len(sol.t), dtype=float)
    last_i1 = np.array([i_d1_0_pk_a, i_q1_0_pk_a], dtype=float)
    for idx_t in range(len(sol.t)):
        id1_k, iq1_k = _i1_from_psi1(sol.y[:, idx_t])
        id1_arr[idx_t] = id1_k
        iq1_arr[idx_t] = iq1_k

    psi_d2_arr = psi_f_per_set_wb + ld2 * id2_const + m_d12_h * id1_arr
    psi_q2_arr = lq2 * iq2_const + m_q12_h * iq1_arr

    te_set1 = 1.5 * pole_pairs * (sol.y[0, :] * iq1_arr - sol.y[1, :] * id1_arr)
    te_set2 = 1.5 * pole_pairs * (psi_d2_arr * iq2_const - psi_q2_arr * id2_const)
    te_total = te_set1 + te_set2

    i_mag = np.hypot(id1_arr, iq1_arr)
    dpsi_d1_arr = -r_phase_ohm * id1_arr + omega_e * sol.y[1, :]
    dpsi_q1_arr = -r_phase_ohm * iq1_arr - omega_e * sol.y[0, :]
    if flux_map_ch1_fn is None:
        did1_dt = dpsi_d1_arr / l_d1_h
        diq1_dt = dpsi_q1_arr / l_q1_h
    else:
        did1_dt = np.empty(len(sol.t), dtype=float)
        diq1_dt = np.empty(len(sol.t), dtype=float)
        for idx_t in range(len(sol.t)):
            id1_k = float(id1_arr[idx_t])
            iq1_k = float(iq1_arr[idx_t])
            di = max(0.5, 1e-4 * max(abs(id1_k), abs(iq1_k)))
            pd0, pq0 = flux_map_ch1_fn(id1_k, iq1_k)
            pd_d, pq_d = flux_map_ch1_fn(id1_k + di, iq1_k)
            pd_q, pq_q = flux_map_ch1_fn(id1_k, iq1_k + di)
            jac = np.array(
                [
                    [(pd_d - pd0) / di, (pd_q - pd0) / di],
                    [(pq_d - pq0) / di, (pq_q - pq0) / di],
                ],
                dtype=float,
            )
            did1_dt[idx_t], diq1_dt[idx_t] = np.linalg.solve(
                jac, np.array([dpsi_d1_arr[idx_t], dpsi_q1_arr[idx_t]], dtype=float)
            )
    vd2 = r_phase_ohm * id2_const + m_d12_h * did1_dt - omega_e * (lq2 * iq2_const + m_q12_h * iq1_arr)
    vq2 = r_phase_ohm * iq2_const + m_q12_h * diq1_dt + omega_e * (
        psi_f_per_set_wb + ld2 * id2_const + m_d12_h * id1_arr
    )
    v_ll_healthy_induced_pk = float(math.sqrt(3.0) * np.max(np.hypot(vd2, vq2)))
    v_ll_healthy_pk = v_ll_healthy_induced_pk if channel2_mode == "open" else 0.0
    ch2_sat = (
        v_ll_healthy_limit_pk_v is not None and v_ll_healthy_induced_pk > v_ll_healthy_limit_pk_v
    )
    ch2_rect = (
        channel2_mode == "open"
        and v_dc_clamp_v is not None
        and v_ll_healthy_induced_pk > v_dc_clamp_v
    )

    i2t = _worst_phase_dq_i2t(sol.t, id1_arr, iq1_arr, omega_e)
    return SixPhaseScResult(
        channel2_mode=channel2_mode,
        i_phase_pk_a=float(np.max(i_mag)),
        i_d1_min_pk_a=float(np.min(id1_arr)),
        t_sc_pk_nm=float(te_total[int(np.argmax(np.abs(te_total)))]),
        v_ll_healthy_pk_v=v_ll_healthy_pk,
        i2t_a2_s=i2t,
        v_ll_healthy_induced_pk_v=v_ll_healthy_induced_pk,
        channel2_voltage_saturated=ch2_sat,
        channel2_diode_rectifying=ch2_rect,
    )


def evaluate_asc_braking_speed_curve(
    pole_pairs: int,
    r_phase_ohm: float,
    l_d_total_h: float,
    l_q_total_h: float,
    psi_f_wb: float,
    n_max_rpm: float,
    num_phases: Literal[3, 6] = 3,
    n_points: int = 100,
) -> AscBrakingCurveResult:
    """Sweep steady-state ASC braking torque vs. speed (captures low-speed braking peak)."""
    if pole_pairs < 1 or r_phase_ohm <= 0.0 or l_d_total_h <= 0.0 or l_q_total_h <= 0.0 or psi_f_wb <= 0.0:
        raise ValueError("Invalid pole_pairs, resistance, inductance, or psi_f_wb.")
    if n_max_rpm <= 0.0 or num_phases not in (3, 6) or n_points < 2:
        raise ValueError("Invalid n_max_rpm, num_phases, or n_points.")

    base_speeds = np.geomspace(1.0, n_max_rpm, n_points)
    n_crit_rpm = (r_phase_ohm / math.sqrt(l_d_total_h * l_q_total_h)) * 60.0 / (2.0 * math.pi * pole_pairs)
    if 0.1 <= n_crit_rpm <= n_max_rpm and n_points >= 20:
        lo = max(0.1, 0.4 * n_crit_rpm)
        hi = min(n_max_rpm, 2.5 * n_crit_rpm)
        crit_band = np.geomspace(lo, hi, 21)
        speeds = np.unique(np.concatenate([base_speeds, crit_band, [n_crit_rpm]]))
    else:
        speeds = base_speeds
    torques = np.empty(len(speeds), dtype=float)
    i_mags = np.empty(len(speeds), dtype=float)
    for idx, n_rpm in enumerate(speeds):
        omega_e = pole_pairs * float(n_rpm) * 2.0 * math.pi / 60.0
        denom = r_phase_ohm**2 + (omega_e**2) * l_d_total_h * l_q_total_h
        id_ss = -(omega_e**2) * l_q_total_h * psi_f_wb / denom
        iq_ss = -(r_phase_ohm * omega_e * psi_f_wb) / denom
        psi_d = psi_f_wb + l_d_total_h * id_ss
        psi_q = l_q_total_h * iq_ss
        torques[idx] = 0.5 * num_phases * pole_pairs * (psi_d * iq_ss - psi_q * id_ss)
        i_mags[idx] = math.hypot(id_ss, iq_ss)

    idx_pk = int(np.argmax(np.abs(torques)))
    return AscBrakingCurveResult(
        t_brake_peak_nm=float(torques[idx_pk]),
        speed_at_peak_brake_rpm=float(speeds[idx_pk]),
        i_ch_max_pk_a=float(np.max(i_mags)),
        speeds_rpm=tuple(float(s) for s in speeds),
        torques_nm=tuple(float(t) for t in torques),
    )
