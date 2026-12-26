"""Deterministic SI mechanical, containment, rotordynamics, NVH, and windage helpers (DEC-016)."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Literal, Sequence

import numpy as np
from scipy.linalg import eig as scipy_eig
from scipy.optimize import brentq

from src.materials.material_defaults import AssumedProperty, assumed_constant


@dataclass(frozen=True)
class _OrthotropicLayer:
    """Plane-stress cylindrically orthotropic rotating thick-cylinder layer."""

    r_in: float
    r_out: float
    rho: float
    e_theta: float
    e_r: float
    nu_theta_r: float
    alpha_theta: float
    alpha_r: float

    def _stiffness(self) -> tuple[float, float, float, float, float, float]:
        nu_r_theta = self.nu_theta_r * (self.e_r / self.e_theta)
        denom = 1.0 - self.nu_theta_r * nu_r_theta
        if denom <= 0.0:
            raise ValueError("Invalid Poisson ratios: 1 - nu_theta_r * nu_r_theta must be > 0.")
        q_rr = self.e_r / denom
        q_tt = self.e_theta / denom
        q_rt = self.nu_theta_r * self.e_r / denom
        k = math.sqrt(self.e_theta / self.e_r)
        beta_r = q_rr * self.alpha_r + q_rt * self.alpha_theta
        beta_t = q_rt * self.alpha_r + q_tt * self.alpha_theta
        return q_rr, q_tt, q_rt, k, beta_r, beta_t

    def particular_u_and_sigma_r(
        self, r: float, omega_rad_s: float, delta_t_k: float
    ) -> tuple[float, float, float]:
        """Return particular (u_p, sigma_r_p, sigma_theta_p) at radius r."""
        q_rr, q_tt, q_rt, k, beta_r, beta_t = self._stiffness()
        gamma = (beta_r - beta_t) * delta_t_k / q_rr
        lam = self.rho * (omega_rad_s**2) / q_rr

        if abs(k - 1.0) < 1e-5:
            ln_r = math.log(r / self.r_in)
            u_t = 0.5 * gamma * r * ln_r
            du_t = 0.5 * gamma * (ln_r + 1.0)
        else:
            b_t = gamma / (1.0 - k**2)
            u_t = b_t * r
            du_t = b_t

        if abs(k - 3.0) < 1e-5:
            ln_r = math.log(r / self.r_in)
            u_w = -(lam / 6.0) * (r**3) * ln_r
            du_w = -(lam / 6.0) * (r**2) * (3.0 * ln_r + 1.0)
        else:
            b_w = -lam / (9.0 - k**2)
            u_w = b_w * (r**3)
            du_w = 3.0 * b_w * (r**2)

        u_p = u_t + u_w
        du_p = du_t + du_w
        sr_p = q_rr * du_p + q_rt * (u_p / r) - beta_r * delta_t_k
        st_p = q_rt * du_p + q_tt * (u_p / r) - beta_t * delta_t_k
        return u_p, sr_p, st_p

    def basis_coeffs(self, r: float) -> tuple[tuple[float, float], tuple[float, float], tuple[float, float]]:
        """Return (u_basis, sr_basis, st_basis) pairs for (C1*(r/r_in)^k, C2*(r/r_in)^-k)."""
        q_rr, q_tt, q_rt, k, _, _ = self._stiffness()
        xi = r / self.r_in
        xi_p = xi**k
        xi_m = xi ** (-k)
        # u(r) = C1 * xi^k + C2 * xi^-k => du/dr = C1*(k/r)*xi^k - C2*(k/r)*xi^-k
        sr_1 = (q_rr * k + q_rt) / r * xi_p
        sr_2 = (-q_rr * k + q_rt) / r * xi_m
        st_1 = (q_rt * k + q_tt) / r * xi_p
        st_2 = (-q_rt * k + q_tt) / r * xi_m
        return (xi_p, xi_m), (sr_1, sr_2), (st_1, st_2)

    def solve_free_boundary_stresses(
        self, p_in_pa: float, p_out_pa: float, omega_rad_s: float, delta_t_k: float, n_pts: int = 25
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Solve single-layer radial/hoop stresses for given boundary pressures."""
        (_, _), (sr_i1, sr_i2), _ = self.basis_coeffs(self.r_in)
        (_, _), (sr_o1, sr_o2), _ = self.basis_coeffs(self.r_out)
        _, sr_ip, _ = self.particular_u_and_sigma_r(self.r_in, omega_rad_s, delta_t_k)
        _, sr_op, _ = self.particular_u_and_sigma_r(self.r_out, omega_rad_s, delta_t_k)
        mat = np.array([[sr_i1, sr_i2], [sr_o1, sr_o2]], dtype=float)
        rhs = np.array([-p_in_pa - sr_ip, -p_out_pa - sr_op], dtype=float)
        c1, c2 = np.linalg.solve(mat, rhs)

        radii = np.linspace(self.r_in, self.r_out, n_pts)
        u_arr = np.empty(n_pts, dtype=float)
        sr_arr = np.empty(n_pts, dtype=float)
        st_arr = np.empty(n_pts, dtype=float)
        for idx, r in enumerate(radii):
            (u1, u2), (sr1, sr2), (st1, st2) = self.basis_coeffs(float(r))
            up, srp, stp = self.particular_u_and_sigma_r(float(r), omega_rad_s, delta_t_k)
            u_arr[idx] = c1 * u1 + c2 * u2 + up
            sr_arr[idx] = c1 * sr1 + c2 * sr2 + srp
            st_arr[idx] = c1 * st1 + c2 * st2 + stp
        return radii, u_arr, sr_arr, st_arr


@dataclass(frozen=True)
class _SegmentedMagnetLayer:
    """Plane-stress zero-hoop-stress (circumferentially segmented) rotating magnet layer."""

    r_in: float
    r_out: float
    rho: float
    e_r: float
    alpha_r: float

    def particular_u_and_sigma_r(
        self, r: float, omega_rad_s: float, delta_t_k: float
    ) -> tuple[float, float, float]:
        sr_p = -(1.0 / 3.0) * self.rho * (omega_rad_s**2) * (r**2)
        u_p = -(self.rho * (omega_rad_s**2) / (9.0 * self.e_r)) * (r**3) + self.alpha_r * delta_t_k * r
        return u_p, sr_p, 0.0

    def basis_coeffs(self, r: float) -> tuple[tuple[float, float], tuple[float, float], tuple[float, float]]:
        # Dimensionless coefficients (c1, c2): u = c1*r_in*ln(r/r_in) + c2*r_in; sr = c1*E_r*r_in/r
        u_1 = self.r_in * math.log(r / self.r_in)
        u_2 = self.r_in
        sr_1 = self.e_r * self.r_in / r
        sr_2 = 0.0
        return (u_1, u_2), (sr_1, sr_2), (0.0, 0.0)


@dataclass(frozen=True)
class CornerContainmentState:
    """Containment stress and contact pressure at one thermal/speed corner."""

    corner_name: str
    temp_c: float
    speed_rpm: float
    p_contact_pa: float
    sigma_hoop_max_pa: float
    sigma_hoop_min_pa: float
    sigma_radial_tensile_max_pa: float
    sigma_magnet_hoop_max_pa: float
    torque_friction_capacity_nm: float
    p_hub_magnet_pa: float = 0.0
    torque_hub_friction_capacity_nm: float = 0.0
    u_sleeve_out_m: float = 0.0
    hub_von_mises_max_pa: float = 0.0


@dataclass(frozen=True)
class Sleeve4CornerAudit:
    """4-corner orthotropic thick-cylinder CFRP/metallic sleeve containment audit."""

    corners: tuple[CornerContainmentState, ...]
    p_contact_min_pa: float
    p_contact_max_pa: float
    sigma_hoop_max_pa: float
    sigma_radial_tensile_max_pa: float
    hoop_safety_factor_achieved: float
    radial_safety_factor_achieved: float | None
    torque_friction_capacity_min_nm: float
    violations: tuple[str, ...]
    passed: bool
    p_hub_magnet_min_pa: float = 0.0
    u_sleeve_out_max_m: float = 0.0
    hub_von_mises_max_pa: float = 0.0

    @property
    def radial_sf_display(self) -> str:
        """Human-readable radial interlaminar SF (prints N/A (compressive) when <= tol)."""
        sf = self.radial_safety_factor_achieved
        if sf is None:
            return "N/A"
        if math.isinf(sf) and sf > 0.0:
            return "N/A (compressive)"
        return f"{sf:.2f}"


_RADIAL_TENSILE_TOL_PA = 1.0


@dataclass(frozen=True)
class RotorStructuralAudit:
    """IPM bridge (with Kt + bending + Goodman fatigue) or outer-rotor ring hoop audit."""

    mode: str
    sigma_overspeed_pa: float
    sigma_max_op_pa: float
    static_safety_factor: float
    fatigue_goodman_factor: float | None
    violations: tuple[str, ...]
    passed: bool
    radial_growth_overspeed_m: float = 0.0


@dataclass(frozen=True)
class ShaftRotordynamicsAudit:
    """Shaft torsion/combined fatigue, Timoshenko N_cr1, torsional mode, and bearing DN/L10h."""

    tau_torsion_sc_pa: float
    von_mises_combined_pa: float
    torsion_safety_factor: float
    n_cr1_rpm: float
    n_cr1_margin_ratio: float
    bearing_dm_n_mm_rpm: float
    unbalance_force_n: float
    bearing_l10h_hours: float
    bearing_loss_total_w: float
    violations: tuple[str, ...]
    passed: bool
    f_torsional_hz: float | None = None
    fatigue_goodman_sf: float | None = None
    torsional_crossings_rpm: dict[int, float] = field(default_factory=dict)
    torsional_info_notes: tuple[str, ...] = ()
    slot_ripple_crossing_rpm: float | None = None


@dataclass(frozen=True)
class AdhesiveJointAudit:
    """Rotor magnet adhesive shear/peel survival under T_sc_pk, delta-CTE, and Tg derating."""

    tau_sc_shear_pa: float
    tau_thermal_shear_pa: float
    tau_combined_pa: float
    tau_allowable_pa: float
    safety_factor: float
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class ShrinkFitAudit:
    """Dual-extreme shrink-fit contact pressure, slip torque, and yield audit."""

    p_contact_cold_pa: float
    p_contact_hot_pa: float
    sigma_vm_outer_max_pa: float
    sigma_vm_inner_max_pa: float
    slip_torque_min_nm: float
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class StatorNvhAudit:
    """Analytical stator/housing ring modal frequencies and Campbell crossing check."""

    mode_frequencies_hz: dict[int, float]
    flagged_crossings: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class AirgapClosureAudit:
    """Dynamic running mechanical air-gap stack-up and magnetic gap audit."""

    g_mech_nominal_m: float
    g_running_min_m: float
    g_magnetic_effective_m: float
    total_closure_m: float
    violations: tuple[str, ...]
    passed: bool
    net_static_clearance_m: float = 0.0
    dynamic_closure_only_m: float = 0.0
    dynamic_closure_pct_of_net_gap: float = 0.0


@dataclass(frozen=True)
class WindageLossResult:
    """Taylor-Couette air-gap + rotor end-disc windage loss breakdown."""

    taylor_number: float
    reynolds_gap: float
    regime: str
    p_airgap_w: float
    p_end_discs_w: float
    p_total_w: float


@dataclass(frozen=True)
class BearingThermalFitAudit:
    """Bearing axial differential thermal expansion, centrifugal inner-ring looseness, and S0 audit."""

    axial_differential_expansion_m: float
    inner_ring_centrifugal_growth_m: float
    fit_clearance_margin_m: float
    static_safety_factor_s0: float
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class RotorInertiaResult:
    """Analytical polar (J_p) and transverse (I_d) mass moments of inertia of the rotating assembly."""

    j_polar_kg_m2: float
    i_transverse_kg_m2: float
    total_rotor_mass_kg: float


def evaluate_cfrp_sleeve_4corner(
    r_hub_in_m: float,
    r_hub_out_m: float,
    r_mag_out_m: float,
    r_sleeve_out_m: float,
    stack_length_m: float,
    radial_interference_m: float,
    t_cold_c: float,
    t_hot_c: float,
    n_overspeed_rpm: float,
    t_sc_pk_nm: float,
    hub_density_kg_m3: float,
    hub_youngs_modulus_pa: float,
    hub_poisson: float,
    hub_cte_per_k: float,
    mag_density_kg_m3: float,
    mag_youngs_modulus_pa: float,
    mag_poisson: float,
    mag_cte_per_k: float,
    mag_compressive_strength_pa: float,
    sleeve_density_kg_m3: float,
    sleeve_e_hoop_pa: float,
    sleeve_e_radial_pa: float,
    sleeve_nu_theta_r: float,
    sleeve_cte_hoop_per_k: float,
    sleeve_cte_radial_per_k: float,
    sleeve_allowable_hoop_stress_pa: float,
    sleeve_safety_factor_min: float,
    sleeve_allowable_radial_tensile_stress_pa: float | None = None,
    assembly_temp_c: float = 20.0,
    cure_temp_c: float | None = None,
    mu_friction: float = 0.15,
    mag_allowable_hoop_tension_pa: float = 0.0,
    magnet_is_segmented: bool = True,
    hub_temp_offset_k: float = 0.0,
    sleeve_temp_offset_k: float = 0.0,
    creep_preload_loss_fraction: float = 0.0,
    hub_yield_strength_pa: float | None = None,
    hub_safety_factor_min: float = 1.25,
) -> Sleeve4CornerAudit:
    """Solve coupled 3-layer (hub + magnet + orthotropic sleeve) 4-corner containment."""
    if not (0.0 < r_hub_in_m < r_hub_out_m < r_mag_out_m < r_sleeve_out_m):
        raise ValueError("Radii must satisfy 0 < r_hub_in < r_hub_out < r_mag_out < r_sleeve_out.")
    if stack_length_m <= 0.0 or n_overspeed_rpm < 0.0 or mu_friction <= 0.0:
        raise ValueError("stack_length_m, mu_friction must be > 0 and n_overspeed_rpm >= 0.")
    if t_cold_c >= t_hot_c:
        raise ValueError("t_cold_c must be strictly below t_hot_c.")
    if sleeve_safety_factor_min < 1.0 or not (0.0 <= creep_preload_loss_fraction < 1.0):
        raise ValueError("sleeve_safety_factor_min >= 1.0 and creep fraction in [0, 1) required.")

    hub = _OrthotropicLayer(
        r_in=r_hub_in_m,
        r_out=r_hub_out_m,
        rho=hub_density_kg_m3,
        e_theta=hub_youngs_modulus_pa,
        e_r=hub_youngs_modulus_pa,
        nu_theta_r=hub_poisson,
        alpha_theta=hub_cte_per_k,
        alpha_r=hub_cte_per_k,
    )
    mag: _OrthotropicLayer | _SegmentedMagnetLayer
    if magnet_is_segmented:
        mag = _SegmentedMagnetLayer(
            r_in=r_hub_out_m,
            r_out=r_mag_out_m,
            rho=mag_density_kg_m3,
            e_r=mag_youngs_modulus_pa,
            alpha_r=mag_cte_per_k,
        )
    else:
        mag = _OrthotropicLayer(
            r_in=r_hub_out_m,
            r_out=r_mag_out_m,
            rho=mag_density_kg_m3,
            e_theta=mag_youngs_modulus_pa,
            e_r=mag_youngs_modulus_pa,
            nu_theta_r=mag_poisson,
            alpha_theta=mag_cte_per_k,
            alpha_r=mag_cte_per_k,
        )
    slv = _OrthotropicLayer(
        r_in=r_mag_out_m,
        r_out=r_sleeve_out_m,
        rho=sleeve_density_kg_m3,
        e_theta=sleeve_e_hoop_pa,
        e_r=sleeve_e_radial_pa,
        nu_theta_r=sleeve_nu_theta_r,
        alpha_theta=sleeve_cte_hoop_per_k,
        alpha_r=sleeve_cte_radial_per_k,
    )

    corner_specs = (
        ("cold_static", t_cold_c, 0.0, 0.0, 0.0),
        ("cold_overspeed", t_cold_c, n_overspeed_rpm, 0.0, 0.0),
        ("hot_static", t_hot_c, 0.0, hub_temp_offset_k, sleeve_temp_offset_k),
        ("hot_overspeed", t_hot_c, n_overspeed_rpm, hub_temp_offset_k, sleeve_temp_offset_k),
    )

    states: list[CornerContainmentState] = []
    contact_area = 2.0 * math.pi * r_mag_out_m * stack_length_m
    contact_area_hub = 2.0 * math.pi * r_hub_out_m * stack_length_m
    eff_interference = radial_interference_m * (1.0 - creep_preload_loss_fraction)
    p_hub_max = 0.0

    for name, temp_c, rpm, dt_hub_off, dt_slv_off in corner_specs:
        omega = rpm * 2.0 * math.pi / 60.0
        dt_mag = temp_c - assembly_temp_c
        dt_hub = dt_mag + dt_hub_off
        dt_slv = dt_mag + dt_slv_off

        # 6x6 coupled linear system: [C1_h, C2_h, C1_m, C2_m, C1_s, C2_s]
        mat = np.zeros((6, 6), dtype=float)
        rhs = np.zeros(6, dtype=float)

        # 1. Free hub bore: sigma_r_h(r_hi) = 0
        _, (sr_h_i1, sr_h_i2), _ = hub.basis_coeffs(r_hub_in_m)
        _, sr_h_ip, _ = hub.particular_u_and_sigma_r(r_hub_in_m, omega, dt_hub)
        mat[0, 0:2] = [sr_h_i1, sr_h_i2]
        rhs[0] = -sr_h_ip

        # 2. Hub-magnet displacement continuity at r_ho
        (u_h_o1, u_h_o2), (sr_h_o1, sr_h_o2), _ = hub.basis_coeffs(r_hub_out_m)
        u_h_op, sr_h_op, _ = hub.particular_u_and_sigma_r(r_hub_out_m, omega, dt_hub)
        (u_m_i1, u_m_i2), (sr_m_i1, sr_m_i2), _ = mag.basis_coeffs(r_hub_out_m)
        u_m_ip, sr_m_ip, _ = mag.particular_u_and_sigma_r(r_hub_out_m, omega, dt_mag)
        mat[1, 0:4] = [u_h_o1, u_h_o2, -u_m_i1, -u_m_i2]
        rhs[1] = u_m_ip - u_h_op

        # 3. Hub-magnet radial stress continuity at r_ho
        mat[2, 0:4] = [sr_h_o1, sr_h_o2, -sr_m_i1, -sr_m_i2]
        rhs[2] = sr_m_ip - sr_h_op

        # 4. Magnet-sleeve interference compatibility: u_s(r_mo) - u_m(r_mo) = eff_interference
        (u_m_o1, u_m_o2), (sr_m_o1, sr_m_o2), _ = mag.basis_coeffs(r_mag_out_m)
        u_m_op, sr_m_op, _ = mag.particular_u_and_sigma_r(r_mag_out_m, omega, dt_mag)
        (u_s_i1, u_s_i2), (sr_s_i1, sr_s_i2), _ = slv.basis_coeffs(r_mag_out_m)
        u_s_ip, sr_s_ip, _ = slv.particular_u_and_sigma_r(r_mag_out_m, omega, dt_slv)
        mat[3, 2:6] = [-u_m_o1, -u_m_o2, u_s_i1, u_s_i2]
        rhs[3] = eff_interference + u_m_op - u_s_ip

        # 5. Magnet-sleeve radial stress continuity at r_mo
        mat[4, 2:6] = [sr_m_o1, sr_m_o2, -sr_s_i1, -sr_s_i2]
        rhs[4] = sr_s_ip - sr_m_op

        # 6. Free outer sleeve surface: sigma_r_s(r_so) = 0
        _, (sr_s_o1, sr_s_o2), _ = slv.basis_coeffs(r_sleeve_out_m)
        _, sr_s_op, _ = slv.particular_u_and_sigma_r(r_sleeve_out_m, omega, dt_slv)
        mat[5, 4:6] = [sr_s_o1, sr_s_o2]
        rhs[5] = -sr_s_op

        coeffs = np.linalg.solve(mat, rhs)
        c1_h, c2_h, c1_m, c2_m, c1_s, c2_s = coeffs
        p_hub_mag = -float(c1_h * sr_h_o1 + c2_h * sr_h_o2 + sr_h_op)
        p_hub_max = max(p_hub_max, p_hub_mag)

        # Free-boundary cure residual stress in sleeve (cooldown from cure_temp_c to assembly_temp_c)
        if cure_temp_c is not None and cure_temp_c != assembly_temp_c:
            _, _, sr_cure, st_cure = slv.solve_free_boundary_stresses(
                p_in_pa=0.0,
                p_out_pa=0.0,
                omega_rad_s=0.0,
                delta_t_k=assembly_temp_c - cure_temp_c,
                n_pts=25,
            )
        else:
            sr_cure = np.zeros(25, dtype=float)
            st_cure = np.zeros(25, dtype=float)

        radii_s = np.linspace(r_mag_out_m, r_sleeve_out_m, 25)
        sr_s_arr = np.empty(25, dtype=float)
        st_s_arr = np.empty(25, dtype=float)

        # If hub-magnet interface goes into tension (inner lift-off), do NOT allow hub to pull magnets inward:
        # re-solve unbonded magnet+sleeve with sigma_r(r_hub_out) = 0 so sleeve carries full centrifugal magnet load.
        if p_hub_mag <= 0.0:
            _, _, sr_hf, st_hf = hub.solve_free_boundary_stresses(0.0, 0.0, omega, dt_hub, n_pts=5)
            hub_vm_max = float(np.max(np.sqrt(st_hf**2 - st_hf * sr_hf + sr_hf**2)))
            if magnet_is_segmented:
                c1_m_free = -sr_m_ip / sr_m_i1
                c2_m_free = 0.0
                p_in_free = -float(c1_m_free * sr_m_o1 + sr_m_op)
                _, u_free, sr_free, st_free = slv.solve_free_boundary_stresses(
                    p_in_pa=max(0.0, p_in_free),
                    p_out_pa=0.0,
                    omega_rad_s=omega,
                    delta_t_k=dt_slv,
                    n_pts=25,
                )
                sr_s_arr = sr_free + sr_cure
                st_s_arr = st_free + st_cure
                u_slv_out = float(u_free[-1])
                c1_m, c2_m = c1_m_free, c2_m_free
            else:
                mat_ub = np.zeros((4, 4), dtype=float)
                rhs_ub = np.zeros(4, dtype=float)
                mat_ub[0, 0:2] = [sr_m_i1, sr_m_i2]
                rhs_ub[0] = -sr_m_ip
                mat_ub[1, 0:4] = [-u_m_o1, -u_m_o2, u_s_i1, u_s_i2]
                rhs_ub[1] = eff_interference + u_m_op - u_s_ip
                mat_ub[2, 0:4] = [sr_m_o1, sr_m_o2, -sr_s_i1, -sr_s_i2]
                rhs_ub[2] = sr_s_ip - sr_m_op
                mat_ub[3, 2:4] = [sr_s_o1, sr_s_o2]
                rhs_ub[3] = -sr_s_op
                c_ub = np.linalg.solve(mat_ub, rhs_ub)
                c1_m, c2_m, c1_s, c2_s = c_ub
                for idx, r in enumerate(radii_s):
                    _, (sr1, sr2), (st1, st2) = slv.basis_coeffs(float(r))
                    _, srp, stp = slv.particular_u_and_sigma_r(float(r), omega, dt_slv)
                    sr_s_arr[idx] = c1_s * sr1 + c2_s * sr2 + srp + sr_cure[idx]
                    st_s_arr[idx] = c1_s * st1 + c2_s * st2 + stp + st_cure[idx]
                (u_so1, u_so2), _, _ = slv.basis_coeffs(r_sleeve_out_m)
                u_sop, _, _ = slv.particular_u_and_sigma_r(r_sleeve_out_m, omega, dt_slv)
                u_slv_out = float(c1_s * u_so1 + c2_s * u_so2 + u_sop)
        else:
            hub_vm_max = 0.0
            for r_chk in (r_hub_in_m, r_hub_out_m):
                _, (sr_h1, sr_h2), (st_h1, st_h2) = hub.basis_coeffs(r_chk)
                _, sr_hp, st_hp = hub.particular_u_and_sigma_r(r_chk, omega, dt_hub)
                sr_v = c1_h * sr_h1 + c2_h * sr_h2 + sr_hp
                st_v = c1_h * st_h1 + c2_h * st_h2 + st_hp
                hub_vm_max = max(hub_vm_max, math.sqrt(st_v**2 - st_v * sr_v + sr_v**2))
            for idx, r in enumerate(radii_s):
                _, (sr1, sr2), (st1, st2) = slv.basis_coeffs(float(r))
                _, srp, stp = slv.particular_u_and_sigma_r(float(r), omega, dt_slv)
                sr_s_arr[idx] = c1_s * sr1 + c2_s * sr2 + srp + sr_cure[idx]
                st_s_arr[idx] = c1_s * st1 + c2_s * st2 + stp + st_cure[idx]
            (u_so1, u_so2), _, _ = slv.basis_coeffs(r_sleeve_out_m)
            u_sop, _, _ = slv.particular_u_and_sigma_r(r_sleeve_out_m, omega, dt_slv)
            u_slv_out = float(c1_s * u_so1 + c2_s * u_so2 + u_sop)

        # Magnet hoop stress across magnet thickness (0.0 when segmented)
        radii_m = np.linspace(r_hub_out_m, r_mag_out_m, 11)
        st_m_arr = np.empty(11, dtype=float)
        for idx, r in enumerate(radii_m):
            _, _, (st1, st2) = mag.basis_coeffs(float(r))
            _, _, stp = mag.particular_u_and_sigma_r(float(r), omega, dt_mag)
            st_m_arr[idx] = c1_m * st1 + c2_m * st2 + stp

        p_contact = 0.0 if (p_hub_mag <= 0.0 and abs(sr_s_arr[0]) < 1.0) else -float(sr_s_arr[0])
        raw_sr_max = float(np.max(sr_s_arr))
        sigma_r_tens_max = raw_sr_max if raw_sr_max > _RADIAL_TENSILE_TOL_PA else 0.0
        torque_slv_cap = mu_friction * max(0.0, p_contact) * contact_area * r_mag_out_m
        torque_hub_cap = mu_friction * max(0.0, p_hub_mag) * contact_area_hub * r_hub_out_m
        torque_cap = min(torque_slv_cap, torque_hub_cap)

        states.append(
            CornerContainmentState(
                corner_name=name,
                temp_c=temp_c,
                speed_rpm=rpm,
                p_contact_pa=p_contact,
                sigma_hoop_max_pa=float(np.max(st_s_arr)),
                sigma_hoop_min_pa=float(np.min(st_s_arr)),
                sigma_radial_tensile_max_pa=sigma_r_tens_max,
                sigma_magnet_hoop_max_pa=float(np.max(st_m_arr)),
                torque_friction_capacity_nm=torque_cap,
                p_hub_magnet_pa=p_hub_mag,
                torque_hub_friction_capacity_nm=torque_hub_cap,
                u_sleeve_out_m=u_slv_out,
                hub_von_mises_max_pa=hub_vm_max,
            )
        )

    p_min = min(s.p_contact_pa for s in states)
    p_max = max(s.p_contact_pa for s in states)
    p_hub_min = min(s.p_hub_magnet_pa for s in states)
    sig_h_max = max(s.sigma_hoop_max_pa for s in states)
    sig_r_max = max(s.sigma_radial_tensile_max_pa for s in states)
    sig_mag_hoop_max = max(s.sigma_magnet_hoop_max_pa for s in states)
    t_cap_min = min(s.torque_friction_capacity_nm for s in states)
    u_out_max = max(s.u_sleeve_out_m for s in states)
    hub_vm_overall = max(s.hub_von_mises_max_pa for s in states)

    sf_hoop = (
        sleeve_allowable_hoop_stress_pa / sig_h_max if sig_h_max > 0.0 else float("inf")
    )
    sf_radial: float | None = None
    if sleeve_allowable_radial_tensile_stress_pa is not None:
        sf_radial = (
            sleeve_allowable_radial_tensile_stress_pa / sig_r_max
            if sig_r_max > _RADIAL_TENSILE_TOL_PA
            else float("inf")
        )

    violations: list[str] = []
    if p_min <= 0.0:
        violations.append(
            f"Minimum sleeve contact pressure {p_min/1e6:.2f} MPa <= 0 (cold/overspeed lift-off)."
        )
    if p_hub_min <= 0.0:
        violations.append(
            f"Hub-magnet interface lost contact pressure ({p_hub_min/1e6:.2f} MPa <= 0; inner lift-off / adhesive peel risk)."
        )
    if sf_hoop < sleeve_safety_factor_min:
        violations.append(
            f"Sleeve hoop safety factor {sf_hoop:.2f} < minimum {sleeve_safety_factor_min:.2f}."
        )
    if (
        sleeve_allowable_radial_tensile_stress_pa is not None
        and sf_radial is not None
        and sf_radial < sleeve_safety_factor_min
    ):
        violations.append(
            f"Sleeve radial interlaminar safety factor {sf_radial:.2f} < minimum {sleeve_safety_factor_min:.2f}."
        )
    if max(p_max, p_hub_max) > mag_compressive_strength_pa:
        violations.append(
            f"Peak magnet contact pressure {max(p_max, p_hub_max)/1e6:.1f} MPa > compressive strength {mag_compressive_strength_pa/1e6:.1f} MPa."
        )
    if sig_mag_hoop_max > mag_allowable_hoop_tension_pa:
        violations.append(
            f"Magnet hoop stress {sig_mag_hoop_max/1e6:.1f} MPa > allowable tension {mag_allowable_hoop_tension_pa/1e6:.1f} MPa."
        )
    if t_cap_min < abs(t_sc_pk_nm):
        violations.append(
            f"Minimum rotor friction torque {t_cap_min:.1f} Nm < |T_sc_pk| {abs(t_sc_pk_nm):.1f} Nm."
        )
    if hub_yield_strength_pa is not None and hub_vm_overall > (hub_yield_strength_pa / hub_safety_factor_min):
        violations.append(
            f"Hub von Mises {hub_vm_overall/1e6:.1f} MPa > allowable {hub_yield_strength_pa/(hub_safety_factor_min*1e6):.1f} MPa."
        )

    return Sleeve4CornerAudit(
        corners=tuple(states),
        p_contact_min_pa=p_min,
        p_contact_max_pa=p_max,
        sigma_hoop_max_pa=sig_h_max,
        sigma_radial_tensile_max_pa=sig_r_max,
        hoop_safety_factor_achieved=sf_hoop,
        radial_safety_factor_achieved=sf_radial,
        torque_friction_capacity_min_nm=t_cap_min,
        violations=tuple(violations),
        passed=len(violations) == 0,
        p_hub_magnet_min_pa=p_hub_min,
        u_sleeve_out_max_m=u_out_max,
        hub_von_mises_max_pa=hub_vm_overall,
    )


def evaluate_ipm_bridge_and_outer_ring(
    mode: Literal["ipm_bridge", "outer_rotor_ring"],
    n_max_rpm: float,
    n_overspeed_rpm: float,
    stack_length_m: float,
    yield_strength_pa: float,
    ultimate_strength_pa: float,
    safety_factor_min: float = 1.5,
    endurance_limit_pa: float | None = None,
    # IPM bridge inputs
    magnet_mass_per_pole_kg: float = 0.0,
    pole_cap_iron_mass_per_pole_kg: float = 0.0,
    r_pole_cg_m: float = 0.05,
    n_bridges_per_pole: int = 2,
    bridge_thickness_m: float = 0.001,
    stacking_factor_kst: float = 0.95,
    fillet_kt: float = 1.8,
    bridge_span_m: float = 0.0,
    edge_finish_factor_ka: float = 1.0,
    shrink_fit_prestress_pa: float = 0.0,
    n_center_ribs_per_pole: int = 0,
    # Outer rotor ring inputs
    r_ring_in_m: float = 0.08,
    r_ring_out_m: float = 0.09,
    ring_density_kg_m3: float = 7800.0,
    ring_poisson: float = 0.3,
    magnet_centrifugal_pressure_pa: float = 0.0,
    ring_youngs_modulus_pa: float = 2.0e11,
    ring_cte_per_k: float = 1.0e-5,
    delta_t_k: float = 0.0,
) -> RotorStructuralAudit:
    """Screen IPM rotor bridges (Kt + bending + Goodman fatigue) or outer-rotor ring."""
    if mode not in ("ipm_bridge", "outer_rotor_ring"):
        raise ValueError(f"Unsupported mode: {mode!r}")
    if stack_length_m <= 0.0 or yield_strength_pa <= 0.0 or ultimate_strength_pa <= 0.0:
        raise ValueError("stack_length_m, yield_strength_pa, and ultimate_strength_pa must be > 0.")
    if n_max_rpm <= 0.0 or n_overspeed_rpm < n_max_rpm or safety_factor_min < 1.0:
        raise ValueError("Need 0 < n_max_rpm <= n_overspeed_rpm and safety_factor_min >= 1.0.")

    omega_max = n_max_rpm * 2.0 * math.pi / 60.0
    omega_ov = n_overspeed_rpm * 2.0 * math.pi / 60.0
    se = (endurance_limit_pa if endurance_limit_pa is not None else 0.4 * ultimate_strength_pa) * edge_finish_factor_ka

    violations: list[str] = []
    radial_growth_ov = 0.0
    if mode == "ipm_bridge":
        if n_bridges_per_pole < 1 or n_center_ribs_per_pole < 0 or bridge_thickness_m <= 0.0 or r_pole_cg_m <= 0.0:
            raise ValueError("Invalid IPM bridge geometry inputs.")
        total_mass = magnet_mass_per_pole_kg + pole_cap_iron_mass_per_pole_kg
        l_net = stack_length_m * stacking_factor_kst
        n_total_paths = n_bridges_per_pole + n_center_ribs_per_pole
        area_net = n_total_paths * bridge_thickness_m * l_net
        f_ov = total_mass * r_pole_cg_m * (omega_ov**2)
        f_max = total_mass * r_pole_cg_m * (omega_max**2)
        bend_factor = 1.0
        if bridge_span_m > 0.0:
            # Outer tangential bridges carry full clamped-clamped bending concentration without center-rib dilution
            bend_factor += bridge_span_m / (2.0 * bridge_thickness_m)
        sig_ov = fillet_kt * ((f_ov / area_net) * bend_factor + shrink_fit_prestress_pa)
        sig_max = fillet_kt * ((f_max / area_net) * bend_factor + shrink_fit_prestress_pa)
    else:
        if not (0.0 < r_ring_in_m < r_ring_out_m):
            raise ValueError("Need 0 < r_ring_in_m < r_ring_out_m for outer_rotor_ring.")
        ring = _OrthotropicLayer(
            r_in=r_ring_in_m,
            r_out=r_ring_out_m,
            rho=ring_density_kg_m3,
            e_theta=ring_youngs_modulus_pa,
            e_r=ring_youngs_modulus_pa,
            nu_theta_r=ring_poisson,
            alpha_theta=ring_cte_per_k,
            alpha_r=ring_cte_per_k,
        )
        p_ov = magnet_centrifugal_pressure_pa * ((omega_ov / omega_max) ** 2)
        _, u_ov, sr_ov, st_ov = ring.solve_free_boundary_stresses(p_ov, 0.0, omega_ov, delta_t_k, n_pts=15)
        _, _, sr_max, st_max = ring.solve_free_boundary_stresses(
            magnet_centrifugal_pressure_pa, 0.0, omega_max, delta_t_k, n_pts=15
        )
        sig_ov = float(np.max(np.sqrt(st_ov**2 - st_ov * sr_ov + sr_ov**2)))
        sig_max = float(np.max(np.sqrt(st_max**2 - st_max * sr_max + sr_max**2)))
        radial_growth_ov = float(u_ov[0])

    sf_static = yield_strength_pa / sig_ov if sig_ov > 0.0 else float("inf")
    sig_mean_base = shrink_fit_prestress_pa if mode == "ipm_bridge" else 0.0
    sig_a = 0.5 * max(0.0, sig_max - sig_mean_base)
    sig_m = sig_mean_base + sig_a
    goodman_denom = (sig_a / se) + (sig_m / ultimate_strength_pa)
    sf_goodman = 1.0 / goodman_denom if goodman_denom > 0.0 else float("inf")

    if sf_static < safety_factor_min:
        violations.append(f"Static overspeed SF {sf_static:.2f} < {safety_factor_min:.2f}.")
    if sf_goodman < safety_factor_min:
        violations.append(f"Goodman 0-to-Nmax fatigue SF {sf_goodman:.2f} < {safety_factor_min:.2f}.")

    return RotorStructuralAudit(
        mode=mode,
        sigma_overspeed_pa=sig_ov,
        sigma_max_op_pa=sig_max,
        static_safety_factor=sf_static,
        fatigue_goodman_factor=sf_goodman,
        violations=tuple(violations),
        passed=len(violations) == 0,
        radial_growth_overspeed_m=radial_growth_ov,
    )


def evaluate_shaft_and_rotordynamics(
    shaft_outer_diameter_m: float,
    shaft_inner_diameter_m: float,
    shaft_youngs_modulus_pa: float,
    shaft_yield_strength_pa: float,
    bearing_span_m: float,
    bearing_radial_stiffness_n_m: float,
    rotor_effective_mass_kg: float,
    n_max_rpm: float,
    n_overspeed_rpm: float,
    t_sc_pk_nm: float,
    bearing_pitch_diameter_m: float,
    bearing_dynamic_capacity_c_n: float,
    bearing_max_dm_n_mm_rpm: float,
    bearing_min_l10h_hours: float = 5000.0,
    balance_grade_g_mm_s: float = 2.5,
    ump_radial_force_n: float = 0.0,
    torsion_kt: float = 1.6,
    safety_factor_sc: float = 1.25,
    critical_speed_margin_min: float = 1.30,
    bearing_exponent_p: float = 3.0,
    bearing_friction_coeff: float = 0.0015,
    axial_preload_n: float = 400.0,
    iso281_x_factor: float = 0.56,
    iso281_y_factor: float = 1.60,
    iso281_e_threshold: float = 0.35,
    external_radial_load_n: float = 0.0,
    axial_thrust_n: float = 0.0,
    lubricant_kinematic_viscosity_m2_s: float = 1.5e-5,
    palmgren_f0: float = 2.0,
    shaft_poisson: float = 0.30,
    include_timoshenko_shear: bool = True,
    rotor_polar_inertia_kg_m2: float | None = None,
    torsion_shaft_length_m: float | None = None,
    pole_pairs: int | None = None,
    bending_kt: float = 1.5,
    shaft_ultimate_strength_pa: float | None = None,
    num_phases: Literal[3, 6] = 3,
    load_polar_inertia_kg_m2: float | None = None,
    rotor_mounting: Literal["simply_supported", "cantilever"] = "simply_supported",
    bearing_outer_ring_rotating: bool = False,
    t_rated_nm: float | None = None,
    overhang_length_m: float | None = None,
    dwell_speeds_rpm: Sequence[float] | None = None,
    torsional_separation_margin: float = 0.15,
    slot_ripple_order: int | None = None,
) -> ShaftRotordynamicsAudit:
    """Evaluate hollow/solid shaft SC torsion, cyclic HCF, Timoshenko N_cr1, torsional mode, and bearings."""
    if not (0.0 <= shaft_inner_diameter_m < shaft_outer_diameter_m):
        raise ValueError("Need 0 <= shaft_inner_diameter_m < shaft_outer_diameter_m.")
    if bearing_span_m <= 0.0 or bearing_radial_stiffness_n_m <= 0.0 or rotor_effective_mass_kg <= 0.0:
        raise ValueError("bearing_span_m, bearing_radial_stiffness_n_m, and rotor mass must be > 0.")
    if overhang_length_m is not None and overhang_length_m <= 0.0:
        raise ValueError("overhang_length_m must be > 0 when provided.")
    if rotor_mounting not in ("simply_supported", "cantilever") or num_phases not in (3, 6):
        raise ValueError("Invalid rotor_mounting or num_phases.")
    if balance_grade_g_mm_s < 0.0:
        raise ValueError("balance_grade_g_mm_s must be >= 0.")
    if not (0.0 <= torsional_separation_margin < 1.0):
        raise ValueError("torsional_separation_margin must be in [0, 1).")
    if pole_pairs is not None and pole_pairs < 1:
        raise ValueError("pole_pairs must be >= 1 when provided.")
    if slot_ripple_order is not None and slot_ripple_order < 1:
        raise ValueError("slot_ripple_order must be >= 1 when provided.")
    if dwell_speeds_rpm is not None and any(s <= 0.0 for s in dwell_speeds_rpm):
        raise ValueError("dwell_speeds_rpm entries must be > 0.")

    j_polar = (math.pi / 32.0) * (shaft_outer_diameter_m**4 - shaft_inner_diameter_m**4)
    i_area = (math.pi / 64.0) * (shaft_outer_diameter_m**4 - shaft_inner_diameter_m**4)
    a_shaft = (math.pi / 4.0) * (shaft_outer_diameter_m**2 - shaft_inner_diameter_m**2)
    r_out = 0.5 * shaft_outer_diameter_m
    g_shear = shaft_youngs_modulus_pa / (2.0 * (1.0 + shaft_poisson))

    tau_sc = torsion_kt * abs(t_sc_pk_nm) * r_out / j_polar
    tau_allow = (shaft_yield_strength_pa / math.sqrt(3.0)) / safety_factor_sc
    sf_torsion = (shaft_yield_strength_pa / math.sqrt(3.0)) / tau_sc if tau_sc > 0.0 else float("inf")

    # Bearing-compliant 1st bending critical speed (Timoshenko shear + Euler-Bernoulli + bearings)
    m_ratio = shaft_inner_diameter_m / shaft_outer_diameter_m
    kappa = (
        6.0
        * (1.0 + shaft_poisson)
        * ((1.0 + m_ratio**2) ** 2)
        / (
            (7.0 + 6.0 * shaft_poisson) * ((1.0 + m_ratio**2) ** 2)
            + (20.0 + 12.0 * shaft_poisson) * (m_ratio**2)
        )
    )
    if rotor_mounting == "cantilever":
        l_o = overhang_length_m if overhang_length_m is not None else 0.5 * bearing_span_m
        l_b = bearing_span_m
        lever = l_o / l_b
        # Exact two-bearing overhung shaft deflection: delta_eb = F * L_o^2 * (L_b + L_o) / (3 E I)
        inv_k_shaft = (l_o**2) * (l_b + l_o) / (3.0 * shaft_youngs_modulus_pa * i_area)
        if include_timoshenko_shear:
            # Castigliano shear deflection including both overhang (V=F) and bearing span (V=F*l_o/l_b)
            inv_k_shaft += l_o * (1.0 + lever) / (kappa * g_shear * a_shaft)
        k_brg_pair = bearing_radial_stiffness_n_m / ((1.0 + lever) ** 2 + lever**2)
    else:
        lever = 0.0
        l_o = 0.0
        k_eb = 48.0 * shaft_youngs_modulus_pa * i_area / (bearing_span_m**3)
        inv_k_shaft = 1.0 / k_eb
        if include_timoshenko_shear:
            k_shear = 4.0 * kappa * g_shear * a_shaft / bearing_span_m
            inv_k_shaft += 1.0 / k_shear
        k_brg_pair = 2.0 * bearing_radial_stiffness_n_m
    k_eff = 1.0 / (inv_k_shaft + (1.0 / k_brg_pair))
    omega_cr1 = math.sqrt(k_eff / rotor_effective_mass_kg)
    n_cr1_rpm = omega_cr1 * 60.0 / (2.0 * math.pi)
    ncr_margin = n_cr1_rpm / n_overspeed_rpm

    f_torsional: float | None = None
    if rotor_polar_inertia_kg_m2 is not None and rotor_polar_inertia_kg_m2 > 0.0:
        l_tor = torsion_shaft_length_m if torsion_shaft_length_m is not None else 0.5 * bearing_span_m
        k_tor = g_shear * j_polar / l_tor
        if load_polar_inertia_kg_m2 is not None and load_polar_inertia_kg_m2 > 0.0:
            j_eff = 1.0 / ((1.0 / rotor_polar_inertia_kg_m2) + (1.0 / load_polar_inertia_kg_m2))
        else:
            j_eff = rotor_polar_inertia_kg_m2
        f_torsional = (1.0 / (2.0 * math.pi)) * math.sqrt(k_tor / j_eff)

    # ISO 21940 unbalance force at N_max & N_overspeed + bending stress concentration
    omega_max = n_max_rpm * 2.0 * math.pi / 60.0
    omega_ov = n_overspeed_rpm * 2.0 * math.pi / 60.0
    eccentricity_m = (balance_grade_g_mm_s / 1000.0) / omega_max
    f_unbalance = rotor_effective_mass_kg * eccentricity_m * (omega_max**2)
    f_unbalance_ov = rotor_effective_mass_kg * eccentricity_m * (omega_ov**2)
    f_radial_total = f_unbalance + abs(ump_radial_force_n) + abs(external_radial_load_n)
    f_radial_ov = f_unbalance_ov + abs(ump_radial_force_n) + abs(external_radial_load_n)
    if rotor_mounting == "cantilever":
        m_bend_max = f_radial_total * l_o
        m_bend_ov = f_radial_ov * l_o
    else:
        m_bend_max = 0.25 * f_radial_total * bearing_span_m
        m_bend_ov = 0.25 * f_radial_ov * bearing_span_m
    sigma_bend = bending_kt * m_bend_max * r_out / i_area
    sigma_bend_ov = bending_kt * m_bend_ov * r_out / i_area
    sigma_vm = math.sqrt(sigma_bend_ov**2 + 3.0 * (tau_sc**2))

    sf_hcf: float | None = None
    if shaft_ultimate_strength_pa is not None:
        if t_rated_nm is None:
            raise ValueError(
                "t_rated_nm is required whenever shaft_ultimate_strength_pa is provided "
                "(omitting it would assume zero mean torsion in the Goodman HCF check)."
            )
        se_shaft = 0.40 * shaft_ultimate_strength_pa
        tau_rated = torsion_kt * abs(t_rated_nm) * r_out / j_polar
        sig_m_rated = math.sqrt(3.0) * tau_rated
        denom_hcf = (sigma_bend / se_shaft) + (sig_m_rated / shaft_ultimate_strength_pa)
        sf_hcf = 1.0 / denom_hcf if denom_hcf > 0.0 else float("inf")

    # Bearing DN, proper ISO 281 X/Y L10h (with outer-ring rotation V=1.2), and Coulomb + Palmgren viscous drag
    dm_mm = bearing_pitch_diameter_m * 1000.0
    dm_n = dm_mm * n_overspeed_rpm
    v_rot = 1.2 if bearing_outer_ring_rotating else 1.0
    f_a_brg = abs(axial_preload_n) + abs(axial_thrust_n)

    def _iso281_peq(f_rad: float) -> float:
        if f_a_brg / max(f_rad, 1e-6) > iso281_e_threshold:
            return max(1.0, iso281_x_factor * f_rad + iso281_y_factor * f_a_brg)
        return max(1.0, f_rad)

    if rotor_mounting == "cantilever":
        f_r_front = f_radial_total * (1.0 + lever) * v_rot
        f_r_rear = f_radial_total * lever * v_rot
        p_eq_per_bearing = _iso281_peq(f_r_front)
        p_eq_rear = _iso281_peq(f_r_rear)
        t_load_sum = bearing_friction_coeff * (p_eq_per_bearing + p_eq_rear) * (0.5 * bearing_pitch_diameter_m)
    else:
        f_r_brg = 0.5 * f_radial_total * v_rot
        p_eq_per_bearing = _iso281_peq(f_r_brg)
        t_load_sum = 2.0 * bearing_friction_coeff * p_eq_per_bearing * (0.5 * bearing_pitch_diameter_m)

    l10h = (1e6 / (60.0 * n_max_rpm)) * ((bearing_dynamic_capacity_c_n / p_eq_per_bearing) ** bearing_exponent_p)

    nu_cst = lubricant_kinematic_viscosity_m2_s * 1.0e6
    nu_n = nu_cst * n_max_rpm
    if nu_n >= 2000.0:
        m0_nmm = 1.0e-7 * palmgren_f0 * (nu_n ** (2.0 / 3.0)) * (dm_mm**3)
    else:
        m0_nmm = 160.0e-7 * palmgren_f0 * (dm_mm**3)
    t_visc_each = m0_nmm * 1.0e-3
    p_brg_total = (t_load_sum + 2.0 * t_visc_each) * omega_max

    violations: list[str] = []
    if tau_sc > tau_allow:
        violations.append(
            f"Peak SC shear stress {tau_sc/1e6:.1f} MPa > allowable {tau_allow/1e6:.1f} MPa."
        )
    if sigma_vm > shaft_yield_strength_pa / safety_factor_sc:
        violations.append(
            f"Combined shaft von Mises {sigma_vm/1e6:.1f} MPa exceeds yield/SF."
        )
    if sf_hcf is not None and sf_hcf < safety_factor_sc:
        violations.append(
            f"Cyclic shaft bending Goodman HCF SF {sf_hcf:.2f} < minimum {safety_factor_sc:.2f}."
        )
    if ncr_margin < critical_speed_margin_min:
        violations.append(
            f"N_cr1={n_cr1_rpm:.0f} rpm ({ncr_margin:.2f}x N_overspeed) < {critical_speed_margin_min:.2f}x."
        )
    torsional_crossings_rpm: dict[int, float] = {}
    torsional_info_notes: list[str] = []
    slot_ripple_crossing_rpm: float | None = None
    if f_torsional is not None and pole_pairs is not None:
        orders = (1, 2, 6, 12)
        dwells = [float(s) for s in dwell_speeds_rpm] if dwell_speeds_rpm is not None else []
        for k in orders:
            n_k = 60.0 * f_torsional / (k * pole_pairs)
            torsional_crossings_rpm[k] = n_k
            hit_dwells = [
                nd for nd in dwells if abs(n_k - nd) <= torsional_separation_margin * nd
            ]
            if hit_dwells:
                dwell_str = ", ".join(f"{nd:.0f} rpm" for nd in hit_dwells)
                violations.append(
                    f"Torsional mode f_tor={f_torsional:.0f} Hz: order {k}*fe crossing at "
                    f"{n_k:.0f} rpm lies within +/-{torsional_separation_margin * 100:.0f}% of "
                    f"steady dwell speed(s) {dwell_str}."
                )
            elif n_k <= n_overspeed_rpm:
                torsional_info_notes.append(
                    f"Informational: torsional mode f_tor={f_torsional:.0f} Hz order {k}*fe "
                    f"crosses at {n_k:.0f} rpm (<= N_overspeed={n_overspeed_rpm:.0f} rpm, "
                    "outside steady dwell bands); transient torsional check required in Stage 6."
                )
        if slot_ripple_order is not None:
            slot_ripple_crossing_rpm = 60.0 * f_torsional / (slot_ripple_order * pole_pairs)
            torsional_info_notes.append(
                f"Informational: torsional mode f_tor={f_torsional:.0f} Hz slot-ripple order "
                f"{slot_ripple_order}*fe crosses at {slot_ripple_crossing_rpm:.0f} rpm "
                "(informational only; check amplitude in Stage 6 if <= N_overspeed)."
            )
    if dm_n > bearing_max_dm_n_mm_rpm:
        violations.append(
            f"Bearing dm*N {dm_n:.2e} mm*rpm > limit {bearing_max_dm_n_mm_rpm:.2e}."
        )
    if l10h < bearing_min_l10h_hours:
        violations.append(
            f"Bearing L10h {l10h:.0f} h < minimum {bearing_min_l10h_hours:.0f} h."
        )

    return ShaftRotordynamicsAudit(
        tau_torsion_sc_pa=tau_sc,
        von_mises_combined_pa=sigma_vm,
        torsion_safety_factor=sf_torsion,
        n_cr1_rpm=n_cr1_rpm,
        n_cr1_margin_ratio=ncr_margin,
        bearing_dm_n_mm_rpm=dm_n,
        unbalance_force_n=f_unbalance,
        bearing_l10h_hours=l10h,
        bearing_loss_total_w=p_brg_total,
        violations=tuple(violations),
        passed=len(violations) == 0,
        f_torsional_hz=f_torsional,
        fatigue_goodman_sf=sf_hcf,
        torsional_crossings_rpm=torsional_crossings_rpm,
        torsional_info_notes=tuple(torsional_info_notes),
        slot_ripple_crossing_rpm=slot_ripple_crossing_rpm,
    )


def evaluate_shrink_fits(
    r_inner_id_m: float,
    r_interface_m: float,
    r_outer_od_m: float,
    fit_length_m: float,
    radial_interference_m: float,
    t_cold_c: float,
    t_hot_c: float,
    inner_density_kg_m3: float,
    inner_e_pa: float,
    inner_poisson: float,
    inner_cte_per_k: float,
    inner_yield_pa: float,
    outer_density_kg_m3: float,
    outer_e_pa: float,
    outer_poisson: float,
    outer_cte_per_k: float,
    outer_yield_pa: float,
    t_sc_pk_nm: float,
    n_overspeed_rpm: float = 0.0,
    assembly_temp_c: float = 20.0,
    mu_friction: float = 0.15,
    safety_factor_min: float = 1.25,
    t_inner_cold_c: float | None = None,
    t_outer_cold_c: float | None = None,
    t_inner_hot_c: float | None = None,
    t_outer_hot_c: float | None = None,
    max_assembly_temp_c: float | None = None,
) -> ShrinkFitAudit:
    """Evaluate 2-cylinder shrink-fit across differential-temp & static/overspeed corners."""
    if not (0.0 <= r_inner_id_m < r_interface_m < r_outer_od_m) or fit_length_m <= 0.0:
        raise ValueError("Invalid shrink-fit radii or fit_length_m.")
    if t_cold_c >= t_hot_c:
        raise ValueError("t_cold_c must be < t_hot_c.")

    r_in_eff = max(r_inner_id_m, 1e-6)
    inner = _OrthotropicLayer(
        r_in=r_in_eff,
        r_out=r_interface_m,
        rho=inner_density_kg_m3,
        e_theta=inner_e_pa,
        e_r=inner_e_pa,
        nu_theta_r=inner_poisson,
        alpha_theta=inner_cte_per_k,
        alpha_r=inner_cte_per_k,
    )
    outer = _OrthotropicLayer(
        r_in=r_interface_m,
        r_out=r_outer_od_m,
        rho=outer_density_kg_m3,
        e_theta=outer_e_pa,
        e_r=outer_e_pa,
        nu_theta_r=outer_poisson,
        alpha_theta=outer_cte_per_k,
        alpha_r=outer_cte_per_k,
    )

    tic = t_cold_c if t_inner_cold_c is None else t_inner_cold_c
    toc = t_cold_c if t_outer_cold_c is None else t_outer_cold_c
    tih = t_hot_c if t_inner_hot_c is None else t_inner_hot_c
    toh = t_hot_c if t_outer_hot_c is None else t_outer_hot_c

    corner_list = [
        ("cold", tic, toc, n_overspeed_rpm),
        ("hot", tih, toh, n_overspeed_rpm),
    ]
    if n_overspeed_rpm > 0.0:
        corner_list.extend(
            [
                ("cold_static", tic, toc, 0.0),
                ("hot_static", tih, toh, 0.0),
            ]
        )

    p_by_corner: dict[str, float] = {}
    vm_out_max = 0.0
    vm_in_max = 0.0

    for label, t_in_c, t_out_c, rpm in corner_list:
        omega = rpm * 2.0 * math.pi / 60.0
        dt_in = t_in_c - assembly_temp_c
        dt_out = t_out_c - assembly_temp_c
        mat = np.zeros((4, 4), dtype=float)
        rhs = np.zeros(4, dtype=float)

        if r_inner_id_m == 0.0:
            mat[0, 0:2] = [0.0, 1.0]
            rhs[0] = 0.0
        else:
            _, (sr_i1, sr_i2), _ = inner.basis_coeffs(r_in_eff)
            _, sr_ip, _ = inner.particular_u_and_sigma_r(r_in_eff, omega, dt_in)
            mat[0, 0:2] = [sr_i1, sr_i2]
            rhs[0] = -sr_ip

        (u_i_o1, u_i_o2), (sr_i_o1, sr_i_o2), _ = inner.basis_coeffs(r_interface_m)
        u_i_op, sr_i_op, _ = inner.particular_u_and_sigma_r(r_interface_m, omega, dt_in)
        (u_o_i1, u_o_i2), (sr_o_i1, sr_o_i2), _ = outer.basis_coeffs(r_interface_m)
        u_o_ip, sr_o_ip, _ = outer.particular_u_and_sigma_r(r_interface_m, omega, dt_out)

        mat[1, 0:4] = [-u_i_o1, -u_i_o2, u_o_i1, u_o_i2]
        rhs[1] = radial_interference_m + u_i_op - u_o_ip
        mat[2, 0:4] = [sr_i_o1, sr_i_o2, -sr_o_i1, -sr_o_i2]
        rhs[2] = sr_o_ip - sr_i_op

        _, (sr_o_o1, sr_o_o2), _ = outer.basis_coeffs(r_outer_od_m)
        _, sr_o_op, _ = outer.particular_u_and_sigma_r(r_outer_od_m, omega, dt_out)
        mat[3, 2:4] = [sr_o_o1, sr_o_o2]
        rhs[3] = -sr_o_op

        c = np.linalg.solve(mat, rhs)
        p_c = -((c[2] * sr_o_i1 + c[3] * sr_o_i2) + sr_o_ip)
        p_by_corner[label] = float(p_c)

        for r in np.linspace(r_interface_m, r_outer_od_m, 11):
            _, (sr1, sr2), (st1, st2) = outer.basis_coeffs(float(r))
            _, srp, stp = outer.particular_u_and_sigma_r(float(r), omega, dt_out)
            sr = c[2] * sr1 + c[3] * sr2 + srp
            st = c[2] * st1 + c[3] * st2 + stp
            vm_out_max = max(vm_out_max, math.sqrt(sr**2 - sr * st + st**2))

        for r in np.linspace(max(r_in_eff, 0.05 * r_interface_m), r_interface_m, 11):
            _, (sr1, sr2), (st1, st2) = inner.basis_coeffs(float(r))
            _, srp, stp = inner.particular_u_and_sigma_r(float(r), omega, dt_in)
            sr = c[0] * sr1 + c[1] * sr2 + srp
            st = c[0] * st1 + c[1] * st2 + stp
            vm_in_max = max(vm_in_max, math.sqrt(sr**2 - sr * st + st**2))

    p_min = min(p_by_corner.values())
    contact_area = 2.0 * math.pi * r_interface_m * fit_length_m
    slip_torque_min = mu_friction * max(0.0, p_min) * contact_area * r_interface_m

    violations: list[str] = []
    if p_min <= 0.0:
        violations.append(f"Shrink-fit lost contact pressure (min={p_min/1e6:.2f} MPa <= 0).")
    if slip_torque_min < abs(t_sc_pk_nm):
        violations.append(
            f"Shrink-fit torque capacity {slip_torque_min:.1f} Nm < |T_sc_pk| {abs(t_sc_pk_nm):.1f} Nm."
        )
    if vm_out_max > outer_yield_pa / safety_factor_min:
        violations.append(
            f"Outer ring von Mises {vm_out_max/1e6:.1f} MPa > yield/SF {(outer_yield_pa/safety_factor_min)/1e6:.1f} MPa."
        )
    if vm_in_max > inner_yield_pa / safety_factor_min:
        violations.append(
            f"Inner ring von Mises {vm_in_max/1e6:.1f} MPa > yield/SF {(inner_yield_pa/safety_factor_min)/1e6:.1f} MPa."
        )
    if max_assembly_temp_c is not None and outer_cte_per_k > 0.0:
        t_asm_req = assembly_temp_c + (radial_interference_m * 1.25) / (outer_cte_per_k * r_interface_m)
        if t_asm_req > max_assembly_temp_c:
            violations.append(
                f"Required shrink-fit assembly temp {t_asm_req:.0f} C > outer temper limit {max_assembly_temp_c:.0f} C."
            )

    return ShrinkFitAudit(
        p_contact_cold_pa=p_by_corner["cold"],
        p_contact_hot_pa=p_by_corner["hot"],
        sigma_vm_outer_max_pa=vm_out_max,
        sigma_vm_inner_max_pa=vm_in_max,
        slip_torque_min_nm=slip_torque_min,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def evaluate_stator_nvh_modes(
    yoke_mean_radius_m: float,
    yoke_radial_thickness_m: float,
    yoke_youngs_modulus_pa: float,
    yoke_density_kg_m3: float,
    teeth_and_winding_mass_kg: float,
    yoke_mass_kg: float,
    pole_pairs: int,
    num_slots: int,
    n_max_rpm: float,
    f_switching_pwm_hz: float | None = None,
    housing_radial_thickness_m: float = 0.0,
    housing_youngs_modulus_pa: float = 7.0e10,
    housing_density_kg_m3: float = 2700.0,
    stack_length_m: float = 0.1,
    resonance_margin_fraction: float = 0.15,
    mode_orders: Sequence[int] = (0, 2, 3, 4, 6, 8),
    check_eccentricity_sidebands: bool = False,
    check_pwm_sidebands: bool = False,
    yoke_outer_radius_m: float | None = None,
    num_phases: Literal[3, 6] = 3,
    check_breathing_cogging: bool = True,
) -> StatorNvhAudit:
    """Compute analytical stator+housing ring modal frequencies and check Campbell crossings."""
    if yoke_mean_radius_m <= 0.0 or yoke_radial_thickness_m <= 0.0 or yoke_mass_kg <= 0.0:
        raise ValueError("Yoke dimensions and yoke_mass_kg must be positive.")
    if num_phases not in (3, 6):
        raise ValueError("num_phases must be 3 or 6.")

    r_y = yoke_mean_radius_m
    h_y = yoke_radial_thickness_m
    k_m = 1.0 + max(0.0, teeth_and_winding_mass_kg) / yoke_mass_kg

    ei_y = yoke_youngs_modulus_pa * (h_y**3) / 12.0
    ea_y = yoke_youngs_modulus_pa * h_y
    m_per_circ = (yoke_mass_kg * k_m) / (2.0 * math.pi * r_y * stack_length_m)

    r_eff = r_y
    is_composite_section = False
    if housing_radial_thickness_m > 0.0:
        ea_h = housing_youngs_modulus_pa * housing_radial_thickness_m
        ei_h = housing_youngs_modulus_pa * (housing_radial_thickness_m**3) / 12.0
        if yoke_outer_radius_m is not None:
            # Parallel-axis composite beam bending stiffness across shrink-fit boundary using actual r_h
            r_h = yoke_outer_radius_m + 0.5 * housing_radial_thickness_m
            d_centers = r_h - r_y
            if d_centers <= 0.0:
                raise ValueError("yoke_outer_radius_m + 0.5*housing_radial_thickness_m must exceed yoke_mean_radius_m.")
            y_bar = (ea_h * d_centers) / (ea_y + ea_h)
            ei_total = ei_y + ea_y * (y_bar**2) + ei_h + ea_h * ((d_centers - y_bar) ** 2)
            r_eff = r_y + y_bar
            m_per_circ = (
                (yoke_mass_kg * k_m) / (2.0 * math.pi * r_eff * stack_length_m)
                + housing_density_kg_m3 * housing_radial_thickness_m * (r_h / r_eff)
            )
            is_composite_section = True
        else:
            ei_total = ei_y + ei_h
            m_per_circ += housing_density_kg_m3 * housing_radial_thickness_m
        ea_total = ea_y + ea_h
    else:
        ei_total = ei_y
        ea_total = ea_y

    h_eff = (h_y + housing_radial_thickness_m) if is_composite_section else max(h_y, housing_radial_thickness_m)
    shear_kappa = 5.0 / 6.0
    e_over_g = 2.6  # isotropic steel/Al 2*(1 + nu)

    r_dom = math.gcd(num_slots, 2 * pole_pairs)
    all_orders = set(mode_orders) | {0, 2 * pole_pairs}
    if r_dom >= 2:
        all_orders.add(r_dom)
    if check_eccentricity_sidebands:
        for r_sb in (r_dom - 1, r_dom + 1):
            if r_sb >= 2:
                all_orders.add(r_sb)

    mode_freqs: dict[int, float] = {}
    for r in sorted(all_orders):
        if r == 0:
            mode_freqs[0] = (1.0 / (2.0 * math.pi * r_eff)) * math.sqrt(ea_total / m_per_circ)
        elif r >= 2:
            f_bend = (
                (1.0 / (2.0 * math.pi * (r_eff**2)))
                * math.sqrt(ei_total / m_per_circ)
                * ((r * (r**2 - 1.0)) / math.sqrt(r**2 + 1.0))
            )
            # Thick-ring transverse shear and rotary inertia correction
            shear_corr = 1.0 / math.sqrt(
                1.0 + (((r * h_eff / r_eff) ** 2) / 12.0) * (1.0 + e_over_g / shear_kappa)
            )
            mode_freqs[r] = f_bend * shear_corr

    f_e_max = pole_pairs * n_max_rpm / 60.0
    f_slot_max = num_slots * (n_max_rpm / 60.0)
    f_cog_max = math.lcm(num_slots, 2 * pole_pairs) * (n_max_rpm / 60.0)
    dom_harmonics = {
        "2*fe": 2.0 * f_e_max,
        f"{2*num_phases}*fe": float(2 * num_phases) * f_e_max,
        "Qs*fm": f_slot_max,
    }

    crossings: list[str] = []
    if r_dom == 1:
        crossings.append(
            "Spatial order r=1 (gcd(Qs, 2p)=1) induces unbalanced magnetic pull (UMP) rigid-body "
            "excitation coupling directly into shaft/bearing lateral mode N_cr1."
        )
        check_orders: list[int] = []
    else:
        check_orders = [r_dom]
    if check_eccentricity_sidebands:
        for r_sb in (r_dom - 1, r_dom + 1):
            if r_sb >= 2:
                check_orders.append(r_sb)

    def _bands_overlap(f_mode_val: float, f_lo: float, f_hi: float) -> bool:
        lo_m = f_mode_val * (1.0 - resonance_margin_fraction)
        hi_m = f_mode_val * (1.0 + resonance_margin_fraction)
        return hi_m >= max(0.0, f_lo) and lo_m <= f_hi

    for r_chk in check_orders:
        f_mode = mode_freqs[r_chk]
        for label, f_max in dom_harmonics.items():
            if f_mode <= f_max * (1.0 + resonance_margin_fraction):
                tag = "Spatial mode" if r_chk == r_dom else "Eccentricity sideband"
                crossings.append(
                    f"{tag} r={r_chk} (f_struct={f_mode:.0f} Hz) crosses {label} sweep [0, {f_max:.0f} Hz]."
                )
        if check_pwm_sidebands and f_switching_pwm_hz is not None:
            for band_label, f_lo, f_hi in (
                ("f_sw +/- 3*fe", f_switching_pwm_hz - 3.0 * f_e_max, f_switching_pwm_hz + 3.0 * f_e_max),
                ("2*f_sw +/- 2*fe", 2.0 * f_switching_pwm_hz - 2.0 * f_e_max, 2.0 * f_switching_pwm_hz + 2.0 * f_e_max),
            ):
                if _bands_overlap(f_mode, f_lo, f_hi):
                    crossings.append(
                        f"Mode r={r_chk} (f_struct={f_mode:.0f} Hz) crosses {band_label} band [{max(0.0, f_lo):.0f}, {f_hi:.0f} Hz]."
                    )

    if 2 * pole_pairs != r_dom and (2 * pole_pairs) in mode_freqs:
        f_2p = mode_freqs[2 * pole_pairs]
        if f_2p <= 2.0 * f_e_max * (1.0 + resonance_margin_fraction):
            crossings.append(
                f"Pole-pair mode r={2*pole_pairs} (f_struct={f_2p:.0f} Hz) crosses 2*fe sweep [0, {2.0*f_e_max:.0f} Hz]."
            )

    f_0 = mode_freqs[0]
    if check_breathing_cogging and f_0 <= f_cog_max * (1.0 + resonance_margin_fraction):
        crossings.append(
            f"Breathing mode r=0 (f_0={f_0:.0f} Hz) crosses cogging/torque-ripple lcm(Qs,2p)*fm sweep [0, {f_cog_max:.0f} Hz]."
        )
    if f_switching_pwm_hz is not None:
        for f_pwm in (f_switching_pwm_hz, 2.0 * f_switching_pwm_hz):
            if abs(f_pwm - f_0) / f_0 <= resonance_margin_fraction:
                crossings.append(
                    f"Breathing mode r=0 (f_0={f_0:.0f} Hz) within +/-{resonance_margin_fraction*100:.0f}% of PWM {f_pwm:.0f} Hz."
                )

    return StatorNvhAudit(
        mode_frequencies_hz=mode_freqs,
        flagged_crossings=tuple(crossings),
        passed=len(crossings) == 0,
    )


def evaluate_dynamic_airgap_budget(
    g_mech_nominal_m: float,
    stator_bore_sleeve_thickness_m: float,
    rotor_sleeve_thickness_m: float,
    rotor_radial_growth_m: float,
    bearing_radial_clearance_m: float,
    shaft_bending_deflection_m: float,
    manufacturing_runout_m: float,
    stator_bore_thermal_growth_m: float = 0.0,
    min_running_clearance_m: float = 0.00025,
    flux_direction: Literal["radial_inner_rotor", "radial_outer_rotor"] = "radial_inner_rotor",
) -> AirgapClosureAudit:
    """Compute worst-case dynamic air-gap closure budget and magnetic air-gap."""
    if g_mech_nominal_m <= 0.0 or min_running_clearance_m < 0.0:
        raise ValueError("g_mech_nominal_m must be > 0 and min_running_clearance_m >= 0.")
    if flux_direction == "radial_inner_rotor":
        closure = (
            stator_bore_sleeve_thickness_m
            + rotor_radial_growth_m
            + bearing_radial_clearance_m
            + shaft_bending_deflection_m
            + manufacturing_runout_m
            - stator_bore_thermal_growth_m
        )
    elif flux_direction == "radial_outer_rotor":
        # Outer rotor grows away from gap while inner stator thermal growth closes gap
        closure = (
            stator_bore_sleeve_thickness_m
            + stator_bore_thermal_growth_m
            + bearing_radial_clearance_m
            + shaft_bending_deflection_m
            + manufacturing_runout_m
            - rotor_radial_growth_m
        )
    else:
        raise ValueError(f"Unsupported flux_direction: {flux_direction!r}")
    g_running_min = g_mech_nominal_m - closure
    g_mag = g_mech_nominal_m + rotor_sleeve_thickness_m
    net_static_clearance = g_mech_nominal_m - stator_bore_sleeve_thickness_m
    if net_static_clearance <= 0.0:
        raise ValueError(
            f"stator_bore_sleeve_thickness_m ({stator_bore_sleeve_thickness_m:.6f} m) must be "
            f"< g_mech_nominal_m ({g_mech_nominal_m:.6f} m)."
        )
    dynamic_closure_only = closure - stator_bore_sleeve_thickness_m
    dynamic_closure_pct_net = max(0.0, 100.0 * dynamic_closure_only / net_static_clearance)

    violations: list[str] = []
    if g_running_min < min_running_clearance_m:
        violations.append(
            f"Minimum dynamic running air gap {g_running_min*1e3:.3f} mm < limit {min_running_clearance_m*1e3:.3f} mm."
        )

    return AirgapClosureAudit(
        g_mech_nominal_m=g_mech_nominal_m,
        g_running_min_m=g_running_min,
        g_magnetic_effective_m=g_mag,
        total_closure_m=closure,
        violations=tuple(violations),
        passed=len(violations) == 0,
        net_static_clearance_m=net_static_clearance,
        dynamic_closure_only_m=dynamic_closure_only,
        dynamic_closure_pct_of_net_gap=dynamic_closure_pct_net,
    )


def evaluate_windage_loss(
    rotor_outer_radius_m: float,
    airgap_clearance_m: float,
    stack_length_m: float,
    speed_rpm: float,
    fluid_density_kg_m3: float = 0.95,
    fluid_kinematic_viscosity_m2_s: float = 2.6e-5,
    stator_roughness_factor: float = 1.35,
    r_shaft_m: float = 0.015,
    flux_direction: Literal["radial_inner_rotor", "radial_outer_rotor"] = "radial_inner_rotor",
    rotor_drum_outer_radius_m: float | None = None,
) -> WindageLossResult:
    """Compute Taylor-Couette (inner-rotor) or Rayleigh-stabilized (outer-rotor) + end-disc windage."""
    if rotor_outer_radius_m <= 0.0 or airgap_clearance_m <= 0.0 or stack_length_m <= 0.0:
        raise ValueError("Rotor radius, airgap clearance, and stack length must be positive.")
    if speed_rpm < 0.0 or fluid_density_kg_m3 <= 0.0 or fluid_kinematic_viscosity_m2_s <= 0.0:
        raise ValueError("Speed >= 0 and positive fluid properties required.")
    if flux_direction not in ("radial_inner_rotor", "radial_outer_rotor"):
        raise ValueError(f"Unsupported flux_direction: {flux_direction!r}")
    if rotor_drum_outer_radius_m is not None and rotor_drum_outer_radius_m < rotor_outer_radius_m:
        raise ValueError("rotor_drum_outer_radius_m must be >= air-gap radius when provided.")

    omega = speed_rpm * 2.0 * math.pi / 60.0
    if omega == 0.0:
        return WindageLossResult(0.0, 0.0, "static", 0.0, 0.0, 0.0)

    r_o = rotor_outer_radius_m
    g = airgap_clearance_m
    v_tip = omega * r_o
    re_g = v_tip * g / fluid_kinematic_viscosity_m2_s
    ta = (omega**2) * r_o * (g**3) / (fluid_kinematic_viscosity_m2_s**2)

    if flux_direction == "radial_outer_rotor":
        # Rayleigh-stabilized outer-rotating annulus remains laminar up to Re_g ~ 40,000
        if re_g < 40000.0:
            cf = 2.0 / max(re_g, 1e-6)
            regime = "laminar_outer_rotor"
        else:
            cf = 0.0325 * ((g / r_o) ** 0.3) / (re_g**0.2)
            regime = "turbulent_outer_rotor"
    else:
        # Bilgen-Boulos / Wendt friction coefficient Cf (P = Cf * pi * rho * omega^3 * r^4 * L)
        if ta < 1700.0:
            cf = 2.0 / max(re_g, 1e-6)
            regime = "laminar_couette"
        elif re_g < 1e4:
            cf = 0.515 * ((g / r_o) ** 0.3) / (re_g**0.5)
            regime = "taylor_vortex"
        else:
            cf = 0.0325 * ((g / r_o) ** 0.3) / (re_g**0.2)
            regime = "turbulent_taylor"

    p_gap = stator_roughness_factor * cf * math.pi * fluid_density_kg_m3 * (omega**3) * (r_o**4) * stack_length_m

    # Daily-Nece two-sided free-disc torque coefficient Cm (P = 0.5 * Cm * rho * omega^3 * R^5)
    r_disc = rotor_drum_outer_radius_m if (flux_direction == "radial_outer_rotor" and rotor_drum_outer_radius_m is not None) else r_o
    re_d = omega * (r_disc**2) / fluid_kinematic_viscosity_m2_s
    cm_disc = 3.87 / math.sqrt(max(re_d, 1.0)) if re_d < 3e5 else 0.146 / (re_d**0.2)
    r_eff_5 = max(0.0, r_disc**5 - r_shaft_m**5)
    p_discs = 0.5 * cm_disc * fluid_density_kg_m3 * (omega**3) * r_eff_5

    return WindageLossResult(
        taylor_number=ta,
        reynolds_gap=re_g,
        regime=regime,
        p_airgap_w=p_gap,
        p_end_discs_w=p_discs,
        p_total_w=p_gap + p_discs,
    )


def evaluate_magnet_adhesive_joint(
    r_bond_m: float,
    stack_length_m: float,
    t_sc_pk_nm: float,
    adhesive_thickness_m: float,
    adhesive_shear_modulus_pa: float,
    adhesive_lap_shear_20c_pa: float,
    adhesive_tg_c: float,
    t_magnet_max_c: float,
    mag_cte_per_k: float,
    hub_cte_per_k: float,
    segment_length_m: float,
    assembly_temp_c: float = 20.0,
    safety_factor_min: float = 1.5,
    bond_coverage_fraction: float = 0.85,
    t_cold_c: float | None = None,
    cure_temp_c: float | None = None,
    t_sc_pk_cold_nm: float | None = None,
    cold_modulus_factor: float = 2.0,
    use_volkersen_shear_lag: bool = True,
    mag_thickness_m: float = 0.006,
    mag_e_pa: float = 1.4e11,
) -> AdhesiveJointAudit:
    """Audit magnet-to-hub adhesive shear across hot & cold corners with Volkersen shear-lag."""
    if (
        r_bond_m <= 0.0
        or stack_length_m <= 0.0
        or adhesive_thickness_m <= 0.0
        or adhesive_shear_modulus_pa <= 0.0
        or adhesive_lap_shear_20c_pa <= 0.0
        or segment_length_m <= 0.0
        or mag_thickness_m <= 0.0
        or mag_e_pa <= 0.0
    ):
        raise ValueError("Invalid adhesive joint geometry or material parameters.")
    if not (0.0 < bond_coverage_fraction <= 1.0) or safety_factor_min < 1.0 or cold_modulus_factor < 1.0:
        raise ValueError("bond_coverage_fraction in (0, 1], safety_factor_min >= 1.0, cold_modulus_factor >= 1.0 required.")

    area_bond = 2.0 * math.pi * r_bond_m * stack_length_m * bond_coverage_fraction
    t_ref = cure_temp_c if cure_temp_c is not None else assembly_temp_c
    half_seg = 0.5 * segment_length_m
    d_alpha = abs(mag_cte_per_k - hub_cte_per_k)

    def _corner_stress(temp_c: float, t_sc_nm: float, g_adh: float) -> tuple[float, float, float, float]:
        tau_sc_c = abs(t_sc_nm) / (area_bond * r_bond_m)
        dt_c = abs(temp_c - t_ref)
        tau_th_lin = g_adh * d_alpha * dt_c * half_seg / adhesive_thickness_m
        if use_volkersen_shear_lag:
            beta = math.sqrt(g_adh / (adhesive_thickness_m * mag_e_pa * mag_thickness_m))
            arg = beta * half_seg
            lag_factor = (math.tanh(arg) / arg) if arg > 1e-6 else 1.0
            tau_th_c = tau_th_lin * lag_factor
        else:
            tau_th_c = tau_th_lin
        tau_comb_c = tau_sc_c + tau_th_c
        if temp_c >= adhesive_tg_c:
            tf = max(0.08, 0.25 * math.exp(-0.04 * (temp_c - adhesive_tg_c)))
        elif temp_c >= assembly_temp_c:
            frac = max(0.0, (temp_c - assembly_temp_c) / max(adhesive_tg_c - assembly_temp_c, 1.0))
            tf = 1.0 - 0.55 * (frac**2)
        else:
            tf = 1.0
        tau_allow_c = adhesive_lap_shear_20c_pa * tf
        sf_c = tau_allow_c / tau_comb_c if tau_comb_c > 0.0 else float("inf")
        return tau_sc_c, tau_th_c, tau_comb_c, sf_c

    hot_res = _corner_stress(t_magnet_max_c, t_sc_pk_nm, adhesive_shear_modulus_pa)
    best_tau_sc, best_tau_th, best_tau_comb, sf = hot_res
    tau_allow = adhesive_lap_shear_20c_pa * (
        max(0.08, 0.25 * math.exp(-0.04 * (t_magnet_max_c - adhesive_tg_c)))
        if t_magnet_max_c >= adhesive_tg_c
        else 1.0 - 0.55 * (max(0.0, (t_magnet_max_c - assembly_temp_c) / max(adhesive_tg_c - assembly_temp_c, 1.0)) ** 2)
    )

    if t_cold_c is not None:
        t_sc_cold = t_sc_pk_cold_nm if t_sc_pk_cold_nm is not None else t_sc_pk_nm
        cold_res = _corner_stress(t_cold_c, t_sc_cold, adhesive_shear_modulus_pa * cold_modulus_factor)
        if cold_res[3] < sf:
            best_tau_sc, best_tau_th, best_tau_comb, sf = cold_res
            tau_allow = adhesive_lap_shear_20c_pa

    violations: list[str] = []
    if t_magnet_max_c > adhesive_tg_c:
        violations.append(
            f"Magnet temperature {t_magnet_max_c:.1f} C exceeds adhesive Tg {adhesive_tg_c:.1f} C."
        )
    if sf < safety_factor_min:
        violations.append(
            f"Magnet adhesive SF {sf:.2f} < minimum {safety_factor_min:.2f} (tau_comb={best_tau_comb/1e6:.2f} MPa)."
        )

    return AdhesiveJointAudit(
        tau_sc_shear_pa=best_tau_sc,
        tau_thermal_shear_pa=best_tau_th,
        tau_combined_pa=best_tau_comb,
        tau_allowable_pa=tau_allow,
        safety_factor=sf,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def evaluate_bearing_axial_thermal_and_fit(
    bearing_span_m: float,
    housing_cte_per_k: float,
    shaft_cte_per_k: float,
    delta_t_housing_k: float,
    delta_t_shaft_k: float,
    axial_endplay_allowance_m: float,
    r_journal_m: float,
    journal_interference_min_m: float,
    n_overspeed_rpm: float,
    bearing_static_capacity_c0_n: float,
    bearing_static_load_p0_n: float,
    bearing_ring_density_kg_m3: float = 7800.0,
    bearing_ring_youngs_modulus_pa: float = 2.05e11,
    min_static_safety_s0: float = 1.5,
) -> BearingThermalFitAudit:
    """Check bearing differential axial expansion, centrifugal inner-ring fit loss, and ISO 76 S0."""
    if bearing_span_m <= 0.0 or r_journal_m <= 0.0 or n_overspeed_rpm < 0.0 or axial_endplay_allowance_m <= 0.0:
        raise ValueError("Invalid bearing geometry, speed, or endplay allowance.")
    if bearing_static_capacity_c0_n <= 0.0 or bearing_static_load_p0_n < 0.0:
        raise ValueError("Invalid bearing static load/capacity.")

    delta_l_axial = bearing_span_m * (housing_cte_per_k * delta_t_housing_k - shaft_cte_per_k * delta_t_shaft_k)
    omega_ov = n_overspeed_rpm * 2.0 * math.pi / 60.0
    du_centrifugal = (
        bearing_ring_density_kg_m3 * (omega_ov**2) * (r_journal_m**3) / bearing_ring_youngs_modulus_pa
    )
    fit_margin = journal_interference_min_m - du_centrifugal
    s0 = (
        bearing_static_capacity_c0_n / bearing_static_load_p0_n
        if bearing_static_load_p0_n > 0.0
        else float("inf")
    )

    violations: list[str] = []
    if abs(delta_l_axial) > axial_endplay_allowance_m:
        violations.append(
            f"Differential housing-shaft axial growth {delta_l_axial*1e3:+.3f} mm exceeds endplay +/-{axial_endplay_allowance_m*1e3:.3f} mm."
        )
    if fit_margin <= 0.0:
        violations.append(
            f"Centrifugal bearing inner-ring growth {du_centrifugal*1e6:.1f} um exceeds min shaft interference {journal_interference_min_m*1e6:.1f} um."
        )
    if s0 < min_static_safety_s0:
        violations.append(f"ISO 76 bearing static safety factor S0={s0:.2f} < {min_static_safety_s0:.2f}.")

    return BearingThermalFitAudit(
        axial_differential_expansion_m=delta_l_axial,
        inner_ring_centrifugal_growth_m=du_centrifugal,
        fit_clearance_margin_m=fit_margin,
        static_safety_factor_s0=s0,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def compute_rotor_inertias_kg_m2(
    stack_length_m: float,
    shaft_outer_radius_m: float,
    shaft_inner_radius_m: float,
    shaft_length_m: float,
    shaft_density_kg_m3: float,
    hub_inner_radius_m: float,
    hub_outer_radius_m: float,
    hub_density_kg_m3: float,
    magnet_inner_radius_m: float,
    magnet_outer_radius_m: float,
    magnet_density_kg_m3: float,
    magnet_fill_factor: float = 1.0,
    sleeve_inner_radius_m: float = 0.0,
    sleeve_outer_radius_m: float = 0.0,
    sleeve_density_kg_m3: float = 1580.0,
) -> RotorInertiaResult:
    """Compute exact hollow-cylinder polar J_p and transverse I_d mass moments of inertia."""
    if stack_length_m <= 0.0 or shaft_length_m <= 0.0 or not (0.0 < magnet_fill_factor <= 1.0):
        raise ValueError("stack_length_m, shaft_length_m > 0 and magnet_fill_factor in (0, 1] required.")

    def _cyl_inertia(r_in: float, r_out: float, length_m: float, rho: float) -> tuple[float, float, float]:
        if r_out <= r_in or rho <= 0.0 or length_m <= 0.0:
            return 0.0, 0.0, 0.0
        m = math.pi * (r_out**2 - r_in**2) * length_m * rho
        jp = 0.5 * m * (r_in**2 + r_out**2)
        id_t = (1.0 / 12.0) * m * (3.0 * (r_in**2 + r_out**2) + length_m**2)
        return m, jp, id_t

    m_s, jp_s, id_s = _cyl_inertia(shaft_inner_radius_m, shaft_outer_radius_m, shaft_length_m, shaft_density_kg_m3)
    m_h, jp_h, id_h = _cyl_inertia(hub_inner_radius_m, hub_outer_radius_m, stack_length_m, hub_density_kg_m3)
    m_m, jp_m, id_m = _cyl_inertia(
        magnet_inner_radius_m, magnet_outer_radius_m, stack_length_m, magnet_density_kg_m3 * magnet_fill_factor
    )
    m_sl, jp_sl, id_sl = _cyl_inertia(sleeve_inner_radius_m, sleeve_outer_radius_m, stack_length_m, sleeve_density_kg_m3)
    return RotorInertiaResult(
        j_polar_kg_m2=jp_s + jp_h + jp_m + jp_sl,
        i_transverse_kg_m2=id_s + id_h + id_m + id_sl,
        total_rotor_mass_kg=m_s + m_h + m_m + m_sl,
    )


# ---------------------------------------------------------------------------
# Hub-Web Flexibility, Multi-Body Gyroscopic Rotordynamics, Unbalance,
# Axial Hub Growth ("Belling") & Combined-Load Shrink-Fit Audits
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class HubWebStiffnessResult:
    """Analytical elastic stiffness of single or twin annular rotor-to-shaft hub webs."""

    web_count: int
    web_thickness_m: float
    web_axial_spacing_m: float
    lighten_fraction: float
    k_radial_n_m: float
    k_tilting_nm_rad: float
    k_axial_n_m: float
    k_torsional_nm_rad: float
    single_web_k_radial_n_m: float
    single_web_k_tilting_nm_rad: float
    single_web_k_axial_n_m: float
    single_web_k_torsional_nm_rad: float
    k_tilting_bending_only_nm_rad: float
    k_tilting_shear_only_nm_rad: float


@dataclass(frozen=True)
class BearingStiffnessSweepPoint:
    """Synchronous 1X critical speeds at one bearing radial stiffness value."""

    bearing_stiffness_n_m: float
    n_cr1_bw_rpm: float | None
    n_cr1_fw_rpm: float | None
    n_cr_tilting_bw_rpm: float | None
    n_cr_tilting_fw_rpm: float | None
    n_cr_min_rpm: float | None


@dataclass(frozen=True)
class CoupledRotordynamicsAudit:
    """Stepped Timoshenko shaft + gyroscopic rigid rotor coupled via flexible hub web(s)."""

    n_cr_trans_bw_rpm: float | None
    n_cr_trans_fw_rpm: float | None
    n_cr_tilting_bw_rpm: float | None
    n_cr_tilting_fw_rpm: float | None
    n_cr_trans_min_rpm: float | None
    n_cr_tilting_min_rpm: float | None
    n_cr_min_rpm: float
    n_cr_min_margin_ratio: float
    n_cr_tilting_margin_ratio: float | None
    governing_mode_label: str
    campbell_speeds_rpm: tuple[float, ...]
    campbell_modes_hz: dict[str, tuple[float, ...]]
    bearing_sweep_results: tuple[BearingStiffnessSweepPoint, ...]
    web_k_radial_total_n_m: float
    web_k_tilting_total_nm_rad: float
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class UnbalanceLoadCaseResult:
    """Synchronous unbalance response metrics for one balance grade and load type."""

    balance_grade_g_mm_s: float
    load_case: Literal["static", "couple", "combined"]
    speed_rpm: float
    unbalance_static_kg_m: float
    unbalance_couple_kg_m2: float
    bearing_load_max_n: float
    hub_end_runout_m: float
    rotor_tilt_rad: float
    web_radial_force_n: float
    web_tilting_moment_nm: float
    web_von_mises_stress_pa: float
    web_safety_factor: float


@dataclass(frozen=True)
class UnbalanceResponseAudit:
    """Static, couple, and combined synchronous unbalance audit with 2-plane balance validity."""

    cases: tuple[UnbalanceLoadCaseResult, ...]
    max_bearing_load_n: float
    max_hub_end_runout_m: float
    max_web_von_mises_stress_pa: float
    min_web_safety_factor: float
    max_couple_moment_nm: float
    dynamic_amplification_ratio: float
    n_cr_min_rpm: float
    low_speed_two_plane_valid: bool
    balance_validity_notes: tuple[str, ...]
    assumptions: tuple[AssumedProperty, ...]
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class InitialUnbalanceBudget:
    """Tolerance-stack estimate of as-built static and couple rotor unbalance."""

    static_rss_kg_m: float
    static_worst_case_kg_m: float
    couple_rss_kg_m2: float
    couple_worst_case_kg_m2: float
    equiv_iso_g_rss_mm_s: float
    equiv_iso_g_worst_mm_s: float
    correction_mass_per_plane_rss_kg: float
    correction_mass_per_plane_worst_kg: float
    contributors_static_kg_m: dict[str, float]
    contributors_couple_kg_m2: dict[str, float]
    assumptions: tuple[AssumedProperty, ...]


@dataclass(frozen=True)
class HubAxialGrowthCorner:
    """Axial hub radial-growth ("belling") profile and interface pressures at one (T, N) corner."""

    corner_name: str
    temp_c: float
    speed_rpm: float
    z_m: tuple[float, ...]
    u_hub_m: tuple[float, ...]
    u_hub_web_m: float
    u_hub_end_m: float
    belling_delta_m: float
    u_sleeve_out_web_m: float
    u_sleeve_out_end_m: float
    p_hub_magnet_web_pa: float
    p_hub_magnet_end_pa: float
    p_sleeve_contact_web_pa: float
    p_sleeve_contact_end_pa: float
    hub_axial_bend_stress_max_pa: float
    g_running_end_min_m: float | None
    end_dynamic_closure_pct: float | None


@dataclass(frozen=True)
class HubAxialGrowthAudit:
    """Axisymmetric cylindrical-shell hub radial-growth profile across cold/hot & speed corners."""

    corners: tuple[HubAxialGrowthCorner, ...]
    max_belling_delta_m: float
    max_u_sleeve_out_end_m: float
    min_p_hub_magnet_web_pa: float
    min_p_sleeve_contact_pa: float
    max_hub_axial_bend_stress_pa: float
    min_g_running_end_m: float | None
    max_dynamic_closure_pct: float | None
    violations: tuple[str, ...]
    passed: bool


@dataclass(frozen=True)
class ShrinkFitCombinedAudit:
    """Axisymmetric shrink-fit audit extended with couple bending, edge peaks & fretting check."""

    axisymmetric_audit: ShrinkFitAudit
    p_edge_max_pa: float
    p_edge_min_pa: float
    delta_p_bend_edge_pa: float
    tau_torsion_pa: float
    tau_radial_shear_pa: float
    slip_torque_min_nm: float
    slip_sf_combined: float
    edge_gapping: bool
    edge_slip_ratio: float
    fretting_risk_flagged: bool
    fretting_notes: tuple[str, ...]
    assumptions: tuple[AssumedProperty, ...]
    violations: tuple[str, ...]
    passed: bool


def _hub_web_z_centers(web_count: int, web_axial_spacing_m: float) -> tuple[float, ...]:
    """Return axial center coordinates (m) for equally spaced hub webs across outermost span."""
    if web_count == 1:
        return (0.0,)
    pitch = web_axial_spacing_m / (web_count - 1)
    return tuple(-0.5 * web_axial_spacing_m + i * pitch for i in range(web_count))


def evaluate_hub_web_stiffness(
    r_shaft_out_m: float,
    r_hub_in_m: float,
    web_thickness_m: float,
    web_youngs_modulus_pa: float,
    web_poisson: float = 0.30,
    web_count: int = 1,
    web_axial_spacing_m: float = 0.0,
    lighten_fraction: float = 0.0,
    include_shear_deformation: bool = True,
) -> HubWebStiffnessResult:
    """Compute exact analytical radial, tilting, axial, and torsional stiffness of hub web(s).

    Single-web radial stiffness uses the exact Kolosov-Muskhelishvili plane-stress ring
    solution for a rigid inner boundary translated relative to a rigid outer boundary.
    Tilting and axial stiffnesses use exact clamped-clamped Kirchhoff annular plate
    formulas in series with Mindlin transverse shear deformation (ks = 5/6).
    """
    if not (0.0 < r_shaft_out_m < r_hub_in_m):
        raise ValueError("Radii must satisfy 0 < r_shaft_out_m < r_hub_in_m.")
    if web_thickness_m <= 0.0 or web_youngs_modulus_pa <= 0.0:
        raise ValueError("web_thickness_m and web_youngs_modulus_pa must be > 0.")
    if not (0.0 <= web_poisson < 0.5):
        raise ValueError("web_poisson must be in [0, 0.5).")
    if web_count < 1:
        raise ValueError("web_count must be >= 1.")
    if not (0.0 <= lighten_fraction < 0.85):
        raise ValueError("lighten_fraction must be in [0, 0.85).")
    if web_count >= 2:
        pitch = web_axial_spacing_m / (web_count - 1)
        if pitch <= web_thickness_m:
            raise ValueError(
                f"Adjacent web center pitch ({pitch:.5f} m for web_count={web_count}, "
                f"span={web_axial_spacing_m:.5f} m) must exceed web_thickness_m "
                f"({web_thickness_m:.5f} m)."
            )

    a = r_shaft_out_m
    b = r_hub_in_m
    t = web_thickness_m
    e_mod = web_youngs_modulus_pa
    nu = web_poisson
    g_mod = e_mod / (2.0 * (1.0 + nu))
    d_plate = e_mod * (t**3) / (12.0 * (1.0 - nu**2))
    kappa = (3.0 - nu) / (1.0 + nu)
    ks = 5.0 / 6.0
    ln_ba = math.log(b / a)
    b2_minus_a2 = b**2 - a**2
    b2_plus_a2 = b**2 + a**2

    # Lightening hole knockdown factors: membrane/shear ~ (1 - f), plate bending ~ (1 - f)^1.5
    kd_mem = 1.0 - lighten_fraction
    kd_bend = (1.0 - lighten_fraction) ** 1.5

    # 1. Kolosov-Muskhelishvili exact plane-stress radial translation stiffness
    denom_r = kappa * ln_ba - (1.0 / kappa) * (b2_minus_a2 / b2_plus_a2)
    k_r1 = kd_mem * (2.0 * math.pi * g_mod * t * (1.0 + kappa) / denom_r)

    # 2. Clamped-clamped Kirchhoff tilting + Mindlin shear
    denom_th_b = ln_ba - (b2_minus_a2 / b2_plus_a2)
    k_th_bend = kd_bend * (4.0 * math.pi * d_plate / denom_th_b)
    k_th_shear = kd_mem * (2.0 * math.pi * ks * g_mod * t * (a**2 * b**2) / b2_minus_a2)
    k_th1 = (
        1.0 / ((1.0 / k_th_bend) + (1.0 / k_th_shear))
        if include_shear_deformation
        else k_th_bend
    )

    # 3. Clamped-clamped Kirchhoff axial + Mindlin shear
    denom_z_b = b2_minus_a2 - (4.0 * a**2 * b**2 / b2_minus_a2) * (ln_ba**2)
    k_z_bend = kd_bend * (16.0 * math.pi * d_plate / denom_z_b)
    k_z_shear = kd_mem * (2.0 * math.pi * ks * g_mod * t / ln_ba)
    k_z1 = (
        1.0 / ((1.0 / k_z_bend) + (1.0 / k_z_shear))
        if include_shear_deformation
        else k_z_bend
    )

    # 4. Exact annular disc torsional stiffness
    k_tor1 = kd_mem * (4.0 * math.pi * g_mod * t * (a**2 * b**2) / b2_minus_a2)

    if web_count == 1:
        k_r_tot = k_r1
        k_th_tot = k_th1
        k_z_tot = k_z1
        k_tor_tot = k_tor1
        spacing_eff = 0.0
    else:
        spacing_eff = web_axial_spacing_m
        z_centers = _hub_web_z_centers(web_count, spacing_eff)
        k_r_tot = float(web_count) * k_r1
        k_z_tot = float(web_count) * k_z1
        k_tor_tot = float(web_count) * k_tor1
        # Exact parallel-axis couple sum across equally spaced webs (reduces to 0.5*K_r1*s^2 for n=2)
        k_th_tot = float(web_count) * k_th1 + k_r1 * sum(zc**2 for zc in z_centers)

    return HubWebStiffnessResult(
        web_count=web_count,
        web_thickness_m=t,
        web_axial_spacing_m=spacing_eff,
        lighten_fraction=lighten_fraction,
        k_radial_n_m=k_r_tot,
        k_tilting_nm_rad=k_th_tot,
        k_axial_n_m=k_z_tot,
        k_torsional_nm_rad=k_tor_tot,
        single_web_k_radial_n_m=k_r1,
        single_web_k_tilting_nm_rad=k_th1,
        single_web_k_axial_n_m=k_z1,
        single_web_k_torsional_nm_rad=k_tor1,
        k_tilting_bending_only_nm_rad=k_th_bend,
        k_tilting_shear_only_nm_rad=k_th_shear,
    )


def _timoshenko_beam_element_matrices(
    length_m: float,
    d_out_m: float,
    d_in_m: float,
    e_pa: float,
    rho_kg_m3: float,
    nu: float,
    include_shear: bool = True,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Build 4x4 Timoshenko beam element (K_e, M_e, G_e) for complex DOFs [u1, phi1, u2, phi2]."""
    ell = length_m
    area = 0.25 * math.pi * (d_out_m**2 - d_in_m**2)
    i_area = (math.pi / 64.0) * (d_out_m**4 - d_in_m**4)
    g_pa = e_pa / (2.0 * (1.0 + nu))
    m_ratio = d_in_m / d_out_m
    kappa = (
        6.0
        * (1.0 + nu)
        * ((1.0 + m_ratio**2) ** 2)
        / (
            (7.0 + 6.0 * nu) * ((1.0 + m_ratio**2) ** 2)
            + (20.0 + 12.0 * nu) * (m_ratio**2)
        )
    )
    phi = (12.0 * e_pa * i_area) / (kappa * g_pa * area * ell**2) if include_shear else 0.0
    ei = e_pa * i_area
    p1 = 1.0 + phi

    # Stiffness matrix K_e
    k_fac = ei / (p1 * ell**3)
    k_e = k_fac * np.array(
        [
            [12.0, 6.0 * ell, -12.0, 6.0 * ell],
            [6.0 * ell, (4.0 + phi) * ell**2, -6.0 * ell, (2.0 - phi) * ell**2],
            [-12.0, -6.0 * ell, 12.0, -6.0 * ell],
            [6.0 * ell, (2.0 - phi) * ell**2, -6.0 * ell, (4.0 + phi) * ell**2],
        ],
        dtype=float,
    )

    # Consistent translational mass matrix M_t (Przemieniecki / Friswell et al.)
    mt_fac = (rho_kg_m3 * area * ell) / (840.0 * p1**2)
    mt_11 = 312.0 + 588.0 * phi + 280.0 * phi**2
    mt_12 = (44.0 + 77.0 * phi + 35.0 * phi**2) * ell
    mt_13 = 108.0 + 252.0 * phi + 140.0 * phi**2
    mt_14 = -(26.0 + 63.0 * phi + 35.0 * phi**2) * ell
    mt_22 = (8.0 + 14.0 * phi + 7.0 * phi**2) * ell**2
    mt_24 = -(6.0 + 14.0 * phi + 7.0 * phi**2) * ell**2
    m_t = mt_fac * np.array(
        [
            [mt_11, mt_12, mt_13, mt_14],
            [mt_12, mt_22, -mt_14, mt_24],
            [mt_13, -mt_14, mt_11, -mt_12],
            [mt_14, mt_24, -mt_12, mt_22],
        ],
        dtype=float,
    )

    # Consistent rotary inertia matrix M_r (and gyroscopic matrix G_e = 2 * M_r for circular shaft)
    mr_fac = (rho_kg_m3 * i_area) / (30.0 * ell * p1**2)
    mr_11 = 36.0
    mr_12 = (3.0 - 15.0 * phi) * ell
    mr_22 = (4.0 + 5.0 * phi + 10.0 * phi**2) * ell**2
    mr_24 = (-1.0 - 5.0 * phi + 5.0 * phi**2) * ell**2
    m_r = mr_fac * np.array(
        [
            [mr_11, mr_12, -mr_11, mr_12],
            [mr_12, mr_22, -mr_12, mr_24],
            [-mr_11, -mr_12, mr_11, -mr_12],
            [mr_12, mr_24, -mr_12, mr_22],
        ],
        dtype=float,
    )
    m_e = m_t + m_r
    g_e = 2.0 * m_r
    return k_e, m_e, g_e


def _assemble_coupled_rotor_system(
    *,
    bearing_span_m: float,
    bearing_radial_stiffness_n_m: float,
    shaft_outer_diameter_m: float,
    shaft_inner_diameter_m: float,
    shaft_youngs_modulus_pa: float,
    shaft_density_kg_m3: float,
    rotor_body_mass_kg: float,
    rotor_polar_inertia_kg_m2: float,
    rotor_transverse_inertia_kg_m2: float,
    web_z_positions_m: Sequence[float],
    web_k_radial_each_n_m: float,
    web_k_tilting_each_nm_rad: float,
    shaft_poisson: float = 0.30,
    bearing_journal_diameter_m: float | None = None,
    center_section_length_m: float | None = None,
    hub_length_m: float | None = None,
    include_timoshenko_shear: bool = True,
    n_elem_min: int = 12,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, object]]:
    """Assemble real symmetric (M, K, G) for complex isotropic Timoshenko shaft + rigid rotor body.

    Equation of motion in complex coordinate q = q_x + j*q_y (free whirl q = v*exp(j*omega*t)):
        M * q_ddot - j * Omega * G * q_dot + K * q = F
    Substituting q = v*exp(j*omega*t) yields quadratic eigenproblem:
        (-omega^2 * M + omega * Omega * G + K) * v = 0
    where omega > 0 is forward whirl (FW) and omega < 0 is backward whirl (BW).
    """
    half_span = 0.5 * bearing_span_m
    is_stepped = (
        bearing_journal_diameter_m is not None
        and bearing_journal_diameter_m < shaft_outer_diameter_m - 1e-9
    )
    if is_stepped:
        assert bearing_journal_diameter_m is not None
        if bearing_journal_diameter_m <= shaft_inner_diameter_m:
            raise ValueError("bearing_journal_diameter_m must exceed shaft_inner_diameter_m.")
        l_center = (
            center_section_length_m
            if center_section_length_m is not None
            else min(bearing_span_m, (hub_length_m if hub_length_m is not None else 0.5 * bearing_span_m) + 0.02)
        )
        half_c = 0.5 * min(l_center, bearing_span_m)
    else:
        half_c = half_span

    # Key axial coordinates that must appear as exact nodes
    key_pts = {-half_span, 0.0, half_span}
    if is_stepped and 1e-5 < half_c < half_span - 1e-5:
        key_pts.add(-half_c)
        key_pts.add(half_c)
    for zw in web_z_positions_m:
        if not (-half_span + 1e-6 <= zw <= half_span - 1e-6):
            raise ValueError(f"Web axial position {zw:.5f} m lies outside bearing span.")
        key_pts.add(float(zw))

    sorted_keys = sorted(key_pts)
    dz_max = bearing_span_m / max(n_elem_min, 4)
    z_list: list[float] = [sorted_keys[0]]
    for z0, z1 in zip(sorted_keys[:-1], sorted_keys[1:]):
        seg = z1 - z0
        if seg < 1e-9:
            continue
        n_sub = max(1, int(math.ceil(seg / dz_max)))
        for s_idx in range(1, n_sub + 1):
            z_list.append(z0 + seg * (s_idx / n_sub))
    z_nodes = np.array(z_list, dtype=float)
    n_nodes = len(z_nodes)
    # Append 2 DOFs for the separate rigid rotor body: [u_rotor, phi_rotor]
    idx_rotor_u = 2 * n_nodes
    idx_rotor_phi = 2 * n_nodes + 1
    n_dof = 2 * n_nodes + 2

    m_mat = np.zeros((n_dof, n_dof), dtype=float)
    k_mat = np.zeros((n_dof, n_dof), dtype=float)
    g_mat = np.zeros((n_dof, n_dof), dtype=float)

    for e_idx in range(n_nodes - 1):
        z0 = float(z_nodes[e_idx])
        z1 = float(z_nodes[e_idx + 1])
        z_mid = 0.5 * (z0 + z1)
        d_out = (
            float(bearing_journal_diameter_m)
            if (is_stepped and bearing_journal_diameter_m is not None and abs(z_mid) > half_c + 1e-9)
            else shaft_outer_diameter_m
        )
        k_e, m_e, g_e = _timoshenko_beam_element_matrices(
            length_m=z1 - z0,
            d_out_m=d_out,
            d_in_m=shaft_inner_diameter_m,
            e_pa=shaft_youngs_modulus_pa,
            rho_kg_m3=shaft_density_kg_m3,
            nu=shaft_poisson,
            include_shear=include_timoshenko_shear,
        )
        dofs = [2 * e_idx, 2 * e_idx + 1, 2 * e_idx + 2, 2 * e_idx + 3]
        for a in range(4):
            for b in range(4):
                m_mat[dofs[a], dofs[b]] += m_e[a, b]
                k_mat[dofs[a], dofs[b]] += k_e[a, b]
                g_mat[dofs[a], dofs[b]] += g_e[a, b]

    # Bearings at ends
    brg_nodes = (0, n_nodes - 1)
    for bn in brg_nodes:
        k_mat[2 * bn, 2 * bn] += bearing_radial_stiffness_n_m

    # Separate rigid rotor body mass, transverse inertia I_d, and polar inertia I_p
    m_mat[idx_rotor_u, idx_rotor_u] += rotor_body_mass_kg
    m_mat[idx_rotor_phi, idx_rotor_phi] += rotor_transverse_inertia_kg_m2
    g_mat[idx_rotor_phi, idx_rotor_phi] += rotor_polar_inertia_kg_m2

    # Web spring couplings: 0.5 * K_r * (u_s - (u_r + z_w * phi_r))^2 + 0.5 * K_th * (phi_s - phi_r)^2
    web_node_indices: list[int] = []
    for zw in web_z_positions_m:
        ni = int(np.argmin(np.abs(z_nodes - float(zw))))
        web_node_indices.append(ni)
        zw_exact = float(z_nodes[ni])
        idx_su = 2 * ni
        idx_sp = 2 * ni + 1
        # Radial spring vector c_r: c_r^T q = u_s - u_r - z_w * phi_r
        c_r = np.zeros(n_dof, dtype=float)
        c_r[idx_su] = 1.0
        c_r[idx_rotor_u] = -1.0
        c_r[idx_rotor_phi] = -zw_exact
        k_mat += web_k_radial_each_n_m * np.outer(c_r, c_r)
        # Tilting spring vector c_th: c_th^T q = phi_s - phi_r
        c_th = np.zeros(n_dof, dtype=float)
        c_th[idx_sp] = 1.0
        c_th[idx_rotor_phi] = -1.0
        k_mat += web_k_tilting_each_nm_rad * np.outer(c_th, c_th)

    meta: dict[str, object] = {
        "z_nodes": z_nodes,
        "n_nodes": n_nodes,
        "brg_nodes": brg_nodes,
        "web_node_indices": tuple(web_node_indices),
        "web_z_positions_m": tuple(float(z_nodes[i]) for i in web_node_indices),
        "idx_rotor_u": idx_rotor_u,
        "idx_rotor_phi": idx_rotor_phi,
        "n_dof": n_dof,
    }
    return m_mat, k_mat, g_mat, meta


def _solve_whirl_modes(
    m_mat: np.ndarray,
    k_mat: np.ndarray,
    g_mat: np.ndarray,
    omega_spin_rad_s: float,
    idx_rotor_phi: int,
    n_pairs: int = 2,
) -> list[tuple[float, str, str]]:
    """Solve lowest BW/FW whirl modes returning sorted list of (freq_rad_s, whirl_dir, mode_kind)."""
    n_dof = m_mat.shape[0]
    # (-omega^2 M + omega Omega G + K) v = 0 -> linearize with w = omega * v:
    # [[0, I], [K, Omega G]] [v; w] = omega [[I, 0], [0, M]] [v; w]
    a_mat = np.zeros((2 * n_dof, 2 * n_dof), dtype=float)
    b_mat = np.zeros((2 * n_dof, 2 * n_dof), dtype=float)
    eye = np.eye(n_dof, dtype=float)
    a_mat[:n_dof, n_dof:] = eye
    a_mat[n_dof:, :n_dof] = k_mat
    a_mat[n_dof:, n_dof:] = omega_spin_rad_s * g_mat
    b_mat[:n_dof, :n_dof] = eye
    b_mat[n_dof:, n_dof:] = m_mat

    eigvals, eigvecs = scipy_eig(a_mat, b_mat)
    modes: list[tuple[float, str, str]] = []
    # Mask of rotational vs translational DOFs
    rot_mask = np.zeros(n_dof, dtype=bool)
    rot_mask[1::2] = True  # all phi DOFs including idx_rotor_phi
    trans_mask = ~rot_mask

    for idx, lam in enumerate(eigvals):
        if not np.isfinite(lam):
            continue
        omega_r = float(np.real(lam))
        if abs(omega_r) < 1e-3:
            continue
        v = np.real(eigvecs[:n_dof, idx])
        # Classify translational vs tilting using weighted KE fraction
        diag_m = np.diag(m_mat)
        ke_rot = float(np.sum(diag_m[rot_mask] * (v[rot_mask] ** 2)))
        ke_trans = float(np.sum(diag_m[trans_mask] * (v[trans_mask] ** 2)))
        # Also detect rotor-tilting dominated modes directly via phi_r * L_char vs u_r
        kind = "tilting" if ke_rot >= ke_trans else "translational"
        whirl = "FW" if omega_r > 0.0 else "BW"
        modes.append((abs(omega_r), whirl, kind))

    modes.sort(key=lambda item: item[0])
    return modes[: max(2 * n_pairs, 8)]


def _find_1x_critical_speeds(
    m_mat: np.ndarray,
    k_mat: np.ndarray,
    g_mat: np.ndarray,
    idx_rotor_phi: int,
    max_rpm: float,
) -> tuple[float | None, float | None, float | None, float | None]:
    """Compute exact 1X synchronous critical speeds: (trans_bw, trans_fw, tilt_bw, tilt_fw)."""
    # At synchronous whirl omega = s * Omega (s = +1 FW, s = -1 BW):
    # (-Omega^2 * (M - s * G) + K) v = 0 -> generalized symmetric eigenproblem K v = Omega^2 (M - s * G) v
    n_dof = m_mat.shape[0]
    rot_mask = np.zeros(n_dof, dtype=bool)
    rot_mask[1::2] = True
    trans_mask = ~rot_mask
    diag_m = np.diag(m_mat)

    def _sync_modes(sign: float) -> tuple[float | None, float | None]:
        m_eff = m_mat - sign * g_mat
        eigvals, eigvecs = scipy_eig(k_mat, m_eff)
        trans_list: list[float] = []
        tilt_list: list[float] = []
        for idx, lam in enumerate(eigvals):
            if not np.isfinite(lam) or abs(np.imag(lam)) > 1e-4 * max(1.0, abs(np.real(lam))):
                continue
            lr = float(np.real(lam))
            if lr <= 1e-3:
                continue
            rpm = math.sqrt(lr) * 60.0 / (2.0 * math.pi)
            if rpm > max(max_rpm * 5.0, 2.0e5):
                continue
            v = np.real(eigvecs[:, idx])
            ke_rot = float(np.sum(diag_m[rot_mask] * (v[rot_mask] ** 2)))
            ke_trans = float(np.sum(diag_m[trans_mask] * (v[trans_mask] ** 2)))
            if ke_rot >= ke_trans:
                tilt_list.append(rpm)
            else:
                trans_list.append(rpm)
        return (min(trans_list) if trans_list else None, min(tilt_list) if tilt_list else None)

    trans_bw, tilt_bw = _sync_modes(-1.0)
    trans_fw, tilt_fw = _sync_modes(+1.0)
    return trans_bw, trans_fw, tilt_bw, tilt_fw


def evaluate_coupled_rotor_rotordynamics(
    *,
    bearing_span_m: float,
    bearing_radial_stiffness_n_m: float,
    shaft_outer_diameter_m: float,
    shaft_inner_diameter_m: float,
    shaft_youngs_modulus_pa: float,
    shaft_density_kg_m3: float,
    rotor_body_mass_kg: float,
    rotor_polar_inertia_kg_m2: float,
    rotor_transverse_inertia_kg_m2: float,
    n_overspeed_rpm: float,
    web_stiffness: HubWebStiffnessResult | None = None,
    web_k_radial_n_m: float | None = None,
    web_k_tilting_nm_rad: float | None = None,
    web_count: int = 1,
    web_axial_spacing_m: float = 0.0,
    shaft_poisson: float = 0.30,
    bearing_journal_diameter_m: float | None = None,
    center_section_length_m: float | None = None,
    hub_length_m: float | None = None,
    include_timoshenko_shear: bool = True,
    rigid_attachment: bool = False,
    critical_speed_margin_min: float = 1.30,
    max_campbell_rpm: float | None = None,
    n_campbell_points: int = 13,
    bearing_stiffness_sweep_n_m: Sequence[float] | None = None,
) -> CoupledRotordynamicsAudit:
    """Evaluate Campbell diagram, 1X BW/FW translational & tilting critical speeds, and bearing sweep."""
    if bearing_span_m <= 0.0 or bearing_radial_stiffness_n_m <= 0.0 or n_overspeed_rpm <= 0.0:
        raise ValueError("bearing_span_m, bearing_radial_stiffness_n_m, and n_overspeed_rpm must be > 0.")
    if rotor_body_mass_kg <= 0.0 or rotor_polar_inertia_kg_m2 <= 0.0 or rotor_transverse_inertia_kg_m2 <= 0.0:
        raise ValueError("Rotor body mass and moments of inertia must be > 0.")

    if rigid_attachment:
        wc_eff = 1
        zw_positions: tuple[float, ...] = (0.0,)
        # High penalty relative to typical shaft/bearing stiffness without causing QZ ill-conditioning
        k_scale = max(1.0, bearing_radial_stiffness_n_m / 1.0e8)
        kr_each = 1.0e12 * k_scale
        kth_each = 1.0e10 * k_scale
        kr_tot = kr_each
        kth_tot = kth_each
    elif web_stiffness is not None:
        wc_eff = int(web_stiffness.web_count)
        zw_positions = _hub_web_z_centers(wc_eff, web_stiffness.web_axial_spacing_m)
        kr_each = web_stiffness.single_web_k_radial_n_m
        kth_each = web_stiffness.single_web_k_tilting_nm_rad
        kr_tot = web_stiffness.k_radial_n_m
        kth_tot = web_stiffness.k_tilting_nm_rad
    else:
        if web_k_radial_n_m is None or web_k_tilting_nm_rad is None:
            raise ValueError(
                "Provide web_stiffness, explicit (web_k_radial_n_m, web_k_tilting_nm_rad), "
                "or set rigid_attachment=True."
            )
        wc_eff = int(web_count)
        if wc_eff < 1:
            raise ValueError("web_count must be >= 1.")
        if wc_eff >= 2:
            if web_axial_spacing_m <= 0.0:
                raise ValueError(f"web_axial_spacing_m > 0 required for web_count={wc_eff}.")
            zw_positions = _hub_web_z_centers(wc_eff, web_axial_spacing_m)
            kr_each = web_k_radial_n_m / float(wc_eff)
            kth_each = web_k_tilting_nm_rad / float(wc_eff)
        else:
            zw_positions = (0.0,)
            kr_each = web_k_radial_n_m
            kth_each = web_k_tilting_nm_rad
        kr_tot = web_k_radial_n_m
        kth_tot = web_k_tilting_nm_rad

    camp_max = max_campbell_rpm if max_campbell_rpm is not None else max(1.5 * n_overspeed_rpm, 30000.0)
    m_mat, k_mat, g_mat, meta = _assemble_coupled_rotor_system(
        bearing_span_m=bearing_span_m,
        bearing_radial_stiffness_n_m=bearing_radial_stiffness_n_m,
        shaft_outer_diameter_m=shaft_outer_diameter_m,
        shaft_inner_diameter_m=shaft_inner_diameter_m,
        shaft_youngs_modulus_pa=shaft_youngs_modulus_pa,
        shaft_density_kg_m3=shaft_density_kg_m3,
        rotor_body_mass_kg=rotor_body_mass_kg,
        rotor_polar_inertia_kg_m2=rotor_polar_inertia_kg_m2,
        rotor_transverse_inertia_kg_m2=rotor_transverse_inertia_kg_m2,
        web_z_positions_m=zw_positions,
        web_k_radial_each_n_m=kr_each,
        web_k_tilting_each_nm_rad=kth_each,
        shaft_poisson=shaft_poisson,
        bearing_journal_diameter_m=bearing_journal_diameter_m,
        center_section_length_m=center_section_length_m,
        hub_length_m=hub_length_m,
        include_timoshenko_shear=include_timoshenko_shear,
    )
    idx_rotor_phi = int(meta["idx_rotor_phi"])  # type: ignore[arg-type]

    trans_bw, trans_fw, tilt_bw, tilt_fw = _find_1x_critical_speeds(
        m_mat, k_mat, g_mat, idx_rotor_phi, camp_max
    )
    # Build Campbell diagram curves for lowest 4 modes
    speeds = np.linspace(0.0, camp_max, max(3, n_campbell_points))
    curve_lists: list[list[float]] = [[], [], [], []]
    for rpm in speeds:
        omega_s = float(rpm) * 2.0 * math.pi / 60.0
        ms = _solve_whirl_modes(m_mat, k_mat, g_mat, omega_s, idx_rotor_phi, n_pairs=2)
        for j in range(4):
            freq_hz = ms[j][0] / (2.0 * math.pi) if j < len(ms) else float("nan")
            curve_lists[j].append(freq_hz)
    campbell_modes_hz = {
        f"mode_{j + 1}": tuple(curve_lists[j]) for j in range(4)
    }

    trans_cands = [v for v in (trans_bw, trans_fw) if v is not None]
    tilt_cands = [v for v in (tilt_bw, tilt_fw) if v is not None]
    n_trans_min = min(trans_cands) if trans_cands else None
    n_tilt_min = min(tilt_cands) if tilt_cands else None

    labeled: list[tuple[float, str]] = []
    if trans_bw is not None:
        labeled.append((trans_bw, "translational_BW"))
    if trans_fw is not None:
        labeled.append((trans_fw, "translational_FW"))
    if tilt_bw is not None:
        labeled.append((tilt_bw, "tilting_BW"))
    if tilt_fw is not None:
        labeled.append((tilt_fw, "tilting_FW"))
    if not labeled:
        raise ValueError("Failed to extract any synchronous critical speeds.")
    n_cr_min, gov_label = min(labeled, key=lambda x: x[0])
    min_margin = n_cr_min / n_overspeed_rpm
    tilt_margin = (n_tilt_min / n_overspeed_rpm) if n_tilt_min is not None else None

    # Bearing stiffness sensitivity sweep
    sweep_vals = (
        tuple(float(v) for v in bearing_stiffness_sweep_n_m)
        if bearing_stiffness_sweep_n_m is not None
        else (0.5 * bearing_radial_stiffness_n_m, bearing_radial_stiffness_n_m, 2.0 * bearing_radial_stiffness_n_m)
    )
    sweep_results: list[BearingStiffnessSweepPoint] = []
    brg_nodes = meta["brg_nodes"]  # type: ignore[assignment]
    for kb in sweep_vals:
        k_sw = k_mat.copy()
        dk = kb - bearing_radial_stiffness_n_m
        for bn in brg_nodes:  # type: ignore[attr-defined]
            k_sw[2 * bn, 2 * bn] += dk
        tbw, tfw, lbw, lfw = _find_1x_critical_speeds(m_mat, k_sw, g_mat, idx_rotor_phi, camp_max)
        cands = [v for v in (tbw, tfw, lbw, lfw) if v is not None]
        sweep_results.append(
            BearingStiffnessSweepPoint(
                bearing_stiffness_n_m=kb,
                n_cr1_bw_rpm=tbw,
                n_cr1_fw_rpm=tfw,
                n_cr_tilting_bw_rpm=lbw,
                n_cr_tilting_fw_rpm=lfw,
                n_cr_min_rpm=min(cands) if cands else None,
            )
        )

    violations: list[str] = []
    if n_trans_min is not None and (n_trans_min / n_overspeed_rpm) < critical_speed_margin_min:
        violations.append(
            f"Lowest translational critical speed {n_trans_min:.0f} rpm "
            f"({n_trans_min / n_overspeed_rpm:.2f}x N_overspeed) < {critical_speed_margin_min:.2f}x."
        )
    if n_tilt_min is not None and (n_tilt_min / n_overspeed_rpm) < critical_speed_margin_min:
        violations.append(
            f"Lowest tilting (conical) critical speed {n_tilt_min:.0f} rpm "
            f"({n_tilt_min / n_overspeed_rpm:.2f}x N_overspeed) < {critical_speed_margin_min:.2f}x."
        )

    return CoupledRotordynamicsAudit(
        n_cr_trans_bw_rpm=trans_bw,
        n_cr_trans_fw_rpm=trans_fw,
        n_cr_tilting_bw_rpm=tilt_bw,
        n_cr_tilting_fw_rpm=tilt_fw,
        n_cr_trans_min_rpm=n_trans_min,
        n_cr_tilting_min_rpm=n_tilt_min,
        n_cr_min_rpm=n_cr_min,
        n_cr_min_margin_ratio=min_margin,
        n_cr_tilting_margin_ratio=tilt_margin,
        governing_mode_label=gov_label,
        campbell_speeds_rpm=tuple(float(s) for s in speeds),
        campbell_modes_hz=campbell_modes_hz,
        bearing_sweep_results=tuple(sweep_results),
        web_k_radial_total_n_m=kr_tot,
        web_k_tilting_total_nm_rad=kth_tot,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def evaluate_unbalance_and_balancing(
    *,
    bearing_span_m: float,
    bearing_radial_stiffness_n_m: float,
    shaft_outer_diameter_m: float,
    shaft_inner_diameter_m: float,
    shaft_youngs_modulus_pa: float,
    shaft_density_kg_m3: float,
    rotor_body_mass_kg: float,
    rotor_polar_inertia_kg_m2: float,
    rotor_transverse_inertia_kg_m2: float,
    hub_length_m: float,
    correction_plane_span_m: float,
    r_hub_in_m: float,
    web_stiffness: HubWebStiffnessResult,
    web_yield_strength_pa: float,
    n_max_rpm: float,
    n_overspeed_rpm: float,
    balance_grades_g_mm_s: Sequence[float] = (2.5, 1.0),
    speeds_rpm: Sequence[float] | None = None,
    modal_damping_ratio: float | None = None,
    shaft_poisson: float = 0.30,
    bearing_journal_diameter_m: float | None = None,
    center_section_length_m: float | None = None,
    include_timoshenko_shear: bool = True,
    web_safety_factor_min: float = 1.25,
) -> UnbalanceResponseAudit:
    """Compute synchronous static, couple, and combined unbalance response and balance validity."""
    if correction_plane_span_m <= 0.0 or hub_length_m <= 0.0:
        raise ValueError("correction_plane_span_m and hub_length_m must be > 0.")
    if web_yield_strength_pa <= 0.0 or n_max_rpm <= 0.0 or n_overspeed_rpm < n_max_rpm:
        raise ValueError("Need web_yield_strength_pa > 0 and 0 < n_max_rpm <= n_overspeed_rpm.")

    assumptions: list[AssumedProperty] = []
    if modal_damping_ratio is None:
        zeta, a_z = assumed_constant("rotor_modal_damping_ratio")
        assumptions.append(a_z)
    else:
        zeta = float(modal_damping_ratio)
    if not (0.0 < zeta < 1.0):
        raise ValueError("modal_damping_ratio must be in (0, 1).")

    zw_positions: tuple[float, ...] = _hub_web_z_centers(
        web_stiffness.web_count, web_stiffness.web_axial_spacing_m
    )
    m_mat, k_mat, g_mat, meta = _assemble_coupled_rotor_system(
        bearing_span_m=bearing_span_m,
        bearing_radial_stiffness_n_m=bearing_radial_stiffness_n_m,
        shaft_outer_diameter_m=shaft_outer_diameter_m,
        shaft_inner_diameter_m=shaft_inner_diameter_m,
        shaft_youngs_modulus_pa=shaft_youngs_modulus_pa,
        shaft_density_kg_m3=shaft_density_kg_m3,
        rotor_body_mass_kg=rotor_body_mass_kg,
        rotor_polar_inertia_kg_m2=rotor_polar_inertia_kg_m2,
        rotor_transverse_inertia_kg_m2=rotor_transverse_inertia_kg_m2,
        web_z_positions_m=zw_positions,
        web_k_radial_each_n_m=web_stiffness.single_web_k_radial_n_m,
        web_k_tilting_each_nm_rad=web_stiffness.single_web_k_tilting_nm_rad,
        shaft_poisson=shaft_poisson,
        bearing_journal_diameter_m=bearing_journal_diameter_m,
        center_section_length_m=center_section_length_m,
        hub_length_m=hub_length_m,
        include_timoshenko_shear=include_timoshenko_shear,
    )
    idx_ru = int(meta["idx_rotor_u"])  # type: ignore[arg-type]
    idx_rp = int(meta["idx_rotor_phi"])  # type: ignore[arg-type]
    brg_nodes = meta["brg_nodes"]  # type: ignore[assignment]
    web_nodes = meta["web_node_indices"]  # type: ignore[assignment]
    web_zs = meta["web_z_positions_m"]  # type: ignore[assignment]
    n_dof = int(meta["n_dof"])  # type: ignore[arg-type]

    # Exact modal damping matrix C = M * Phi * diag(2*zeta*omega_i) * Phi^T * M (symmetric)
    w2, phi_mat = scipy_eig(k_mat, m_mat)
    w2_r = np.maximum(np.real(w2), 0.0)
    phi_r = np.real(phi_mat)
    # Mass-normalize each mode
    m_norms = np.sqrt(np.maximum(np.einsum("ij,ik,kj->j", phi_r, m_mat, phi_r), 1e-30))
    phi_n = phi_r / m_norms[np.newaxis, :]
    c_diag = 2.0 * zeta * np.sqrt(w2_r)
    m_phi = m_mat @ phi_n
    c_mat = (m_phi * c_diag[np.newaxis, :]) @ m_phi.T

    # Synchronous critical speed summary
    tbw, tfw, lbw, lfw = _find_1x_critical_speeds(m_mat, k_mat, g_mat, idx_rp, max(1.5 * n_overspeed_rpm, 30000.0))
    all_cr = [v for v in (tbw, tfw, lbw, lfw) if v is not None]
    n_cr_min = min(all_cr) if all_cr else float("inf")

    eval_speeds = tuple(float(s) for s in speeds_rpm) if speeds_rpm is not None else (n_max_rpm, n_overspeed_rpm)
    omega_max = n_max_rpm * 2.0 * math.pi / 60.0
    a_inner = 0.5 * shaft_outer_diameter_m
    t_web = web_stiffness.web_thickness_m
    kd_mem = 1.0 - web_stiffness.lighten_fraction

    results: list[UnbalanceLoadCaseResult] = []
    for grade in balance_grades_g_mm_s:
        if grade < 0.0:
            raise ValueError("balance_grades_g_mm_s entries must be >= 0.")
        u_per = rotor_body_mass_kg * (grade / 1000.0) / omega_max
        for spd in eval_speeds:
            omega = spd * 2.0 * math.pi / 60.0
            dyn_mat = (k_mat - (omega**2) * (m_mat - g_mat)) + 1j * omega * c_mat
            load_defs = (
                ("static", u_per, 0.0),
                ("couple", 0.0, 0.5 * u_per * correction_plane_span_m),
                ("combined", 0.5 * u_per, 0.5 * u_per * correction_plane_span_m),
            )
            for lcase, u_stat, u_coup in load_defs:
                f_vec = np.zeros(n_dof, dtype=complex)
                f_vec[idx_ru] = u_stat * (omega**2)
                f_vec[idx_rp] = u_coup * (omega**2)
                q = np.linalg.solve(dyn_mat, f_vec)
                u_brg_max = max(abs(q[2 * bn]) for bn in brg_nodes)  # type: ignore[attr-defined]
                f_brg_max = bearing_radial_stiffness_n_m * u_brg_max
                u_r = q[idx_ru]
                phi_r_val = q[idx_rp]
                end_plus = abs(u_r + 0.5 * hub_length_m * phi_r_val)
                end_minus = abs(u_r - 0.5 * hub_length_m * phi_r_val)
                runout_end = max(end_plus, end_minus)
                if lcase == "combined":
                    # Check worst-case phase opposition (static + couple at same end)
                    runout_end = abs(u_r) + 0.5 * hub_length_m * abs(phi_r_val)

                f_web_max = 0.0
                m_web_max = 0.0
                for wn, zw in zip(web_nodes, web_zs):  # type: ignore[arg-type]
                    du_w = q[2 * wn] - (u_r + zw * phi_r_val)
                    dphi_w = q[2 * wn + 1] - phi_r_val
                    f_web_max = max(f_web_max, web_stiffness.single_web_k_radial_n_m * abs(du_w))
                    m_web_max = max(m_web_max, web_stiffness.single_web_k_tilting_nm_rad * abs(dphi_w))

                # Inner-edge web stress: membrane radial + plate tilting bending + transverse shear
                sigma_mem = f_web_max / (math.pi * a_inner * t_web * kd_mem)
                sigma_bend = (6.0 * m_web_max) / (math.pi * (a_inner**2) * (t_web**2) * (kd_mem**1.5))
                tau_web = f_web_max / (2.0 * math.pi * a_inner * t_web * kd_mem)
                sigma_vm = math.sqrt((sigma_mem + sigma_bend) ** 2 + 3.0 * (tau_web**2))
                sf_web = web_yield_strength_pa / sigma_vm if sigma_vm > 0.0 else float("inf")

                results.append(
                    UnbalanceLoadCaseResult(
                        balance_grade_g_mm_s=float(grade),
                        load_case=lcase,  # type: ignore[arg-type]
                        speed_rpm=spd,
                        unbalance_static_kg_m=u_stat,
                        unbalance_couple_kg_m2=u_coup,
                        bearing_load_max_n=float(f_brg_max),
                        hub_end_runout_m=float(runout_end),
                        rotor_tilt_rad=float(abs(phi_r_val)),
                        web_radial_force_n=float(f_web_max),
                        web_tilting_moment_nm=float(m_web_max),
                        web_von_mises_stress_pa=float(sigma_vm),
                        web_safety_factor=float(sf_web),
                    )
                )

    # Dynamic amplification factor for low-speed two-plane balance retention
    gov_grade = max(balance_grades_g_mm_s)
    u_gov = rotor_body_mass_kg * (gov_grade / 1000.0) / omega_max
    f_qs = np.zeros(n_dof, dtype=complex)
    f_qs[idx_ru] = 0.5 * u_gov * (omega_max**2)
    f_qs[idx_rp] = 0.5 * u_gov * correction_plane_span_m * (omega_max**2)
    q_qs = np.linalg.solve(k_mat, f_qs)
    ro_qs = float(abs(q_qs[idx_ru]) + 0.5 * hub_length_m * abs(q_qs[idx_rp]))
    ro_nmax = max(
        (c.hub_end_runout_m for c in results if c.balance_grade_g_mm_s == gov_grade and c.load_case == "combined" and math.isclose(c.speed_rpm, n_max_rpm)),
        default=ro_qs,
    )
    amp_ratio = ro_nmax / max(ro_qs, 1e-12)

    notes: list[str] = []
    if n_max_rpm > 0.70 * n_cr_min:
        notes.append(
            f"N_max ({n_max_rpm:.0f} rpm) exceeds 0.70 * N_cr,min ({0.70 * n_cr_min:.0f} rpm); "
            "rotor shows flexible-mode amplification at top speed."
        )
    if amp_ratio > 1.25:
        notes.append(
            f"Dynamic amplification ratio {amp_ratio:.2f} > 1.25 at N_max; "
            "low-speed two-plane balancing may require high-speed trim balancing."
        )
    if correction_plane_span_m < 0.30 * hub_length_m:
        notes.append(
            f"Correction plane span ({correction_plane_span_m*1e3:.1f} mm) < 0.30 * hub length "
            f"({0.30 * hub_length_m*1e3:.1f} mm); poor couple-balance leverage."
        )
    low_speed_valid = len(notes) == 0

    max_brg = max(c.bearing_load_max_n for c in results)
    max_ro = max(c.hub_end_runout_m for c in results)
    max_vm = max(c.web_von_mises_stress_pa for c in results)
    min_sf = min(c.web_safety_factor for c in results)
    max_coup_m = max(c.web_tilting_moment_nm for c in results)

    violations: list[str] = []
    if min_sf < web_safety_factor_min:
        violations.append(
            f"Web unbalance von Mises SF {min_sf:.2f} < minimum {web_safety_factor_min:.2f}."
        )
    if not low_speed_valid:
        violations.extend(notes)

    return UnbalanceResponseAudit(
        cases=tuple(results),
        max_bearing_load_n=max_brg,
        max_hub_end_runout_m=max_ro,
        max_web_von_mises_stress_pa=max_vm,
        min_web_safety_factor=min_sf,
        max_couple_moment_nm=max_coup_m,
        dynamic_amplification_ratio=amp_ratio,
        n_cr_min_rpm=n_cr_min,
        low_speed_two_plane_valid=low_speed_valid,
        balance_validity_notes=tuple(notes),
        assumptions=tuple(assumptions),
        violations=tuple(violations),
        passed=min_sf >= web_safety_factor_min,
    )


def estimate_initial_unbalance_budget(
    *,
    rotor_body_mass_kg: float,
    magnet_total_mass_kg: float,
    magnet_segment_count: int,
    r_magnet_cg_m: float,
    hub_length_m: float,
    r_correction_m: float,
    correction_plane_span_m: float,
    rotor_polar_inertia_kg_m2: float,
    rotor_transverse_inertia_kg_m2: float,
    n_max_rpm: float,
    hub_mass_kg: float | None = None,
    magnet_mass_scatter_frac: float | None = None,
    magnet_radial_tol_m: float | None = None,
    hub_tir_m: float | None = None,
    shrink_fit_ecc_m: float | None = None,
    shrink_fit_tilt_rad: float | None = None,
) -> InitialUnbalanceBudget:
    """Estimate RSS and worst-case as-built static/couple rotor unbalance from tolerances."""
    if rotor_body_mass_kg <= 0.0 or magnet_segment_count < 1 or n_max_rpm <= 0.0:
        raise ValueError("Invalid rotor mass, magnet_segment_count, or n_max_rpm.")
    if r_correction_m <= 0.0 or correction_plane_span_m <= 0.0 or hub_length_m <= 0.0:
        raise ValueError("Correction radius, plane span, and hub length must be > 0.")

    assumptions: list[AssumedProperty] = []

    def _get(val: float | None, key: str) -> float:
        if val is not None:
            return float(val)
        c, a = assumed_constant(key)
        assumptions.append(a)
        return c

    dm_frac = _get(magnet_mass_scatter_frac, "unbalance_magnet_mass_scatter_frac")
    dr_mag = _get(magnet_radial_tol_m, "unbalance_magnet_radial_tol_m")
    tir_hub = _get(hub_tir_m, "unbalance_hub_tir_m")
    ecc_fit = _get(shrink_fit_ecc_m, "unbalance_shrink_fit_ecc_m")
    tilt_fit = _get(shrink_fit_tilt_rad, "unbalance_shrink_fit_tilt_rad")

    m_hub = hub_mass_kg if hub_mass_kg is not None else max(0.0, rotor_body_mass_kg - magnet_total_mass_kg)
    m_seg = magnet_total_mass_kg / magnet_segment_count
    sqrt_n = math.sqrt(float(magnet_segment_count))

    # Static unbalance contributors (kg*m)
    u_mag_mass = sqrt_n * (m_seg * dm_frac) * r_magnet_cg_m
    u_mag_pos = sqrt_n * m_seg * dr_mag
    u_hub_runout = m_hub * (0.5 * tir_hub)
    u_fit_ecc = rotor_body_mass_kg * ecc_fit
    contrib_stat = {
        "magnet_mass_scatter": u_mag_mass,
        "magnet_radial_position": u_mag_pos,
        "hub_tir_runout": u_hub_runout,
        "shrink_fit_eccentricity": u_fit_ecc,
    }
    stat_rss = math.sqrt(sum(v**2 for v in contrib_stat.values()))
    stat_wc = sum(contrib_stat.values())

    # Couple unbalance contributors (kg*m^2)
    z_rms = hub_length_m / math.sqrt(12.0)
    c_mag_mass = u_mag_mass * z_rms
    c_mag_pos = u_mag_pos * z_rms
    c_hub_tilt = 0.5 * m_hub * (0.5 * tir_hub) * hub_length_m
    c_fit_cocking = abs(rotor_transverse_inertia_kg_m2 - rotor_polar_inertia_kg_m2) * tilt_fit
    contrib_coup = {
        "magnet_mass_scatter": c_mag_mass,
        "magnet_radial_position": c_mag_pos,
        "hub_tir_tilt": c_hub_tilt,
        "shrink_fit_cocking": c_fit_cocking,
    }
    coup_rss = math.sqrt(sum(v**2 for v in contrib_coup.values()))
    coup_wc = sum(contrib_coup.values())

    omega_max = n_max_rpm * 2.0 * math.pi / 60.0
    g_rss = (stat_rss / rotor_body_mass_kg) * omega_max * 1000.0
    g_wc = (stat_wc / rotor_body_mass_kg) * omega_max * 1000.0

    # Correction mass per plane covering half static + couple/span
    m_corr_rss = (0.5 * stat_rss + coup_rss / correction_plane_span_m) / r_correction_m
    m_corr_wc = (0.5 * stat_wc + coup_wc / correction_plane_span_m) / r_correction_m

    return InitialUnbalanceBudget(
        static_rss_kg_m=stat_rss,
        static_worst_case_kg_m=stat_wc,
        couple_rss_kg_m2=coup_rss,
        couple_worst_case_kg_m2=coup_wc,
        equiv_iso_g_rss_mm_s=g_rss,
        equiv_iso_g_worst_mm_s=g_wc,
        correction_mass_per_plane_rss_kg=m_corr_rss,
        correction_mass_per_plane_worst_kg=m_corr_wc,
        contributors_static_kg_m=contrib_stat,
        contributors_couple_kg_m2=contrib_coup,
        assumptions=tuple(assumptions),
    )


def _solve_mag_sleeve_for_inner_u(
    mag: _OrthotropicLayer | _SegmentedMagnetLayer,
    slv: _OrthotropicLayer,
    r_hub_out_m: float,
    r_mag_out_m: float,
    r_sleeve_out_m: float,
    u_hub_out_m: float,
    eff_interference_m: float,
    omega_rad_s: float,
    dt_mag: float,
    dt_slv: float,
) -> tuple[float, float, float]:
    """Return (p_hub_magnet_pa, p_sleeve_contact_pa, u_sleeve_out_m) given prescribed hub OD displacement."""
    (u_m_i1, u_m_i2), (sr_m_i1, sr_m_i2), _ = mag.basis_coeffs(r_hub_out_m)
    u_m_ip, sr_m_ip, _ = mag.particular_u_and_sigma_r(r_hub_out_m, omega_rad_s, dt_mag)
    (u_m_o1, u_m_o2), (sr_m_o1, sr_m_o2), _ = mag.basis_coeffs(r_mag_out_m)
    u_m_op, sr_m_op, _ = mag.particular_u_and_sigma_r(r_mag_out_m, omega_rad_s, dt_mag)
    (u_s_i1, u_s_i2), (sr_s_i1, sr_s_i2), _ = slv.basis_coeffs(r_mag_out_m)
    u_s_ip, sr_s_ip, _ = slv.particular_u_and_sigma_r(r_mag_out_m, omega_rad_s, dt_slv)
    _, (sr_s_o1, sr_s_o2), _ = slv.basis_coeffs(r_sleeve_out_m)
    _, sr_s_op, _ = slv.particular_u_and_sigma_r(r_sleeve_out_m, omega_rad_s, dt_slv)

    mat = np.array(
        [
            [u_m_i1, u_m_i2, 0.0, 0.0],
            [-u_m_o1, -u_m_o2, u_s_i1, u_s_i2],
            [sr_m_o1, sr_m_o2, -sr_s_i1, -sr_s_i2],
            [0.0, 0.0, sr_s_o1, sr_s_o2],
        ],
        dtype=float,
    )
    rhs = np.array(
        [
            u_hub_out_m - u_m_ip,
            eff_interference_m + u_m_op - u_s_ip,
            sr_s_ip - sr_m_op,
            -sr_s_op,
        ],
        dtype=float,
    )
    c1_m, c2_m, c1_s, c2_s = np.linalg.solve(mat, rhs)
    p_hub_mag = -float(c1_m * sr_m_i1 + c2_m * sr_m_i2 + sr_m_ip)
    p_slv = -float(c1_s * sr_s_i1 + c2_s * sr_s_i2 + sr_s_ip)
    (u_so1, u_so2), _, _ = slv.basis_coeffs(r_sleeve_out_m)
    u_sop, _, _ = slv.particular_u_and_sigma_r(r_sleeve_out_m, omega_rad_s, dt_slv)
    u_slv_out = float(c1_s * u_so1 + c2_s * u_so2 + u_sop)
    return p_hub_mag, p_slv, u_slv_out


def evaluate_hub_axial_growth_profile(
    *,
    r_shaft_in_m: float,
    r_shaft_out_m: float,
    r_hub_in_m: float,
    r_hub_out_m: float,
    r_mag_out_m: float,
    r_sleeve_out_m: float,
    stack_length_m: float,
    radial_interference_m: float,
    web_thickness_m: float,
    web_count: int = 1,
    web_axial_spacing_m: float = 0.0,
    web_lighten_fraction: float = 0.0,
    t_cold_c: float,
    t_hot_c: float,
    n_max_rpm: float,
    n_overspeed_rpm: float,
    hub_density_kg_m3: float,
    hub_youngs_modulus_pa: float,
    hub_poisson: float,
    hub_cte_per_k: float,
    mag_density_kg_m3: float,
    mag_youngs_modulus_pa: float,
    mag_poisson: float,
    mag_cte_per_k: float,
    sleeve_density_kg_m3: float,
    sleeve_e_hoop_pa: float,
    sleeve_e_radial_pa: float,
    sleeve_nu_theta_r: float,
    sleeve_cte_hoop_per_k: float,
    sleeve_cte_radial_per_k: float,
    assembly_temp_c: float = 20.0,
    magnet_is_segmented: bool = True,
    shaft_density_kg_m3: float | None = None,
    shaft_youngs_modulus_pa: float | None = None,
    shaft_poisson: float = 0.30,
    shaft_cte_per_k: float | None = None,
    shaft_hub_interference_m: float = 0.0,
    g_mech_nominal_m: float | None = None,
    stator_bore_sleeve_thickness_m: float = 0.0,
    bearing_radial_clearance_m: float = 0.0,
    shaft_bending_deflection_m: float = 0.0,
    manufacturing_runout_m: float = 0.0,
    min_running_clearance_m: float = 0.00025,
    max_dynamic_closure_pct: float = 35.0,
    n_elem: int = 80,
) -> HubAxialGrowthAudit:
    """Solve 1D axisymmetric BOEF cylindrical-shell hub radial growth ("belling") profile.

    Calibrates the shell uniform ring stiffness and load directly from the 2D plane-stress
    3-layer Lekhnitskii solution so unsupported ends reproduce the exact plane-stress growth,
    while web contact band(s) are restrained by the axisymmetric shaft+web radial ring stiffness.
    """
    if not (0.0 < r_hub_in_m < r_hub_out_m < r_mag_out_m < r_sleeve_out_m):
        raise ValueError("Radii must satisfy 0 < r_hub_in < r_hub_out < r_mag_out < r_sleeve_out.")
    if stack_length_m <= 0.0 or web_thickness_m < 0.0 or n_elem < 8:
        raise ValueError("stack_length_m > 0, web_thickness_m >= 0, and n_elem >= 8 required.")
    if web_count < 1:
        raise ValueError("web_count must be >= 1.")
    if web_count >= 2:
        pitch = web_axial_spacing_m / (web_count - 1)
        if pitch <= web_thickness_m:
            raise ValueError(
                f"Adjacent web center pitch ({pitch:.5f} m for web_count={web_count}, "
                f"span={web_axial_spacing_m:.5f} m) must exceed web_thickness_m "
                f"({web_thickness_m:.5f} m)."
            )

    hub = _OrthotropicLayer(
        r_in=r_hub_in_m,
        r_out=r_hub_out_m,
        rho=hub_density_kg_m3,
        e_theta=hub_youngs_modulus_pa,
        e_r=hub_youngs_modulus_pa,
        nu_theta_r=hub_poisson,
        alpha_theta=hub_cte_per_k,
        alpha_r=hub_cte_per_k,
    )
    mag: _OrthotropicLayer | _SegmentedMagnetLayer = (
        _SegmentedMagnetLayer(
            r_in=r_hub_out_m,
            r_out=r_mag_out_m,
            rho=mag_density_kg_m3,
            e_r=mag_youngs_modulus_pa,
            alpha_r=mag_cte_per_k,
        )
        if magnet_is_segmented
        else _OrthotropicLayer(
            r_in=r_hub_out_m,
            r_out=r_mag_out_m,
            rho=mag_density_kg_m3,
            e_theta=mag_youngs_modulus_pa,
            e_r=mag_youngs_modulus_pa,
            nu_theta_r=mag_poisson,
            alpha_theta=mag_cte_per_k,
            alpha_r=mag_cte_per_k,
        )
    )
    slv = _OrthotropicLayer(
        r_in=r_mag_out_m,
        r_out=r_sleeve_out_m,
        rho=sleeve_density_kg_m3,
        e_theta=sleeve_e_hoop_pa,
        e_r=sleeve_e_radial_pa,
        nu_theta_r=sleeve_nu_theta_r,
        alpha_theta=sleeve_cte_hoop_per_k,
        alpha_r=sleeve_cte_radial_per_k,
    )

    sh_rho = shaft_density_kg_m3 if shaft_density_kg_m3 is not None else hub_density_kg_m3
    sh_e = shaft_youngs_modulus_pa if shaft_youngs_modulus_pa is not None else hub_youngs_modulus_pa
    sh_cte = shaft_cte_per_k if shaft_cte_per_k is not None else hub_cte_per_k
    web_disc = _OrthotropicLayer(
        r_in=r_shaft_out_m,
        r_out=r_hub_in_m,
        rho=hub_density_kg_m3,
        e_theta=hub_youngs_modulus_pa * (1.0 - web_lighten_fraction),
        e_r=hub_youngs_modulus_pa * (1.0 - web_lighten_fraction),
        nu_theta_r=hub_poisson,
        alpha_theta=hub_cte_per_k,
        alpha_r=hub_cte_per_k,
    )
    shaft_layer = _OrthotropicLayer(
        r_in=max(r_shaft_in_m, 1e-6),
        r_out=r_shaft_out_m,
        rho=sh_rho,
        e_theta=sh_e,
        e_r=sh_e,
        nu_theta_r=shaft_poisson,
        alpha_theta=sh_cte,
        alpha_r=sh_cte,
    )

    h_h = r_hub_out_m - r_hub_in_m
    d_shell = hub_youngs_modulus_pa * (h_h**3) / (12.0 * (1.0 - hub_poisson**2))
    web_z_centers = _hub_web_z_centers(web_count, web_axial_spacing_m)

    z_nodes = np.linspace(-0.5 * stack_length_m, 0.5 * stack_length_m, n_elem + 1)
    n_dof = 2 * (n_elem + 1)
    dz = stack_length_m / n_elem

    # 2-point Gauss quadrature on Hermite shape functions for BOEF foundation terms
    gp = (-1.0 / math.sqrt(3.0), 1.0 / math.sqrt(3.0))

    def _hermite(xi: float, ell: float) -> np.ndarray:
        s = 0.5 * (xi + 1.0)
        return np.array(
            [
                1.0 - 3.0 * s**2 + 2.0 * s**3,
                ell * (s - 2.0 * s**2 + s**3),
                3.0 * s**2 - 2.0 * s**3,
                ell * (-s**2 + s**3),
            ],
            dtype=float,
        )

    k_bend_e = (d_shell / dz**3) * np.array(
        [
            [12.0, 6.0 * dz, -12.0, 6.0 * dz],
            [6.0 * dz, 4.0 * dz**2, -6.0 * dz, 2.0 * dz**2],
            [-12.0, -6.0 * dz, 12.0, -6.0 * dz],
            [6.0 * dz, 2.0 * dz**2, -6.0 * dz, 4.0 * dz**2],
        ],
        dtype=float,
    )

    corner_specs = (
        ("cold_0", t_cold_c, 0.0),
        ("cold_nmax", t_cold_c, n_max_rpm),
        ("cold_overspeed", t_cold_c, n_overspeed_rpm),
        ("hot_0", t_hot_c, 0.0),
        ("hot_nmax", t_hot_c, n_max_rpm),
        ("hot_overspeed", t_hot_c, n_overspeed_rpm),
    )

    corners_out: list[HubAxialGrowthCorner] = []
    violations: list[str] = []

    for cname, temp_c, rpm in corner_specs:
        omega = rpm * 2.0 * math.pi / 60.0
        dt = temp_c - assembly_temp_c

        # 1. Exact 2D plane-stress free-ring (hub + magnet + sleeve) displacement & linearized stiffness
        def _free_hub_p_res(u_ho: float) -> tuple[float, float, float, float]:
            # Hub outer surface response for prescribed displacement u_ho with free inner bore
            _, (sr_i1, sr_i2), _ = hub.basis_coeffs(r_hub_in_m)
            _, sr_ip, _ = hub.particular_u_and_sigma_r(r_hub_in_m, omega, dt)
            (u_o1, u_o2), (sr_o1, sr_o2), _ = hub.basis_coeffs(r_hub_out_m)
            u_op, sr_op, _ = hub.particular_u_and_sigma_r(r_hub_out_m, omega, dt)
            c1h, c2h = np.linalg.solve([[sr_i1, sr_i2], [u_o1, u_o2]], [-sr_ip, u_ho - u_op])
            p_hub_out = -float(c1h * sr_o1 + c2h * sr_o2 + sr_op)
            p_hm, p_slv, u_so = _solve_mag_sleeve_for_inner_u(
                mag, slv, r_hub_out_m, r_mag_out_m, r_sleeve_out_m,
                u_ho, radial_interference_m, omega, dt, dt,
            )
            return p_hm - p_hub_out, p_hm, p_slv, u_so

        # Exact linear stiffness d(p_hub_out - p_hm)/du_ho via two probes
        r0, _, _, _ = _free_hub_p_res(0.0)
        du_probe = 1.0e-6
        r1, _, _, _ = _free_hub_p_res(du_probe)
        k_shell_total = (r1 - r0) / du_probe  # Pa/m (pressure per unit radial displacement)
        u_free_2d = -r0 / k_shell_total  # exact 2D plane-stress equilibrium displacement

        # 2. Exact 2-layer shaft+web axisymmetric radial ring stiffness (Pa/m at hub ID)
        def _shaft_web_p_in(u_hi: float) -> float:
            # Returns inward radial stress exerted BY web+shaft ON hub ID (positive pulls hub inward).
            # When u_hi increases, web radial stress sigma_r(r_hub_in) becomes tensile (>0), pulling hub inward.
            mat = np.zeros((4, 4), dtype=float)
            rhs = np.zeros(4, dtype=float)
            if r_shaft_in_m <= 1e-6:
                mat[0, 0:2] = [0.0, 1.0]
                rhs[0] = 0.0
            else:
                _, (sr_i1, sr_i2), _ = shaft_layer.basis_coeffs(r_shaft_in_m)
                _, sr_ip, _ = shaft_layer.particular_u_and_sigma_r(r_shaft_in_m, omega, dt)
                mat[0, 0:2] = [sr_i1, sr_i2]
                rhs[0] = -sr_ip
            (u_si1, u_si2), (sr_si1, sr_si2), _ = shaft_layer.basis_coeffs(r_shaft_out_m)
            u_sip, sr_sip, _ = shaft_layer.particular_u_and_sigma_r(r_shaft_out_m, omega, dt)
            (u_wi1, u_wi2), (sr_wi1, sr_wi2), _ = web_disc.basis_coeffs(r_shaft_out_m)
            u_wip, sr_wip, _ = web_disc.particular_u_and_sigma_r(r_shaft_out_m, omega, dt)
            mat[1, 0:4] = [-u_si1, -u_si2, u_wi1, u_wi2]
            rhs[1] = shaft_hub_interference_m + u_sip - u_wip
            mat[2, 0:4] = [sr_si1, sr_si2, -sr_wi1, -sr_wi2]
            rhs[2] = sr_wip - sr_sip
            (u_wo1, u_wo2), (sr_wo1, sr_wo2), _ = web_disc.basis_coeffs(r_hub_in_m)
            u_wop, sr_wop, _ = web_disc.particular_u_and_sigma_r(r_hub_in_m, omega, dt)
            mat[3, 2:4] = [u_wo1, u_wo2]
            rhs[3] = u_hi - u_wop
            c = np.linalg.solve(mat, rhs)
            return float(c[2] * sr_wo1 + c[3] * sr_wo2 + sr_wop)

        if web_thickness_m > 0.0:
            pw0 = _shaft_web_p_in(0.0)
            pw1 = _shaft_web_p_in(du_probe)
            k_web_axi = (pw1 - pw0) / du_probe  # Pa/m
            u_web_free = -pw0 / k_web_axi
            # Scale pressure from r_hub_in to r_hub_out reference for force equilibrium
            area_scale = r_hub_in_m / r_hub_out_m
            k_web_axi_eff = max(0.0, k_web_axi * area_scale)
        else:
            k_web_axi_eff = 0.0
            u_web_free = u_free_2d

        # 3. Assemble 1D BOEF shell FE system (force per unit circumference / r_hub_out)
        k_glob = np.zeros((n_dof, n_dof), dtype=float)
        f_glob = np.zeros(n_dof, dtype=float)

        for e_idx in range(n_elem):
            z0 = float(z_nodes[e_idx])
            z1 = float(z_nodes[e_idx + 1])
            z_mid = 0.5 * (z0 + z1)
            in_web = (
                web_thickness_m > 0.0
                and any(abs(z_mid - zc) <= 0.5 * web_thickness_m + 1e-12 for zc in web_z_centers)
            )
            k_f = k_shell_total + (k_web_axi_eff if in_web else 0.0)
            q_f = k_shell_total * u_free_2d + (k_web_axi_eff * u_web_free if in_web else 0.0)
            k_e = k_bend_e.copy()
            f_e = np.zeros(4, dtype=float)
            for xi in gp:
                n_shp = _hermite(xi, dz)
                w_j = 0.5 * dz
                k_e += (w_j * k_f) * np.outer(n_shp, n_shp)
                f_e += (w_j * q_f) * n_shp
            dofs = [2 * e_idx, 2 * e_idx + 1, 2 * e_idx + 2, 2 * e_idx + 3]
            for a in range(4):
                f_glob[dofs[a]] += f_e[a]
                for b in range(4):
                    k_glob[dofs[a], dofs[b]] += k_e[a, b]

        sol = np.linalg.solve(k_glob, f_glob)
        u_arr = sol[0::2]
        th_arr = sol[1::2]

        # Compute max axial bending stress from element curvature u''(z)
        max_curv = 0.0
        for e_idx in range(n_elem):
            u0, t0, u1, t1 = u_arr[e_idx], th_arr[e_idx], u_arr[e_idx + 1], th_arr[e_idx + 1]
            # Curvature at s=0 and s=1 of cubic Hermite
            c0 = (-6.0 * u0 - 4.0 * dz * t0 + 6.0 * u1 - 2.0 * dz * t1) / (dz**2)
            c1 = (6.0 * u0 + 2.0 * dz * t0 - 6.0 * u1 + 4.0 * dz * t1) / (dz**2)
            max_curv = max(max_curv, abs(c0), abs(c1))
        sigma_bend_max = 6.0 * d_shell * max_curv / (h_h**2)

        idx_web = int(np.argmin(np.abs(z_nodes - web_z_centers[0])))
        u_web_val = float(u_arr[idx_web])
        u_end_val = max(float(u_arr[0]), float(u_arr[-1]))
        belling = u_end_val - u_web_val

        p_hm_w, p_slv_w, u_so_w = _solve_mag_sleeve_for_inner_u(
            mag, slv, r_hub_out_m, r_mag_out_m, r_sleeve_out_m,
            u_web_val, radial_interference_m, omega, dt, dt,
        )
        p_hm_e, p_slv_e, u_so_e = _solve_mag_sleeve_for_inner_u(
            mag, slv, r_hub_out_m, r_mag_out_m, r_sleeve_out_m,
            u_end_val, radial_interference_m, omega, dt, dt,
        )

        g_end_min: float | None = None
        end_closure_pct: float | None = None
        if g_mech_nominal_m is not None:
            gap_aud = evaluate_dynamic_airgap_budget(
                g_mech_nominal_m=g_mech_nominal_m,
                stator_bore_sleeve_thickness_m=stator_bore_sleeve_thickness_m,
                rotor_sleeve_thickness_m=r_sleeve_out_m - r_mag_out_m,
                rotor_radial_growth_m=max(0.0, u_so_e),
                bearing_radial_clearance_m=bearing_radial_clearance_m,
                shaft_bending_deflection_m=shaft_bending_deflection_m,
                manufacturing_runout_m=manufacturing_runout_m,
                min_running_clearance_m=min_running_clearance_m,
            )
            g_end_min = gap_aud.g_running_min_m
            end_closure_pct = gap_aud.dynamic_closure_pct_of_net_gap
            if g_end_min < min_running_clearance_m:
                violations.append(
                    f"{cname}: end running gap {g_end_min*1e3:.3f} mm < {min_running_clearance_m*1e3:.3f} mm."
                )
            if end_closure_pct > max_dynamic_closure_pct:
                violations.append(
                    f"{cname}: end dynamic closure {end_closure_pct:.1f}% > {max_dynamic_closure_pct:.1f}%."
                )

        if p_hm_w <= 0.0 or p_hm_e <= 0.0:
            violations.append(
                f"{cname}: hub-magnet contact lost (web={p_hm_w/1e6:.2f} MPa, end={p_hm_e/1e6:.2f} MPa)."
            )
        if p_slv_w <= 0.0 or p_slv_e <= 0.0:
            violations.append(
                f"{cname}: sleeve contact lost (web={p_slv_w/1e6:.2f} MPa, end={p_slv_e/1e6:.2f} MPa)."
            )

        corners_out.append(
            HubAxialGrowthCorner(
                corner_name=cname,
                temp_c=temp_c,
                speed_rpm=rpm,
                z_m=tuple(float(v) for v in z_nodes),
                u_hub_m=tuple(float(v) for v in u_arr),
                u_hub_web_m=u_web_val,
                u_hub_end_m=u_end_val,
                belling_delta_m=belling,
                u_sleeve_out_web_m=u_so_w,
                u_sleeve_out_end_m=u_so_e,
                p_hub_magnet_web_pa=p_hm_w,
                p_hub_magnet_end_pa=p_hm_e,
                p_sleeve_contact_web_pa=p_slv_w,
                p_sleeve_contact_end_pa=p_slv_e,
                hub_axial_bend_stress_max_pa=sigma_bend_max,
                g_running_end_min_m=g_end_min,
                end_dynamic_closure_pct=end_closure_pct,
            )
        )

    g_vals = [c.g_running_end_min_m for c in corners_out if c.g_running_end_min_m is not None]
    cl_vals = [c.end_dynamic_closure_pct for c in corners_out if c.end_dynamic_closure_pct is not None]

    return HubAxialGrowthAudit(
        corners=tuple(corners_out),
        max_belling_delta_m=max(c.belling_delta_m for c in corners_out),
        max_u_sleeve_out_end_m=max(c.u_sleeve_out_end_m for c in corners_out),
        min_p_hub_magnet_web_pa=min(c.p_hub_magnet_web_pa for c in corners_out),
        min_p_sleeve_contact_pa=min(min(c.p_sleeve_contact_web_pa, c.p_sleeve_contact_end_pa) for c in corners_out),
        max_hub_axial_bend_stress_pa=max(c.hub_axial_bend_stress_max_pa for c in corners_out),
        min_g_running_end_m=min(g_vals) if g_vals else None,
        max_dynamic_closure_pct=max(cl_vals) if cl_vals else None,
        violations=tuple(violations),
        passed=len(violations) == 0,
    )


def evaluate_shrink_fit_combined_load(
    r_inner_id_m: float,
    r_interface_m: float,
    r_outer_od_m: float,
    fit_length_m: float,
    radial_interference_m: float,
    t_cold_c: float,
    t_hot_c: float,
    inner_density_kg_m3: float,
    inner_e_pa: float,
    inner_poisson: float,
    inner_cte_per_k: float,
    inner_yield_pa: float,
    outer_density_kg_m3: float,
    outer_e_pa: float,
    outer_poisson: float,
    outer_cte_per_k: float,
    outer_yield_pa: float,
    t_sc_pk_nm: float,
    *,
    m_bend_nm: float = 0.0,
    f_radial_n: float = 0.0,
    n_overspeed_rpm: float = 0.0,
    assembly_temp_c: float = 20.0,
    mu_friction: float = 0.15,
    safety_factor_min: float = 1.25,
    edge_concentration_factor: float | None = None,
    dissimilar_materials: bool = False,
    max_assembly_temp_c: float | None = None,
) -> ShrinkFitCombinedAudit:
    """Evaluate shrink-fit under combined torque, couple bending moment, edge peaks & fretting."""
    axi = evaluate_shrink_fits(
        r_inner_id_m=r_inner_id_m,
        r_interface_m=r_interface_m,
        r_outer_od_m=r_outer_od_m,
        fit_length_m=fit_length_m,
        radial_interference_m=radial_interference_m,
        t_cold_c=t_cold_c,
        t_hot_c=t_hot_c,
        inner_density_kg_m3=inner_density_kg_m3,
        inner_e_pa=inner_e_pa,
        inner_poisson=inner_poisson,
        inner_cte_per_k=inner_cte_per_k,
        inner_yield_pa=inner_yield_pa,
        outer_density_kg_m3=outer_density_kg_m3,
        outer_e_pa=outer_e_pa,
        outer_poisson=outer_poisson,
        outer_cte_per_k=outer_cte_per_k,
        outer_yield_pa=outer_yield_pa,
        t_sc_pk_nm=t_sc_pk_nm,
        n_overspeed_rpm=n_overspeed_rpm,
        assembly_temp_c=assembly_temp_c,
        mu_friction=mu_friction,
        safety_factor_min=safety_factor_min,
        max_assembly_temp_c=max_assembly_temp_c,
    )

    assumptions: list[AssumedProperty] = []
    if edge_concentration_factor is None:
        k_edge, a_ke = assumed_constant("shrink_fit_edge_concentration_factor")
        assumptions.append(a_ke)
    else:
        k_edge = float(edge_concentration_factor)
    if k_edge < 1.0:
        raise ValueError("edge_concentration_factor must be >= 1.0.")

    p_min_axi = min(axi.p_contact_cold_pa, axi.p_contact_hot_pa)
    p_max_axi = max(axi.p_contact_cold_pa, axi.p_contact_hot_pa)
    delta_p_bend = 6.0 * abs(m_bend_nm) / (math.pi * r_interface_m * (fit_length_m**2))
    p_edge_max = k_edge * p_max_axi + delta_p_bend
    p_edge_min = p_min_axi - delta_p_bend
    edge_gapping = p_edge_min <= 0.0

    tau_t = abs(t_sc_pk_nm) / (2.0 * math.pi * (r_interface_m**2) * fit_length_m)
    tau_v = abs(f_radial_n) / (math.pi * r_interface_m * fit_length_m)
    tau_comb = math.hypot(tau_t, tau_v)
    mu_p_min = mu_friction * max(0.0, p_min_axi)
    slip_sf = mu_p_min / tau_comb if tau_comb > 0.0 else float("inf")
    slip_ratio = tau_comb / max(mu_friction * max(p_edge_min, 1e-6), 1e-6) if p_edge_min > 0.0 else float("inf")

    fretting_notes: list[str] = []
    l_over_d = fit_length_m / (2.0 * r_interface_m)
    if edge_gapping:
        fretting_notes.append(
            f"Edge gapping predicted (p_edge_min={p_edge_min/1e6:.2f} MPa <= 0) under couple bending "
            f"{abs(m_bend_nm):.1f} N*m; cyclic micro-slip and fretting expected."
        )
    elif abs(m_bend_nm) > 0.0 and slip_ratio > 0.5:
        fretting_notes.append(
            f"Edge micro-slip utilization {slip_ratio:.2f} > 0.50 at minimum-pressure seat edge."
        )
    if l_over_d < 0.75 and abs(m_bend_nm) > 0.0 and p_edge_min < 0.30 * max(p_min_axi, 1.0):
        fretting_notes.append(
            f"Short seat (L/D={l_over_d:.2f} < 0.75) loses >70% edge contact pressure under bending."
        )
    if dissimilar_materials and (edge_gapping or abs(m_bend_nm) > 0.0):
        fretting_notes.append(
            "Dissimilar material pair (e.g. Ti/steel) accelerates fretting wear and oxide debris under cyclic micro-slip."
        )
    fretting_risk = edge_gapping or (abs(m_bend_nm) > 0.0 and slip_ratio > 0.5) or (
        l_over_d < 0.75 and abs(m_bend_nm) > 0.0 and p_edge_min < 0.30 * max(p_min_axi, 1.0)
    )

    violations = list(axi.violations)
    if slip_sf < safety_factor_min:
        violations.append(
            f"Combined shrink-fit slip SF {slip_sf:.2f} < minimum {safety_factor_min:.2f}."
        )
    if edge_gapping:
        violations.append(
            f"Shrink-fit edge lift-off under bending (p_edge_min={p_edge_min/1e6:.2f} MPa <= 0)."
        )

    return ShrinkFitCombinedAudit(
        axisymmetric_audit=axi,
        p_edge_max_pa=p_edge_max,
        p_edge_min_pa=p_edge_min,
        delta_p_bend_edge_pa=delta_p_bend,
        tau_torsion_pa=tau_t,
        tau_radial_shear_pa=tau_v,
        slip_torque_min_nm=axi.slip_torque_min_nm,
        slip_sf_combined=slip_sf,
        edge_gapping=edge_gapping,
        edge_slip_ratio=slip_ratio,
        fretting_risk_flagged=fretting_risk,
        fretting_notes=tuple(fretting_notes),
        assumptions=tuple(assumptions),
        violations=tuple(violations),
        passed=len(violations) == 0,
    )
