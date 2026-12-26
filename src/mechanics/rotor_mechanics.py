"""Deterministic SI mechanical, containment, rotordynamics, NVH, and windage helpers (DEC-016)."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Literal, Sequence

import numpy as np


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
