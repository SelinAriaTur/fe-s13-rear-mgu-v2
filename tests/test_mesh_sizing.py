"""Unit tests for deterministic SI FEA mesh sizing and Gate 6 mesh-independence checks."""

from __future__ import annotations

import math

import pytest

from src.fea.mesh_sizing import (
    MeshGeometryInputs,
    check_mesh_convergence,
    compute_mesh_sizing,
    skin_depth_m,
)


def _baseline_geom(**overrides: object) -> MeshGeometryInputs:
    base = dict(
        airgap_diameter_m=0.140,
        mechanical_airgap_m=0.0010,
        slot_opening_m=0.0024,
        tooth_width_m=0.0045,
        stator_yoke_thickness_m=0.0080,
        rotor_yoke_thickness_m=0.0070,
        magnet_thickness_m=0.0040,
        pole_pairs=4,
        num_slots=24,
        sector_symmetry=4,
    )
    base.update(overrides)
    return MeshGeometryInputs(**base)  # type: ignore[arg-type]


def test_skin_depth_copper_at_20khz() -> None:
    # Copper ~1.72e-8 Ohm*m at 20 kHz -> delta ~ 0.466 mm
    delta = skin_depth_m(1.72e-8, 20000.0)
    assert math.isclose(delta, 0.0004664, rel_tol=1e-2)


def test_moving_band_3_layer_split_and_sector_alignment() -> None:
    targets = compute_mesh_sizing(_baseline_geom())
    total_layers = (
        targets.airgap_stator_layers
        + targets.airgap_moving_band_layers
        + targets.airgap_rotor_layers
    )
    assert total_layers == 5
    assert targets.airgap_moving_band_layers == 1
    assert math.isclose(targets.lc_airgap_radial_m, 0.0002, rel_tol=1e-9)
    assert targets.lc_airgap_circ_m <= 1.5 * targets.lc_airgap_radial_m + 1e-12
    assert targets.lc_airgap_circ_m <= 0.0024 / 6.0 + 1e-12
    assert targets.sliding_band_nodes_full_circle % 24 == 0
    assert targets.sliding_band_nodes_full_circle % 8 == 0
    assert targets.sliding_band_nodes_sector * 4 == targets.sliding_band_nodes_full_circle


def test_thin_ipm_bridge_drives_sub_02mm_refinement() -> None:
    # 0.6 mm IPM bridge must resolve >= 3.5 elements (~0.171 mm < 0.20 mm)
    targets = compute_mesh_sizing(_baseline_geom(bridge_thickness_m=0.0006))
    assert targets.lc_bridge_or_tip_m <= 0.0006 / 3.5 + 1e-12
    assert targets.lc_bridge_or_tip_m < 0.00020


def test_eddy_skin_depth_bounds_conductors_magnets_and_sleeve() -> None:
    targets = compute_mesh_sizing(
        _baseline_geom(
            max_electrical_freq_hz=2000.0,
            pwm_freq_hz=20000.0,
            conductor_resistivity_ohm_m=2.4e-8,
            magnet_resistivity_ohm_m=9.0e-7,
            metallic_sleeve_resistivity_ohm_m=1.25e-6,
            metallic_sleeve_thickness_m=0.0005,
        )
    )
    assert targets.lc_conductor_m is not None
    assert targets.lc_conductor_m <= skin_depth_m(2.4e-8, 20000.0) / 2.5 + 1e-12
    assert targets.lc_magnet_eddy_m is not None
    assert targets.lc_metallic_sleeve_m is not None
    assert targets.lc_metallic_sleeve_m <= 0.0005 / 3.0 + 1e-12
    # Must satisfy 2*f_sw carrier harmonic skin-depth sizing as well
    assert targets.lc_conductor_m <= skin_depth_m(2.4e-8, 40000.0) / 2.5 + 1e-12

    # Stator bore sleeve reduces effective fluid air gap, and CFRP sleeve gets conductivity sizing
    bore_targets = compute_mesh_sizing(
        _baseline_geom(
            pwm_freq_hz=24000.0,
            stator_bore_sleeve_thickness_m=0.0004,
            cfrp_sleeve_resistivity_hoop_ohm_m=2.0e-5,
            cfrp_sleeve_thickness_m=0.0020,
        )
    )
    assert math.isclose(bore_targets.effective_fluid_airgap_m, 0.0006, rel_tol=1e-9)
    assert math.isclose(bore_targets.lc_airgap_radial_m, 0.0006 / 5.0, rel_tol=1e-9)
    assert bore_targets.lc_cfrp_sleeve_m is not None


def test_invalid_sector_symmetry_rejected() -> None:
    with pytest.raises(ValueError, match="divisible"):
        compute_mesh_sizing(_baseline_geom(sector_symmetry=5))


def test_gate6_mesh_convergence_pass_and_fail() -> None:
    coarse = {
        "t_avg_nm": 120.0,
        "t_ripple_pk_pk_nm": 2.40,
        "psi_d_wb": -0.0420,
        "psi_q_wb": 0.0950,
        "h_demag_patch_a_m": 820000.0,
    }
    fine_pass = {
        "t_avg_nm": 120.3,
        "t_ripple_pk_pk_nm": 2.43,
        "psi_d_wb": -0.0421,
        "psi_q_wb": 0.0952,
        "h_demag_patch_a_m": 828000.0,
    }
    assert check_mesh_convergence(coarse, fine_pass, rated_torque_nm=120.0) == []

    fine_fail = {
        "t_avg_nm": 122.0,
        "t_ripple_pk_pk_nm": 3.00,
        "psi_d_wb": -0.0420,
        "psi_q_wb": 0.0965,
        "h_demag_patch_a_m": 860000.0,
    }
    errs = check_mesh_convergence(coarse, fine_fail, rated_torque_nm=120.0)
    assert len(errs) == 4


def test_dec027_mesh_convergence_zero_iq_and_losses() -> None:
    # Pure d-axis demag case (psi_q ~ 0) must not fail falsely on 2e-6 Wb noise
    c_demag = {
        "t_avg_nm": 10.0,
        "t_ripple_pk_pk_nm": 0.1,
        "psi_d_wb": 0.0800,
        "psi_q_wb": 1.0e-6,
        "h_demag_patch_a_m": 800000.0,
        "p_iron_w": 1500.0,
        "p_eddy_w": 200.0,
    }
    f_demag = {
        "t_avg_nm": 10.01,
        "t_ripple_pk_pk_nm": 0.1,
        "psi_d_wb": 0.0801,
        "psi_q_wb": -4.0e-6,
        "h_demag_patch_a_m": 805000.0,
        "p_iron_w": 1510.0,
        "p_eddy_w": 202.0,
    }
    assert check_mesh_convergence(c_demag, f_demag, rated_torque_nm=120.0) == []
    f_loss_bad = {**f_demag, "p_iron_w": 1600.0}
    assert len(check_mesh_convergence(c_demag, f_loss_bad, rated_torque_nm=120.0)) == 1
