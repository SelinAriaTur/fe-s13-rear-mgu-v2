"""Unit tests for motor & regen torque-speed and power-speed envelope plots."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from src.config_loader import load_design_requirements
from src.postproc.envelope_plots import (
    compute_analytical_torque_power_envelope,
    compute_lut_torque_power_envelope,
    dc_bus_voltage_sweep_from_config,
    plot_torque_power_speed_curves,
)

_EXAMPLE_CFG = Path(__file__).resolve().parent.parent / "config" / "design_requirements.example.json"


def test_dc_bus_voltage_sweep_from_config() -> None:
    cfg = load_design_requirements(_EXAMPLE_CFG, warn_plausibility=False)
    sweep = dc_bus_voltage_sweep_from_config(cfg)
    assert len(sweep) >= 2
    voltages = [v for _, v in sweep]
    assert voltages == sorted(voltages)
    assert voltages[0] == pytest.approx(cfg.electrical_operating_limits.v_dc_bus_min_v)
    assert voltages[-1] == pytest.approx(cfg.electrical_operating_limits.v_dc_bus_max_v)


def test_compute_analytical_torque_power_envelope_physics() -> None:
    curves = compute_analytical_torque_power_envelope(
        psi_f_wb=0.075,
        l_d_total_h=1.4e-4,
        l_q_total_h=2.2e-4,
        r_phase_ohm=0.02,
        pole_pairs=4,
        num_phases=3,
        v_dc_voltages_v=[("V_dc_min", 600.0), ("V_dc_max", 850.0)],
        inverter_modulation_index_max=1.0,
        i_phase_max_arms=300.0,
        i_phase_cont_arms=180.0,
        max_operating_speed_rpm=20000.0,
        n_speeds=40,
    )
    by_key = {(c.label, c.rating, c.mode): c for c in curves}
    assert len(by_key) == 8

    for (lbl, rating, mode), c in by_key.items():
        if mode == "drive":
            assert all(t >= 0.0 for t in c.torques_nm)
            assert all(p >= 0.0 for p in c.powers_w)
        else:
            assert all(t <= 0.0 for t in c.torques_nm)
            assert all(p <= 0.0 for p in c.powers_w)

    # Higher V_dc gives >= high-speed |T| and |P|
    lo_pk_d = by_key[("V_dc_min", "peak", "drive")]
    hi_pk_d = by_key[("V_dc_max", "peak", "drive")]
    assert hi_pk_d.torques_nm[-1] >= lo_pk_d.torques_nm[-1]
    assert hi_pk_d.powers_w[-1] >= lo_pk_d.powers_w[-1]

    # Peak >= Continuous at every speed
    lo_ct_d = by_key[("V_dc_min", "continuous", "drive")]
    assert all(tp >= tc - 1e-9 for tp, tc in zip(lo_pk_d.torques_nm, lo_ct_d.torques_nm))

    # Regen |T| >= Drive |T| at high speed for the same V_dc when R > 0
    lo_pk_r = by_key[("V_dc_min", "peak", "regen")]
    assert abs(lo_pk_r.torques_nm[-1]) >= abs(lo_pk_d.torques_nm[-1]) - 1e-9


def test_compute_lut_torque_power_envelope_matches_analytical_linear() -> None:
    psi_f = 0.075
    l_d = 1.4e-4
    l_q = 2.2e-4
    r_ph = 0.02
    i_max_arms = 250.0
    i_max_pk = i_max_arms * np.sqrt(2.0)

    id_grid = np.linspace(-i_max_pk, 0.0, 21)
    iq_grid = np.linspace(0.0, i_max_pk, 21)
    dd, qq = np.meshgrid(id_grid, iq_grid, indexing="ij")
    psi_d = psi_f + l_d * dd
    psi_q = l_q * qq

    ana = compute_analytical_torque_power_envelope(
        psi_f_wb=psi_f,
        l_d_total_h=l_d,
        l_q_total_h=l_q,
        r_phase_ohm=r_ph,
        pole_pairs=4,
        num_phases=3,
        v_dc_voltages_v=[("V_dc_min", 600.0), ("V_dc_max", 850.0)],
        inverter_modulation_index_max=1.0,
        i_phase_max_arms=i_max_arms,
        max_operating_speed_rpm=18000.0,
        n_speeds=20,
    )
    lut = compute_lut_torque_power_envelope(
        id_grid_a=id_grid,
        iq_grid_a=iq_grid,
        psi_d_grid_wb=psi_d,
        psi_q_grid_wb=psi_q,
        r_phase_ohm=r_ph,
        pole_pairs=4,
        num_phases=3,
        v_dc_voltages_v=[("V_dc_min", 600.0), ("V_dc_max", 850.0)],
        inverter_modulation_index_max=1.0,
        i_phase_max_arms=i_max_arms,
        max_operating_speed_rpm=18000.0,
        n_speeds=20,
        n_grid=81,
    )

    ana_map = {(c.label, c.rating, c.mode): c for c in ana}
    lut_map = {(c.label, c.rating, c.mode): c for c in lut}
    for key in ana_map:
        a_t = np.array(ana_map[key].torques_nm)
        l_t = np.array(lut_map[key].torques_nm)
        # Allow small discretization margin from 2D grid vs exact quadratic root
        max_diff = float(np.max(np.abs(a_t - l_t)))
        scale = max(float(np.max(np.abs(a_t))), 1.0)
        assert max_diff / scale < 0.05

    # Higher V_dc expands field-weakening speed envelope
    assert lut_map[("V_dc_max", "peak", "drive")].torques_nm[-1] >= lut_map[("V_dc_min", "peak", "drive")].torques_nm[-1]


def test_plot_torque_power_speed_curves_writes_valid_pngs(tmp_path: Path) -> None:
    cfg = load_design_requirements(_EXAMPLE_CFG, warn_plausibility=False)
    sweep = dc_bus_voltage_sweep_from_config(cfg)
    ana = compute_analytical_torque_power_envelope(
        psi_f_wb=0.075,
        l_d_total_h=1.4e-4,
        l_q_total_h=2.2e-4,
        r_phase_ohm=0.02,
        pole_pairs=4,
        num_phases=cfg.electrical_operating_limits.num_phases,
        v_dc_voltages_v=sweep,
        inverter_modulation_index_max=cfg.electrical_operating_limits.inverter_modulation_index_max,
        i_phase_max_arms=cfg.electrical_operating_limits.i_phase_max_arms,
        i_phase_cont_arms=cfg.electrical_operating_limits.i_phase_cont_arms,
        max_operating_speed_rpm=cfg.regulatory_envelope.max_operating_speed_rpm,
        winding_connection=cfg.winding_and_cooling.winding_connection,
        n_speeds=30,
    )

    p_ana = tmp_path / "torque_power_speed_analytical.png"
    ret_ana = plot_torque_power_speed_curves(
        ana, p_ana, title="Stage 5 Analytical Envelope", cfg=cfg
    )
    assert ret_ana == p_ana
    raw_ana = p_ana.read_bytes()
    assert raw_ana[:8] == b"\x89PNG\r\n\x1a\n"
    assert len(raw_ana) > 5000

    p_fea = tmp_path / "torque_power_speed_fea.png"
    ret_fea = plot_torque_power_speed_curves(
        ana,
        p_fea,
        title="Stage 6 FEA LUT Envelope",
        cfg=cfg,
        comparison_curves=ana,
        comparison_label="Stage 5 Analytical",
    )
    assert ret_fea == p_fea
    raw_fea = p_fea.read_bytes()
    assert raw_fea[:8] == b"\x89PNG\r\n\x1a\n"
    assert len(raw_fea) > 5000
