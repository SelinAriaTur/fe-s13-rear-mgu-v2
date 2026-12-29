"""Focused tests verifying DEC-076/DEC-077 downstream sync invariants."""

from __future__ import annotations

import json
from pathlib import Path

from src.config_loader import load_design_requirements
from src.postproc.stage7_pareto_dfm import _eval_point_losses

ROOT = Path(__file__).resolve().parent.parent


def test_config_knee_and_upstream_provenance_synced() -> None:
    raw = json.loads((ROOT / "config" / "design_requirements.json").read_text(encoding="utf-8"))
    cfg = load_design_requirements(ROOT / "config" / "design_requirements.json")
    assert cfg.stator_steel.b_saturation_knee_t == 2.15
    assert raw["library_provenance"]["upstream_commit_sha"] == "ef7d5a6436cfc5298cd0fed764b3ece6b57d2bf3"


def test_eval_point_losses_flux_weakening_scales_core_loss() -> None:
    cfg = load_design_requirements(ROOT / "config" / "design_requirements.json")
    common = dict(
        cfg=cfg,
        i_rms_a=200.0,
        speed_rpm=18000.0,
        v_dc_v=620.0,
        mode="drive",
        r_ph_hot=0.02,
        slot_width_m=0.004,
        strand_diam_m=0.0001,
        n_layers=2,
        ew_ratio=0.45,
        p_fe_ref_rated_w=400.0,
        p_fe_pwm_w=50.0,
        p_mag_eddy_3d_w=300.0,
        p_slv_eddy_2d_w=150.0,
    )
    unscaled = _eval_point_losses(**common)
    ref_scaled = _eval_point_losses(**common, psi_mag_wb=0.08, psi_ref_wb=0.08)
    weakened = _eval_point_losses(**common, psi_mag_wb=0.04, psi_ref_wb=0.08)

    assert ref_scaled["p_fe_fund_w"] == unscaled["p_fe_fund_w"]
    assert weakened["p_fe_fund_w"] < unscaled["p_fe_fund_w"]
    assert weakened["p_fe_fund_w"] == unscaled["p_fe_fund_w"] * 0.25
