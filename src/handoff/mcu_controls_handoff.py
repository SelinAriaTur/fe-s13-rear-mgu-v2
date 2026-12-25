"""Item 2A — MCU Controls Handoff Package (MTPA/MTPV Tables, REG-34 DC Limiter & REC-04 ASC Latch).

Generates strict-SI, amplitude-invariant Park peak-current calibration tables directly from
``docs/flux_map_lut.csv`` and ``config/design_requirements.json``, derives the exact
``REG-34`` 350.0 kW RESS DC-terminal power limiter torque derating curve, and computes
the ``REC-04`` ``< 10 us`` dual-channel fail-safe ASC latch budget.

Run from repository root::

    MPLCONFIGDIR=/tmp/matplotlib .venv/bin/python -u -m src.handoff.mcu_controls_handoff
"""

from __future__ import annotations

import os

os.environ.setdefault("MPLCONFIGDIR", "/tmp/matplotlib")

import csv
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from src.config_loader import load_design_requirements
from src.fea.em_analysis import solve_lut_mtpa_fw_trajectory
from src.fea.mesh_generator import DEFAULT_CANDIDATE_PATH, DEFAULT_CONFIG_PATH
from src.fea.solver_runner import DEFAULT_CHECKPOINT_JSON_PATH, DEFAULT_FLUX_MAP_CSV_PATH
from src.materials.helpers import park_rms_to_peak, svpwm_voltage_limits
from src.postproc.results_analyzer import (
    DEFAULT_RESULTS_JSON_PATH as DEFAULT_63B_JSON_PATH,
    load_flux_map_lut,
)
from src.postproc.stage7_pareto_dfm import _eval_point_losses
from src.sizing.electrical_analysis import copper_resistivity_ohm_m

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_HANDOFF_DIR = Path("docs/handoff")
RESS_DC_LIMIT_W = 350_000.0
C_DC_MAX_F = 1.0e-3  # FIA Tech Regs Art. 7.1 (<= 1 mF)


def _r_phase_at_temp(r_ref_ohm: float, t_ref_c: float, t_eval_c: float) -> float:
    return float(r_ref_ohm * (copper_resistivity_ohm_m(t_eval_c) / copper_resistivity_ohm_m(t_ref_c)))


def _bisect_dc_limited_torque(
    *,
    id_grid: np.ndarray,
    iq_grid: np.ndarray,
    pd_grid: np.ndarray,
    pq_grid: np.ndarray,
    speed_rpm: float,
    v_ph_pk: float,
    v_dc_v: float,
    i_max_pk: float,
    r_ph: float,
    pole_pairs: int,
    num_phases: int,
    mode: str,
    loss_kwargs: dict[str, Any],
    p_dc_limit_w: float = RESS_DC_LIMIT_W,
    t_ceiling_nm: float = 480.0,
) -> dict[str, float]:
    """Find maximum drive (+) or regen (-) shaft torque obeying |P_dc_RESS| <= p_dc_limit_w."""
    om = speed_rpm * 2.0 * math.pi / 60.0
    sign = 1.0 if mode == "drive" else -1.0

    def _eval(t_mag: float) -> tuple[bool, float, float, float, float, float, float]:
        tq = sign * t_mag
        pt = solve_lut_mtpa_fw_trajectory(
            id_grid_a=id_grid,
            iq_grid_a=iq_grid,
            psi_d_grid_wb=pd_grid,
            psi_q_grid_wb=pq_grid,
            speed_rpm=speed_rpm,
            target_torque_nm=tq,
            v_ph_avail_pk_v=v_ph_pk,
            i_max_pk_a=i_max_pk,
            r_phase_ohm=r_ph,
            pole_pairs=pole_pairs,
            num_phases=num_phases,
            n_grid_search=41,
        )
        if not pt.feasible:
            return False, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        i_rms = math.hypot(pt.i_d_pk_a, pt.i_q_pk_a) / math.sqrt(2.0)
        ls = _eval_point_losses(
            i_rms_a=i_rms,
            speed_rpm=speed_rpm,
            v_dc_v=v_dc_v,
            mode=mode,
            r_ph_hot=r_ph,
            **loss_kwargs,
        )
        p_shaft = tq * om
        p_tot_loss = ls["p_motor_loss_w"] + ls["p_inv_loss_w"]
        p_dc = (p_shaft + p_tot_loss) if mode == "drive" else (p_shaft + p_tot_loss)
        # Convention: drive p_dc > 0 (discharging RESS), regen p_dc < 0 (charging RESS)
        return True, float(p_dc), float(p_shaft), float(ls["p_motor_loss_w"]), float(ls["p_inv_loss_w"]), float(pt.i_d_pk_a), float(pt.i_q_pk_a)

    # First find maximum electro-magnetically feasible torque (voltage + current limited)
    lo_f, hi_f = 0.0, t_ceiling_nm
    for _ in range(20):
        mid = 0.5 * (lo_f + hi_f)
        ok, *_ = _eval(mid)
        if ok:
            lo_f = mid
        else:
            hi_f = mid
    t_em_max = lo_f
    _, p_dc_em, p_sh_em, pm_em, pi_em, id_em, iq_em = _eval(t_em_max)

    if abs(p_dc_em) <= p_dc_limit_w:
        return {
            "t_em_max_nm": sign * t_em_max,
            "p_dc_unthrottled_w": p_dc_em,
            "t_dc_limited_nm": sign * t_em_max,
            "p_shaft_limited_w": p_sh_em,
            "p_motor_loss_w": pm_em,
            "p_inv_loss_w": pi_em,
            "p_dc_limited_w": p_dc_em,
            "i_d_pk_a": id_em,
            "i_q_pk_a": iq_em,
            "limiter_active": 0.0,
        }

    # Bisect torque within [0, t_em_max] so |P_dc| <= p_dc_limit_w
    lo, hi = 0.0, t_em_max
    for _ in range(22):
        mid = 0.5 * (lo + hi)
        ok, p_dc, *_ = _eval(mid)
        if ok and abs(p_dc) <= p_dc_limit_w:
            lo = mid
        else:
            hi = mid
    _, p_dc_lim, p_sh_lim, pm_lim, pi_lim, id_lim, iq_lim = _eval(lo)
    return {
        "t_em_max_nm": sign * t_em_max,
        "p_dc_unthrottled_w": p_dc_em,
        "t_dc_limited_nm": sign * lo,
        "p_shaft_limited_w": p_sh_lim,
        "p_motor_loss_w": pm_lim,
        "p_inv_loss_w": pi_lim,
        "p_dc_limited_w": p_dc_lim,
        "i_d_pk_a": id_lim,
        "i_q_pk_a": iq_lim,
        "limiter_active": 1.0,
    }


def run_mcu_controls_handoff(project_root: Path | str | None = None) -> dict[str, Any]:
    root = Path(project_root).resolve() if project_root is not None else PROJECT_ROOT
    out_dir = root / DEFAULT_HANDOFF_DIR
    out_dir.mkdir(parents=True, exist_ok=True)

    cfg = load_design_requirements(root / DEFAULT_CONFIG_PATH)
    cand = json.loads((root / DEFAULT_CANDIDATE_PATH).read_text(encoding="utf-8"))
    ckpt = json.loads((root / DEFAULT_CHECKPOINT_JSON_PATH).read_text(encoding="utf-8"))
    audit = json.loads((root / DEFAULT_63B_JSON_PATH).read_text(encoding="utf-8"))

    g = cand["geom"]
    el = cfg.electrical_operating_limits
    wc = cfg.winding_and_cooling
    reg = cfg.regulatory_envelope
    p = int(g["pole_pairs"])
    layers = int(wc.coils_per_slot_layers or 2)
    r_ph_180 = float(cand["r_phase_hot_ohm"])
    i_max_pk = park_rms_to_peak(float(el.i_phase_max_arms))
    loss_kwargs: dict[str, Any] = {
        "cfg": cfg,
        "slot_width_m": float(g["slot_body_width_m"]),
        "strand_diam_m": float(wc.strand_or_bar_height_m or 0.0001),
        "n_layers": layers,
        "ew_ratio": float(cfg.rotor_core_and_shaft.overhang_length_m) / float(g["stack_length_m"]),
        "p_fe_ref_rated_w": float(audit["losses_and_bertotti"]["p_fe_rated_w"]),
        "p_fe_pwm_w": float(audit["losses_and_bertotti"]["p_fe_pwm_w"]),
        "p_mag_eddy_3d_w": float(audit["pwm_av_eddy"]["p_mag_eddy_3d_factored_w"]),
        "p_slv_eddy_2d_w": float(audit["pwm_av_eddy"]["p_sleeve_eddy_2d_w"]),
    }

    _, id_grid, iq_grid, pd_by_t, pq_by_t = load_flux_map_lut(root / DEFAULT_FLUX_MAP_CSV_PATH)
    temps_available = sorted(pd_by_t.keys())
    # Select 0, 100, 200 C if present (otherwise fall back to available LUT anchors)
    target_temps = [t for t in (0.0, 100.0, 200.0) if t in pd_by_t]
    if not target_temps:
        target_temps = temps_available

    v_dc_cases = [float(el.v_dc_bus_min_v), float(el.v_dc_bus_nominal_v)]
    speeds = list(range(1000, int(reg.max_operating_speed_rpm) + 1, 1500))
    if int(reg.max_operating_speed_rpm) not in speeds:
        speeds.append(int(reg.max_operating_speed_rpm))
    torques_cmd = [-350.0, -250.0, -150.0, -75.0, 75.0, 150.0, 250.0, 350.0, 415.0]

    # 1. MTPA / MTPV Calibration Tables (CSV)
    cal_rows: list[dict[str, Any]] = []
    for t_c in target_temps:
        r_ph_t = _r_phase_at_temp(r_ph_180, float(wc.max_winding_hotspot_c), t_c)
        pd_t = pd_by_t[t_c]
        pq_t = pq_by_t[t_c]
        for v_dc in v_dc_cases:
            _, v_ph_pk = svpwm_voltage_limits(v_dc, float(el.inverter_modulation_index_max), wc.winding_connection)
            for spd in speeds:
                om = spd * 2.0 * math.pi / 60.0
                for tq in torques_cmd:
                    mode = "drive" if tq >= 0.0 else "regen"
                    pt = solve_lut_mtpa_fw_trajectory(
                        id_grid_a=id_grid,
                        iq_grid_a=iq_grid,
                        psi_d_grid_wb=pd_t,
                        psi_q_grid_wb=pq_t,
                        speed_rpm=float(spd),
                        target_torque_nm=float(tq),
                        v_ph_avail_pk_v=v_ph_pk,
                        i_max_pk_a=i_max_pk,
                        r_phase_ohm=r_ph_t,
                        pole_pairs=p,
                        num_phases=el.num_phases,
                        n_grid_search=41,
                    )
                    if not pt.feasible:
                        continue
                    i_rms = math.hypot(pt.i_d_pk_a, pt.i_q_pk_a) / math.sqrt(2.0)
                    ls = _eval_point_losses(
                        i_rms_a=i_rms,
                        speed_rpm=float(spd),
                        v_dc_v=v_dc,
                        mode=mode,
                        r_ph_hot=r_ph_t,
                        **loss_kwargs,
                    )
                    p_shaft = tq * om
                    p_dc = p_shaft + ls["p_motor_loss_w"] + ls["p_inv_loss_w"]
                    cal_rows.append(
                        {
                            "temp_c": round(t_c, 1),
                            "v_dc_v": round(v_dc, 1),
                            "speed_rpm": spd,
                            "torque_cmd_nm": tq,
                            "mode": mode,
                            "i_d_pk_a": round(float(pt.i_d_pk_a), 3),
                            "i_q_pk_a": round(float(pt.i_q_pk_a), 3),
                            "i_phase_rms_a": round(i_rms, 3),
                            "psi_d_wb": round(float(pt.psi_d_wb), 6),
                            "psi_q_wb": round(float(pt.psi_q_wb), 6),
                            "v_ll_pk_v": round(float(pt.v_ph_req_pk_v * math.sqrt(3.0)), 2),
                            "p_shaft_w": round(p_shaft, 1),
                            "p_motor_loss_w": round(ls["p_motor_loss_w"], 1),
                            "p_inv_loss_w": round(ls["p_inv_loss_w"], 1),
                            "p_dc_est_w": round(p_dc, 1),
                            "dc_limit_exceeded": int(abs(p_dc) > RESS_DC_LIMIT_W),
                        }
                    )

    cal_csv_path = out_dir / "mcu_mtpa_mtpv_tables.csv"
    with cal_csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(cal_rows[0].keys()))
        writer.writeheader()
        writer.writerows(cal_rows)

    # 2. REG-34 350.0 kW RESS DC-Power Limiter Schedule (hot 200 C governing motor loss)
    pd_200 = pd_by_t[200.0]
    pq_200 = pq_by_t[200.0]
    dc_limiter_curves: dict[str, list[dict[str, float]]] = {}
    for v_dc in v_dc_cases:
        _, v_ph_pk = svpwm_voltage_limits(v_dc, float(el.inverter_modulation_index_max), wc.winding_connection)
        for mode in ("drive", "regen"):
            key = f"{mode}_{int(v_dc)}v"
            pts: list[dict[str, float]] = []
            for spd in speeds:
                row = _bisect_dc_limited_torque(
                    id_grid=id_grid,
                    iq_grid=iq_grid,
                    pd_grid=pd_200,
                    pq_grid=pq_200,
                    speed_rpm=float(spd),
                    v_ph_pk=v_ph_pk,
                    v_dc_v=v_dc,
                    i_max_pk=i_max_pk,
                    r_ph=r_ph_180,
                    pole_pairs=p,
                    num_phases=el.num_phases,
                    mode=mode,
                    loss_kwargs=loss_kwargs,
                )
                pts.append({"speed_rpm": float(spd), **row})
            dc_limiter_curves[key] = pts

    # Score all 6 mission operating points with and without REG-34 limiter (820 V nom, 200 C)
    _, v_ph_820 = svpwm_voltage_limits(
        float(el.v_dc_bus_nominal_v), float(el.inverter_modulation_index_max), wc.winding_connection
    )
    op_limiter_audit: list[dict[str, Any]] = []
    for op in cfg.duty_cycle_and_objectives.operating_points:
        om = float(op.speed_rpm) * 2.0 * math.pi / 60.0
        pt = solve_lut_mtpa_fw_trajectory(
            id_grid_a=id_grid,
            iq_grid_a=iq_grid,
            psi_d_grid_wb=pd_200,
            psi_q_grid_wb=pq_200,
            speed_rpm=float(op.speed_rpm),
            target_torque_nm=float(op.torque_nm),
            v_ph_avail_pk_v=v_ph_820,
            i_max_pk_a=i_max_pk,
            r_phase_ohm=r_ph_180,
            pole_pairs=p,
            num_phases=el.num_phases,
            n_grid_search=41,
        )
        i_rms = math.hypot(pt.i_d_pk_a, pt.i_q_pk_a) / math.sqrt(2.0)
        ls = _eval_point_losses(
            i_rms_a=i_rms,
            speed_rpm=float(op.speed_rpm),
            v_dc_v=float(el.v_dc_bus_nominal_v),
            mode=op.mode,
            r_ph_hot=r_ph_180,
            **loss_kwargs,
        )
        p_sh = float(op.torque_nm) * om
        p_dc_raw = p_sh + ls["p_motor_loss_w"] + ls["p_inv_loss_w"]
        lim = _bisect_dc_limited_torque(
            id_grid=id_grid,
            iq_grid=iq_grid,
            pd_grid=pd_200,
            pq_grid=pq_200,
            speed_rpm=float(op.speed_rpm),
            v_ph_pk=v_ph_820,
            v_dc_v=float(el.v_dc_bus_nominal_v),
            i_max_pk=i_max_pk,
            r_ph=r_ph_180,
            pole_pairs=p,
            num_phases=el.num_phases,
            mode=op.mode,
            loss_kwargs=loss_kwargs,
        )
        clamped = abs(p_dc_raw) > RESS_DC_LIMIT_W
        op_limiter_audit.append(
            {
                "point_id": op.point_id,
                "mode": op.mode,
                "speed_rpm": float(op.speed_rpm),
                "torque_req_nm": float(op.torque_nm),
                "p_shaft_req_w": round(p_sh, 1),
                "p_dc_unthrottled_w": round(p_dc_raw, 1),
                "limiter_clamps_torque": clamped,
                "torque_cmd_clamped_nm": round(lim["t_dc_limited_nm"] if clamped else float(op.torque_nm), 2),
                "p_dc_clamped_w": round(lim["p_dc_limited_w"] if clamped else p_dc_raw, 1),
                "passes_reg34_350kw_dc": abs(lim["p_dc_limited_w"] if clamped else p_dc_raw) <= RESS_DC_LIMIT_W + 1.0,
            }
        )

    # 3. REC-04 < 10 us Dual-Channel Fail-Safe ASC Latch Timing Budget
    sc = audit["sc_odes"]
    cold_ucg_e_ll_pk_v = float(ckpt["noload"]["back_emf_ll_22krpm"]["fund_pk"]) * float(reg.overspeed_factor) * (
        float(ckpt["flux_map"]["asc_characteristic_current_audit"]["cold_m20c"]["psi_f_wb"])
        / float(ckpt["flux_map"]["psi_f_fea_200c_wb"])
    )
    v_dc_max = float(el.v_dc_bus_max_v)
    v_dc_nom = float(el.v_dc_bus_nominal_v)
    i_case04_cold_pk = float(sc["case04_cold_governing"]["i_phase_pk_a"])
    i_case07_cold_pk = float(sc["case07_cold_open"]["i_phase_pk_a"])
    v_ll_ch2_open_cold = float(sc["case07_cold_open"]["v_ll_healthy_induced_pk_v"])
    # For dual 3-ph channels feeding a <= 1 mF shared DC-link during uncontrolled diode rectification,
    # worst-case DC charging current from both channels combined is bounded by sqrt(3) * I_sc_pk / pi * 2 (avg)
    # or conservatively the peak phase current per channel (2 * I_ch_pk or 2 * I_sc_pk worst spike).
    i_rect_6ph_avg_a = 2.0 * (3.0 / math.pi) * float(sc["case04_cold_governing"]["i_ch_steady_pk_a"])
    i_rect_6ph_peak_transient_a = 2.0 * i_case04_cold_pk
    dv_dt_avg_v_per_us = (i_rect_6ph_avg_a / C_DC_MAX_F) * 1e-6
    dv_dt_pk_v_per_us = (i_rect_6ph_peak_transient_a / C_DC_MAX_F) * 1e-6
    t_latch_req_s = 10.0e-6
    dv_10us_avg_v = dv_dt_avg_v_per_us * 10.0
    dv_10us_pk_v = dv_dt_pk_v_per_us * 10.0
    headroom_from_nom_v = v_dc_max - v_dc_nom
    t_latch_max_from_nom_avg_us = headroom_from_nom_v / dv_dt_avg_v_per_us
    t_latch_max_from_nom_pk_us = headroom_from_nom_v / dv_dt_pk_v_per_us
    # Single-channel fault with Ch.2 open: diode rectification induced voltage
    asc_latch_budget = {
        "c_dc_max_f": C_DC_MAX_F,
        "v_dc_nom_v": v_dc_nom,
        "v_dc_max_v": v_dc_max,
        "headroom_above_nom_v": headroom_from_nom_v,
        "cold_ucg_e_ll_pk_v": round(cold_ucg_e_ll_pk_v, 2),
        "case07_cold_ch2_induced_v_ll_pk": round(v_ll_ch2_open_cold, 2),
        "case04_cold_i_sc_pk_a": round(i_case04_cold_pk, 2),
        "case07_cold_i_sc_pk_a": round(i_case07_cold_pk, 2),
        "i_rect_6ph_steady_avg_a": round(i_rect_6ph_avg_a, 2),
        "i_rect_6ph_peak_transient_a": round(i_rect_6ph_peak_transient_a, 2),
        "dv_dt_steady_avg_v_per_us": round(dv_dt_avg_v_per_us, 3),
        "dv_dt_peak_transient_v_per_us": round(dv_dt_pk_v_per_us, 3),
        "target_latch_latency_us": t_latch_req_s * 1e6,
        "dv_at_10us_steady_avg_v": round(dv_10us_avg_v, 2),
        "dv_at_10us_peak_transient_v": round(dv_10us_pk_v, 2),
        "v_dc_after_10us_from_nom_pk_v": round(v_dc_nom + dv_10us_pk_v, 2),
        "t_latch_max_from_nom_steady_us": round(t_latch_max_from_nom_avg_us, 1),
        "t_latch_max_from_nom_peak_us": round(t_latch_max_from_nom_pk_us, 1),
        "passes_10us_under_1000v_from_nom": (v_dc_nom + dv_10us_pk_v) < v_dc_max,
        "dual_channel_coordination_note": (
            "Hardware gate-drive CPLD must assert symmetrical 3-phase ASC on BOTH Channel 1 and Channel 2 "
            "simultaneously within <= 10 us of UV/OV/loss-of-PWM fault so Channel 2 cannot diode-rectify "
            f"{v_ll_ch2_open_cold:.1f} V_ll,pk onto the <= 1 mF DC link."
        ),
        "reg_17_i_ch_cold_note": (
            "Reconciled cold I_ch sources: 6.3b case04_cold_governing steady I_ch = "
            f"{sc['case04_cold_governing']['i_ch_steady_pk_a']/math.sqrt(2.0):.1f} A_rms; "
            f"asc_braking_cold peak I_ch = {sc['asc_braking_cold']['i_ch_max_pk_a']/math.sqrt(2.0):.1f} A_rms; "
            f"hot FEA I_ch = {audit['sic_soa']['i_ch_fea_200c_arms']:.1f} A_rms "
            f"(CAS380M17HM3 T_vj = {audit['sic_soa']['cas380_tj_asc_nom_c']:.1f}/{audit['sic_soa']['cas380_tj_asc_cons_c']:.1f} C)."
        ),
    }

    payload = {
        "project_name": cfg.project_metadata.project_name,
        "flux_map_source": str(DEFAULT_FLUX_MAP_CSV_PATH),
        "park_convention": "amplitude_invariant_peak",
        "svpwm_convention": f"V_ll_pk = m_i * V_dc (m_i_max={el.inverter_modulation_index_max})",
        "calibration_row_count": len(cal_rows),
        "calibration_csv_path": str(DEFAULT_HANDOFF_DIR / "mcu_mtpa_mtpv_tables.csv"),
        "ress_dc_limit_w": RESS_DC_LIMIT_W,
        "dc_limiter_curves": dc_limiter_curves,
        "mission_op_limiter_audit": op_limiter_audit,
        "asc_latch_budget": asc_latch_budget,
    }

    json_path = out_dir / "mcu_controls_handoff.json"
    json_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")

    # Render concise engineering handoff spec Markdown
    lines = [
        "# MCU Controls Handoff Specification — `FE_S13_Rear_MGU_v2`",
        "",
        "- **Source Flux Map:** `docs/flux_map_lut.csv` (`240` nonlinear 2D GetDP rows, `T ∈ {-20, 0, 100, 200} °C`)",
        f"- **Calibration Table:** `docs/handoff/mcu_mtpa_mtpv_tables.csv` (`{len(cal_rows)}` rows across `T = {target_temps} °C`, `V_dc = {v_dc_cases} V`, `1,000–22,000 rpm`)",
        "- **Conventions:** Amplitude-invariant Park peak currents (`hypot(i_d_pk, i_q_pk) = sqrt(2) * I_rms`), SVPWM `V_ll_pk = m_i * V_dc` (`m_i_max = 0.95`).",
        "",
        "## 1. `REG-34` — 350.0 kW RESS DC-Power Limiter Verification (820 V Nom, 200 °C)",
        "",
        "| Operating Point | Mode | Speed (rpm) | Req. Torque (Nm) | Unthrottled `P_dc` (kW) | Clamped? | Clamped Torque (Nm) | Clamped `P_dc` (kW) | `REG-34` |",
        "| :--- | :---: | ---: | ---: | ---: | :---: | ---: | ---: | :---: |",
    ]
    for r in op_limiter_audit:
        lines.append(
            f"| `{r['point_id']}` | `{r['mode']}` | {r['speed_rpm']:.0f} | {r['torque_req_nm']:.1f} | "
            f"{r['p_dc_unthrottled_w']/1e3:.1f} | {'YES' if r['limiter_clamps_torque'] else 'NO'} | "
            f"{r['torque_cmd_clamped_nm']:.1f} | {r['p_dc_clamped_w']/1e3:.1f} | "
            f"**{'PASS' if r['passes_reg34_350kw_dc'] else 'FAIL'}** |"
        )
    lines.extend([
        "",
        "## 2. `REC-04` — `< 10 µs` Dual-Channel Fail-Safe ASC Latch Timing Budget",
        "",
        "| Metric | Value | Limit / Notes |",
        "| :--- | ---: | :--- |",
        f"| Shared DC-link capacitance (`REG-10`) | `{C_DC_MAX_F*1e3:.2f} mF` | FIA Tech Regs Art. 7.1 `<= 1.0 mF` |",
        f"| Cold overspeed UCG `E_ll,pk` (`26,400 rpm`) | `{cold_ucg_e_ll_pk_v:.1f} V` | Exceeds `V_dc_max = 1,000 V` (phase exempt Art. 7.6) |",
        f"| `CASE-07_COLD` Ch.2 open induced `V_ll,pk` | `{v_ll_ch2_open_cold:.1f} V` | Diode rectification active if Ch.2 stays open |",
        f"| Worst 6-ph rectified charging current (steady / transient pk) | `{i_rect_6ph_avg_a:.0f} A` / `{i_rect_6ph_peak_transient_a:.0f} A` | `CASE-04_COLD` |",
        f"| DC-bus `dV/dt` (steady / transient pk) | `{dv_dt_avg_v_per_us:.2f}` / `{dv_dt_pk_v_per_us:.2f} V/µs` | On `1.0 mF` DC link |",
        f"| Voltage rise in `10 µs` (from `820 V` nom, transient pk) | `+{dv_10us_pk_v:.1f} V` → **`{v_dc_nom + dv_10us_pk_v:.1f} V`** | **`< 1,000.0 V` ({'PASS' if asc_latch_budget['passes_10us_under_1000v_from_nom'] else 'FAIL'})** |",
        f"| Max latch latency from `820 V` nom to `1,000 V` (steady / pk) | `{t_latch_max_from_nom_avg_us:.1f} µs` / `{t_latch_max_from_nom_pk_us:.1f} µs` | CPLD target `<= 10.0 µs` |",
        "",
        f"> **Dual-Channel Coordination Requirement:** {asc_latch_budget['dual_channel_coordination_note']}",
        "",
        f"> **Cold `I_ch` Reconciliation:** {asc_latch_budget['reg_17_i_ch_cold_note']}",
        "",
    ])
    md_path = out_dir / "mcu_controls_spec.md"
    md_path.write_text("\n".join(lines), encoding="utf-8")

    print(f"[2A] MCU controls handoff written: {cal_csv_path}, {json_path}, {md_path}")
    print(f"     Calibration rows: {len(cal_rows)} | OP1 clamped: {op_limiter_audit[0]['p_dc_unthrottled_w']/1e3:.1f} -> {op_limiter_audit[0]['p_dc_clamped_w']/1e3:.1f} kW DC")
    print(f"     10 us ASC latch from 820 V nom (transient pk): {v_dc_nom + dv_10us_pk_v:.1f} V < {v_dc_max:.1f} V (max latency {t_latch_max_from_nom_pk_us:.1f} us)")
    return payload


if __name__ == "__main__":
    run_mcu_controls_handoff()
