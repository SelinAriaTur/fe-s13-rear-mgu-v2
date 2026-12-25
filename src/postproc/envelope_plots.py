"""Deterministic motor & regen torque-speed and power-speed envelope computation and PNG plotting."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Literal, Sequence

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from scipy.interpolate import RegularGridInterpolator

if TYPE_CHECKING:
    from src.config_loader import DesignRequirements

_PALETTE = (
    "#c0392b",  # low V_dc (red)
    "#2980b9",  # mid-low V_dc (blue)
    "#16a085",  # nominal/regen V_dc (teal)
    "#27ae60",  # high V_dc (green)
    "#8e44ad",  # extra (purple)
    "#d35400",  # extra (orange)
)


@dataclass(frozen=True)
class TorquePowerSpeedCurve:
    """Signed torque-speed and shaft-power-speed envelope curve for one (V_dc, mode, rating)."""

    label: str
    v_dc_v: float
    mode: Literal["drive", "regen"]
    rating: Literal["peak", "continuous"]
    speeds_rpm: tuple[float, ...]
    torques_nm: tuple[float, ...]
    powers_w: tuple[float, ...]


def _normalize_voltage_sweep(
    v_dc_voltages_v: Sequence[tuple[str, float]] | Sequence[float],
) -> list[tuple[str, float]]:
    items: list[tuple[str, float]] = []
    for entry in v_dc_voltages_v:
        if isinstance(entry, tuple):
            lbl, v = str(entry[0]), float(entry[1])
        else:
            v = float(entry)
            lbl = f"{v:.0f} V"
        if v <= 0.0:
            raise ValueError(f"DC-bus voltage must be > 0, got {v}.")
        items.append((lbl, v))
    if not items:
        raise ValueError("v_dc_voltages_v must be non-empty.")
    items.sort(key=lambda pair: pair[1])
    return items


def dc_bus_voltage_sweep_from_config(cfg: DesignRequirements) -> list[tuple[str, float]]:
    """Collect sorted distinct (label, V_dc) sweep points from cfg.electrical_operating_limits."""
    el = cfg.electrical_operating_limits
    candidates: list[tuple[str, float]] = [
        ("V_dc_min", float(el.v_dc_bus_min_v)),
        ("V_dc_nom", float(el.v_dc_bus_nominal_v)),
    ]
    v_regen = getattr(el, "v_dc_bus_regen_v", None)
    if v_regen is not None:
        candidates.append(("V_dc_regen", float(v_regen)))
    candidates.append(("V_dc_max", float(el.v_dc_bus_max_v)))
    candidates.sort(key=lambda pair: pair[1])

    dedup: list[tuple[str, float]] = []
    for lbl, v in candidates:
        if dedup and abs(v - dedup[-1][1]) < 0.1:
            prev_lbl, prev_v = dedup[-1]
            if lbl not in prev_lbl:
                dedup[-1] = (f"{prev_lbl}/{lbl}", prev_v)
        else:
            dedup.append((lbl, v))
    return dedup


def _phase_voltage_and_current_limits(
    v_dc_v: float,
    inverter_modulation_index_max: float,
    i_phase_rms_a: float,
    winding_connection: Literal["star_isolated", "star_grounded", "delta"],
    dead_time_drop_ll_pk_v: float,
    r_ds_on_ohm: float,
    mode: Literal["drive", "regen"],
) -> tuple[float, float]:
    """Match evaluate_dq_voltage_speed_reachability() star/delta and drive/regen drop signs."""
    is_delta = winding_connection == "delta"
    i_lim_pk = (math.sqrt(2.0) * i_phase_rms_a) / (math.sqrt(3.0) if is_delta else 1.0)
    v_ir_ll = math.sqrt(3.0) * math.sqrt(2.0) * i_phase_rms_a * r_ds_on_ohm
    if mode == "drive":
        v_ll_avail = max(
            0.0, inverter_modulation_index_max * v_dc_v - dead_time_drop_ll_pk_v - v_ir_ll
        )
    else:
        v_ll_avail = inverter_modulation_index_max * v_dc_v + dead_time_drop_ll_pk_v + v_ir_ll
    v_ph_avail = v_ll_avail if is_delta else (v_ll_avail / math.sqrt(3.0))
    return v_ph_avail, i_lim_pk


def compute_analytical_torque_power_envelope(
    psi_f_wb: float,
    l_d_total_h: float,
    l_q_total_h: float,
    r_phase_ohm: float,
    pole_pairs: int,
    num_phases: Literal[3, 6],
    v_dc_voltages_v: Sequence[tuple[str, float]] | Sequence[float],
    inverter_modulation_index_max: float,
    i_phase_max_arms: float,
    max_operating_speed_rpm: float,
    i_phase_cont_arms: float | None = None,
    winding_connection: Literal["star_isolated", "star_grounded", "delta"] = "star_isolated",
    dead_time_drop_ll_pk_v: float = 0.0,
    r_ds_on_ohm: float = 0.0,
    min_speed_rpm: float | None = None,
    n_speeds: int = 80,
    n_id_scan: int = 240,
) -> list[TorquePowerSpeedCurve]:
    """Compute signed analytical d-q motor & regen torque-speed and power-speed envelopes."""
    if (
        psi_f_wb <= 0.0
        or l_d_total_h <= 0.0
        or l_q_total_h <= 0.0
        or r_phase_ohm <= 0.0
        or pole_pairs < 1
        or num_phases not in (3, 6)
    ):
        raise ValueError("Invalid machine d-q electrical parameters.")
    if (
        not (0.0 < inverter_modulation_index_max <= 1.103)
        or i_phase_max_arms <= 0.0
        or max_operating_speed_rpm <= 0.0
        or n_speeds < 2
        or n_id_scan < 10
    ):
        raise ValueError("Invalid modulation index, current, speed, or scan resolution.")
    if i_phase_cont_arms is not None and (i_phase_cont_arms <= 0.0 or i_phase_cont_arms > i_phase_max_arms):
        raise ValueError("i_phase_cont_arms must satisfy 0 < i_phase_cont_arms <= i_phase_max_arms.")
    if winding_connection not in ("star_isolated", "star_grounded", "delta"):
        raise ValueError(f"Unsupported winding_connection: {winding_connection!r}")

    voltages = _normalize_voltage_sweep(v_dc_voltages_v)
    spd_min = (max_operating_speed_rpm / n_speeds) if min_speed_rpm is None else float(min_speed_rpm)
    if spd_min < 0.0 or spd_min >= max_operating_speed_rpm:
        raise ValueError("min_speed_rpm must satisfy 0 <= min_speed_rpm < max_operating_speed_rpm.")
    speeds = np.linspace(spd_min, max_operating_speed_rpm, n_speeds)
    omega_m = speeds * (2.0 * math.pi / 60.0)
    omega_e = pole_pairs * omega_m
    torque_k = 0.5 * num_phases * pole_pairs

    ratings: list[tuple[Literal["peak", "continuous"], float]] = [("peak", float(i_phase_max_arms))]
    if i_phase_cont_arms is not None:
        ratings.append(("continuous", float(i_phase_cont_arms)))

    curves: list[TorquePowerSpeedCurve] = []
    for v_lbl, v_dc in voltages:
        for rating, i_rms in ratings:
            for mode in ("drive", "regen"):
                mode_lit: Literal["drive", "regen"] = "drive" if mode == "drive" else "regen"
                v_ph_avail, i_lim_pk = _phase_voltage_and_current_limits(
                    v_dc_v=v_dc,
                    inverter_modulation_index_max=inverter_modulation_index_max,
                    i_phase_rms_a=i_rms,
                    winding_connection=winding_connection,
                    dead_time_drop_ll_pk_v=dead_time_drop_ll_pk_v,
                    r_ds_on_ohm=r_ds_on_ohm,
                    mode=mode_lit,
                )
                iq_sign = 1.0 if mode == "drive" else -1.0
                id_grid = np.linspace(-i_lim_pk, 0.0, n_id_scan + 1)
                iq_curr = np.sqrt(np.maximum(0.0, i_lim_pk**2 - id_grid**2))

                torques: list[float] = []
                powers: list[float] = []
                for om_e, om_m in zip(omega_e, omega_m):
                    a_q = r_phase_ohm**2 + (om_e * l_q_total_h) ** 2
                    b_q = (
                        2.0
                        * iq_sign
                        * r_phase_ohm
                        * om_e
                        * (psi_f_wb + (l_d_total_h - l_q_total_h) * id_grid)
                    )
                    c_q = (
                        (r_phase_ohm * id_grid) ** 2
                        + (om_e * (psi_f_wb + l_d_total_h * id_grid)) ** 2
                        - v_ph_avail**2
                    )
                    disc = b_q**2 - 4.0 * a_q * c_q
                    feas = disc >= 0.0
                    sqrt_disc = np.sqrt(np.maximum(0.0, disc))
                    iq_volt = np.where(feas, (-b_q + sqrt_disc) / (2.0 * a_q), -1.0)
                    iq_mag = np.where(iq_volt >= 0.0, np.minimum(iq_curr, iq_volt), 0.0)
                    t_mag = torque_k * (psi_f_wb + (l_d_total_h - l_q_total_h) * id_grid) * iq_mag
                    best_mag = float(np.max(t_mag)) if np.any(t_mag > 0.0) else 0.0
                    t_signed = best_mag if mode == "drive" else -best_mag
                    torques.append(t_signed)
                    powers.append(t_signed * float(om_m))

                curves.append(
                    TorquePowerSpeedCurve(
                        label=v_lbl,
                        v_dc_v=v_dc,
                        mode=mode_lit,
                        rating=rating,
                        speeds_rpm=tuple(float(s) for s in speeds),
                        torques_nm=tuple(torques),
                        powers_w=tuple(powers),
                    )
                )
    return curves


def compute_lut_torque_power_envelope(
    id_grid_a: Sequence[float],
    iq_grid_a: Sequence[float],
    psi_d_grid_wb: Sequence[Sequence[float]],
    psi_q_grid_wb: Sequence[Sequence[float]],
    r_phase_ohm: float,
    pole_pairs: int,
    num_phases: Literal[3, 6],
    v_dc_voltages_v: Sequence[tuple[str, float]] | Sequence[float],
    inverter_modulation_index_max: float,
    i_phase_max_arms: float,
    max_operating_speed_rpm: float,
    i_phase_cont_arms: float | None = None,
    winding_connection: Literal["star_isolated", "star_grounded", "delta"] = "star_isolated",
    dead_time_drop_ll_pk_v: float = 0.0,
    r_ds_on_ohm: float = 0.0,
    min_speed_rpm: float | None = None,
    n_speeds: int = 60,
    n_grid: int = 81,
) -> list[TorquePowerSpeedCurve]:
    """Compute signed motor & regen torque/power-speed envelopes from a cross-saturated FEA LUT."""
    if r_phase_ohm <= 0.0 or pole_pairs < 1 or num_phases not in (3, 6):
        raise ValueError("Invalid r_phase_ohm, pole_pairs, or num_phases.")
    if (
        not (0.0 < inverter_modulation_index_max <= 1.103)
        or i_phase_max_arms <= 0.0
        or max_operating_speed_rpm <= 0.0
        or n_speeds < 2
        or n_grid < 11
    ):
        raise ValueError("Invalid modulation index, current, speed, or grid resolution.")
    if i_phase_cont_arms is not None and (i_phase_cont_arms <= 0.0 or i_phase_cont_arms > i_phase_max_arms):
        raise ValueError("i_phase_cont_arms must satisfy 0 < i_phase_cont_arms <= i_phase_max_arms.")
    if winding_connection not in ("star_isolated", "star_grounded", "delta"):
        raise ValueError(f"Unsupported winding_connection: {winding_connection!r}")

    id_arr = np.asarray(id_grid_a, dtype=float)
    iq_arr = np.asarray(iq_grid_a, dtype=float)
    pd_grid = np.asarray(psi_d_grid_wb, dtype=float)
    pq_grid = np.asarray(psi_q_grid_wb, dtype=float)
    interp_pd = RegularGridInterpolator((id_arr, iq_arr), pd_grid, method="linear", bounds_error=True)
    interp_pq = RegularGridInterpolator((id_arr, iq_arr), pq_grid, method="linear", bounds_error=True)
    is_one_quadrant_zero = float(iq_arr[0]) >= -1e-9 and math.isclose(float(iq_arr[0]), 0.0, abs_tol=1e-9)
    if not is_one_quadrant_zero and float(iq_arr[0]) > 1e-9:
        raise ValueError("Regen envelope requires iq_grid_a starting at 0.0 or negative i_q values.")

    voltages = _normalize_voltage_sweep(v_dc_voltages_v)
    spd_min = (max_operating_speed_rpm / n_speeds) if min_speed_rpm is None else float(min_speed_rpm)
    if spd_min < 0.0 or spd_min >= max_operating_speed_rpm:
        raise ValueError("min_speed_rpm must satisfy 0 <= min_speed_rpm < max_operating_speed_rpm.")
    speeds = np.linspace(spd_min, max_operating_speed_rpm, n_speeds)
    omega_m = speeds * (2.0 * math.pi / 60.0)
    omega_e = pole_pairs * omega_m
    torque_k = 0.5 * num_phases * pole_pairs

    ratings: list[tuple[Literal["peak", "continuous"], float]] = [("peak", float(i_phase_max_arms))]
    if i_phase_cont_arms is not None:
        ratings.append(("continuous", float(i_phase_cont_arms)))

    curves: list[TorquePowerSpeedCurve] = []
    for v_lbl, v_dc in voltages:
        for rating, i_rms in ratings:
            for mode in ("drive", "regen"):
                mode_lit: Literal["drive", "regen"] = "drive" if mode == "drive" else "regen"
                v_ph_avail, i_lim_pk = _phase_voltage_and_current_limits(
                    v_dc_v=v_dc,
                    inverter_modulation_index_max=inverter_modulation_index_max,
                    i_phase_rms_a=i_rms,
                    winding_connection=winding_connection,
                    dead_time_drop_ll_pk_v=dead_time_drop_ll_pk_v,
                    r_ds_on_ohm=r_ds_on_ohm,
                    mode=mode_lit,
                )
                id_lo = max(float(id_arr[0]), -i_lim_pk)
                id_hi = min(float(id_arr[-1]), 0.0 if float(id_arr[-1]) >= 0.0 else float(id_arr[-1]))
                if mode == "drive":
                    iq_lo = max(float(iq_arr[0]), 0.0)
                    iq_hi = min(float(iq_arr[-1]), i_lim_pk)
                elif is_one_quadrant_zero:
                    iq_lo = max(-float(iq_arr[-1]), -i_lim_pk)
                    iq_hi = 0.0
                else:
                    iq_lo = max(float(iq_arr[0]), -i_lim_pk)
                    iq_hi = min(float(iq_arr[-1]), 0.0)

                id_vec = np.linspace(id_lo, id_hi, n_grid)
                iq_vec = np.linspace(iq_lo, iq_hi, n_grid)
                dd, qq = np.meshgrid(id_vec, iq_vec, indexing="ij")
                dd_f = dd.ravel()
                qq_f = qq.ravel()
                in_circle = np.hypot(dd_f, qq_f) <= i_lim_pk + 1e-9
                dd_f = dd_f[in_circle]
                qq_f = qq_f[in_circle]

                if is_one_quadrant_zero and mode == "regen":
                    pts = np.column_stack([dd_f, -qq_f])
                    pd_v = interp_pd(pts)
                    pq_v = -interp_pq(pts)
                else:
                    pts = np.column_stack([dd_f, qq_f])
                    pd_v = interp_pd(pts)
                    pq_v = interp_pq(pts)

                t_v = torque_k * (pd_v * qq_f - pq_v * dd_f)
                r_id = r_phase_ohm * dd_f
                r_iq = r_phase_ohm * qq_f
                v_lim2 = v_ph_avail**2

                torques: list[float] = []
                powers: list[float] = []
                for om_e, om_m in zip(omega_e, omega_m):
                    vd = r_id - om_e * pq_v
                    vq = r_iq + om_e * pd_v
                    feas = (vd * vd + vq * vq) <= v_lim2 + 1e-9
                    if np.any(feas):
                        if mode == "drive":
                            best_t = max(0.0, float(np.max(t_v[feas])))
                        else:
                            best_t = min(0.0, float(np.min(t_v[feas])))
                    else:
                        best_t = 0.0
                    torques.append(best_t)
                    powers.append(best_t * float(om_m))

                curves.append(
                    TorquePowerSpeedCurve(
                        label=v_lbl,
                        v_dc_v=v_dc,
                        mode=mode_lit,
                        rating=rating,
                        speeds_rpm=tuple(float(s) for s in speeds),
                        torques_nm=tuple(torques),
                        powers_w=tuple(powers),
                    )
                )
    return curves


def plot_torque_power_speed_curves(
    curves: Sequence[TorquePowerSpeedCurve],
    output_path: Path,
    title: str = "Torque-Speed & Power-Speed Envelopes (Motor & Regen)",
    cfg: DesignRequirements | None = None,
    base_speed_rpm: float | None = None,
    max_operating_speed_rpm: float | None = None,
    comparison_curves: Sequence[TorquePowerSpeedCurve] | None = None,
    comparison_label: str = "Stage 5 Analytical",
    caption: str | None = None,
    dpi: int = 160,
) -> Path:
    """Render stacked motor+regen Torque-Speed and Power-Speed PNG with target/mission overlays."""
    if not curves:
        raise ValueError("curves must be non-empty.")

    unique_voltages = sorted({c.v_dc_v for c in curves})
    color_by_v = {v: _PALETTE[idx % len(_PALETTE)] for idx, v in enumerate(unique_voltages)}
    label_by_v: dict[float, str] = {}
    for c in curves:
        label_by_v.setdefault(c.v_dc_v, c.label)

    fig_h = 8.3 if caption else 8.1
    fig = Figure(figsize=(10.5, fig_h), dpi=dpi)
    FigureCanvasAgg(fig)
    ax_t, ax_p = fig.subplots(2, 1, sharex=True)

    if comparison_curves:
        for cc in comparison_curves:
            ls = ":" if cc.rating == "peak" else (0, (1, 3))
            ax_t.plot(cc.speeds_rpm, cc.torques_nm, color="#7f8c8d", linestyle=ls, linewidth=1.1, alpha=0.8)
            ax_p.plot(
                cc.speeds_rpm,
                [p / 1e3 for p in cc.powers_w],
                color="#7f8c8d",
                linestyle=ls,
                linewidth=1.1,
                alpha=0.8,
            )

    for c in curves:
        col = color_by_v[c.v_dc_v]
        ls = "-" if c.rating == "peak" else "--"
        lw = 2.0 if c.rating == "peak" else 1.5
        ax_t.plot(c.speeds_rpm, c.torques_nm, color=col, linestyle=ls, linewidth=lw)
        ax_p.plot(c.speeds_rpm, [p / 1e3 for p in c.powers_w], color=col, linestyle=ls, linewidth=lw)

    ax_t.axhline(0.0, color="#2c3e50", linewidth=0.9)
    ax_p.axhline(0.0, color="#2c3e50", linewidth=0.9)

    b_spd = base_speed_rpm
    m_spd = max_operating_speed_rpm
    if cfg is not None:
        env = cfg.regulatory_envelope
        duty = cfg.duty_cycle_and_objectives
        el = cfg.electrical_operating_limits
        b_spd = env.base_speed_rpm if b_spd is None else b_spd
        m_spd = env.max_operating_speed_rpm if m_spd is None else m_spd

        p_pk_kw = el.peak_active_power_w / 1e3
        p_cont_kw = duty.continuous_active_power_w / 1e3
        p_reg_kw = duty.peak_regen_power_w / 1e3
        ax_p.axhline(p_pk_kw, color="#1a1a1a", linestyle="-.", linewidth=0.9, alpha=0.65)
        ax_p.axhline(p_cont_kw, color="#555555", linestyle=":", linewidth=0.9, alpha=0.75)
        ax_p.axhline(-p_reg_kw, color="#1a1a1a", linestyle="-.", linewidth=0.9, alpha=0.65)

        omega_base = b_spd * (2.0 * math.pi / 60.0)
        if omega_base > 0.0:
            ax_t.plot(
                [b_spd],
                [el.peak_active_power_w / omega_base],
                marker="D",
                markersize=6,
                color="#1a1a1a",
                zorder=5,
            )

        op_drv_spd = [op.speed_rpm for op in duty.operating_points if op.mode == "drive"]
        op_drv_t = [op.torque_nm for op in duty.operating_points if op.mode == "drive"]
        op_drv_p = [op.torque_nm * op.speed_rpm * (2.0 * math.pi / 60.0) / 1e3 for op in duty.operating_points if op.mode == "drive"]
        op_reg_spd = [op.speed_rpm for op in duty.operating_points if op.mode == "regen"]
        op_reg_t = [op.torque_nm for op in duty.operating_points if op.mode == "regen"]
        op_reg_p = [op.torque_nm * op.speed_rpm * (2.0 * math.pi / 60.0) / 1e3 for op in duty.operating_points if op.mode == "regen"]
        if op_drv_spd:
            ax_t.scatter(op_drv_spd, op_drv_t, marker="o", s=34, color="#111111", zorder=6)
            ax_p.scatter(op_drv_spd, op_drv_p, marker="o", s=34, color="#111111", zorder=6)
        if op_reg_spd:
            ax_t.scatter(op_reg_spd, op_reg_t, marker="s", s=34, color="#111111", facecolor="none", linewidths=1.3, zorder=6)
            ax_p.scatter(op_reg_spd, op_reg_p, marker="s", s=34, color="#111111", facecolor="none", linewidths=1.3, zorder=6)

    for ax in (ax_t, ax_p):
        if b_spd is not None:
            ax.axvline(b_spd, color="#7f8c8d", linestyle="--", linewidth=0.8, alpha=0.7)
        if m_spd is not None:
            ax.axvline(m_spd, color="#7f8c8d", linestyle="--", linewidth=0.8, alpha=0.7)
        ax.grid(True, linestyle=":", linewidth=0.6, alpha=0.65)

    ax_t.set_ylabel("Torque (N·m)")
    ax_p.set_ylabel("Shaft Power (kW)")
    ax_p.set_xlabel("Speed (RPM)")
    fig.suptitle(title, fontsize=12.0, fontweight="semibold", y=0.985)

    legend_handles: list[Line2D] = [
        Line2D([0], [0], color=color_by_v[v], lw=2.0, label=f"{label_by_v[v]} ({v:.0f} V)")
        for v in unique_voltages
    ]
    legend_handles.append(Line2D([0], [0], color="#333333", lw=2.0, linestyle="-", label="Peak (I_max)"))
    if any(c.rating == "continuous" for c in curves):
        legend_handles.append(Line2D([0], [0], color="#333333", lw=1.5, linestyle="--", label="Continuous (I_cont)"))
    if comparison_curves:
        legend_handles.append(Line2D([0], [0], color="#7f8c8d", lw=1.2, linestyle=":", label=comparison_label))
    if cfg is not None:
        legend_handles.append(
            Line2D([0], [0], color="#111111", marker="o", linestyle="None", markersize=5, label="Drive op. pts")
        )
        legend_handles.append(
            Line2D(
                [0],
                [0],
                color="#111111",
                marker="s",
                markerfacecolor="none",
                linestyle="None",
                markersize=5,
                label="Regen op. pts",
            )
        )
        legend_handles.append(
            Line2D([0], [0], color="#1a1a1a", lw=0.9, linestyle="-.", label="Peak / Regen P target")
        )

    ncol = min(5, max(1, math.ceil(len(legend_handles) / 2))) if len(legend_handles) > 4 else len(legend_handles)
    fig.legend(
        handles=legend_handles,
        loc="upper center",
        bbox_to_anchor=(0.5, 0.945),
        ncol=ncol,
        fontsize=8.0,
        frameon=True,
        framealpha=0.95,
    )
    top_rect = 0.865 if len(legend_handles) > 4 else 0.905
    bottom_rect = 0.048 if caption else 0.0
    if caption:
        fig.text(
            0.5,
            0.012,
            caption,
            ha="center",
            va="bottom",
            fontsize=8.5,
            style="italic",
            color="#2c3e50",
        )
    fig.tight_layout(rect=(0.0, bottom_rect, 1.0, top_rect))

    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, format="png", dpi=dpi)
    return out
