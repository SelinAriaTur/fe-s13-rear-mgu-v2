# MCU Controls Handoff Specification — `FE_S13_Rear_MGU_v2`

- **Source Flux Map:** `docs/flux_map_lut.csv` (`240` nonlinear 2D GetDP rows, `T ∈ {-20, 0, 100, 200} °C`)
- **Calibration Table:** `docs/handoff/mcu_mtpa_mtpv_tables.csv` (`448` rows across `T = [100.0, 200.0] °C`, `V_dc = [620.0, 820.0] V`, `1,000–22,000 rpm`)
- **Conventions:** Amplitude-invariant Park peak currents (`hypot(i_d_pk, i_q_pk) = sqrt(2) * I_rms`), SVPWM `V_ll_pk = m_i * V_dc` (`m_i_max = 0.95`).

## 1. `REG-34` — 350.0 kW RESS DC-Power Limiter Verification (820 V Nom, 200 °C)

| Operating Point | Mode | Speed (rpm) | Req. Torque (Nm) | Unthrottled `P_dc` (kW) | Clamped? | Clamped Torque (Nm) | Clamped `P_dc` (kW) | `REG-34` |
| :--- | :---: | ---: | ---: | ---: | :---: | ---: | ---: | :---: |
| `OP1_LAUNCH_EXIT` | `drive` | 8000 | 415.0 | 369.6 | YES | 394.2 | 350.0 | **PASS** |
| `OP2_RACE_ACCEL` | `drive` | 13000 | 190.0 | 265.0 | NO | 190.0 | 265.0 | **PASS** |
| `OP3_CRUISE_EM` | `drive` | 16500 | 65.0 | 116.1 | NO | 65.0 | 116.1 | **PASS** |
| `OP4_TOP_SPEED_FW` | `drive` | 21000 | 135.0 | 305.8 | NO | 135.0 | 305.8 | **PASS** |
| `OP5_PEAK_REGEN` | `regen` | 14500 | -230.0 | -340.1 | NO | -230.0 | -340.1 | **PASS** |
| `OP6_LIFT_REGEN` | `regen` | 9500 | -80.0 | -77.1 | NO | -80.0 | -77.1 | **PASS** |

## 2. `REC-04` — `< 10 µs` Dual-Channel Fail-Safe ASC Latch Timing Budget

| Metric | Value | Limit / Notes |
| :--- | ---: | :--- |
| Shared DC-link capacitance (`REG-10`) | `1.00 mF` | FIA Tech Regs Art. 7.1 `<= 1.0 mF` |
| Cold overspeed UCG `E_ll,pk` (`26,400 rpm`) | `1550.7 V` | Exceeds `V_dc_max = 1,000 V` (phase exempt Art. 7.6) |
| `CASE-07_COLD` Ch.2 open induced `V_ll,pk` | `1281.5 V` | Diode rectification active if Ch.2 stays open |
| Worst 6-ph rectified charging current (steady / transient pk) | `862 A` / `1968 A` | `CASE-04_COLD` |
| DC-bus `dV/dt` (steady / transient pk) | `0.86` / `1.97 V/µs` | On `1.0 mF` DC link |
| Voltage rise in `10 µs` (from `820 V` nom, transient pk) | `+19.7 V` → **`839.7 V`** | **`< 1,000.0 V` (PASS)** |
| Max latch latency from `820 V` nom to `1,000 V` (steady / pk) | `208.9 µs` / `91.5 µs` | CPLD target `<= 10.0 µs` |

> **Dual-Channel Coordination Requirement:** Hardware gate-drive CPLD must assert symmetrical 3-phase ASC on BOTH Channel 1 and Channel 2 simultaneously within <= 10 us of UV/OV/loss-of-PWM fault so Channel 2 cannot diode-rectify 1281.5 V_ll,pk onto the <= 1 mF DC link.

> **Cold `I_ch` Reconciliation:** Reconciled cold I_ch sources: 6.3b case04_cold_governing steady I_ch = 319.0 A_rms; asc_braking_cold peak I_ch = 322.5 A_rms; hot FEA I_ch = 305.5 A_rms (CAS380M17HM3 T_vj = 121.6/135.2 C).
