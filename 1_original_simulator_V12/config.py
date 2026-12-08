from dataclasses import dataclass, replace

PIPELINE_VERSION = "12.0.0-publication-ready"

# Frozen evaluation profile.
# V12 does NOT tune the controller. These fairness coefficients are frozen
# before publication-oriented evaluation and are reported transparently as a
# trade-off profile rather than treated as a hard pass/fail gate.
FROZEN_PROFILE = {
    "name": "V10_P4_tradeoff",
    "sc_terminal_tolerance": 0.0050,
    "terminal_penalty_scale": 0.0300,
    "sc_running_tolerance": 0.0100,
    "provenance": "Frozen from the V10 fairness-only candidate grid; no V12 tuning is permitted.",
}


@dataclass
class HESSConfig:
    dt: float = 0.10
    ems_dt: float = 0.10
    vdc_ref: float = 650.0
    vdc_min: float = 617.5
    vdc_max: float = 682.5

    # Vehicle / road-load assumptions.
    mass_kg: float = 1800.0
    crr: float = 0.012
    rho_air: float = 1.225
    cd: float = 0.29
    frontal_area_m2: float = 2.25
    eta_drive: float = 0.94
    eta_regen: float = 0.85
    motor_power_max_kw: float = 200.0
    regen_power_max_kw: float = 120.0

    # Battery.
    battery_energy_kwh: float = 75.0
    battery_v_nom: float = 650.0
    battery_r0_ohm: float = 0.060
    battery_soc0: float = 0.80
    battery_soc_min: float = 0.20
    battery_soc_max: float = 0.95
    battery_power_discharge_max_kw: float = 180.0
    battery_power_charge_max_kw: float = 100.0
    battery_current_max_a: float = 320.0
    tau_bat_s: float = 0.12

    # Supercapacitor.
    sc_v_min: float = 250.0
    sc_v_max: float = 400.0
    sc_v0: float = 350.0
    sc_cap_f: float = 220.0
    sc_power_max_kw: float = 150.0
    sc_power_discharge_max_kw: float = 150.0
    sc_power_charge_max_kw: float = 90.0
    sc_soc_min: float = 0.08
    sc_soc_max: float = 0.95
    tau_sc_s: float = 0.04

    # Converters / DC link.
    eta_dc_bat: float = 0.97
    eta_dc_sc: float = 0.97
    cdc_f: float = 0.18
    kvdc_kw_per_v: float = 0.65

    # MPC numerical settings.
    horizon: int = 10
    n_candidates: int = 61
    mpc_fine_candidates: int = 31
    mpc_fine_span_coarse_steps: float = 1.5

    # Fixed-MPC baseline weights.
    w_vdc: float = 2.8
    w_i: float = 1.0
    w_di: float = 0.55
    w_sc: float = 0.95
    w_du: float = 0.18
    w_track: float = 0.0

    # Frozen energy-fairness terms used by the publication evaluation.
    w_terminal_sc: float = 8.0
    w_energy_neutral: float = 1.00
    sc_terminal_tolerance: float = FROZEN_PROFILE["sc_terminal_tolerance"]
    sc_running_tolerance: float = FROZEN_PROFILE["sc_running_tolerance"]
    terminal_penalty_scale: float = FROZEN_PROFILE["terminal_penalty_scale"]

    penalty: float = 4e4
    seed: int = 2026

    @property
    def battery_capacity_ah(self):
        return self.battery_energy_kwh * 1000.0 / self.battery_v_nom

    @property
    def sc_energy_min_j(self):
        return 0.5 * self.sc_cap_f * self.sc_v_min**2

    @property
    def sc_energy_max_j(self):
        return 0.5 * self.sc_cap_f * self.sc_v_max**2

    @property
    def sc_energy0_j(self):
        return 0.5 * self.sc_cap_f * self.sc_v0**2

    @property
    def sc_soc0(self):
        return (self.sc_energy0_j - self.sc_energy_min_j) / max(
            self.sc_energy_max_j - self.sc_energy_min_j, 1e-9
        )

    def modified(self, **kwargs):
        return replace(self, **kwargs)
