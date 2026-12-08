import numpy as np
from config import HESSConfig

class HESSPlant:
    def __init__(self,cfg:HESSConfig):
        self.cfg=cfg; self.soc_b=cfg.battery_soc0; self.esc_j=cfg.sc_energy0_j
        self.vdc=cfg.vdc_ref; self.pb_act=0.0; self.psc_act=0.0; self.ibat=0.0; self.vbat=cfg.battery_v_nom
    def _ocv(self):
        return self.cfg.battery_v_nom*(0.91+0.1125*self.soc_b)
    def _battery_current(self,p_dc_kw):
        c=self.cfg; p_cell_kw=p_dc_kw/c.eta_dc_bat if p_dc_kw>=0 else p_dc_kw*c.eta_dc_bat
        voc=max(self._ocv(),1.0); r=max(c.battery_r0_ohm,1e-6); p=p_cell_kw*1000.0
        disc=voc*voc-4*r*p
        i=(voc-np.sqrt(disc))/(2*r) if disc>=0 else np.sign(p)*c.battery_current_max_a
        i=float(np.clip(i,-c.battery_current_max_a,c.battery_current_max_a)); return i,voc-r*i
    def state(self):
        c=self.cfg; soc_sc=(self.esc_j-c.sc_energy_min_j)/max(c.sc_energy_max_j-c.sc_energy_min_j,1e-9)
        return {"soc_b":float(self.soc_b),"soc_sc":float(soc_sc),"vdc":float(self.vdc),"vbat":float(self.vbat),
                "vsc":float(np.sqrt(max(2*self.esc_j/c.sc_cap_f,0))),"esc_j":float(self.esc_j),"ibat":float(self.ibat),
                "pb_act":float(self.pb_act),"psc_act":float(self.psc_act)}
    def step(self,pb_cmd_kw,psc_cmd_kw,p_dem_kw):
        c=self.cfg
        pb_cmd_kw=float(np.clip(pb_cmd_kw,-c.battery_power_charge_max_kw,c.battery_power_discharge_max_kw))
        psc_cmd_kw=float(np.clip(psc_cmd_kw,-c.sc_power_charge_max_kw,c.sc_power_discharge_max_kw))
        # Internal sub-stepping keeps the averaged electrical plant stable even when
        # the outer study uses a coarse drive-cycle/control sample for quick sweeps.
        nsub=max(1,int(np.ceil(c.dt/0.05))); dt=c.dt/nsub
        for _ in range(nsub):
            ab=1-np.exp(-dt/max(c.tau_bat_s,1e-6)); asc=1-np.exp(-dt/max(c.tau_sc_s,1e-6))
            self.pb_act += ab*(pb_cmd_kw-self.pb_act); self.psc_act += asc*(psc_cmd_kw-self.psc_act)
            ib,vb=self._battery_current(self.pb_act); self.ibat,self.vbat=ib,vb
            self.soc_b=float(np.clip(self.soc_b-ib*dt/(c.battery_capacity_ah*3600),c.battery_soc_min,c.battery_soc_max))
            p_cell_kw=self.psc_act/c.eta_dc_sc if self.psc_act>=0 else self.psc_act*c.eta_dc_sc
            if p_cell_kw>0:
                mx=max((self.esc_j-c.sc_energy_min_j)/(1000*dt),0.0); p_cell_kw=min(p_cell_kw,mx); self.psc_act=p_cell_kw*c.eta_dc_sc
            elif p_cell_kw<0:
                mx=max((c.sc_energy_max_j-self.esc_j)/(1000*dt),0.0); p_cell_kw=max(p_cell_kw,-mx); self.psc_act=p_cell_kw/c.eta_dc_sc
            self.esc_j=float(np.clip(self.esc_j-p_cell_kw*1000*dt,c.sc_energy_min_j,c.sc_energy_max_j))
            mismatch_kw=self.pb_act+self.psc_act-p_dem_kw
            # Exact energy-form capacitor update is more stable than explicit dV integration.
            e_dc=max(0.5*c.cdc_f*self.vdc*self.vdc + mismatch_kw*1000*dt, 0.5*c.cdc_f*(0.8*c.vdc_ref)**2)
            self.vdc=float(np.clip(np.sqrt(2*e_dc/c.cdc_f),0.80*c.vdc_ref,1.20*c.vdc_ref))
        return self.state()
