from pathlib import Path
import numpy as np
import pandas as pd
from config import HESSConfig
from vehicle import vehicle_demand
from plant import HESSPlant
from controllers import Controller

COLUMNS=["time_s","vehicle_speed_kmh","P_dem_kW","P_bat_cmd_kW","P_sc_cmd_kW","P_bat_kW","I_bat_A","V_bat_V","SOC_bat","P_sc_kW","V_sc_V","SOC_sc","Vdc_V","P_regen_kW","w_I","w_dI","w_Vdc","w_SC","SOC_sc_ref","solve_time_ms","mpc_cost","constraint_flag","method","scenario"]

def apply_scenario(c,sc):
    if sc=="rbat_plus20": return c.modified(battery_r0_ohm=1.2*c.battery_r0_ohm)
    if sc=="csc_minus20": return c.modified(sc_cap_f=.8*c.sc_cap_f)
    if sc=="mass_plus20": return c.modified(mass_kg=1.2*c.mass_kg)
    return c

def run_simulation(cycle,method,cfg=None,scenario="nominal",ablation="FULL"):
    c=apply_scenario(cfg or HESSConfig(),scenario); dem=vehicle_demand(cycle,c,scenario); plant=HESSPlant(c); ctrl=Controller(method,c,ablation)
    rng=np.random.default_rng(c.seed); rows=[]; prev=float(dem.P_dem_kW.iloc[0])
    for i,r in dem.iterrows():
        p=float(r.P_dem_kW); dp=(p-prev)/c.dt if i else 0.; s=plant.state(); sc=dict(s); pc=p
        if scenario=="sensor_noise":
            sc["soc_b"]=float(np.clip(s["soc_b"]+rng.normal(0,.002),0,1)); sc["soc_sc"]=float(np.clip(s["soc_sc"]+rng.normal(0,.004),0,1)); sc["vdc"]=float(s["vdc"]+rng.normal(0,.7)); pc=float(p+rng.normal(0,1.0))
        pb,ps,tm,cost,w=ctrl.step(pc,dp,sc); s2=plant.step(pb,ps,p)
        # Violation means outside a physical bound; touching an active bound is not counted as a violation.
        flag=int(s2["soc_b"]<c.battery_soc_min-1e-6 or s2["soc_b"]>c.battery_soc_max+1e-6 or s2["vsc"]<c.sc_v_min-1e-6 or s2["vsc"]>c.sc_v_max+1e-6 or s2["vdc"]<c.vdc_min-1e-6 or s2["vdc"]>c.vdc_max+1e-6)
        rows.append({"time_s":float(r.time_s),"vehicle_speed_kmh":float(r.speed_kmh),"P_dem_kW":p,"P_bat_cmd_kW":pb,"P_sc_cmd_kW":ps,
                     "P_bat_kW":s2["pb_act"],"I_bat_A":s2["ibat"],"V_bat_V":s2["vbat"],"SOC_bat":s2["soc_b"],"P_sc_kW":s2["psc_act"],"V_sc_V":s2["vsc"],"SOC_sc":s2["soc_sc"],"Vdc_V":s2["vdc"],
                     "P_regen_kW":max(-p,0.),"w_I":w.get("w_i",np.nan),"w_dI":w.get("w_di",np.nan),"w_Vdc":w.get("w_vdc",np.nan),"w_SC":w.get("w_sc",np.nan),"SOC_sc_ref":w.get("soc_sc_ref",np.nan),
                     "solve_time_ms":tm,"mpc_cost":cost,"constraint_flag":flag,"method":method,"scenario":scenario})
        prev=p
    return pd.DataFrame(rows,columns=COLUMNS)

def save_result(df,path):
    p=Path(path); p.parent.mkdir(parents=True,exist_ok=True); df.to_csv(p,index=False)
