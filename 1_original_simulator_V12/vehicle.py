import numpy as np
import pandas as pd
from config import HESSConfig
G=9.80665

def road_grade_profile(t, scenario):
    g=np.zeros_like(t,dtype=float)
    if scenario=="hill_10pct":
        g[(t>=0.30*t[-1])&(t<=0.65*t[-1])]=0.10
    return g

def vehicle_demand(cycle, cfg:HESSConfig, scenario="nominal"):
    t=cycle.time_s.to_numpy(float); v_kmh=cycle.speed_kmh.to_numpy(float); v=v_kmh/3.6
    # Smooth finite-difference acceleration to avoid interpolation spikes.
    a=np.gradient(v,t,edge_order=1)
    if len(a)>7:
        a=np.convolve(a,np.ones(5)/5.0,mode="same")
    grade=road_grade_profile(t,scenario); th=np.arctan(grade)
    f_roll=cfg.mass_kg*G*cfg.crr*np.cos(th)
    f_aero=0.5*cfg.rho_air*cfg.cd*cfg.frontal_area_m2*v*v
    f_grade=cfg.mass_kg*G*np.sin(th)
    f_acc=cfg.mass_kg*a
    p_wheel=(f_roll+f_aero+f_grade+f_acc)*v/1000.0
    p_dem=np.where(p_wheel>=0,p_wheel/cfg.eta_drive,p_wheel*cfg.eta_regen)
    p_dem=np.clip(p_dem,-cfg.regen_power_max_kw,cfg.motor_power_max_kw)
    if scenario=="load_step":
        mask=(t>=0.45*t[-1])&(t<=0.55*t[-1]); p_dem[mask]+=30.0
        p_dem=np.clip(p_dem,-cfg.regen_power_max_kw,cfg.motor_power_max_kw)
    return pd.DataFrame({"time_s":t,"speed_kmh":v_kmh,"accel_mps2":a,"road_grade":grade,"P_dem_kW":p_dem})
