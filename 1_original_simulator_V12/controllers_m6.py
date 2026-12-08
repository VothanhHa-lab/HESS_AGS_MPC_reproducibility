import time
import numpy as np
from fuzzy import adaptive_fuzzy_scheduler
from mpc_m6 import predictive_mpc

METHODS={
 "M1_RuleBased":"Rule-Based EMS",
 "M2_Fuzzy":"Conventional Fuzzy EMS",
 "M3_MPC":"Fixed-weight MPC",
 "M4_FuzzyMPC":"Fuzzy-assisted MPC",
 "M5_AdaptiveFuzzyMPC":"Proposed V10 Fairness-Only Adaptive Fuzzy-MPC",
}

class Controller:
    def __init__(self, method, c, ablation="FULL"):
        self.method=method; self.c=c; self.ablation=ablation
        self.prev_pb=0.; self.lp_pb=0.; self.cached=None; self.step_count=0

    def fixed(self, sc_ref=None):
        c=self.c
        if sc_ref is None: sc_ref=c.sc_soc0
        return {"w_i":c.w_i,"w_di":c.w_di,"w_vdc":c.w_vdc,"w_sc":c.w_sc,
                "soc_sc_ref":float(sc_ref),"soc_sc_terminal_ref":float(c.sc_soc0),
                "bat_discharge_limit_kw":c.battery_power_discharge_max_kw,
                "sc_discharge_limit_kw":c.sc_power_discharge_max_kw,
                "sc_charge_limit_kw":c.sc_power_charge_max_kw,"w_track_scale":0.0}

    def _fuzzy_pb_target(self, p, dp, s):
        # Retained only as a conventional M2/M4 baseline. M5 V9 does NOT use it.
        c=self.c
        traction=np.clip(max(p,0.0)/(0.55*c.motor_power_max_kw),0,1)
        transient=np.clip(abs(dp)/55.0,0,1)
        share=np.clip(0.28 + 0.30*traction + 0.28*transient, 0.20, 0.82)
        energy_err=c.sc_soc0-s["soc_sc"]
        share *= np.clip(1.0-1.20*max(energy_err,0.0),0.35,1.0)
        share *= np.clip(1.0+0.55*max(-energy_err,0.0),1.0,1.25)
        if p < 0: share=np.clip(.72 + .16*transient, .66, .92)
        return float(np.clip(p*(1-share), -c.battery_power_charge_max_kw, c.battery_power_discharge_max_kw))

    def _fixed_mpc(self, p, dp, s):
        w=self.fixed()
        pb,cost=predictive_mpc(p,dp,s,self.prev_pb,w,self.c)
        return pb,cost,w

    def step(self, p, dp, s):
        t0=time.perf_counter(); c=self.c
        every=max(1,int(round(c.ems_dt/c.dt)))
        if self.cached is None or self.step_count%every==0:
            self.cached=adaptive_fuzzy_scheduler(p,dp,s["soc_b"],s["soc_sc"],s["vdc"],c)
        sched=dict(self.cached); self.step_count+=1; cost=np.nan

        if self.method=="M1_RuleBased":
            alpha=np.exp(-c.dt/1.4); self.lp_pb=alpha*self.lp_pb+(1-alpha)*p
            corr=70.0*(c.sc_soc0-s["soc_sc"])
            pb=float(np.clip(self.lp_pb+corr,-c.battery_power_charge_max_kw,c.battery_power_discharge_max_kw)); w=self.fixed()
        elif self.method=="M2_Fuzzy":
            pb=self._fuzzy_pb_target(p,dp,s); w=sched
        elif self.method=="M3_MPC":
            pb,cost,w=self._fixed_mpc(p,dp,s)
        elif self.method=="M4_FuzzyMPC":
            target=self._fuzzy_pb_target(p,dp,s); w=self.fixed()
            pb,cost=predictive_mpc(p,dp,s,self.prev_pb,w,c,pb_target=target,target_scale=0.35)
        elif self.method=="M5_AdaptiveFuzzyMPC":
            if self.ablation=="A_MPC":
                pb,cost,w=self._fixed_mpc(p,dp,s)
            elif self.ablation=="B_AdaptiveWeights":
                w=sched.copy(); w["soc_sc_ref"]=c.sc_soc0
                pb,cost=predictive_mpc(p,dp,s,self.prev_pb,w,c)
            elif self.ablation=="C_SoftFairness":
                # Fixed weights + common V10 fairness-only soft fairness terms embedded in MPC.
                w=self.fixed(); pb,cost=predictive_mpc(p,dp,s,self.prev_pb,w,c)
            elif self.ablation=="D_MildReserve":
                w=self.fixed(sched["soc_sc_ref"])
                pb,cost=predictive_mpc(p,dp,s,self.prev_pb,w,c)
            else:
                # FULL V10: micro-retuned adaptive weights + mild reserve; no direct fuzzy target.
                w=sched
                pb,cost=predictive_mpc(p,dp,s,self.prev_pb,w,c)
        else:
            raise ValueError(self.method)
        return self._close(pb,p,s,t0,cost,w)

    def _close(self,pb,p,s,t0,cost,w):
        c=self.c; ptotal=p+c.kvdc_kw_per_v*(c.vdc_ref-s["vdc"])
        psc_dis=min(c.sc_power_discharge_max_kw,w.get("sc_discharge_limit_kw",c.sc_power_discharge_max_kw))
        psc_ch=min(c.sc_power_charge_max_kw,w.get("sc_charge_limit_kw",c.sc_power_charge_max_kw))
        psc=float(np.clip(ptotal-pb,-psc_ch,psc_dis))
        pb=float(np.clip(ptotal-psc,-c.battery_power_charge_max_kw,c.battery_power_discharge_max_kw))
        self.prev_pb=pb
        return pb,psc,(time.perf_counter()-t0)*1000.0,cost,w
