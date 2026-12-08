"""Redraw Fig. 2 (architecture) and Fig. 3 (weight scheduling) with the exact expressions,
bounds and notation of Sections 3.1.1-3.1.7 (sat operator, w_V, Eq. numbers)."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

plt.rcParams.update({'font.family': 'DejaVu Sans', 'mathtext.fontset': 'dejavusans', 'font.size': 11})
C = dict(inp=('#f2f2f2', '#555555'), sch=('#e3eefb', '#1f5fa8'), mpc=('#e6f4e6', '#2e7d32'),
         ref=('#fff1e0', '#d9730d'), pl=('#ececec', '#444444'), w=('#ffffff', '#555555'))


def box(ax, x, y, w, h, key, title=None, lines=(), fs=10.5, tfs=11.7, dy=None, align='left', pad=0.012):
    fc, ec = C[key]
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.004,rounding_size=0.012',
                                fc=fc, ec=ec, lw=1.3))
    ty = y + h - 0.028
    if title:
        ax.text(x + w / 2, ty, title, ha='center', va='top', fontsize=tfs, weight='bold', color=ec)
        ty -= 0.040 + 0.012 * title.count('\n') * 2.6
    dy = dy or 0.038
    for ln in lines:
        if align == 'left':
            ax.text(x + pad, ty, ln, ha='left', va='top', fontsize=fs)
        else:
            ax.text(x + w / 2, ty, ln, ha='center', va='top', fontsize=fs)
        ty -= dy


def arrow(ax, p, q, col='#333333', lw=1.4, style='-|>'):
    ax.annotate('', xy=q, xytext=p, arrowprops=dict(arrowstyle=style, color=col, lw=lw, shrinkA=0, shrinkB=0))


def poly(ax, pts, col='#333333', lw=1.4):
    for a, b in zip(pts[:-2], pts[1:-1]):
        ax.plot([a[0], b[0]], [a[1], b[1]], color=col, lw=lw)
    arrow(ax, pts[-2], pts[-1], col, lw)


# =============================================================================== Fig. 3
fig = plt.figure(figsize=(13.0, 7.6))
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis('off')

box(ax, 0.010, 0.40, 0.115, 0.55, 'inp', 'Measured\ninputs',
    [r'$P_{\mathrm{dem}}(k)$', r'$\Delta P_{\mathrm{dem}}(k)$', r'$SOC_b(k)$', r'$SOC_{sc}(k)$',
     r'$V_{dc}(k)$', r'$SOC_{sc,0}$'], fs=11.6, dy=0.060, align='center')

box(ax, 0.145, 0.40, 0.255, 0.55, 'sch', 'Activation grades (Sec. 3.1.2)', [
    r'$\mu_{tr}=\mathrm{sat}_{[0,1]}\!\left(\frac{\max(P_{\mathrm{dem}},0)}{0.75\,P_{\mathrm{mot,max}}}\right)$',
    r'$\mu_{br}=\mathrm{sat}_{[0,1]}\!\left(\frac{\max(-P_{\mathrm{dem}},0)}{0.85\,P_{\mathrm{reg,max}}}\right)$',
    r'$\mu_{\Delta P}=\mathrm{sat}_{[0,1]}\!\left(\frac{|\Delta P_{\mathrm{dem}}|}{70}\right)$',
    r'$\mu_{V}=\mathrm{sat}_{[0,1]}\!\left(\frac{|V_{dc}-V_{dc}^{\star}|}{12}\right)$',
    r'$\mu_{b,\mathrm{low}}=\mathrm{sat}_{[0,1]}\!\left(\frac{0.48-SOC_b}{0.23}\right)$',
    r'$\mu_{\mathrm{drift}}=\mathrm{sat}_{[0,1]}\!\left(\frac{|SOC_{sc}-SOC_{sc,0}|}{0.030}\right)$'],
    fs=10.5, dy=0.071)
arrow(ax, (0.125, 0.675), (0.145, 0.675))

box(ax, 0.420, 0.56, 0.170, 0.30, 'sch', 'Composite stress\nactivation, Eq. (9)', [
    r'$\mu_s=\mathrm{sat}_{[0,1]}(0.32\,\mu_{tr}$', r'$\quad+\,0.50\,\mu_{\Delta P}+0.10\,\mu_{b,\mathrm{low}}$',
    r'$\quad+\,0.08\,\mu_{V})$'], fs=10.5, dy=0.045)
arrow(ax, (0.400, 0.71), (0.420, 0.71))

fq = [
    ('f_I', r'$f_I=\mathrm{sat}_{[0.80,\,5.00]}\left(1+4.50\,\mu_s+0.70\,\mu_{\Delta P}\right)$', 'Raise battery-current penalty'),
    (r'f_{\Delta I}', r'$f_{\Delta I}=\mathrm{sat}_{[0.80,\,2.80]}\left(1+1.10\,\mu_s+0.38\,\mu_{\Delta P}\right)$', 'Raise current-variation penalty'),
    ('f_V', r'$f_V=\mathrm{sat}_{[0.98,\,2.10]}\left(1+0.82\,\mu_V+0.28\,\mu_{\Delta P}+0.08\,\mu_{br}\right)$', 'Raise DC-link regulation weight'),
    ('f_{SC}', r'$f_{SC}=\mathrm{sat}_{[0.25,\,1.15]}\left(1-\mu_s+0.15\,\mu_{\mathrm{drift}}\right)$', 'Relax / restore SC tracking'),
]
ys = [0.865, 0.725, 0.585, 0.445]
cols = ['#1f5fa8', '#1f5fa8', '#d9730d', '#2e7d32']
for (n, eq, lab), y, col in zip(fq, ys, cols):
    ax.add_patch(FancyBboxPatch((0.615, y - 0.040), 0.345 - 0.025 + 0.0, 0.105,
                                boxstyle='round,pad=0.004,rounding_size=0.010', fc='white', ec=col, lw=1.3))
    ax.text(0.625, y + 0.045, lab, ha='left', va='center', fontsize=10.5, color=col, weight='bold')
    ax.text(0.625, y + 0.000, eq, ha='left', va='center', fontsize=10.7)
# connectors from mu_s to multipliers
ax.plot([0.590, 0.602], [0.71, 0.71], color='#333', lw=1.3)
ax.plot([0.602, 0.602], [ys[-1] + 0.012, ys[0] + 0.012], color='#333', lw=1.3)
for y in ys:
    arrow(ax, (0.602, y + 0.012), (0.615, y + 0.012))
# drift / grades also feed f_V and f_SC (dashed)
ax.plot([0.400, 0.410, 0.410], [0.455, 0.455, 0.405], color='#2e7d32', lw=1.0, ls='--')
ax.plot([0.410, 0.606], [0.405, 0.405], color='#2e7d32', lw=1.0, ls='--')
arrow(ax, (0.606, 0.405), (0.606, 0.425), '#2e7d32', 1.0)
ax.text(0.415, 0.385, r'$\mu_{V},\ \mu_{br},\ \mu_{\mathrm{drift}}$ enter $f_V$ and $f_{SC}$ directly', fontsize=9.5, color='#2e7d32')

box(ax, 0.975 - 0.0, 0.40, 0.0, 0.0, 'w')  # placeholder (no-op)
# weights block
ax.add_patch(FancyBboxPatch((0.955, 0.40), 0.040, 0.55, boxstyle='round,pad=0.004,rounding_size=0.010',
                            fc=C['sch'][0], ec=C['sch'][1], lw=1.3))
for y in ys:
    arrow(ax, (0.935, y + 0.012), (0.955, y + 0.012))
ax.text(0.975, 0.675, r'$w_q(k)=w_{q,0}\,f_q(k),\ \ q\in\{I,\Delta I,V,SC\}$   Eq. (10)', rotation=90,
        ha='center', va='center', fontsize=10.7)

# baseline weights note
ax.text(0.620, 0.355, r'Baseline: $w_{I,0}=1.0,\ w_{\Delta I,0}=0.55,\ w_{V,0}=2.8,\ w_{SC,0}=0.95$', fontsize=10.5)

# reserve
box(ax, 0.145, 0.055, 0.790, 0.265, 'ref', 'Mild SC reserve and SC reference (Sec. 3.1.4)', [
    r'$r_{SC}=0.007\,\mu_{tr}+0.004\,\mu_{\Delta P}-0.010\,\mu_{br}+r_{\Delta P},\qquad '
    r'r_{\Delta P}=-0.003\,\mathrm{sat}_{[0,1]}\!\left(\frac{-\Delta P_{\mathrm{dem}}-20}{60}\right)\ \ \mathrm{if}\ \Delta P_{\mathrm{dem}}<-20\ \mathrm{kW/s},\ \mathrm{else}\ 0$',
    r'$SOC_{sc}^{ref}(k)=\mathrm{sat}_{[SOC_{sc,0}-0.012,\ SOC_{sc,0}+0.012]}\left(SOC_{sc,0}+r_{SC}\right)$',
    r'$P_{b,\mathrm{dis}}^{\max}(k)=180\,\mathrm{sat}_{[0.55,\,1]}\!\left(\frac{SOC_b-0.20}{0.30}\right)\ \mathrm{kW},\qquad '
    r'P_{sc,\mathrm{dis}}^{\max}(k)=150\,\mathrm{sat}_{[0.40,\,1]}\!\left(\frac{SOC_{sc}-0.08}{0.20}\right)\ \mathrm{kW}$'],
    fs=10.7, dy=0.068, pad=0.02)
poly(ax, [(0.0675, 0.40), (0.0675, 0.18), (0.145, 0.18)], '#d9730d')
ax.text(0.935, 0.010, r'Outputs to the predictive search (Fig. 2): $\mathbf{w}(k)$, $SOC_{sc}^{ref}(k)$, $P_{b,\mathrm{dis}}^{\max}(k)$, $P_{sc,\mathrm{dis}}^{\max}(k)$',
        fontsize=10.5, ha='right', va='bottom', color='#444')
fig.savefig('figures/Fig3_Weight_Scheduling.pdf', bbox_inches='tight')
fig.savefig('figures/Fig3_Weight_Scheduling_preview.png', dpi=110, bbox_inches='tight')
plt.close(fig)

# =============================================================================== Fig. 2
fig = plt.figure(figsize=(13.0, 7.4))
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis('off')
box(ax, 0.010, 0.30, 0.135, 0.64, 'inp', 'Measured\nsignals', [
    r'$P_{\mathrm{dem}}(k)$', r'$\Delta P_{\mathrm{dem}}(k)$', r'$SOC_b(k)$', r'$V_{sc}(k)\rightarrow SOC_{sc}(k)$',
    r'$V_{dc}(k)$', r'$I_b(k),\ V_b(k)$', r'$P_b^{\star}(k-1)$'], fs=11.2, dy=0.066, align='center')

box(ax, 0.175, 0.62, 0.43, 0.32, 'sch', 'Activation-grade scheduler (Sec. 3.1.2-3.1.4, Fig. 3)', [
    r'grades $\mu_{tr},\mu_{br},\mu_{\Delta P},\mu_V,\mu_{b,\mathrm{low}},\mu_{\mathrm{drift}}$ $\rightarrow$ $\mu_s$, Eq. (9)',
    r'weights $\mathbf{w}(k)=[w_I,\,w_{\Delta I},\,w_V,\,w_{SC}]^{\mathrm{T}}$, Eq. (10)',
    r'SC reference $SOC_{sc}^{ref}(k)$, limits $P_{b,\mathrm{dis}}^{\max}(k)$, $P_{sc,\mathrm{dis}}^{\max}(k)$',
    'no rule base, no defuzzification'], fs=11.0, dy=0.052, pad=0.018)

box(ax, 0.175, 0.04, 0.43, 0.53, 'mpc', 'Predictive coarse-to-fine search (Sec. 3.1.5-3.1.7)', [
    r'$N_p=10$ ($1$ s), $N_c=1$, $\Delta t=0.1$ s; 61 coarse + 31 fine candidates $u$',
    r'$J(u)=\frac{1}{N_p}\sum_{j=1}^{N_p}\![w_I(\frac{\widehat I_{b,j}}{I_{b,\max}})^2'
    r'+w_{\Delta I}(\frac{\Delta\widehat I_{b,j}}{I_{b,\max}})^2$',
    r'$\qquad+\,w_V(\frac{\widehat V_{dc,j}-V_{dc}^{\star}}{25})^2+w_{SC}(\widehat{SOC}_{sc,j}-SOC_{sc}^{ref})^2'
    r'+w_E\,e_{E,j}^2]$',
    r'$\qquad+\,J_T+J_{\Delta u}+J_{\mathrm{con}}$    Eq. (12)',
    r'soft limits ($J_{\mathrm{con}}=\rho\Phi$): $SOC_b$, $SOC_{sc}$, $|I_b|\leq I_{b,\max}$',
    r'M6: keep $u$ if $0.082\leq\widehat{SOC}_{sc,j}\leq0.948$ (16); fallback (17)',
    r'$P_b^{\star}(k)=\mathrm{arg\,min}_u J(u)$'], fs=11.0, dy=0.060, pad=0.018)
arrow(ax, (0.39, 0.62), (0.39, 0.57), '#1f5fa8', 1.6)
ax.text(0.40, 0.595, r'$\mathbf{w}(k)$, $SOC_{sc}^{ref}(k)$, limits', fontsize=10.5, color='#1f5fa8', va='center')
arrow(ax, (0.145, 0.78), (0.175, 0.78)); arrow(ax, (0.145, 0.40), (0.175, 0.40))

box(ax, 0.635, 0.70, 0.355, 0.24, 'ref', 'Power split', [
    r'$P_{\mathrm{tot}}(k)=P_{\mathrm{dem}}(k)+K_V\left[V_{dc}^{\star}-V_{dc}(k)\right]$',
    r'$P_{sc}^{\star}(k)=\mathrm{sat}_{[-P_{sc,\mathrm{ch}}^{\max},\,P_{sc,\mathrm{dis}}^{\max}(k)]}\left(P_{\mathrm{tot}}-P_b^{\star}\right)$'],
    fs=11.0, dy=0.060, pad=0.015)
poly(ax, [(0.605, 0.30), (0.62, 0.30), (0.62, 0.76), (0.635, 0.76)], '#2e7d32', 1.6)
ax.text(0.627, 0.262, r'$P_b^{\star}(k)$', fontsize=11.0, color='#2e7d32', va='top', ha='left')

box(ax, 0.635, 0.28, 0.355, 0.35, 'pl', 'EV-HESS plant (Sec. 2)', [
    r'battery + DC/DC: $\tau_b=0.12$ s, Eqs. (4)-(6)',
    r'SC + DC/DC: $\tau_{sc}=0.04$ s, Eq. (7)',
    r'DC link $C_{dc}=0.18$ F, Eq. (8)',
    r'inverter, motor and vehicle: $P_{\mathrm{dem}}$, Eqs. (2)-(3)',
    'plant sub-step 0.05 s'], fs=11.0, dy=0.062, pad=0.018)
arrow(ax, (0.81, 0.70), (0.81, 0.63), '#d9730d', 1.6)
ax.text(0.82, 0.665, r'$P_b^{\star}(k)$, $P_{sc}^{\star}(k)$', fontsize=10.7, color='#d9730d', va='center')
poly(ax, [(0.81, 0.28), (0.81, 0.012), (0.0775, 0.012), (0.0775, 0.30)], '#555555', 1.3)
ax.text(0.795, 0.10, r'measured feedback' + '\n' + r'(noisy, Sec. 4.1.3)',
        fontsize=10.5, ha='right', va='bottom', color='#444')
fig.savefig('figures/Fig2_ASPC_Architecture.pdf', bbox_inches='tight')
fig.savefig('figures/Fig2_ASPC_Architecture_preview.png', dpi=110, bbox_inches='tight')
plt.close(fig)
print('ok')
