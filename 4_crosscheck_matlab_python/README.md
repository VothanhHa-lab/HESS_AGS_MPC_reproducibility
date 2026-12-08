# Mô hình Simulink dựng lại để kiểm tra chéo bài báo

**Bài báo:** *Activation-Grade-Scheduled Predictive Control for Battery–Supercapacitor Electric-Vehicle Energy Management* (Revision 1, Scientific Reports, 11/2026).

Gói này dựng lại toàn bộ mô hình chỉ từ các phương trình trong bản thảo, không dùng mã gốc. Mục đích là đối chiếu số liệu của bài với một bản thực hiện độc lập.

## 1. Cấu trúc thư mục

| Thư mục / file | Nội dung |
|---|---|
| `matlab/build_hess_simulink.m` | Script tạo `HESS_ASGPC.slx` |
| `matlab/run_hess_simulink.m` | Chạy mô hình Simulink cho 1 chu trình/1 kịch bản, trả về KPI |
| `matlab/run_hess_loop.m` | Vòng lặp MATLAB thuần. Dùng **đúng** các hàm khối và đúng thời điểm tín hiệu như Simulink (chân thứ ba để đối chứng) |
| `matlab/cross_check_tables.m` | Chạy lại 32 kịch bản của Bảng 5–8, 13, 15 và so với số liệu bài báo và bản Python. Xuất CSV và hình |
| `matlab/hess_ems_step.m` | Bộ điều khiển M3/M5/M6 (Algorithm 1, Eq. 9–17) |
| `matlab/hess_battery_step.m`, `hess_sc_step.m`, `hess_dclink_step.m` | Plant một bước con 0,05 s (Eq. 4–8) |
| `matlab/hess_params.m`, `hess_drive_cycle.m`, `hess_kpi.m` | Tham số (Bảng 2, 3), công suất yêu cầu (Eq. 2–3), chỉ tiêu (Eq. 18–26) |
| `python_ref/hess_ref.py` | Bản tham chiếu Python độc lập |
| `cycles/*.csv` | WLTC 3b, UDDS, HWFET, US06 (`time_s, speed_kmh`) lấy từ thư viện NREL FASTSim, commit 63808be |
| `noise/noise_seeds.mat` | Chuỗi nhiễu chuẩn hóa N×4 `[SOCb Vsc Vdc Pdem]`, seed 2026 và 1–20 (numpy `default_rng(seed).standard_normal`) |
| `reference_values.csv` | Số liệu bài báo và kết quả Python cho 32 kịch bản |
| `cross_check_summary.png` | Độ lệch của bản dựng lại so với bài báo |

## 2. Cách chạy (MATLAB R2019b trở lên, Simulink)

```matlab
cd matlab
build_hess_simulink;                      % tạo HESS_ASGPC.slx
K = run_hess_simulink('../cycles/UDDS.csv', struct('method',5))          % M5, Vsc(0)=350 V
K = run_hess_simulink('../cycles/WLTP.csv', struct('method',6,'Vsc0',267)) % M6 near-boundary
R = cross_check_tables;                   % toàn bộ 32 kịch bản -> results_cross_check.csv, figs/
R = cross_check_tables(false);            % như trên nhưng bằng vòng lặp MATLAB (không cần Simulink)
```

Tùy chọn `opt`: `method` (3/5/6), `Vsc0`, `Rb_scale`, `Csc_scale` (sai lệch chỉ ở plant), `scale` (hệ số nhân của Bảng 10), `reserve` (0/1), `margin` (M6), `keepBest`, `noise` (ma trận N×4), `grade` (hàm `theta=f(t,Tend)`).

Thời gian chạy ước tính: khoảng 1 phút cho mỗi chu trình WLTP (MATLAB, vòng lặp).

## 3. Cấu trúc mô hình Simulink

- Bước cơ sở cố định 0,05 s (bước con của plant), solver `FixedStepDiscrete`.
- Khối **EMS (M3-M5-M6)** là MATLAB Function. Khối giải bài toán ở mỗi bước chẵn (Ts = 0,1 s) và giữ lệnh ở bước lẻ. Tham số vào qua `cfg = [method; scale; reserve; margin; keepBest]`.
- **Battery DC-DC / SC DC-DC** là Discrete Transfer Fcn bậc nhất, `α = 1 − exp(−0,05/τ)`, với τb = 0,12 s và τsc = 0,04 s.
- **Battery / Supercapacitor / DC link** là các khối MATLAB Function. Trạng thái giữ bằng Unit Delay (SOCb, Esc, Edc).
- **Đo lường** lấy từ trạng thái trễ một bước con, cộng nhiễu (From Workspace). Nhờ đó mô hình không có vòng đại số.
- Log `simlog` (22 cột, xem chú thích trong `build_hess_simulink.m`). Lấy mẫu tại cuối mỗi bước EMS: `simlog(2:2:end,:)`.

## 4. Các chi tiết bài báo không nêu rõ và lựa chọn của bản dựng lại

Đây là những điểm cần đối chiếu với mã gốc:

1. **Gia tốc:** sai phân trung tâm của vận tốc đã nội suy 0,1 s, sau đó lấy **trung bình trượt 5 mẫu (0,5 s)**. Lựa chọn này cho lại đúng Bảng 4: Pmax/Pmin của cả 4 chu trình, p99 |ΔPdem| = 19–23 kW/s (WLTP/UDDS/HWFET) và 87 kW/s (US06), max 293 kW/s. Nếu không lọc, p99 sẽ là 40–165 kW/s.
2. **Bộ dự báo:** `Ptot,j = P̂dem,j + KVdc(V* − V̂dc,j)` dùng điện áp **dự báo**. Nếu dùng điện áp đo, US06 mất ổn định (RMSE Vdc ≈ 20 V).
3. Trong bộ dự báo, `ΔÎb,1` tính so với dòng đo `Ib(k)`.
4. **Jcon:** Φ là tổng theo chân trời của các bình phương vi phạm. Vi phạm dòng được chuẩn hóa bởi Ib,max (bài không nêu).
5. **Plant:** Pdem(k) giữ không đổi trong 2 bước con. Ib, Vdc được ghi ở cuối mỗi bước 0,1 s. RMS tính trên N lần gọi bộ điều khiển. SOCb kẹp [0, 1]; Vdc kẹp 0,8/1,2·V*.
6. **Điều kiện đầu:** Pb = Psc = 0, Pb*(−1) = 0, Pdem(−1) = 0, Ib = 0.
7. **M3** là cùng bộ máy với M5 nhưng các hệ số nhân bằng 1 (vẫn giữ số hạng dự trữ SC và giới hạn phụ thuộc trạng thái).
8. **Dốc 10%:** θ = arctan(0,10) trong khoảng 30–65% thời lượng chu trình.
9. **Nhiễu:** `numpy.random.default_rng(seed).standard_normal((N,4))`, thứ tự [SOCb, Vsc, Vdc, Pdem], σ = [0,002; 1 V; 0,7 V; 1 kW].

## 5. Kết quả kiểm tra chéo (đã chạy: Python và vòng lặp MATLAB/Octave)

- **Python ↔ vòng lặp MATLAB:** trùng tới 4 chữ số thập phân (đã kiểm tra trên UDDS cho M3, M5, M6-267 V và M5 có nhiễu seed 2026).
- **So với bài báo (Bảng 5–8, 10, 13, 15):**
  - WLTP, UDDS, HWFET (danh định, Rb +20%, Csc −20%, nhiễu, 267 V): Ib,RMS lệch ≤ 0,05%. Đỉnh dòng và RMSE Vdc phần lớn trùng đến 3 chữ số.
  - **Bảng 6, nhiễu seed 2026:** đỉnh dòng trùng **chính xác** ở cả 4 trường hợp (99,981; 89,561; 60,918; 52,208 A). Ib,RMS lệch ≤ 0,005 A. UDDS M5 trùng cả 4 chỉ tiêu (11,894 A; 52,208 A; 1,356 V; 0,580 kWh). Đây là bằng chứng mạnh rằng mô hình gốc được tái tạo đúng, kể cả chuỗi nhiễu.
  - **Bảng 13:** UDDS M5 có 49 mẫu SOCsc < 0,08, đúng như bài. WLTP cho 972 so với 963.
  - **Bảng 10 (ablation):** UDDS ×0,5 → 10,600 A (bài 10,598); ×1,5 → 10,312 A (bài 10,312).

**Điểm lệch cần thầy kiểm tra:**

| Hạng mục | Bài báo | Bản dựng lại | Ghi chú |
|---|---|---|---|
| US06 M3, 350 V: RMSE Vdc / ΔVpre | 1,167 V / 23,5 V | 1,603 V / 38,2 V | Ib,RMS lệch 0,6–0,8%. Có thể file US06 của tác giả khác bản FASTSim (không đối chiếu được SHA-256) |
| US06 M5, 267 V: max\|Ib\| | 184,6 A | 217,4 A | Cùng nguồn gốc US06 |
| WLTP M3: max\|Ib\| | 75,746 A | 76,047 A | 76,047 A trùng đúng giá trị "M5 ×0" của Bảng 10. Vậy M3 trong mã gốc có thể khác "M5 ×0" ở một chi tiết nhỏ, mâu thuẫn với nhận định "×0 tái tạo M3" |
| Bài dốc 10%: RMSE Vdc | 0,653 / 3,250 V | 0,696 / 3,553 V | Ib,RMS vẫn khớp ≤ 0,23%. Có thể do cách đặt dốc (θ, cửa sổ thời gian) |

Mô hình Simulink chưa được chạy trong môi trường dựng gói (không có MATLAB). Script dựng đã được kiểm tra tĩnh bằng Octave với các hàm Simulink giả lập: 31 khối, 63 đường nối, mỗi cổng vào nối đúng một lần, số cổng khớp chữ ký hàm. Khi chạy lần đầu, nên so `run_hess_simulink` với `run_hess_loop` trên UDDS. Hai kết quả phải trùng nhau.

## 6. Cập nhật theo bản sửa vòng 2 (R2)

- **Ký hiệu đồng bộ với bản thảo R2:** toán tử bão hòa $\mathrm{sat}_{[a,b]}$, trọng số điện áp $w_V$, $\Delta\widehat I_{b,j}=\widehat I_{b,j}-\widehat I_{b,j-1}$ (chú thích trong `hess_ems_step.m`). Không thay đổi số học.
- **Tùy chọn mới `kf`:** bộ lọc Kalman vô hướng trên năng lượng SC trong khối EMS, dùng cho Bảng 17 của bản R2.
  - Simulink: `cfg = [method; scale; reserve; margin; keepBest; kf]`.
  - MATLAB: `run_hess_loop(..., struct('kf',1))`, `run_hess_simulink(..., struct('kf',1))`.
  - Python: `simulate(..., kf=True)`.
  - Dự báo: $E^- = E^+ - 1000\,P_{sc,cell}\Delta t$. Hiệu chỉnh bằng $\tfrac12 C V_{sc,meas}^2$, với $R=(C V \sigma_V)^2$, $\sigma_V=1$ V và $Q=(1000\,\sigma_P\Delta t)^2$, $\sigma_P=2$ kW.
- **Đã kiểm chứng:** MATLAB (Octave) và Python trùng 4 chữ số trên UDDS–M6–267 V–seed 1 có bộ lọc (10,8811 A; 81,5441 A; 1,1454 V; 0 fallback).
- **Kiểm tra tĩnh script Simulink:** vẫn đạt sau khi sửa (31 khối, 63 đường nối).
- **`python_ref/run_kf_table.py`:** tạo lại Bảng 17 (seed 2026–2035).
- **Đối chiếu với Bảng 15 (10 seed nhiễu ở 267 V, không lọc):** $I_{b,RMS}$ lệch +1,2 đến +2,7%, số fallback lệch −2,5 đến −2,8%. $\min SOC_{sc}$ khớp đến $10^{-4}$.
- **Bộ seed cho phép thử 267 V:** ở 267 V, độ lệch chuẩn giữa các seed của $I_{b,RMS}$ khoảng 0,4 A (UDDS–M5), nên trung bình 10 seed phụ thuộc vào việc chọn bộ seed. Với seed 2026–2035, các dòng không lọc khớp Bảng 15 trong 1,6% ($I_{b,RMS}$) và 1,4% (số fallback), nhưng RMSE $V_{dc}$ thấp hơn 4–6%.
