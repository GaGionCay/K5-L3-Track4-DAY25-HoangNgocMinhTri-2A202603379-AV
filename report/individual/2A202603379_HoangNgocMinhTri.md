# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Hoàng Ngọc Minh Trí
- MSSV: 2A202603379
- Repo: https://github.com/GaGionCay/K5-L3-Track4-DAY25-HoangNgocMinhTri-2A202603379-AV

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng trong AV-SIM. Khi so sánh hay xếp hạng, ghi rõ **metric** (CTE rms, `jerk_max_settled`, `completed`...) và **điều kiện** (tốc độ m/s, trễ s).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | "With margin_cells=1 and fallback inflation, A* will find collision-free paths in all 3 parking lots; filleting with radius=3.0m keeps max curvature <= 0.333 1/m (well below the 0.40 1/m limit and within the car's min turning radius ~4.56m at delta_max=0.55 rad), so pure pursuit at 1.5 m/s will reach the goal." | 2/3 bãi đỗ thành công (`valid=True, reached=True`, `kappa_max` 0.334 và 0.333 1/m); 1 bãi (`4800423029976702036`) thất bại (`valid=False, reached=False, kappa_max=1.493 1/m`). | Đúng một phần | Ở 2 bãi đầu, `fillet(radius=3.0)` giữ `kappa_max <= 0.334 1/m <= 0.40 1/m` đúng như dự đoán. Ở bãi thứ 3, một góc gấp không đủ chỗ bo cung `radius=3.0 m` (hoặc `fillet` giữ nguyên góc nhọn khi cung bo không trống), khiến `kappa_max = 1.493 1/m` vượt giới hạn quay xe và gây va chạm. |
| A | "Stanley will degrade and fail before pure pursuit at high speed (30 m/s) and large actuator delay (0.2-0.3s) because Stanley reacts to front-axle cross-track error at the current position without lookahead; when delay tau=0.2-0.3s causes the car to travel v*tau = 6-9m before steering acts, delayed feedback amplifies lateral oscillations." | Stanley hỏng (`off_road`) trước ở `v = 23 m/s` và `30 m/s` ngay từ trễ `τ = 0.2 s` (CTE rms `0.389 m` và `0.366 m`), còn pure pursuit vẫn `ok` ở `τ = 0.2 s` cho cả 3 tốc độ (CTE rms `0.015–0.027 m`) và chỉ hỏng ở `τ = 0.3 s`. | Đúng | Đúng cơ chế: ở `23–30 m/s` và `τ = 0.2 s`, xe đi `v·τ = 4.6–6.0 m` trong thời gian trễ; Stanley đo sai số tại trục trước nên phản hồi trễ gây dao động lớn dần, trong khi pure pursuit nhìn trước `l_d = max(4, 0.5 v) = 11.5–15.0 m > v·τ` nên còn ổn định ở `τ = 0.2 s`. |
| B | "Parameters (k_lat, k_soft) tuned at 0.1s delay will still complete at 0.0-0.1s with low CTE rms, but will degrade or go off-road at 0.2-0.3s delay because Stanley's front-axle error feedback has no delay compensation; at highway speed, v*tau exceeds the controller's phase margin and causes growing lateral oscillations." | Ở `τ = 0.0 s`: hoàn thành `4/4` (CTE rms trung vị `0.416 m`); `τ = 0.1 s`: `3/4` (`0.414 m`); `τ = 0.2 s`: `0/4` (`1.034 m`); `τ = 0.3 s`: `0/4` (`0.814 m`). | Đúng | Tham số `{'k_lat': 2.5, 'k_soft': 1.0}` chọn ở `τ = 0.1 s` hoàn toàn mất ổn định khi `τ >= 0.2 s` (`0/4` hoàn thành, `jerk_max_settled > 257 m/s³`) do phản hồi Stanley không bù trễ bị trễ pha vượt biên độ ổn định. |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0.55 rad`, trục cơ sở `L = 2.8 m`:
  $$R_{\min} = \frac{L}{\tan(\delta_{\max})} = \frac{2.8}{\tan(0.55)} \approx \frac{2.8}{0.6131} \approx 4.567\text{ m}, \quad \kappa_{\max,\text{xe}} = \frac{1}{R_{\min}} \approx 0.219\text{ m}^{-1}.$$
- So với bán kính fillet `3.0 m` (`1/3.0 = 0.333 m⁻¹`) của `plan_parking` và giới hạn độ cong `0.40 m⁻¹` của `check_path`: cung bo `3.0 m` đạt ngưỡng kiểm tra hình học (`0.333 <= 0.40 m⁻¹`) nhưng chặt hơn bán kính quay cực tiểu của xe (`4.567 m`), nên ở các góc gấp xe có thể bị bão hòa góc lái nhẹ khi bám cung.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| `6514091888546822267` | `True` (1) | `0.334` | `40.97` | `True` (1) |
| `15984252156453290184` | `True` (1) | `0.333` | `39.64` | `True` (1) |
| `4800423029976702036` | `False` (0) | `1.493` | `32.82` | `False` (0, va chạm) |

Nhận xét: `2/3` bãi đỗ thành công với `kappa_max = 0.333–0.334 m⁻¹` (đạt ngưỡng `<= 0.40 m⁻¹`) và không va chạm. Ở seed thứ 3 (`4800423029976702036`), đường đi có đoạn không bo được cung `3.0 m` nên độ cong vọt lên `1.493 m⁻¹` khiến xe không bám kịp và va chạm.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên (`delay_sweep.csv`).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| `pure_pursuit` | 15 | `ok` / `0.015` | `ok` / `0.015` | `ok` / `0.015` | `off_road` / `0.378` |
| `pure_pursuit` | 23 | `ok` / `0.023` | `ok` / `0.023` | `ok` / `0.023` | `off_road` / `0.443` |
| `pure_pursuit` | 30 | `ok` / `0.029` | `ok` / `0.027` | `ok` / `0.027` | `off_road` / `0.518` |
| `stanley` | 15 | `ok` / `0.057` | `ok` / `0.057` | `ok` / `0.058` | `off_road` / `0.300` |
| `stanley` | 23 | `ok` / `0.083` | `ok` / `0.083` | `off_road` / `0.389` | `off_road` / `0.322` |
| `stanley` | 30 | `ok` / `0.098` | `ok` / `0.098` | `off_road` / `0.366` | `off_road` / `0.349` |

- Luật hỏng trước: `stanley` hỏng (`off_road`) trước `pure_pursuit` ở `v = 23 m/s` (CTE rms `0.389 m`, `jerk_max_settled = 533.2 m/s³`) và `v = 30 m/s` (CTE rms `0.366 m`, `jerk_max_settled = 580.5 m/s³`) tại mức trễ `τ = 0.2 s`.
- Cơ chế: Quãng xe đi trong thời gian trễ ở `v = 30 m/s, τ = 0.2 s` là `v·τ = 30 × 0.2 = 6.0 m` (và ở `τ = 0.3 s` là `9.0 m`). Khoảng nhìn trước của `pure_pursuit` là `l_d = max(4, 0.5 v) = 15.0 m` (ở `30 m/s`), vẫn lớn hơn `v·τ = 6.0 m` tại `τ = 0.2 s` nên còn giữ được pha ổn định. Ngược lại, `stanley` đo sai số ngay tại **trục trước** (`L/2 = 1.4 m` trước trọng tâm, không có lookahead theo tốc độ), nên khi `v·τ = 4.6–6.0 m` vượt xa khoảng dẫn hình học, lệnh lái sửa sai số quá khứ gây dao động lệch làn tăng dần dẫn tới `off_road`.
- Độ êm: so bằng `jerk_max_settled` (bỏ 1 giây đầu), không bằng `jerk_max`, vì ở `τ > 0` hàng đợi trễ ban đầu rỗng khiến `n` bước đầu xe không có lệnh lái rồi lệnh đầu tiên tác dụng như một bước nhảy, tạo đỉnh `jerk_max` giả ~36–40 m/s³ ở mọi luật lái.

## 3. Controller cao tốc (TN B)

- Tham số chọn trên seed tuning ở trễ `0.1 s`: `k_lat = 2.5`, `k_soft = 1.0`. Lý do (theo `tune.csv`): cả 9 tổ hợp đều hoàn thành `4/4` trên 4 seed tuning ở `τ = 0.1 s`, và `(k_lat=2.5, k_soft=1.0)` đạt CTE rms trung vị nhỏ nhất (`0.323 m`).
- Seed eval ở trễ `0 s` (trung vị 4 seed, từ `eval.quality.medians` trong `results.json`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | `4/4` | `4/4` | Đạt |
| CTE rms (m) | `0.416` | `<= 0.30` | Chưa đạt |
| `jerk_max_settled` (m/s³) | `22.0` | `<= 8` | Chưa đạt |
| Gia tốc ngang lớn nhất (m/s²) | `1.66` | `<= 3.0` | Đạt |
| Thời gian hoàn thành (s) | `—` | | |

- Ở trễ `0.1 / 0.2 / 0.3 s`:
  - `τ = 0.1 s`: hoàn thành `3/4`, CTE rms trung vị `0.414 m`, `jerk_max_settled = 21.4 m/s³`.
  - `τ = 0.2 s`: hoàn thành `0/4`, CTE rms trung vị `1.034 m`, `jerk_max_settled = 265.1 m/s³`.
  - `τ = 0.3 s`: hoàn thành `0/4`, CTE rms trung vị `0.814 m`, `jerk_max_settled = 257.2 m/s³`.
  - Vì sao: Theo đúng cơ chế ở mục 2, controller dùng Stanley bám quỹ đạo không bù trễ; khi `τ >= 0.2 s` (`v·τ >= 4.6 m` ở `23 m/s`), phản hồi trễ pha kết hợp với `k_lat = 2.5` cao làm dao động ngang mất ổn định hoàn toàn (`0/4` hoàn thành).

## 4. Giới hạn

1. **Chỉ là mô phỏng:** Mọi kết quả đo trong AV-SIM dùng mô hình xe đạp động học rời rạc 20 Hz, không có trượt lốp, động lực học treo hay nhiễu cảm biến thực tế.
2. **Một seed đường cho TN A:** Thí nghiệm quét trễ chỉ chạy trên một hình học đường duy nhất không có xe khác, nên chưa đại diện cho mọi độ cong và tình huống giao thông.
3. **Số lượng seed tuning/eval nhỏ (4 seed):** Việc chọn `k_lat = 2.5` trên 4 seed tuning chưa đảm bảo tổng quát hóa tốt (CTE rms tăng từ `0.323 m` ở tune lên `0.416 m` ở eval tại `τ = 0 s`).

Thảo luận diffusion planner: Dù planner là diffusion (học phân bố quỹ đạo từ dữ liệu), quỹ đạo sinh ra vẫn phải đi qua controller bám đường và hàng đợi trễ actuator, nên kết quả TN A về giới hạn ổn định theo `v·τ` của từng luật lái **không thay đổi**. Trước khi gửi quỹ đạo diffusion cho xe, cần kiểm tra trực tiếp các ràng buộc vật lý và an toàn: độ cong cực đại (`<= 0.40 m⁻¹`), khoảng trống không va chạm dọc theo thân xe, và giới hạn vận tốc/gia tốc ngang khả thi.

## 5. Bonus

- **MPC (`mpc_step`)**, có và không bù trễ, so với `pure_pursuit` và `stanley` ở cùng tốc độ và mức trễ (`delay_sweep.csv`):
  - Không bù trễ: `mpc` đạt CTE rms rất thấp ở `τ = 0.0–0.1 s` (`0.011–0.016 m` qua các tốc độ 15/23/30 m/s, tốt hơn cả `pure_pursuit` và `stanley`), nhưng hỏng (`off_road`) ở `τ = 0.2–0.3 s` (CTE rms `0.278–0.407 m`).
  - Có bù trễ (`comp_delay = τ`): `mpc +bù trễ` hoàn thành `ok` ở **mọi** mức trễ `0.1 / 0.2 / 0.3 s` và mọi tốc độ `15 / 23 / 30 m/s` (CTE rms `0.014–0.030 m`), vượt trội hoàn toàn so với `pure_pursuit` (hỏng ở `0.3 s`) và `stanley` (hỏng từ `0.2 s` ở 23–30 m/s).
- **Safety filter (`safety_filter`)** (`eval.csv`):
  - Không filter: `0.0 s` (`4/4`, CTE `0.416 m`, `jerk_max_settled 22.0`), `0.1 s` (`3/4`, `0.414 m`, `21.4`), `0.2 s` (`0/4`, `1.034 m`, `265.1`), `0.3 s` (`0/4`, `0.814 m`, `257.2`).
  - Có filter: `0.0 s` (`4/4`, CTE `0.417 m`, `jerk_max_settled 26.7`), `0.1 s` (`3/4`, `0.414 m`, `32.6`), `0.2 s` (`3/4`, `0.413 m`, `52.4`), `0.3 s` (`3/4`, `0.454 m`, `68.2`). Filter giúp cứu tỷ lệ hoàn thành ở `τ = 0.2–0.3 s` từ `0/4` lên `3/4` và giữ `lat_acc_max ~ 3.2–3.3 m/s²`, đổi lại `jerk_max_settled` tăng nhẹ ở `0.0–0.1 s` do tác động kẹp đột ngột.
- **Biểu đồ trình bày:** Đã tạo `src/av/figures/plot.py` xuất `src/av/figures/delay_sweep_cte.png` (`104.4 KB`) và `src/av/figures/eval_cte_vs_delay.png` (`44.0 KB`).
- **Mức thử thách (`tier`):** Chưa chạy do chưa có mã lớp `<MA_LOP>` từ Key Coach.

## Ghi nhận hỗ trợ

- Công cụ AI: sử dụng trợ lý lập trình để hỗ trợ hoàn thiện code TODO 1–7, bonus (`mpc_step`, `safety_filter`), script vẽ biểu đồ và tổng hợp số liệu báo cáo.
- Tài liệu tham khảo: `src/av/README.md`, `docs/READING.md`, `report/individual/AV-template.md`.
