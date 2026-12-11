# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: TranAnhDung
- MSSV: 202604037
- Repo: https://github.com/tad-4963/K5-L3-Track4-DAY25-TranAnhDung-202604037-AV

Mọi số đo thực nghiệm bên dưới được trích trực tiếp từ `src/av/results.json` và `src/av/results/*.csv` sinh bởi code nộp. Mọi kết quả là kết quả **mô phỏng** trong AI20K-AV-SIM (với hàng đợi trễ actuator bọc ngoài qua `av_lab/delay.py`), không suy ra cho xe thật.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Minh doan ca 3/3 bai do se tim duoc duong hop le, do cong lon nhat <= 0.40 1/m va bam duong toi dich khong va cham vi A* lam phong co fallback bien nho hon giup vuot khe hep, cat tia giu khoang ho 0.3 m va fillet ban kinh 3 m gioi han do cong quanh 0.33 1/m du hoi chat hon ban kinh quay toi thieu 4.57 m cua xe. | 3/3 bãi đỗ hợp lệ, tới đích, không va chạm; độ cong lớn nhất lần lượt `0.286`, `0.362`, `0.256` 1/m (đều `≤ 0.40` 1/m). | Đúng (sau khi tinh chỉnh `plan_parking`) | Ở bản `plan_parking` đầu tiên chỉ đạt 1/3 vì cắt tỉa tham lam đi sát góc rào chắn (va quệt 3 cm khi pure pursuit đánh lái trễ) và fallback `r_inf=1` đi vòng vào ngõ cụt. Sau khi bổ sung A* ưu tiên khoảng hở khi `r_inf ≤ 1` và kiểm tra khoảng hở phía trước `0.6 m` lúc cắt tỉa, cả 3/3 bãi đều đạt `valid=True`, `reached=True`, `collision=False` và `kappa_max ≤ 0.362` 1/m. |
| A | Minh doan Stanley se hong (dao dong roi khoi lan) truoc pure pursuit o toc do cao (23-30 m/s) va muc tre 0.2-0.3 s, vi quang xe di trong thoi gian tre v*tau (vd 30*0.2 = 6.0 m, 30*0.3 = 9.0 m) lon hon nhieu khoang cach truc truoc L/2 = 1.4 m ma Stanley do sai so, khien phan hoi tre pha tao dao dong lon dan; trong khi pure pursuit co khoang nhin truoc l_d = max(4, 0.5*v) = 11.5-15 m (tuong duong 0.5 s > tau) nen giu on dinh lau hon. | Ở `v_set = 23 m/s` và `30 m/s`, tại trễ `τ = 0.2 s`, Stanley hỏng (`off_road`, `CTE rms = 0.324 m` và `0.364 m`), trong khi Pure Pursuit vẫn hoàn thành (`ok`, `CTE rms = 0.023 m` và `0.027 m`). Đến `τ = 0.3 s` cả hai luật đều `off_road` ở cả 3 tốc độ. | Đúng | Đúng như cơ chế dự đoán: tại `23–30 m/s` và `τ = 0.2 s`, quãng xe trôi `v·τ = 4.6–6.0 m` lớn gấp 3–4 lần khoảng cách trục trước `L/2 = 1.4 m` của Stanley, làm phản hồi trễ pha biến thành dao động phân kỳ; còn Pure Pursuit có điểm nhìn trước `l_d = 11.5–15.0 m` tạo bù pha sớm nên trụ được tới `τ = 0.2 s`. |
| B | Minh doan tham so k_lat va k_soft chon tren seed tuning o tre 0.1 s (nham giam CTE rms) se hoan thanh 4/4 seed eval o tre 0.0 s va 0.1 s voi CTE rms nho (<= 0.30 m), nhung se mat on dinh va hong (off_road/khong hoan thanh) o tre 0.2 s va 0.3 s, vi he so khuay dai Stanley chon cho tre 0.1 s tro nen qua gat khi tre pha tang (v*tau dat 4.6-6.9 m o 23 m/s > L/2 = 1.4 m), khien phan hoi tre khi doi lan va bam cua dao dong lon dan. | Tham số chọn `k_lat = 2.5, k_soft = 1.0` hoàn thành `4/4` ở `τ = 0.0 s` (`CTE rms = 0.243 m`) và `4/4` ở `τ = 0.1 s` (`CTE rms = 0.242 m`), nhưng hỏng toàn bộ `0/4` ở `τ = 0.2 s` (`CTE rms = 1.006 m`) và `0/4` ở `τ = 0.3 s` (`CTE rms = 0.959 m`). | Đúng | Chọn `k_lat = 2.5, k_soft = 1.0` tối ưu `CTE rms` ở `τ = 0.1 s` (khi trễ pha nhỏ), nhưng độ lợi lớn làm hệ phản ứng quá gắt với sai số quá khứ khi trễ tăng lên `0.2–0.3 s`, dẫn tới dao động ngang phân kỳ và văng khỏi đường (`off_road`). |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0.55 rad`, trục cơ sở `L = 2.8 m`:
  $$R = \frac{L}{\tan(\delta_{\max})} = \frac{2.8}{\tan(0.55)} \approx \frac{2.8}{0.6131} \approx 4.567\text{ m}$$
  tức độ cong lớn nhất xe quay được là $\kappa_{\max,\text{xe}} = 1 / R \approx 0.219\text{ m}^{-1}$.
- So với bán kính bo góc `fillet` mặc định `radius = 3.0 m` ($\kappa = 1/3.0 \approx 0.333\text{ m}^{-1}$) của `plan_parking` và giới hạn độ cong `0.40 1/m` của `check_path`: cung bo `3.0 m` có độ cong `0.333 1/m` nhỏ hơn ngưỡng kiểm tra `0.40 1/m` (nên đạt `curvature_ok`), nhưng chặt hơn khả năng quay thật của xe (`0.219 1/m`). Vì vậy khi bám đường ở tốc độ thấp `1.5 m/s`, bộ bám đường Pure Pursuit sẽ hơi văng nhẹ ra ngoài cung cua (`max_cte` cỡ 0.2–0.3 m), đòi hỏi đường đi phải giữ đủ khoảng hở ngang và phía trước góc cua.

| Seed | Hợp lệ (`valid`) | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích (`reached`) |
|---|---:|---:|---:|---|
| `1512369828651797875` | True | 0.286 | 33.67 | True |
| `1830762789232243986` | True | 0.362 | 39.97 | True |
| `9133570826398583690` | True | 0.256 | 36.95 | True |

Nhận xét: Cả 3/3 bãi đỗ của MSSV `202604037` đều có đường hợp lệ, tới đích, không va chạm và có độ cong lớn nhất nằm trong `[0.256, 0.362]` 1/m (đều `≤ 0.40` 1/m). So với seed `1512369828651797875` (dài `33.67 m`, `kappa_max = 0.286` 1/m), seed `1830762789232243986` có đảo vật cản nằm sát khe rào chắn nên đường dài hơn (`39.97 m`) và góc bo chặt hơn (`0.362` 1/m), còn seed `9133570826398583690` cần fallback xuống `r_inf = 1` kết hợp phạt khoảng hở để vòng qua khe rộng phía dưới đảo với `kappa_max = 0.256` 1/m.

## 2. Trễ actuator (TN A)

Bảng `completed` / `CTE rms` (m), đường trống (không có xe khác), seed tuning đầu tiên (`2880103697439155486`):

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---:|---|---|---|---|
| pure pursuit | 15 | ok / 0.015 | ok / 0.015 | ok / 0.015 | off_road / 0.378 |
| pure pursuit | 23 | ok / 0.023 | ok / 0.023 | ok / 0.023 | off_road / 0.443 |
| pure pursuit | 30 | ok / 0.029 | ok / 0.027 | ok / 0.027 | off_road / 0.504 |
| Stanley | 15 | ok / 0.057 | ok / 0.057 | ok / 0.058 | off_road / 0.391 |
| Stanley | 23 | ok / 0.083 | ok / 0.083 | off_road / 0.324 | off_road / 0.326 |
| Stanley | 30 | ok / 0.098 | ok / 0.098 | off_road / 0.364 | off_road / 0.365 |

- **Luật hỏng trước:** Xét theo metric `completed` trên đường trống, **Stanley** hỏng trước Pure Pursuit tại tốc độ `23 m/s` và `30 m/s` ở mức trễ `τ = 0.2 s` (`off_road`, `CTE rms = 0.324 m` ở `23 m/s` và `0.364 m` ở `30 m/s`), trong khi tại cùng tốc độ `23 m/s` và `30 m/s`, mức trễ `τ = 0.2 s`, **Pure Pursuit** vẫn hoàn thành (`ok`) với `CTE rms = 0.023 m` (`23 m/s`) và `0.027 m` (`30 m/s`). Xét theo metric `CTE rms` ở các mức trễ cả hai cùng hoàn thành (`τ = 0.0 s` và `0.1 s`, mọi tốc độ `15–30 m/s`), Pure Pursuit cũng đạt `CTE rms` nhỏ hơn Stanley (`0.015–0.029 m` so với `0.057–0.098 m`). Tại `τ = 0.3 s`, cả hai luật đều `off_road` ở mọi tốc độ `15, 23, 30 m/s`.
- **Cơ chế:** Trong thời gian trễ $\tau$, ở tốc độ $v$, xe đi được quãng đường $v \cdot \tau$:
  - Ở `v = 23 m/s`, `τ = 0.2 s`: $v \cdot \tau = 23 \times 0.2 = 4.6\text{ m}$.
  - Ở `v = 30 m/s`, `τ = 0.2 s`: $v \cdot \tau = 30 \times 0.2 = 6.0\text{ m}$; ở `τ = 0.3 s`: $v \cdot \tau = 30 \times 0.3 = 9.0\text{ m}$.
  Khoảng nhìn trước của Pure Pursuit là $l_d = \max(4, 0.5 v)$, tương ứng `7.5 m` (ở `15 m/s`), `11.5 m` (ở `23 m/s`) và `15.0 m` (ở `30 m/s`), đóng vai trò như một khâu sớm pha khoảng `0.5 s > 0.2 s`. Ngược lại, **Stanley** đo sai số tại **trục trước** (chỉ cách trọng tâm `L/2 = 1.4 m`, tương ứng thời gian nhìn trước chỉ `1.4 / 23 ≈ 0.061 s` ở `23 m/s` và `1.4 / 30 ≈ 0.047 s` ở `30 m/s`). Vì `v·τ` ở `23–30 m/s, τ = 0.2 s` (`4.6–6.0 m`) lớn hơn rất nhiều so với `1.4 m`, lệnh lái của Stanley luôn sửa sai số của quá khứ với độ trễ pha vượt biên ổn định, làm sai số đảo dấu và khuếch đại thành dao động lớn dần cho tới khi xe lao khỏi đường.
- **Độ êm:** Phải so độ êm bằng `jerk_max_settled` (bỏ 1 giây đầu) thay vì `jerk_max` cả lượt, vì khi có trễ `τ > 0`, trong `n = round(τ / 0.05)` bước đầu hàng đợi FIFO còn rỗng nên xe không nhận lệnh lái/ga, sau đó lệnh đầu tiên xuất hiện đột ngột như một hàm bước nhảy khiến `jerk_max` của **mọi** bộ điều khiển đều vọt lên ~36–40 m/s³ bất kể phần chạy ổn định phía sau êm hay xóc. Chẳng hạn ở `v = 23 m/s, τ = 0.1 s`, cả Pure Pursuit (`jerk_max_settled = 1.2 m/s³`) và Stanley (`jerk_max_settled = 1.3 m/s³`) đều rất êm khi bỏ 1 giây khởi đầu.

## 3. Controller cao tốc (TN B)

Số liệu dưới đây lấy từ `eval.quality.medians` trong `src/av/results.json` và `src/av/results/eval.csv`. Lưu ý quy trình: sau khi hoàn thiện TODO 7 và tinh chỉnh `plan_parking`, toàn bộ thí nghiệm được chạy đồng bộ bằng một lượt `python run_lab.py all --mpc --safety --mssv 202604037` (giữ nguyên `results/runs.csv` và chỉ chạy `tune` trên seed tuning trước `eval`).

- **Tham số chọn trên seed tuning ở trễ `0.1 s`:** `k_lat = 2.5`, `k_soft = 1.0`. Lý do (theo `results/tune.csv`, trên 4 seed tuning ở `τ = 0.1 s`, `v_set = 23 m/s`): cả 9 tổ hợp `(k_lat, k_soft)` đều hoàn thành `4/4` lượt, trong đó `k_lat = 2.5, k_soft = 1.0` đạt `CTE rms` trung vị nhỏ nhất là `0.242 m` (so với `0.246–0.248 m` ở `k_lat = 1.5` và `0.259–0.265 m` ở `k_lat = 0.8`).
- **Seed eval ở trễ `0 s` (trung vị 4 seed eval, `v_set = 23 m/s`, có xe khác):**

| Metric | Đo được | Ngưỡng | Đạt |
|---|---:|---:|---|
| Hoàn thành | 4/4 | 4/4 | Đạt |
| CTE rms (m) | 0.243 | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | 6.14 | ≤ 8 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1.13 | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | 51.65 | | |

- **Ở các mức trễ `0.1 / 0.2 / 0.3 s` (trên 4 seed eval, `v_set = 23 m/s`, không dùng safety filter):**
  - Tại `τ = 0.1 s`: hoàn thành `4/4`, tiến độ trung bình `1.000`, `CTE rms` trung vị `0.242 m`, `jerk_max_settled` trung vị `6.19 m/s³`, `lat_acc_max` trung vị `1.14 m/s²`.
  - Tại `τ = 0.2 s`: hoàn thành `0/4` (`off_road`), tiến độ trung bình `0.077`, `CTE rms` trung vị `1.006 m`, `jerk_max_settled` trung vị `308.93 m/s³`.
  - Tại `τ = 0.3 s`: hoàn thành `0/4` (`off_road`), tiến độ trung bình `0.058`, `CTE rms` trung vị `0.959 m`, `jerk_max_settled` trung vị `371.15 m/s³`.
  - **Cơ chế:** Theo đúng cơ chế ở mục 2, tham số `k_lat = 2.5, k_soft = 1.0` có độ lợi ngang lớn nhất trong lưới quét nên bám làn rất tốt ở `τ = 0.0–0.1 s` (nơi trễ pha còn nhỏ). Tuy nhiên khi trễ tăng lên `0.2–0.3 s` (quãng trôi `v·τ = 4.6–6.9 m` ở `23 m/s` lớn hơn nhiều `L/2 = 1.4 m`), độ lợi `k_lat = 2.5` cộng với sai số ngang xuất hiện khi bám cua và đổi làn làm lệnh lái trễ pha phản tác dụng, gây dao động ngang biên độ lớn và đánh văng xe khỏi mặt đường ngay trong 6–8% đầu hành trình.

## 4. Giới hạn

1. **Chỉ là kết quả mô phỏng với mô hình đơn giản hóa:** Toàn bộ kết quả chạy trong AI20K-AV-SIM dùng mô hình động học xe đạp (bỏ qua độ trượt lốp, động lực học treo, lực ma sát mặt đường) và trễ actuator được mô phỏng bằng hàng đợi FIFO cố định ở lớp bọc ngoài `av_lab/delay.py` (không phải động lực học servo liên tục), do đó không thể suy trực tiếp cho xe thật.
2. **Thí nghiệm A chỉ quét trên một hình học đường trống duy nhất:** `sweep-delay` chạy trên một seed đường (`2880103697439155486`), không có xe khác và không có nhiễu cảm biến; kết luận về ngưỡng trễ gây hỏng (`τ = 0.2 s` vs `0.3 s`) có thể thay đổi nếu đường có khúc cua gắt hơn hoặc nhiễu định vị cao hơn.
3. **Lưới tuning hẹp và giả định vận tốc không đổi khi kiểm tra an toàn đổi làn:** `tune` chỉ quét `3 × 3` giá trị `(k_lat, k_soft)` cố định ở `τ = 0.1 s` mà không tối ưu tham số chuyển làn `t_lc` hay cơ chế bù trễ; ngoài ra `lane_is_safe` dự đoán xe khác chuyển động đều, có thể kém chính xác nếu xe khác phanh gấp hoặc tăng tốc đột ngột.

**Thảo luận diffusion planner:** Dù thay planner viết tay (A*, đa thức bậc 5) bằng diffusion planner học từ dữ liệu, quỹ đạo sinh ra vẫn cần một bộ điều khiển cấp thấp bám theo trong vòng kín. Vì vậy, kết quả thí nghiệm A về mất ổn định do trễ actuator (`v·τ` so với hình học luật lái) **không thay đổi về bản chất** nếu controller cấp thấp vẫn là Stanley hay Pure Pursuit không bù trễ; trừ khi chính mô hình sinh hành động (như Diffusion Policy) hoặc MPC dự đoán trước chuỗi lệnh có tính tới độ trễ hệ thống. Ngoài ra, vì quỹ đạo diffusion sinh từ phân bố dữ liệu không tự đảm bảo ràng buộc vật lý, trước khi gửi cho xe cần lớp kiểm định tường minh (kiểm tra độ cong `≤ 0.40 1/m`, kiểm tra va chạm với bản đồ chiếm chỗ/dự đoán xe khác) hoặc lớp lọc an toàn (safety filter / CBF-QP).

## 5. Bonus

- **MPC, có và không bù trễ (TN A, đường trống, `seed = 2880103697439155486`):**
  - Ở `τ = 0.0 s` và `0.1 s` trên cả 3 tốc độ (`15, 23, 30 m/s`), **MPC không bù trễ** đạt `CTE rms` thấp nhất trong các luật không bù trễ (`0.011–0.017 m`, nhỏ hơn Pure Pursuit `0.015–0.029 m` và Stanley `0.057–0.098 m`), nhưng lại hỏng (`off_road`) ở **cả 3 tốc độ** ngay từ `τ = 0.2 s` (`CTE rms = 0.324–0.376 m`, `jerk_max_settled = 102.3–372.6 m/s³`) vì bộ tối ưu giả định lệnh lái có tác dụng ngay lập tức.
  - Ngược lại, **MPC có bù trễ (`comp_delay = τ`)** dự đoán trạng thái sai số qua hàng đợi lệnh đã gửi trước khi giải tối ưu nên hoàn thành **100% (9/9 lượt)** ở mọi tốc độ `15, 23, 30 m/s` và mọi mức trễ `τ = 0.1, 0.2, 0.3 s`. Cụ thể tại `v = 30 m/s, τ = 0.3 s` (mức mà Pure Pursuit, Stanley và MPC không bù trễ đều `off_road`), MPC có bù trễ vẫn hoàn thành với `CTE rms = 0.031 m` và `jerk_max_settled = 10.9 m/s³`; tại `v = 23 m/s, τ = 0.3 s` đạt `CTE rms = 0.027 m`, `jerk_max_settled = 12.0 m/s³`.
- **Safety filter (TN B, 4 seed eval, `k_lat = 2.5, k_soft = 1.0`, `v_set = 23 m/s`):**
  - Tại `τ = 0.0 s` và `0.1 s`, controller vốn đã chạy ổn định trong giới hạn an toàn nên có hay không có safety filter đều cho kết quả gần như giống hệt nhau: hoàn thành `4/4`, `CTE rms` trung vị `0.243 m` (`τ = 0.0 s`) và `0.242 m` (`τ = 0.1 s`), `jerk_max_settled` trung vị `6.14–6.19 m/s³`.
  - Tại `τ = 0.2 s` và `0.3 s`, safety filter kẹp góc lái theo giới hạn gia tốc ngang `a_lat_max = 3.0 m/s²` nên chặn được dao động đánh lái biên độ lớn: tỉ lệ hoàn thành tăng từ `0/4` lên **`4/4`** ở cả `τ = 0.2 s` và `τ = 0.3 s`! Cụ thể, ở `τ = 0.2 s` với filter: `CTE rms = 0.263 m` (so với `1.006 m` khi không có filter), `jerk_max_settled = 42.62 m/s³` (so với `308.93 m/s³`), `lat_acc_max = 3.20 m/s²`; ở `τ = 0.3 s` với filter: `CTE rms = 0.416 m` (so với `0.959 m`), `jerk_max_settled = 49.09 m/s³` (so với `371.15 m/s³`), `lat_acc_max = 3.30 m/s²`.
  - **Đánh đổi:** Safety filter cứu xe khỏi `off_road` (đạt `4/4` thay vì `0/4` ở `τ = 0.2–0.3 s`), đổi lại việc kẹp góc lái liên tục khi bộ điều khiển bên trong bị trễ pha làm giảm độ êm (`jerk_max_settled` tăng lên `42.6–49.1 m/s³`, cao hơn nhiều mức `6.1 m/s³` ở `τ = 0 s`) và tăng sai số bám đường (`CTE rms` tăng lên `0.416 m` ở `τ = 0.3 s`).
- **Trình bày biểu đồ:** Hai biểu đồ được vẽ tự động từ `src/av/results/delay_sweep.csv` và `src/av/results/eval.csv` bằng script `src/av/figures/plot.py`:
  - `src/av/figures/delay_sweep_cte.png`: so sánh `CTE rms` theo trễ actuator `τ` cho Pure Pursuit, Stanley, MPC và MPC + bù trễ ở 3 tốc độ `15 / 23 / 30 m/s`.
  - `src/av/figures/eval_safety_comparison.png`: so sánh `CTE rms`, tỉ lệ hoàn thành và `jerk_max_settled` của Controller có và không có Safety Filter ở 4 mức trễ `0 / 0.1 / 0.2 / 0.3 s`.

## Ghi nhận hỗ trợ

- Có sử dụng trợ lý AI (Antigravity) hỗ trợ rà soát yêu cầu tài liệu, triển khai/gỡ lỗi code trong `src/av/av_lab/solution.py`, viết script vẽ biểu đồ `src/av/figures/plot.py` và tổng hợp số liệu vào báo cáo.
- Mọi công thức động học, A*, đa thức bậc 5, PID, Pure Pursuit, Stanley, MPC, Safety Filter và các số đo thực nghiệm đều đã được chạy kiểm thử độc lập bằng `pytest` và `verify.py --rerun`, đồng thời hiểu rõ cơ chế để trình bày khi bảo vệ miệng.


---

# Nhánh phụ: Robot

Mọi số đo thực nghiệm dưới đây được trích trực tiếp từ `src/robot/results.json` và `src/robot/results/*.csv` sinh bởi code nộp trong `src/robot/robot_lab/solution.py` với cùng MSSV `202604037`. Mọi kết quả là kết quả **mô phỏng numpy 2D** của lab, không suy ra cho robot thật.

## 0. Dự đoán so với kết quả (Robot)

| TN | Dự đoán (chép từ `src/robot/results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Minh doan A* + lam muot ket hop voi l_d = 0.6 m (o v_ref = 0.6 m/s) se dat ti le toi dich cao nhat (5/5) va thoi gian TB nhanh nhat, vi A* luon tim duong ngan nhat tren luoi lam phong, cat tat loai bo goc rang cua giam do cong va chieu dai duong, trong khi l_d = 0.6 m du nho de khong cat goc va cham vat can nhu l_d = 1.0 m va du lon de bam em nhanh hon l_d = 0.3 m; RRT* se cham hon ve thoi gian lap ke hoach va de co duong ngoan ngheo hon. | Trên 5 seed tuning ở `v_ref = 0.6 m/s`, cặp thắng là **`astar_smooth` với `l_d = 0.3 m`** (`5/5` tới đích, `0` va chạm, thời gian TB `11.68 s`, `CTE rms` trung vị `0.030 m`), và trên 5 seed eval đạt `5/5`, thời gian TB `13.79 s`, `CTE rms` trung vị `0.017 m`. Trong khi đó `astar_smooth` ở `l_d = 0.6 m` bị `1/5` va chạm (`4/5` tới đích, khoảng hở nhỏ nhất `-0.014 m`). RRT* lập kế hoạch chậm hơn nhiều (`255.4–260.7 ms` so với `5.6–17.5 ms` của A*). | Đúng một phần (đúng planner và tốc độ lập kế hoạch, sai mức `l_d` tối ưu) | Dự đoán sai ở chỗ cho rằng `l_d = 0.6 m` đủ nhỏ để không cắt góc; thực tế đường A* bám sát biên làm phồng (`0.25 m`, chỉ dư `0.05 m` ngoài bán kính robot `0.20 m`), nên ở `l_d = 0.6 m` Pure Pursuit cắt góc với `CTE rms = 0.067 m > 0.05 m` làm robot quệt vật cản (`1/5` va chạm), còn `l_d = 0.3 m` giữ `CTE rms = 0.030 m < 0.05 m` nên vừa an toàn (`5/5`) vừa đi nhanh nhất (`11.68 s`). |
| B | Minh doan ranh gioi giua toi dich va va cham co dang l_d tang tuyen tinh theo be rong hanh lang W (xap xi l_d <= k*(W - 2*R) voi ban kinh robot R = 0.2 m), vi tai goc cua 90 do pure pursuit nham thang toi diem cach l_d tren nhanh sau nen se cat goc vao trong; khi l_d qua lon so voi khoang trong (W/2 - 0.2 m) thi than robot se cham tuong trong, con hanh lang cang rong thi cho phep chon l_d cang lon de di nhanh hon. | Ranh giới trên 5 seed tuning (`v_ref = 0.6 m/s`) là đường chéo tuyến tính rất rõ: `l_d ≤ W − 0.2 m` (đạt `5/5` ở `(W, l_d) = (0.6, 0.4), (0.8, 0.6), (1.0, 0.8), (1.2, 1.0), (1.4, 1.2), (1.6, 1.4)` và tụt mạnh xuống `0/5` khi `l_d` vượt ngưỡng). Trên 5 seed eval, cả 6 mức `W` đều đạt `5/5`. | Đúng | Đúng cơ chế hình học cắt góc của Pure Pursuit: hành lang rộng thêm `ΔW` làm khoảng trống từ tâm tới tường trong tăng `ΔW/2`, cho phép điểm nhìn trước `l_d` tăng tuyến tính theo `W` trước khi cung cắt góc chạm tường trong. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: `117/200` điểm với tới được, sai số FK lớn nhất `3.78e-16 m`. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2` (`0.1 m ≤ r ≤ 0.7 m`): `117` (khớp tuyệt đối).
- Điểm `(0.5, 0.2)` với `l1 = 0.4 m`, `l2 = 0.3 m`: có **2 nghiệm IK** (`elbow_up`: `q1 = 0.9620 rad, q2 = -1.4033 rad`; `elbow_down`: `q1 = -0.2010 rad, q2 = 1.4033 rad`).
- Một vật cản điểm sau khi làm phồng bán kính `r = 0.25 m` trên lưới độ phân giải `res = 0.05 m` có bán kính theo ô là `R_c = 0.25 / 0.05 = 5` ô. Số cặp nguyên `(di, dj)` thỏa `di² + dj² ≤ 5² = 25` là **81 ô** (kiểm chứng trực tiếp bằng `inflate_grid`).

## 2. Planner × controller (TN A · Robot)

Seed tuning (5 seed), `v_ref = 0.6 m/s`. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s):

| Planner | `l_d = 0,3 m` | `l_d = 0,6 m` | `l_d = 1,0 m` | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---:|---:|
| A* | 5/5, 0 va chạm, 11.94 s | 4/5, 1 va chạm, 12.03 s | 4/5, 1 va chạm, 13.16 s | 5.6 | 14.38 |
| A* + làm mượt | 5/5, 0 va chạm, 11.68 s | 4/5, 1 va chạm, 11.93 s | 4/5, 1 va chạm, 13.11 s | 17.5 | 5.73 |
| RRT* | 5/5, 0 va chạm, 11.79 s | 5/5, 0 va chạm, 12.17 s | 4/5, 1 va chạm, 13.10 s | 255.4 | 8.42 |
| RRT* + làm mượt | 5/5, 0 va chạm, 11.70 s | 5/5, 0 va chạm, 12.13 s | 4/5, 1 va chạm, 13.10 s | 260.7 | 3.36 |

- **Cặp được chọn trên seed tuning (`v_ref = 0.6 m/s`):** `astar_smooth` với `l_d = 0.3 m` (đạt `5/5` tới đích và thời gian TB nhỏ nhất `11.68 s`). Trên **5 seed eval** ở `v_ref = 0.6 m/s, l_d = 0.3 m`: tới đích **5/5**, thời gian TB **13.79 s**, `CTE rms` trung vị **0.017 m**, khoảng hở nhỏ nhất **0.049 m**.
- **Thời gian lập kế hoạch (trên 5 seed tuning):** `astar` nhanh nhất (`5.6 ms`, trung vị `n_expanded = 804` ô), `astar_smooth` mất `17.5 ms` (thêm bước cắt tắt ngẫu nhiên), nhanh hơn khoảng 15–45 lần so với `rrtstar` (`255.4 ms`, trung vị `n_nodes = 929` nút) và `rrtstar_smooth` (`260.7 ms`). Về độ cong trung vị, bước làm mượt giảm rõ rệt độ cong lớn nhất: từ `14.38` xuống `5.73` 1/m với A* và từ `8.42` xuống `3.36` 1/m với RRT*.
- **Cơ chế của các lượt va chạm:** Lưới lập kế hoạch làm phồng vật cản với bán kính `0.25 m`, trong khi bán kính thân robot là `R = 0.20 m`, nghĩa là biên độ dự phòng sai số bám đường chỉ còn `0.25 − 0.20 = 0.05 m`. Ở `v_ref = 0.6 m/s`, khi tăng `l_d` từ `0.3 m` lên `0.6 m` và `1.0 m`, `CTE rms` trung vị của `astar_smooth` tăng từ `0.030 m` lên `0.067 m` và `0.147 m` (vượt biên dự phòng `0.05 m`), khiến Pure Pursuit cắt vào phía trong khúc cua quanh vật cản và làm khoảng hở nhỏ nhất âm (`-0.014 m`), gây `1/5` va chạm.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B · Robot)

Seed tuning (5 seed), đường tham chiếu = tâm hành lang, `v_ref = 0.6 m/s`. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn (m) | Eval (`v_ref = 0.6 m/s`) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 (`t = 18.89 s`, `CTE = 0.028 m`) |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 (`t = 18.68 s`, `CTE = 0.051 m`) |
| 1,0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0,8 | 5/5 (`t = 18.54 s`, `CTE = 0.085 m`) |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 3 | 0 | 1,0 | 5/5 (`t = 18.39 s`, `CTE = 0.122 m`) |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 | 5/5 (`t = 18.36 s`, `CTE = 0.154 m`) |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 (`t = 18.36 s`, `CTE = 0.154 m`) |

- **Quan hệ gần đúng của ranh giới:** Trên lưới quét (`v_ref = 0.6 m/s`), ranh giới đảm bảo `5/5` tới đích tuân theo quan hệ tuyến tính $l_d \lesssim W - 0.2\text{ m}$ (chẳng hạn `W = 0.6 m` đạt `5/5` tới `l_d = 0.4 m` và rơi về `0/5` ở `l_d = 0.6 m`; `W = 1.0 m` đạt `5/5` tới `l_d = 0.8 m` và còn `1/5` ở `l_d = 1.0 m`; `W = 1.4 m` đạt `5/5` tới `l_d = 1.2 m` và còn `4/5` ở `l_d = 1.4 m`).
- **Giải thích hình học:** Tại một góc cua vuông $90^\circ$ trên tâm hành lang, khi robot còn cách đỉnh góc khoảng $l_d / \sqrt{2}$, điểm nhìn trước nằm trên nhánh sau cũng cách đỉnh góc $l_d / \sqrt{2}$. Dây cung nối trực tiếp robot tới điểm nhìn trước cắt sâu vào phía trong góc một đoạn xấp xỉ $e_{\text{cut}} \approx \frac{l_d}{2\sqrt{2}} \approx 0.354\,l_d$ (cung tròn bám thực tế lấn vào trong cỡ $0.25\text{–}0.35\,l_d$). Để thân robot bán kính $R = 0.20\text{ m}$ không chạm tường trong (cách tâm hành lang $W/2$), cần $e_{\text{cut}} + 0.20 < W/2$. Với $W = 0.8\text{ m}$, khoảng trống từ tâm tới tường trong chỉ còn $W/2 - R = 0.40 - 0.20 = 0.20\text{ m}$: ở $l_d = 0.6\text{ m}$ độ cắt góc xấp xỉ $0.18\text{–}0.20\text{ m}$ vừa đủ lọt (`5/5`), còn lên $l_d = 0.8\text{ m}$ độ cắt góc vượt $0.25\text{ m} > 0.20\text{ m}$ nên cả `5/5` lượt va chạm tường trong.
- **Khi nào quan hệ này có thể sai, và kiểm thế nào:** Quan hệ $l_d \lesssim W - 0.2\text{ m}$ có thể sai khi góc ngoặt của hành lang nhọn hơn $90^\circ$ (cắt góc sâu hơn) hoặc khi tăng `v_ref` lên gần `V_MAX = 0.8 m/s` (giới hạn gia tốc góc `A_W` và vận tốc góc `W_MAX` làm robot quay không kịp). Có thể kiểm bằng cách chạy lại `phase` ở `v_ref = 0.8 m/s` hoặc trên hành lang có góc cua $120^\circ$ và so sự dịch chuyển của đường ranh giới `5/5`.
- **`l_d` chọn theo `W`:** `l_d` được chọn tăng đơn điệu theo `W` (từ `0.4 m` ở `W = 0.6 m` lên `1.2 m` ở `W = 1.4–1.6 m`) vì quy tắc `choose` ưu tiên `5/5` tới đích trước rồi chọn thời gian chạy nhỏ nhất: tăng `l_d` trong vùng an toàn giúp robot cắt nhẹ góc cua để rút ngắn quãng đường và giảm thời gian phải phanh/giảm tốc do kẹp `w_max` (thời gian TB giảm từ `18.89 s` ở `W = 0.6 m, l_d = 0.4 m` xuống `18.36 s` ở `W = 1.4 m, l_d = 1.2 m`).

## 4. Giới hạn (Robot)

1. **Mô phỏng 2D lý tưởng, không có nhiễu định vị hay trượt bánh:** Mô phỏng `world.py` dùng mô hình unicycle 2D với pose chính xác tuyệt đối và bề mặt phẳng không trượt, nên khoảng hở nhỏ nhất `0.049 m` đo được ở TN A không đủ an toàn cho robot vi sai thật.
2. **Bản đồ tĩnh đã biết trước trong TN A và TN B:** Cả hai thí nghiệm bắt buộc đều dùng bản đồ tĩnh biết trước (không có vật cản động hay cảm biến nhiễu) và đường tham chiếu TN B là tâm hành lang có góc nhọn $90^\circ$ cố định.
3. **Lưới tham số rời rạc ở một tốc độ `v_ref = 0.6 m/s`:** Cả TN A (`3` mức `l_d`) và TN B (`7` mức `l_d`) chỉ đo tại một tốc độ đặt `v_ref = 0.6 m/s` và một mức làm phồng lưới `0.25 m`, chưa phản ánh hết ảnh hưởng của tốc độ hay độ rộng khe hẹp động.

**Thảo luận diffusion planner (Robot):** Ngay cả khi diffusion planner học từ dữ liệu sinh ra quỹ đạo mượt hơn A*/RRT*, robot vẫn phải bám quỹ đạo đó bằng bộ điều khiển vòng kín như Pure Pursuit. Do đó hiện tượng cắt góc theo `l_d` và ranh giới va chạm theo bề rộng hành lang `W` trong TN B **vẫn tồn tại** nếu `l_d` quá lớn so với `(W/2 − R)`; tuy nhiên ở TN A, một diffusion planner có thể sinh quỹ đạo bám gần tâm khe hở hơn thay vì sát biên làm phồng như A*, giúp giảm rủi ro va chạm ở `l_d = 0.6 m`, với điều kiện quỹ đạo sinh ra phải được kiểm tra va chạm trên bản đồ trước khi chạy.

## So sánh hai nhánh (AV và Robot)

Cách sai số bám đường (`CTE rms`) thay đổi theo điều kiện chạy ở hai nhánh thể hiện hai cơ chế vật lý bổ sung nhau của bộ điều khiển vòng kín:

- **Ở nhánh AV (ảnh hưởng của trễ actuator `τ` và tốc độ `v`):** Trên đường trống ở `v_set = 23 m/s`, khi tăng trễ từ `τ = 0.0 s` lên `0.2 s`, `CTE rms` của **Stanley** tăng vọt từ `0.083 m` (hoàn thành) lên `0.324 m` (`off_road`) vì khoảng cách đo sai số tại trục trước (`L/2 = 1.4 m`) quá ngắn so với quãng trôi `v·τ = 4.6 m`, gây mất ổn định trễ pha; ngược lại **Pure Pursuit** (có khoảng nhìn trước `l_d = 11.5 m`) giữ nguyên `CTE rms = 0.023 m` ở `τ = 0.2 s` và chỉ hỏng ở `τ = 0.3 s` (`CTE rms = 0.443 m`). Như vậy, **khoảng nhìn trước lớn giúp tăng biên ổn định pha khi có trễ**.
- **Ở nhánh Robot (ảnh hưởng của khoảng nhìn trước `l_d` và bề rộng hành lang `W`):** Khi không có trễ actuator (chạy ở `v_ref = 0.6 m/s`), tăng `l_d` lại làm tăng sai số cắt góc: ở TN A với `astar_smooth` (`5` seed tuning), tăng `l_d` từ `0.3 m` lên `0.6 m` và `1.0 m` đẩy `CTE rms` trung vị từ `0.030 m` lên `0.067 m` và `0.147 m` (gây va chạm khi vượt biên làm phồng `0.05 m`); tương tự ở TN B (trên `5` seed eval), khi `W` tăng từ `0.6 m` (`l_d = 0.4 m`) lên `1.4 m` (`l_d = 1.2 m`), `CTE rms` trung vị tăng đều từ `0.028 m` lên `0.154 m` nhưng vẫn an toàn `5/5` nhờ hành lang đủ rộng để dung nạp độ cắt góc.
- **Kết luận chung:** Khoảng nhìn trước `l_d` luôn tồn tại sự đánh đổi cơ bản — `l_d` lớn tạo bù pha giúp chống trễ actuator ở tốc độ cao (nhánh AV), nhưng đồng thời tăng `CTE rms` do cắt góc và thu hẹp khoảng hở an toàn trong không gian chật hẹp (nhánh Robot).
