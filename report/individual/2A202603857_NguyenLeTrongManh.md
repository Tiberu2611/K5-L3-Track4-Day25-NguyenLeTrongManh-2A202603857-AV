# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh AV

- Họ tên: Nguyễn Lê Trọng Mạnh
- MSSV: 2A202603857
- Repo: https://github.com/Tiberu2611/K5-L3-Track4-Day25-NguyenLeTrongManh-2A202603857-AV

Số đo lấy từ `results.json` và `results/*.csv`. Mọi kết quả là mô phỏng trong AV-SIM. Khi so sánh, ghi rõ metric và điều kiện (tốc độ m/s, trễ s).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Đỗ thành công 3/3 bãi nhờ làm phồng 2 ô. R_min 4,57 m > bán kính bo 3 m nên xe có thể cắt cua, nhưng biên ngang 0,3 m vẫn tránh được xe bên cạnh, độ cong quanh 0,33–0,40 1/m. | 2/3 bãi thành công. Độ cong lớn nhất: 0,530 (bãi 1), 0,330 (bãi 2), 0,380 (bãi 3). Bãi 1 va chạm. | **Sai** về số bãi, đúng về cơ chế. | Hai bãi có độ cong đúng khoảng dự đoán. Bãi 1 có cung bo gấp hơn (0,530 > 0,40) mà xe chỉ quay được tối đa 0,219 1/m, nên xe cắt cua và va chạm. Biên 0,3 m không đủ cho độ lệch đó. Mình đã đánh giá thấp độ gắt của cung bo ở bãi khó nhất. |
| A | Stanley mất lái trước pure pursuit ở 23–30 m/s khi trễ 0,2–0,3 s. v·τ (tới 9 m) lớn hơn nhiều so với điểm đo ở trục trước (1,4 m). Pure pursuit nhìn trước 0,5v (15 m > 9 m) nên êm hơn. | Stanley hỏng trước: ở 23 và 30 m/s hỏng từ τ = 0,2 s; ở 15 m/s hỏng từ τ = 0,3 s. Pure pursuit hoàn thành mọi tốc độ ở τ = 0,2 s nhưng hỏng ở τ = 0,3 s ở cả 3 tốc độ. | **Đúng** về luật hỏng trước và vùng tốc độ, **sai** ở chỗ ngầm cho rằng pure pursuit chịu được τ = 0,3 s. | Ở 30 m/s, τ = 0,3 s, `l_d` = 15 m > v·τ = 9 m mà pure pursuit vẫn off_road (CTE rms 0,503 m). Vậy `l_d` > v·τ không đủ để giữ ổn định. Chưa kiểm tra nguyên nhân thật (xem mục 4). |
| B | Tham số chọn ở trễ 0,1 s hoàn thành 4/4 ở trễ 0 và 0,1 s. Ở trễ 0,2–0,3 s CTE tăng mạnh và dễ hỏng, do độ lợi nhạy làm đánh lái bù muộn và lắc. | 4/4 ở τ = 0 và 0,1 s. 0/4 ở τ = 0,2 và 0,3 s, tất cả off_road, CTE rms khoảng 1,0 m. | **Đúng**. | v·τ = 4,6 m (23 m/s, 0,2 s) và 6,9 m (0,3 s) đúng như tính. Phần "độ lợi quá nhạy" chưa kiểm chứng (xem mục 3). |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tối thiểu: R = L / tan(δ_max) = 2,8 / tan(0,55) = 2,8 / 0,6131 = **4,57 m**, tức độ cong tối đa 1/R = **0,219 1/m**.
- Bán kính fillet mặc định của `plan_parking` là 3 m (độ cong cung bo 0,333 1/m). Giới hạn độ cong của `check_path` là 0,40 1/m. Cả hai đều lớn hơn 0,219, nghĩa là `check_path` chỉ kiểm tra hình học đường, không đảm bảo xe thực sự quay kịp. Xe chỉ bám được cung bo 3 m nếu cắt cua, nên cần biên ngang dư ra.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| 6323112628703478872 | có | 0,530 (> 0,40) | 40,99 | không, va chạm sau 11,6 s |
| 12245644259196936845 | có | 0,330 | 32,49 | có |
| 3746991907844937025 | có | 0,380 | 40,48 | có |

Nhận xét: cả 3 đường đều hợp lệ về hình học (`valid`, `collision_free`, `reaches_goal` đều đúng), nhưng chỉ 2/3 bãi thành công khi xe bám đường (`n_ok` = 2). Bãi duy nhất thất bại cũng là bãi duy nhất có độ cong vượt 0,40 (0,530 1/m, gấp 2,4 lần độ cong tối đa 0,219 của xe). `max_cte` ở cả 3 bãi nằm trong 0,30–0,35 m.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, từ `results/delay_sweep.csv`. `X` nghĩa là không hoàn thành (off_road).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | 1 / 0,015 | 1 / 0,015 | 1 / 0,015 | X / 0,371 |
| pure pursuit | 23 | 1 / 0,023 | 1 / 0,023 | 1 / 0,023 | X / 0,443 |
| pure pursuit | 30 | 1 / 0,028 | 1 / 0,027 | 1 / 0,027 | X / 0,503 |
| Stanley | 15 | 1 / 0,056 | 1 / 0,056 | 1 / 0,056 | X / 0,407 |
| Stanley | 23 | 1 / 0,080 | 1 / 0,080 | X / 0,326 | X / 0,325 |
| Stanley | 30 | 1 / 0,094 | 1 / 0,094 | X / 0,360 | X / 0,345 |

Tổng cộng 16/24 lượt hoàn thành.

- **Luật hỏng trước:** Stanley. Ở 23 m/s và 30 m/s, Stanley hỏng từ τ = 0,2 s (`completed` = 0, CTE rms 0,326 m và 0,360 m), khi pure pursuit cùng tốc độ và cùng trễ vẫn hoàn thành với CTE rms 0,023 m và 0,027 m. Ở 15 m/s cả hai chịu được τ = 0,2 s và cùng hỏng ở τ = 0,3 s.
- **Cơ chế (giả thuyết, chưa kiểm chứng riêng).** Quãng xe đi trong thời gian trễ: v·τ = 30 × 0,2 = **6,0 m**; 23 × 0,2 = **4,6 m**; 15 × 0,2 = **3,0 m**; 30 × 0,3 = **9,0 m**. Khoảng nhìn trước của pure pursuit `l_d = max(4, 0,5 v)` = 15 m ở 30 m/s, 11,5 m ở 23 m/s và 7,5 m ở 15 m/s. Stanley đo sai số tại trục trước, cách trọng tâm 1,4 m, và không có điểm nhìn trước, nên khi lệnh lái đến muộn thì nó đang sửa sai số của 4–9 m về trước. Pure pursuit nhìn xa hơn nên lệnh lái ít nhạy với sai số tức thời hơn. Ở τ = 0,2 s v·τ/l_d = 0,40 ở cả ba tốc độ của pure pursuit, và nó vẫn ổn. Ở τ = 0,3 s tỷ lệ này là 0,60 và cả 3 tốc độ đều hỏng, nên tỷ lệ v·τ/l_d có vẻ là ngưỡng quan trọng hơn bản thân `l_d` > v·τ. Đây là quan sát từ số liệu, chưa chứng minh bằng thí nghiệm đổi `l_d`.
- **Độ êm:** so bằng `jerk_max_settled`, không bằng `jerk_max`. Khi có trễ, n bước đầu xe chạy không lái vì hàng đợi còn rỗng, rồi lệnh đầu tiên đến như một bước nhảy, nên `jerk_max` cả lượt luôn khoảng 36–40 m/s³ với mọi luật lái và không phản ánh chất lượng luật. `jerk_max_settled` (bỏ 1 giây đầu) cho thấy khác biệt thật, ví dụ Stanley ở 15 m/s tăng từ 1,09 m/s³ (τ = 0,1 s) lên 4,95 m/s³ (τ = 0,2 s) trong khi pure pursuit chỉ từ 1,09 lên 1,30 m/s³.

## 3. Controller cao tốc (TN B)

- Tham số chọn trên 4 seed tuning ở trễ 0,1 s: `k_lat` = **2,5**, `k_soft` = **1,0**. Cả 9 tổ hợp đều hoàn thành 4/4 seed tuning ở trễ 0,1 s, nên tiêu chí đầu (ít lượt hỏng nhất) hòa. Tiêu chí tiếp theo là CTE rms trung vị nhỏ nhất, và tổ hợp này thắng với trung vị 0,2419 m (ở seed tuning đầu tiên, 8 tổ hợp còn lại có CTE rms 0,2455–0,2632 m). Chênh lệch giữa các tổ hợp nhỏ (khoảng 0,02 m ở seed đầu), nên việc chọn này ít nhạy với tham số.
- Seed eval ở trễ 0 (trung vị 4 seed), từ `eval.quality`:

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | có |
| CTE rms (m) | 0,243 | ≤ 0,30 | có |
| `jerk_max_settled` (m/s³) | 6,14 | ≤ 8 | có |
| Gia tốc ngang lớn nhất (m/s²) | 1,09 | ≤ 3,0 | có |
| Thời gian hoàn thành (s) | 51,6 | | |

- Ở trễ 0,1 s: 4/4 hoàn thành, CTE rms 0,242–0,243 m (giống trễ 0). Ở trễ 0,2 s: **0/4**, tất cả off_road, tiến độ chỉ 0,077–0,079 và CTE rms 0,96–1,04 m. Ở trễ 0,3 s: **0/4**, tiến độ 0,057–0,058, CTE rms 0,98–1,03 m. Controller dùng Stanley, và ở TN A Stanley đã hỏng từ τ = 0,2 s ở 23 m/s, nên kết quả ở đây nhất quán với cơ chế của mục 2: ở 23 m/s, v·τ = 4,6 m (0,2 s) và 6,9 m (0,3 s) lớn hơn nhiều so với điểm đo ở trục trước. Controller này không có chỗ dựa nào của pure pursuit, nên không có phương án dự phòng. Mình chưa chạy `eval` với tham số khác để kiểm tra xem đổi `k_lat` có cứu được trễ 0,2 s không, nên không khẳng định độ lợi là nguyên nhân.

- **Lý do chạy lại (lần 2 và 3).** Sau lượt đầu mình viết thêm hai bonus `mpc_step` và `safety_filter` trong `solution.py` (đổi `solution_sha` từ `22f965c366c2` sang `13c32c9c805e`), rồi chạy `python run_lab.py all --mpc --safety`. Vì mình viết lại bonus nhiều lần nên `runs.csv` có 3 lượt `all` (lần 3 là lượt cuối, khớp với bản nộp); các lượt đều cho cùng số đo. Phần TODO 1–7 không đổi, nên `park`, `tune`, `eval` và quét trễ của hai luật gốc cho đúng số như lượt 1 (bảng ở mục 2 và 3 không đổi). Tham số chọn trên seed tuning vẫn là `k_lat` = 2,5, `k_soft` = 1,0; không dùng seed eval để chọn tham số. Số trong báo cáo khớp lượt 2 (`runs.csv`, `attempt` = 3).

## 4. Giới hạn

1. **Chỉ là mô phỏng.** Mọi số đo đến từ AV-SIM với mô hình xe đạp và hàng đợi trễ cố định `n = round(τ/0,05)`; không suy ra cho xe thật, trễ thật còn có jitter, nhiễu cảm biến và động lực học lốp.
2. **TN A chỉ một seed đường, một mẫu mỗi ô.** Mỗi ô (luật × tốc độ × trễ) chỉ có một lượt trên đường trống, nên ranh giới hỏng giữa τ = 0,1, 0,2 và 0,3 s chỉ có độ phân giải 0,1 s. Mình chưa quét τ mịn hơn, nên "hỏng từ 0,2 s" thực ra là "hỏng ở khoảng giữa 0,1 và 0,2 s".
3. **Cơ chế chưa được kiểm chứng bằng can thiệp.** Giả thuyết v·τ/l_d chỉ dựa trên so sánh số liệu, mình chưa đổi `l_d` của pure pursuit hay độ lợi của Stanley để xem ngưỡng hỏng có dịch chuyển không. TN B có 4 seed eval và mọi seed hỏng đều ở trễ ≥ 0,2 s, nên không đo được mức trễ chính xác mà controller bắt đầu hỏng.

Thảo luận diffusion planner: planner học từ dữ liệu vẫn xuất ra quỹ đạo, và vẫn cần một controller bám quỹ đạo đó. Nên trễ actuator vẫn tác động ở khâu bám, và kết quả TN A không đổi: controller bám kiểu Stanley vẫn hỏng ở τ = 0,2 s ở 23–30 m/s dù quỹ đạo tốt đến đâu. Planner học có thể giúp bằng cách sinh quỹ đạo mượt hơn hoặc xét trễ khi lập kế hoạch, nhưng không loại bỏ giới hạn v·τ của khâu điều khiển.

## 5. Bonus

**MPC (`mpc_step`).** Số từ `results/delay_sweep.csv` (đường trống). Ghi `completed` / CTE rms (m) / `jerk_max_settled` (m/s³).

| Luật | Tốc độ (m/s) | τ = 0 | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| MPC không bù trễ | 15 | 1 / 0,013 / 4,2 | 1 / 0,013 / 3,9 | X / 0,306 / 107,7 | X / 0,274 / 97,3 |
| MPC không bù trễ | 23 | 1 / 0,015 / 7,9 | 1 / 0,016 / 7,2 | X / 0,335 / 248,0 | X / 0,362 / 233,9 |
| MPC không bù trễ | 30 | 1 / 0,017 / 7,6 | 1 / 0,018 / 8,3 | X / 0,453 / 334,2 | X / 0,343 / 309,0 |
| MPC bù trễ (`comp_delay` = τ) | 15 | | 1 / 0,016 / 4,8 | 1 / 0,018 / 5,9 | 1 / 0,022 / 6,4 |
| MPC bù trễ | 23 | | 1 / 0,019 / 9,4 | 1 / 0,024 / 10,7 | 1 / 0,028 / 12,0 |
| MPC bù trễ | 30 | | 1 / 0,021 / 8,3 | 1 / 0,026 / 9,9 | 1 / 0,032 / 10,9 |

- So với pure pursuit và Stanley ở cùng tốc độ (mục 2): ở τ = 0, MPC có CTE rms thấp nhất (ví dụ 30 m/s: MPC 0,017 m, pure pursuit 0,028 m, Stanley 0,094 m). Không bù trễ, MPC hỏng sớm hơn pure pursuit: hỏng ở τ = 0,2 s ở cả 3 tốc độ, trong khi pure pursuit còn hoàn thành ở τ = 0,2 s và chỉ hỏng ở τ = 0,3 s. MPC không bù trễ hỏng ở 15 m/s từ τ = 0,2 s, sớm hơn cả Stanley cùng tốc độ (Stanley hỏng từ τ = 0,3 s). Có bù trễ, MPC hoàn thành cả 9 ô (3 tốc độ × τ = 0,1, 0,2, 0,3 s), kể cả τ = 0,3 s mà cả pure pursuit lẫn Stanley đều hỏng, với CTE rms 0,022–0,032 m ở τ = 0,3 s.
- Cơ chế (giả thuyết, chưa kiểm riêng): MPC không bù trễ vẫn dự đoán như thể lệnh có tác dụng ngay, nên lệnh đã phát nhưng chưa đến nơi bị tính như chưa tồn tại và nó phản ứng thừa. Bù trễ cuộn sai số về trước qua `n = τ/0,05` lệnh đang chờ, nên mô hình dự đoán khớp với thực tế. Đổi lại, MPC bù trễ có `jerk_max_settled` lớn hơn các luật gốc ở trễ nhỏ (ví dụ 23 m/s, τ = 0,1 s: 9,4 m/s³, so với 1,2 của pure pursuit), nghĩa là bám sát nhưng kém êm. Ở 23 và 30 m/s, jerk vượt ngưỡng 8 m/s³ của rubric.

**Safety filter (`safety_filter`).** Cùng controller (`k_lat` = 2,5, `k_soft` = 1,0), 4 seed eval, có xe khác, từ `results/eval.csv`. Trung vị 4 seed.

| Trễ (s) | Không filter: completed / CTE rms / `jerk_max_settled` | Có filter: completed / CTE rms / `jerk_max_settled` | Bước filter kẹp góc lái (4 seed) | `min_gap` nhỏ nhất (m), có filter |
|---|---|---|---|---|
| 0 | 4/4 / 0,243 / 6,1 | 4/4 / 0,243 / 56,3 | 0 | 1,50 |
| 0,1 | 4/4 / 0,242 / 6,2 | 4/4 / 0,242 / 67,2 | 0 | 1,50 |
| 0,2 | 0/4 / 1,010 / 443,8 | **4/4** / 0,262 / 101,4 | 671–682 | 1,34 |
| 0,3 | 0/4 / 1,004 / 486,9 | **4/4** / 0,410 / 67,5 | 869–875 | 0,99 |

- **An toàn đổi lấy gì.** Ở trễ 0,2 và 0,3 s, filter đổi hoàn thành từ 0/4 sang 4/4: filter kẹp góc lái để gia tốc ngang `v² tan δ / L` không vượt 3,0 m/s², nên cái dao động lớn dần không kịp bung ra (gia tốc ngang lớn nhất còn 3,2–3,3 m/s² thay vì hơn 95 m/s²). Cái giá là độ êm: `jerk_max_settled` ở trễ 0 tăng từ 6,1 lên 56,3 m/s³, vượt ngưỡng 8 m/s³, vì khi TTC < 3 s filter đổi gia tốc rất đột ngột (1 đến 5 bước phanh mỗi lượt). CTE rms ở τ = 0,3 s là 0,410 m, cao hơn hẳn mức 0,243 m ở trễ 0, và `min_gap` giảm xuống 0,99 m (dưới 1,0 m).
- Hạn chế: filter che triệu chứng chứ không sửa nguyên nhân (controller vẫn dao động, bị kẹp 869–875 bước ở τ = 0,3 s). Mình chưa chạy filter với tham số `ttc_min`, `d0` khác nên chưa biết jerk có giảm được không.

**Biểu đồ (trình bày).** CTE rms theo độ trễ actuator, mỗi tốc độ một khung, mỗi luật một đường, vẽ từ `results/delay_sweep.csv` bằng `src/av/figures/plot.py` (trục y log). Dấu X đen là lượt hỏng (`completed` = 0): CTE rms của lượt đó chỉ tính trên đoạn đã chạy trước khi rời đường nên không so sánh trực tiếp với lượt hoàn thành.

![CTE rms theo độ trễ actuator, 3 tốc độ, 4 luật lái (mô phỏng, đường trống)](../../src/av/figures/cte_vs_delay.png)

## Ghi nhận hỗ trợ

Claude Code (Anthropic) dùng để đọc kết quả thí nghiệm, đối chiếu dự đoán với kết quả và soạn nháp báo cáo này. Claude Code cũng hướng dẫn từng bước và hoàn thiện phần code bonus `mpc_step` (giải gradient chiếu) và `safety_filter`; mình tự viết `rollout`, phần kẹp góc lái và công thức phanh, rồi nhờ Claude Code hoàn thiện và kiểm tra. Cần tự đọc lại và đối chiếu số với `results/*.csv` trước khi nộp. Ghi thêm nếu có dùng AI hay tài liệu khác khi viết các TODO trong `solution.py`.
