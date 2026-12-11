# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Đinh Quốc Việt
- MSSV: 2A202603885
- Repo: https://github.com/KemmVSAI/K5-L3-Track4-DAY25-DinhQuocViet-2A202603885-ROBOT

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab. Khi so sánh hay xếp hạng, ghi rõ **metric** (tỉ lệ tới đích, thời gian TB, CTE rms, khoảng hở nhỏ nhất...) và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Cặp thắng là A* + làm mượt với `l_d` 0.6 m: làm mượt cắt bỏ khúc góc 45/90° của A* nên pure pursuit không phải rẽ gắt gần vật cản; RRT* thuần zigzag nên va chạm ở `l_d` 0.3 m; `l_d` 1.0 m cắt góc qua vật cản nên va chạm tăng | Chọn `astar_smooth` nhưng ở `l_d` 0.3 m (metric: số lần tới đích rồi thời gian TB, 5 seed tuning, `v_ref` 0.6 m/s). Va chạm chỉ xảy ra ở `l_d` 1.0 m: A* 3/5 lượt, A* + làm mượt 1/5 lượt; RRT* (cả thô lẫn mượt) không va chạm ở mọi `l_d` | **Đúng một nửa** | Đúng planner thắng (A* + làm mượt) và đúng cơ chế `l_d` 1.0 m gây va chạm vì điểm nhìn trước vượt qua vật cản. Sai ở `l_d`: quy tắc `choose` ưu tiên tới đích rồi thời gian, và thời gian TB của `l_d` 0.3 m (11.1 s) ngắn hơn `l_d` 0.6 m (11.6 s) vì robot đi gần đường hơn (CTE rms 0.032 m so với 0.072 m) nên không phải đi vòng bù lệch |
| B | Ranh giới gần dạng `l_d` tỉ lệ thuận với `W`, đoán va chạm khi `l_d ≥ W/2 + 0.2 m`; ở W 0.6 m chỉ `l_d` 0.2–0.4 tới đích, ở W 1.6 m mọi `l_d` 0.2–1.0 tới đích | Ranh giới là `l_d` tăng gần tuyến tính theo `W` nhưng **dưới** đường W/2 + 0.2: tới đích ở `l_d ≤ 0.4` khi W 0.6, `l_d ≤ 0.6` khi W 0.8, ..., chỉ `l_d` 1.4 còn hỏng khi W 1.4, và không ô nào hỏng khi W 1.6 (5 seed tuning, tâm hành lang, `v_ref` 0.6 m/s) | **Đúng phần lớn** | Hình dạng ranh giới (tới đích khi `l_d` nhỏ, va chạm khi `l_d` vượt ngưỡng tăng theo `W`) đúng; ngưỡng định lượng `W/2 + 0.2` của mình cao hơn thực tế: ví dụ W 1.0 m, công thức của mình cho ngưỡng 0.7 m nhưng đo được tới đích hết ở `l_d` 0.8 m (5/5) và chỉ 1/5 ở `l_d` 1.0 m — điểm nhìn trước cắt góc sớm hơn dự đoán vì robot không đi đúng tâm khi vào góc |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: 117/200 điểm với tới được, sai số FK lớn nhất 3.78e-16 m. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2`: 117 (khớp, `arm.ok` = true trong `results.json`).
- Điểm `(0,5; 0,2)`: `r = √(0.5² + 0.2²) = 0.5385 m` nằm trong vành khuyên `|0.4 − 0.3| = 0.1 ≤ 0.5385 ≤ 0.7` nên có **2 nghiệm IK**:
  - `elbow_up` (q2 ≤ 0): `(q1, q2) = (0.9620, −1.4033)` rad
  - `elbow_down` (q2 ≥ 0): `(q1, q2) = (−0.2010, +1.4033)` rad
  Hai nghiệm khác nhau ở dấu `q2` (khuỷu trên so với dưới so với đường nối gốc–đích); `q2` cùng độ lớn `1.4033 rad` vì `cos q2` như nhau theo luật cos, còn `q1` bù ngược dấu qua thành phần `atan2(l2 sin q2, l1 + l2 cos q2)`.
- Một vật cản điểm sau khi làm phồng 0.25 m trên lưới 0.05 m chiếm **81 ô**. Phép tính: ô lận cận `(i+di, j+dj)` bị chiếm khi `(di·0.05)² + (dj·0.05)² ≤ 0.25²` ⟺ `di² + dj² ≤ 25`, đếm trực tiếp được 81 cặp nguyên `(di, dj)` với `|di|, |dj| ≤ 5` (nửa đường kính 5 ô = 0.25/0.05). Vì planner làm phồng bằng bán kính robot + biên (0.25 m = 0.2 + 0.05) nên có thể coi robot là **một điểm**: mọi vị trí điểm-centre cách vật cản dưới 0.25 m đều bị cấm, nên đường đi của điểm-centre không va chạm đúng khi robot tròn 0.2 m có biên 0.05 m không chạm vật cản.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref` = 0.6 m/s. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0.3 m | `l_d` = 0.6 m | `l_d` = 1.0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/0, 11.4 s | 5/0, 11.8 s | 2/3, 12.2 s | 5.1 | 14.83 |
| A* + làm mượt | 5/0, 11.1 s | 5/0, 11.6 s | 4/1, 12.7 s | 10.2 | 6.02 |
| RRT* | 5/0, 11.2 s | 5/0, 11.6 s | 5/0, 12.8 s | 1669.7 | 10.96 |
| RRT* + làm mượt | 5/0, 11.1 s | 5/0, 11.6 s | 5/0, 12.8 s | 1684.5 | 5.81 |

- Cặp được chọn trên seed tuning: **`astar_smooth`, `l_d` = 0.3 m** (metric: số lần tới đích cao nhất — 12 cặp cùng 5/5 — rồi thời gian TB của lượt tới đích nhỏ nhất, 11.1 s). Trên 5 seed eval: tới đích 5/5, thời gian TB 12.44 s, CTE rms trung vị 0.031 m, khoảng hở nhỏ nhất 0.058 m (`matrix.summary_eval`).
- Thời gian lập kế hoạch: A* nhanh hơn hẳn RRT* — trung vị 5.1 ms so với 1669.7 ms (≈ 327 lần, cùng 5 seed tuning, `v_ref` 0.6 m/s); A* mở rộng trung bình `n_expanded` ≈ 417 ô trên lưới 200×200, RRT* giữ `n_nodes` ≈ 989 nút sau 1500 vòng lặp. Làm mượt thêm ~5 ms cho A* (5.1 → 10.2 ms) và ~15 ms cho RRT* (1669.7 → 1684.5 ms) — không đáng kể so với chi phí RRT*.
- Cơ chế của các lượt va chạm: cả 4 lượt va chạm (3 của `astar` và 1 của `astar_smooth`) đều ở `l_d` = 1.0 m, `v_ref` 0.6 m/s, với khoảng hở nhỏ nhất âm nhẹ (−0.002 đến −0.018 m) và `cte_max` 0.38–0.42 m. Đường A* đi sát mép vùng làm phồng (độ cong lớn nhất trung vị 14.8 1/m ở các khúc góc ô lưới); khi `l_d` = 1.0 m lớn hơn khoảng cách từ robot tới vật cản phía trước, điểm nhìn trước rơi **sau** vật cản trên đường đi, pure pursuit lái dây cung băng qua góc nên thân robot (bán kính 0.2 m) chạm vật cản trong khi điểm-centre đường planned vẫn "hợp lệ" — chứng minh bằng khoảng hở nhỏ nhất chỉ thiếu ~0.002–0.018 m (< 10% bán kính robot) và không lượt nào ở `l_d` ≤ 0.6 m va chạm. Làm mượt giảm độ cong từ 14.8 xuống 6.0 1/m nên giảm va chạm từ 3/5 còn 1/5 ở cùng `l_d` 1.0 m.
- Dự đoán A: đúng planner thắng, sai cặp `l_d` (chi tiết mục 0).

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0.6 m/s. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0.2 | 0.4 | 0.6 | 0.8 | 1.0 | 1.2 | 1.4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0.6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0.4 | 5/5 |
| 0.8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0.6 | 5/5 |
| 1.0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0.8 | 5/5 |
| 1.2 | 5 | 5 | 5 | 5 | 5 | 1 | 0 | 1.0 | 5/5 |
| 1.4 | 5 | 5 | 5 | 5 | 5 | 5 | 2 | 1.2 | 5/5 |
| 1.6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1.2 | 5/5 |

- Quan hệ gần đúng của ranh giới: **`l_d_max(W) ≈ W − 0.2 m`** (tới đích khi `l_d ≤ l_d_max`), đọc từ bảng: W 0.6 → `l_d` 0.4; W 0.8 → 0.6; W 1.0 → 0.8 (lần đầu hỏng 1/5 ở 1.0); W 1.2 → 1.0; W 1.4 → 1.2 (2/5 ở 1.4); W 1.6 → ≥ 1.4. Tức ngưỡng va chạm nằm ở khoảng `l_d ≳ W − 0.2`, không phải `W/2 + 0.2` như dự đoán ban đầu: `choose` chỉ chọn `l_d` vừa đủ (0.4, 0.6, 0.8, 1.0, 1.2, 1.2) vì thời gian tăng nhẹ khi `l_d` giảm nhưng điều kiện tới đích là ràng buộc cứng.
- Giải thích hình học: pure pursuit nhắm tới điểm cách `l_d` trên đường tâm; ở góc hành lang (góc quay 60°–110°, trung bình ~85° tức gần vuông), dây nối vị trí robot — đang đi gần tâm — với điểm nhìn trước trên nhánh kia đi **chéo qua phía trong góc**, cắt gần đỉnh góc trong. Gọi `hw = W/2` là khoảng cách từ tâm đường tới tường trong. Xấp xỉ góc vuông với robot ở cách đỉnh góc trong một đoạn `a ≈ hw` trên nhánh vào và điểm nhìn trước cách đỉnh `l_d` trên nhánh ra, khoảng cách từ đỉnh góc trong tới dây cung là `d = a·l_d/√(a² + l_d²)`; robot va chạm khi phần dây chảy vào trong tường, tức khi `d < 0.2 m` (bán kính robot) cộng một khoảng hở. Thay số với W = 0.6 m (`hw = 0.3`), `l_d` = 0.4 m: `d = 0.3·0.4/√(0.09+0.16) = 0.24 m`, tường trong còn `0.3 − 0.24 = 0.06 m` cho điểm-centre — nhỏ hơn bán kính 0.2 m nhưng robot ở đây đi **sát ngoài** dây lý tưởng (CTE rms eval 0.029 m) và đã quay trước khi tới đỉnh nên vẫn tới đích 5/5; với `l_d` = 0.6 m: `d = 0.3·0.6/√(0.09+0.36) = 0.268 m`, mép trong chỉ còn 0.032 m và dây cung còn phải băng ~0.4 m trong vùng góc nên trượt vào tường — đo được 0/5 tới đích. Quy tắc thực nghiệm `l_d_max ≈ W − 0.2` tương đương `hw − l_d_max ≈ 0.3 m` khoảng hở hình học cần cho dây cung ở góc gần vuông với tốc độ quay giới hạn `ω_max` = 2 rad/s.
- Khi nào quan hệ này có thể sai, và kiểm thế nào: (1) **Tốc độ khác** — ở `v_ref` 1.0 m/s robot cần bán kính quay lớn hơn ở cùng góc (bán kính quay pure pursuit `R = L/(2 sin α)` nhưng giới hạn `ω_max` cắt `v` lại, thời gian phản ứng dt = 0.05 s đi được 0.05 m thay vì 0.03 m), ranh giới dự kiến dịch xuống `l_d` nhỏ hơn; kiểm bằng chạy lại `phase` với `v_ref` 1.0 m/s. (2) **Góc gắt hơn** (110° so với trung bình): dây cung cắt gần đỉnh hơn nên ngưỡng giảm; kiểm bằng sinh hành lang với `turn_deg=(100,130)`. (3) **Đường A* thay tâm hành lang** — A* đã cắt góc nên dây cung của controller thêm một lần cắt nữa (đã làm bonus, xem mục 5).
- `l_d` chọn tăng gần tuyến tính theo `W` (0.4 → 0.6 → 0.8 → 1.0 → 1.2 → 1.2) vì quy tắc `choose` (tới đích trước, rồi nhanh nhất) chọn `l_d` **lớn nhất còn tới đích**: `l_d` lớn cho thời gian TB ngắn hơn một chút (W 1.6: t = 18.6 s ở `l_d` 1.0–1.4 so với ~19 s ở 0.2) do robot bám đường trơn hơn, ít dao động; nhưng vượt ngưỡng `l_d_max(W) ≈ W − 0.2` thì va chạm mất sạch, nên `choose` dừng ngay dưới ranh giới. Ở W 1.6 m mọi `l_d` đều 5/5 nên `choose` chọn theo thời gian, cho `l_d` 1.2.

## 4. Giới hạn

1. **Chỉ là mô phỏng numpy 2D.** Robot là điểm tròn bán kính 0.2 m với động học unicycle lý tưởng, không có trượt bánh, không có nhiễu odometry; LiDAR (trong TN A, B) dùng bản đồ đã biết, không phải bản đồ tự dựng. Không suy ra cho robot thật.
2. **Chỉ một tốc độ `v_ref` = 0.6 m/s.** Cả TN A và TN B chạy đúng một tốc độ; kết luận "astar_smooth + `l_d` 0.3 thắng" và ranh giới `l_d_max ≈ W − 0.2` có thể thay đổi ở tốc độ khác vì bán kính quay và quãng đường phản ứng tăng theo tốc độ.
3. **Mỗi seed chỉ 5 phòng / 5 hành lang tuning và eval.** Khoảng hở nhỏ nhất ghi được (ví dụ 0.058 m trên eval TN A) dao động mạnh theo seed; ranh giới TN B đọc từ lưới 5 lượt mỗi ô nên ô "2/5" hay "1/5" chỉ là ranh giới mờ, không phải ngưỡng sắc.
4. **Planner quyết định controller cần gì.** Kết luận của mình gắn với A*/RRT* và pure pursuit; một planner học từ dữ liệu (diffusion, READING.md mục 1) vẫn sinh ra một đường hoặc chuỗi waypoint cho pure pursuit bám, nên kết quả TN B (chỉ đo controller trên đường tâm cố định) **không đổi**; nhưng TN A thì có: đường diffusion trơn tự nhiên như đã làm mượt nên khoảng cách giữa cặp thắng và kế tiếp sẽ nhỏ hơn, và cặp "thô" (A* không mượt) có thể không còn va chạm ở `l_d` 1.0 m nếu đường học được cong dần thay vì gấp khúc 45°/90°.

## 5. Bonus

- **Bản đồ tự dựng + lập lại kế hoạch** (`noise`, 5 seed tuning, `l_d` 0.6 m, `v_ref` 0.6 m/s): tỉ lệ tới đích 5/5 ở nhiễu 0.00 m, 5/5 ở 0.02 m, 5/5 ở 0.05 m, **4/5 ở 0.10 m** — so với TN A (`astar` có bản đồ, cùng `l_d` 0.6 m, `v_ref` 0.6 m/s) đạt 5/5 tuning: bản đồ tự dựng giữ nguyên tỉ lệ tới đích tới mức nhiễu 0.05 m và chỉ mất 1/5 lượt ở 0.10 m; thời gian gần bằng (11.8 s so với 11.8 s) vì cơ chế replan mỗi 1 s tự sửa bản đồ khi tiến gần.
- **Phân tích một lượt hỏng**: seed 5855576073175207788, nhiễu 0.10 m, `status = no_path` sau 6 lần replan ở `t` = 5.15 s, robot ở (2.43, 5.32), `map_hits` = 566 ô, khoảng hở nhỏ nhất dọc quãng đường đã đi 0.002 m (gần như sát tường). Kiểm bằng lập kế hoạch trên bản đồ thật (`map_grid` cùng `res` 0.05, `inflate` 0.25) từ đúng vị trí đó: **có đường** — nên `no_path` là "tường ma": các điểm hit sai số ±0.10 m tràn qua khoảng trống hẹp giữa hai vật cản, cộng dồn qua 6 lượt quét đã bịt kín hành lang cần đi, A* không tìm được đường. Giả thuyết nguyên nhân: khoảng hẹp cần đi rộng ~0.5–0.6 m, cùng cỡ với 2σ + bán kính làm phồng (2·0.10 + 0.25 = 0.45 m), nên xác suất các hit nhiễu phủ kín khoảng trống là đáng kể sau vài lượt quét. Cách khắc phục đề xuất: lọc hit theo số lần xác nhận (occupancy log-odds) thay vì giữ mọi hit vĩnh viễn.
- **Ranh giới với đường A*** (`phase --astar`, 5 seed tuning, `v_ref` 0.6 m/s): so với tâm hành lang, ranh giới **dịch xuống hẳn** — A* cắt góc nên đường đã sát tường trong, cộng dây cung pure pursuit nữa là va chạm sớm: chỉ `l_d` = 0.2 tới đích 5/5 ở mọi W; `l_d` = 0.4 còn 1–4/5; từ `l_d` = 0.6 trở lên gần như 0/5 (trừ W 1.6 còn 2/5 ở `l_d` 0.6). Tức ranh giới từ `l_d_max ≈ W − 0.2` (tâm) rơi còn `l_d_max ≈ 0.2–0.4` (A*), gần như không phụ thuộc W.

## Ghi nhận hỗ trợ

- Dùng Claude Code (AI) để: viết các khối TODO trong `robot_lab/solution.py`, chạy test và thí nghiệm, tính toán hình học kiểm chứng (số ô làm phồng 81, nghiệm IK điểm (0.5; 0.2), khoảng cách dây cung `d = a·l_d/√(a²+l_d²)` ở góc hành lang), và soạn nháp báo cáo này từ số liệu `results.json`. Mọi số đo thực nghiệm lấy từ file kết quả do `run_all.py` sinh ra.
