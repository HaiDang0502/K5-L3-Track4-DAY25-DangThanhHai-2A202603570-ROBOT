# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Đặng Thanh Hải
- MSSV: 2A202603570
- Repo: https://github.com/HaiDang0502/K5-L3-Track4-DAY25-DangThanhHai-2A202603570-ROBOT

Số đo lấy từ `src/robot/results.json` và `src/robot/results/*.csv`. Số của thí nghiệm thêm (X1–X5) in ra từ `python figures/extra.py`, chỉ dùng seed tuning và không dùng để chọn cấu hình. Mọi kết quả là mô phỏng numpy 2D của lab.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Ở v_ref 0,6 m/s, mình đoán cặp A* + làm mượt với l_d = 0,3 m thắng: tới đích 5/5 trên seed tuning và thời gian trung bình ngắn nhất, vì cắt tắt bỏ các góc zig-zag nên đường ngắn hơn, còn l_d nhỏ làm robot bám sát đường. Với l_d = 1,0 m mình đoán ít nhất 2/5 lượt va chạm ở mỗi planner, vì pure pursuit đi theo dây cung nên cắt vào phía trong góc, lệch cỡ l_d/2·tan(θ/2) (góc 45° thì khoảng 0,2 m), lớn hơn biên làm phồng 0,05 m. RRT* lập kế hoạch chậm hơn A* ít nhất 5 lần vì có 1500 vòng lặp, mỗi vòng phải kiểm nhiều đoạn thẳng. | Ở `v_ref` 0,6 m/s, `choose` chọn A* + làm mượt với `l_d` 0,3 m: tới đích 5/5, 13,7 s. Với `l_d` 1,0 m, mỗi planner va chạm 3–5 trên 5 lượt. Trung vị thời gian lập kế hoạch: A* 27,9 ms, RRT* 248,4 ms | Đúng cặp thắng, số va chạm và thời gian lập kế hoạch. **Sai chi tiết thời gian**: A* + làm mượt với `l_d` 0,6 m có thời gian TB thấp hơn (12,9 s) | 12,9 s chỉ tính trên 3 phòng robot tới đích, bỏ mất 2 phòng va chạm, trong đó có phòng dài nhất (18,1 s ở `l_d` 0,3 m). Hai số không cùng tập phòng nên không cho biết `l_d` 0,6 m nhanh hơn. Xét từng phòng cả hai cùng tới đích, `l_d` 0,6 m chậm hơn 0,4–0,5 s |
| B | Ở v_ref 0,6 m/s, mình đoán ranh giới tới đích/va chạm gần như đường thẳng l_d tối đa ≈ 1,4·W − 0,4 (m): W = 0,6 m chỉ qua được với l_d ≤ 0,4 m, W = 1,0 m qua tới l_d ≈ 1,0 m, W ≥ 1,4 m qua hết mọi l_d. Vì ở góc cua θ = 90° dây cung dài l_d cách đỉnh tâm đường l_d/2·tan(θ/2), còn góc trong của tường cách đỉnh (W/2)/cos(θ/2), phải chừa bán kính robot 0,2 m, nên l_d ≤ (W/cos(θ/2) − 0,4)/tan(θ/2) = 1,41·W − 0,4. l_d chọn sẽ tăng theo W vì l_d lớn cắt góc nên đi ngắn và nhanh hơn. Riêng l_d = 0,2 m ở W = 0,6 m có thể hỏng vì ω bị kẹp 2 rad/s làm robot văng ra ngoài góc. | Ở `v_ref` 0,6 m/s, `l_d` lớn nhất còn tới đích 5/5 là 0,4 / 0,6 / 0,8 / 1,0 / 1,2 m ở W = 0,6 / 0,8 / 1,0 / 1,2 / 1,4 m, tức `l_d ≈ W − 0,2` m. W = 1,6 m tới đích hết | Đúng: ranh giới gần thẳng, W = 0,6 m chỉ qua với `l_d ≤ 0,4` m. **Sai**: W = 1,0 m hỏng hết ở `l_d` 1,0 m; W = 1,4 m chỉ 4/5 ở `l_d` 1,4 m; `l_d` chọn dừng ở 1,2 m chứ không tăng mãi; ô (0,6 m; 0,2 m) không hỏng | Mình đo khoảng cách Euclid tới mũi góc trong, `(W/2)/cos(θ/2)`. Mô phỏng chấm va chạm bằng `W/2 − (khoảng cách tới tâm hành lang)`, nên góc trong bị tính chặt hơn. Xem mục 3 |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: 117/200 điểm với tới được, sai số FK lớn nhất 5.0e-16 m. Số điểm kỳ vọng theo vành khuyên `0,1 ≤ r ≤ 0,7` m: 117.
- Điểm `(0,5; 0,2)`: 2 nghiệm, vì `r = √0,29 ≈ 0,539` m nằm bên trong vành khuyên. `cos q2 = (0,29 − 0,16 − 0,09)/(2·0,4·0,3) = 0,1667`, nên `q2 = ±1,403` rad. Hai cặp `(q1, q2)` là khuỷu trên `(0,962; −1,403)` và khuỷu dưới `(−0,201; 1,403)` rad. Hai nghiệm đối xứng qua đường nối gốc với điểm đích, nên `q2` trái dấu.
- Một vật cản điểm sau khi làm phồng 0,25 m trên lưới 0,05 m: bán kính là 0,25/0,05 = 5 ô, đếm số cặp nguyên có `di² + dj² ≤ 25`. Theo `di = 0, ±1, ±2, ±3, ±4, ±5` được 11 + 2·9 + 2·9 + 2·9 + 2·7 + 2·1 = **81 ô**. Sau khi làm phồng, tâm robot ở ngoài vùng bị chiếm thì cả thân robot bán kính 0,2 m không chạm vật cản, nên planner coi robot như một điểm.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref` = 0,6 m/s. Mỗi ô: tới đích · va chạm (trên 5) · thời gian TB của lượt tới đích.

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/5 · 0/5 · 14,1 s | 2/5 · 3/5 · 13,7 s | 1/5 · 4/5 · 13,4 s | 27,9 | 15,0 |
| A* + làm mượt | 5/5 · 0/5 · 13,7 s | 3/5 · 2/5 · 12,9 s | 0/5 · 5/5 · không có | 37,5 | 8,9 |
| RRT* | 5/5 · 0/5 · 14,1 s | 5/5 · 0/5 · 14,4 s | 2/5 · 3/5 · 15,5 s | 248,4 | 15,4 |
| RRT* + làm mượt | 5/5 · 0/5 · 14,0 s | 5/5 · 0/5 · 14,4 s | 2/5 · 3/5 · 15,4 s | 248,5 | 15,2 |

Khoảng hở nhỏ nhất trên 5 phòng tuning ở `l_d` 0,3 m: A* 0,045 m, A* + làm mượt 0,045 m, RRT* 0,081 m, RRT* + làm mượt 0,081 m.

- **Cặp được chọn** trên seed tuning: A* + làm mượt, `l_d` 0,3 m. Trên 5 seed eval: tới đích 5/5, thời gian TB 12,38 s, CTE rms trung vị 0,032 m, khoảng hở nhỏ nhất 0,039 m.
- **Ở `l_d` 0,3 m, `v_ref` 0,6 m/s, cả 4 planner tới đích 5/5**, nên quy tắc chọn rơi xuống tiêu chí thời gian: A* + làm mượt 13,7 s, ba planner còn lại 14,0–14,1 s.
- **Thời gian lập kế hoạch** (trung vị, lưới 0,05 m): A* 27,9 ms, lấy ra 3353 ô (581–6005); RRT* 248,4 ms, 984 nút (896–992). RRT* chậm hơn khoảng 8,9 lần dù ít nút hơn, vì mỗi nút mới phải tìm hàng xóm và kiểm nhiều đoạn thẳng, còn A* chỉ tra ô lưới.
- **Cơ chế va chạm**: robot cắt vào phía trong góc. Khi đường đổi hướng góc `θ`, dây cung dài `l_d` nối hai nhánh lệch khỏi đường tối đa `e = (l_d/2)·sin(θ/2)`. Đường A* rẽ từng nấc 45°, và đi sát mép vùng làm phồng nên chỉ dư 0,25 − 0,2 = 0,05 m (đo được trên đường A* thô: 0,051–0,088 m).
  - `l_d` 0,3 m: `e = 0,15·sin 22,5° = 0,057` m, gần bằng phần dư. Đo được A* 5/5.
  - `l_d` 0,6 m: `e = 0,115` m, vượt 0,05 m. Đo được A* va chạm 3/5, khoảng hở nhỏ nhất −0,004 m, tức là quệt nhẹ.
  - `l_d` 1,0 m: `e = 0,191` m. Đo được A* va chạm 4/5.
- **Vì sao RRT* chịu được `l_d` 0,6 m** (tới đích 5/5 so với 2/5 của A*, cùng `v_ref` 0,6 m/s): đường RRT* không tối ưu nên cách mép vật cản xa hơn (phần dư 0,078–0,127 m). Độ cong lớn nhất không giải thích được: A* 15,0 và RRT* 15,4 1/m gần như nhau. Khoảng hở của đường là yếu tố quyết định trong phép so này.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0,6 m/s. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 (19,2 s) |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 (18,9 s) |
| 1,0 | 5 | 5 | 5 | 5 | 0 | 0 | 0 | 0,8 | 5/5 (18,7 s) |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 4 | 0 | 1,0 | 5/5 (18,5 s) |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 | 5/5 (18,4 s) |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 (18,4 s) |

![Số lượt tới đích theo W và l_d](../../src/robot/figures/phase.png)

- **Quan hệ gần đúng**: `l_d ≲ W − 0,2` m. Mọi ô thoả quan hệ này tới đích 5/5. Ô đầu tiên vượt ranh giới là (0,6; 0,6), (0,8; 0,8), (1,0; 1,0) đều 0/5, và (1,2; 1,2), (1,4; 1,4) đều 4/5. Lưới `l_d` cách nhau 0,2 m nên ranh giới thật nằm giữa `W − 0,2` và `W`, hoặc hơi quá `W` ở hành lang rộng.
- **Giải thích hình học**: pure pursuit nhắm tới điểm cách `l_d` nên đi gần theo dây cung ở góc. Điểm giữa của dây cung cách mỗi nhánh tâm đường `e = (l_d/2)·sin(θ/2)`. Mô phỏng cho khoảng hở `W/2 − 0,2 − e`, nên điều kiện không chạm là

  `l_d ≤ (W − 0,4)/sin(θ/2)`.

  Một hành lang chỉ qua được khi góc gắt nhất qua được. Trong 5 hành lang tuning, góc gắt nhất là 110° (X1). Với W = 1,0 m: `l_d ≤ 0,6/sin 55° = 0,73` m. Đo được 5/5 tới `l_d` 0,8 m và 0/5 ở 1,0 m. Cả dãy W = 0,8 / 1,0 / 1,2 / 1,4 / 1,6 m cho ngưỡng 0,49 / 0,73 / 0,98 / 1,22 / 1,46 m, so với đo được 0,6 / 0,8 / 1,0 / 1,2 / ≥ 1,4 m.

  Kiểm trực tiếp bằng `cte_max`: ở W = 1,6 m, hành lang có góc 110°, `l_d` 1,0 m, công thức cho 0,410 m, đo được 0,357 m. Ở `l_d` 0,4 m công thức cho 0,164 m, đo được 0,089 m. Công thức là **chặn trên**, bi quan nhất khi `l_d` nhỏ. Vì vậy W = 0,6 m vẫn qua được `l_d` 0,4 m dù công thức chỉ cho 0,24 m. Mình suy luận là do robot rẽ theo cung, và `ω` bị giới hạn gia tốc, nên nó cắt góc ít hơn dây cung.
- **Khi nào quan hệ có thể sai, đã kiểm**:
  - *Góc khác* (X3, `v_ref` 0,6 m/s): với góc 30–50°, W = 0,8 m tới đích 5/5 tới `l_d` 1,0 m, vượt xa `W − 0,2 = 0,6` m. Với góc 120–140°, W = 0,6 m hỏng hết từ `l_d` 0,4 m. Hằng số 0,2 chỉ đúng cho góc 60–110°; công thức có `sin(θ/2)` mới giải thích được cả hai.
  - *Tốc độ khác* (X2, `v_ref` 0,8 m/s): ranh giới ở W ≥ 0,8 m gần như giữ nguyên, phù hợp với công thức không chứa tốc độ. Nhưng W = 0,6 m hỏng hết ở `l_d` 0,2 m (0/5) và còn 3/5 ở 0,4 m. Khi đó xuất hiện thêm **ranh giới dưới**: `ω = 2v·sin α/l_d` bị kẹp ở 2 rad/s và tăng tốc quay có hạn, nên robot rẽ muộn và văng ra ngoài góc (suy luận, chưa đo riêng).
- **`l_d` chọn tăng theo W**: 0,4 → 0,6 → 0,8 → 1,0 → 1,2 m rồi dừng ở 1,2 m. Trong các `l_d` tới đích 5/5, `choose` lấy cái nhanh nhất. Ở W = 1,6 m, `v_ref` 0,6 m/s, thời gian TB giảm từ 21,4 s (`l_d` 0,2 m) xuống 19,81 s (1,2 m) vì cắt góc nên đi ngắn hơn và ít bị kẹp `ω`, rồi tăng lại 19,95 s ở 1,4 m vì `navigate` giảm tốc từ lúc cách đích `l_d`, nên `l_d` lớn đi chậm lâu hơn. Vì vậy ô chọn luôn nằm sát ranh giới va chạm: khoảng hở nhỏ nhất ở W = 1,2 m, `l_d` 1,0 m chỉ 0,043 m trên seed tuning.

## 4. Giới hạn

1. **Chỉ là mô phỏng.** Không có trượt bánh, trễ hay sai số định vị; controller biết đúng vị trí robot. Khoảng hở nhỏ nhất của cấu hình chọn ở TN A là 0,039 m trên eval, nên sai số định vị cỡ 4 cm đã đủ gây va chạm.
2. **Chỉ một tốc độ 0,6 m/s** ở hai thí nghiệm chính. X2 cho thấy ở 0,8 m/s ô (W 0,6 m; `l_d` 0,2 m) đổi từ 5/5 thành 0/5, nên bảng TN B không dùng thẳng cho tốc độ khác.
3. **Chỉ 5 seed mỗi bên.** 5/5 chưa chứng minh tỉ lệ thành công gần 100%: với 0 lượt hỏng trên 5, cận trên 95% của tỉ lệ hỏng vẫn là `1 − 0,05^(1/5)` ≈ 45%. Các ô 4/5 cũng chưa phân biệt được với 5/5.
4. **Va chạm ở góc trong hành lang bị chấm chặt hơn hình học thật**, vì `sdf` dùng khoảng cách tới đường tâm. Ngưỡng `l_d` của TN B vì thế nhỏ hơn ngưỡng của hành lang có góc vuông thật.

Thảo luận diffusion planner: planner học từ dữ liệu vẫn đưa ra một chuỗi waypoint cho controller bám, nên lỗi cắt góc của pure pursuit vẫn còn và quan hệ ở TN B (đo với đường cho trước) vẫn áp dụng cho cùng góc rẽ. TN A thì đổi, vì kết quả ở đó phụ thuộc phần dư giữa đường và vật cản: A* dư 0,05 m nên hỏng ở `l_d` 0,6 m, RRT* dư nhiều hơn nên qua được. Diffusion không đảm bảo phần dư đó, vì vậy trước khi gửi cho robot cần kiểm từng đoạn bằng `grid_segment_free` trên lưới làm phồng, kiểm độ cong, và có A* dự phòng.

## 5. Bonus

- **Bản đồ tự dựng + lập lại kế hoạch** (5 seed tuning, `l_d` 0,6 m, `v_ref` 0,6 m/s): tới đích **0/5, 0/5, 2/5, 3/5** ở nhiễu 0 / 0,02 / 0,05 / 0,1 m. Mọi lượt hỏng đều là va chạm. TN A với A* có bản đồ, cùng `l_d` và `v_ref`, tới đích 2/5.
  - Nhiễu cao lại tới đích nhiều hơn. Giả thuyết: nhiễu rải điểm chạm ra nhiều ô nên vật cản trong lưới dày lên, robot đi xa hơn. Ở seed 10437595508193183524, số ô chạm tăng từ 302 lên 1558 (lượt dài hơn cũng quét nhiều hơn). Kiểm bằng X4: không nhiễu, chỉ tăng bán kính làm phồng 0,25 → 0,30 → 0,35 m thì tới đích 0/5 → 4/5 → 5/5. Kết quả phù hợp với giả thuyết thiếu khoảng dư. Giảm `l_d` xuống 0,3 m ở làm phồng 0,25 m được 3/5.
- **Phân tích một lượt hỏng**: seed 10437595508193183524, nhiễu 0 m, `status` = `collision` sau 2,75 s, khoảng hở nhỏ nhất −0,009 m, `n_replans` = 3. Khoảng hở giảm đều từ 0,096 xuống −0,009 m trong 0,5 s cuối ở tốc độ 0,6 m/s: robot quệt khi vòng qua hộp. Ở cùng phòng, cùng `l_d` 0,6 m, A* có bản đồ cũng quệt sau 2,75 s (−0,003 m), nên nguyên nhân chính là cắt góc với phần dư 0,05 m, không phải thiếu bản đồ. Lập lại kế hoạch không cứu được: `navigate_replan` xoá vùng làm phồng quanh robot khi robot đã lấn vào, nên đường mới vẫn xuất phát sát vật cản. Đổi chu kỳ lập lại từ 0,5 tới 4 s cũng chỉ tới đích 0–1/5 (X5).
- **Ranh giới với đường A\*** (cùng `v_ref` 0,6 m/s, seed tuning): ranh giới gần như **không còn phụ thuộc W**. `l_d` 0,2 m tới đích 5/5 ở mọi W, `l_d` 0,4 m được 16/30, từ 0,6 m trở lên chỉ 1/150. Ở W = 1,6 m, `l_d` 1,0 m: tâm hành lang 5/5, đường A* 0/5. Lý do: A* bám sát góc trong nên phần dư luôn khoảng 0,05 m dù hành lang rộng bao nhiêu. Điều kiện thành `(l_d/2)·sin(θ/2) ≤ 0,05`; với nấc rẽ 45°, `l_d ≤ 0,26` m, khớp với ranh giới giữa 0,2 và 0,4 m.

| `W` (m) \ `l_d` (m), đường A* | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 |
|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 1 | 0 | 0 | 0 | 0 | 0 |
| 0,8 | 5 | 1 | 0 | 0 | 0 | 0 | 0 |
| 1,0 | 5 | 3 | 0 | 0 | 0 | 0 | 0 |
| 1,2 | 5 | 3 | 0 | 0 | 0 | 0 | 0 |
| 1,4 | 5 | 4 | 1 | 0 | 0 | 0 | 0 |
| 1,6 | 5 | 4 | 0 | 0 | 0 | 0 | 0 |

- **Trình bày**: hình ở mục 3 vẽ từ `results/phase.csv` bằng `src/robot/figures/plot.py`.

## Ghi nhận hỗ trợ

Dùng Claude Code (Anthropic) để viết mã trong `solution.py`, soạn hai dự đoán trước khi chạy, chạy thí nghiệm, vẽ biểu đồ và soạn nháp báo cáo này. Mỗi thí nghiệm chạy đúng một lần, xem `results/runs.csv`.
