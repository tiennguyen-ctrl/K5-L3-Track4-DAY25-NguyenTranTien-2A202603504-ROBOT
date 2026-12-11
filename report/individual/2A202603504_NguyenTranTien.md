# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Nguyễn Trần Tiến
- MSSV: 2A202603504
- Repo: https://github.com/tiennguyen-ctrl/K5-L3-Track4-DAY25-NguyenTranTien-2A202603504-ROBOT

Lấy số đo từ `results.json` và `results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab. Khi so sánh hay xếp hạng, ghi rõ **metric** (tỉ lệ tới đích, thời gian TB, CTE rms, khoảng hở nhỏ nhất...) và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | "Mình đoán ở v_ref 0,6 m/s, l_d 0,3 m tới đích nhiều nhất (gần 5/5) với cả 4 planner, còn l_d 0,6 và 1,0 m va chạm nhiều hơn. Cơ chế: pure pursuit nhắm điểm cách robot l_d nên cắt góc sâu hơn khi l_d lớn, mà đường A*/RRT* đi sát vật cản (biên làm phồng chỉ 0,05 m quá bán kính robot); lúc xuất phát robot lệch hướng đường nên vừa chạy vừa rẽ theo cung bán kính R = L/(2 sin alpha), l_d lớn thì cung rộng và dễ quệt vật cản. Cặp thắng: A* + làm mượt (hoặc RRT* + làm mượt) với l_d 0,3 m, vì đường ngắn hơn A* thô nên thời gian TB nhỏ hơn. RRT* lập kế hoạch chậm hơn A* hàng trăm lần (vài trăm ms so với vài ms) nhưng không làm robot chạy nhanh hơn." | Seed tuning, `v_ref` 0,6 m/s: ở `l_d` 0,3 m cả 4 planner tới đích 5/5, không va chạm. Ở `l_d` 1,0 m có 2–3/5 lượt va chạm với mọi planner. Cặp thắng: RRT* + làm mượt, `l_d` 0,3 m (5/5, thời gian TB 11,3 s). Ngoại lệ: RRT* thô ở `l_d` 0,6 m vẫn 5/5. Thời gian lập kế hoạch trung vị: RRT* 289,65 ms, A* 6,97 ms. | Phần lớn đúng | Đúng: `l_d` 0,3 m an toàn nhất, va chạm tăng theo `l_d`, cặp thắng nằm trong hai phương án đã nêu. Sai: (1) RRT* thô ở `l_d` 0,6 m không va chạm (5/5); (2) RRT* chậm hơn A* khoảng 42 lần chứ không phải "hàng trăm lần"; (3) A* + làm mượt không thắng: chậm hơn RRT* + làm mượt 0,07 s (11,37 s so với 11,30 s ở `l_d` 0,3 m), chênh lệch rất nhỏ so với 5 seed. |
| B | "Mình đoán ranh giới tới đích/va chạm gần tuyến tính: l_d tối đa tăng theo W, khoảng l_d_max ≈ (W - 0,23)/0,82 m, tức W 0,6 m chỉ l_d ≤ 0,4 tới đích, W 1,0 m tới khoảng l_d 0,8-1,0, W 1,6 m thì mọi l_d tới 1,4 đều tới đích. Cơ chế: ở góc hành lang (rẽ θ 60-110 độ) pure pursuit nhắm điểm cách robot l_d nên đi theo dây cung cắt vào góc trong; dây cung dài l_d cách đỉnh góc tâm khoảng (l_d/2)·tan(θ/2), góc trong của tường cách đỉnh tâm (W/2)/cos(θ/2), robot bán kính 0,2 m chạm tường khi (W/2)/cos(θ/2) - (l_d/2)·tan(θ/2) < 0,2, suy ra l_d_max = (W - 0,4·cos(θ/2))/sin(θ/2), góc gắt nhất 110 độ quyết định. l_d chọn theo choose sẽ là l_d lớn nhất còn 5/5 vì l_d lớn đi ít gấp khúc hơn nên nhanh hơn, nên l_d chọn tăng theo W." | Seed tuning, `v_ref` 0,6 m/s: `l_d` lớn nhất còn 5/5 là 0,4 / 0,6 / 0,8 / 1,0 / 1,4 / 1,4 m ứng với W = 0,6 / 0,8 / 1,0 / 1,2 / 1,4 / 1,6 m, tức `l_d_max ≈ W − 0,2`. `l_d` được chọn: 0,4 / 0,6 / 0,8 / 1,0 / 1,0 / 1,0 m. | Ranh giới đúng, `l_d` chọn sai một phần | Công thức dự đoán cho `l_d_max` = 0,45 / 0,69 / 0,94 / 1,18 / 1,43 / 1,67 m. Làm tròn xuống lưới 0,2 m được 0,4 / 0,6 / 0,8 / 1,0 / 1,4 / ≥ 1,4 m, khớp cả 6 hàng. Sai ở `l_d` chọn: với W ≥ 1,2 m, `choose` chọn 1,0 m chứ không phải `l_d` lớn nhất còn 5/5, vì thời gian TB nhỏ nhất ở 1,0 m (18,78 s, so với 19,10 s ở 1,4 m với W = 1,6 m). Cơ chế ở mục 3. |

Ghi chú quy trình (`results/runs.csv`): `arm` chạy 2 lần. Lần 1 lúc 10:22, khi mới làm xong TODO 1; lần 2 lúc 10:38 để kết quả khớp `solution.py` cuối cùng (`solution_sha` 8bc6cb0dbb3b), con số không đổi (117/200). `phase` chạy 2 lần. Lần 2 là `phase --astar` để làm bonus, code không đổi, số tuning và eval của lần 2 giống hệt lần 1 (30/30 lượt eval tới đích). Không chỉnh tham số hay code nào giữa hai lần chạy. `matrix` và `noise` chạy 1 lần.

## 1. Tay máy và lưới chiếm chỗ

- `arm`: 117/200 điểm với tới được, sai số FK lớn nhất 3,78e-16 m. Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2`, tức 0,1 m ≤ r ≤ 0,7 m: 117. Khớp đúng 117/117.
- Điểm `(0,5; 0,2)` có r = √(0,25 + 0,04) = √0,29 = 0,539 m, nằm trong (0,1; 0,7), nên có **2 nghiệm IK**:
  - Luật cos: cos q2 = (r² − l1² − l2²)/(2·l1·l2) = (0,29 − 0,16 − 0,09)/(2·0,4·0,3) = 0,04/0,24 = 0,1667, suy ra q2 = ±80,41° (±1,403 rad).
  - q1 = atan2(y, x) − atan2(l2·sin q2, l1 + l2·cos q2), với atan2(0,2; 0,5) = 21,80° và atan2(0,3·sin 80,41°; 0,4 + 0,3·cos 80,41°) = atan2(0,296; 0,450) = 33,31°.
  - Nghiệm khuỷu lên (`elbow_up`, q2 ≤ 0): (q1, q2) = (55,12°; −80,41°) = (0,962; −1,403) rad.
  - Nghiệm khuỷu xuống: (q1, q2) = (−11,52°; 80,41°) = (−0,201; 1,403) rad.
  - Hai nghiệm có q2 trái dấu vì cos q2 = cos(−q2). Về hình học, chúng đối xứng qua đường thẳng nối gốc với điểm đích. FK của cả hai đều trả về (0,5; 0,2).
- Một vật cản điểm sau khi làm phồng 0,25 m trên lưới 0,05 m chiếm **81 ô**. Bán kính tính bằng ô là 0,25/0,05 = 5 ô, nên đếm các cặp nguyên (di, dj) với di² + dj² ≤ 25. Theo từng di = 0, ±1, ±2, ±3, ±4, ±5, số dj lần lượt là 11, 9, 9, 9, 7, 3. Tổng = 11 + 2·(9 + 9 + 9 + 7 + 3) = 81 ô, xấp xỉ π·5² ≈ 78,5. `inflate_grid` đo được đúng 81 ô. Làm phồng bằng bán kính robot (0,2 m) cộng biên 0,05 m biến điều kiện "đĩa robot không chạm vật cản" thành "tâm robot không nằm trong ô bị chiếm", nên planner coi robot như một điểm (không gian cấu hình).

## 2. Planner × controller (TN A)

Seed tuning, `v_ref` = 0,6 m/s. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5 / 0, 11,57 s | 3 / 2, 12,45 s | 3 / 2, 13,65 s | 6,97 | 12,50 |
| A* + làm mượt | 5 / 0, 11,37 s | 4 / 1, 12,04 s | 3 / 2, 13,58 s | 12,79 | 8,60 |
| RRT* | 5 / 0, 11,38 s | 5 / 0, 11,76 s | 2 / 3, 12,65 s | 289,65 | 5,55 |
| RRT* + làm mượt | 5 / 0, 11,30 s | 4 / 1, 11,96 s | 2 / 3, 12,65 s | 326,90 | 4,93 |

- Cặp được chọn trên seed tuning: RRT* + làm mượt, `l_d` = 0,3 m (`choose`: 5/5 tới đích, thời gian TB nhỏ nhất 11,30 s ở `v_ref` 0,6 m/s). Trên 5 seed eval: tới đích 5/5, thời gian TB 13,3 s, CTE rms trung vị 0,033 m, khoảng hở nhỏ nhất 0,070 m. Thời gian TB trên eval (13,3 s) lớn hơn trên tuning (11,30 s) vì 5 phòng eval khác 5 phòng tuning: thời gian từng lượt eval dao động từ 9,4 s đến 16,75 s.
- Thời gian lập kế hoạch: trên seed tuning, trung vị của A* là 6,97 ms với `n_expanded` trung vị 648 ô; trung vị của RRT* là 289,65 ms với `n_nodes` trung vị 938 nút (1500 vòng lặp). RRT* chậm hơn A* khoảng 289,65/6,97 ≈ 42 lần. Nhưng ở `l_d` 0,3 m và `v_ref` 0,6 m/s, thời gian chạy tới đích của RRT* (11,38 s) chỉ ngắn hơn A* (11,57 s) 0,19 s. Làm mượt tốn thêm thời gian lập kế hoạch (A* tăng từ 6,97 lên 12,79 ms) và làm giảm độ cong lớn nhất trung vị (A* giảm từ 12,50 xuống 8,60 1/m). Độ cong 12,5–15,3 1/m của A* thô là độ nhọn của góc rẽ 45° trên đường lấy mẫu 0,05 m: κ = 2·sin 45°/|ac| với |ac| = 2·0,05·cos 22,5° = 0,0924 m, ra κ ≈ 15,3 1/m.
- Cơ chế của các lượt va chạm. Có 14 lượt va chạm trên seed tuning, tập trung ở 3 phòng, và đều xảy ra khi `l_d` ≥ 0,6 m:
  1. **Vòng rẽ lúc xuất phát (phòng seed …4410).** Ở `l_d` 0,6 m và 1,0 m, robot va chạm ở t ≈ 0,95–1,05 s với mọi planner. Đường A* + làm mượt và RRT* + làm mượt của phòng này đã thành **một đoạn thẳng** (độ cong lớn nhất 0,0 1/m), vậy mà robot vẫn va chạm, nên nguyên nhân không nằm ở góc của đường. Robot xuất phát đứng yên và lệch hướng so với đường. Khi |α| > 90°, robot quay tại chỗ. Khi |α| vừa dưới 90°, robot vừa tăng tốc vừa rẽ theo cung bán kính R = L/(2·sin α) ≈ `l_d`/2: R ≈ 0,15 m ở `l_d` 0,3 m, R ≈ 0,30 m ở `l_d` 0,6 m, R ≈ 0,50 m ở `l_d` 1,0 m. Đường lập kế hoạch chỉ cách vật cản 0,25 m (biên làm phồng), tức dư 0,25 − 0,2 = 0,05 m so với bán kính robot. Trong khi đó, độ lệch lớn nhất khỏi đường (`cte_max`) đo được là 0,268 m ở `l_d` 0,6 m và 0,356 m ở `l_d` 1,0 m (đường làm mượt), lớn hơn nhiều so với 0,05 m. Khoảng hở nhỏ nhất của các lượt này là −0,006 m và −0,026 m.
  2. **Cắt góc giữa đường (phòng seed …4642).** Ở `l_d` 1,0 m, cả 4 planner va chạm ở t ≈ 3,4–3,6 s, với `cte_max` 0,42–0,46 m và khoảng hở nhỏ nhất từ −0,000 đến −0,011 m. Đây là hiệu ứng pure pursuit nhắm điểm cách 1,0 m nên cắt qua góc vật cản.
  3. **Sượt nhẹ (phòng seed …8349).** Chỉ RRT* và RRT* + làm mượt ở `l_d` 1,0 m va chạm, ở t ≈ 5,65–5,9 s, với khoảng hở −0,000 m (vừa chạm).
- Vì sao RRT* thô đạt 5/5 ở `l_d` 0,6 m mà RRT* + làm mượt chỉ 4/5: lượt hỏng của RRT* + làm mượt là phòng …4410, nơi đường làm mượt thành đoạn thẳng nối thẳng start với đích, giống hệt đường A* + làm mượt (hai lượt có cùng số đo: va chạm ở 1,05 s, khoảng hở −0,006 m). Giả thuyết: đường RRT* thô của phòng này đi theo hướng khác ở đoạn đầu, nên vòng rẽ lúc xuất phát không quét vào vật cản. Đây là suy luận, chưa đo. Cách kiểm: vẽ quỹ đạo 2 s đầu của phòng …4410 cho hai planner.
- Đo được với suy luận: số lượt, thời gian, khoảng hở và `cte_max` là đo được. Cơ chế "vòng rẽ lúc xuất phát" là suy luận từ thời điểm va chạm (t ≈ 1 s), từ việc đường đã là đoạn thẳng, và từ lần mình in quỹ đạo từng bước trên các phòng mẫu khi viết TODO 7.

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0,6 m/s. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 0 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 3 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,0 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,0 | 5/5 |

Thời gian TB trên seed eval, ở `l_d` đã chọn: 19,65 / 19,47 / 19,30 / 19,14 / 19,14 / 19,14 s, ứng với W = 0,6 → 1,6 m.

- **Quan hệ gần đúng của ranh giới: `l_d_max ≈ W − 0,2` (m).** Bằng chứng từ bảng: W 0,6 m chịu được `l_d` 0,4 m (0,6 m thì 0/5); W 0,8 m chịu được 0,6 m (0,8 m thì 0/5); W 1,0 m chịu được 0,8 m (1,0 m thì 0/5); W 1,2 m chịu được 1,0 m (1,2 m thì 3/5, nằm trên ranh giới; 1,4 m thì 0/5). Ranh giới rất sắc: tăng một nấc 0,2 m là rơi từ 5/5 xuống 0/5, trừ ô W 1,2 m. Khoảng hở nhỏ nhất xác nhận điều này: ở W 1,0 m, khoảng hở là 0,046 m với `l_d` 0,8 m và −0,009 m với `l_d` 1,0 m.
- **Giải thích hình học.** Pure pursuit nhắm điểm trên tâm hành lang cách robot `l_d`. Ở góc rẽ θ, robot đi theo dây cung nối hai điểm trên hai nhánh, nên cắt vào phía góc trong.
  - Xét dây cung đối xứng qua đỉnh góc: hai nhánh dài a = `l_d`/(2·cos(θ/2)), và dây cung cách đỉnh góc tâm một đoạn d = a·sin(θ/2) = (`l_d`/2)·tan(θ/2).
  - Góc trong của tường cách đỉnh góc tâm (W/2)/cos(θ/2) theo đường phân giác.
  - Robot bán kính 0,2 m chạm tường khi (W/2)/cos(θ/2) − (`l_d`/2)·tan(θ/2) < 0,2, tức `l_d` > (W − 0,4·cos(θ/2))/sin(θ/2).
  - **Phép tính** ở góc gắt nhất θ = 110° (sin 55° = 0,819, cos 55° = 0,574), W = 1,0 m: góc trong cách đỉnh tâm 0,5/0,574 = 0,871 m.
    - `l_d` 0,8 m: d = 0,4·tan 55° = 0,4·1,428 = 0,571 m, còn dư 0,871 − 0,571 = 0,300 m > 0,2 m, nên an toàn. Đo được 5/5.
    - `l_d` 1,0 m: d = 0,5·1,428 = 0,714 m, còn dư 0,871 − 0,714 = 0,157 m < 0,2 m, nên va chạm. Đo được 0/5.
  - Công thức cho `l_d_max` = 0,45 / 0,69 / 0,94 / 1,18 / 1,43 / 1,67 m với W = 0,6 → 1,6 m. Làm tròn xuống lưới 0,2 m, kết quả khớp cả 6 hàng của bảng.
  - Lưu ý, đây là suy luận có số: độ dốc của mô hình không khớp hoàn toàn. Ở W 1,6 m (không va chạm ở mọi `l_d`), khoảng hở nhỏ nhất giảm từ 0,541 m (`l_d` 0,2 m) xuống 0,126 m (`l_d` 1,4 m), tức giảm (0,541 − 0,126)/(1,4 − 0,2) = 0,346 m cho mỗi mét `l_d`. Mô hình dây cung cho độ dốc tan(55°)/2 = 0,714, gấp đôi. Nghĩa là robot thật cắt sâu khoảng một nửa dây cung (nó bám dần theo cung chứ không đi thẳng theo dây). Việc công thức vẫn khớp ranh giới có thể một phần do trùng hợp với lưới quét 0,2 m.
- **Khi nào quan hệ này có thể sai, và kiểm thế nào.**
  - (a) **Đường tham chiếu không phải tâm hành lang.** Kết quả bonus `phase --astar` (mục 5) cho thấy khi bám đường A* ôm sát góc trong, ranh giới gần như không còn phụ thuộc W: ở W 1,6 m và `l_d` 0,6 m chỉ 2/5 tới đích, so với 5/5 khi bám tâm hành lang. Lý do là khoảng dư chỉ còn 0,25 − 0,2 = 0,05 m bất kể W.
  - (b) **Tốc độ cao hơn**, ví dụ `v_ref` 0,8 m/s. Giới hạn gia tốc góc (6 rad/s²) làm ω trễ hơn so với lệnh, nên robot có thể cắt góc sâu hơn và ranh giới dịch sang trái. Cách kiểm: gọi `robot_lab.experiments.phase_map(seeds, v_ref=0.8)` trong một script riêng (thí nghiệm thêm, chưa chạy).
  - (c) **Góc gắt hơn 110°.** tan(θ/2) tăng nhanh nên `l_d_max` giảm. Cách kiểm: gọi `corridor_world` với `turn_deg` lớn hơn.
- **`l_d` chọn tăng theo W tới 1,0 m rồi dừng ở 1,0 m với W ≥ 1,2 m.** `choose` ưu tiên số lượt tới đích trước, rồi thời gian TB. Ở W ≤ 1,0 m, `l_d` lớn nhất còn 5/5 cũng là nhanh nhất, nên `l_d` chọn = `l_d_max` và tăng theo W. Ở W 1,6 m, mọi `l_d` đều 5/5, và thời gian TB theo `l_d` 0,2 → 1,4 m là 20,22 / 19,00 / 18,90 / 18,82 / 18,78 / 18,86 / 19,10 s. Nhỏ nhất ở `l_d` 1,0 m, nên `choose` chọn 1,0 m. Hai cơ chế ngược chiều nhau:
  - **`l_d` nhỏ thì chậm ở góc.** ω = 2·v·sin α/L với L = 0,2 m: ở α = 30°, ω = 2·0,6·0,5/0,2 = 3,0 rad/s > 2 rad/s, nên `pure_pursuit` giảm v xuống 0,6·2/3 = 0,4 m/s.
  - **`l_d` lớn thì chậm ở đích.** Trong `navigate`, khi cách đích dưới `l_d`, v = 0,6·d/`l_d` (sàn 0,1 m/s). Thời gian đi từ d = `l_d` tới d = `l_d`/6 (lúc v chạm sàn) là (`l_d`/0,6)·ln 6, rồi đi nốt tới 0,15 m ở 0,1 m/s. Với `l_d` 1,0 m: 2,99 + 0,17 = 3,15 s, so với 1,42 s nếu giữ 0,6 m/s, mất 1,74 s. Với `l_d` 1,4 m: 4,18 + 0,83 = 5,01 s, so với 2,08 s, mất 2,93 s.
  - Như vậy `l_d` 1,4 m mất thêm 1,19 s ở đoạn cuối so với `l_d` 1,0 m, nhưng tổng thời gian chỉ chậm hơn 0,32 s (19,10 s so với 18,78 s). Phần còn lại được bù nhờ cắt góc. Phép tính giả sử robot bám đúng lệnh tốc độ; đây là suy luận, chưa tách riêng hai cơ chế bằng đo.

## 4. Giới hạn

1. **Chỉ là mô phỏng numpy 2D.** Robot tròn, mô hình unicycle 20 Hz, không trượt bánh, không có động lực học, và **biết chính xác tư thế của mình** (không có sai số định vị). Va chạm được kiểm bằng hàm khoảng cách. Các ranh giới như `l_d_max ≈ W − 0,2` m chỉ đúng cho mô phỏng này, không suy ra cho robot thật. Trên robot thật, sai số định vị cỡ vài cm sẽ ăn vào khoảng dư 0,05 m của đường A*.
2. **Chỉ một tốc độ `v_ref` 0,6 m/s** cho cả TN A và TN B. Cơ chế giảm v khi ω bị kẹp và giới hạn gia tốc (1,5 m/s², 6 rad/s²) sẽ đổi vai trò ở tốc độ khác, nên thứ hạng planner × `l_d` và ranh giới có thể dịch chuyển.
3. **Chỉ 5 seed mỗi ô.** Nhiều kết luận dựa trên chênh lệch 1 lượt (ví dụ ở `l_d` 0,6 m: RRT* 5/5, RRT* + làm mượt 4/5) hoặc 0,07 s (ở `l_d` 0,3 m: 11,30 s so với 11,37 s), nằm trong mức dao động giữa các phòng. 14 lượt va chạm của TN A chỉ đến từ 3 phòng. Hành lang TN B chỉ có 4 góc rẽ 60–110°. Thời gian lập kế hoạch đo bằng đồng hồ máy, nên thay đổi theo máy chạy.

Thảo luận diffusion planner: diffusion planner chỉ thay **hình dạng đường**, còn controller bám đường vẫn là pure pursuit. Vì TN B dùng tâm hành lang làm đường tham chiếu, ranh giới `l_d_max ≈ W − 0,2` m đo controller chứ không đo planner, nên vẫn đúng nếu đường sinh ra gần tâm hành lang. Kết quả TN A thì **có thể đổi**: bonus `phase --astar` cho thấy chỉ cần đường ôm sát góc là khoảng dư tụt xuống 0,05 m, và `l_d` ≥ 0,6 m va chạm ngay cả ở W 1,6 m. Đường diffusion học từ dữ liệu không có bảo đảm khoảng hở. Trước khi đưa đường đó cho controller, cần kiểm khoảng hở ≥ bán kính robot + biên, kiểm độ cong, và chọn `l_d` theo khoảng hở thực của đường, không theo W.

## 5. Bonus

- **Bản đồ tự dựng + lập lại kế hoạch** (5 seed tuning, `l_d` 0,6 m, `v_ref` 0,6 m/s, lập lại kế hoạch mỗi 1 s, 180 tia LiDAR):

  | Nhiễu LiDAR | 0 m | 0,02 m | 0,05 m | 0,1 m |
  |---|---|---|---|---|
  | Tới đích / 5 | 2 | 2 | 2 | 3 |
  | Va chạm / 5 | 3 | 3 | 3 | 2 |
  | Thời gian TB (s) | 11,5 | 11,5 | 11,5 | 11,37 |

  So với TN A ở cùng `l_d` 0,6 m và `v_ref` 0,6 m/s: khi có bản đồ đầy đủ, A* tới đích 3/5 (2 va chạm). Khi không có bản đồ và không nhiễu, kết quả là 2/5, kém hơn 1 lượt. Nhiễu tới 0,05 m không làm đổi tỉ lệ tới đích; nhiễu 0,1 m lại tăng lên 3/5.
- **Phân tích lượt hỏng.**
  - **Seed 14251854123883394410, mọi mức nhiễu:** `status` collision ở t = 0,95 s, khoảng hở nhỏ nhất −0,019 m, `n_replans` = 1, `map_hits` 103–121. Số đo trùng khớp với lượt A* có bản đồ đầy đủ ở TN A (`l_d` 0,6 m: va chạm ở t = 0,95 s, khoảng hở −0,019 m). Giả thuyết: lượt quét đầu đã thấy đủ vật cản gần, nên lỗi không nằm ở bản đồ mà ở vòng rẽ lúc xuất phát của pure pursuit (mục 2, cơ chế 1).
  - **Seed 13003063806313074642:** va chạm ở t ≈ 3,8–3,95 s với nhiễu 0 / 0,02 / 0,05 m (`n_replans` = 4, khoảng hở −0,013 / −0,002 / −0,008 m), nhưng **tới đích** với nhiễu 0,1 m (11,15 s, `n_replans` = 12, khoảng hở nhỏ nhất 0,018 m). Ở nhiễu 0,1 m, `map_hits` = 1083, so với 173 khi không nhiễu. Giả thuyết: điểm chạm nhiễu tản ra làm vật cản trên bản đồ "dày" lên, nên đường A* đi xa góc hơn. Đây là lý do mức nhiễu 0,1 m có tỉ lệ tới đích cao nhất. Chỉ có một seed nên chưa đủ để kết luận nhiễu "có lợi".
  - **Seed 5884817751138288349:** va chạm ở t ≈ 6,15–7,0 s ở mọi mức nhiễu (`n_replans` = 7). Với bản đồ đầy đủ ở TN A (A*, `l_d` 0,6 m), seed này tới đích. Như vậy đây là lượt hỏng do bản đồ tự dựng. Giả thuyết: mỗi giây A* lập đường mới từ vị trí hiện tại trên bản đồ còn thiếu, robot phải đổi hướng theo đường mới, và lần đổi hướng đó làm robot cắt vào vật cản. Cách kiểm: ghi lại đường đi ở mỗi lần lập lại kế hoạch và so với quỹ đạo quanh t ≈ 6 s.
- **Ranh giới với đường A*** (seed tuning, `v_ref` 0,6 m/s, số lượt tới đích trên 5):

  | `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 |
  |---|---|---|---|---|---|---|---|
  | 0,6 | 5 | 3 | 0 | 0 | 0 | 0 | 0 |
  | 0,8 | 5 | 2 | 0 | 0 | 0 | 0 | 0 |
  | 1,0 | 5 | 4 | 0 | 0 | 0 | 0 | 0 |
  | 1,2 | 5 | 2 | 0 | 0 | 0 | 0 | 0 |
  | 1,4 | 5 | 4 | 1 | 0 | 0 | 0 | 0 |
  | 1,6 | 5 | 4 | 2 | 1 | 0 | 1 | 0 |

  So với mục 3 ở cùng `v_ref` 0,6 m/s: khi bám tâm hành lang, `l_d_max ≈ W − 0,2` m; khi bám đường A*, chỉ `l_d` 0,2 m tới đích 5/5 ở mọi W, và ranh giới **gần như không phụ thuộc W**. Ví dụ ở W 1,6 m và `l_d` 0,6 m: tâm hành lang 5/5 với khoảng hở nhỏ nhất 0,444 m, đường A* chỉ 2/5 với khoảng hở −0,010 m. Cơ chế: đường A* là đường ngắn nhất trên lưới đã làm phồng 0,25 m, nên ôm sát góc trong và chỉ cách tường 0,25 m. Khoảng dư cho pure pursuit cắt góc chỉ còn 0,25 − 0,2 = 0,05 m dù hành lang rộng bao nhiêu. Ô W 1,6 m, `l_d` 1,2 m đạt 1/5 trong khi ô `l_d` 1,0 m đạt 0/5: đây là dao động của 5 seed, không phải quy luật.

- **Trình bày:** heatmap `src/robot/figures/phase_heatmap.png`, sinh bằng `python figures/plot.py` từ `results/phase.csv` (seed tuning, `v_ref` 0,6 m/s). Hai panel:
  - trục ngang là khoảng nhìn trước `l_d` (m), trục dọc là bề rộng hành lang W (m), màu là số lượt tới đích trên 5;
  - panel trái: bám tâm hành lang (TN B); panel phải: bám đường A* (bonus);
  - đường cam đánh dấu ranh giới còn 5/5 tới đích; ô viền vàng là `l_d` mà `choose()` đã chọn (đọc từ `results.json`).

  Hình cho thấy ranh giới bậc thang `l_d_max ≈ W − 0,2` m khi bám tâm hành lang, và ranh giới gần như thẳng đứng ở `l_d` 0,2–0,4 m khi bám đường A*.

  ![Heatmap số lượt tới đích theo W và l_d](../../src/robot/figures/phase_heatmap.png)

## Ghi nhận hỗ trợ

Có dùng công cụ AI: Claude (Anthropic), chạy trong Claude Code trên VS Code. Cụ thể:

- Viết code TODO 1–7 và bonus `navigate_replan` trong `robot_lab/solution.py`, kèm giải thích từng dòng.
- Soạn hai dự đoán A và B theo yêu cầu của học viên. Hai dự đoán được ghi bằng `run_all.py predict` trước khi chạy thí nghiệm tương ứng.
- Chạy các lệnh `arm`, `matrix`, `phase`, `phase --astar`, `noise` và `verify.py --rerun`.
- Soạn nháp báo cáo này từ `results.json` và `results/*.csv`.
- Viết script vẽ biểu đồ `src/robot/figures/plot.py`.
- Nhánh phụ AV: viết TODO 1–7 trong `src/av/av_lab/solution.py`, soạn ba dự đoán C, A, B (ghi bằng `run_lab.py predict` trước khi chạy thí nghiệm tương ứng), chạy `park`, `sweep-delay`, `tune`, `eval` và soạn nháp mục "Nhánh phụ: AV" bên dưới.

Tài liệu đã dùng: README, RUBRIC, RULES và READING.md của repo lab.

# Nhánh phụ: AV

Lấy số đo từ `src/av/results.json` và `src/av/results/*.csv`. Mọi kết quả là mô phỏng trong AV-SIM; trễ actuator là phần bọc ngoài của lab (`av_lab/delay.py`), không phải tính năng của AV-SIM gốc. Chỉ làm 7 TODO bắt buộc, không làm bonus AV (bonus trong nhánh phụ không được tính).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | "Mình đoán cả 3/3 bãi đỗ thành công: A* trên lưới làm phồng 2 ô tìm được đường qua khe 5 ô của rào chắn, đường hợp lệ với độ cong lớn nhất khoảng 0,33 1/m (cung fillet bán kính 3 m), dưới ngưỡng 0,40. Nhưng xe chỉ quay được bán kính nhỏ nhất R = L/tan(0,55) = 2,8/0,613 = 4,57 m (độ cong 0,219 1/m), nên khi bám cung 3 m ở 1,5 m/s xe sẽ trượt ra ngoài cung; nhờ làm phồng 2 ô và kiểm khung xe lệch 0,3 m nên vẫn không va chạm, chỉ có sai số bám lớn hơn ở góc rẽ vào ô đỗ." | 2/3 bãi thành công (lần chạy cuối). Hai bãi đạt: độ cong lớn nhất 0,333 1/m, `max_cte` 0,342 m và 0,355 m. Bãi seed 13656527486244742463: đường hợp lệ nhưng độ cong lớn nhất 0,712 1/m, xe va chạm khi bám đường. | Sai một phần | Đúng: độ cong 0,333 1/m ở hai bãi đạt, sai số bám khoảng 0,34–0,36 m. Sai: không phải 3/3. Ở bãi thứ ba, một đảo vật cản 2 × 2 m nằm ngay trước miệng ô đỗ, `fillet` buộc phải dùng cung nhỏ (độ cong 0,712 1/m, tức bán kính ≈ 1,4 m), mà xe chỉ quay được R ≥ 4,57 m (mục 1). |
| A | "Mình đoán Stanley hỏng trước: ở 30 m/s từ trễ 0,2 s, ở 23 m/s từ khoảng 0,2 s, ở 15 m/s có thể chỉ ở 0,3 s; pure pursuit hoàn thành mọi ô nhưng CTE rms tăng theo trễ. Cơ chế: Stanley đo sai số ở trục trước (chỉ cách tâm 1,4 m) nên không có khoảng nhìn trước; thành phần sửa hướng cho vòng hướng có hệ số v/L, với trễ τ vòng mất ổn định khi (v/L)·τ > π/2, tức τ > 1,57·2,8/v = 0,29 / 0,19 / 0,15 s ở 15 / 23 / 30 m/s. Pure pursuit nhìn trước l_d = max(4; 0,5v) = 7,5 / 11,5 / 15 m, quãng v·τ ở 0,3 s chỉ 4,5 / 6,9 / 9 m (0,6 l_d), hệ số vòng hướng 2v/l_d = 4 1/s không đổi theo tốc độ nên trễ tới hạn khoảng 0,39 s: còn ổn định nhưng dao động nhiều hơn." | Stanley: `off_road` ở 23 m/s và 30 m/s từ trễ 0,2 s, ở 15 m/s chỉ ở trễ 0,3 s. Pure pursuit: hoàn thành ở trễ 0–0,2 s với CTE rms gần như không đổi (0,015 / 0,023 / 0,027 m ở 15 / 23 / 30 m/s, trễ 0,2 s), nhưng `off_road` ở trễ 0,3 s ở cả 3 tốc độ. | Phần Stanley đúng, phần pure pursuit sai | Ngưỡng của Stanley khớp từng tốc độ với (π/2)·L/v = 0,29 / 0,19 / 0,15 s. Pure pursuit: đúng là ngưỡng không phụ thuộc tốc độ (hỏng cùng ở 0,3 s cho cả 3 tốc độ, đúng với hệ số 2v/`l_d` = 4 1/s không đổi), nhưng ngưỡng thật nằm giữa 0,2 và 0,3 s chứ không phải 0,39 s. Mô hình bỏ qua giới hạn tốc độ quay vô-lăng 1,2 rad/s và khúc cua (các lượt hỏng đều xảy ra khi đang vào cua, xem mục 2). |
| B | "Mình đoán tham số chọn ở trễ 0,1 s hoàn thành 4/4 seed eval ở trễ 0 và 0,1 s với CTE rms khoảng 0,25 m (phần lớn do lần đổi làn), nhưng ở trễ 0,2 và 0,3 s sẽ ra khỏi đường gần như 0/4. Cơ chế: controller lái bằng Stanley trên d đã lập kế hoạch, thành phần sửa hướng (path_yaw - yaw) cho vòng hướng hệ số v/L; ở khoảng 20-23 m/s trễ tới hạn (π/2)·L/v = 1,57·2,8/22 ≈ 0,2 s, đúng mức Stanley đã hỏng ở TN A. k_lat và k_soft chỉ đổi thành phần sửa sai số ngang atan(k_lat e/(v + k_soft)), không đổi thành phần hướng, nên chọn k ở 0,1 s không cứu được ở 0,2 s; tune ở 0,1 s sẽ chọn theo CTE rms trung vị, chênh lệch giữa các tham số nhỏ." | Chọn `k_lat` = 2,5, `k_soft` = 1,0. Eval: trễ 0 và 0,1 s hoàn thành 4/4, CTE rms trung vị 0,248 m. Trễ 0,2 s và 0,3 s: 0/4, đều `off_road`, ở tiến độ 0,077–0,079 và 0,056–0,058. | Đúng | Đúng cả số lượt hoàn thành lẫn CTE rms. Trên 9 ô tune, CTE rms trung vị chỉ chênh 0,249–0,268 m, đúng là "chênh lệch nhỏ". Điểm dự đoán chưa nói: xe hỏng rất sớm (khoảng 79 m đầu), lúc đang đổi làn sang phải ngay sau khi xuất phát (mục 3). |

Ghi chú quy trình (`src/av/results/runs.csv`): `park` chạy 2 lần. Lần 1 lúc 10:58 cho 1/3 bãi. Mình sửa `plan_parking` vì lỗi kỹ thuật: đoạn cắt tắt và cung bo góc đi sát vật cản hơn biên mà A* đã bảo đảm. Sửa bằng cách bắt tâm xe nằm trong ô trống của lưới đã làm phồng, và thêm điểm tiếp cận cách đích 6 m. Lần 2 cho 2/3. TN C không có bước chọn tham số trên seed eval. Không chạy lại `sweep-delay`, `tune` hay `eval` (mỗi lệnh 1 lần, cùng `solution.py` với lần `park` thứ 2).

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở 2,8 m: R = L / tan(δ_max) = 2,8 / tan(0,55) = 2,8 / 0,6131 = 4,57 m, tức độ cong 1/4,57 = 0,219 1/m.
- So với bán kính fillet 3 m của `plan_parking` và giới hạn độ cong 0,40 1/m của bãi đỗ: cung fillet 3 m có độ cong 0,333 1/m. Con số này qua được ngưỡng `check_path` (≤ 0,40), nhưng **gắt hơn khả năng quay của xe** (0,219 1/m). Vì vậy "đường hợp lệ" chưa có nghĩa là "xe đi được"; lượt bám đường (`follow`, 1,5 m/s) mới là phép thử thật. Ở hai bãi đạt, xe lệch khỏi đường tối đa 0,342 m và 0,355 m nhưng vẫn không chạm vật cản, nhờ biên làm phồng 2 ô.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| 3876283464669288850 | Có | 0,333 | 40,775 | Có (27,15 s, không va chạm) |
| 2112606004120583049 | Có | 0,333 | 40,549 | Có (27,05 s, không va chạm) |
| 13656527486244742463 | Có | 0,712 | 31,475 | Không (va chạm ở 15,35 s) |

Nhận xét: 2/3 bãi thành công. Bãi hỏng có một đảo vật cản (x 33–35 m, y 7–9 m) lấn vào phía phải miệng ô đỗ (x 31–34 m). Xe không thể đi thẳng xuống ô mà phải rẽ vào chéo từ trái. Với R = 4,57 m, góc ngoài phía trước của xe quét qua bán kính khoảng √((4,57 + 0,95)² + 2,3²) ≈ 5,98 m quanh tâm quay, trong khi góc đảo chỉ cách tâm quay (cho cung đi vào ô) khoảng 5,89 m. Nghĩa là ngay cả cung rẽ gắt nhất mà xe làm được cũng chạm hoặc sượt đảo. Với một xe chỉ đi tiến, bãi này gần như không vào được; muốn vào cần thao tác lùi, mà planner của lab không có.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên.

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,015 | ok / 0,015 | ok / 0,015 | off_road / 0,378 |
| pure pursuit | 23 | ok / 0,023 | ok / 0,023 | ok / 0,023 | off_road / 0,443 |
| pure pursuit | 30 | ok / 0,029 | ok / 0,027 | ok / 0,027 | off_road / 0,518 |
| Stanley | 15 | ok / 0,057 | ok / 0,057 | ok / 0,058 | off_road / 0,391 |
| Stanley | 23 | ok / 0,083 | ok / 0,083 | off_road / 0,324 | off_road / 0,326 |
| Stanley | 30 | ok / 0,098 | ok / 0,098 | off_road / 0,360 | off_road / 0,351 |

- Luật hỏng trước: Stanley, ở 23 m/s và 30 m/s, trễ 0,2 s (`completed` = False, `off_road`, tiến độ 0,469 và 0,442). Ở cùng trễ 0,2 s và cùng tốc độ, pure pursuit vẫn hoàn thành, CTE rms 0,023 m (23 m/s) và 0,027 m (30 m/s). Ở trễ 0,3 s, cả hai luật hỏng ở cả 3 tốc độ.
- Cơ chế.
  - Quãng xe đi trong thời gian trễ `v·τ` = 23 · 0,2 = 4,6 m (23 m/s, 0,2 s) và 30 · 0,3 = 9,0 m (30 m/s, 0,3 s).
  - Khoảng nhìn trước của pure pursuit `l_d = max(4, 0,5 v)` = 11,5 m ở 23 m/s và 15 m ở 30 m/s, tức `v·τ` chỉ bằng 0,4–0,6 `l_d`.
  - Stanley đo sai số ở trục trước, chỉ cách tâm xe L/2 = 1,4 m, nhỏ hơn nhiều so với 4,6 m xe đi trong 0,2 s.
  - Vì vậy pure pursuit "nhắm" một điểm còn ở xa hơn quãng xe kịp đi trong thời gian trễ, nên lệnh cũ vẫn gần đúng. Stanley sửa theo sai số ở ngay mũi xe; khi lệnh tới thì sai số đó đã thay đổi. Cụ thể, thành phần sửa hướng của Stanley tạo vòng hướng có hệ số v/L, và vòng có trễ mất ổn định khi (v/L)·τ > π/2, tức τ > (π/2)·L/v = 0,29 / 0,19 / 0,15 s ở 15 / 23 / 30 m/s. Ngưỡng này khớp với bảng: ở 15 m/s Stanley còn hoàn thành ở 0,2 s nhưng hỏng ở 0,3 s; ở 23 và 30 m/s hỏng từ 0,2 s.
  - Pure pursuit có hệ số vòng hướng 2v/`l_d` = 4 1/s, không đổi theo tốc độ. Điều này khớp với việc nó hỏng ở **cùng** mức trễ 0,3 s cho cả 3 tốc độ.
  - Các lượt pure pursuit hỏng đều xảy ra trong khúc cua (tiến độ 0,527 / 0,608 / 0,616, ứng với s ≈ 527–616 m, khúc cua từ 320 đến 580 m). Giả thuyết: độ cong đổi làm dao động đã gần ngưỡng bị kích lên. Đây là suy luận, chưa đo tách riêng.
- Độ êm: so bằng `jerk_max_settled`, không bằng `jerk_max`. Khi có trễ, `n` bước đầu xe chạy không lái (hàng đợi trễ còn rỗng), rồi lệnh đầu tiên tới như một bước nhảy, nên `jerk_max` của cả lượt luôn khoảng 36–60 m/s³ với **mọi** luật. Ví dụ pure pursuit ở 15 m/s: `jerk_max` 1,5 m/s³ ở trễ 0, nhưng 60,0 m/s³ ở trễ 0,1 s, trong khi `jerk_max_settled` chỉ 1,1 m/s³. Riêng Stanley ở 15 m/s, `jerk_max_settled` tăng từ 1,1 m/s³ (trễ 0,1 s) lên 4,6 m/s³ (trễ 0,2 s), dấu hiệu dao động khi đã gần ngưỡng 0,29 s.

## 3. Controller cao tốc (TN B)

- Tham số chọn trên seed tuning ở trễ 0,1 s: `k_lat` = 2,5, `k_soft` = 1,0. Lý do (theo `tune.csv`): cả 9 ô đều hoàn thành 4/4, nên `tune` chọn theo CTE rms trung vị nhỏ nhất. `k_lat` 2,5 cho 0,249 m, so với 0,252–0,253 m ở `k_lat` 1,5 và 0,262–0,268 m ở `k_lat` 0,8. `k_soft` gần như không ảnh hưởng ở tốc độ khoảng 20 m/s, vì `k_soft` (1–4 m/s) nhỏ so với v.
- Seed eval ở trễ 0 (trung vị 4 seed):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Đạt |
| CTE rms (m) | 0,248 | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | 6,092 | ≤ 8 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1,026 | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | 51,6 | | |

- Ở trễ 0,1 / 0,2 / 0,3 s:
  - Trễ 0,1 s: hoàn thành 4/4, tiến độ 1,0, CTE rms trung vị 0,248 m.
  - Trễ 0,2 s: 0/4, tất cả `off_road` ở tiến độ 0,077–0,079 (khoảng 79 m đầu), CTE rms trung vị 0,986 m.
  - Trễ 0,3 s: 0/4, `off_road` ở tiến độ 0,056–0,058, CTE rms trung vị 0,987 m.
- Vì sao:
  - Cơ chế ở mục 2. Controller lái bằng Stanley; thành phần sửa hướng có hệ số v/L. Ở khoảng 20 m/s (tốc độ trung bình 19,45 m/s), trễ tới hạn (π/2)·2,8/20 = 0,22 s, nên trễ 0,2 s nằm sát ngưỡng và 0,3 s vượt ngưỡng.
  - Xe hỏng sớm hơn hẳn LaneKeeper Stanley ở TN A (tiến độ 0,08 so với 0,47), vì controller đổi làn sang phải (làn 0 trống) ngay sau khi xuất phát. Lần đổi làn tạo sai số hướng và độ cong thay đổi, kích ngay dao động đã gần ngưỡng.
  - `k_lat` và `k_soft` chỉ chỉnh thành phần sai số ngang, nên chọn chúng ở trễ 0,1 s không giữ được ổn định ở 0,2 s.
  - Thiết kế đáng lưu ý: quy tắc "về làn phải khi trống" đưa xe sang làn 0 từ đầu và giữ ở đó, nên ở trễ 0 xe không phải xử lý xe cắt làn hay xe tải đứng yên (khoảng cách nhỏ nhất 1,50 m, ổn định ở cả 4 seed). CTE rms 0,248 m phần lớn đến từ lần đổi làn này, vì CTE được đo tới tâm làn gần nhất.

## 4. Giới hạn

1. **Chỉ là mô phỏng AV-SIM**, với mô hình xe đạp động học, không có trượt lốp, và trễ actuator là hàng đợi FIFO cố định bọc ngoài simulator. Xe thật có trễ thay đổi và động lực học lốp, nên ngưỡng 0,2 / 0,3 s không suy ra được cho xe thật.
2. **TN A chỉ dùng một seed đường** (đường trống giống nhau với mọi seed) và một khúc cua 38°. Ngưỡng hỏng của pure pursuit ở 0,3 s gắn với khúc cua này; một con đường thẳng có thể chịu được trễ lớn hơn.
3. **Lưới trễ thô** (0 / 0,1 / 0,2 / 0,3 s) nên chỉ biết ngưỡng nằm trong một khoảng 0,1 s. Kết luận "Stanley hỏng ở 0,2 s" dựa trên một lượt chạy mỗi ô. TN B chỉ có 4 seed eval, và chiến lược "về làn phải ngay" khiến controller gần như không gặp xe khác.

Thảo luận diffusion planner: planner học từ dữ liệu vẫn chỉ đưa ra quỹ đạo, còn controller bám quỹ đạo (pure pursuit, Stanley) vẫn chịu cùng trễ actuator. Kết quả TN A do đó **không đổi**: ngưỡng (π/2)·L/v của Stanley là tính chất của vòng điều khiển, không phải của planner. Một quỹ đạo diffusion có độ cong thay đổi nhiều hơn còn có thể kích dao động sớm hơn. Trước khi gửi cho xe, cần kiểm quỹ đạo về độ cong (≤ 0,219 1/m với xe này), gia tốc ngang và va chạm, như `check_path` và `min_duration` làm cho planner viết tay.

## So sánh hai nhánh

Cách CTE thay đổi theo điều kiện chạy khác nhau về bản chất giữa hai nhánh.

- **Nhánh Robot (TN B, bám tâm hành lang, `v_ref` 0,6 m/s, W = 1,6 m):** CTE rms trung vị tăng **liên tục và gần tuyến tính** theo khoảng nhìn trước, từ 0,011 m (`l_d` 0,2 m) lên 0,171 m (`l_d` 1,4 m). Đồng thời, khoảng hở nhỏ nhất giảm khoảng 0,35 m cho mỗi mét `l_d`. Robot va chạm khi phần cắt góc mang tính **hình học** này ăn hết khoảng hở W/2 − 0,2 m. Trước ranh giới, CTE đã lớn dần và báo trước.
- **Nhánh AV (TN A, đường trống):** CTE rms gần như **không đổi** theo trễ cho tới ngưỡng ổn định rồi **nhảy vọt**. Stanley ở 23 m/s có CTE 0,083 m ở trễ 0 và 0,1 s, rồi `off_road` với CTE 0,324 m ở 0,2 s. Pure pursuit ở 30 m/s có CTE 0,029 / 0,027 / 0,027 m ở trễ 0 / 0,1 / 0,2 s, rồi `off_road` với 0,518 m ở 0,3 s. Hỏng ở đây là mất ổn định **động học** của vòng có trễ, nên CTE ở mức trễ an toàn không báo trước.

Hệ quả: ở Robot có thể chọn `l_d` bằng cách theo dõi CTE và khoảng hở, còn ở AV phải tính ngưỡng ổn định (ví dụ (π/2)·L/v) hoặc thêm lề trễ, vì CTE trước ngưỡng không cảnh báo.
