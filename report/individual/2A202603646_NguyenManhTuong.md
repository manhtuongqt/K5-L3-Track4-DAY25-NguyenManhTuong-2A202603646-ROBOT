# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Nguyễn Mạnh Tường
- MSSV: 2A202603646
- Repo: https://github.com/manhtuongqt/K5-L3-Track4-DAY25-NguyenManhTuong-2A202603646-ROBOT

Lấy số đo từ `src/robot/results.json` và `src/robot/results/*.csv`. Với phép tính tay, ghi công thức và tham số đã dùng. Mọi kết quả là mô phỏng numpy 2D của lab (robot tròn bán kính 0,2 m, unicycle 20 Hz, không trượt bánh, không động lực học), không suy ra cho robot thật. Khi so sánh hay xếp hạng, ghi rõ **metric** và **điều kiện** (`v_ref` m/s, `l_d` m, bề rộng hành lang m).

Thứ tự chạy (theo `results/runs.csv`): `predict A`, `predict B` lúc 11:06 → `arm` → `matrix` → `phase --astar` → `noise`, mỗi thí nghiệm **chạy đúng 1 lần** (attempt = 1), cùng `solution_sha` 8eedfceef070. Không chạy lại thí nghiệm nào sau khi xem kết quả eval. Dự đoán được ghi trước khi code TODO được viết xong và trước mọi lượt chạy thử.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | "Mình đoán ở v_ref 0,6 m/s số lượt va chạm tăng theo l_d với mọi planner: l_d 0,3 m va chạm ít nhất, l_d 1,0 m va chạm nhiều nhất (>= 2/5 ở phần lớn planner). Cơ chế: pure pursuit nhắm điểm cách l_d nên cắt vào phía trong khúc cua, độ lệch khoảng L^2/(2R) trên đường cong bán kính R (hoặc (L/2)tan(theta/2) ở góc gãy theta). Đường A* đi sát vùng làm phồng, chỉ còn biên 0,25 - 0,2 = 0,05 m tới vật cản; quanh góc hộp làm phồng R ~ 0,27 m nên l_d 0,6-1,0 m cắt sâu hơn 0,05 m và chạm vật cản ở phía trong khúc cua. Cặp được chọn (tới đích nhiều nhất rồi thời gian TB nhỏ nhất): A* + làm mượt với l_d 0,3 m, vì đường ngắn nhất, ít góc; A* thô rẽ 45 độ liên tục nên độ cong lớn, omega bị kẹp làm giảm v và chậm hơn. RRT* lập kế hoạch chậm hơn A* cỡ 10 lần (ms) và đường RRT* thô dài, cong hơn A*." | Ở `v_ref` 0,6 m/s, cặp chọn là **A* + làm mượt, `l_d` 0,3 m** (tuning 5/5, thời gian TB 11,33 s, nhanh nhất trong 4 cặp 5/5). Va chạm: `l_d` 0,3 m có 0/20 lượt; `l_d` 0,6 m có 6/20; `l_d` 1,0 m có 5/20 (A* 2/5, ba planner còn lại 1/5). Lập kế hoạch RRT* 276,2 ms so với A* 2,8 ms (trung vị). | **Đúng một phần**: đúng cặp thắng, đúng "`l_d` 0,3 m không va chạm", đúng A* thô chậm hơn bản làm mượt (11,59 so với 11,33 s ở `l_d` 0,3 m). **Sai**: `l_d` 1,0 m không va chạm nhiều hơn `l_d` 0,6 m, và cơ chế chính của va chạm không phải cắt góc quanh vật cản mà là pha xuất phát; thời gian lập kế hoạch trung vị trên 5 phòng tuning 10 × 10 m của RRT* (276,2 ms) chậm hơn A* (2,8 ms) khoảng 100 lần chứ không phải 10 lần; đường RRT* thô lại ngắn hơn A* thô ở 4/5 phòng. | 8/11 lượt va chạm nằm trong **cùng một phòng** (seed tuning …1550), tất cả xảy ra trong 1,65–1,8 s đầu: robot xuất phát quay lưng 153° so với hướng đường, xoay tại chỗ rồi chạy cung bán kính `L/(2 sin α)` lệch khỏi đường (`cte_max` 0,233 m ở `l_d` 0,6 m, 0,326–0,397 m ở `l_d` 1,0 m) và chạm vật cản cách 0,425 m. Chỉ 3 lượt là cắt góc đúng như dự đoán (mục 2). Vì vậy số va chạm ở `l_d` 0,6 m và 1,0 m chênh nhau đúng 1 lượt, tức nằm trong mức dao động của 5 phòng. |
| B | "Mình đoán ranh giới tới đích / va chạm có dạng l_d* ~ k (W - 0,4) với k ~ 1,2-1,5: tới đích khi l_d < l_d*, va chạm ở góc trong khi l_d lớn hơn. Cơ chế: ở góc gãy theta (60-110 độ), dây cung pure pursuit dài l_d cắt vào trong cách đỉnh (l_d/2)tan(theta/2) dọc phân giác, tức cách tâm hành lang (l_d/2)sin(theta/2); robot bán kính 0,2 m chạm tường khi độ lệch đó > W/2 - 0,2, nên l_d* = (W - 0,4)/sin(theta_max/2), với góc gắt nhất 110 độ cho k ~ 1,22 (đường thật của robot cong ra ngoài dây cung nên k thực tế lớn hơn một chút). Dự kiến: W 0,6 m chỉ l_d 0,2 m có thể qua (biên 0,1 m mỗi bên nên có thể 0/5 do dao động); W 1,0 m qua tới l_d ~ 0,8 m; W 1,6 m qua gần hết tới 1,4 m. l_d chọn tăng theo W vì choose ưu tiên tới đích rồi nhanh, mà l_d lớn cắt góc nên đường ngắn hơn, ít phải giảm tốc. Với đường A* (--astar) đường tham chiếu đã sát góc trong (cách tường 0,25 m) nên ranh giới dịch sang l_d nhỏ hơn." | Ở `v_ref` 0,6 m/s, bám tâm hành lang: `l_d ≤ W − 0,2 m` luôn 5/5; `l_d = W` chỉ qua một phần (W 1,0 m: 1/5, W 1,2 m: 3/5, W 1,4 m: 4/5); `l_d ≥ W + 0,2 m` 0/5. `l_d` chọn tăng đều từ 0,4 m (W 0,6 m) tới 1,2 m (W 1,4 và 1,6 m), eval 30/30. Với đường A*, ranh giới gần như **không phụ thuộc W**: `l_d` 0,2 m 5/5, 0,4 m 1–4/5, từ 0,6 m trở lên 0/5 (trừ W 1,6 m). | **Phần lớn đúng**: dạng tuyến tính theo `W`, cơ chế va chạm ở góc trong, `l_d` chọn tăng theo `W`, ranh giới khi bám A* dịch sang `l_d` nhỏ hơn. **Sai** ở hành lang hẹp: W 0,6 m vẫn 5/5 ở `l_d` 0,2 và 0,4 m (tôi đoán chỉ 0,2 m, có thể 0/5). | Với `W ≥ 1,0 m` công thức `1,22 (W − 0,4)` khớp (W 1,0 m → 0,73 m, đo: 0,8 m qua 5/5, 1,0 m chỉ 1/5). Ở `l_d` nhỏ, độ lệch thật không tỉ lệ với `l_d`: `cte_max` không xuống dưới khoảng 0,06–0,09 m, nhưng vẫn nhỏ hơn biên 0,1 m của W 0,6 m, nên không dao động như tôi lo. Mô hình dây cung cũng phóng đại độ lệch thêm 8–25 % (mục 3). |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: **117/200** điểm với tới được, sai số FK lớn nhất **3,78e-16 m** (`arm.ok = true`). Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2`, tức `0,1 ≤ r ≤ 0,7` m: **117** (khớp). Kiểm nhanh: vành khuyên có diện tích π(0,7² − 0,1²) = 1,508 m², ô vuông lấy mẫu 1,6 × 1,6 = 2,56 m², nên kỳ vọng 200 × 1,508/2,56 ≈ 118 điểm.
- Điểm `(0,5; 0,2)`: r² = 0,29, `cos q2 = (0,29 − 0,16 − 0,09)/(2 · 0,4 · 0,3) = 0,04/0,24 = 0,1667`, nằm trong [−1, 1] nên có **2 nghiệm**, `q2 = ±acos(0,1667) = ±1,4033 rad (±80,41°)`. Khuỷu trên (`elbow_up`, q2 ≤ 0): `(q1, q2) = (0,9620; −1,4033)` rad = (55,12°; −80,41°). Khuỷu dưới: `(−0,2010; 1,4033)` rad = (−11,52°; 80,41°). Hai nghiệm đối xứng qua đường gốc → đích (atan2(0,2; 0,5) = 21,8°, và 55,12° − 21,8° = 21,8° − (−11,52°) = 33,3°); `q2` trái dấu vì khuỷu nằm ở hai phía của đường đó. FK của cả hai nghiệm trả đúng (0,5; 0,2).
- Một vật cản điểm sau khi làm phồng 0,25 m trên lưới 0,05 m: bán kính = 0,25/0,05 = 5 ô, chiếm các ô có `di² + dj² ≤ 25`. Đếm theo hàng `di = 0, ±1, …, ±5` được số ô `dj` là 11, 9+9, 9+9, 9+9, 7+7, 1+1 → 11 + 2(9 + 9 + 9 + 7 + 1) = **81 ô** (kiểm bằng `inflate_grid` trên lưới 21 × 21: 81). Diện tích π · 5² ≈ 78,5 ô, gần 81. Làm phồng bằng bán kính robot 0,2 m (+ biên 0,05 m) biến bài toán "đĩa bán kính 0,2 m không chạm vật cản" thành "tâm robot không vào ô bị chiếm" (tổng Minkowski), nên planner coi robot là một điểm.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref` = 0,6 m/s. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s). Hai cột cuối là trung vị trên 5 phòng (`matrix.summary_tuning`).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/0 · 11,59 s | 4/1 · 11,68 s | 3/2 · 13,07 s | 2,8 | 14,75 |
| A* + làm mượt | **5/0 · 11,33 s** | 3/2 · 10,75 s | 4/1 · 12,78 s | 12,4 | 3,50 |
| RRT* | 5/0 · 11,92 s | 3/2 · 11,68 s | 4/1 · 13,475 s | 276,2 | 10,01 |
| RRT* + làm mượt | 5/0 · 11,86 s | 4/1 · 12,24 s | 4/1 · 13,45 s | 275,2 | 6,49 |

Không có lượt `no_path` hay `timeout`: mọi lượt không tới đích đều là va chạm. CTE rms trung vị tăng theo `l_d` ở cả 4 planner: khoảng 0,031–0,033 m ở `l_d` 0,3 m, 0,071–0,085 m ở 0,6 m, 0,145–0,157 m ở 1,0 m (hình `src/robot/figures/matrix_ld.png`).

- Cặp được chọn trên seed tuning: **A* + làm mượt, `l_d` 0,3 m**. Bốn cặp ở `l_d` 0,3 m cùng đạt 5/5, và `choose` lấy cặp có thời gian TB nhỏ nhất (11,33 s, so với 11,59 / 11,86 / 11,92 s). Trên 5 seed eval: tới đích **5/5**, thời gian TB **14,04 s**, CTE rms trung vị **0,033 m**, khoảng hở nhỏ nhất **0,039 m** (`matrix.summary_eval`).
- Thời gian lập kế hoạch: ở 5 phòng tuning, A* lấy ra 100–1691 ô (`n_expanded` = 652, 127, 447, 1691, 100) và mất 2,8 ms (trung vị), vì heuristic octile dẫn thẳng về đích. RRT* luôn chạy hết 1500 vòng, cây có 1052–1165 nút (`n_nodes`), mất 276,2 ms (trung vị trên cùng 5 phòng tuning), tức thời gian lập kế hoạch chậm hơn A* khoảng 100 lần. Lý do là mỗi vòng phải kiểm `grid_segment_free` cho cạnh mới, cho các cạnh chọn cha và các cạnh nối lại trong bán kính 1 m. Làm mượt cộng thêm khoảng 10 ms vào A* (12,4 so với 2,8 ms) và giảm độ cong lớn nhất từ 14,75 xuống 3,50 1/m. Đường A* thô dài 5,73–7,96 m, sau làm mượt ngắn đi 0,06–0,40 m. Trái với dự đoán, đường RRT* thô (6,16–7,70 m) ngắn hơn A* thô ở 4/5 phòng: A* bị giới hạn ở 8 hướng nên đi đường bậc thang, còn RRT* nối cạnh theo góc bất kỳ và được nối lại để rút ngắn.
- Cơ chế của các lượt va chạm (11 lượt, cả 11 đều có `min_clearance` âm, từ −0,0006 đến −0,013 m):
  1. **Pha xuất phát (8/11 lượt, cùng phòng seed …1550, mọi planner ở `l_d` 0,6 và 1,0 m, chạm lúc 1,65–1,8 s).** Hướng đầu của robot lệch 153° so với hướng đường, nên `|α| > 90°` và robot xoay tại chỗ. Khi `|α|` vừa xuống dưới 90°, pure pursuit cho `ω = 2 v sin α / L`, tức một cung bán kính `R = L/(2 sin α) ≈ L/2`: 0,15 m ở `l_d` 0,3 m, 0,30 m ở 0,6 m, 0,50 m ở 1,0 m. Robot đi ngang ra khỏi đường khoảng R cộng phần trễ do giới hạn gia tốc góc 6 rad/s² (để giảm ω từ 2 rad/s về 0 mất 0,33 s). `cte_max` đo được là 0,137 m ở `l_d` 0,3 m (tới đích), 0,233 m ở 0,6 m và 0,326–0,397 m ở 1,0 m, trong khi khoảng hở lúc xuất phát chỉ 0,425 m về phía vật cản. Ví dụ A* + làm mượt, `l_d` 0,6 m: tại điểm chạm robot đã lệch khỏi đường 0,233 m về phía vật cản, trong khi điểm gần nhất trên đường chỉ có khoảng hở 0,148 m, nên robot chạm (khoảng hở đo được −0,013 m). Cùng phòng ở `l_d` 0,3 m, độ lệch tại thời điểm đó chỉ 0,044 m và robot tới đích.
  2. **Cắt góc (3/11 lượt).** A* + làm mượt và RRT* ở `l_d` 0,6 m, phòng …7458, chạm lúc 4,2 s: tại điểm chạm đường chỉ cách vật cản 0,087–0,088 m, độ cong lớn nhất quanh đó 10–16,4 1/m (một đỉnh gãy), robot lệch vào phía trong 0,092–0,099 m > 0,088 m nên chạm (khoảng hở −0,0006 và −0,0008 m). A* thô ở `l_d` 1,0 m, phòng …8039, chạm lúc 7,05 s: đường cách vật cản 0,058 m, robot lệch 0,062 m. Đây đúng là cơ chế trong dự đoán: biên 0,05 m của làm phồng nhỏ hơn độ cắt góc. Theo công thức dây cung `(L/2) sin(θ/2)` ở một góc 90°, `l_d` 0,3 m cắt 0,106 m mà vẫn không va chạm ở phòng nào, vì robot thật chạy cung ở phía ngoài dây cung (CTE rms chỉ 0,031–0,033 m).

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref` = 0,6 m/s. Mỗi ô: số lượt tới đích trên 5 (mọi lượt hỏng đều là va chạm). Eval = 5 seed eval với `l_d` đã chọn (`phase.summary_eval`). Heatmap: `src/robot/figures/phase_heatmap.png`.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 1 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 3 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

Thời gian TB trên eval giảm nhẹ khi `l_d` chọn tăng: 19,54 s (W 0,6 m, `l_d` 0,4 m) → 19,30 → 19,14 → 18,92 → 18,81 s (W 1,4 và 1,6 m, `l_d` 1,2 m). CTE rms trung vị trên eval tăng từ 0,028 m lên 0,155 m.

- **Quan hệ gần đúng của ranh giới:** `l_d ≤ W − 0,2 m` luôn tới đích 5/5 (các ô (0,6; 0,4), (0,8; 0,6), (1,0; 0,8), (1,2; 1,0), (1,4; 1,2), (1,6; 1,4)). `l_d = W` nằm đúng trên ranh giới (1/5, 3/5, 4/5 ở W 1,0 / 1,2 / 1,4 m). `l_d ≥ W + 0,2 m` thì 0/5. Viết gọn: **`l_d* ≈ W − 0,1 m`**, độ dốc khoảng 1 m `l_d` cho mỗi m bề rộng.
- **Giải thích hình học (có phép tính).** Khi bám tâm hành lang, tường không xuất hiện trong luật lái, nên với cùng seed và cùng `l_d`, quỹ đạo robot **giống hệt nhau ở mọi W**. Bản đồ khoảng cách cho khoảng hở bằng `W/2 − 0,2 − (khoảng cách tới tâm hành lang)`, nên điều kiện tới đích chính xác là **`cte_max(l_d) < W/2 − 0,2`**. Đo `cte_max` ở W 1,6 m (không lượt nào chạm), lấy seed xấu nhất: 0,065 / 0,087 / 0,153 / 0,249 / 0,374 / 0,465 / 0,524 m cho `l_d` 0,2 → 1,4 m.
  - W 0,6 m: biên `0,3 − 0,2 = 0,1 m`. `l_d` 0,4 m cho 0,087 < 0,1 nên qua, `l_d` 0,6 m cho 0,153 > 0,1 nên chạm. Khớp bảng.
  - W 1,2 m, `l_d` 1,2 m: biên 0,4 m. Năm seed có `cte_max` = 0,406 / 0,382 / 0,393 / 0,465 / 0,386 m, 3 seed dưới 0,4 m, khớp ô **3/5**. W 1,4 m, `l_d` 1,4 m: biên 0,5 m, `cte_max` = 0,477 / 0,454 / 0,462 / 0,524 / 0,473 m, 4 seed dưới 0,5 m, khớp ô **4/5**.
  - `cte_max` sinh ra ở góc gãy. Dây cung pure pursuit dài `l_d` nối hai điểm trên hai nhánh của góc lệch θ; đỉnh dây cung cách tâm hành lang `(l_d/2) sin(θ/2)`. Hành lang của seed xấu nhất (…7458) có góc lớn nhất 108,1°, `sin 54,05° = 0,81`, nên dây cung cho 0,405 m ở `l_d` 1,0 m, gần với 0,374 m đo được. Robot thật chạy cung tiếp tuyến với hướng hiện tại, nằm ngoài dây cung, nên độ lệch thật nhỏ hơn 8 % ở `l_d` 1,0 m và khoảng 25 % ở `l_d` 0,8 m (0,249 so với 0,324 m).
  - Ghép lại: va chạm khi `0,81 · l_d/2 ≳ W/2 − 0,2`, tức `l_d* ≈ (W − 0,4)/0,81 = 1,23 (W − 0,4)`. Nếu dùng hệ số đo được `cte_max ≈ 0,37 l_d` thì `l_d* ≈ 1,35 (W − 0,4)`: W 1,0 m → 0,81 m, W 1,2 m → 1,08 m, W 1,4 m → 1,35 m, khớp vị trí các ô chuyển tiếp. Ở `l_d` nhỏ (0,2–0,4 m) `cte_max` không giảm theo tỉ lệ mà dừng ở khoảng 0,06–0,09 m (giới hạn gia tốc và kẹp ω ở góc), nên quan hệ tuyến tính chỉ đúng từ W khoảng 0,8 m trở lên.
- **Khi nào quan hệ này có thể sai, và kiểm thế nào.**
  1. **Tốc độ khác.** Thí nghiệm thêm (không dùng để chọn gì): `python extras/phase_vref.py --mssv 2A202603646 --v-ref 0.8`, cùng 5 seed tuning, bám tâm hành lang, `v_ref` 0,8 m/s. Ranh giới trên gần như giữ nguyên (W 1,2 m: `l_d` 1,0 m 5/5, `l_d` 1,2 m 3/5, `l_d` 1,4 m 0/5), nhưng xuất hiện thêm một **ranh giới dưới**: ở W 0,6 m, `l_d` 0,2 m chỉ còn **1/5** (ở 0,6 m/s là 5/5), vì `cte_max` ở `l_d` 0,2 m tăng từ 0,065 lên 0,119 m > 0,1 m. Ở tốc độ cao, `l_d` nhỏ làm robot vượt góc và dao động trước khi bám lại được. Vùng an toàn trở thành một dải `l_d_min(v) ≤ l_d ≤ l_d*(W)`, không còn chỉ là `l_d ≤ f(W)`.
  2. **Góc gắt hơn.** Theo công thức, góc 150° cho `sin 75° = 0,97`, nên `l_d*` giảm khoảng 16 % so với góc 108°. Cách kiểm: gọi `corridor_world(seed, W, turn_deg=(140, 150))` trong một script riêng rồi đo `cte_max` ở W 1,6 m. Chưa chạy.
  3. **Đường A* thay cho tâm hành lang** (bonus `--astar`, mục 5): quan hệ sai hoàn toàn, ranh giới không còn phụ thuộc W.
- **`l_d` chọn tăng theo W** (0,4 → 0,6 → 0,8 → 1,0 → 1,2 → 1,2 m). Quy tắc `choose` lấy số lượt tới đích trước, nên mỗi W chỉ giữ các `l_d` đạt 5/5, tức `l_d ≤ W − 0,2 m`. Trong các `l_d` đó, `l_d` lớn nhất có thời gian TB nhỏ nhất: ở cùng W và `v_ref` 0,6 m/s, nó cắt góc nên quãng đi ngắn hơn, và ít bị kẹp `ω` (giảm `v`) ở góc. Vì vậy `choose` luôn chọn `l_d` lớn nhất còn 5/5, đúng ngay sát ranh giới. Ở W 1,6 m, cả `l_d` 1,2 m và 1,4 m đều 5/5 nhưng `l_d` 1,2 m được chọn vì nhanh hơn trên tuning. Hệ quả là `l_d` chọn chỉ cách ranh giới 0,1–0,2 m, nên khoảng hở nhỏ nhất trên eval chỉ 0,013–0,056 m (W 0,6–1,4 m).

## 4. Giới hạn

1. **Chỉ là mô phỏng numpy 2D**: unicycle lý tưởng 20 Hz, không trượt bánh, không động lực học, pose biết chính xác, va chạm kiểm bằng hàm khoảng cách. Robot thật có sai số định vị cỡ vài cm. Ở TN A, cặp được chọn có khoảng hở nhỏ nhất trên eval chỉ 0,039 m, nên chỉ cần sai số định vị cỡ đó là kết luận "5/5 không va chạm" không còn đúng.
2. **Chỉ một tốc độ 0,6 m/s** cho cả TN A và TN B. Thí nghiệm thêm ở 0,8 m/s (mục 3) đã làm W 0,6 m, `l_d` 0,2 m tụt từ 5/5 xuống 1/5, nên cặp được chọn và ranh giới không chuyển sang tốc độ khác được.
3. **Ít mẫu và một nguồn va chạm chiếm ưu thế**: TN A có 5 phòng mỗi ô, và 8/11 lượt va chạm đến từ một phòng duy nhất có hướng xuất phát ngược đường. Thứ tự "`l_d` 0,6 m tệ hơn hay bằng 1,0 m" chỉ chênh 1 lượt trên 20 nên không có ý nghĩa thống kê. Phòng ngẫu nhiên khác (hoặc hướng xuất phát khác) có thể đổi thứ tự planner ở `l_d` 0,6–1,0 m. Thời gian lập kế hoạch là thời gian đồng hồ trên một máy, không được `verify --rerun` kiểm.

Thảo luận diffusion planner: planner học từ dữ liệu vẫn chỉ đưa ra một chuỗi waypoint để pure pursuit bám, nên cơ chế của TN A và TN B **không đổi**. Va chạm ở TN B được quyết định hoàn toàn bởi `cte_max(l_d)` của controller so với biên `W/2 − 0,2`. Va chạm ở TN A đến từ pha xuất phát và cắt góc của controller. Một diffusion planner sinh đường mượt và xa vật cản hơn đường A* sẽ nới biên (giống làm mượt, hoặc giống bám tâm hành lang thay vì bám A*), nhưng nếu nó sinh đường sát vật cản như A* (biên 0,05 m) thì ranh giới sẽ giống trường hợp `--astar`. Trước khi gửi cho robot, tôi sẽ kiểm đường do diffusion sinh bằng các phép kiểm đã có: `grid_segment_free` trên lưới làm phồng, độ cong `path_curvature`, và khoảng hở dọc đường. Sau đó cộng thêm `cte_max(l_d)` đo được của controller vào yêu cầu khoảng hở.

## 5. Bonus

- **Bản đồ tự dựng + lập lại kế hoạch** (`noise`, 5 seed tuning, `l_d` 0,6 m, `v_ref` 0,6 m/s, LiDAR 180 tia, lập lại kế hoạch mỗi 1 s): tới đích **4/5** ở cả 4 mức nhiễu 0 / 0,02 / 0,05 / 0,1 m, va chạm 1/5 ở mỗi mức. Thời gian TB 11,5 / 11,6 / 11,6 / 12,1 s. So với TN A ở cùng `l_d` 0,6 m và `v_ref` 0,6 m/s với bản đồ biết trước: A* thô 4/5, A* + làm mượt 3/5. Robot không có bản đồ vẫn đạt bằng A* có bản đồ. Lượt hỏng là cùng phòng đã hỏng ở TN A. Nhiễu tăng làm số ô bị đánh dấu tăng mạnh (phòng …3805: `map_hits` 514 → 632 → 802 → 1041 ô ở 4 mức nhiễu), nhưng làm phồng 0,25 m nuốt được nhiễu 0,1 m. Nhiễu chỉ làm chậm một lượt (phòng …3805: 10,3 s → 12,3 s ở nhiễu 0,1 m, 12 lần lập kế hoạch thay vì 11, khoảng hở nhỏ nhất còn 0,009 m).
- **Phân tích một lượt hỏng:** seed tuning 15557269506663921550, nhiễu 0 m, `status = collision` lúc 1,75 s, khoảng hở nhỏ nhất −0,010 m, `n_replans = 2`, `map_hits = 120`. Ở cả 4 mức nhiễu lượt này đều hỏng gần như giống nhau (chạm lúc 1,70–1,80 s, khoảng hở −0,003 đến −0,016 m), nên nguyên nhân không phải bản đồ nhiễu. Giả thuyết, khớp số đo của TN A ở cùng phòng: robot xuất phát quay hướng 2,83 rad, đường đi về phía đông nam, nên robot xoay tại chỗ 0,75 s (`v = 0`, `ω` tăng lên 2 rad/s), rồi chạy cung bán kính khoảng `l_d/2 = 0,3 m` về phía vật cản. Khoảng hở giảm 0,425 m (lúc 0,75 s) → 0,383 → 0,25 → 0,11 → −0,010 m (lúc 1,75 s), lấy mẫu quỹ đạo mỗi 0,25 s. Cùng phòng này, TN A với bản đồ biết trước cũng va chạm ở `l_d` 0,6 m cho mọi planner (1,75–1,8 s), còn ở `l_d` 0,3 m thì tới đích. Cách sửa (chưa làm, vì `noise` cố định `l_d` 0,6 m): xoay tại chỗ tới khi `|α|` nhỏ hơn khoảng 30° thay vì 90°, hoặc giảm `l_d` trong pha xuất phát.
- **Ranh giới với đường A*** (`phase --astar`, cùng 5 seed tuning, `v_ref` 0,6 m/s; số lượt tới đích / 5, `l_d` 0,2 → 1,4 m):

  | `W` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 |
  |---|---|---|---|---|---|---|---|
  | 0,6 | 5 | 1 | 0 | 0 | 0 | 0 | 0 |
  | 0,8 | 5 | 4 | 0 | 0 | 0 | 0 | 0 |
  | 1,0 | 5 | 3 | 0 | 0 | 0 | 0 | 0 |
  | 1,2 | 5 | 4 | 0 | 0 | 0 | 0 | 0 |
  | 1,4 | 5 | 4 | 0 | 0 | 0 | 0 | 0 |
  | 1,6 | 5 | 5 | 2 | 1 | 1 | 0 | 0 |

  So với bám tâm hành lang ở cùng `v_ref` 0,6 m/s: ranh giới dịch hẳn sang trái và gần như **không phụ thuộc W**. `l_d` 0,2 m luôn 5/5, `l_d` 0,4 m còn 1–5/5, từ 0,6 m trở lên 0/5 với mọi W ≤ 1,4 m. Ví dụ ở W 1,2 m: bám tâm qua tới `l_d` 1,0 m (5/5), bám A* chỉ qua ở `l_d` 0,2 m (5/5). Cơ chế: đường A* là đường ngắn nhất trên lưới làm phồng nên ôm sát góc trong, cách tường đúng khoảng 0,25 m bất kể W. Biên cho cắt góc vì vậy là 0,25 − 0,2 = 0,05 m cố định, thay vì `W/2 − 0,2`. `cte_max` ở W 1,6 m đã là 0,03–0,08 m ở `l_d` 0,2 m và 0,07–0,13 m ở `l_d` 0,4 m, nên `l_d` 0,4 m nằm ngay trên biên 0,05 m. Riêng W 1,6 m còn qua được vài lượt ở `l_d` 0,6–1,0 m, vì ở hành lang rộng A* có thêm đoạn thẳng chéo, không ôm tường suốt.
- **Trình bày:** `src/robot/figures/phase_heatmap.png` (heatmap tới đích theo `W × l_d`, bám tâm và bám A*, có đường `l_d = W − 0,2 m`) và `src/robot/figures/matrix_ld.png` (tới đích và CTE rms trung vị theo `l_d` cho 4 planner). Cả hai vẽ từ `results/*.csv` bằng `src/robot/figures/plot.py`, có nhãn trục, đơn vị và chú thích. Thêm hình quỹ đạo, vẽ bằng `src/robot/extras/show_run.py` (chạy lại `navigate` trên seed tuning, tự kiểm `status`, thời gian, `cte_max` và khoảng hở khớp `matrix.csv` / `phase.csv`, không ghi file kết quả):
  - `src/robot/figures/run_start.png` và `run_start.gif`: phòng …1550, A* + làm mượt, `v_ref` 0,6 m/s. Hình cho thấy cơ chế va chạm lúc xuất phát ở mục 2: với `l_d` 0,6 m robot xoay tại chỗ rồi chạy cung vào vùng làm phồng của hộp, va chạm lúc 1,75 s (`cte_max` 0,233 m); với `l_d` 0,3 m cung nhỏ hơn và robot tới đích lúc 12,05 s.
  - `src/robot/figures/run_corridor.png`: hành lang …7458, W 1,2 m, bám tâm, `v_ref` 0,6 m/s. Với `l_d` 0,4 m robot tới đích lúc 19,45 s (`cte_max` 0,086 m); với `l_d` 1,2 m robot cắt góc và chạm tường trong lúc 5,20 s (`cte_max` 0,420 m > W/2 − 0,2 = 0,4 m), đúng quy tắc ở mục 3.

## Ghi nhận hỗ trợ

Có dùng AI (Claude Code và Codex CLI):

- Codex viết bản đầu của các khối TODO 1–7 và bonus trong `solution.py` (cả hai nhánh). Tôi đã đọc lại, kiểm từng TODO với test và tự giải thích được mọi dòng trong `solution.py` (RRT* chọn cha / nối lại, pure pursuit, A* không cắt góc, vòng kín, `navigate_replan`, controller AV đổi làn bằng đa thức bậc 5 và bám kiểu Stanley…).
- Claude điều phối và review code, soạn dự đoán (ghi bằng `predict` trước khi chạy), chạy thí nghiệm theo đúng thứ tự trong `runs.csv`, viết `figures/plot.py`, `extras/phase_vref.py` và soạn nháp báo cáo. Mọi số trong báo cáo được đối chiếu với `results.json` và `results/*.csv`.
- Tôi đọc lại và chịu trách nhiệm toàn bộ nội dung bài nộp.
- Tài liệu: README, RUBRIC, RULES của lab và READING.md (Coulter 1992, Karaman & Frazzoli 2011).

# Nhánh phụ: AV

Cùng fork, cùng MSSV 2A202603646. Số đo lấy từ `src/av/results.json` và `src/av/results/*.csv`. Mọi kết quả là mô phỏng AI20K-AV-SIM (tác giả anh Nguyễn Mậu Dũng, MIT); trễ actuator là phần bọc ngoài của lab (`av_lab/delay.py`, hàng đợi FIFO `n = round(τ/0,05)` bước), không phải tính năng của AV-SIM gốc. Thứ tự chạy theo `src/av/results/runs.csv`: `predict C`, `predict A`, `predict B` lúc 11:07 (trước khi có code TODO) → `park` → `sweep-delay` → `tune` → `eval`, mỗi lệnh 1 lần, cùng `solution_sha` 4305e32bf726. Không chạy `tier`, `--mpc`, `--safety` (bonus trong nhánh phụ không được tính).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | "Mình đoán cả 3 bãi đỗ có đường hợp lệ với độ cong lớn nhất ~0,33 1/m (cung fillet 3 m, dưới ngưỡng 0,40), nhưng chỉ khoảng 2/3 bãi thành công trọn vẹn. Cơ chế: bán kính quay nhỏ nhất của xe ở delta_max 0,55 rad là L/tan(0,55) = 2,8/0,613 = 4,57 m, tức độ cong tối đa 0,22 1/m, nhỏ hơn 0,33 của cung 3 m, nên follower 1,5 m/s không quay kịp cung, bị văng ra ngoài 0,3-1 m (max_cte lớn); bãi nào cung bo sát xe đỗ thì có thể chạm, bãi rộng thì vẫn tới đích. Margin làm phồng lớn an toàn hơn nhưng có thể buộc lùi về margin mỏng hơn mới tìm được đường." | 2/3 bãi thành công (`parking.n_ok` = 2). Hai bãi tốt có độ cong lớn nhất 0,334 và 0,333 1/m, `max_cte` 0,341 m, tới đích, không va chạm. Bãi thứ ba (seed …7576) **không có đường hợp lệ** (`valid = false`). | **Đúng số 2/3, sai cơ chế**: bãi hỏng ở khâu lập kế hoạch chứ không phải khâu bám đường. Đúng phần "độ cong ~0,33 1/m" và "`max_cte` 0,3–1 m". | Ở bãi …7576, làm phồng 2 ô (`margin_cells + 1`) thì A* không có đường. Lùi về 1 ô thì có đường 32 ô nhưng góc thô có độ cong 0,749 1/m, và mọi phương án cắt tắt + bo cung mà `plan_parking` thử đều không qua đồng thời kiểm độ cong ≤ 0,40 1/m và kiểm footprint lệch ±0,3 m, nên hàm trả `None`. Đây đúng là vế cuối của dự đoán (margin mỏng mới có đường), nhưng margin mỏng lại không đủ chỗ bo góc. |
| A | "Mình đoán Stanley hỏng trước: ở 30 m/s khi trễ 0,2 s (và 0,3 s), ở 23 m/s khi trễ 0,2-0,3 s, ở 15 m/s chỉ có thể hỏng ở 0,3 s; pure pursuit hoàn thành cả 12 ô, CTE rms chỉ tăng dần theo trễ. Cơ chế: Stanley đo sai số ở trục trước, không có nhìn trước; số hạng sai số hướng cho e_psi' = -(v/L) e_psi(t - tau), hệ trễ này mất ổn định khi (v/L) tau > pi/2, tức v tau > 1,57 L = 4,4 m. v tau = 30 x 0,2 = 6 m, 23 x 0,2 = 4,6 m, 15 x 0,3 = 4,5 m đều vượt 4,4 m nên dao động lớn dần (bị kẹp ở góc lái tối đa, xe ra khỏi làn). Pure pursuit nhìn trước l_d = max(4, 0,5 v) = 7,5 / 11,5 / 15 m, nên v tau / l_d = 2 tau <= 0,6 ở mọi tốc độ; tuyến tính hoá cho psi' = -(2v/l_d) psi = -4 psi, 4 x 0,3 = 1,2 < pi/2 nên vẫn ổn định. So độ êm bằng jerk_max_settled vì jerk_max cả lượt bị bước nhảy lúc hàng đợi trễ đầy." | Stanley: hoàn thành ở 0 và 0,1 s mọi tốc độ; `off_road` ở 23 và 30 m/s từ 0,2 s, ở 15 m/s chỉ ở 0,3 s. Pure pursuit: hoàn thành ở 0–0,2 s mọi tốc độ, nhưng `off_road` ở **0,3 s cả ba tốc độ**. 16/24 lượt hoàn thành. | **Stanley đúng hoàn toàn** (đúng từng ô hỏng). **Pure pursuit sai**: tôi đoán 12/12, đo được 9/12. | Phân tích ổn định của tôi cho pure pursuit bỏ sót số hạng sai số ngang (mục 2): khi tính cả số hạng này, biên trễ là 0,26 s, không phụ thuộc tốc độ. Vì vậy 0,2 s qua còn 0,3 s hỏng ở cả 15, 23 và 30 m/s. |
| B | "Mình đoán tham số chọn ở trễ 0,1 s (k_lat x k_soft, ít hỏng rồi CTE rms trung vị nhỏ) sẽ hoàn thành 4/4 seed eval ở trễ 0 và 0,1 s với CTE rms dưới 0,3 m, nhưng ở trễ 0,2 s CTE rms tăng vài lần và ở 0,3 s có seed không hoàn thành hoặc va chạm khi đổi làn. Cơ chế: controller bám d bằng luật kiểu Stanley ở trục trước, không nhìn trước, nên giới hạn ổn định giống TN A: v tau phải nhỏ hơn khoảng 1,57 L = 4,4 m; ở 23 m/s, tau 0,2 s cho v tau = 4,6 m và tau 0,3 s cho 6,9 m, vượt ngưỡng nên dao động ngang lớn dần, nhất là lúc đổi làn bằng đa thức bậc 5. Tham số tốt ở 0,1 s (k_lat cao để bám chặt) không còn tốt ở 0,2 s, vì gain cao làm vòng có trễ kém ổn định hơn." | Chọn `k_lat` 0,8, `k_soft` 4,0. Eval ở 23 m/s: trễ 0 và 0,1 s hoàn thành 4/4, CTE rms trung vị 0,257 và 0,256 m. Trễ 0,2 s: **0/4**, CTE rms 0,922 m. Trễ 0,3 s: 0/4, CTE rms 1,053 m, tất cả `off_road`, không va chạm. | **Đúng hướng, sai mức độ và sai tham số**. Đúng: 4/4 với CTE < 0,3 m ở 0 và 0,1 s, mất ổn định từ 0,2 s. Sai: ở 0,2 s không chỉ "CTE tăng vài lần" mà 0/4 lượt hoàn thành, và tham số chọn có `k_lat` **thấp nhất** chứ không cao. | `v·τ` = 22,3 × 0,2 = 4,5 m > 4,4 m (tốc độ TB 22,3 m/s), nên ở 0,2 s vòng lái đã qua ngưỡng ngay ở đoạn đầu đường, trước cả khi gặp xe khác. Cả 4 seed hỏng ở cùng tiến độ 16,5 % với cùng số đo, vì không có xe thì đường ở mọi seed giống nhau. `k_lat` gần như không ảnh hưởng (mục 3). |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở 2,8 m: R = L / tan δ = 2,8 / tan(0,55) = 2,8 / 0,6131 = **4,57 m**, tức độ cong **0,219 1/m**.
- So với bán kính fillet 3 m của `plan_parking` (độ cong 0,333 1/m) và giới hạn độ cong 0,40 1/m của bãi đỗ: đường đạt ngưỡng 0,40 của `check_path`, nhưng cung 3 m cong hơn khả năng của xe (0,333 > 0,219 1/m). Vì vậy follower 1,5 m/s không bám đúng cung: `max_cte` 0,341 m ở cả hai bãi tốt. Hai bãi đó vẫn tới đích vì phần lệch 0,34 m nằm trong biên làm phồng.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| 8149014337321270717 | có | 0,334 | 38,46 | có (25,65 s, `max_cte` 0,341 m, không va chạm) |
| 9134336418823874162 | có | 0,333 | 35,26 | có (23,55 s, `max_cte` 0,342 m, không va chạm) |
| 4648306517595997576 | không (không tìm được đường) | không có số đo | không có số đo | không |

Nhận xét: 2/3 bãi thành công. Độ cong lớn nhất của hai bãi tốt là 0,333–0,334 1/m, đúng bằng 1/3 m của cung fillet. Bãi hỏng do không gian quá hẹp: làm phồng 2 ô thì không có đường, làm phồng 1 ô thì có đường nhưng không bo được góc 0,749 1/m xuống dưới 0,40 1/m mà vẫn giữ footprint lệch ±0,3 m không chạm xe đỗ.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên (`delay_sweep.csv`). `off_road` là xe ra khỏi đường; CTE của lượt đó chỉ tính tới lúc hỏng.

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,015 | ok / 0,015 | ok / 0,015 | off_road / 0,378 |
| pure pursuit | 23 | ok / 0,023 | ok / 0,023 | ok / 0,023 | off_road / 0,443 |
| pure pursuit | 30 | ok / 0,029 | ok / 0,027 | ok / 0,027 | off_road / 0,518 |
| Stanley | 15 | ok / 0,056 | ok / 0,056 | ok / 0,056 | off_road / 0,387 |
| Stanley | 23 | ok / 0,080 | ok / 0,080 | off_road / 0,327 | off_road / 0,325 |
| Stanley | 30 | ok / 0,095 | ok / 0,095 | off_road / 0,360 | off_road / 0,350 |

- **Luật hỏng trước:** Stanley, ở 23 m/s và 30 m/s khi trễ 0,2 s (`completed` = false, `off_road`), trong khi pure pursuit ở cùng tốc độ và trễ vẫn hoàn thành với CTE rms 0,023 và 0,027 m. Ở trễ 0,3 s cả hai luật đều hỏng ở mọi tốc độ. Khi cả hai cùng hoàn thành, pure pursuit có CTE rms nhỏ hơn Stanley 3–4 lần ở mọi tốc độ (ví dụ 23 m/s, trễ 0,1 s: 0,023 so với 0,080 m).
- **Cơ chế.** Quãng xe đi trong thời gian trễ: `v·τ` = 23 × 0,2 = **4,6 m**, 30 × 0,2 = **6,0 m**, 15 × 0,3 = **4,5 m**, 15 × 0,2 = 3,0 m.
  - **Stanley** đo sai số ở trục trước, cách tâm xe L/2 = 1,4 m, nên không có nhìn trước. Số hạng sai số hướng có hệ số 1, nên `ψ' = −(v/L) ψ(t − τ)`. Hệ này ổn định khi `(v/L) τ < π/2`, tức `v·τ < (π/2)·2,8 = 4,4 m`. Ở 23 m/s và 0,2 s, `v·τ` = 4,6 m > 4,4 m, hỏng. Ở 30 m/s và 0,2 s, 6,0 m > 4,4 m, hỏng. Ở 15 m/s và 0,2 s, 3,0 m < 4,4 m, qua. Ở 15 m/s và 0,3 s, 4,5 m vừa vượt, hỏng. Cả 6 ô Stanley khớp ngưỡng này.
  - **Pure pursuit** nhìn trước `l_d = max(4, 0,5 v)` = 7,5 / 11,5 / 15 m. Tỉ số `v·τ / l_d = 2τ` = 0,2 / 0,4 / 0,6 không phụ thuộc tốc độ. Tuyến tính hoá `δ ≈ 2L(−e − l_d ψ)/l_d²` với `e' = vψ` và `ψ' = (v/L) δ`, rồi thay `l_d = 0,5 v`, được `e'' + 4 e'(t − τ) + 8 e(t − τ) = 0`. Hệ số không còn v nên ngưỡng trễ giống nhau ở mọi tốc độ. Vòng hở `(4s + 8)/s²` cắt biên độ 1 ở ω ≈ 4,39 rad/s, có biên pha 180° − 114,4° = 65,6° = 1,145 rad, nên biên trễ là 1,145 / 4,39 ≈ **0,26 s**. Do đó 0,2 s qua, 0,3 s hỏng ở cả 15, 23 và 30 m/s, khớp bảng. Trong dự đoán tôi chỉ giữ số hạng `−4ψ` (biên π/2 / 4 = 0,39 s), nên mới đoán sai là pure pursuit qua cả 0,3 s.
- **Hình:** `src/av/figures/delay_stanley_vs_pp.png` (vẽ bằng `src/av/extras/show_delay.py`, chạy lại đúng hai lượt 23 m/s, trễ 0,2 s và tự kiểm khớp `delay_sweep.csv`) vẽ độ lệch ngang so với tâm làn và góc lái theo thời gian. Đọc từ hình: pure pursuit gần như phẳng suốt 43,5 s, còn Stanley bắt đầu dao động khi vào đoạn cong (khoảng giây 15), biên độ góc lái và độ lệch lớn dần qua mỗi chu kỳ, rồi `off_road` lúc 20,80 s. Đây đúng là dạng mất ổn định của hệ có trễ, không phải sai số tĩnh. Script cũng xuất được trình xem AV-SIM dạng HTML khi có bundle `av-sim.embed.js` (không kèm trong repo nên HTML không được commit).
- **Độ êm:** so bằng `jerk_max_settled`, không bằng `jerk_max`. Khi có trễ, `n` bước đầu xe chạy không lái (hàng đợi còn rỗng), rồi lệnh đầu tiên tới như một bước nhảy, làm `jerk_max` cả lượt lên khoảng 36–40 m/s³ với mọi luật. Ở 23 m/s, trễ 0–0,2 s, pure pursuit có `jerk_max_settled` 1,1 / 1,2 / 1,3 m/s³. Ở cùng tốc độ, Stanley có 1,2 / 1,3 m/s³ ở 0 / 0,1 s rồi lên 446,5 m/s³ ở 0,2 s, khi đã dao động.

## 3. Controller cao tốc (TN B)

Không chạy lại `tune` hay `eval`: mỗi lệnh 1 lần, `eval` chạy sau `tune` với đúng tham số đã chọn.

- Tham số chọn trên seed tuning ở trễ 0,1 s: `k_lat` = **0,8**, `k_soft` = **4,0**. Lý do (theo `tune.csv`): cả 9 ô đều hoàn thành 4/4 ở trễ 0,1 s, nên `tune` xếp theo CTE rms trung vị. `k_lat` 0,8 cho 0,256 m, còn `k_lat` 1,5 và 2,5 cho 0,257 m. Các ô `k_soft` chênh nhau dưới 0,001 m, và ô (0,8; 4,0) có CTE nhỏ nhất. Chênh lệch nhỏ vì số hạng sai số ngang là `atan(k_lat·e/(v + k_soft))`: ở v khoảng 23 m/s, mẫu số khoảng 24–27 nên số hạng này nhỏ hơn nhiều so với số hạng sai số hướng và feed-forward độ cong.
- Seed eval ở trễ 0, `v_set` 23 m/s (trung vị 4 seed, `eval.quality`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | đạt |
| CTE rms (m) | 0,257 | ≤ 0,30 | đạt |
| `jerk_max_settled` (m/s³) | 6,00 | ≤ 8 | đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1,654 | ≤ 3,0 | đạt |
| Thời gian hoàn thành (s) | 44,95 | | |

  CTE của AV-SIM đo tới **tâm làn gần nhất**, nên trong lúc đổi làn CTE lên tới khoảng ±1,75 m (nửa làn). CTE rms 0,257 m vì thế chủ yếu đến từ các lần đổi làn, không phải từ sai số khi giữ làn (Stanley giữ làn ở 23 m/s, trễ 0 có 0,080 m). Khoảng cách nhỏ nhất tới xe khác là 1,50 m (trung vị).
- Ở trễ 0,1 s: 4/4 hoàn thành, tiến độ 100 %, CTE rms 0,256 m, gần như không đổi so với trễ 0. Ở trễ 0,2 s: **0/4**, cả 4 lượt `off_road` ở cùng tiến độ 16,5 % với cùng CTE rms 0,922 m và gia tốc ngang 110,54 m/s². Ở trễ 0,3 s: **0/4**, `off_road` ở tiến độ 7,9 %, CTE rms 1,053 m. Không lượt nào va chạm. Vì sao: luật bám của controller giống Stanley (số hạng sai số hướng hệ số 1, không nhìn trước), nên ngưỡng ổn định giống mục 2, `v·τ < 4,4 m`. Với tốc độ TB 22,3 m/s, trễ 0,1 s cho `v·τ` = 2,2 m (qua), 0,2 s cho 4,5 m và 0,3 s cho 6,7 m (vượt ngưỡng). Dao động lớn dần ngay đoạn đầu đường, trước khi gặp xe khác, nên cả 4 seed hỏng giống hệt nhau (không có xe thì đường của mọi seed như nhau). Tham số chọn ở 0,1 s không giúp được ở 0,2 s, vì tham số được quét (`k_lat`, `k_soft`) chỉ chỉnh số hạng sai số ngang, mà số hạng đó gần như không đổi gì ở 23 m/s; còn số hạng gây mất ổn định (sai số hướng) không có trong lưới quét.

## 4. Giới hạn

1. **Chỉ là mô phỏng**: AV-SIM với trễ là một hàng đợi FIFO bọc ngoài, cố định, không nhiễu, không có động lực học bánh xe hay trượt lốp. Ngưỡng `v·τ < 4,4 m` của Stanley là ngưỡng của mô hình xe đạp động học tuyến tính hoá, không suy ra cho xe thật.
2. **Một seed đường cho TN A**: `sweep-delay` chạy 24 lượt trên một đường trống duy nhất (seed tuning đầu), mỗi ô một lượt, nên ranh giới "0,2 s hỏng / 0,1 s qua" chỉ có độ phân giải 0,1 s. Biên trễ thật của pure pursuit (tính tay 0,26 s) và của Stanley ở 23 m/s (tính tay 0,19 s) chưa được đo trực tiếp. Muốn đo thì gọi `episode` ở 0,15 / 0,25 s trong một script riêng.
3. **TN B chỉ ở `v_set` 23 m/s, và lưới quét không chạm tới cơ chế hỏng**: 9 ô `k_lat × k_soft` chênh nhau dưới 0,001 m CTE, nên kết luận "tham số này tốt" thực chất chỉ nói rằng số hạng sai số ngang không quan trọng ở tốc độ này. Đỗ xe chỉ có 3 bãi.

Thảo luận diffusion planner: quỹ đạo do diffusion sinh ra vẫn phải được Stanley, pure pursuit hay controller của TN B bám theo, qua cùng hàng đợi trễ, nên kết quả TN A **không đổi**. Ngưỡng mất ổn định nằm ở vòng lái (`v·τ` so với 4,4 m cho Stanley, biên trễ 0,26 s cho pure pursuit với `l_d = 0,5 v`), không nằm ở planner. Planner chỉ có thể giúp gián tiếp, ví dụ sinh quỹ đạo ít đổi làn và ít cong hơn để giảm kích thích. Trước khi gửi quỹ đạo diffusion cho xe, tôi sẽ kiểm bằng các phép kiểm như với planner viết tay: độ cong ≤ 0,40 1/m (và ≤ 0,219 1/m nếu xe phải bám đúng), không va chạm (footprint), giới hạn gia tốc ngang và jerk.

## So sánh hai nhánh: CTE theo điều kiện chạy

Ở nhánh Robot, CTE tăng **liên tục, gần tỉ lệ** với khoảng nhìn trước, và hỏng là chuyện so độ lệch với chỗ trống. Ở `v_ref` 0,6 m/s, A* + làm mượt có CTE rms trung vị 0,031 / 0,081 / 0,148 m ở `l_d` 0,3 / 0,6 / 1,0 m (TN A). Trong hành lang, `cte_max` tăng từ 0,153 m (`l_d` 0,6 m) lên 0,374 m (`l_d` 1,0 m), và robot chỉ va chạm khi `cte_max > W/2 − 0,2` (TN B). Ở nhánh AV, CTE gần như **không đổi theo trễ** rồi **nhảy vọt** khi qua ngưỡng ổn định. Ở 23 m/s, pure pursuit có CTE rms 0,023 m ở cả trễ 0 / 0,1 / 0,2 s, rồi `off_road` với 0,443 m ở 0,3 s. Stanley có 0,080 m ở 0 và 0,1 s rồi `off_road` với 0,327 m ở 0,2 s. Hai nhánh cho thấy cùng một sự đánh đổi của khoảng nhìn trước. Ở Robot, nhìn xa hơn làm cắt góc nhiều hơn (CTE tăng). Ở AV, nhìn xa (`l_d = 0,5 v` của pure pursuit) là thứ giữ vòng lái ổn định dưới trễ (biên trễ 0,26 s, so với Stanley không nhìn trước hỏng khi `v·τ` > 4,4 m), dù phải trả bằng sai số khi vào cua. Đây là so sánh giữa hai mô phỏng khác nhau (robot vi sai 0,6 m/s và xe 15–30 m/s), không cùng thang đo.
