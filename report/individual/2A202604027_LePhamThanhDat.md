# Báo cáo Day 25 · Lập kế hoạch và điều khiển · Nhánh Robot

- Họ tên: Lê Phạm Thành Đạt
- MSSV: 2A202604027
- Repo: https://github.com/liliustwocout/K5-L3-Track4-DAY25-LePhamThanhDat-2A202604027-ROBOT

Lấy số đo từ `src/robot/results.json` và `src/robot/results/*.csv`. Mọi kết quả là mô phỏng numpy 2D của lab.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Mình đoán ở v_ref 0.6 m/s, cặp A* + làm mượt với l_d = 0.6 m sẽ có tỉ lệ tới đích cao nhất và thời gian trung bình nhỏ nhất vì đường làm mượt giảm các góc gấp 45/90 độ của A* thô (giảm độ cong cực đại), còn l_d = 0.3 m dễ dao động và l_d = 1.0 m dễ cắt góc sát vật cản gây va chạm. | Trên 5 seed tuning ở `v_ref = 0,6 m/s`, cặp thắng là `astar_smooth` với `l_d = 0,3 m` (tới đích 5/5, va chạm 0/5, thời gian TB 12,11 s). Ở `l_d = 0,6 m`, `astar_smooth` bị 1/5 va chạm (4/5 tới đích), còn `astar` bị 2/5 va chạm; ở `l_d = 1,0 m`, `astar` va chạm 3/5 và `astar_smooth` va chạm 2/5. | Đúng một phần (đúng planner thắng, sai `l_d`) | Làm mượt giúp giảm độ cong trung vị từ 14,04 1/m (`astar`) xuống 8,56 1/m (`astar_smooth`), rút ngắn đường và thắng về thời gian. Tuy nhiên do biên làm phồng chỉ dư `0,05 m` ngoài bán kính robot, ngay ở `l_d = 0,6 m` pure pursuit đã cắt góc đủ sâu để chạm vật cản (khoảng hở nhỏ nhất `-0,006 m`), nên `l_d = 0,3 m` giữ CTE rms thấp (0,021 m) mới đạt 5/5 an toàn. |
| B | Mình đoán ranh giới giữa tới đích và va chạm xấp xỉ l_d <= W - 0.4 m ở v_ref 0.6 m/s, vì với hành lang rộng W và bán kính robot 0.2 m, khoảng hở hai bên tâm chỉ là W/2 - 0.2 m nên khi l_d lớn, dây cung pure pursuit cắt vào góc trong của khúc cua zig-zag khiến robot chạm tường. | Trên lưới `W × l_d` ở `v_ref = 0,6 m/s`, ranh giới 5/5 tới đích dịch chuyển đều theo quan hệ xấp xỉ `l_d <= W - 0,2 m` (tại `W = 0,6 m` đạt 5/5 ở `l_d = 0,4 m` và tụt xuống 0/5 ở `l_d = 0,6 m`; tại `W = 1,2 m` đạt 5/5 ở `l_d = 1,0 m` và 1/5 ở `l_d = 1,2 m`). | Đúng xu hướng tuyến tính, bảo thủ hơn thực tế `0,2 m` | Đường đi của robot là cung tròn tiếp tuyến chứ không phải dây cung thẳng nối từ vị trí hiện tại tới điểm nhìn trước, nên độ lệch vào góc trong nhỏ hơn phân nửa bề rộng khả dụng so với ước lượng dây cung đơn giản, giúp robot bám được thêm khoảng `0,2 m` look-ahead trước khi chạm tường. |

## 1. Tay máy và lưới chiếm chỗ

- `arm`: `117/200` điểm với tới được, sai số FK lớn nhất `3.78e-16 m` (`3,775e-16 m`). Số điểm kỳ vọng theo vành khuyên `|l1 − l2| ≤ r ≤ l1 + l2` (`0,1 m ≤ r ≤ 0,7 m`): `117`.
- Điểm `(0,5; 0,2)` với `l1 = 0,4 m`, `l2 = 0,3 m`: có `r = sqrt(0,5^2 + 0,2^2) = sqrt(0,29) ≈ 0,5385 m`, nằm trong `[0,1; 0,7] m` nên có **2 nghiệm IK** (`elbow_up` và `elbow_down` đối xứng qua đường nối gốc–đích):
  - Từ luật cos: `cos(q2) = (0,29 - 0,4^2 - 0,3^2) / (2 × 0,4 × 0,3) = 0,04 / 0,24 = 1/6` → `|q2| = arccos(1/6) ≈ 1,4033 rad` (`80,41°`).
  - Nghiệm `elbow_up` (`q2 <= 0`): `(q1, q2) = (0,962; -1,403) rad`.
  - Nghiệm `elbow_down` (`q2 >= 0`): `(q1, q2) = (-0,201; +1,403) rad`.
- Một vật cản điểm sau khi làm phồng `radius = 0,25 m` (`ROBOT_RADIUS = 0,20 m` cộng biên `0,05 m`) trên lưới `res = 0,05 m` có bán kính theo ô `R = 0,25 / 0,05 = 5` ô. Các ô `(di, dj)` thỏa `di^2 + dj^2 <= 25` gồm: hàng `di = 0` có `11` ô (`|dj| <= 5`); `di = ±1, ±2, ±3` mỗi mức `9` ô (`|dj| <= 4`); `di = ±4` có `7` ô (`|dj| <= 3`); `di = ±5` có `1` ô (`dj = 0`). Tổng cộng: `11 + 2 × (9 + 9 + 9 + 7 + 1) = 81` ô (khớp kết quả đo từ `inflate_grid`). Việc làm phồng thêm tối thiểu bán kính robot cho phép planner coi robot như một điểm trong không gian cấu hình mà quỹ đạo điểm đó vẫn bảo đảm thân robot tròn không chạm vật cản.

## 2. Planner × controller (TN A)

Seed tuning, `v_ref = 0,6 m/s`. Mỗi ô: tới đích / va chạm (trên 5), thời gian TB của lượt tới đích (s).

| Planner | `l_d` = 0,3 m | `l_d` = 0,6 m | `l_d` = 1,0 m | Lập kế hoạch (ms, trung vị) | Độ cong lớn nhất (1/m, trung vị) |
|---|---|---|---|---|---|
| A* | 5/5 / 0/5, 12,53 s | 3/5 / 2/5, 10,65 s | 2/5 / 3/5, 10,30 s | 30,8 | 14,04 |
| A* + làm mượt | 5/5 / 0/5, 12,11 s | 4/5 / 1/5, 11,39 s | 3/5 / 2/5, 11,93 s | 67,0 | 8,56 |
| RRT* | 5/5 / 0/5, 12,35 s | 5/5 / 0/5, 12,81 s | 5/5 / 0/5, 13,94 s | 1045,4 | 8,46 |
| RRT* + làm mượt | 5/5 / 0/5, 12,29 s | 5/5 / 0/5, 12,75 s | 4/5 / 1/5, 12,65 s | 1016,8 | 11,01 |

- Cặp được chọn trên seed tuning (ở `v_ref = 0,6 m/s` theo metric số lần tới đích cao nhất rồi thời gian TB nhỏ nhất): **`astar_smooth` với `l_d = 0,3 m`**. Trên 5 seed eval ở `v_ref = 0,6 m/s, l_d = 0,3 m`: tới đích `5/5`, thời gian TB `11.21 s`, CTE rms trung vị `0.037 m` (`0,0374 m`), khoảng hở nhỏ nhất `0.054 m` (`0,0538 m`).
- Thời gian lập kế hoạch: ở `v_ref = 0,6 m/s`, `astar` mất trung vị `30,8 ms` (`astar_smooth` mất `67,0 ms` do thêm bước cắt tắt ngẫu nhiên) với trung vị `n_expanded = 1574` ô trên lưới `0,05 m`, nhanh hơn khoảng 15–34 lần so với `rrtstar` (`1045,4 ms`) và `rrtstar_smooth` (`1016,8 ms`) với trung vị `n_nodes = 952` nút trong `1500` vòng lặp có chọn cha và nối lại liên tục.
- Cơ chế của các lượt va chạm: ở `v_ref = 0,6 m/s`, bản đồ lập kế hoạch chỉ làm phồng thêm biên an toàn `0,05 m` ngoài bán kính robot `0,20 m` (`INFLATE = 0,25 m`). Khi tăng `l_d` từ `0,3 m` lên `0,6 m` rồi `1,0 m`, pure pursuit nhắm điểm xa hơn nên cắt qua góc rẽ nhiều hơn, làm `CTE rms` trung vị của `astar` tăng từ `0,026 m` lên `0,055 m` và `0,107 m` (và của `astar_smooth` tăng từ `0,021 m` lên `0,048 m` và `0,099 m`). Khi độ lệch cắt góc vượt quá biên dự phòng `0,05 m` tại các khúc cua sát góc vật cản (cộng thêm sai số rời rạc ô `0,05 m`), khoảng hở tụt xuống âm (`min_clearance = -0,003 m` ở `astar, l_d = 0,6 m`; `-0,011 m` ở `astar, l_d = 1,0 m`; `-0,006 m` ở `astar_smooth, l_d = 0,6 m`) gây va chạm. Ngược lại, `rrtstar` giữ đường thoáng hơn ở giữa khoảng trống (`min_clearance = 0,075 m` ở `l_d = 0,3 m`) nên đạt `5/5` ở mọi `l_d`, nhưng có thời gian chạy chậm hơn (`12,35–13,94 s` so với `12,11 s` của `astar_smooth, l_d = 0,3 m`).

## 3. Câu hỏi mở: khoảng nhìn trước × bề rộng hành lang (TN B)

Seed tuning, đường tham chiếu = tâm hành lang, `v_ref = 0,6 m/s`. Mỗi ô: số lượt tới đích trên 5.

| `W` (m) \ `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn | Eval |
|---|---|---|---|---|---|---|---|---|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 m | 5/5 (`19,56 s`) |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 m | 5/5 (`19,46 s`) |
| 1,0 | 5 | 5 | 5 | 5 | 0 | 0 | 0 | 0,8 m | 5/5 (`19,40 s`) |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 1 | 0 | 1,0 m | 5/5 (`19,32 s`) |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 4 | 1,2 m | 5/5 (`19,33 s`) |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 m | 5/5 (`19,33 s`) |

- Quan hệ gần đúng của ranh giới: ở `v_ref = 0,6 m/s` trên đường tâm hành lang, vùng đạt `5/5` tới đích thỏa xấp xỉ **`l_d ≲ W − 0,2 m`** (cụ thể: tại `W = 0,6 m`, `l_d = 0,4 m` đạt `5/5` còn `0,6 m` tụt về `0/5`; tại `W = 0,8 m`, `l_d = 0,6 m` đạt `5/5` còn `0,8 m` là `0/5`; tại `W = 1,0 m`, `l_d = 0,8 m` đạt `5/5` còn `1,0 m` là `0/5`; tại `W = 1,2 m`, `l_d = 1,0 m` đạt `5/5` còn `1,2 m` chỉ còn `1/5`; tại `W = 1,4 m`, `l_d = 1,2 m` đạt `5/5` còn `1,4 m` giảm xuống `4/5`).
- Giải thích hình học: tâm robot bám dọc đường tâm có khoảng hở hai bên tới tường là `c_0 = W / 2 − R = W / 2 − 0,2 m`. Ở một khúc cua hành lang góc `θ` (gần `90°`), khi robot cách đỉnh góc khoảng `l_d / √2` (còn điểm nhìn trước đã đi qua đỉnh góc trên nhánh kế tiếp), cung tròn pure pursuit có bán kính quay `R_turn = l_d / (2 sin α)` đi vào phía góc trong, với độ lệch cực đại khỏi đỉnh góc xấp xỉ `δ_cut ≈ (1 − 1/√2) · l_d · c_factor` hay tỷ lệ tuyến tính với `l_d` (với góc `90°`, một cung tròn nội tiếp hai cạnh góc vuông bán kính `r_c ≈ l_d / √2` lấn vào góc trong một đoạn `d_in = (√2 − 1) · r_c ≈ 0,293 · l_d` theo phân giác, hoặc tính gần đúng qua khoảng cách từ dây cung nối hai điểm cách đỉnh góc `l_d / 2` tới đỉnh là `l_d / (2√2) ≈ 0,354 · l_d`). Đặt điều kiện không chạm tường `d_in < c_0 = W/2 − 0,2`: với `W = 0,8 m` thì `c_0 = 0,20 m`, nên ngưỡng lý thuyết nằm quanh `l_d ≈ 0,20 / 0,354 ≈ 0,57 m` — giải thích trực tiếp vì sao `l_d = 0,6 m` vừa qua (`min_clearance > 0`) còn `l_d = 0,8 m` (`d_in ≈ 0,28 m > 0,20 m`) va chạm `5/5` ở `W = 0,8 m`.
- Khi nào quan hệ này có thể sai, và kiểm thế nào: quan hệ `l_d ≲ W − 0,2 m` sẽ dịch xuống (nhỏ hơn) nếu (1) tăng tốc độ `v_ref` lên `0,8 m/s` khiến giới hạn gia tốc góc `A_W = 6 rad/s²` và `W_MAX = 2 rad/s` làm robot phản ứng chậm hơn ở cua, hoặc (2) góc cua gắt hơn (ví dụ `120°–150°` thay vì `60°–110°`), hoặc (3) đường tham chiếu bám sát tường như đường A* thay vì nằm ở tâm `W/2`. Cách kiểm: viết script gọi `robot_lab.experiments.phase_map(seeds, v_ref=0.8)` hoặc tạo `corridor_world(..., turn_deg=(120.0, 150.0))` và so sánh ngưỡng `l_d` đạt `5/5` với bảng ở `v_ref = 0,6 m/s`.
- `l_d` chọn tăng từ `0,4 m` (ở `W = 0,6 m`) lên `1,2 m` (ở `W = 1,4 m` và `1,6 m`). Lý do quy tắc `choose` (ưu tiên tỉ lệ tới đích trước, rồi thời gian TB nhỏ nhất) cho kết quả này là: trong vùng an toàn đạt `5/5`, tăng `l_d` giúp robot cắt nhẹ qua các khúc cua nên tổng quãng đường chạy ngắn hơn và ít phải quay gắt giảm tốc (`v` giảm khi `|ω| > W_MAX`), làm thời gian TB giảm từ `19,56 s` (`W = 0,6 m, l_d = 0,4 m`) xuống `19,32–19,33 s` (`W = 1,2–1,6 m`); tại `W = 1,6 m`, `l_d = 1,2 m` (thời gian tuning TB `18,57 s`) nhanh hơn `l_d = 1,4 m` (`18,74 s`) vì `l_d = 1,4 m` bắt đầu vào cua quá sớm/rộng hơn nhẹ nên `choose` giữ `l_d = 1,2 m`.

## 4. Giới hạn

1. Kết quả hoàn toàn từ mô phỏng numpy 2D (`world.py`) với robot tròn bán kính `0,2 m`, động học unicycle lý tưởng 20 Hz (`A_V = 1,5 m/s²`, `A_W = 6,0 rad/s²`), không có trượt bánh, nhiễu định vị pose hay động lực học ma sát; không suy trực tiếp ra robot thật.
2. Cả TN A và TN B chỉ khảo sát ở một tốc độ tham chiếu duy nhất `v_ref = 0,6 m/s` (nhỏ hơn `V_MAX = 0,8 m/s`), nên chưa đo được ảnh hưởng của bão hòa tốc độ góc/gia tốc ở tốc độ cao hơn.
3. Mỗi thí nghiệm chỉ đánh giá trên 5 seed tuning và 5 seed eval, với vật cản hình tròn/hộp tĩnh trong phòng `10 × 10 m` và hành lang zig-zag 4 khúc cua đều rộng cố định `W`, chưa bao gồm vật cản động hay hành lang thắt cổ chai.

Thảo luận diffusion planner: Ngay cả khi thay planner truyền thống bằng diffusion planner học từ dữ liệu, đầu ra của nó vẫn là một quỹ đạo/chuỗi waypoint cho controller (như pure pursuit) bám theo, nên ranh giới hình học `l_d ≲ W − 0,2 m` của controller trong TN B và sự đánh đổi cắt góc theo `l_d` ở TN A vẫn giữ nguyên bản chất; khác biệt chỉ là phân bố hình dạng và độ mượt của quỹ đạo sinh ra. Do diffusion planner không tự bảo đảm ràng buộc vật lý tuyệt đối như A*, trước khi gửi quỹ đạo cho bộ bám đường cần có bước kiểm tra hậu kiểm (kiểm va chạm theo lưới làm phồng/SDF, kiểm tra độ cong cực đại so với giới hạn quay `W_MAX / v` và tính khả thi động học).

## 5. Bonus

- **Bản đồ tự dựng + lập lại kế hoạch (`navigate_replan`, `l_d = 0,6 m, v_ref = 0,6 m/s`, 5 seed tuning):**
  - Nhiễu `0,00 m`: `3/5` tới đích (`2` va chạm), thời gian TB `10,65 s`, `min_clearance_min = -0,009 m`.
  - Nhiễu `0,02 m`: `3/5` tới đích (`2` va chạm), thời gian TB `10,65 s`, `min_clearance_min = -0,009 m`.
  - Nhiễu `0,05 m`: `3/5` tới đích (`1` va chạm, `1` `no_path`), thời gian TB `10,63 s`, `min_clearance_min = -0,010 m`.
  - Nhiễu `0,10 m`: `4/5` tới đích (`1` va chạm), thời gian TB `11,59 s`, `min_clearance_min = -0,007 m`.
  - So với TN A ở cùng `l_d = 0,6 m, v_ref = 0,6 m/s` (`astar` biết trước bản đồ đạt `3/5` tới đích, `t = 10,65 s`, `min_clearance_min = -0,003 m`): ở nhiễu thấp (`0–0,02 m`), `navigate_replan` đạt đúng tỉ lệ `3/5` và thời gian `10,65 s` như A* có bản đồ; khi nhiễu tăng lên `0,10 m`, sự tán xạ điểm LiDAR khiến lưới chiếm chỗ dày hơn (làm đường vòng rộng hơn khỏi góc hẹp), vô tình giúp `1` seed vượt qua khúc cua sát vật cản để đạt `4/5` (nhưng thời gian tăng lên `11,59 s`).
- **Phân tích lượt hỏng:**
  - Lượt `no_path`: `seed = 7753917950668196849`, `noise_std = 0,05 m`, `status = no_path`, `min_clearance = 0,015 m`, `n_replans = 16` (`map_hits = 1074`, `time = 15,0 s`). Giả thuyết nguyên nhân: vì lưới `hits` chỉ tích lũy cộng dồn (không xóa ô cũ theo ray-casting không gian trống), nhiễu LiDAR `0,05 m` cộng thêm tích lũy 16 lần quét làm các điểm trúng giả rải vào khoảng hở hẹp giữa hai vật cản và bị làm phồng `0,25 m` bịt kín lối đi, khiến A* báo `no_path`.
  - Lượt `collision`: `seed = 11826021981315420444`, `noise_std = 0,05 m`, `status = collision`, `min_clearance = -0,0099 m`, `n_replans = 5` (`time = 4,6 s`). Nguyên nhân: ở `l_d = 0,6 m`, pure pursuit cắt vào góc trong của đường A* khi đi vòng qua cạnh vật cản chỉ dư biên `0,05 m` (tương tự cơ chế va chạm ở TN A với `l_d = 0,6 m`).
- **Ranh giới với đường A* (`phase --astar`, `v_ref = 0,6 m/s`):** Khi thay đường tâm hành lang bằng đường A* trên lưới làm phồng `0,25 m`, vùng đạt `5/5` bị thu hẹp mạnh xuống chỉ còn `l_d = 0,2 m` trên mọi bề rộng `W = 0,6–1,6 m` (ở `l_d = 0,4 m` chỉ còn `2/5`–`4/5` cho phần lớn bề rộng, riêng `W = 0,8 m` đạt `5/5`, và từ `l_d >= 0,6 m` tụt về `0/5` ở mọi `W <= 1,4 m`). Nguyên nhân: A* tìm đường ngắn nhất nên ôm sát mép lưới làm phồng bên trong khúc cua (khoảng hở tới tường chỉ còn `~0,05 m` thay vì `W/2 - 0,20 m` như đường tâm), do đó bất kỳ độ cắt góc nhỏ nào khi `l_d >= 0,4–0,6 m` đều gây va chạm ngay.
- **Trình bày (biểu đồ):** Đã tạo script [plot.py](file:///g:/Project/VinUni/day25/src/robot/figures/plot.py) sinh 3 biểu đồ dưới `500 KB` từ `results/*.csv`: [phase_heatmap.png](file:///g:/Project/VinUni/day25/src/robot/figures/phase_heatmap.png) (125 KB), [matrix_summary.png](file:///g:/Project/VinUni/day25/src/robot/figures/matrix_summary.png) (76 KB), [noise_sweep.png](file:///g:/Project/VinUni/day25/src/robot/figures/noise_sweep.png) (82 KB).

## Ghi nhận hỗ trợ

Sử dụng trợ lý AI để hỗ trợ viết khung hàm cho các TODO/Bonus, chạy kiểm chứng thực nghiệm và tổng hợp số liệu báo cáo; toàn bộ thuật toán, công thức và số đo đã được kiểm tra lại bằng tay, `pytest` và `verify.py --rerun`.

---

# Nhánh phụ: AV

## 0. Dự đoán so với kết quả (AV)

| TN | Dự đoán (chép từ `src/av/results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| C | Mình đoán A* làm phồng kèm bỏ điểm thừa và bo góc bán kính 3 m sẽ tìm được đường hợp lệ cho cả 3 bãi đỗ với độ cong cực đại nhỏ hơn 0.40 1/m, vì lối đi rộng đủ cho cung tròn 3 m và lấy mẫu 0.25 m giúp bộ bám đường đi vào ô đích không va chạm. | Thành công **3/3** bãi đỗ (hợp lệ, tới đích, không va chạm), với độ cong lớn nhất lần lượt là `0,311`, `0,332` và `0,336 1/m` (đều `≤ 0,40 1/m`). | Đúng | Làm phồng bảo vệ thân xe ở lối đi và cung fillet bán kính `3 m` giữ độ cong dưới ngưỡng `0,333 1/m`, đủ êm cho mô hình xe đạp (`κ_max ≈ 0,219 1/m` ở tốc độ chậm) bám theo với `max_cte = 0,25–0,35 m`. |
| A | Mình đoán Stanley sẽ hỏng trước pure pursuit ở tốc độ 30 m/s và trễ 0.2-0.3 s theo metric completed và CTE rms, vì Stanley phản ứng theo sai số tại trục trước nên khi lệnh trễ tau, xe đã đi thêm quãng v*tau làm pha điều khiển lệch mạnh và dao động tăng dần, còn pure pursuit nhìn trước khoảng 0.5*v nên êm và ít dao động hơn. | Stanley hỏng trước (`off_road`) bắt đầu ở **`τ = 0,2 s`** tại cả `23 m/s` (`CTE rms = 0,324 m`) và `30 m/s` (`CTE rms = 0,360 m`), trong khi `pure_pursuit` vẫn hoàn thành ở `τ = 0,2 s` cho cả `15 / 23 / 30 m/s` (`CTE rms = 0,015–0,027 m`) và chỉ hỏng ở `τ = 0,3 s`. | Đúng | Khi có trễ `τ = 0,2 s`, ở `23–30 m/s` xe đi thêm `4,6–6,0 m` trong thời gian trễ; `pure_pursuit` dùng điểm nhìn trước `l_d = 11,5–15,0 m` (> `v·τ`) tạo hiệu ứng giảm chấn pha, còn Stanley đo sai số tức thời ngay trục trước (`+1,4 m`) nên độ trễ pha gây dao động phân kỳ vượt lề đường. |
| B | Mình đoán tham số (k_lat, k_soft) chọn trên seed tuning ở trễ 0.1 s sẽ có k_lat vừa hoặc nhỏ để tránh dao động, nên ở trễ 0 s sẽ hoàn thành 4/4 với CTE rms thấp, nhưng khi trễ tăng lên 0.2-0.3 s thì CTE rms và jerk_max_settled tăng mạnh hoặc mất ổn định do độ trễ pha tỷ lệ với tốc độ. | `tune` ở `τ = 0,1 s` chọn `k_lat = 2,5, k_soft = 1,0` (`4/4` hoàn thành, `CTE rms = 0,242 m`). Trên 4 seed eval: ở `τ = 0 s` và `0,1 s` đều hoàn thành `4/4` (`CTE rms = 0,243 m` và `0,242 m`, `jerk_max_settled = 6,07 m/s³`), nhưng ở `τ = 0,2 s` và `0,3 s` đều hỏng `0/4` (`off_road`, `CTE rms = 1,013 m` và `0,808 m`, `jerk_max_settled = 486,4` và `231,6 m/s³`). | Đúng xu hướng ổn định theo trễ, nhưng `tune` chọn `k_lat = 2,5` lớn hơn đoán | Ở `τ = 0,1 s`, `k_lat = 2,5` chưa mất ổn định nên thắng về `CTE rms` nhỏ nhất (`0,242 m` so với `0,258 m` ở `k_lat = 0,8`); nhưng độ lợi cao làm biên dự trữ pha nhỏ, nên khi trễ tăng lên `0,2–0,3 s`, vòng Stanley mất ổn định ngay lập tức. |

## 1. Động học và đỗ xe (TN C)

- Bán kính quay tính tay ở `δ_max = 0,55 rad`, trục cơ sở `L = 2,8 m`: `R = L / tan(δ_max) = 2,8 / tan(0,55) ≈ 4,567 m` (tức độ cong vật lý tối đa của xe là `κ_max = 1 / R ≈ 0,219 1/m`).
- So với bán kính fillet `3 m` của `plan_parking` (`κ = 1/3 ≈ 0,333 1/m`) và giới hạn độ cong `0,40 1/m` của `check_path`: cung bo `3 m` nhỏ hơn bán kính quay cực tiểu `4,567 m` của xe một chút, nhưng vì `follow` chạy ở tốc độ chậm `1,5 m/s` với pure pursuit (`l_d = 1,0 m`), bộ bám đường tự "nới" quỹ đạo mượt quanh cung `3 m` (`max_cte = 0,25–0,35 m`) nên xe vẫn vào ô đích mà không va chạm.

| Seed | Hợp lệ | Độ cong lớn nhất (1/m) | Độ dài (m) | Tới đích |
|---|---|---|---|---|
| 12318150185687666177 | True | 0,311 | 38,6 | True (`max_cte = 0,254 m`, `t = 25,95 s`) |
| 5311874109550873935 | True | 0,332 | 31,9 | True (`max_cte = 0,354 m`, `t = 21,40 s`) |
| 16549547198934009351 | True | 0,336 | 40,8 | True (`max_cte = 0,341 m`, `t = 27,15 s`) |

Nhận xét: Cả `3/3` seed đều hợp lệ, độ cong lớn nhất đều nằm dưới ngưỡng `0,40 1/m` (`0,311–0,336 1/m`) và `100%` tới đích không va chạm. Khi lối đi bị đóng ở mức làm phồng 2 ô (seed `16549547198934009351`), việc fallback về làm phồng 8 hướng 1 ô kèm điểm tiếp cận thẳng trước cửa ô đỗ (`3,5 m`) giúp giữ đường vào ô thẳng và độ cong `0,336 1/m`.

## 2. Trễ actuator (TN A)

Bảng `completed` / CTE rms (m), đường trống, seed tuning đầu tiên (`7753917950668196849`).

| Luật | Tốc độ (m/s) | τ = 0 s | τ = 0,1 s | τ = 0,2 s | τ = 0,3 s |
|---|---|---|---|---|---|
| pure pursuit | 15 | ok / 0,015 | ok / 0,015 | ok / 0,015 | off_road / 0,378 |
| pure pursuit | 23 | ok / 0,023 | ok / 0,023 | ok / 0,023 | off_road / 0,443 |
| pure pursuit | 30 | ok / 0,029 | ok / 0,027 | ok / 0,027 | off_road / 0,518 |
| Stanley | 15 | ok / 0,057 | ok / 0,057 | ok / 0,058 | off_road / 0,391 |
| Stanley | 23 | ok / 0,083 | ok / 0,083 | off_road / 0,324 | off_road / 0,326 |
| Stanley | 30 | ok / 0,098 | ok / 0,098 | off_road / 0,360 | off_road / 0,351 |

- Luật hỏng trước: **Stanley** hỏng (`off_road`) ở **`v_set = 23 m/s` và `30 m/s` tại `τ = 0,2 s`** (`CTE rms = 0,324 m` và `0,360 m`), trong khi `pure_pursuit` ở cùng điều kiện `23–30 m/s, τ = 0,2 s` vẫn hoàn thành (`CTE rms = 0,023 m` và `0,027 m`) và chỉ hỏng ở `τ = 0,3 s`.
- Cơ chế: Quãng xe đi trong thời gian trễ ở `v = 23 m/s, τ = 0,2 s` là `v·τ = 23 × 0,2 = 4,6 m` (và ở `30 m/s, τ = 0,2 s` là `6,0 m`). Khoảng nhìn trước của pure pursuit là `l_d = max(4, 0,5 v) = 11,5 m` (ở `23 m/s`) và `15,0 m` (ở `30 m/s`), lớn hơn `v·τ` ở `τ = 0,2 s` nên lệnh lái hướng tới trạng thái tương lai vẫn đủ ổn định; chỉ tới `τ = 0,3 s` (`v·τ = 4,5–9,0 m`) mới mất ổn định. Ngược lại, Stanley đo sai số tại **trục trước** (`+L/2 = 1,4 m` phía trước trọng tâm), gần như phản ứng tức thời theo sai số quá khứ nên trễ `0,2 s` làm trễ pha vượt ngưỡng ổn định ở tốc độ `≥ 23 m/s`.
- Độ êm: so bằng `jerk_max_settled` (bỏ 1 giây đầu), không bằng `jerk_max`, vì khi có trễ `τ > 0`, trong `n = round(τ/0,05)` bước đầu tiên hàng đợi `DelayLine` còn rỗng nên xe chạy thẳng không lái rồi đột ngột nhận lệnh đầu tiên như một hàm bước nhảy, khiến `jerk_max` toàn lượt vọt lên ~`36–40 m/s³` ở mọi luật bất kể độ êm thực tế sau khi ổn định.

## 3. Controller cao tốc (TN B)

- Tham số chọn trên seed tuning ở trễ `0,1 s`: `k_lat = 2,5`, `k_soft = 1,0`. Lý do (theo `results/tune.csv`): toàn bộ 9 cặp trên lưới `k_lat × k_soft` đều hoàn thành `4/4` ở `τ = 0,1 s`, nên quy tắc `_score` chọn cặp có `CTE rms` trung vị nhỏ nhất là `(2,5; 1,0)` với `0,242 m` (so với `0,245–0,247 m` ở `k_lat = 1,5` và `0,258–0,264 m` ở `k_lat = 0,8`).
- Seed eval ở trễ `0 s` (trung vị 4 seed, `v_set = 23 m/s`):

| Metric | Đo được | Ngưỡng | Đạt |
|---|---|---|---|
| Hoàn thành | 4/4 | 4/4 | Đạt |
| CTE rms (m) | 0,243 | ≤ 0,30 | Đạt |
| `jerk_max_settled` (m/s³) | 6,07 (`6,070`) | ≤ 8 | Đạt |
| Gia tốc ngang lớn nhất (m/s²) | 1,07 (`1,067`) | ≤ 3,0 | Đạt |
| Thời gian hoàn thành (s) | 51,425 | | |

- Ở trễ `0,1 / 0,2 / 0,3 s` (không có safety filter, `v_set = 23 m/s`): tại `τ = 0,1 s` đạt `4/4` hoàn thành (tiến độ `1,00`, `CTE rms = 0,242 m`, `jerk_max_settled = 6,08 m/s³`); nhưng sang `τ = 0,2 s` và `0,3 s` đều rớt xuống **`0/4` hoàn thành** (`off_road`, tiến độ trung vị chỉ `0,079` và `0,054`, `CTE rms = 1,013 m` và `0,808 m`). Vì sao: giống cơ chế ở TN A, `Controller` bám quỹ đạo bằng Stanley tại trục trước với độ lợi lớn `k_lat = 2,5` được tối ưu riêng ở `τ = 0,1 s`, nên ở `τ >= 0,2 s` (`v·τ >= 4,6 m`) phản hồi trễ gây dao động tự kích ngay trong đoạn đầu và đẩy xe ra ngoài lề đường.

## 4. Giới hạn (AV)

1. Mô phỏng chỉ dùng mô hình xe đạp động học (`step_bicycle`, không có độ trượt ngang lốp, phân bố tải trọng hay nhiễu độ bám mặt đường), và giao thông kịch bản không phản ứng lại xe ego.
2. TN A chỉ quét trên một seed đường cong duy nhất (không có xe khác), và TN B chỉ tinh chỉnh tham số trên 4 seed tuning ở duy nhất `τ = 0,1 s` với `v_set = 23 m/s`.
3. `Controller` đổi làn dựa trên quy tắc giả định các xe khác chạy vận tốc không đổi trong `horizon = 5,0 s` (`lane_is_safe`), có thể thiếu an toàn nếu xe khác phanh gấp hoặc tăng tốc đột ngột.

Thảo luận diffusion planner (AV): Ngay cả khi dùng diffusion planner sinh quỹ đạo, xe vẫn cần một controller cấp thấp bám quỹ đạo đó nên hiện tượng trễ pha và ngưỡng mất ổn định theo trễ actuator trong TN A không biến mất (trừ khi planner/controller bù trễ bằng cách dự báo trạng thái tiến thêm `τ` giây như `mpc +bù trễ`). Trước khi gửi quỹ đạo do diffusion sinh ra xuống bộ điều khiển, cần hậu kiểm độ khả thi động học (độ cong `≤ 1/R_min`, gia tốc ngang/jerk nằm trong giới hạn) và kiểm tra an toàn không va chạm với các xe lân cận.

## 5. Bonus (AV)

- **MPC, có và không bù trễ, so với pure pursuit và Stanley:**
  - Không bù trễ (`comp_delay = 0`): ở `15 / 23 / 30 m/s`, MPC đạt `CTE rms` cực thấp ở `τ = 0–0,1 s` (`0,011–0,016 m`, tốt hơn `pure_pursuit` `0,015–0,029 m` và `stanley` `0,057–0,098 m`), nhưng mất ổn định sớm ở `τ = 0,2 s` ngay cả ở `15 m/s` (`off_road`, `CTE rms = 0,324 m`) do mô hình dự báo bên trong không biết hàng đợi trễ.
  - Có bù trễ (`comp_delay = τ`): bằng cách lan truyền `(e_y, e_ψ)` qua các lệnh đã gửi còn nằm trong hàng đợi trễ, `mpc +bù trễ` hoàn thành **`100%` (`9/9` lượt ở `τ = 0,1 / 0,2 / 0,3 s` trên cả `15 / 23 / 30 m/s`)** với `CTE rms` giữ ở `0,014–0,030 m` và `jerk_max_settled = 4,8–12,0 m/s³`, vượt trội hoàn toàn so với cả `pure_pursuit` và `stanley`.
- **Safety filter (`eval --safety`, `v_set = 23 m/s`):** Khi bật `safety_filter`, tỉ lệ hoàn thành tăng từ `0/4` lên **`4/4` ở cả `τ = 0,2 s` và `τ = 0,3 s`** (`CTE rms = 0,261 m` và `0,422 m` so với `1,013 m` và `0,808 m` khi không có filter), đồng thời giữ `4/4` ở `τ = 0–0,1 s` (`CTE rms = 0,243 m` và `0,242 m`). Cái giá phải trả cho an toàn là độ mượt giảm mạnh do filter kẹp cứng gia tốc ngang (`a_lat_max = 3,0 m/s²`) và phanh gấp theo TTC, khiến `jerk_max_settled` tăng từ `6,07–6,08 m/s³` (ở `τ = 0–0,1 s`) lên `21,17–27,15 m/s³`, và đạt `80,52 m/s³` (`τ = 0,2 s`) / `58,21 m/s³` (`τ = 0,3 s`).

## So sánh hai nhánh (Robot và AV)

Cả hai nhánh đều cho thấy sai số bám đường (`CTE rms`) phản ánh sự đánh đổi giữa bám sát hình học và độ ổn định điều khiển, nhưng nhạy cảm với các tham số điều kiện khác nhau:

- **Ở nhánh Robot** (`v_ref = 0,6 m/s`, không trễ): `CTE rms` tăng đơn điệu theo khoảng nhìn trước `l_d` do hiệu ứng cắt góc. Trong phòng có vật cản (TN A), với `astar_smooth` ở `v_ref = 0,6 m/s`, `CTE rms` trung vị tăng từ `0,021 m` (`l_d = 0,3 m`, `5/5` tới đích) lên `0,048 m` (`l_d = 0,6 m`, `4/5`) và `0,099 m` (`l_d = 1,0 m`, `3/5`); trong hành lang rộng `W = 1,6 m` (TN B), `CTE rms` trung vị tăng từ `0,052 m` (`l_d = 0,6 m`) lên `0,189 m` (`l_d = 1,4 m`). Khi `l_d` vượt giới hạn bề rộng (`l_d > W - 0,2 m`), cắt góc làm robot chạm tường.
- **Ở nhánh AV** (tốc độ cao `15–30 m/s`, có trễ actuator `τ`): ở trạng thái ổn định (`τ ≤ 0,1 s`), `CTE rms` của `pure_pursuit` tăng nhẹ theo tốc độ (từ `0,015 m` ở `15 m/s` lên `0,029 m` ở `30 m/s` tại `τ = 0 s`), và gần như không đổi cho tới ngưỡng trễ tới hạn; nhưng khi vượt quá ngưỡng trễ ổn định (`τ = 0,2 s` với Stanley ở `23 m/s`, `CTE rms` nhảy vọt từ `0,083 m` lên `0,324 m` rồi `off_road`; `τ = 0,3 s` với pure pursuit ở `23 m/s`, nhảy từ `0,023 m` lên `0,443 m` rồi `off_road`; `τ = 0,2 s` với `Controller` eval ở `23 m/s`, nhảy từ `0,242 m` lên `1,013 m`), sai số bùng nổ do dao động mất pha chứ không tăng tuyến tính êm như cơ chế cắt góc của nhánh Robot.
