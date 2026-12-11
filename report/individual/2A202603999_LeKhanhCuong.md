# Báo cáo Day 25 · Lập kế hoạch và điều khiển robot

- Họ tên: Lê Khánh Cường
- MSSV: 2A202603999
- Lớp: K5 L4 · Track 4
- Repo: https://github.com/lekhanhcuongvk1/K5-L4-Track4-DAY25-LeKhanhCuong-2A202603999-ROBOT
- Ngày thực hiện: 11/12/2026

Điều tôi muốn kiểm tra trong bài này là khoảng cách giữa việc tìm được đường và việc robot thực sự đi hết đường đó. Một đường không xuyên vật cản vẫn có thể khiến robot va chạm, vì pure pursuit nhìn tới điểm phía trước và thường đi tắt qua góc. Các lượt chạy dưới đây dùng mô phỏng numpy 2D, robot tròn bán kính 0,2 m, bước thời gian 0,05 s và tốc độ tham chiếu 0,6 m/s.

## 0. Dự đoán so với kết quả

Tôi ghi hai dự đoán trước khi chạy thí nghiệm, lúc 15:13:16 và 15:13:17 ngày 11/12/2026, UTC+7. Nội dung lưu trong `src/robot/results.json` như sau.

**Dự đoán A:** “Ở v_ref 0,6 m/s, tôi dự đoán A* làm mượt với l_d 0,3 m có tỉ lệ tới đích cao nhất; nếu hòa thì thời gian tới đích quyết định. Khoảng nhìn trước ngắn giảm cắt góc sát vật cản; shortcut giảm số góc gấp nhưng không bảo đảm controller giữ được khoảng hở. RRT* dự kiến mất thời gian lập kế hoạch nhiều hơn A* với 1500 vòng lấy mẫu.”

**Dự đoán B:** “Ở v_ref 0,6 m/s và đường tâm hành lang, tôi dự đoán miền tới đích mở rộng về phía l_d lớn khi W tăng từ 0,6 lên 1,6 m. Giả thuyết ban đầu là l_d tới hạn xấp xỉ tỉ lệ với W - 0,4 m, tức bề rộng còn lại sau khi trừ đường kính robot. Với W 0,6 m, l_d 1,2–1,4 m dễ cắt góc và va chạm hơn l_d 0,2–0,4 m; góc rẽ và giới hạn tốc độ quay sẽ làm ranh giới không thẳng hoàn toàn.”

| TN | Kết quả đo | Đối chiếu và cách hiểu |
|---|---|---|
| A | A* làm mượt, `l_d = 0,3 m`: tuning 5/5, thời gian 11,64 s; eval 5/5, thời gian 10,55 s | Đúng về cấu hình được chọn. Tuy nhiên, tỉ lệ 5/5 không phải ưu thế riêng của cặp này: cả bốn planner đều đạt 5/5 ở `l_d = 0,3 m`. Thời gian trung bình trên tuning mới phân định lựa chọn. |
| B | Với đường tâm, ngưỡng lớn nhất còn đạt 5/5 trên lưới tuning lần lượt là 0,4; 0,6; 0,8; 1,0; 1,2; 1,4 m khi `W` tăng từ 0,6 đến 1,6 m | Đúng về xu hướng. Giả thuyết tỉ lệ đơn giản với `W - 0,4 m` chưa mô tả sát bảng đo; quan hệ thực nghiệm có thêm hệ số chặn. Đây cũng chỉ là ngưỡng trên lưới rời rạc. |

## 1. Tay máy và lưới chiếm chỗ

### Động học tay hai khâu

Với `l1 = 0,4 m`, `l2 = 0,3 m`, tôi tính vị trí đầu tay bằng:

```text
x = l1 cos(q1) + l2 cos(q1 + q2)
y = l1 sin(q1) + l2 sin(q1 + q2)
```

Điểm đích chỉ với tới được khi `0,1 ≤ sqrt(x² + y²) ≤ 0,7 m`. Trong 200 điểm kiểm tra, **117/200** điểm với tới được, đúng bằng 117 điểm nằm trong vành khuyên. Sai số FK lớn nhất sau IK là **3,775166431889533e-16 m**, gần mức sai số số học dấu phẩy động.

Với điểm `(0,5; 0,2) m`:

```text
cos(q2) = (0,5² + 0,2² - 0,4² - 0,3²) / (2 × 0,4 × 0,3)
        = 1/6
q1 = atan2(0,2; 0,5) - atan2(0,3 sin(q2); 0,4 + 0,3 cos(q2))
```

Hai nghiệm, tính bằng radian, là `(0,962026; -1,403348)` và `(-0,201013; 1,403348)`. Chúng đưa đầu tay tới cùng điểm nhưng khuỷu nằm ở hai phía của đường nối gốc với đích. Tôi chọn nhánh khuỷu lên bằng dấu âm của `q2`.

### Làm phồng vật cản

Bán kính làm phồng 0,25 m tương đương 5 ô với độ phân giải 0,05 m. Một vật cản điểm nằm đủ xa biên lưới chiếm số ô:

```text
N = Σ từ i=-5 đến 5 [2 floor(sqrt(25 - i²)) + 1]
  = 11 + 2 × (9 + 9 + 9 + 7 + 1)
  = 81 ô.
```

Đây là phép đếm tâm ô nằm trong đĩa, không phải diện tích hình tròn chia diện tích một ô. Sau khi làm phồng, planner có thể coi tâm robot là một điểm vì kích thước thân đã được đưa vào vùng cấm. Phần tăng thêm 0,05 m là biên dự phòng; nó không bảo đảm tránh va chạm nếu controller đi lệch đường lớn hơn biên này.

Lưới LiDAR chỉ nhận các tia có khoảng đo nhỏ hơn 6 m. Tôi chuyển đầu tia sang hệ tọa độ thế giới, giữ lưới hit thô riêng và làm phồng một bản sao. Cách này tránh việc làm phồng lặp lại khiến vật cản nở thêm sau mỗi lượt quét.

## 2. Planner × controller (TN A)

### Kết quả trên seed tuning

Thí nghiệm gồm 4 planner × 3 khoảng nhìn trước × 5 phòng, tổng cộng 60 lượt tuning. Tất cả chạy ở `v_ref = 0,6 m/s`, lưới 0,05 m và biên làm phồng 0,25 m. Trong bảng, mỗi ô là **tới đích / va chạm / thời gian trung bình của lượt tới đích (s)**.

| Planner | `l_d = 0,3 m` | `l_d = 0,6 m` | `l_d = 1,0 m` | Lập kế hoạch, trung vị (ms) | Độ cong lớn nhất, trung vị (1/m) |
|---|---|---|---|---:|---:|
| A* | 5 / 0 / 11,90 | 4 / 1 / 11,68 | 2 / 3 / 13,95 | 5,249 | 14,693 |
| A* + làm mượt | 5 / 0 / 11,64 | 5 / 0 / 12,06 | 3 / 2 / 13,08 | 7,884 | 7,201 |
| RRT* | 5 / 0 / 11,72 | 5 / 0 / 12,16 | 4 / 1 / 13,74 | 132,059 | 10,979 |
| RRT* + làm mượt | 5 / 0 / 11,71 | 5 / 0 / 12,16 | 4 / 1 / 13,73 | 131,246 | 7,878 |

Thời gian lập kế hoạch gồm cả shortcut nếu có; cùng một đường được dùng cho ba `l_d` của mỗi seed. Vì vậy số lập kế hoạch và độ cong không thay đổi giữa ba cột. Các thời gian đồng hồ có thể khác khi chạy lại trên máy khác.

Bảng dưới bổ sung khoảng hở nhỏ nhất của thân robot, lấy trên cả 5 lượt tuning. Số âm nghĩa là đã va chạm.

| Planner | `l_d = 0,3 m` | `l_d = 0,6 m` | `l_d = 1,0 m` |
|---|---:|---:|---:|
| A* | 0,05116 m | -0,00423 m | -0,02065 m |
| A* + làm mượt | 0,06395 m | 0,00049 m | -0,01690 m |
| RRT* | 0,06588 m | 0,06117 m | -0,01936 m |
| RRT* + làm mượt | 0,06526 m | 0,05183 m | -0,01857 m |

![Tỉ lệ tới đích và khoảng hở trong TN A](../../src/robot/figures/matrix_comparison.png)

### Cấu hình được chọn và eval

Cấu hình được chọn trên tuning là **A* + làm mượt, `l_d = 0,3 m`**. Quy tắc chọn ưu tiên tỉ lệ tới đích, rồi thời gian trung bình của các lượt thành công; nếu vẫn hòa thì dùng thứ tự bộ tham số. Ở `v_ref = 0,6 m/s`, cặp này đạt 5/5 với thời gian 11,64 s, so với A* thô 11,90 s, RRT* 11,72 s và RRT* làm mượt 11,71 s ở cùng `l_d`.

Trên 5 seed eval, chỉ cặp đã chọn được chạy:

| Chỉ số eval | Giá trị |
|---|---:|
| Tới đích | 5/5 |
| Va chạm | 0/5 |
| Thời gian tới đích trung bình | 10,55 s |
| CTE rms trung vị | 0,034 m |
| Khoảng hở nhỏ nhất | 0,049 m |
| Thời gian lập kế hoạch trung vị | 6,428 ms |

Kết quả eval cho thấy cấu hình này hoạt động được trên cả năm phòng mới trong bộ thử. Nó chưa đủ để khẳng định sẽ thành công trên mọi phòng hoặc mọi tốc độ.

### Thời gian lập kế hoạch và cơ chế va chạm

Trên 5 phòng tuning của TN A, A* thô có thời gian lập kế hoạch trung vị 5,249 ms, còn RRT* là 132,059 ms, tức khoảng **25,2 lần**. Số ô mở rộng của A* lần lượt là 4723, 1556, 1084, 634, 1539; trung vị 1539. RRT* tạo 959, 925, 944, 997, 884 nút; trung vị 944. Số nút ít hơn không đồng nghĩa chạy nhanh hơn, vì RRT* còn tìm lân cận, kiểm đoạn thẳng, chọn cha và nối lại cây.

Trong RRT*, tôi tiếp tục lấy mẫu hết 1500 vòng thay vì dừng ngay lần đầu chạm đích. Khi một nút được nối lại, chi phí của toàn bộ hậu duệ cũng được cập nhật. Mọi phép lấy mẫu dùng generator được truyền vào hàm nên cùng seed cho cùng đường.

Ở `v_ref = 0,6 m/s`, tăng `l_d` của A* từ 0,3 lên 1,0 m làm số lượt thành công giảm từ 5/5 xuống 2/5; CTE rms trung vị tăng từ 0,034 lên 0,151 m. Trên seed `13663757257343690295`, A* với `l_d = 0,6 m` va chạm ở 6,50 s, CTE lớn nhất 0,218 m và khoảng hở nhỏ nhất -0,00423 m. Sai lệch này đã vượt nhiều lần biên dự phòng 0,05 m, dù CTE là khoảng cách đến đường và không thể trực tiếp coi toàn bộ nó là độ tiến về vật cản.

Về hình học, `ω = 2v sin(α)/L`. Ở `v = 0,6 m/s` và giới hạn `ω = 2 rad/s`, bán kính quay nhỏ nhất nếu giữ nguyên tốc độ là `R = v/ω = 0,3 m`, tương đương độ cong 3,333 1/m. Trong khi đó, độ cong cực đại trung vị của A* thô là 14,693 1/m. Robot không thể bám đúng mọi góc gấp ở nguyên tốc độ; nó cần giảm tốc hoặc đi lệch khỏi đường. Trong lời giải, khi lệnh quay bị kẹp, vận tốc tiến được giảm cùng tỉ lệ để giữ bán kính quay yêu cầu.

Ở cùng bộ phòng và tốc độ, shortcut giảm độ cong cực đại trung vị của A* từ 14,693 xuống 7,201 1/m. Tuy vậy, A* làm mượt với `l_d = 1,0 m` vẫn va chạm 2/5. Cắt bớt waypoint không làm đường trở thành một đường cong khả thi hoàn toàn. Trường hợp `l_d = 0,6 m` của planner này tới đích 5/5 nhưng chỉ còn khoảng hở nhỏ nhất 0,00049 m, chưa đến 1 mm; tôi không xem đó là một cấu hình có dư địa an toàn lớn.

## 3. Khoảng nhìn trước × bề rộng hành lang (TN B)

### Bản đồ pha trên đường tâm

Mỗi ô là số lượt tới đích trên 5 seed tuning, ở `v_ref = 0,6 m/s`. Đường tham chiếu là tâm hành lang. Có 210 lượt tuning và 30 lượt eval.

| `W` (m) / `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 | `l_d` chọn (m) | Eval |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 0,6 | 5 | 5 | 0 | 0 | 0 | 0 | 0 | 0,4 | 5/5 |
| 0,8 | 5 | 5 | 5 | 0 | 0 | 0 | 0 | 0,6 | 5/5 |
| 1,0 | 5 | 5 | 5 | 5 | 0 | 0 | 0 | 0,8 | 5/5 |
| 1,2 | 5 | 5 | 5 | 5 | 5 | 2 | 0 | 1,0 | 5/5 |
| 1,4 | 5 | 5 | 5 | 5 | 5 | 5 | 3 | 1,2 | 5/5 |
| 1,6 | 5 | 5 | 5 | 5 | 5 | 5 | 5 | 1,2 | 5/5 |

Trong khoảng đã quét, đường biên của miền **5/5 lượt tuning tới đích** được mô tả gọn bằng:

```text
l_d ≲ W - 0,2 m, với W từ 0,6 đến 1,6 m,
v_ref = 0,6 m/s, đường tham chiếu là tâm hành lang.
```

Ví dụ, tại `W = 1,0 m`, `l_d = 0,8 m` đạt 5/5 nhưng 1,0 m chỉ đạt 0/5. Tại `W = 1,2 m`, ngưỡng 5/5 là 1,0 m; tăng lên 1,2 m còn 2/5. Đây là quan hệ đọc từ số đo, không phải công thức bảo đảm an toàn. Bước quét 0,2 m chỉ cho phép khoanh vùng ngưỡng: với `W = 1,0 m`, ngưỡng thật của tiêu chí 5/5 nằm đâu đó từ 0,8 đến dưới 1,0 m nếu hành vi trong khoảng là đơn điệu. Riêng `W = 1,6 m`, chưa thấy phía thất bại vì lưới dừng ở 1,4 m.

### Giải thích hình học

Khoảng lệch tối đa mà tâm robot có thể chịu khi đi từ tâm hành lang về một phía tường là `e_allow = W/2 - 0,2 m`. Với `W = 0,6 m`, chỉ còn 0,1 m. Pure pursuit nhắm sang đoạn sau của khúc cua trước khi thân robot tới đỉnh góc, nên có xu hướng đi tắt qua phía trong.

Để ước lượng độ lớn, xét một góc rẽ 90° được thay bằng cung tròn tiếp xúc với hai đoạn thẳng. Gọi `L` là dây cung nối hai điểm tiếp xúc. Khi đó:

```text
L = 2R sin(45°)
e_mid = R(1 - cos(45°))
      = (L/2) tan(22,5°)
      ≈ 0,2071L.
```

Nếu lấy `L ≈ l_d`, `l_d = 0,4 m` cho độ lệch cỡ 0,083 m, còn `l_d = 0,6 m` cho khoảng 0,124 m. So với dư địa 0,1 m của hành lang rộng 0,6 m, hai con số này giải thích được vì sao ô 0,4 m đạt 5/5 còn ô 0,6 m đạt 0/5.

Đây là mô hình cung tròn lý tưởng để hiểu xu hướng. Dây cung giữa hai tiếp điểm không đồng nhất với khoảng nhìn trước tức thời của pure pursuit; góc thật thay đổi trong khoảng 60–110°, robot còn bị giới hạn gia tốc quay và lấy mẫu đường. Vì vậy tôi không dùng hệ số 0,2071 để suy ra chính xác toàn bộ đường biên. Dự đoán ban đầu dựa vào bề rộng trống là hợp lý về cơ chế nhưng chưa đủ để xác định hệ số và độ lệch của quan hệ thực nghiệm.

### Cấu hình chọn và kết quả eval

| `W` (m) | `l_d` chọn (m) | Tới đích eval | Thời gian TB (s) | CTE rms trung vị (m) | Khoảng hở nhỏ nhất (m) |
|---|---:|---|---:|---:|---:|
| 0,6 | 0,4 | 5/5 | 19,20 | 0,028 | 0,012 |
| 0,8 | 0,6 | 5/5 | 18,95 | 0,051 | 0,045 |
| 1,0 | 0,8 | 5/5 | 18,78 | 0,084 | 0,067 |
| 1,2 | 1,0 | 5/5 | 18,59 | 0,121 | 0,072 |
| 1,4 | 1,2 | 5/5 | 18,47 | 0,156 | 0,071 |
| 1,6 | 1,2 | 5/5 | 18,47 | 0,156 | 0,171 |

`l_d` được chọn tăng theo bề rộng rồi dừng ở 1,2 m. Trong miền còn tới đích đủ 5/5, nhìn xa thường giảm thời gian đi qua các góc nhưng tăng sai lệch so với đường tâm. Quy tắc chọn không tối ưu CTE hay khoảng hở, nên không nhất thiết lấy `l_d` nhỏ nhất. Nó cũng không bắt buộc lấy `l_d` lớn nhất còn thành công: tại `W = 1,6 m`, cả 1,2 và 1,4 m đều đạt 5/5 trên tuning, nhưng cấu hình 1,2 m được chọn theo thời gian.

Quan hệ trên có thể sai nếu thay đường tâm bằng đường A*, đổi góc hành lang hoặc tăng tốc độ. Bonus A* bên dưới kiểm tra trực tiếp trường hợp đổi đường tham chiếu. Để kiểm riêng ảnh hưởng tốc độ, có thể giữ nguyên 5 seed tuning, đường tâm và lưới `W × l_d`, rồi chạy một thí nghiệm bổ sung ở 0,8 m/s, so vị trí ranh giới với 0,6 m/s. Phép thử tốc độ này mới là đề xuất, chưa được chạy và không được dùng làm bằng chứng trong các kết luận ở đây.

## 4. Giới hạn

1. **Chỉ là mô phỏng 2D.** Robot là hình tròn với mô hình unicycle có giới hạn tốc độ và gia tốc; chưa có trượt bánh, sai số định vị hay động lực học thân robot. Quét LiDAR ở bonus chỉ thêm nhiễu khoảng cách. Khoảng hở dưới 1 mm trong TN A đặc biệt không thể xem là mức dự phòng phù hợp cho robot thật.
2. **Chỉ kiểm ở tốc độ tham chiếu 0,6 m/s.** Khi lệnh quay bão hòa, code giảm vận tốc tiến nên tốc độ tức thời có thể thấp hơn. Tôi chưa đo xem ngưỡng `l_d` thay đổi ra sao khi tăng tốc độ hoặc thay giới hạn gia tốc quay.
3. **Mỗi cấu hình chỉ có 5 seed tuning và cấu hình chọn chỉ có 5 seed eval.** Các hành lang còn dùng cùng hình dạng cho mỗi seed khi đổi bề rộng. Kết quả 5/5 không có nghĩa xác suất thành công là 100%; đường biên bước 0,2 m cũng chưa cho độ phân giải đủ để xác định một ngưỡng liên tục.

**Diffusion planner.** Nếu đổi A* hoặc RRT* thành một mô hình diffusion sinh waypoint, controller vẫn phải đi theo đường được sinh ra. Xu hướng cắt góc khi `l_d` quá lớn vẫn có thể xuất hiện, nhưng số thành công và ranh giới cụ thể cần đo lại vì độ cong, độ liên tục và khoảng hở của đường đã đổi. Trước khi bám, tôi sẽ kiểm va chạm trên bản đồ làm phồng, độ cong và khả năng thực hiện với giới hạn vận tốc quay; nếu mô hình sinh cả chuỗi hành động thì còn cần kiểm tính khả thi bằng mô hình chuyển động. Một đường nhìn mượt chưa đủ để kết luận robot sẽ đi an toàn.

## 5. Bonus

### Bản đồ LiDAR tự dựng và lập lại kế hoạch

Robot bắt đầu với lưới rỗng, coi vùng chưa biết là trống. Mỗi giây, robot quét LiDAR 180 tia, tích lũy hit vào bản đồ, làm phồng 0,25 m, lập đường A* mới rồi tiếp tục bám bằng pure pursuit. Nếu ô hiện tại hoặc ô đích bị chặn do làm phồng, chỉ lưới dùng để lập kế hoạch được xóa một đĩa quanh ô đó; hit thô vẫn được giữ.

Ở cùng 5 phòng tuning, `l_d = 0,6 m` và `v_ref = 0,6 m/s`:

| Nhiễu LiDAR, độ lệch chuẩn (m) | Tới đích | Va chạm | Thời gian TB lượt tới đích (s) | Khoảng hở nhỏ nhất (m) |
|---|---|---|---:|---:|
| 0 | 3/5 | 2/5 | 11,97 | -0,01280 |
| 0,02 | 3/5 | 2/5 | 11,97 | -0,01331 |
| 0,05 | 3/5 | 2/5 | 11,97 | -0,00486 |
| 0,10 | 3/5 | 2/5 | 11,98 | -0,00312 |

Để so đúng điều kiện, tôi lấy baseline TN A ở `l_d = 0,6 m`, thay vì cấu hình thắng ở 0,3 m. Với bản đồ biết trước, A* thô đạt 4/5; A* làm mượt, RRT* và RRT* làm mượt đều đạt 5/5. Bản đồ tự dựng đạt 3/5 ở cả bốn mức nhiễu. So sánh này đồng thời thay chế độ quan sát và việc replanning; chưa tách riêng được tác động của từng yếu tố.

![So sánh bản đồ tự dựng và bản đồ biết trước](../../src/robot/figures/noise_comparison.png)

Một lượt hỏng tiêu biểu là seed `13663757257343690295`, nhiễu 0 m: `status = collision`, thời gian 8,80 s, khoảng hở nhỏ nhất **-0,011997 m**, `n_replans = 9`, bản đồ có 433 ô hit. Việc không thêm nhiễu vẫn va chạm cho thấy nhiễu không phải điều kiện cần để lượt này hỏng. Giả thuyết của tôi là đường cục bộ vẫn đi sát vật cản và pure pursuit cắt góc; giữa hai lần replanning một giây, robot ở tốc độ tham chiếu có thể tiến tới `0,6 × 1 = 0,6 m`.

Những số này chưa xác định chính xác thời điểm bản đồ thiếu vùng nào. Muốn phân biệt lỗi quan sát và lỗi bám đường cần lưu thêm snapshot bản đồ cùng target ở gần thời điểm tiếp xúc. Tôi không kết luận rằng tăng nhiễu làm hệ thống an toàn hơn chỉ vì khoảng hở âm nhỏ đi: tỉ lệ thành công ở đây vẫn bằng nhau và mẫu chỉ có 5 phòng.

### Ranh giới khi dùng đường A*

Bonus dùng thêm 210 lượt tuning với đường A*, cùng `v_ref = 0,6 m/s`. Bảng dưới là số lượt tới đích trên 5.

| `W` (m) / `l_d` (m) | 0,2 | 0,4 | 0,6 | 0,8 | 1,0 | 1,2 | 1,4 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 0,6 | 5 | 1 | 0 | 0 | 0 | 0 | 0 |
| 0,8 | 3 | 0 | 0 | 0 | 0 | 0 | 0 |
| 1,0 | 5 | 3 | 0 | 0 | 0 | 0 | 0 |
| 1,2 | 5 | 2 | 0 | 0 | 0 | 0 | 0 |
| 1,4 | 5 | 1 | 0 | 0 | 0 | 0 | 0 |
| 1,6 | 5 | 4 | 0 | 0 | 0 | 0 | 0 |

![Bản đồ pha đường tâm và đường A*](../../src/robot/figures/phase_comparison.png)

Ở `W = 1,0 m`, `l_d = 0,8 m`, đường tâm đạt 5/5 nhưng đường A* đạt 0/5. Ngay tại `W = 1,6 m`, `l_d = 0,6 m`, đường tâm đạt 5/5 còn A* vẫn 0/5. Vì vậy quan hệ `l_d ≲ W - 0,2 m` của đường tâm không chuyển nguyên sang đường A*.

Cách giải thích tôi thấy phù hợp là A* tối ưu chiều dài trên lưới làm phồng nên có thể bám gần mép trong của góc, thay vì giữ dư địa đối xứng như đường tâm. Khi pure pursuit tiếp tục cắt góc, phần dư địa khoảng 0,05 m sau làm phồng dễ bị dùng hết. Kết quả A* tại `W = 0,8 m`, `l_d = 0,2 m` chỉ đạt 3/5 còn `W = 0,6 m` đạt 5/5 cũng cho thấy miền thành công không tăng đều theo bề rộng khi đường tham chiếu được lập lại. Dạng đường và vị trí trên lưới cùng thay đổi, nên chỉ biết `W` là chưa đủ.

Các CTE trong hai bản đồ pha được tính theo hai đường tham chiếu khác nhau. Vì vậy tôi dùng tỉ lệ tới đích để so trực tiếp, không xem CTE thấp hơn ở đường A* là bằng chứng robot cách tường xa hơn.

## 6. Tái lập

Môi trường chạy là Windows, Python 3.11.4, NumPy 2.4.6 và pytest 9.2.0. Biểu đồ dùng Matplotlib 3.11.2, đọc trực tiếp các CSV đã lưu. Ba ảnh đều dưới 500 KB. Các test có sẵn đều qua, gồm 16 test TODO và 1 test bonus. Lệnh `verify.py --rerun` hoàn tất với **50/50 mục PASS**, gồm đối chiếu lại arm, ma trận planner, bản đồ pha và quét nhiễu.

Toàn bộ kết quả dùng mã lời giải có fingerprint `c9db366e53ea`. Mỗi phần arm, matrix, phase và noise được sinh đúng một lần. Tôi hoàn tất code và test trước khi ghi dự đoán, sau đó chạy `all --astar --noise`; không điều chỉnh code theo kết quả eval. Nhật ký nằm trong `src/robot/results/runs.csv`; bộ kiểm tái lập chạy lại bằng cùng seed và bỏ qua thời gian lập kế hoạch đo bằng đồng hồ.

Các lệnh dưới chạy từ `src/robot/`, dùng Python của môi trường riêng:

```powershell
.\.venv\Scripts\python.exe -m pytest -q
.\.venv\Scripts\python.exe verify.py --rerun
.\.venv\Scripts\python.exe figures/plot.py
```

Để tạo môi trường mới: `python -m venv .venv`, rồi cài `requirements.txt`. Muốn vẽ lại biểu đồ, cài thêm `matplotlib==3.11.2`. Có thể cài `numpy==2.4.6 pytest==9.2.0` để dùng đúng phiên bản của lượt chạy này.

## Ghi nhận hỗ trợ

Tôi sử dụng ChatGPT/Codex để hỗ trợ triển khai thuật toán, kiểm tra lỗi, chạy thực nghiệm, tổng hợp số liệu và biên soạn báo cáo. Phần mô phỏng, bộ thí nghiệm và test sử dụng mã có sẵn của lab. Các công thức và nội dung thảo luận được đối chiếu với hướng dẫn trong repo và `docs/READING.md`.
