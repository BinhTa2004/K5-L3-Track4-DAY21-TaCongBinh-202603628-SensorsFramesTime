# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Các giả thuyết dưới đây được ghi sau khi chạy log MSHV `202603628`.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai số góc xoay hoặc vị trí tương đối giữa LiDAR và camera làm sai phép chiếu ngay cả khi pose robot cố định. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Timestamp LiDAR bị trễ nên phép chiếu dùng pose lúc robot đã tiến thêm. Tọa độ cọc trong hệ thế giới vì thế bị đẩy về phía trước. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Thành phần do lệch tịnh tiến ngang giảm gần theo `1/Z`. Với góc yaw nhỏ, thành phần do xoay gần như cố định theo độ sâu. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Với chuyển động thẳng đều và cùng sai số thời gian `Δτ`, độ dời dọc hướng chạy xấp xỉ `v·Δτ`. Giảm một nửa vận tốc sẽ giảm khoảng một nửa độ dời. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3. Quay ở 90°/s làm hướng nhìn thay đổi nhanh, nên sai lệch vài mili giây cũng tạo ra thay đổi rõ trên ảnh. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder trong log này. Nó vẫn đo quãng đường khi xe tiếp tục chạy. Bias gia tốc bị tích phân hai lần nếu chỉ dùng IMU, còn giữ mẫu GNSS cuối làm vị trí đứng yên. |

## 2. Cảm biến (CP1)

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,011 | Bắt đầu 6,373784 s, dài 0,067007 s. Bắt đầu 13,173584 s, dài 0,066786 s. | — |
| LiDAR | 9,999 | Không phát hiện khoảng mất mẫu | 93,04 |
| odom | 100,000 | Không phát hiện khoảng mất mẫu | 9,83 |
| GNSS | 10,000 | Bắt đầu 11,950 s, dài 3,100 s giữa hai mẫu liên tiếp | 2052,24 |

Sau 30 s mất GNSS, sai số vị trí lần lượt là **25,672 m** với IMU, **0,335 m** với encoder và **45,000 m** khi giữ mẫu GNSS cuối. Độ cũ p95 được tính tại các thời điểm camera đo. Khoảng gián đoạn GNSS 3,1 s trong bảng thuộc log chính, còn phép thử 30 s dùng dữ liệu outage riêng. [Số đo cảm biến](../results/cp1_sensors.json)

Với bias gia tốc không đổi `b` và điều kiện đầu đúng, tích phân lần một cho sai số vận tốc `Δv = b·t`. Tích phân lần hai cho sai số vị trí `Δp = ½·b·t²`. Vì vậy thời gian tăng gấp đôi thì thành phần sai số vị trí do bias tăng gấp bốn. [Đồ thị trôi vị trí](../results/fig_cp1_drift.png)

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên, lệch RMS 14,724 px | Sai số xoay yaw và dịch ngang trong extrinsics LiDAR–camera. | So cọc gần với cọc xa trong S0. Tại `Z = 5,72 m`, `Δu = −10,49 px`. Tại `Z = 34,68 m`, `Δu = −16,18 px`. Fit `Δu = a + b/Z` cho `a = −17,43 px` và `b = 39,65 px·m`. | `θ = −1,250°`, `d = +6,00 cm` theo `+y_B`. RMS tái chiếu từ **14,724** xuống **0,048 px**. | Xoay và dịch `T_B_L` sao cho RMS chiếu cọc nhỏ nhất. | Cấu hình extrinsics `T_B_L`, bản đề xuất nằm trong `results/calib_corrected.json`. |
| Khi chạy, cọc dời +0,203 m ở S1 và +0,103 m ở S2 khi dùng `τ = 0` | `scan_stamp` trễ hơn đầu vòng quét thực. Pose bị lấy muộn nếu dùng trực tiếp timestamp này. | S1 chạy 1,50 m/s và S2 chạy 0,75 m/s. Tỉ số độ dời trước khi bù là 1,98. So đồ thị cost của các đoạn chuyển động với S0. | `τ = 134,50 ms`. Sau khi bù, độ dời còn **+0,00179 m** ở S1 và **+0,00196 m** ở S2. | Tính thời điểm từng điểm bằng `scan_stamp − τ + t_rel`, nội suy pose ở lúc LiDAR đo và lúc camera chụp. | Sửa driver để ghi timestamp tại thời điểm đo. Với log đang dùng, áp hiệu chỉnh timestamp và nội suy ở bước ghép cảm biến. |

Ở cọc gần, số hạng dương `b/Z` bù một phần độ lệch âm do xoay. Giá trị `θ` và `d` lấy từ bước tinh chỉnh sau khi đã fit đường `Δu = a + b/Z`. [Đồ thị lệch ngang theo độ sâu](../results/fig_cp4_du_vs_Z.png) · [Đồ thị cost theo τ](../results/fig_cp5_cost.png)

## 4. Đo được và không đo được

1. Pixel chiếu phụ thuộc vào `T_C_L = inv(T_B_C) @ T_B_L`. Nếu cùng nhân hai ma trận `T_B_C` và `T_B_L` bên trái với `Q`, thì `inv(Q)` và `Q` triệt tiêu trong tích. Vì vậy có nhiều cặp extrinsics cho cùng kết quả chiếu. Lab lấy `T_B_C` làm mốc để sửa `T_B_L`.
2. Robot đứng yên ở S0 nên RMS trên cả lưới chỉ nằm trong khoảng **0,897–1,041 px**. Khi `τ` tăng từ 124 lên 134 ms, RMS của S1 giảm từ **1,431 xuống 0,988 px**. S2 chạy chậm hơn nên chỉ giảm từ **0,963 xuống 0,951 px**. Ở S3, góc nhìn đổi nhanh khi quay nên RMS giảm mạnh, từ **17,081 xuống 1,301 px**. Hình dùng lưới bước 2 ms. Giá trị **134,50 ms** lấy từ lượt quét mịn trên S1–S3. [Dữ liệu đường cost](../results/cp5_time.json) · [Đồ thị cost theo τ](../results/fig_cp5_cost.png)
3. Log đứng yên đo được lệch yaw và dịch ngang tương đối nhờ các cọc ở nhiều độ sâu. Đổi timestamp lúc đứng yên gần như vẫn chiếu vào cùng pixel nên không xác định được `τ`. Sau va chạm, ghi một đoạn đứng yên, hai đoạn chạy thẳng ở hai tốc độ để kiểm `v·Δτ` và một đoạn quay để tìm `τ`. Áp cả hai hiệu chỉnh rồi đo lại RMS.
4. Calib ban đầu cho **142,25 ms** (`tau_initial_calib_ms`). Bản đã sửa cho **134,50 ms** (`tau_ms`), chênh **+7,75 ms** theo `tau_delta_initial_minus_corrected_ms`. Trong đoạn quay, dịch thời điểm lấy pose cũng làm đổi góc chiếu nên có thể bù bớt sai góc lắp đặt. Đó là lý do cực tiểu cost dịch khi dùng calib ban đầu. [Số đo đồng bộ thời gian](../results/cp5_time.json)

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` báo normalize sai với ảnh 1280 × 720. Pixel `(720, 400)` cho `(0,45; −0,30)`, giá trị kỳ vọng là `(0,10; 0,05)`. | Đảo `cx` và `cy` khi trừ tâm ảnh. Ảnh có `cx = cy` sẽ che lỗi này. | Dùng `K[0, 2]` cho `u` và `K[1, 2]` cho `v`. |
| B2 `frames.chain` | `test_chain_order_b2` báo `chain(A, B)` phải bằng `A @ B`. Hai phần tử tịnh tiến khác kỳ vọng, ví dụ phần tử hàng 0 cột 3 cho `1` thay vì `−1`. | Nhân ma trận mới bên trái tích đang có, làm đảo thứ tự các phép biến đổi. | Cập nhật `out = out @ T`. Trong tích `A @ B`, áp dụng `B` lên điểm trước. |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` cho `(10; +1; −0,5)`, giá trị kỳ vọng là `(10; −1; −0,5)`. | Đặt `y_B = x_C`, trong khi trục ngang body hướng sang trái và trục ngang optical hướng sang phải. | Đặt `y_B = −x_C`. Hai quan hệ còn lại là `x_B = z_C` và `z_B = −y_C`. |
| B4 `timing.camera_time` | `test_camera_time_b4` trả `[1,03; 2,03] s`, trễ 30 ms so với `[1,00; 2,00] s` kỳ vọng. | Dùng thời điểm driver nhận ảnh `t_recv` để ghép cặp. | Trả `t_meas`, tức thời điểm giữa phơi sáng của camera. |

## 6. Đối chiếu dự đoán

1. Sửa extrinsics ở S0 làm RMS giảm từ 14,724 xuống 0,048 px. Mức giảm cho thấy sai số lắp đặt giải thích phần lớn độ lệch khi đứng yên. [CP4](../results/cp4_extrinsics.json)
2. Sau khi bù `τ = 134,50 ms`, độ dời còn 1,79 mm ở S1 và 1,96 mm ở S2. Trước đó hai độ dời lần lượt là 0,203 m và 0,103 m. [CP5](../results/cp5_time.json)
3. Từ đường fit, phần `b/Z` giảm từ 6,93 px ở cọc 5,72 m xuống 1,14 px ở cọc 34,68 m. Phần `a` xấp xỉ −17,43 px ở cả hai khoảng cách. [CP4](../results/cp4_extrinsics.json)
4. S1 chạy nhanh gần gấp đôi S2 và độ dời trước khi bù lớn gấp 1,98 lần, sát với quan hệ `v·Δτ`. [CP5](../results/cp5_time.json)
5. Khi tăng `τ` từ 124 lên 134 ms, RMS của S3 giảm 15,780 px. Mức giảm ở S1 và S2 lần lượt chỉ khoảng 0,443 và 0,012 px. S3 nhạy nhất với thay đổi `τ` trong phép so này. [Đồ thị cost theo τ](../results/fig_cp5_cost.png)
6. Sau 30 s mất GNSS, encoder sai 0,335 m, IMU sai 25,672 m và giữ mẫu cuối sai 45,000 m. Encoder cho sai số thấp nhất trong phép thử này. [CP1](../results/cp1_sensors.json)

## 7. Deskew

Trung vị RMS khoảng cách từ điểm tường tới đường thẳng trên **32 vòng quét** ở S3 giảm từ **0,141612 m** xuống **0,016596 m** sau deskew, tương đương từ **14,16 cm** xuống **1,66 cm**. [Số đo deskew](../results/cp5_deskew.json) · [Hình tường trước và sau deskew](../results/fig_cp5_deskew.png)

Deskew bù chuyển động của robot trong một vòng quét bằng cách đưa mọi điểm về hệ thân tại đầu vòng. Kết quả dựa vào timestamp từng điểm, extrinsics và pose nội suy. Hiệu chỉnh `τ` xử lý độ trễ timestamp LiDAR, còn hiệu chỉnh `T_B_L` xử lý sai số lắp đặt. Vật thể tự di chuyển cần mô hình chuyển động riêng.

## 8. Giới hạn

Log mô phỏng dùng cọc và tường đứng yên, điểm LiDAR đã có nhãn, camera có méo bằng 0 và odometry chỉ có nhiễu nhỏ. Trên robot thật, ghép nhầm vật, che khuất, méo ảnh và trượt bánh có thể làm sai cả phép chiếu lẫn pose nội suy. Delay driver cũng có thể thay đổi theo tải, khi đó một `τ` cố định chỉ là xấp xỉ. Kết quả encoder thấp nhất áp dụng cho thí nghiệm này. Với robot thật, cần kiểm tra lại trên nhiều tốc độ, khi quay và trên bề mặt có độ bám khác nhau, cùng một mốc pose độc lập nếu có.
