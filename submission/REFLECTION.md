# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Codex | Hỗ trợ viết mã CP1–CP5, sửa B1–B4, chạy test và soạn báo cáo từ log `202603628`. | Hướng dẫn cài theo lockfile vướng `contourpy==1.4.0`. Pip báo không tìm thấy bản này, nên lượt kiểm thử dùng các gói đã cài. |

Trong `world_shift_tau0`, lấy độ dời S1 chia độ dời S2 được `0,203115 / 0,102551 ≈ 1,981`, gần tỉ số tốc độ `1,50 / 0,75 = 2`. Kiểm tra tiếp `world_shift_tau_est` thấy sau khi bù `τ`, cả hai độ dời còn dưới 2 mm. [Số đo đồng bộ thời gian](../results/cp5_time.json)

## Việc tốn nhiều thời gian nhất

Phần CP4–CP5 có nhiều bước kiểm tra nhất. Sau khi sửa extrinsics bằng S0, chạy lại phép ước lượng `τ` và so với lần dùng calib ban đầu. Riêng việc đổi calib đã làm `τ` chênh **7,75 ms**.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra driver camera và LiDAR gắn timestamp tại mốc nào và có dùng chung đồng hồ hay không. Ghi một đoạn đứng yên và một đoạn quay tại chỗ để kiểm RMS tái chiếu và độ nhạy của cost theo sai lệch thời gian.
