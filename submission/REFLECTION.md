# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| ChatGPT (Codex) | Đọc yêu cầu trong repo, triển khai các TODO, tái hiện và sửa B1–B4, chạy kiểm thử và tổng hợp báo cáo từ kết quả pipeline của log cá nhân. | Trong phiên hỗ trợ này chưa ghi nhận gợi ý sai từ AI. |

## Kết quả tự kiểm chứng

Tôi tự kiểm chứng quan hệ giữa độ lệch thời gian và độ dịch của cọc khi robot chuyển động. Tôi đọc `results/cp5_time.json`, so sánh `dx_S1_m` và `dx_S2_m` trong phần `world_shift_tau0` để kiểm tra độ dịch khi robot chạy 1,5 m/s có gần gấp đôi khi chạy 0,75 m/s hay không. Cơ sở đối chiếu là quan hệ $\Delta x \approx v\Delta\tau$.

Sau đó, tôi so sánh với phần `world_shift_tau_est` để kiểm tra độ dịch còn lại sau khi bù thời gian. Cách kiểm này giúp tôi đánh giá kết quả bằng ý nghĩa vật lý, đồng thời kiểm tra dấu và đơn vị của độ trễ.

## Việc tốn nhiều thời gian nhất

Phần tốn thời gian nhất với tôi là CP5, đặc biệt là nội suy pose, ước lượng độ lệch thời gian và deskew. Tôi phải theo dõi đồng thời hệ tọa độ và thời điểm của từng phép đo. Điểm LiDAR được đo tại thời điểm riêng, còn ảnh camera được chụp ở một thời điểm khác.

Những chỗ tôi cần kiểm tra kỹ là thứ tự biến đổi giữa các hệ tọa độ, dấu trừ của $\tau$ trong `scan_stamp - tau + t_rel`, xử lý yaw đi qua ±π và đưa từng điểm của vòng quét về cùng một thời điểm tham chiếu. Tôi chia quá trình thành các bước nhỏ và kiểm tra từng hàm để xác định lỗi.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Tôi sẽ kiểm tra trước tính đúng đắn của timestamp và quy ước hệ tọa độ giữa LiDAR, camera và odometry. Tôi cần xác định timestamp có biểu diễn thời điểm đo thật hay thời điểm nhận dữ liệu, các thiết bị có dùng cùng mốc thời gian hay không, và chiều của các ma trận biến đổi có đúng với cách lắp cảm biến thực tế hay không.
