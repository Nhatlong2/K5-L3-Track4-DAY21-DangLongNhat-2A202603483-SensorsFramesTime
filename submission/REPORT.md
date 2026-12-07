# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | phép hiệu chuẩn vị trí và hướng lắp đặt giữa LiDAR và camera chưa chính xác, tức có sai số *extrinsics*. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | dữ liệu LiDAR và camera chưa được đồng bộ đúng thời điểm đo. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | lệch pixel do sai số tịnh tiến ngang phụ thuộc rõ vào độ sâu của vật; vật càng gần thì lệch càng nhiều. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | sai lệch do đồng bộ thời gian tăng theo vận tốc khi độ lệch thời gian giữ nguyên. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 — quay tại chỗ 90°/s — đo độ lệch thời gian rõ nhất trong điều kiện của lab. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | encoder đáng tin nhất trong ba lựa chọn, với điều kiện bánh xe ít trượt và encoder được hiệu chuẩn hợp lý. |

## 2. Cảm biến (CP1)

Số đo dưới đây thuộc log MSHV `2A202603483`. Tần số lấy từ `streams.*.rate_hz`, khoảng mất mẫu từ `streams.*.gaps` và độ cũ từ `age_at_camera_p95_ms`. Mỗi khoảng mất mẫu ghi timestamp của mẫu đầu và thời gian tới mẫu kế tiếp. Độ cũ tính từ mẫu gần nhất đã có tại `t_meas` của ảnh, dùng `scan_stamp` cho LiDAR.

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| Camera | 29,987 | 4,440452 s (0,066766 s) và 9,673589 s (0,066531 s) | — |
| LiDAR | 10,001 | Không phát hiện | 85,79 |
| Odom | 100,000 | Không phát hiện | 9,87 |
| IMU | 200,000 | Không phát hiện | — |
| GNSS | 10,000 | 11,950 s (3,100 s) | 2 052,29 |

Sau 30 s mất GNSS, sai số vị trí của IMU là 16,639 m, của encoder là 0,369 m và của phương án giữ mẫu GNSS cuối là 45,000 m. Ba số tương ứng với `outage.err_imu_m`, `outage.err_encoder_m` và `outage.err_gnss_hold_m`. Trong cửa sổ đứng yên 0,202–4,797 s, bias gyro trung bình là 0,00811 rad/s và yaw tích phân trôi 0,03728 rad (`drift.window_s`, `drift.gyro_bias_est_rad_s`, `drift.yaw_drift_rad`). [Số liệu CP1](../results/cp1_sensors.json) · [Hình trôi vị trí](../results/fig_cp1_drift.png)

Với bias gia tốc `b_a` gần hằng và điều kiện đầu đúng, tích phân lần một cho sai số vận tốc `b_a·t`. Tích phân lần hai cho sai số vị trí `½·b_a·t²`. Vì vậy một bias nhỏ vẫn tích lũy thành sai số vị trí lớn khi mất GNSS lâu.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên, tâm chiếu LiDAR lệch so với tâm ảnh. | Sai yaw quanh trục z của body và sai dịch ngang theo y của body. | Ở S0, so `Δu = u_LiDAR − u_camera` trên cọc gần và xa rồi fit `Δu = a + b/Z`. Cọc gần tại 5,72 m có Δu −13,54 px, cọc xa tại 29,76 m có Δu −17,97 px. | `classify` cho a = −18,97 px, b = +30,83 px·m và loại `both`. Sau tinh chỉnh, θ = −1,358°, d = +4,954 cm. RMS tái chiếu theo cọc giảm từ 16,561 xuống 0,071 px. | Khởi tạo từ đường fit và tinh chỉnh bằng hai lưới RMS trên S0. Giữ camera làm mốc hiệu chuẩn. | Sửa extrinsics trong `T_B_L` qua `starter/extrinsics.py`. Pipeline ghi `results/calib_corrected.json`. |
| Khi chạy, tâm cọc trong {W} dịch dọc hướng chạy dù cọc đứng yên. | Timestamp LiDAR lệch so với mốc đo và ảnh cần ghép theo giữa phơi sáng. | Với calib đã sửa và τ = 0, so cùng cọc với S0. S1 chạy 1,500 m/s và dịch +0,11218 m, S2 chạy 0,750 m/s và dịch +0,05724 m. Tỉ số độ dịch là 1,96. | τ = 75,00 ms. Sau khi bù τ, độ dịch S1 còn −0,00041 m và S2 còn +0,00022 m. | Tính `t_point = scan_stamp − τ + t_rel`, đưa tâm qua {W} tại thời điểm đo rồi về pose tại `t_meas` của ảnh. | Rà mốc timestamp đo ở driver LiDAR và camera. Khi log dùng timestamp hiện tại, bù τ và nội suy pose trong `starter/timing.py`. |

Nguồn CP4 gồm `residuals.Z`, `residuals.du`, `classify` và `refine`. Chú giải hình ghi d ≈ 3,9 cm từ fit sơ bộ `classify.d_m`. Hồ sơ hiệu chuẩn dùng `refine.d_m` sau tối ưu bằng phép chiếu có đầy đủ extrinsics camera. [Số liệu CP4](../results/cp4_extrinsics.json) · [Hình Δu theo 1/Z](../results/fig_cp4_du_vs_Z.png) · [Calib đã sửa](../results/calib_corrected.json)

Nguồn CP5 gồm `tau_ms`, `world_shift_tau0` và `world_shift_tau_est`. [Số liệu CP5](../results/cp5_time.json) · [Hình cost theo τ](../results/fig_cp5_cost.png)

## 4. Đo được và không đo được

1. Ảnh và LiDAR ở S0 ràng buộc `T_C_L = inv(T_B_C) @ T_B_L`. Nếu cùng nhân bên trái hai extrinsics với một biến đổi cứng `G`, `G` triệt tiêu trong công thức và tọa độ chiếu giữ nguyên. Vì vậy quan sát tĩnh cho biết quan hệ giữa hai cảm biến, còn cách phân bổ sai số vào từng bộ gá cần một mốc độc lập. Lab dùng `T_B_C` làm mốc.
2. `curves.grid_ms` có cực tiểu tổng trên lưới thô tại 76 ms. Bảng lấy ba cột cùng lưới để so độ nhạy của từng đoạn. RMS tổng dùng `sqrt(sum(rms²·n)/sum(n))` trên S1–S3. Lưới mịn cho τ = 75,00 ms.

   | Đường cost | RMS tại 56 ms (px) | RMS tại 76 ms (px) | RMS tại 96 ms (px) |
   |---|---:|---:|---:|
   | `curves.S0` | 0,884 | 0,898 | 0,877 |
   | `curves.S1` | 2,342 | 1,039 | 2,509 |
   | `curves.S2` | 0,962 | 0,917 | 0,945 |
   | `curves.S3` | 31,193 | 1,918 | 34,777 |
   | `curves.total` | 7,316 | 1,061 | 8,133 |

   S0 giữ cùng 670 cặp (`s0_curve_n_pairs`). Trên toàn lưới, đường S0 chỉ dao động 0,807–0,939 px vì đổi τ gần như giữ nguyên pose khi đứng yên. Biến động nhỏ còn lại phản ánh nhiễu đo và pose. S2 chạy chậm nên đổi τ chỉ làm tâm dịch nhẹ và đáy cost thoải. S1 chạy nhanh hơn nên thay đổi pose rõ hơn. Ở S3, cùng một sai số thời gian làm góc nhìn tới cọc thay đổi nhanh khi robot quay, tạo đáy cost nhọn nhất. RMS S0 tính trên từng cặp ghép và giữ nhiễu từng ảnh, còn RMS của CP4 tính trên các tâm cọc đã lấy trung bình. [Dữ liệu đường cost](../results/cp5_time.json) · [Hình cost](../results/fig_cp5_cost.png)

3. Log đứng yên có cọc ở nhiều độ sâu giúp tách thành phần xoay và tịnh tiến của extrinsics tương đối, còn τ bất định vì pose gần như cố định. Sau va chạm, thu lại đoạn đứng yên có cọc gần và xa trong vùng nhìn chung, sau đó chạy thẳng ở hai tốc độ và quay tại chỗ. Đo lại extrinsics từ đoạn đứng yên rồi kiểm τ bằng cost trên các đoạn động và độ dịch cọc trong {W}.
4. `tau_initial_calib_ms` là 85,50 ms, `tau_ms` với calib đã sửa là 75,00 ms và `tau_delta_initial_minus_corrected_ms` là +10,50 ms. Với calib ban đầu, residual hình học vẫn đi vào hàm mục tiêu. Dịch τ làm thay đổi pose nội suy và có thể kéo pixel về phía quan sát, bù một phần sai số lắp đặt. Tinh chỉnh trên S0 trước giúp phép đo thời gian bớt lẫn với sai số hình học. [Số liệu CP5](../results/cp5_time.json)

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` báo `AssertionError` ở cả hai tọa độ chuẩn hóa trên ảnh có `cx ≠ cy`. | Dùng `cy` để trừ khỏi u và `cx` để trừ khỏi v. | Lấy `cx = K[0, 2]` cho u và `cy = K[1, 2]` cho v. |
| B2 `frames.chain` | `test_chain_order_b2` báo `AssertionError` vì hai phần tử của cột tịnh tiến khác kết quả `A @ B`. | Nhân mỗi phép biến đổi mới vào bên trái tích đã có. | Cập nhật tích bằng `out = out @ T` theo thứ tự đối số. |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` báo `AssertionError` vì tọa độ y của body trả về dấu dương trong ca kiểm thử. | Hàng y của ma trận lấy `+x_C`, tạo phép phản xạ. | Dùng `y_B = −x_C` để hai hệ giữ đúng hướng trục và ma trận có định thức +1. |
| B4 `timing.camera_time` | `test_camera_time_b4` báo `AssertionError` vì cả hai timestamp trả về đều muộn hơn kỳ vọng của test. | Hàm trả `t_recv` tại lúc driver nhận ảnh. | Trả `t_meas` tại giữa phơi sáng. |

Cả bốn test tái hiện lỗi trước sửa và đều đạt trong lượt `python run.py test` sau sửa.

## 6. Đối chiếu dự đoán

1. **Đúng.** Trên đoạn đứng yên S0, chỉnh yaw và độ dịch ngang đưa RMS tái chiếu từ 16,561 xuống 0,071 px (`refine.rms_before_px`, `refine.rms_after_px`). [CP4](../results/cp4_extrinsics.json)
2. **Đúng.** Khi chạy với calib đã sửa, độ dịch S1 giảm từ +0,11218 m xuống −0,00041 m sau bù thời gian (`world_shift_tau0.dx_S1_m`, `world_shift_tau_est.dx_S1_m`). [CP5](../results/cp5_time.json)
3. **Đúng với thành phần tịnh tiến.** Từ `classify.b_px_m` và `residuals.Z`, phần `b/Z` là +5,39 px ở cọc gần và +1,04 px ở cọc xa. Thành phần này giảm khi Z tăng. Tổng Δu còn có số hạng xoay âm, nên độ lớn của tổng quan sát tăng ở hai cọc đem so. [CP4](../results/cp4_extrinsics.json)
4. **Đúng.** Khi τ chưa được bù, tỉ số tốc độ S1/S2 xấp xỉ 2,00 và tỉ số độ dịch là 1,96. Tính `dx/v` cho 74,79 ms ở S1 và 76,36 ms ở S2, gần τ = 75,00 ms (`world_shift_tau0`, `tau_ms`). [CP5](../results/cp5_time.json)
5. **Đúng.** Từ 76 đến 96 ms, RMS S3 tăng từ 1,918 lên 34,777 px. RMS S1 tăng từ 1,039 lên 2,509 px, còn S2 chỉ tăng từ 0,917 lên 0,945 px. Độ dốc gần đáy cho thấy S3 phân biệt các ứng viên τ rõ nhất trong log (`curves.S1`–`curves.S3`). [CP5](../results/cp5_time.json)
6. **Đúng trong phép thử.** Sau 30 s, sai số encoder 0,369 m thấp hơn IMU 16,639 m và giữ mẫu GNSS cuối 45,000 m (`outage`). Giả định ít trượt bánh và encoder được hiệu chuẩn là quan trọng khi áp dụng vào robot thật. [CP1](../results/cp1_sensors.json)

## 7. Deskew

Trung vị RMS khoảng cách vuông góc tới đường thẳng khớp qua các điểm tường trên 32 vòng quét S3 giảm từ 0,139807 m (13,98 cm) xuống 0,016608 m (1,66 cm), dưới ngưỡng 3 cm của lab. Các trường tương ứng là `n_scans`, `wall_rms_before_m` và `wall_rms_after_m`. [Số liệu deskew](../results/cp5_deskew.json) · [Hình tường trước/sau](../results/fig_cp5_deskew.png)

Deskew dùng thời điểm riêng `t0 + t_rel[i]` để đưa từng điểm về pose body tại đầu vòng quét thật. Điều đó bù biến dạng do chuyển động của robot trong một vòng quét. Sai số extrinsics, mốc đồng hồ và odometry sẽ đi vào kết quả. Vật thể tự di chuyển vẫn có thể bị méo vì phép bù này chỉ dùng pose robot.

## 8. Giới hạn

Log dùng cọc đứng yên có bán kính biết trước và điểm LiDAR đã gán nhãn, nên ghép tâm cọc ổn định. Robot thật có che khuất, vật di chuyển và lỗi phân đoạn, làm thay đổi cặp ghép và có thể dịch đáy cost. Mô hình pinhole, mặt đất phẳng và pose chỉ gồm x, y, yaw là các giả định phù hợp với log. Méo ống kính, rolling shutter, nền dốc và dao động pitch/roll sẽ tạo thêm residual trên robot thật.

Log coi odometry gần chuẩn và τ là một độ lệch cố định. Trượt bánh, trôi đồng hồ hoặc độ trễ driver thay đổi sẽ làm suy yếu cả quan hệ `dx ≈ v·Δτ` lẫn deskew. Kết quả encoder và IMU trong đoạn mất GNSS cũng phụ thuộc mặt đường, hiệu chuẩn, nhiệt độ và mức ổn định của bias. Các số đo trong báo cáo áp dụng cho log cá nhân này.
