# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai lệch extrinsic tĩnh giữa LiDAR và hệ quy chiếu/camera (ví dụ lệch góc xoay θ hoặc lệch tịnh tiến ngang d của LiDAR trên thân xe, hoặc biến đổi hệ tọa độ L → B → C / thông số camera chưa chuẩn). Khi đứng yên không có hiệu ứng chuyển động/trễ thời gian theo vận tốc, nhưng ma trận biến đổi tĩnh sai làm điểm 3D chiếu sang sai vị trí pixel. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Độ lệch thời gian (τ) / đồng bộ mốc thời gian giữa camera và LiDAR (hoặc nội suy pose sai thời điểm), kết hợp với chuyển động của robot trong lúc quét (scan skew / chưa deskew). Khi robot chạy với vận tốc v, chênh lệch thời gian Δt làm điểm đo ở một thời điểm được gán sai tư thế xe theo hướng chuyển động. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Sai số góc xoay extrinsic (θ) (và phần ảnh hưởng góc/chiếu phối cảnh). Khi góc xoay bị lệch θ, độ lệch tuyến tính vuông góc tia nhìn tăng tỷ lệ thuận với khoảng cách Z tới vật (xấp xỉ Z × tan(θ) hoặc Z × θ với góc nhỏ), trong khi chiếu ảnh cũng phụ thuộc độ sâu Z. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Sai lệch do độ lệch thời gian (τ) và hiệu ứng quét khi đang di chuyển (motion skew / deskew). Khi vận tốc v (hoặc vận tốc góc ω) tăng, quãng đường/góc robot đi được trong khoảng lệch thời gian τ hoặc trong chu kỳ quét tăng tỷ lệ thuận theo vận tốc (Δx ≈ v × τ hoặc v × Δt). |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 (quay 90°/s) hoặc S1 (chạy 1,5 m/s) tùy theo cách tính hàm cost theo τ — cụ thể S3 thường cho đường cost có đáy nhọn/rõ ràng hơn nếu góc quay tạo thay đổi hướng nhìn nhạy, còn S1 có vận tốc tịnh tiến lớn nhất (1,5 m/s, gấp đôi S2 là 0,75 m/s) nên độ dịch tịnh tiến theo τ lớn hơn S2; S0 đứng yên nên gần như không nhạy với τ. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder (hoặc kết hợp odometry/encoder trong ngắn hạn–trung hạn trên mặt phẳng) thường ổn định hơn IMU thuần túy (vì IMU tích phân gia tốc/góc quay bị trôi nhanh theo t và t²) và tốt hơn giữ nguyên mẫu GNSS cuối (vì giữ mẫu cũ sẽ đứng yên tại chỗ cũ, sai lệch tăng theo quãng đường robot đã đi). |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | _(điền)_ | _(điền)_ | — |
| LiDAR | _(điền)_ | _(điền)_ | _(điền)_ |
| odom | _(điền)_ | _(điền)_ | _(điền)_ |
| GNSS | _(điền)_ | _(điền)_ | _(điền)_ |

Sai số vị trí sau 30 s mất GNSS (m): IMU _(điền)_, encoder _(điền)_, giữ mẫu GNSS cuối _(điền)_.

Vì sao sai số vị trí của IMU tăng theo t²: _(điền)_

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch _(điền)_ px | _(điền)_ | _(điền)_ | θ = _(điền)_°, d = _(điền)_ cm; RMS tái chiếu trước/sau khi sửa: _(điền)_ px | _(điền)_ | _(điền)_ |
| Khi chạy: lệch _(điền)_ m | _(điền)_ | _(điền)_ | τ = _(điền)_ ms; độ dịch ở S1/S2 = _(điền)_ | _(điền)_ | _(điền)_ |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? _(điền)_
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. _(điền)_
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? _(điền)_
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là _(điền)_ ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là _(điền)_ ms. Giải thích kết quả: _(điền)_

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | _(điền)_ | _(điền)_ | _(điền)_ |
| B2 `frames.chain` | _(điền)_ | _(điền)_ | _(điền)_ |
| B3 `frames.R_B_from_C` | _(điền)_ | _(điền)_ | _(điền)_ |
| B4 `timing.camera_time` | _(điền)_ | _(điền)_ | _(điền)_ |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo). _(điền)_

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: _(điền)_ / _(điền)_ m (`results/cp5_deskew.json`).

Deskew sửa được gì, không sửa được gì: _(điền)_

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn? _(điền)_
