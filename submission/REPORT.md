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
| camera | 29,99 (chu kỳ trung vị 33,34 ms, jitter p95 0,57 ms) | 2 khoảng: t = 13,407 s dài 66,6 ms; t = 18,007 s dài 66,5 ms (mỗi chỗ mất 1 khung) | — |
| LiDAR | 10,00 (chu kỳ 100,0 ms, jitter p95 0,28 ms) | không có | 94,28 |
| odom | 100,00 (chu kỳ 10,0 ms) | không có | 9,81 |
| GNSS | 10,00 (chu kỳ 100,0 ms) | 1 khoảng: t = 11,95 s dài 3,10 s (đi dưới mái che) | 2051,78 |

Độ cũ p95 của GNSS lớn (2051,78 ms) là do 3,10 s mất tín hiệu: các khung ảnh trong khoảng đó chỉ có mẫu GNSS cũ. Độ cũ của LiDAR (94,28 ms) gần bằng một chu kỳ quét 100 ms, của odom (9,81 ms) gần bằng một chu kỳ 10 ms.

Sai số vị trí sau 30 s mất GNSS (m): IMU 14,03, encoder 0,49, giữ mẫu GNSS cuối 45,00 (bằng cả quãng đường 45 m). Trung bình IMU và encoder sai 7,26 m, kém hơn encoder một mình.

Vì sao sai số vị trí của IMU tăng theo t²: vị trí có được bằng cách tích phân gia tốc hai lần. Một bias gia tốc không đổi b sau lần tích phân thứ nhất cho sai số vận tốc b·t, sau lần thứ hai cho sai số vị trí ½·b·t². Vì vậy thời gian gấp đôi thì sai số gấp bốn: test `dead_reckon` cho Δp(10 s) = 2,5 m, Δp(30 s) = 22,5 m và p(60 s)/p(30 s) = 4,0 với a = 0,05 m/s². Encoder đo trực tiếp quãng đường, sai số chỉ tăng tuyến tính theo quãng đường (sai tỉ lệ bánh xe), nên sau 30 s vẫn nhỏ. Gyro cũng trôi: khi đứng yên ở S0, bias ước lượng −0,0084 rad/s, yaw trôi −0,0386 rad trong 4,6 s, ngoại suy 60 s là −28,9° (hình `results/fig_cp1_drift.png`).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 15,45–19,34 px theo u (RMS 18,26 px); lệch theo v < 0,2 px | Extrinsics LiDAR–camera sai khi lắp: lệch xoay yaw θ và lệch tịnh tiến ngang d. Không do thời gian vì robot đứng yên ở S0 | So cọc gần và cọc xa trong S0, fit du = a + b/Z (`fig_cp4_du_vs_Z.png`). Phần a không đổi theo Z là lệch xoay; phần b/Z giảm khi Z tăng là lệch tịnh tiến. Cọc #1 (Z = 5,67 m) lệch 15,45 px, cọc #6 (Z = 34,70 m) lệch 19,34 px; fit a = 20,13 px, b = −26,64 px·m → loại `both` | θ = 1,443°, d = −4,55 cm; RMS tái chiếu trước/sau khi sửa: 18,26 / 0,066 px | Quét lưới (θ, d) quanh kết quả fit, cực tiểu RMS pixel trên S0; ᴮT_L_mới = make_T(rot_z(θ)·R, t + (0, d, 0)), giữ nguyên ᴮT_C | Sửa **calib** (ᴮT_L trong `calib.json`, kết quả ở `results/calib_corrected.json`), không sửa code. Sau va chạm: ghi lại một đoạn đứng yên trước các cọc ở nhiều khoảng cách và kiểm RMS < 1 px |
| Khi chạy: lệch 0,151 m dọc hướng chạy ở S1 (0,075 m ở S2) khi coi τ = 0 | Độ trễ timestamp của LiDAR: driver gắn `scan_stamp` lúc nhận dữ liệu, trễ hơn lúc bắt đầu quét thật một khoảng τ, nên điểm được ghép với pose ở sai thời điểm | So hai vận tốc: độ dời ở 1,5 m/s gấp 2,00 lần ở 0,75 m/s → tỉ lệ với v, là lỗi thời gian (lỗi hình học không phụ thuộc v). So cost theo τ (`fig_cp5_cost.png`): S0 phẳng 0,86–0,96 px; S3 từ 164,86 px ở τ = 0 xuống 1,02 px ở τ = 100 ms | τ = 100,0 ms; độ dịch ở S1/S2 = 0,151 / 0,075 m khi τ = 0, còn 0,0008 / 0,0004 m khi dùng τ ước lượng; τ suy từ S1/S2 = 100,4 / 100,3 ms | Dùng t_point = scan_stamp − τ + t_rel khi nội suy pose; deskew từng vòng quét; ghép camera theo `t_meas` | Sửa **driver gắn timestamp** (gắn lúc bắt đầu quét, hoặc đồng bộ phần cứng/PTP). Trước khi sửa được driver thì trừ τ ở **bước nội suy** pose. Không sửa bằng calib hình học |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Camera và LiDAR chỉ cho biết cùng một cọc nằm ở đâu trong hai hệ {L} và {C}, nên phép so khớp chỉ ràng buộc tích ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Mọi cặp (ᴮT_L, ᴮT_C) có cùng tích này đều cho đúng các pixel đó: xoay ᴮT_L đi θ hay xoay ᴮT_C ngược lại θ cho cùng ᶜT_L. Muốn tách ra phải có thêm một mốc gắn với {B}, ví dụ chuyển động của robot từ odom (hiệu chuẩn hand-eye) hoặc đo vị trí lắp bằng thước. Vì vậy lab quy ước giữ ᴮT_C và dồn toàn bộ sai số vào ᴮT_L (θ = 1,443°, d = −4,55 cm).
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Theo `curves` trong `results/cp5_time.json` (lưới −50…250 ms):
   - **S0** (đứng yên): pose ở mọi thời điểm như nhau nên τ không đổi gì cả; đường nằm trong 0,86–0,96 px, cực tiểu 0,863 px ở 22 ms chỉ là nhiễu, không có ý nghĩa.
   - **S2** (thẳng, 0,75 m/s): cọc chỉ dời v·Δτ = 0,075 m cho 100 ms, và chạy thẳng chủ yếu đổi độ sâu, ít đổi pixel ở cọc xa; đường đi từ 1,37 px (τ = 0) xuống 1,08 px, cực tiểu ở 112 ms, lệch 12 ms so với τ thật.
   - **S1** (thẳng, 1,5 m/s): độ dời gấp đôi S2; từ 10,05 px (τ = 0) xuống 0,99 px ở 100 ms, cao nhất 18,61 px.
   - **S3** (quay 90°/s): khi quay, mọi hướng nhìn đều xoay, 100 ms tương ứng 9° nên lệch hàng trăm pixel; từ 164,86 px (τ = 0) xuống 1,02 px ở 100 ms, cao nhất 258,06 px. Đáy nhọn nhất.
   - **Tổng** S1–S3: cực tiểu 1,035 px ở 100 ms; sau khi quét mịn τ = 100,0 ms.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Tìm được: extrinsics θ và d (nhờ cọc ở nhiều khoảng cách, như CP4), tần số và khoảng mất mẫu của từng luồng, bias của gyro (−0,0084 rad/s). Không tìm được: τ (đường cost S0 phẳng), cũng không kiểm được deskew vì không có méo do chuyển động. Muốn hiệu chuẩn lại sau va chạm, log cần có: (a) một đoạn đứng yên trước các cọc ở cả gần và xa để tách θ với d; (b) một đoạn quay tại chỗ (như S3) để đo τ với đáy nhọn; (c) hai đoạn chạy thẳng ở hai vận tốc khác nhau (như S1 và S2) để kiểm độ dời tỉ lệ với v; nên quay theo cả hai chiều để lỗi xoay tĩnh không bị lẫn với lỗi thời gian.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 88,75 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là −11,25 ms. Giải thích kết quả: với calib ban đầu, LiDAR còn lệch yaw 1,443° so với camera. Khi robot quay 90°/s, một độ lệch yaw cố định trông giống như robot đã quay thêm hoặc bớt một chút, tức là giống một độ lệch thời gian cỡ 1,443° / 90°/s ≈ 16 ms. Bộ ước lượng τ bù một phần lỗi hình học này bằng cách dời τ, nên τ bị kéo lệch 11,25 ms (nhỏ hơn 16 ms vì S1, S2 và phần d cũng góp vào hàm cost). Sau khi sửa extrinsics ở CP4, τ = 100,0 ms. Bài học: phải sửa calib hình học trên đoạn đứng yên trước, rồi mới đo thời gian.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1`: "normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)". Pixel (720; 400) cho (0,45; −0,3) thay vì (0,1; 0,05); `backproject` và `ray` sai theo | Lấy nhầm vị trí trong K: dùng K[1,2] (là cy) cho trục u và K[0,2] (là cx) cho trục v, tức cx và cy bị đổi chỗ. Test với ảnh vuông không phát hiện được vì khi đó cx = cy | x = (u − K[0,2]) / fx, y = (v − K[1,2]) / fy |
| B2 `frames.chain` | `test_chain_order_b2`: "chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)". Với A = rot_z(90°) + (1; 0; 0), B = dịch (0; 2; 0): phần tịnh tiến ra (1; 2; 0) thay vì (−1; 0; 0) | Vòng lặp nhân `out = T @ out`, đặt ma trận mới bên trái nên tích bị đảo thành B @ A. Kết quả chỉ đúng khi các phép biến đổi giao hoán | `out = out @ T`, để chain(A, B, C) = A @ B @ C |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3`: "(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)". Kết quả ra (10; 1; −0,5), định thức −1 | Hàng thứ hai là [1, 0, 0], tức y_B = +x_C. Nhưng x của camera hướng sang phải còn y của body hướng sang trái, nên phải là y_B = −x_C. Ma trận cũ là phép phản xạ, không phải phép xoay | Hàng thứ hai đổi thành [−1, 0, 0]; định thức = +1 |
| B4 `timing.camera_time` | `test_camera_time_b4`: "ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)". Với t_meas = [1,0; 2,0] hàm trả [1,03; 2,03] | Trả `t_recv` (lúc driver nhận ảnh, trễ 30 ms) thay vì `t_meas` (giữa lúc phơi sáng). Mọi pixel bị ghép với pose trễ 30 ms, và τ ước lượng sẽ hấp thụ sai số này nên trông vẫn hợp lý | Trả `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. **Đúng.** Lệch khi đứng yên do extrinsics tĩnh: đo được θ = 1,443°, d = −4,55 cm; sửa ᴮT_L làm RMS giảm từ 18,26 px xuống 0,066 px. Δv < 0,2 px khớp với lỗi chỉ nằm ở yaw và lệch ngang.
2. **Đúng.** Lệch thêm khi chạy là do độ trễ timestamp τ = 100,0 ms: độ dời 0,151 m ở S1 và gần như biến mất (0,0008 m) khi dùng τ ước lượng. Phần méo trong một vòng quét (scan skew) cũng đúng là có, nhưng là hiện tượng riêng: deskew làm tường thẳng lại, không đổi độ dời của tâm cọc.
3. **Sai.** Tôi dự đoán lệch xoay θ là loại thay đổi theo khoảng cách, tăng theo Z. Điều đó đúng nếu tính bằng mét, nhưng khi tính bằng pixel thì ngược lại: lệch xoay cho Δu gần như không đổi theo Z (a = 20,13 px ≈ f·tanθ), còn lệch tịnh tiến mới thay đổi theo khoảng cách, giảm theo 1/Z (b = −26,64 px·m). Trên log: cọc gần 5,67 m lệch 15,45 px, cọc xa 34,70 m lệch 19,34 px; độ chênh nằm ở phần d/Z. Tôi đã quên rằng phép chiếu chia cho Z.
4. **Đúng.** Lỗi thời gian tỉ lệ với vận tốc: độ dời 0,151 m ở 1,5 m/s và 0,075 m ở 0,75 m/s, tỉ lệ 2,00.
5. **Đúng một phần.** Tôi nêu cả S3 và S1 mà không chọn hẳn. Số đo cho thấy S3 rõ nhất: cost 164,86 px ở τ = 0 so với 10,05 px ở S1 và 1,37 px ở S2. Nhận định S0 không nhạy với τ là đúng (0,86–0,96 px).
6. **Đúng.** Encoder sai 0,49 m, IMU 14,03 m, giữ mẫu GNSS cuối 45,00 m. Lý do tôi nêu (IMU trôi theo t², giữ mẫu cũ sai bằng cả quãng đường) khớp với số đo.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,1421 / 0,0165 m (`results/cp5_deskew.json`, đoạn S3, trung vị trên 32 vòng quét).

Deskew sửa được gì, không sửa được gì: deskew đưa mọi điểm của một vòng quét về pose của robot lúc bắt đầu quét, nên sửa được méo do robot chuyển động trong 100 ms của một vòng quét: ở S3 robot quay 9° trong một vòng nên tường bị cong, sau deskew tường thẳng lại (14,2 cm → 1,65 cm). Deskew không sửa được: (a) τ sai, vì deskew dùng scan_stamp − τ để chọn pose, τ sai thì cả vòng quét bị đặt vào sai thời điểm; (b) extrinsics sai; (c) lỗi của chính odom (deskew tin hoàn toàn vào pose nội suy); (d) lệch giữa các vòng quét khác nhau hay vật thể đang chuyển động. Phần dư 1,65 cm còn gồm cả nhiễu đo khoảng cách của LiDAR.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?

- **Odom được coi là đúng** (nhiễu 2 mm và 0,03°). Trên robot thật bánh xe trượt, nhất là khi quay như S3, nên cả τ lẫn deskew sẽ kém chính xác hơn; đoạn quay vốn đo τ rõ nhất lại là đoạn odom kém nhất.
- **τ không đổi.** Trên robot thật độ trễ có jitter và trôi theo tải CPU hay mạng, nên một giá trị τ duy nhất không đủ; cần đồng bộ phần cứng hoặc ước lượng lại định kỳ.
- **Lỗi lắp chỉ có 2 bậc tự do** (yaw θ và lệch ngang d). Va chạm thật có thể làm lệch đủ 6 bậc (cả pitch, roll, z); quét lưới hai chiều sẽ không đủ, cần tối ưu đủ 6 bậc với nhiều mục tiêu hơn.
- **Dữ liệu được làm sạch sẵn:** điểm LiDAR đã gán nhãn cọc, camera báo sẵn vị trí cọc, không có phát hiện sai, cọc là hình trụ lý tưởng. Thực tế phải tự phát hiện và ghép, có ghép sai, nên RMS sau sửa không thể đạt 0,066 px; ngưỡng 1 px là thực tế hơn.
- **Camera lý tưởng:** pinhole không méo (dist = 0), màn trập toàn cục, mặt đất phẳng. Camera thật có méo ống kính và thường dùng màn trập cuộn, tạo thêm lỗi thời gian theo từng hàng ảnh.
- **Cảm biến quán tính và GNSS đơn giản:** bias IMU không đổi, GNSS mất tín hiệu gọn gàng. Thực tế bias đổi theo nhiệt độ và GNSS bị đa đường trước khi mất hẳn, nên mức trôi thật có thể khác nhiều so với 14,03 m.

Vì vậy kết luận về loại lỗi và cách phân biệt (lệch xoay/tịnh tiến theo Z, lỗi thời gian theo v, nên đo τ khi quay) vẫn đúng, nhưng các con số chính xác như vậy chỉ có được trong mô phỏng.
