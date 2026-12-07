# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code (Claude Opus 5.5), trong VS Code | Đọc đặc tả CP1–CP6, viết các hàm TODO trong `starter/`, tìm và sửa B1–B4, chạy `pytest`, `run.py check`, `run.py all`, `evaluate.py`, và soạn nháp mục 2–8 của báo cáo từ số trong `results/` | Không có đoạn mã nào sai bị test bắt được. Có một chỗ dễ hiểu nhầm: CP4 cho hai giá trị d khác nhau, fit du = a + b/Z cho d = −3,3 cm còn quét lưới cho d = −4,55 cm. Tôi kiểm lại bằng RMS pixel (quét lưới cho 0,066 px) và hiểu rằng mô hình a + b/Z chỉ là xấp xỉ vì LiDAR và camera lắp ở hai chỗ khác nhau, nên lấy kết quả quét lưới. Ngoài ra lệnh chạy ban đầu dùng nhầm Python hệ thống (không có pytest), phải đổi sang `.venv` |

Một kết quả tôi tự kiểm chứng: τ = 100,0 ms. Tôi không chỉ tin vào cực tiểu của đường cost mà so với một phép đo độc lập là `world_shift`: với τ = 0, cọc dời 0,151 m ở S1 (1,50 m/s) và 0,075 m ở S2 (0,75 m/s), suy ra τ = 100,4 ms và 100,3 ms, khớp với 100,0 ms. Tỉ lệ độ dời 2,00 đúng bằng tỉ lệ vận tốc, và khi dùng τ ước lượng thì độ dời còn dưới 1 mm. Với B2, tôi chạy lại hàm `chain` cũ trên đúng hai ma trận của test và thấy phần tịnh tiến ra (1; 2; 0) thay vì (−1; 0; 0), so với `A @ B` của numpy.

## Việc tốn nhiều thời gian nhất

CP4 và CP5, ở phần quy ước dấu và thứ tự phép biến đổi: du là LiDAR trừ camera, τ được trừ khỏi scan_stamp, và chuỗi {L} → {B} → {W} → {B} → {C} phải dùng pose ở hai thời điểm khác nhau. Sai một dấu thì quét lưới hay quét τ vẫn chạy nhưng hội tụ về giá trị sai. Tôi phải đối chiếu từng bước với ví dụ trong slide (slide 36: (6; −1; −0,6) → (1; 0,3; 5,7)) và với hai log công khai P1, P2 trước khi tin kết quả trên log của mình.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Timestamp của từng cảm biến được gắn ở đâu và lúc nào: lúc đo (giữa phơi sáng, đầu vòng quét) hay lúc driver nhận dữ liệu. Lỗi B4 và τ = 100 ms trong lab đều xuất phát từ việc dùng nhầm thời điểm nhận. Lỗi này không gây báo lỗi nào mà chỉ làm lệch vài chục ms, và theo mục 4 câu 4 nó còn bị lẫn với lỗi calib. Tôi sẽ cho robot quay tại chỗ trước các mốc cố định, rồi vẽ đường cost theo τ để đo độ trễ thật trước khi tin vào bất kỳ phép hợp nhất cảm biến nào.
