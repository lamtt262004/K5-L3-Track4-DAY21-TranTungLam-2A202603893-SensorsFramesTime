# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code (Claude Opus 5.5) | Viết TODO trong `starter/`, tìm và sửa 4 lỗi B1–B4, chạy `run.py all` / `evaluate.py`. | Lần ghi `starter/sensors.py` đầu tiên bằng script Python trên Windows đổi xuống dòng thành CRLF, khác các tệp còn lại (LF, theo `.gitattributes`). Phát hiện bằng `file starter/*.py` và cảnh báo của `git diff`; đã đổi lại thành LF. (2) `run.py check` báo `UnicodeEncodeError` trên console Windows (cp1252). Đây là lỗi hiển thị, không phải lỗi mã: test vẫn qua; chạy với `PYTHONIOENCODING=utf-8` thì hết |

Kết quả đã tự kiểm chứng:

- **B4 thật sự làm lệch τ đúng bằng độ trễ truyền.** Chạy lại `estimate_tau` trên log của tôi, với `camera_time` trả `t_recv` như bản gốc: τ = 83,75 ms, so với 114,0 ms khi dùng `t_meas`. Chênh 30,25 ms, khớp với `t_recv − t_meas = 30 ms` trong `docs/FRAMES.md`.
- **Hai cách đo τ độc lập cho kết quả gần nhau.** Cực tiểu của cost pixel cho 114,0 ms. Độ dời của cọc trong {W} ở S1 (không dùng pixel) cho 114,3 ms.
- **CP4 tìm đúng tham số đã biết trên log công khai.** Trên P1/P2, `evaluate.py` báo Δθ ≤ 0,004°, Δd ≤ 0,07 cm, Δτ = 0 ms (ngưỡng 0,1°, 1 cm, 10 ms). Trên log của tôi, RMS giảm từ 14,65 xuống 0,08 px.
- **Bản gốc của B1, B3 cho đúng triệu chứng mà test mô tả.** Tính lại bằng tay với các hàm gốc: B1 cho (0,45; −0,30) thay vì (0,1; 0,05); B3 cho (10; 1; −0,5) và định thức −1.

## Việc tốn nhiều thời gian nhất

Phần CP5: giữ đúng chiều của chuỗi {L} → {B} → {W} (pose lúc LiDAR đo) → {B} (pose lúc camera chụp) → {C} cho từng điểm, với thời điểm riêng của từng điểm (dùng `einsum` với ma trận xoay theo lô, và chuyển vị ở chiều {W} → {B}). Phần thứ hai là giải thích đường cost: vì sao S2 gần như phẳng (1,13–1,70 px) dù robot đang chạy. Lý do là khi chạy thẳng, sai τ làm cọc dời dọc trục nhìn nên pixel đổi rất ít, còn khi quay thì cả cảnh trượt ngang trong ảnh.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Trước khi hiệu chuẩn bất kỳ thứ gì, kiểm tra timestamp của từng driver: stamp gắn lúc đo hay lúc nhận, và đồng hồ các cảm biến có được đồng bộ (PTP/PPS) không. Cách kiểm: ghi một đoạn robot quay tại chỗ rồi xem đường cost theo τ. Lab này cho thấy hai điều: bỏ sót 30 ms độ trễ truyền của camera làm τ lệch đúng 30 ms; còn calib hình học sai thì làm τ lệch thêm 9 ms. Vì vậy thứ tự đúng là: đứng yên để sửa extrinsics trước, sau đó mới quay để đo τ.
