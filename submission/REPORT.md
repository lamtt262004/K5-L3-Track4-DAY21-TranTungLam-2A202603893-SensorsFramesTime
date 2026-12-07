# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian



## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai extrinsics (ᴮT_L lắp lệch so với calib): một góc yaw nhỏ và/hoặc một độ lệch ngang. Đứng yên thì pose không đổi theo thời gian nên độ trễ không gây lệch; chỉ còn lỗi hình học. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Timestamp LiDAR trễ hơn thời điểm đo thật một khoảng τ, nên khi đổi sang {W} ta dùng pose ở thời điểm muộn hơn: cọc bị đẩy thêm v·τ theo hướng chạy. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d: Δu ≈ f·d/Z, giảm theo 1/Z (cọc gần lệch nhiều, cọc xa gần như không lệch). Lệch xoay θ cho Δu ≈ f·tanθ, gần như không đổi theo Z. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch thời gian: độ dời ≈ v·τ, tỉ lệ thuận với vận tốc (giảm nửa vận tốc thì giảm nửa độ dời); khi quay thì độ lệch góc ≈ ω·τ. Lệch extrinsics không phụ thuộc vận tốc. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 quay tại chỗ: ω·τ làm cả cảnh quét ngang trong ảnh, mọi cọc ở mọi khoảng cách đều lệch khoảng f·ω·τ px. S0 không đo được τ; S1 đo được, S2 kém nhất trong hai đoạn chạy thẳng. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder (odometry bánh xe): sai số tăng gần tuyến tính theo quãng đường và nhỏ. IMU tích phân hai lần nên bias làm sai số tăng theo t². Giữ mẫu GNSS cuối sai bằng cả quãng đường đã đi. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29,99 (chu kỳ trung vị 33,34 ms, jitter p95 0,56 ms) | 2 khoảng: t = 5,874 s dài 66,7 ms; t = 11,307 s dài 67,0 ms (mỗi chỗ mất 1 khung ảnh) | — |
| LiDAR | 10,00 (chu kỳ 100,0 ms) | không có | 80,1 |
| odom | 100,00 (chu kỳ 10,0 ms) | không có | 9,8 |
| GNSS | 10,00 (chu kỳ 100,0 ms) | 1 khoảng: t = 11,95 s dài 3,10 s (đi dưới mái che) | 2052,1 |

IMU đo được 200,00 Hz, không mất mẫu. GNSS có độ cũ p95 tới 2052,1 ms vì có khoảng mất tín hiệu 3,1 s. Độ cũ p95 của LiDAR (80,1 ms) gần bằng một chu kỳ quét: mẫu LiDAR gần nhất có thể đã cũ gần 100 ms khi có ảnh, nên phải nội suy pose chứ không lấy mẫu gần nhất.

Sai số vị trí sau 30 s mất GNSS (m): IMU 16,51, encoder 0,61, giữ mẫu GNSS cuối 45,00 (bằng cả quãng đường thật 45,0 m). Trung bình IMU và encoder sai 8,56 m: trộn đều với nguồn tệ làm kết quả tệ hơn encoder đứng riêng.

Vì sao sai số vị trí của IMU tăng theo t²: nếu gia tốc đo có bias b không đổi, tích phân lần một cho sai số vận tốc b·t, tích phân lần hai cho sai số vị trí ½·b·t². Gấp đôi thời gian thì sai số gấp bốn (test `dead_reckon` kiểm Δp(60 s)/Δp(30 s) = 4). Với 16,51 m sau 30 s, bias tương đương khoảng 2·16,51/30² ≈ 0,037 m/s² (số suy ra, giả sử v0 đúng). Gyro cũng vậy nhưng chỉ tích phân một lần: khi đứng yên ở S0, bias gyro ước lượng −0,00553 rad/s làm yaw trôi −0,0254 rad trong 4,6 s, ngoại suy ra −19,0° sau 60 s.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 12,5–15,8 px theo phương ngang (Δu dương: LiDAR nằm bên phải vị trí camera thấy; RMS 14,65 px); \|Δv\| < 0,24 px | Sai extrinsics ᴮT_L: LiDAR lắp lệch một góc yaw và lệch ngang so với giá trị trong calib | Ở S0 robot đứng yên nên τ không ảnh hưởng (đường cost S0 phẳng 0,85–1,00 px trên toàn dải τ). So Δu ở cọc gần và cọc xa, fit Δu = a + b/Z: cọc #1 (Z = 5,7 m) Δu = 12,54 px, cọc #5 (Z = 29,6 m) Δu = 15,81 px. Có cả phần hằng số a = 16,40 px (lệch xoay) và phần b = −22,32 px·m tỉ lệ 1/Z (lệch tịnh tiến, ngược dấu nên làm cọc gần lệch ít hơn), nên `kind = both`. Hình `fig_cp4_du_vs_Z.png` | Phép thử 1/Z: θ ≈ 1,17°, d ≈ −2,79 cm. Quét lưới: θ = 1,17° (1,174°), d = −3,77 cm. RMS tái chiếu trước/sau khi sửa: 14,65 / 0,08 px | Quét lưới (θ, d) cực tiểu RMS pixel trên S0, rồi ᴮT_L_mới = make_T(rot_z(θ)·R_cũ, t_cũ + (0, d, 0)). θ > 0: LiDAR thật bị xoay ngược chiều kim đồng hồ khoảng 1,17°; d < 0: LiDAR thật lệch sang phải robot 3,8 cm | Tệp calib: `T_B_L` trong `calib.json`, bản đã sửa là `results/calib_corrected.json`. Giữ nguyên ᴮT_C theo quy ước của lab |
| Khi chạy: lệch 0,171 m ở 1,5 m/s và 0,084 m ở 0,75 m/s theo hướng chạy (khi dùng τ = 0); khi quay tại chỗ RMS lên tới 188,5 px | Timestamp LiDAR trễ hơn thời điểm đo thật một khoảng τ (driver gắn `scan_stamp` lúc nhận dữ liệu), nên pose nội suy ở sai thời điểm | (1) So độ dịch ở 1,5 và 0,75 m/s: tỉ lệ 0,171/0,084 = 2,05 ≈ tỉ lệ vận tốc 1,50/0,75 = 2,0, tức lệch tỉ lệ với v, không phải với 1/Z như lỗi extrinsics. (2) So đường cost ở S0 và S3: S0 phẳng (không phụ thuộc τ), S3 có đáy nhọn: 188,50 px ở τ = 0, 0,90 px ở τ ước lượng. Hình `fig_cp5_cost.png` | τ = 114,0 ms. Từ độ dời trong {W}: τ_S1 = 114,3 ms, τ_S2 = 111,7 ms. Độ dịch ở S1/S2 = 0,171 m / 0,084 m (tỉ lệ 2,05). RMS ở τ = 0 → τ ước lượng: S1 11,21 → 1,01 px; S2 1,44 → 1,17 px; S3 188,50 → 0,90 px | Lấy thời điểm đo thật của từng điểm t_point = scan_stamp − τ + t_rel; nội suy pose tại t_point; ghép camera theo `t_meas`; deskew từng vòng quét | Gốc lỗi nằm ở driver LiDAR gắn timestamp: nên gắn stamp lúc bắt đầu vòng quét, hoặc đồng bộ phần cứng (PTP/PPS). Trước khi sửa driver thì bù τ = 114,0 ms ở bước nội suy pose trong pipeline |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C?
   Camera và LiDAR cùng nhìn các cọc, nên mọi phép so khớp chỉ phụ thuộc vào ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Nếu nhân cả ᴮT_C và ᴮT_L với cùng một phép biến đổi cứng G (ᴮT_C → G·ᴮT_C, ᴮT_L → G·ᴮT_L) thì (G·ᴮT_C)⁻¹·G·ᴮT_L = ᶜT_L không đổi, nên các số đo pixel không đổi. Có vô số cặp (ᴮT_L, ᴮT_C) cho cùng một kết quả. Muốn tách ra thì cần một tham chiếu gắn với {B}, ví dụ chuyển động của robot (hiệu chuẩn hand-eye với odom) hoặc vật mốc đã biết vị trí trong {B}. Vì vậy lab quy ước giữ ᴮT_C và dồn toàn bộ sai số vào ᴮT_L.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3?
   - S0 (`curves.S0`): 0,85–1,00 px trên toàn dải −50…250 ms. Robot đứng yên nên pose ở mọi thời điểm như nhau; đổi τ không làm thay đổi gì, phần còn lại chỉ là nhiễu.
   - S2 (`curves.S2`): chỉ dao động 1,13–1,70 px trên toàn dải, đáy rất thoải. Cực tiểu riêng của S2 nằm ở 126 ms, lệch 12 ms so với τ chung 114,0 ms, tức S2 một mình không đủ để đạt ngưỡng 10 ms. Khi chạy thẳng, sai τ làm cọc dời một đoạn v·Δτ dọc trục nhìn: cọc chủ yếu đổi độ sâu, độ dời pixel chỉ khoảng f·X·v·Δτ/Z². Ở 0,75 m/s đoạn dời nhỏ (khoảng 7,5 cm mỗi 100 ms), nên gần như chìm trong nhiễu.
   - S1 (`curves.S1`): cực tiểu 1,01 px tại 114 ms, lên 11,21 px ở τ = 0 và 16,47 px ở 250 ms. Rõ hơn S2 vì vận tốc gấp đôi, nhưng vẫn thoải hơn S3.
   - S3 (`curves.S3`): đáy nhọn, cực tiểu 0,90 px tại 114 ms, 188,50 px ở τ = 0 và 275,84 px ở −50 ms. Khi quay 90°/s, sai Δτ làm cả cảnh xoay một góc ω·Δτ: mọi cọc ở mọi khoảng cách đều dời ngang khoảng f·ω·Δτ ≈ 800·1,57·0,01 ≈ 12,6 px cho mỗi 10 ms. Độ nhạy lớn và không giảm theo Z.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào?
   Với log đứng yên, ta tìm được lệch hình học giữa hai cảm biến (θ, d trong ᶜT_L, quy về ᴮT_L), và kiểm được K cùng các luồng (tần số, khoảng mất mẫu, bias gyro). Ta không tìm được τ vì cost phẳng, và không tách được lỗi ᴮT_L với ᴮT_C. Để hiệu chuẩn lại sau va chạm, log nên có: (a) một đoạn đứng yên với cọc ở cả gần lẫn xa, cả bên trái lẫn bên phải, để tách θ với d; (b) quay tại chỗ, tốt nhất cả hai chiều, để đo τ chính xác; (c) chạy thẳng ở ít nhất hai vận tốc để kiểm độ dời tỉ lệ với v, đối chiếu τ với kết quả của (b), và kiểm deskew. Thứ tự làm: sửa hình học trên đoạn đứng yên trước, rồi mới đo τ.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 105,0 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là −9,0 ms. Giải thích kết quả: với calib chưa sửa, lỗi hình học (θ ≈ 1,17°, d ≈ −3,8 cm) vẫn còn trong dữ liệu. Bộ ước lượng τ chỉ có một tham số, nên nó dùng τ để bù một phần lỗi hình học. Ở S3, một góc lệch yaw cố định trông giống như độ trễ thời gian: 1,17° ở 90°/s tương ứng khoảng 13 ms, cùng bậc với 9 ms đo được; phần còn lại đến từ lệch d và từ việc cộng cost của nhiều đoạn. Vì vậy phải sửa extrinsics (CP4) trước, rồi mới ước lượng τ. Trên log này, làm ngược lại thì τ lệch 9 ms, sát ngưỡng 10 ms của lab.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1)`. Pixel (720; 400) cho ra (0,45; −0,30) thay vì (0,1; 0,05) | Lấy cx từ `K[1, 2]` và cy từ `K[0, 2]` (đảo chỉ số). Với ảnh vuông cx = cy nên test không phát hiện được; ảnh 1280×720 có cx = 640 ≠ cy = 360 thì sai | Dùng cx = `K[0, 2]`, cy = `K[1, 2]` |
| B2 `frames.chain` | `chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2)` | Vòng lặp tính `out = T @ out`, nên chain(A, B, C) ra C @ B @ A (đảo thứ tự) | Đổi thành `out = out @ T` |
| B3 `frames.R_B_from_C` | `(1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3)`. Bản gốc cho (10; 1; −0,5) và định thức −1 | Hàng thứ hai (trục y_B) là [1, 0, 0], tức y_B = +x_C. Đúng phải là y_B = −x_C. Ma trận cũ là một phép phản xạ trái/phải, không phải phép xoay | Hàng thứ hai thành [−1, 0, 0]; kiểm lại det = +1 |
| B4 `timing.camera_time` | `ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4)` | Trả `t_recv` (lúc driver nhận ảnh, trễ 30 ms) thay vì `t_meas` (giữa lúc phơi sáng). Thử chạy lại `estimate_tau` trên log của tôi với `t_recv`: τ ra 83,75 ms thay vì 114,0 ms, tức lệch đúng khoảng 30 ms bằng độ trễ truyền | Trả `cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. **Đúng.** Ở S0, Δu từ 12,5 đến 15,8 px, còn |Δv| < 0,24 px (chỉ lệch ngang, đúng kiểu lỗi yaw/ngang). Sau khi sửa ᴮT_L với θ = 1,17° và d = −3,77 cm, RMS giảm từ 14,65 xuống 0,08 px, tức toàn bộ độ lệch khi đứng yên là do extrinsics. Đường cost S0 phẳng theo τ (0,85–1,00 px), xác nhận thời gian không góp phần.
2. **Đúng.** Ở τ = 0, cọc trong {W} bị dời 0,171 m ở S1. Với τ = 114,0 ms, độ dời còn 0,0007 m. Dấu dương (theo hướng chạy) khớp với việc stamp trễ nên dùng pose muộn hơn.
3. **Đúng, và cả hai loại cùng có mặt.** Fit Δu = a + b/Z cho a = 16,40 px (phần xoay, không đổi theo Z) và b = −22,32 px·m (phần tịnh tiến, giảm theo 1/Z): ở cọc gần 5,7 m phần tịnh tiến là khoảng −3,9 px, ở cọc xa 29,6 m chỉ còn khoảng −0,8 px. Dự đoán không nói trước log có cả hai loại; kết quả là `kind = both`. Chi tiết tôi chưa lường trước: ở log này hai phần ngược dấu, nên cọc gần lại lệch *ít* hơn cọc xa. Ngoài ra phép thử 1/Z cho d = −2,79 cm, lệch 1,0 cm so với quét lưới (−3,77 cm), vì phép thử bỏ qua khoảng cách 0,3 m giữa camera và LiDAR theo trục x.
4. **Đúng.** Độ dời 0,171 m ở 1,50 m/s và 0,084 m ở 0,75 m/s, tỉ lệ 2,05 ≈ 2. Hai giá trị τ suy ra từ hai vận tốc (114,3 và 111,7 ms) gần nhau. Lỗi extrinsics thì không đổi theo vận tốc: nó đã được sửa ở CP4 trước khi đo.
5. **Đúng.** S3 có đáy nhọn nhất (188,50 px ở τ = 0, 0,90 px ở τ ước lượng), S0 phẳng. Chỗ tôi đánh giá thấp: S2 gần như không đo được τ (đường cost chỉ dao động 1,13–1,70 px trên dải 300 ms, cực tiểu lệch 12 ms), kém hơn tôi nghĩ. Ngoài ra tôi không dự đoán được rằng calib sai làm τ lệch 9 ms (105,0 so với 114,0 ms), tức lỗi hình học và lỗi thời gian lẫn vào nhau khi robot quay.
6. **Đúng.** Encoder sai 0,61 m, IMU 16,51 m, giữ mẫu GNSS cuối 45,00 m. Thứ tự đúng như dự đoán. Trung bình IMU với encoder (8,56 m) tệ hơn encoder đứng riêng: trộn nguồn phải có trọng số theo độ bất định, không lấy trung bình đều.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,1406 / 0,0165 m (`results/cp5_deskew.json`, đoạn S3, trung vị trên 32 vòng quét).

Deskew sửa được gì, không sửa được gì: deskew đưa mọi điểm của một vòng quét (100 ms) về hệ {B} tại cùng một thời điểm t0, dùng pose nội suy cho thời điểm đo của từng điểm. Nhờ đó nó sửa được méo do robot chuyển động trong lúc quét: khi quay 90°/s, robot xoay khoảng 9° trong một vòng nên tường bị cong (14,1 cm), sau deskew thẳng lại còn 1,6 cm. Deskew không sửa được: lệch giữa các vòng quét hay giữa LiDAR với camera (cần nội suy pose về mốc camera như CP5); sai τ (deskew cần biết τ đúng để tính t0 = scan_stamp − τ); lỗi extrinsics; sai số của chính odometry; và vật thể tự chuyển động trong cảnh (deskew giả định cảnh đứng yên).

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?

- **Odometry được coi là đúng** (nhiễu 2 mm, 0,03°). Trên robot thật, odom trượt bánh và trôi, nên τ và deskew sẽ kém chính xác hơn; nên dùng pose đã hợp nhất (IMU + encoder + GNSS/LiDAR odometry).
- **Chuyển động phẳng, chỉ có yaw.** Không có pitch/roll khi phanh hay đi qua gờ, và mô hình sửa chỉ có (θ, d). Thực tế cần hiệu chuẩn đủ 6 bậc tự do.
- **τ không đổi.** Trên máy thật, độ trễ có jitter và trôi theo tải CPU/mạng; một giá trị τ duy nhất có thể không đủ, nên ưu tiên đồng bộ phần cứng (PTP/PPS) thay vì bù bằng phần mềm.
- **Vật mốc lý tưởng:** cọc phản quang đứng yên, điểm LiDAR đã phân đoạn sẵn, camera phát hiện đã cho sẵn, không méo ống kính (dist = 0), không rolling shutter. Với người đi bộ thật, vật tự chuyển động nên không tách được lỗi thời gian khỏi chuyển động của vật; detector có nhiễu và lệch bounding box lớn hơn 0,08 px rất nhiều.
- **Ít vật mốc** (5 cọc trong S0) và khoảng cách cố định. Kết quả θ, d phụ thuộc vào việc có cọc ở nhiều khoảng cách; thực tế cần bố trí bảng hiệu chuẩn có chủ đích.
- Vì vậy các con số (θ = 1,17°, d = −3,77 cm, τ = 114,0 ms) chỉ đúng cho log mô phỏng này. Còn phương pháp (đứng yên để đo hình học, quay để đo τ, sửa hình học trước thời gian) thì áp dụng được cho robot thật.
