# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai extrinsics ᴮT_L (LiDAR lắp lệch một góc θ quanh trục đứng và/hoặc lệch ngang d so với calib). Đứng yên thì độ trễ thời gian không gây lệch, nên chỉ còn lỗi hình học. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Lệch thời gian τ giữa timestamp LiDAR và thời điểm đo thật: dùng pose sai thời điểm nên điểm bị dịch khoảng v·τ theo hướng chạy (kèm méo trong một vòng quét). |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến d: Δu ≈ fx·d/Z, giảm theo 1/Z (vật gần lệch nhiều). Lệch xoay θ cho Δu ≈ fx·tanθ, gần như không đổi theo khoảng cách. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do độ trễ τ: độ dịch trong thế giới ≈ v·τ, tăng tuyến tính theo vận tốc (0,75 m/s lệch khoảng một nửa so với 1,5 m/s). Lệch extrinsics không phụ thuộc vận tốc. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | S3 quay 90°/s: khi quay, điểm ở xa dịch theo ω·τ·Z nên lệch lớn và đổi nhanh, cost theo τ có đáy nhọn. S0 không đo được, S2 đo kém hơn S1. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder (odometry bánh xe): sai số tăng gần tuyến tính theo quãng đường. IMU tích phân hai lần nên sai số tăng theo t², sau 30 s rất lớn. Giữ mẫu cuối thì sai bằng toàn bộ quãng đã đi. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29,998 (626 khung) | 2 khoảng: t = 9,207 s dài 66,4 ms; t = 12,273 s dài 67,1 ms (mỗi lần mất 1 khung, chu kỳ 33,3 ms) | — |
| LiDAR | 10,000 (209 vòng quét) | không có | 82,5 |
| odom | 100,000 (2099 mẫu) | không có | 9,86 |
| GNSS | 10,000 (179 mẫu) | 1 khoảng: t = 11,95 s dài 3,10 s | 2051,6 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 23,5, encoder 0,272, giữ mẫu GNSS cuối 45,0 (robot đi thật 45,0 m trong 30 s). Trung bình IMU và encoder là 11,9 m, tệ hơn dùng riêng encoder.

Vì sao sai số vị trí của IMU tăng theo t²: IMU đo gia tốc và tốc độ quay, vị trí phải tích phân hai lần. Một bias hằng b ở gia tốc cho sai số vận tốc b·t rồi sai số vị trí ½·b·t². Bias con quay (ước lượng 0,0139 rad/s, khoảng 0,80°/s) làm hướng sai tăng tuyến tính theo t; robot vẫn đi tới với vận tốc v nên sai số ngang cũng tăng theo t². Trên log, yaw trôi 0,064 rad trong cửa sổ 0,2 đến 4,8 s, ngoại suy 60 s thành khoảng 47,9°. Encoder đo trực tiếp quãng đường nên chỉ tích luỹ sai số tỷ lệ với quãng đường (0,272 m trên 45,0 m). Giữ mẫu GNSS cuối thì sai bằng toàn bộ quãng đã đi. Hình: `results/fig_cp1_drift.png`.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 19,5 đến 25,5 px (chủ yếu theo u, \|dv\| ≤ 0,15 px) | Sai extrinsics ᴮT_L: xoay θ quanh trục đứng cộng lệch ngang d (kết quả `kind` = both) | Dùng đoạn S0 (đứng yên, τ không ảnh hưởng), vẽ du theo Z rồi khớp du = a + b/Z: a không đổi theo khoảng cách (do θ), b/Z giảm theo 1/Z (do d) | θ = −1,31°, d = −4,14 cm (classify cho d xấp xỉ −5,18 cm); RMS tái chiếu trước/sau khi sửa: 21,41 / 0,049 px | Tìm lại (θ, d) bằng lưới thô rồi lưới mịn, cực tiểu RMS tái chiếu; cập nhật ᴮT_L = make_T(rot_z(θ)·R_cũ, t_cũ + (0, d, 0)) | `starter/extrinsics.py` (`refine_extrinsics`); kết quả ở `results/calib_corrected.json` (T_B_L) |
| Khi chạy: lệch 0,119 m (S1, 1,5 m/s) và 0,058 m (S2, 0,75 m/s) khi τ = 0 | Lệch thời gian τ giữa LiDAR và camera/odom: pose lấy sai thời điểm nên điểm dịch ≈ v·τ | So S1 với S2: độ dịch tỷ lệ với v (tỷ lệ 2,03 so với v1/v2 = 2,00), khác lệch extrinsics vốn có cả khi v = 0; rồi quét τ và tìm cực tiểu cost (S3 nhọn nhất) | τ = 78,5 ms; độ dịch ở S1/S2 = 0,119 / 0,058 m khi τ = 0 (RMS 7,96 / 1,12 px), còn −0,0004 / −0,0009 m (RMS 1,04 / 1,00 px) sau khi bù τ | Ghép ở thời điểm đo thật: nội suy pose tại t − τ với τ = 78,5 ms; dùng thời điểm đo (t_meas), không dùng lúc nhận | `starter/timing.py` (`camera_time`, `project_center_at_camera_time`, `estimate_tau`) |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Ảnh chỉ cho thấy LiDAR nằm đâu trong ảnh, tức đo đại lượng tương đối ᶜT_L = (ᴮT_C)⁻¹·ᴮT_L. Nhân trái cả ᴮT_C và ᴮT_L với cùng một phép biến đổi X thì (X·ᴮT_C)⁻¹·(X·ᴮT_L) = (ᴮT_C)⁻¹·X⁻¹·X·ᴮT_L = ᶜT_L, không đổi. Lỗi của ᴮT_L và của ᴮT_C bù cho nhau mà ảnh không phân biệt được. Muốn tách cần phép đo độc lập gắn với khung {B} (ví dụ vị trí thật của vật trong khung thân xe). Vì vậy `calib_corrected.json` chỉ sửa T_B_L và giữ nguyên T_B_C (quy ước gom toàn bộ lỗi vào ᴮT_L).
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Cost là RMS tái chiếu khi thử từng τ; điểm dịch một đoạn tỷ lệ với tốc độ thay đổi của pose. `curves.S0`: robot đứng yên nên đổi τ không đổi gì, cost phẳng 0,86 đến 0,98 px (biên độ 0,12 px, cực tiểu giả tại −36 ms là nhiễu). `curves.S2` (0,75 m/s): dịch ≈ v·δτ nhỏ, cost từ 0,965 px (tại 84 ms) lên tối đa 1,72 px, biên độ 0,75 px nên đáy thoải, cực tiểu kém xác định. `curves.S1` (1,5 m/s): biên độ 20,8 px, cực tiểu 1,05 px tại 78 ms. `curves.S3` (quay 90°/s): trong ảnh điểm dịch cỡ f·ω·δτ ≈ 800 × 1,57 × δτ ≈ 1,26 px mỗi ms, nên cost tăng từ 1,45 px (78 ms) lên 301 px, đáy nhọn (cách đáy ±20 ms cost đã là 33,7 / 32,3 px). Hình `results/fig_cp5_cost.png` (trục tung log) cho thấy S3 hẹp nhất, S1 vừa, S2 và S0 gần phẳng. Tổng (`total`) cực tiểu 1,056 px tại 78 ms.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Tìm được extrinsics (θ và d) nhờ nhiều cọc ở các khoảng cách Z khác nhau (S0 có 6 cọc, Z = 5,7 đến 34,7 m), vì du = a + b/Z tách được phần không đổi và phần theo 1/Z. Không tìm được τ (cost S0 phẳng) và không kiểm được ghép thời gian hay méo trong vòng quét. Muốn hiệu chuẩn lại sau va chạm, log cần: một đoạn đứng yên nhìn nhiều vật ở nhiều khoảng cách (cho θ, d), một đoạn chạy thẳng (S1, độ dịch v·τ; thêm một tốc độ thứ hai để thấy tỷ lệ theo v) và một đoạn quay (S3, nhạy nhất với τ).
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 95,75 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là 17,25 ms (τ đã sửa = 78,5 ms). Giải thích kết quả: khi extrinsics còn sai (RMS tái chiếu 21,41 px ở S0), phần lệch hình học này không phải do thời gian, nhưng bộ ước lượng chỉ có một tham số τ để giảm cost nên nhận luôn phần lệch đó vào τ. Ở S3 mỗi ms của τ đổi điểm ảnh cỡ 1,26 px, nên 21,4 px tương ứng khoảng 17 ms, cùng bậc với 17,25 ms. Kết luận: sửa extrinsics (CP4) trước rồi mới ước τ (CP5). Kiểm chéo: ở τ = 0, độ dịch S1/S2 cho τ_S1 = 79,06 ms và τ_S2 = 77,73 ms, đều gần 78,5 ms.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | AssertionError: normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K (lỗi cài sẵn B1); assert array([ 0.45, -0.3 ]) == approx([0.1 ±...05 ± 5.0e-08]) (obtained 0.45/-0.3, expected 0.1/0.05; tests/test_cp2_camera.py:27). Kéo theo test_backproject_roundtrip và test_ray_slide21 fail. | x dùng K[1,2] (cy) và y dùng K[0,2] (cx), tức lấy ngược cx, cy. Ảnh vuông có cx = cy nên không lộ; ảnh 1280×720 thì sai. | x = (u − K[0,2]) / K[0,0]; y = (v − K[1,2]) / K[1,1] |
| B2 `frames.chain` | AssertionError: chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước (lỗi cài sẵn B2); Mismatched elements: 2 / 16; (0,3) Obtained 1.0 Expected -1.0; (1,3) Obtained 2.0 Expected 1.2246e-16 (tests/test_cp3_frames.py::test_chain_order_b2). Kéo theo test_lidar_to_camera_slide36 (Obtained [1, 1.2, 6.6] thay vì [1, 0.3, 5.7]) và test_lidar_to_camera_random fail. | Nhân ngược thứ tự: out = T @ out nên chain(A,B) = B @ A. Phép biến đổi không giao hoán nên phần tịnh tiến sai. | out = out @ T, để chain(A,B,C) = A @ B @ C |
| B3 `frames.R_B_from_C` | AssertionError: (1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục (lỗi cài sẵn B3); Mismatched elements: 1 / 3; Index 1 Obtained 1.0 Expected -1.0 (tests/test_cp3_frames.py::test_R_B_from_C_slide29_b3) | Hàng 2 của R_B_from_C là [1,0,0] thay vì [−1,0,0]: sai dấu y_B = −x_C. Ma trận cũ có det = −1 (phép phản xạ, không phải phép xoay). | Hàng 2 thành [−1,0,0]: R = [[0,0,1],[−1,0,0],[0,−1,0]], det = +1 |
| B4 `timing.camera_time` | tests\test_cp5_timing.py:30: AssertionError: ghép theo thời điểm đo, không theo lúc nhận (lỗi cài sẵn B4); assert array([1.03, 2.03]) == approx([1.0 ±....0 ± 2.0e-06]); Mismatched elements: 2 / 2: Max absolute difference: 0.030000000000000027; Index 0: Obtained 1.03, Expected 1.0 ± 1.0e-06; Index 1: Obtained 2.03, Expected 2.0 ± 2.0e-06 (FAILED tests/test_cp5_timing.py::test_camera_time_b4) | Trả `t_recv` (lúc driver nhận ảnh) thay vì thời điểm đo; τ ước lượng bị lệch thêm đúng độ trễ truyền (ở test là 0,03 s). | Trả `t_meas` (giữa thời gian phơi sáng) |

## 6. Đối chiếu dự đoán

Với từng dự đoán ở mục 1: đúng hay sai, và vì sao (dẫn số đo).

1. Dự đoán 1: ĐÚNG. Đứng yên (S0) du vẫn từ −25,5 px (Z = 5,72 m) đến −19,5 px (Z = 34,68 m), còn dv ≈ 0 (|dv| ≤ 0,15 px). Đó là lỗi hình học: θ = −1,31° và d = −4,14 cm, RMS tái chiếu 21,41 px giảm còn 0,049 px sau khi sửa ᴮT_L. Độ trễ thời gian không ảnh hưởng vì S0 không chuyển động (cost S0 phẳng).
2. Dự đoán 2: ĐÚNG. Khi chạy, điểm dịch theo hướng chạy do τ = 78,5 ms. Ở S1 (v = 1,4999 m/s), τ = 0 cho dx = 0,119 m, gần v·τ = 1,4999 × 0,0785 ≈ 0,118 m; RMS S1 là 7,96 px, sau khi bù còn 1,04 px. Méo trong một vòng quét cũng có thật (mục 7).
3. Dự đoán 3: ĐÚNG. Phần do d giảm theo 1/Z, phần do θ gần như không đổi. Khớp du = a + b/Z cho a = −18,32 px, b = −41,45 px·m. Kiểm: fx·tanθ = 800 × tan(−1,31°) ≈ −18,3 px khớp a; b/Z là −7,2 px ở Z = 5,7 m và −1,2 px ở Z = 34,7 m, vật gần lệch nhiều hơn. Khác dự đoán ở chỗ log có cả hai loại lệch cùng lúc (`kind` = both). Dự đoán chưa nêu dấu: cả θ và d đều âm.
4. Dự đoán 4: ĐÚNG. Độ dịch tỷ lệ với v: 0,1186 m ở 1,4999 m/s và 0,0583 m ở 0,7504 m/s, tỷ lệ 2,03 (v1/v2 = 2,00), tức S2 lệch khoảng một nửa S1. Lệch extrinsics không phụ thuộc v: S0 (v = 0) vẫn lệch 19,5 đến 25,5 px.
5. Dự đoán 5: ĐÚNG. S3 (quay 90°/s) đo τ rõ nhất: cost tăng từ 1,45 px lên 301 px (đáy nhọn; RMS khi τ = 0 là 128,9 px), S1 biên độ 20,8 px, S2 chỉ 0,75 px (đo kém hơn S1), S0 phẳng (biên độ 0,12 px, cực tiểu giả −36 ms). Cơ chế ω·τ·Z trong dự đoán đúng về hướng; trong ảnh độ dịch cỡ f·ω·δτ ≈ 1,26 px/ms.
6. Dự đoán 6: ĐÚNG. Sau 30 s mất GNSS (đi 45,0 m): encoder sai 0,272 m, IMU sai 23,5 m, giữ mẫu GNSS cuối sai 45,0 m (đúng bằng quãng đã đi). Encoder tốt nhất. Lưu ý phép đo chỉ có một mốc 30 s nên chưa kiểm được đường t² hay tuyến tính; bằng chứng gián tiếp là bias con quay 0,0139 rad/s làm yaw trôi 0,064 rad trong cửa sổ 4,6 s. Mô phỏng không có trượt bánh nên encoder tốt hơn thực tế.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0,1422 / 0,0165 m (`results/cp5_deskew.json`, đoạn S3, 32 vòng quét), tức giảm khoảng 8,6 lần.

Deskew sửa được gì, không sửa được gì: sửa méo trong một vòng quét. LiDAR quay mất 100 ms, các điểm bắn ở thời điểm khác nhau trong lúc robot xoay 90°/s nên tường thẳng bị cong; deskew dùng pose nội suy theo timestamp từng điểm để đưa mọi điểm về một thời điểm chung. Không sửa được: lệch τ hệ thống giữa các cảm biến (phải bù riêng, mục 3), lệch extrinsics, trôi của odom, nhiễu đo; phần 0,0165 m còn lại là các sai số kiểu này. Nó cũng giả định pose nội suy đủ chính xác trong từng vòng quét.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?

- Độ đều của đồng hồ: odom và IMU có jitter p95 gần 0 (cỡ 1e-12 ms) và đúng 100 Hz, 200 Hz; camera jitter 0,56 ms. Robot thật có jitter và trôi đồng hồ lớn hơn, τ không hằng, nên 78,5 ms chỉ đúng cho log này.
- Ống kính và hình học: hệ số méo bằng 0 (`dist` toàn 0) và K chính xác; lỗi extrinsics chỉ gồm xoay quanh trục đứng và lệch ngang. Robot thật còn méo ống kính và lệch 6 bậc tự do (nghiêng, độ cao), nên RMS 0,049 px không phải độ chính xác kỳ vọng trên robot thật.
- Chuyển động: các đoạn S0 đến S3 sạch (đứng yên, hai tốc độ, quay); robot thật không chạy đều, τ và extrinsics khó tách hơn (mục 4).
- Cảm biến: bias gyro hằng, mất GNSS gọn một lần, encoder không trượt bánh, nên kết luận "encoder tốt nhất" (0,272 m) là lạc quan; trên nền trơn encoder sai nhiều hơn.
- Cọc: tâm cọc trích sạch (chỉ 6 cọc, Z = 5,7 đến 34,7 m); robot thật có nhiễu phát hiện và nhầm vật.
- Chỉ một log, một camera và một LiDAR, nên chưa kiểm được độ lặp lại.
