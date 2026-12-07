# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Claude Code, mô hình Claude Opus 5.5 (orchestrator) | Điều phối các bước; tự viết CP1 (`starter/sensors.py`) vì agent CP1 bị chặn; điền 6 dự đoán ở mục 1 theo yêu cầu của học viên; chạy `run.py all` và commit. | Lúc lập kế hoạch khẳng định máy đã cài `gh`, thực tế không có; phát hiện khi lệnh báo `command not found`, nên chuyển sang dùng `git remote` thường. |
| Claude Sonnet (subagent) | Viết CP2 (`camera.py`), CP3 (`frames.py`), CP4 (`extrinsics.py`), CP5 (`timing.py`) và bản nháp báo cáo này. | `classify_offset` cho d xấp xỉ −5,18 cm vì bỏ qua khoảng cách camera–LiDAR (0,3 m theo trục x), còn `refine_extrinsics` cho −4,14 cm (lệch khoảng 1 cm). Phát hiện khi so hai kết quả trong `results/cp4_extrinsics.json` và thấy chỉ bản tinh chỉnh đưa RMS tái chiếu từ 21,41 xuống 0,049 px. Ngoài ra: B1 chỉ lộ sau khi cài xong các TODO (trước đó mọi test fail vì NotImplementedError) và vì ảnh vuông che lỗi cx, cy nên phải kiểm với ảnh 1280×720. Test CP4 không in θ, d nên số liệu lấy từ `results/cp4_extrinsics.json`, không phải từ log test. |
| Claude Haiku (subagent) | Kiểm tra chéo kết quả của các bước. | Chưa có chỗ sai nào được ghi nhận từ Haiku. |

Học viên cần tự rà và giải thích được từng dòng mã và từng số trong báo cáo khi vấn đáp; bản nháp này do AI soạn từ `results/*.json`, không thay thế việc hiểu bài.

Một kết quả có thể tự kiểm chứng: fx·tanθ = 800 × tan(−1,3116°) ≈ −18,32 px, đúng bằng hệ số a trong khớp du = a + b/Z của `results/cp4_extrinsics.json`; và d = b/fx = −41,45 / 800 ≈ −5,18 cm khớp `classify.d_m`. Cách kiểm: tính tay bằng máy tính rồi so với JSON. Kiểm tương tự: độ dịch S1 / S2 ở τ = 0 là 0,1186 / 0,0583 m, tỷ lệ 2,03, khớp tỷ lệ vận tốc 1,4999 / 0,7504 = 2,00.

## Việc tốn nhiều thời gian nhất

Theo nhật ký điều phối, việc mất nhiều công nhất là tách các nguồn lệch: extrinsics (θ, d) và thời gian (τ) chồng lên nhau. Với calib ban đầu, τ ước lượng ra 95,75 ms, lệch 17,25 ms so với 78,5 ms sau khi sửa extrinsics, nên phải làm CP4 trước CP5. Ngoài ra là tìm B1 (ảnh vuông che lỗi cx, cy) và hiểu vì sao đáy cost S2 thoải còn S3 nhọn. Học viên cần tự ghi lại thời gian thực tế của mình ở mục này khi rà.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra độ trễ τ có hằng hay không: chạy lại đoạn quay tại chỗ (như S3) vài lần ở các thời điểm khác nhau và so các cực tiểu cost. Trong log mô phỏng τ = 78,5 ms cố định, nhưng robot thật có đồng hồ trôi và jitter, nên cần biết τ có ổn định không trước khi tin vào deskew và ghép thời gian. Kiểm thêm: đồng bộ đồng hồ (PTP/NTP) giữa các cảm biến và ᴮT_L sau va chạm bằng cách chạy lại đoạn đứng yên nhìn nhiều vật ở các khoảng cách khác nhau.
