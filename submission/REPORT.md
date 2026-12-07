# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Sai số hiệu chuẩn ngoại tham (extrinsics `T_B_L` / `T_B_C`), tức là góc xoay hoặc vị trí lắp đặt thực tế của LiDAR so với camera bị lệch so với giá trị khai báo trong `calib.json`. Khi robot đứng yên thì độ trễ thời gian không gây lệch nên chỉ có thể do sai số hình học. |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Lệch đồng bộ thời gian (timestamp của LiDAR bị trễ/lệch $\tau$ so với thời điểm đo thật hoặc không nội suy pose về cùng mốc chụp ảnh) khiến điểm LiDAR ở thời điểm cũ được chiếu vào ảnh ở thời điểm mới trong khi robot đã di chuyển một đoạn $v \cdot \Delta t$. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến (dịch vị trí cảm biến $d$) làm độ lệch pixel $\Delta u \approx f \cdot d / Z$ tỉ lệ nghịch với khoảng cách $Z$ (vật càng gần lệch pixel càng lớn, vật càng xa lệch càng nhỏ); còn lệch xoay góc $\theta$ làm $\Delta u \approx f \cdot \tan\theta$ gần như không đổi theo $Z$. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do sai đồng bộ thời gian ($\tau$) thay đổi tỉ lệ thuận theo vận tốc: độ dịch vật trong không gian tỉ lệ với $v \cdot \Delta\tau$ (khi chạy thẳng) hoặc $\omega \cdot \Delta\tau$ (khi quay). Robot chạy càng nhanh thì độ lệch càng lớn. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Đoạn S3 (quay tại chỗ 90°/s), vì khi quay nhanh mọi vật trong ảnh đều dịch ngang rất lớn theo góc quay ($\Delta u \approx f \cdot \omega \cdot \Delta\tau$, không suy giảm theo khoảng cách $Z$), nên sai số pixel nhạy nhất với $\tau$. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder đáng tin nhất, vì giữ mẫu GNSS cuối sẽ đứng yên tại chỗ (sai số bằng đúng quãng đường đi được), còn tích phân hai lần gia tốc IMU sẽ khuếch đại bias theo $\frac{1}{2} b_a t^2$ tăng rất nhanh sau 30 s; trong khi encoder đo trực tiếp quãng đường bánh xe nên sai số chỉ tăng tuyến tính nhỏ theo thời gian/trượt bánh. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json` (log của MSHV `202603735`):

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 30,00 | `[11,507 s; 0,0994 s]` (mất 2 khung ảnh) | — |
| LiDAR | 10,00 | Không có (`[]`) | 73,64 |
| odom | 100,00 | Không có (`[]`) | 9,84 |
| GNSS | 10,00 | `[11,950 s; 3,100 s]` (mất tín hiệu ~3 s dưới mái che) | 2052,17 |

*(Ngoài ra, luồng IMU chạy ở 200,00 Hz, không mất mẫu, bias gyro ước lượng ở S0 là 0,00835 rad/s, tương đương trôi yaw ngoại suy 28,72° sau 60 s.)*

Sai số vị trí sau 30 s mất GNSS (m): IMU **13,75 m** (`13,753 m`), encoder **0,66 m** (`0,656 m`), giữ mẫu GNSS cuối **45,00 m** (trên quãng đường thật 45,0 m; hình dẫn chứng: `results/fig_cp1_drift.png`).

Vì sao sai số vị trí của IMU tăng theo t²: Gia tốc kế có sai số lệch tĩnh (bias) $b_a \neq 0$ (cùng nhiễu). Khi tích phân lần thứ nhất theo thời gian để suy ra vận tốc, sai số vận tốc tích luỹ tuyến tính $\Delta v(t) = \int_0^t b_a\,d\tau = b_a t$. Khi tiếp tục tích phân lần thứ hai từ vận tốc ra vị trí, sai số vị trí tích luỹ thành $\Delta p(t) = \int_0^t b_a \tau\,d\tau = \frac{1}{2} b_a t^2$. Do đó thời gian mất GNSS tăng gấp đôi thì sai số vị trí tăng gấp bốn ($\Delta p(2t) = 4\Delta p(t)$), làm IMU trôi tới 13,75 m chỉ sau 30 s.

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch **17,1–19,6 px** (RMS **18,72 px**) | Sai số lắp đặt ngoại tham (extrinsics `T_B_L`) kết hợp **cả lệch xoay yaw ($\theta$) lẫn lệch tịnh tiến ngang ($d$)** (`kind = "both"`). Khi đứng yên độ trễ thời gian không gây lệch. | Đo `du = u_LiDAR - u_camera` trên 5 cọc ở các khoảng cách khác nhau trong đoạn đứng yên S0 (gần nhất #1 ở $Z = 5,67$ m: `du = 17,06 px`; xa nhất #6 ở $Z = 34,70$ m: `du = 19,64 px`) rồi khớp tuyến tính $\Delta u = a + b/Z$ (`results/fig_cp4_du_vs_Z.png`). Tung độ gốc $a = 20,10$ px $\neq 0$ chứng tỏ có lệch xoay; độ dốc $b = -17,68$ px·m $\neq 0$ chứng tỏ có thêm lệch tịnh tiến ngang. | `classify_offset`: $\theta = 1,440°$, $d = -2,21$ cm ($a = 20,10$ px, $b = -17,68$ px·m). `refine_extrinsics`: **$\theta = 1,448°$**, **$d = -3,51$ cm**; RMS tái chiếu trước/sau khi sửa: **18,72 px → 0,074 px** (`results/cp4_extrinsics.json`). | Cập nhật `T_B_L_mới = make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0))` (giữ nguyên `T_B_C` theo quy ước lab). | Tệp hiệu chuẩn ngoại tham (`calib.json` → xuất ra `results/calib_corrected.json`), không sửa trong code chiếu ảnh. |
| Khi chạy: lệch **0,131 m** ở 1,5 m/s và **0,067 m** ở 0,75 m/s (RMS pixel tại $\tau=0$: S1 **8,77 px**, S3 **143,81 px**) | Lệch đồng bộ thời gian LiDAR (**$\tau \approx 87,25$ ms**, do `scan_stamp` bị gắn trễ lúc driver nhận thay vì đầu vòng quét thật) kết hợp thiếu nội suy/bù chuyển động ego-motion giữa lúc LiDAR đo và lúc camera chụp. | (1) Phép thử vận tốc (`world_shift` tại $\tau=0$): độ dịch dọc $x$ của tâm cọc ở S1 ($v = 1,50$ m/s) là `0,1309 m`, ở S2 ($v = 0,75$ m/s) là `0,0672 m`, tỉ số $dx_{S1}/dx_{S2} = 1,949 \approx v_{S1}/v_{S2} = 2,00$ (xác nhận dịch tỉ lệ với $v \cdot \tau$). (2) So đường cost theo $\tau$ giữa S0 đứng yên (phẳng quanh `0,84–0,94 px`) và S3 quay 90°/s (đáy cực nhọn, giảm từ `143,81 px` tại $\tau=0$ xuống `1,16 px` tại $\tau = 87,25$ ms, `results/fig_cp5_cost.png`). | **$\tau = 87,25$ ms**; độ dịch tại $\tau=0$: S1 = `0,1309 m` ($\tau_{S1} = 87,27$ ms), S2 = `0,0672 m` ($\tau_{S2} = 89,55$ ms), tỉ số `S1/S2 = 1,95`; sau khi bù $\tau$: độ dịch còn `0,0004 m` (S1) và `0,0012 m` (S2), RMS pixel giảm xuống `1,01 px` (S1), `1,11 px` (S2), `1,16 px` (S3) (`results/cp5_time.json`). | Trừ độ trễ cố định $\tau$ khỏi `scan_stamp` (tức $t_{\text{point}} = \text{scan\_stamp} - \tau + t_{\text{rel}}$), ghép camera theo `t_meas` (không dùng `t_recv`), và nội suy pose odometry đưa điểm LiDAR từ mốc $t_{\text{point}}$ sang mốc $t_{\text{cam}}$ (cũng như deskew trong một vòng quét). | (a) **Driver LiDAR/đồng bộ đồng hồ (PTP/NTP/hardware trigger)**: sửa nơi gắn `scan_stamp` để khớp thời điểm quét thật và dùng `t_meas` cho camera; (b) **Pipeline chiếu/fusion**: bổ sung bước nội suy pose (`interp_pose`) và bù ego-motion (`project_center_at_camera_time`, `deskew_scan`). |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C?
   Phép chiếu từ LiDAR sang camera chỉ đi qua phép biến đổi tương đối $^C T_L = ({}^B T_C)^{-1} {}^B T_L$. Nếu ta cùng nhân bên trái cả ${}^B T_C$ và ${}^B T_L$ với một phép biến đổi cứng $E$ bất kỳ (tức xoay/dịch chung cả cụm giá đỡ camera + LiDAR đối với thân robot `{B}`), thì $({}^B T_C')^{-1} {}^B T_L' = (E {}^B T_C)^{-1} (E {}^B T_L) = ({}^B T_C)^{-1} E^{-1} E {}^B T_L = {}^C T_L$ hoàn toàn không đổi. Vì ở S0 ta chỉ so khớp trực tiếp giữa dữ liệu LiDAR và dữ liệu ảnh camera (không có mốc ngoại lai gắn vào `{B}` độc lập), không thể quan sát được sai số nằm ở ${}^B T_L$ hay ${}^B T_C$ — do đó lab quy ước giữ cố định ${}^B T_C$ và dồn toàn bộ hiệu chỉnh vào ${}^B T_L$.

2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost.
   Trong `results/cp5_time.json` (quét $\tau \in [-50, 250]$ ms, hình `results/fig_cp5_cost.png`):
   - **S0 (đứng yên, $v=0, \omega=0$):** Đường `curves.S0` (trên `675` cặp hợp lệ) hoàn toàn phẳng trong khoảng **0,841–0,940 px** (tại 0 ms là 0,882 px, tại 88 ms là 0,894 px). Do pose robot không đổi theo thời gian, nội suy pose ở $t - \tau$ cho kết quả giống hệt nhau với mọi $\tau$ nên $\tau$ **không quan sát được** (unobservable).
   - **S2 (chạy thẳng chậm $0,75$ m/s):** Đường `curves.S2` có đáy rất thoải, chỉ biến thiên nhẹ từ **1,102 px** (cực tiểu ở 90 ms) tới **1,683 px** (tại 0 ms là 1,333 px). Nguyên nhân là khi chạy thẳng dọc trục quang $Z$, dịch chuyển $v\Delta\tau$ nhỏ và chủ yếu làm thay đổi độ sâu $Z$ chứ ít làm dịch ngang pixel ($\Delta u \approx f \cdot \frac{X}{Z^2} v\Delta\tau$, bị suy giảm theo $1/Z^2$ nên với cọc xa hầu như chỉ lớn hơn nhiễu camera ~1 px một chút).
   - **S1 (chạy thẳng nhanh $1,50$ m/s):** Đường `curves.S1` rõ hơn S2 gấp đôi về vận tốc và có thêm các cọc gần, biến thiên từ **1,012 px** (cực tiểu tại 86 ms) lên **20,537 px** (tại 0 ms là 8,772 px).
   - **S3 (quay tại chỗ $90°/\text{s} \approx 1,57$ rad/s):** Đường `curves.S3` có đáy **cực kỳ nhọn**, tăng vọt từ **1,580 px** (tại 88 ms trên lưới thô; xuống **1,158 px** tại 87,25 ms) lên **143,814 px** (tại 0 ms) và **283,839 px** ở biên dải quét. Khi robot quay, mọi điểm đều dịch ngang với độ nhạy lớn $\Delta u \approx f \cdot \omega \cdot \Delta\tau \approx 800 \times 1,57 \times \Delta\tau \approx 1,26$ px/ms, không suy giảm theo khoảng cách $Z$, nên định vị cực tiểu $\tau$ chính xác tới cỡ sub-millisecond.

3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào?
   - **Chỉ có log đứng yên (S0):** Tìm được chính xác sai số ngoại tham giữa LiDAR và camera (${}^C T_L$: $\theta, d$, với điều kiện có ít nhất 2 cọc ở các khoảng cách $Z$ khác nhau để tách xoay và tịnh tiến) và ước lượng được bias tĩnh của IMU; nhưng **không tìm được** độ lệch thời gian $\tau$, không kiểm chứng được deskew, và không tách được lỗi riêng của ${}^B T_L$ với ${}^B T_C$.
   - **Hiệu chuẩn lại và kiểm tra sau va chạm:** Cần một quy trình log gồm tối thiểu 3 đoạn: (1) **Đoạn đứng yên** nhìn thấy nhiều mốc/cọc trải dài nhiều khoảng cách gần–xa ($Z$ khác nhau) để hiệu chuẩn lại extrinsics ($\theta, d$) mà không bị nhiễu bởi $\tau$; (2) **Đoạn quay tại chỗ đủ nhanh** (như S3) để đo chính xác độ trễ thời gian $\tau$ và kiểm tra độ thẳng của tường sau deskew (tránh việc va chạm làm lệch giá đỡ nhưng lại bị nhầm sang $\tau$); (3) **Đoạn chạy thẳng ở 1–2 tốc độ khác nhau** (như S1/S2) để kiểm tra chéo `world_shift` ($dx \approx v \cdot \Delta\tau \approx 0$ sau hiệu chỉnh) và xác nhận sai số tái chiếu ổn định khi vận hành thực tế.

4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là **74,75** ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là **-12,50** ms. Giải thích kết quả:
   Khi chưa sửa extrinsics, `calib.json` ban đầu mang sai số xoay yaw $\theta \approx +1,45°$ (làm điểm LiDAR lệch ngang ~20 px so với ảnh). Trong đoạn S3 — đoạn chiếm trọng số độ nhạy lớn nhất trong hàm chi phí — robot quay ngược chiều kim đồng hồ với $\omega = +90°/\text{s}$. Một sai số góc xoay tĩnh $\theta$ khi robot đang quay với tốc độ góc $\omega$ tạo ra độ lệch góc tương đương với một độ lệch thời gian giả $\Delta\tau \approx -\theta/\omega \approx -1,45° / (90°/\text{s}) \approx -16,1$ ms (kết hợp thêm hiệu ứng lệch tịnh tiến $d = -3,51$ cm và đóng góp của S1, S2 nên độ lệch tổng hợp là **-12,50 ms**). Do đó thuật toán ước lượng $\tau$ đã "bù nhầm" sai số hình học vào biến thời gian $\tau$, làm $\tau$ sai lệch 12,50 ms (vượt ngưỡng đạt 10 ms). Điều này khẳng định bắt buộc phải hiệu chuẩn extrinsics trên đoạn đứng yên **trước** khi ước lượng $\tau$ trên đoạn chuyển động.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` fail: `AssertionError: normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K` (trả về `[0.45, -0.3]` thay vì `[0.1, 0.05]`); kéo theo `test_backproject_roundtrip` và `test_ray_slide21` cùng fail. *(Ảnh vuông có $c_x = c_y$ nên không lộ lỗi này.)* | Đảo nhầm chỉ số tâm ảnh trong ma trận $K$: dùng `K[1, 2]` ($c_y$) để trừ cho $u$ và `K[0, 2]` ($c_x$) để trừ cho $v$. | Đổi lại đúng công thức: `x = (uv[:, 0] - K[0, 2]) / K[0, 0]` và `y = (uv[:, 1] - K[1, 2]) / K[1, 1]`. |
| B2 `frames.chain` | `test_chain_order_b2` fail: `AssertionError: chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước` (cột tịnh tiến nhận `[1.0, 2.0]` thay vì `[-1.0, 0.0]`); kéo theo `test_lidar_to_camera_slide36` và `test_lidar_to_camera_random` fail. | Nhân ma trận ngược thứ tự trong vòng lặp: `out = np.asarray(T, float) @ out`, dẫn đến `chain(A, B)` tính thành `B @ A` thay vì `A @ B`. | Sửa thành nhân bên phải: `out = out @ np.asarray(T, float)` để `chain(A, B, C) = A @ B @ C`. |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` fail: `AssertionError: (1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}: kiểm lại bảng đổi trục` (nhận `[10., 1., -0.5]` thay vì `[10., -1., -0.5]`). | Sai dấu ở hàng thứ hai (`[1.0, 0.0, 0.0]` thay vì `[-1.0, 0.0, 0.0]`), làm $y_B = +x_C$ thay vì $y_B = -x_C$ và $\det(R) = -1$ (phép phản xạ chứ không phải ma trận xoay). | Sửa hàng 2 thành `[-1.0, 0.0, 0.0]`, cho ma trận xoay hợp lệ với $\det(R) = +1$ và đúng bảng đổi trục $x_B = z_C, y_B = -x_C, z_B = -y_C$. |
| B4 `timing.camera_time` | `test_camera_time_b4` fail: `AssertionError: ghép theo thời điểm đo, không theo lúc nhận` (nhận `[1.03, 2.03]` thay vì `[1.0, 2.0]`); kéo theo `test_estimate_tau` lệch đúng 30 ms trên cả P1 (`0.06975` vs `0.10`) và P2 (`0.05` vs `0.08`). | Trả về `cam["t_recv"]` (thời điểm driver nhận ảnh, trễ 30 ms so với phơi sáng) thay vì `cam["t_meas"]`. | Sửa hàm `camera_time` để trả về `cam["t_meas"]`. |

## 6. Đối chiếu dự đoán

1. **Dự đoán 1 (Đứng yên vẫn lệch) — ĐÚNG:** Thực tế trên log MSHV `202603735`, khi đứng yên ở S0 điểm LiDAR lệch 17,06–19,64 px (RMS 18,72 px) do sai số extrinsics ${}^B T_L$ gồm cả lệch xoay $\theta = 1,448°$ và lệch tịnh tiến $d = -3,51$ cm; sau khi sửa RMS giảm xuống còn 0,074 px.
2. **Dự đoán 2 (Chạy lệch thêm theo hướng chạy) — ĐÚNG:** Trên log, LiDAR có độ lệch timestamp $\tau = 87,25$ ms. Tại $\tau = 0$, khi chạy ở S1 ($1,5$ m/s) tâm cọc bị dịch $0,1309$ m dọc hướng chạy và RMS pixel tăng lên $8,77$ px (ở S3 lên tới $143,81$ px); sau khi bù $\tau$ và nội suy pose, độ dịch giảm về $0,0004$ m và RMS về $1,01$–$1,16$ px.
3. **Dự đoán 3 (Loại lệch thay đổi theo khoảng cách) — ĐÚNG:** Trên `results/fig_cp4_du_vs_Z.png`, khi $Z$ tăng từ $5,67$ m lên $34,70$ m, `du` thay đổi từ $17,06$ px lên $19,64$ px đúng theo mô hình $\Delta u = a + b/Z$ với $a = 20,10$ px (hằng số do lệch xoay) và $b = -17,68$ px·m (tỉ lệ với $1/Z$ do lệch tịnh tiến $d < 0$). Lưu ý bổ sung sau khi làm CP4: công thức tuyến tính $a + b/Z$ chỉ gần đúng vì bỏ qua khoảng cách $0,3$ m dọc trục $x$ giữa LiDAR và camera (cho $d = -2,21$ cm), còn quét lưới mô hình đầy đủ cho kết quả chính xác $d = -3,51$ cm.
4. **Dự đoán 4 (Loại lệch thay đổi theo vận tốc) — ĐÚNG:** Tại $\tau = 0$, độ dịch ở S1 ($v = 1,50$ m/s) là $dx_{S1} = 0,1309$ m, gần đúng gấp đôi độ dịch ở S2 ($v = 0,75$ m/s) là $dx_{S2} = 0,0672$ m (tỉ số $1,95 \approx 2,00$), khớp chính xác quan hệ $\Delta x \approx v \cdot \tau$.
5. **Dự đoán 5 (Đoạn đo $\tau$ rõ nhất) — ĐÚNG:** Đường cost `results/fig_cp5_cost.png` xác nhận S3 (quay 90°/s) có đáy nhọn nhất (tăng từ 1,16 px tại 87,25 ms lên 143,81 px tại 0 ms và 283,84 px ở biên), trong khi S0 phẳng (0,84–0,94 px) và S2 rất thoải (1,10–1,68 px).
6. **Dự đoán 6 (Nguồn đáng tin nhất khi mất GNSS 30 s) — ĐÚNG:** Số đo trong `results/cp1_sensors.json` cho thấy sau 30 s đi được 45,0 m, sai số của encoder chỉ là **0,66 m**, nhỏ hơn rất nhiều so với IMU (**13,75 m** do trôi $t^2$) và giữ mẫu GNSS cuối (**45,00 m**).

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: **0,1428** / **0,0165** m (`results/cp5_deskew.json`, trung vị trên 32 vòng quét ở đoạn S3; hình minh hoạ: `results/fig_cp5_deskew.png`).

Deskew sửa được gì, không sửa được gì:
- **Sửa được:** Biến dạng hình học (méo/cong tường, lệch góc các điểm quét ở đầu và cuối vòng) sinh ra do **robot chuyển động trong suốt thời lượng 100 ms của một vòng quét LiDAR**, bằng cách nội suy pose cho từng điểm theo thời điểm đo riêng $t_0 + t_{\text{rel}}[i]$ rồi quy tất cả về cùng một mốc thời gian $t_0$ (đưa RMS tường từ 14,28 cm xuống 1,65 cm, sát mức nhiễu đo khoảng cách 2 cm của LiDAR).
- **Không sửa được:** (1) Sai số độ lệch đồng hồ cố định $\tau$ giữa LiDAR và các cảm biến khác nếu $t_0$ ước lượng sai (deskew chỉ khử méo nội tại trong 100 ms tương đối của vòng quét, không tự tìm ra $\tau$ tuyệt đối); (2) Sai số ngoại tham lắp đặt ${}^B T_L$; (3) Biến dạng gây bởi **vật thể động** (người đi bộ, xe cộ di chuyển độc lập với ego-motion của robot); và (4) Sai số do nhiễu đo khoảng cách của tia laser hoặc sai số/trôi của chính odometry dùng để nội suy.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở nhiều điểm quan trọng và ảnh hưởng trực tiếp tới kết luận/hệ thống khi triển khai thực tế:
1. **Odometry được coi là gần như hoàn hảo** (nhiễu chỉ 2 mm, 0,03° và không trôi): trên robot thật, wheel odometry bị trượt bánh (đặc biệt khi quay tại chỗ 90°/s như S3) và sai số tỉ lệ bán kính bánh, làm giảm độ chính xác của cả deskew lẫn ước lượng $\tau$; thực tế cần bộ lọc hợp nhất IMU + encoder/VIO có ước lượng bias trực tuyến.
2. **Môi trường đơn giản, cọc đứng yên và đã phân đoạn sẵn**: ngoài thực tế mục tiêu là người đi bộ đang chuyển động (gây thêm sai lệch độc lập với ego-motion, không thể chỉ sửa bằng pose robot), detector 2D/3D có nhiễu bounding box lớn hơn 0,5 px và đôi khi nhận nhầm hoặc bị che khuất.
3. **Camera pinhole lý tưởng (`dist = 0`), không có rolling shutter và độ trễ cố định $\tau$ không đổi**: camera thật có méo ống kính (cần undistort), hiệu ứng rolling shutter theo từng hàng ảnh, và độ trễ truyền dẫn có jitter/drift đồng hồ giữa các bo mạch (cần đồng bộ phần cứng PPS/PTP thay vì chỉ trừ một hằng số $\tau$ tĩnh).
4. **Chỉ hiệu chuẩn 2 bậc tự do $(\theta, d)$ trên mặt phẳng 2D**: sau va chạm thực tế cảm biến còn có thể bị lệch roll, pitch và dịch theo trục $x, z$ (đủ 6 DoF), đòi hỏi thuật toán tối ưu 6 DoF với dữ liệu đa góc nhìn/độ cao.
