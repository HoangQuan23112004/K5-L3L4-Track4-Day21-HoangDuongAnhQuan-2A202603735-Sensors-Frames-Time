# Bài làm thêm (Stretch): ST2 & ST3

## ST2 · Ước lượng τ bằng cross-correlation không cần camera (+5)

- **Mã nguồn:** `stretch/xcorr_offset.py`
- **Số đo & hình dẫn chứng:** `results/stretch_ST2.json`, `results/fig_stretch_ST2.png`

### Phương pháp

1. Trên từng vòng quét LiDAR $s$, lấy các điểm thuộc tường (`label == 0`) và fit đường thẳng bằng PCA để thu được góc hướng của tường $\phi_{\text{wall}}[s]$ (tuần hoàn theo $\pi$) cùng thời điểm raw trung bình $t_{\text{wall}}[s] = \text{scan\_stamp}[s] + \overline{t_{\text{rel}}}$.
2. Do tường đứng yên trong hệ thế giới `{W}`, góc của tường trong `{L}` quay ngược chiều với góc yaw của robot:
   $$\omega_{\text{LiDAR}}[s] = -\frac{\text{wrap}_{\pi}(\phi_{\text{wall}}[s+1] - \phi_{\text{wall}}[s])}{t_{\text{wall}}[s+1] - t_{\text{wall}}[s]}$$
3. So sánh chuỗi $\omega_{\text{LiDAR}}$ với tốc độ quay trung bình tương ứng từ odometry dịch đi $\tau$:
   $$\omega_{\text{odom}}(s; \tau) = \frac{\psi_{\text{odom}}(t_{\text{wall}}[s+1] - \tau) - \psi_{\text{odom}}(t_{\text{wall}}[s] - \tau)}{t_{\text{wall}}[s+1] - t_{\text{wall}}[s]}$$
   Quét $\tau \in [-50, 250]$ ms với bước $0,5$ ms để tối đa hoá hệ số tương quan chuẩn hoá (normalized cross-correlation) và tối thiểu hoá RMSE tốc độ quay.

### Kết quả trên log MSHV `202603735`

| Chỉ số | Cửa sổ có chuyển tiếp quay quanh S3 (`15,85–20,65 s`, 48 cặp) | Đoạn chạy thẳng S1–S2 (`5,60–16,40 s`) |
|---|---|---|
| $\tau$ cực đại cross-correlation | **89,5 ms** | 226,5 ms (nhiễu, vô nghĩa) |
| Hệ số tương quan cực đại | **0,9945** | 0,2634 |
| $\tau$ cực tiểu RMSE yaw-rate | **89,5 ms** (RMSE giảm từ `7,42°/s` tại $\tau=0$ xuống `4,16°/s`) | — |
| So sánh với `estimate_tau` (CP5 dùng camera) | **87,25 ms** (chênh lệch chỉ **+2,25 ms**, nhỏ hơn nhiều ngưỡng 10 ms) | — |

### Giải thích vì sao cách này chỉ dùng được khi robot quay (và có biến thiên tốc độ quay)

- **Khi đứng yên (S0) hoặc chạy thẳng (S1–S2):** Tốc độ quay thật $\omega(t) \approx 0$ (chỉ có nhiễu đo góc tường và nhiễu odometry). Cross-correlation giữa hai chuỗi nhiễu trắng cho tương quan rất thấp (`0,263`) và đỉnh ngẫu nhiên hoàn toàn không chứa thông tin về $\tau$.
- **Khi quay với $\omega$ không đổi tuyệt đối:** Hai đường hằng số dịch đi bao nhiêu cũng trùng nhau, nên chính **đoạn chuyển tiếp tăng/giảm tốc góc** (từ $0°/\text{s}$ lên $90°/\text{s}$ ở đầu S3 quanh $t \approx 17,0\text{–}17,4$ s) tạo ra biên dạng sườn dốc rõ rệt (thấy rõ ở biểu đồ bên phải của `results/fig_stretch_ST2.png`) giúp định vị $\tau$ chính xác tới ~2 ms mà hoàn toàn không cần camera hay hiệu chuẩn ngoại tham camera–LiDAR.

---

## ST3 · RMS tái chiếu thấp chưa chắc calibration đúng (+3)

- **Mã nguồn:** `stretch/calib_coverage.py`
- **Số đo & hình dẫn chứng:** `results/stretch_ST3.json`, `results/fig_stretch_ST3.png`

### Thiết lập mô phỏng

- Camera pinhole chuẩn giống lab: $1280 \times 720$, $f_x = f_y = 800,0$ px, $c_x = 640,0$ px, $c_y = 360,0$ px; nhiễu phát hiện góc bàn cờ $\sigma = 0,5$ px (Gaussian 2D).
- Bàn cờ phẳng $8 \times 6$ góc trong, kích thước ô $5$ cm; mỗi lượt hiệu chuẩn gồm 15 ảnh; lặp lại 12 lượt Monte Carlo độc lập cho mỗi chiến lược chụp và giải tối ưu phi tuyến Levenberg-Marquardt đồng thời cho $(f_x, f_y, c_x, c_y)$ và pose từng khung ảnh:
  1. **Vùng giữa ảnh (`center_only`):** Bàn cờ chỉ đặt quanh vùng tâm (độ nghiêng nhẹ $\pm 8°$, độ phủ diện tích bounding-box trung bình **6,3%** khung ảnh).
  2. **Phủ đều toàn ảnh (`full_coverage`):** Bàn cờ đặt trải đều từ tâm ra 4 góc/mép ảnh, độ sâu đa dạng và góc nghiêng tới $\pm 35°$ (độ phủ trung bình **48,3%** khung ảnh).

### So sánh kết quả (trung bình trên 12 lượt Monte Carlo)

| Chỉ số | Chụp vùng giữa ảnh (`center_only`) | Chụp phủ đều toàn ảnh (`full_coverage`) |
|---|---|---|
| Độ phủ diện tích khung ảnh (%) | 6,3% | 48,3% |
| **RMS tái chiếu (px)** | **0,6830 ± 0,0087** | **0,6888 ± 0,0090** |
| **Sai số tiêu cự trung bình $\|\Delta f\|$ (px)** | **36,79 px (4,60%)** | **4,64 px (0,58%)** |
| Sai số tiêu cự trung vị / lớn nhất (px) | 38,98 / 68,04 px | 3,83 / 11,89 px |
| Số điều kiện trung vị của Jacobian ($\kappa(J)$) | 542.684 | 90.209 |

### Kết luận

Dù **RMS tái chiếu của cách chụp vùng giữa ảnh thậm chí còn thấp hơn một chút** (`0,6830 px` so với `0,6888 px`, xấp xỉ mức nhiễu lý thuyết $\sqrt{2}\sigma \approx 0,707$ px), sai số ước lượng tiêu cự $|\Delta f|$ lại **lớn gấp 7,93 lần** (`36,79 px` so với `4,64 px`, có lượt sai tới `68,04 px` tức 8,5%!).

**Nguyên nhân hình học:** Khi bàn cờ chỉ nằm nhỏ ở vùng trung tâm ảnh và gần như song song mặt phẳng ảnh, hiệu ứng thay đổi tiêu cự $f$ và thay đổi khoảng cách $t_z$ tới bàn cờ gần như đồng tuyến ($u - c_x = f \cdot X / t_z$ chỉ phụ thuộc tỉ số $f / t_z$). Bộ tối ưu dễ dàng bù sai số $f$ bằng cách dịch $t_z$ của các khung ảnh tương ứng, làm **số điều kiện Jacobian tăng gấp ~6 lần** (bài toán điều kiện xấu) mà RMS tái chiếu vẫn cực nhỏ. Để calibration thực sự chính xác, bắt buộc phải chụp bàn cờ nghiêng đa góc và phủ đều cả rìa/4 góc ảnh để phá vỡ sự nhập nhằng giữa $f$, $(c_x, c_y)$ và $t_z$.
