# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Trợ lý lập trình AI (Antigravity / Gemini) | Hỗ trợ thiết lập, giải thích công thức biến đổi hệ toạ độ và quy ước dấu (CP1–CP5), gợi ý cài đặt các hàm trong `starter/*.py`, chạy kiểm thử `run.py check` / `evaluate.py` và rà soát đối chiếu số liệu trong báo cáo. |Thực hiện sinh log đúng bằng `python run.py gen-data --mshv 202603735` rồi kiểm tra lại `MSHV.txt` và `run.py preflight`. |

**Kết quả đã tự kiểm chứng và cách kiểm tra:**
Tôi tự kiểm chứng lại quy ước dấu và độ chính xác của bước hiệu chuẩn ngoại tham (CP4) cùng ước lượng độ trễ thời gian (CP5) bằng ba phép kiểm độc lập:
1. Chạy lại `python run.py check CP1` đến `CP5` trước và sau khi sửa từng lỗi B1–B4 để đối chiếu thông báo lỗi thực tế (ví dụ thấy rõ lỗi B4 làm $\tau$ lệch đúng 30 ms vì dùng `t_recv` thay vì `t_meas`).
2. Đối chiếu chéo $\tau$ từ `estimate_tau` (**87,25 ms**) với giá trị suy ra độc lập từ độ dịch cọc trong hệ thế giới `world_shift` tại $\tau = 0$ ($\tau_{S1} = 87,27$ ms và $\tau_{S2} = 89,55$ ms) — cả hai phương pháp khớp nhau trong vòng ~2 ms, và sau khi bù $\tau$ thì độ dịch cọc ở S1 giảm từ `13,09 cm` xuống chỉ còn `0,04 cm`.
3. Kiểm tra bằng `python evaluate.py` trên dữ liệu công khai (đạt `70.0/70.0`) và chạy `python run.py submit-check` để xác nhận không có tệp frozen nào bị sửa và toàn bộ bằng chứng `results/` khớp dấu vân tay SHA-256.

## Việc tốn nhiều thời gian nhất

Phần tốn nhiều thời gian và dễ nhầm nhất là kiểm tra chặt chẽ **quy ước dấu và thứ tự phép biến đổi** ở CP3–CP5: cụ thể là phân biệt chiều của `T_a_b` trong chuỗi biến đổi `{L} → {B}(t_point) → {W} → {B}(t_cam) → {C}`, dấu của $\theta$ và $d$ trong `classify_offset` / `refine_extrinsics` sao cho khớp với `T_B_L_mới = make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0))`, và dấu của `dx_S1` trong `world_shift` để công thức `tau + dx_S1 / v_S1` cho đúng $\tau_{\text{thật}}$. Ngoài ra, việc kiểm tra tương tác giữa sai số extrinsics và ước lượng $\tau$ (tại sao quên sửa calib lại làm $\tau$ lệch $-12,50$ ms) cũng cần tính nhẩm đối chiếu lại $-\theta/\omega$ để hiểu thấu bản chất.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Khi làm việc với robot thật, điều đầu tiên tôi sẽ kiểm tra là **nguồn timestamp và đồng bộ đồng hồ giữa tất cả các cảm biến** (xem timestamp là thời điểm đo vật lý `t_meas` / hardware trigger hay thời điểm driver nhận `t_recv`, độ chênh lệch đồng hồ và jitter trên bus USB/Ethernet), kết hợp chạy ngay bài kiểm tra hai bước: (1) đứng yên đo độ lệch chiếu ở nhiều khoảng cách để kiểm extrinsics và (2) quay tại chỗ để đo $\tau$ và kiểm tra độ thẳng của tường sau deskew trước khi đưa hệ thống vào chạy thực tế.
