# SCADA-AMR-ROS2

**Đồ án tốt nghiệp — Trường Đại học Công nghệ, Đại học Quốc gia Hà Nội (UET – VNU, 2026)**  
**Đề tài:** *Thiết kế và xây dựng phần mềm SCADA giám sát, quản lý đội robot tự hành trong kho vận thông minh*  
**Sinh viên thực hiện:** Nguyễn Việt Anh (MSSV: `22021534`) — Ngành Kỹ thuật điều khiển và tự động hóa  
**Giảng viên hướng dẫn:** ThS. Trương Xuân Hùng

---

## Cấu trúc thư mục

- **`SCADA/`**: Phần mềm SCADA trên Windows (C# Windows Forms, `.NET Framework 4.7.2`, thuần thư viện chuẩn, 0 gói NuGet ngoài):
  - 6 tab chức năng: *Vận hành robot* (bản đồ 2D, dải quyền di chuyển, Auto / Tiếp quản thủ công / Dừng khẩn), *Dữ liệu robot*, *Trend* (vận tốc 2–10 phút @ 1 Hz; pin 1–12 giờ @ 10 s), *Lịch sử & cảnh báo*, *Thống kê đội robot* (xuất báo cáo Excel `.xlsx` chuẩn OpenXML), và *Sản xuất nhà máy* (8 công đoạn).
  - Giao tiếp hai chiều với ROS 2 qua **UDP JSON** (3 kênh `Telemetry`, `Control`, `Analytics`) và tự khám phá danh mục robot (`get_robots`).
- **`ROS2/`**: Các gói ROS 2 Humble (Ubuntu 22.04 / WSL2):
  - `warehouse_sim`: Mô phỏng mặt bằng `factory` `24 × 16 m` (8 công đoạn nối tiếp `ST01–ST08`, 7 chặng vận chuyển `OUT → IN`, 4–5 TurtleBot3 Burger) trên Gazebo Classic & cấu hình Nav2.
  - `warehouse_udp_bridge`: Gateway UDP (`udp_fleet`), Bộ điều phối đội robot (`traffic_service` — dải quyền trượt `0,9 × 0,6 m`, 3 trạng thái `RUN / SLOW / WAIT`, xác nhận dừng 3 lớp `BT + action + odometry`), Bộ quản lý nhiệm vụ (`fleet_runtime` — lập lịch theo vai trò, quản lý hàng hóa & pin/sạc, luồng nền lưu **SQLite**).
  - `warehouse_traffic_bt`: Plugin C++ Nav2 Behavior Tree cho trạng thái dừng chờ giao thông `WAIT`.
- **`Báo Cáo/`**: Quyển báo cáo đồ án tốt nghiệp (`DATN_NguyenVietAnh_22021534.docx`) và slide bảo vệ (`Thuyet_trinh_DATN_SCADA.pptx`).

## Kết quả thực nghiệm tiêu biểu (05/12/2026 · 2 giờ 31 phút)

| Chỉ tiêu | Đội 4 robot | Đội 5 robot |
|---|---:|---:|
| Chuyến hoàn thành (tỷ lệ thành công) | 173 (100%) | 195 (100%) |
| Năng suất toàn đội | 68,74 chuyến/giờ | 77,31 chuyến/giờ (+12,5%) |
| Thời gian chuyến TB / P95 | 188,3 s / 242,8 s | 204,9 s / 274,1 s |
| Mức sử dụng hữu ích Auto | 89,73% | 87,86% |
| Tỷ lệ tự xử lý giao thông (2 phiên 5 robot, ~5 giờ) | — | 94,59% (35/37 lượt) |
