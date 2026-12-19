ĐIỀU PHỐI FACTORY BA TRẠNG THÁI — CÁCH ĐỌC CHO NGƯỜI MỚI

1. Bắt đầu ở policy.py
   MotionPolicy nhận chiều dài quyền, khoảng đường còn tới đích và tình trạng
   bị chặn. Hàm update trả RUN/SLOW/WAIT. Các ngưỡng đặt đầu file.
   Đây là logic thuần Python, không có node hay socket.
   REPLAN_INTERVAL giới hạn phản ứng khi bị chặn ở 1 Hz;
   WAIT_BODY_CLEARANCE là khoảng cách tâm mong muốn khi vòng qua xe WAIT.

2. Đọc coordinator.py
   HorizonCoordinator giữ API/trạng thái của bộ cấp quyền cũ. Nhánh thường
   chỉ cắt cửa sổ gần 0,9 m, xét thân/dải của peer rồi cấp phần còn trống.
   windows là kết quả thăm dò; spatial_paths là phần quyền thật đang giữ.
   Hai khái niệm này khác nhau khi xe WAIT đã nhả quyền và đang xét chạy lại.
   Việc cấp lại diễn ra tuần tự, có kiểm tra lại để tránh cấp trùng.

3. Đọc runtime.py
   SimpleFactoryTraffic nối policy với vòng đời goal/ROS đã có.
   _manage chọn trạng thái và chỉ thu quyền khi có bằng chứng dừng.
   _decorate_permit đưa trạng thái/hệ số vào permit và gửi traffic_motion.
   _registered_path tái dùng tuyến đã kiểm trong lúc nhường, giảm gọi planner.
   Trước khi tính lại, nó kiểm tuyến hiện hành. Tuyến còn tốt thì không
   gọi planner và không đổi quyền chỉ vì có một xe chờ mới ở gần.
   _publish_native lưu chứng cứ serial/route/path/goal cho màu tuyến SCADA.
   Xe đỗ chắn tuyến được thử đường vòng có giãn cách, giữ command và Nav goal.
   Nhánh hiếm phục hồi lùi dùng lại proof dừng và giới hạn trong recovery.py,
   backup.py. Các layout khác tiếp tục dùng các lớp điều phối cũ.

4. Đọc traffic/gate.py
   Gate kiểm permit/clock/TF và dự đoán chuyển động. RUN dùng hệ số 1,
   SLOW dùng hệ số 0,5 cho cả v và omega để giữ độ cong. WAIT xuất vận tốc 0.
   Jog thủ công chọn nguồn riêng và tiếp tục kiểm tra vật cản/thân peer.

5. Đọc package warehouse_traffic_bt/src/traffic_wait.cpp
   Plugin BT TrafficWait nghe traffic_motion. Khi WAIT hoặc dữ liệu cũ,
   nó halt cây con (bao gồm FollowPath), trả RUNNING để NavigateToPose còn
   hoạt động và gửi traffic_wait_state xác nhận. Runtime còn kiểm trạng thái
   action chuyển động và odom MỚI trước khi thu quyền xa.

6. Đọc warehouse_sim/config/navigate_to_pose_*_simple.xml và launch nav
   XML đặt TrafficWait ngoài cây phục hồi. Launch chỉ chọn cây/plugin mới
   khi traffic_factory.yaml bật simple_traffic. Cần build cả ba package:
   warehouse_traffic_bt, warehouse_udp_bridge và warehouse_sim.

7. Đọc Factory/Controls/FactoryMapControl.cs trong project SCADA_AMR
   PathProgress theo dõi tiến độ từng xe bằng pose mới, chỉ cắt phần VẼ.
   Tuyến gốc trong cache không bị sửa. Giới hạn tiến theo quãng xe đã đi
   giúp con trỏ không nhảy sang nhánh gần nhau của tuyến vòng/giao nhau.

DỮ LIỆU NỘI BỘ CHÍNH (i là số robot)
   /robot_i/traffic_permit       Quyền hình học + traffic_control (20 Hz)
   /robot_i/traffic_motion       RUN/SLOW/WAIT, token chặng và đích (20 Hz)
   /robot_i/traffic_wait_state   Xác nhận BT đã halt cây con, kèm token
   /robot_i/cmd_vel_raw          Vận tốc từ smoother vào gate
   /robot_i/cmd_vel_traffic      Vận tốc sau gate vào Collision Monitor

Thứ tự ưu tiên là FIFO, có xét xe cùng chiều phía trước. Quyền đang giữ
được bảo vệ cho đến khi đã đi qua hoặc có proof dừng hợp lệ. Phần quyền xa
không được thu chỉ vì hết timer hoặc vì một giá trị pose được đọc lại.

BẢN CŨ
   warehouse_sim/factory_old chứa nguồn/cấu hình/world/map/test trước đợt này.
   manifest.json ghi SHA-256. COLCON_IGNORE ngăn colcon nhận nhầm bản lưu.
