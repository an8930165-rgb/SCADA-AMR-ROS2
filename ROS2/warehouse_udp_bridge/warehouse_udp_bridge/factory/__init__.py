"""ĐIỀU KHIỂN FACTORY — ba tiến trình có trách nhiệm riêng.

application/gateway.py → communication/: UDP, định tuyến và cache snapshot.
application/traffic_service.py → traffic/: Nav2, dải quyền và phục hồi kẹt.
application/runtime.py → production/ và robot/charging.py: Auto, hàng và sạc.

Đọc robot/context.py và state.py để biết dữ liệu của một xe.
Đọc traffic/policy.py → coordinator.py → planning.py để hiểu nhánh thường.
traffic/navigation/ và coordination/ giữ các helper được các lớp trên dùng lại.
Đọc traffic/recovery/ sau cùng; chỉ phục hồi khi kiểm tra đủ bằng chứng an toàn.
production/scheduler.py: chuyên trách > khoảng cách > robot rảnh chờ lâu;
OUT01→IN02 là chuyến khả thi có ưu tiên thấp nhất.

File Python là module; import không tự tạo thêm node ROS hoặc socket UDP.
compatibility.py và module_index.json chỉ hỗ trợ công cụ dùng tên import cũ.
"""
