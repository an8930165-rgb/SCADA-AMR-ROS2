"""MÔ PHỎNG FACTORY — đọc theo luồng sau.

scripts/warehouse_fleet → factory/launch → factory/config.
configuration/loader.py: kiểm tra YAML và danh tính world/map.
configuration/robot_builder.py: sinh model, topic/frame và tham số riêng từng xe.
configuration/navigation.py: ghép tham số/tính năng Nav2 trước khi khởi chạy.
bringup/startup.py → readiness.py: lifecycle trước, dữ liệu map/TF sau.
simulation/localization.py: ground truth; simulation/battery.py: giả lập pin.
interfaces/: terminal, RViz, marker và xuất tài nguyên SCADA.

Tài nguyên nằm ở factory/ cấp gốc package ROS, bên ngoài package Python này.
Số xe đọc từ YAML/robot_count; bốn xe là cấu hình nghiệm thu, không viết cứng.
"""
