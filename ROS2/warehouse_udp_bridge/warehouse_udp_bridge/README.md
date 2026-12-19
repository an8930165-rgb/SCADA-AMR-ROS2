> **19/11/2026 — Factory split:** monitor mở gateway UDP, traffic service và runtime nghiệp vụ trong ba PID.
> Chỉ traffic service sở hữu journal và ActionClient Nav2; runtime giữ bộ lập lịch/pin/sạc.
> Hướng dẫn hiện hành: `warehouse_sim/docs/RUNTIME_SPLIT_GUIDE.md`.
> Các bảng tên module cũ bên dưới dùng cùng `factory/module_index.json` để tra đường dẫn mới.

> Mã chính hiện nằm trong `factory/`, chia thành 27 file theo chức năng.
> Bắt đầu đọc `factory/__init__.py`, rồi `factory/communication/runtime_link.py`, `factory/traffic/service.py` và `factory/core/runtime.py`.
> Các tên module cũ trong bảng bên dưới vẫn là tên API tương thích;
> `factory/module_index.json` chỉ rõ từng hàm/lớp đã chuyển tới file nào.
> Mã nghiệp vụ kho cũ nằm trong `legacy/`; công cụ thử UDP nằm trong `tools/`.
> Bản nguồn trước khi chuyển nằm trong `archive/source_before_factory_20261118.tar.gz`.

# Chức năng các file Python trong warehouse_udp_bridge

**Cập nhật 23/10/2026:** `warehouse_fleet` mặc định lấy pose ground truth Gazebo. Launch truyền `localization_source=ground_truth` cho gateway; bridge theo dõi lifecycle `ground_truth_localizer` thay `amcl`, vẫn kiểm pose/TF/clock mới. Schema UDP giữ nguyên; `can_initialize=false`, lệnh `initial_pose` bị từ chối với lý do `ground_truth_auto_localization`. `warehouse_stable` và monitor độc lập mặc định vẫn dùng AMCL. Hướng dẫn vận hành ở `warehouse_sim/docs/GROUND_TRUTH_LOCALIZATION.md`.

Đối chiếu code ngày **17/10/2026**. Cấu hình hiện tại: 3–5 robot,
`spatial_horizon`, `continuous_tracking: true`, `native_navigation: true`.

Mỗi file là một **module** Python, không nhất thiết là một node. Gateway tạo
nhiều context robot trong một tiến trình; nhiều module chỉ chứa hàm/lớp được
import để dùng chung. Vì vậy không thể xác định file thừa chỉ qua `ros2 node list`.

## 1. Chạy node và giao tiếp với SCADA

| File | Nhiệm vụ | Dùng ở đâu? |
|---|---|---|
| `udp_fleet_node.py` | Mở một socket UDP cho cả đội; tạo context từng robot, chọn coordinator và chạy executor | Điểm vào `warehouse_fleet monitor`, executable `udp_fleet` |
| `fleet_executor.py` | Với 5 xe, xen lượt UDP/traffic và health giữa các callback ROS, tránh timer bị hàng đợi action giữ lại | Mọi thao tác nhiệm vụ vẫn cùng một luồng; 3/4 xe giữ executor cũ |
| `fleet_tf_receiver.py` | Node/executor riêng nhận TF, TF tĩnh và clock vào buffer dùng chung; không sửa nhiệm vụ hay quyền | Gateway fleet; context robot đọc buffer không chờ |
| `udp_monitor_node.py` | Nhận clock/odom/status, đọc pose TF, kiểm lifecycle, xử lý yêu cầu giám sát và điều khiển của một robot | Gateway dùng làm context; `warehouse_stable monitor` chạy độc lập qua `udp_monitor` |
| `fleet_router.py` | Đọc `robot_id`, chuyển datagram tới đúng context; không dùng nhầm robot khi ID sai | Gateway fleet |
| `protocol.py` | Kiểm tra/đóng gói JSON UTF-8 v1, PING/PONG, yêu cầu telemetry và giới hạn gói | Monitor, gateway và công cụ probe; cần giữ cả khi probe được tách ra |
| `control_protocol.py` | Schema v2 cho truy vấn trạng thái, gửi/hủy goal, đặt pose và dữ liệu điều khiển | Context robot và router |
| `control_adapter.py` | Nối lệnh UDP với action/topic ROS; kiểm readiness, xử lý callback goal/kết quả/hủy và publish initial pose | Lớp mixin của `UdpMonitorNode` |
| `control_state.py` | Journal chống thực hiện lệnh trùng, lease gửi lệnh, kiểm occupancy và cache/phân trang đường đi | Adapter và coordinator |
| `monitor_state.py` | Lưu pose/vận tốc/trạng thái, đánh giá độ mới và simulation epoch, tạo telemetry | Monitor và adapter |
| `goal_validation.py` | Kiểm tra đích tĩnh và độ chính xác pose đến đích, không tạo nhiệm vụ hoặc cấp quyền | Adapter và lớp điều phối nền |

**Lease gửi lệnh UDP** khác **permit giao thông ROS**. Lease quản lý việc chấp
nhận lệnh từ SCADA; permit quyết định vận tốc có được đi qua không gian đó hay không.

## 2. Điều phối giao thông đang sử dụng

| File | Nhiệm vụ | Ghi chú để đọc đúng |
|---|---|---|
| `floor_escape.py`, `floor_escape_navigation.py` | Hình học và chu trình thoát phần đệm sàn nhân tạo | Chỉ native factory, không cho thân xe đi vào sàn xám thật hoặc tường |
| `permission_navigation.py` | Lớp `PermissionFleetTraffic`: lấy đường Nav2 mới, cập nhật tuyến/quyền trước khi BT nhận Path | Lớp coordinator được chọn với các cờ hiện tại |
| `permission_proxy.py` | Node action chuyển yêu cầu lập đường của BT tới coordinator | Executable `warehouse_traffic_path_proxy` được đăng ký phía `warehouse_sim` |
| `permission_regions.py` | Tạo/kiểm schema quyền vùng; kiểm cung chuyển động tránh vùng peer và critical section chưa sở hữu | Dùng cho permit native và gate |
| `traffic_gate.py` | Node/watchdog lọc `cmd_vel_raw` theo quyền, độ mới clock/TF/lệnh và chuyển động dự đoán | Executable `traffic_gate`; đầu ra `cmd_vel_traffic` |
| `traffic.py` | Kiểu dữ liệu map/route/robot, đọc YAML/PGM, kiểm hình học và coordinator chung | Nền dùng xuyên suốt hệ thống; file lớn vì chứa nhiều kiểu dữ liệu |
| `traffic_spatial.py` | Dải quyền, giao nhau, nhả phần đã đi, khóa đoạn hẹp, vòng chờ, tránh phải và tìm phương án nhường | `SpatialTrafficMixin`, chủ yếu xử lý hình học/trạng thái |
| `traffic_navigation.py` | `Mission` và `FleetTraffic`: quản lý chuyến, action, feedback/kết quả/hủy và snapshot | Lớp nền còn được coordinator hiện tại kế thừa |
| `spatial_navigation.py` | Kết nối planner/action với quyền không gian; vòng tick, hold, đổi tuyến và quyết định phục hồi | Lớp nền `SpatialFleetTraffic`, vẫn hoạt động qua kế thừa |
| `continuous_navigation.py` | Chạy tới đích cuối của tuyến thay vì dừng ở từng đỉnh; quản lý tiến độ, hold và action đường đăng ký | Lớp cha của `PermissionFleetTraffic`; một số hàm được lớp con ghi đè |
| `continuous_path.py` | Chiếu pose lên polyline để tính tiến độ; có hàm bo góc/làm mượt và kiểm khoảng hở | Hàm tính tiến độ còn dùng; native không tự bo lại Path Nav2 bằng nhánh cũ |
| `native_path.py` | Giữ đích chính xác khi planner lượng tử hóa; giản lược polyline cho tính quyền | Giản lược hình học quyền không đồng nghĩa đổi toàn bộ Path đưa cho Nav2 |
| `spatial_recovery.py` | Dừng và xác nhận dừng cả nhóm, chọn xe nhường, tìm hốc, giữ các xe khác, mở lại quyền từng bước | `SpatialRecoveryMixin`, tránh hai bên tự thay quyền không đồng bộ |
| `source_wait.py` | Hạn chờ nguồn dữ liệu riêng với hạn tính đường; pause clock không tiêu thời gian chờ | Native coordinator, giữ nguyên mission khi gián đoạn ngắn |
| `traffic_recovery.py` | Bộ đếm `WaitBudget` và tìm điểm nhường từng bước `RecoverySearch` | Không chặn callback UDP/ROS bằng tìm kiếm liên tục |
| `parked_navigation.py` | Nhận diện peer đã đỗ, tạo parked costmap, xử lý xe đang chạy tìm đường vòng tới đích gốc | `ParkedNavigationMixin`; không tự chuyển xe đã đỗ đi nơi khác |
| `peer_obstacles.py` | Tạo `peer_costmap`, `peer_scan`, lọc phản hồi peer thành `scan_costmap` | Executable `fleet_peer_obstacles` trong launch nav |
| `traffic_view.py` | Cache/phân trang hình học zone và trạng thái thưa để trả cho SCADA | Dữ liệu hiển thị; ô zone không phải đơn vị khóa an toàn của spatial mode |

## 3. Nhánh tương thích vẫn phục vụ mô phỏng

Những file sau có thể không được chọn trong một chuyến native, nhưng còn được
import hoặc được launch dùng ở cấu hình khác. Chúng không phải file có thể
chuyển đi mà không điều chỉnh các phụ thuộc.

| File | Nhiệm vụ | Vì sao còn giữ? |
|---|---|---|
| `safe_path_server.py` | Node lập đường an toàn của nhánh không native: kiểm đường/costmap, xử lý snap và tìm đường dự phòng có giới hạn | Launch nav gọi khi spatial bật nhưng `native_navigation` tắt; còn executable `safe_path_server` |
| `registered_path_proxy.py` | Đầu action của BT chuyển yêu cầu đường đăng ký tới coordinator ở nhánh trên | Được `SafePathServer` tạo, khác proxy native |
| `path_safety.py` | Kiểu costmap sống, kiểm/chuẩn hóa đường và tìm đường lưới dự phòng | Vẫn được các lớp nền import; từng hàm được chọn tùy chế độ |
| `spatial_escape.py` | Mixin điều khiển thao tác thoát biên đệm có giới hạn rồi quay lại nhiệm vụ | `SpatialFleetTraffic` còn kế thừa; nhánh escape cũ không được bật chỉ vì native gặp góc kệ |
| `padding_escape.py` | Các điều kiện/hình học/giới hạn cho thao tác thoát biên đệm | Còn tham chiếu từ gate, lớp điều phối và escape; không phải lớp tránh tường chính của native |

`__init__.py` đánh dấu thư mục là package Python; không tự tạo node hoặc nhận UDP.

**Không nên xóa một lớp cha chỉ vì lớp con ghi đè một vài hàm.** Những hàm như
hủy action, xác nhận dừng, quản lý Mission vẫn có thể nằm ở lớp cha đó.

## 4. Công cụ được tách riêng

```text
warehouse_udp_bridge/
├── README.md                    hướng dẫn này
├── __init__.py
├── udp_fleet_node.py            bắt đầu đọc luồng ba robot ở đây
├── ...                         các module mô phỏng ở ba bảng phía trên
└── tools/
    ├── __init__.py              package con chứa công cụ độc lập
    ├── udp_probe_node.py        thử PING/PONG, không dùng scan/odom/Nav2
    └── index.json               đường dẫn trước/sau và hash nội dung đã chuyển
```

`tools/udp_probe_node.py` **không tham gia luồng chạy mô phỏng**. Nó giúp kiểm
tra kết nối WinForms ↔ UDP trước khi mở robot. Đã chuyển khỏi cấp ngoài, giữ
nguyên nội dung và cập nhật entrypoint trong `setup.py`:

```python
'udp_probe = warehouse_udp_bridge.tools.udp_probe_node:main'
```

Lệnh công cụ giữ nguyên:

```bash
ros2 run warehouse_udp_bridge udp_probe
```

Không chạy probe và gateway cùng địa chỉ/cổng 15000. File probe không bị xóa;
được phân nhóm vào `tools` vì còn hữu ích khi chẩn đoán mạng.

## 5. Thứ tự đọc ngắn gọn

1. `udp_fleet_node.py`: `main()` → `__init__()` → `_poll()`.
2. `fleet_router.py`: `dispatch()` chọn robot.
3. `udp_monitor_node.py`: `handle_datagram()` và các callback nhận dữ liệu.
4. `control_adapter.py`: `_handle_control()` → `_send_navigation()` → coordinator.
5. `permission_navigation.py`: cập nhật đường/quyền native.
6. `spatial_navigation.py`: `tick()` → `_manage()` → `_switch_tick()`.
7. `traffic_spatial.py`: `_tick_spatial()` → `_spatial_blockers()` → nhánh tránh/nhường.
8. `permission_regions.py`, `traffic_gate.py`: quyết định cho vận tốc đi tiếp.
9. `parked_navigation.py`, `spatial_recovery.py`: xử lý xe đỗ và vòng chờ.

Đọc YAML và launch bên `warehouse_sim` song song để biết nhánh nào được chọn.
Không cần đọc thuật toán hình học của toàn bộ file lớn ngay ở lượt đầu.

## 5. Luồng dữ liệu khi gateway phục vụ nhiều robot

TF được nhận bởi `FleetTfReceiver` trong một thread/executor riêng. Executor
của gateway vẫn chạy tuần tự để journal, nhiệm vụ, kho hàng và quyền không
bị sửa đồng thời. Mỗi lượt đọc UDP có ngân sách 3 ms, tối đa 32 datagram;
lưới hiển thị được cache chung 100 ms, các trang của cùng client/robot giữ
cùng snapshot tối đa 2 giây. Cache này không được dùng để cấp quyền đi.

Nếu pose/odom/clock cũ, gate vẫn đóng. Action lập đường chờ nguồn tối đa
8 giây khi clock còn tiến, yêu cầu nguồn ổn định 100 ms rồi tính đường từ
pose mới. Thời gian pause clock không tính vào hạn này. Proxy nhận heartbeat
trong lúc chờ; hủy chuyến hoặc đổi serial luôn vô hiệu hóa kết quả tới muộn.
Lỗi nguồn kéo dài kết thúc bằng fault để đối soát, không lặp spin/backup.

Chỉ đội 5 robot dùng `bt_loop_duration=50 ms` (20 Hz); đội 3/4 robot giữ
10 ms. Tần số controller, schema UDP và nhịp cập nhật WinForms không đổi.

Với 5 robot, `FleetExecutor` bảo đảm vòng UDP/traffic có lượt theo nhịp
20 ms và đọc pose/kiểm sức khỏe theo nhịp 100 ms, xen giữa các callback ROS.
Các timer tương ứng được hủy để không chạy trùng. Đây là hạn lập lịch cố gắng
đáp ứng, không phải cam kết realtime cứng: một callback xử lý lâu vẫn gây trễ.
Health kiểm lifecycle vẫn hỏi service theo hạn 1 giây như trước. Đội 3/4 robot
vẫn dùng `SingleThreadedExecutor` và timer cũ; các timer WinForms giữ nguyên.

## 6. Tiếp quản thủ công và góc biên sàn factory

`FactoryRuntime` duyệt `self.robot_ids` khi hủy chặng chờ, đúng với 3–5 xe
đang bật. `manual` chờ các chuyến kết thúc; `manual_takeover` yêu cầu dừng/hủy
các chuyến đang có trước khi mở điều khiển thủ công. Hàng còn trên xe được
giữ trong inventory; hủy điều hướng không tự xuất hoặc nhập hàng.

Lỗi không dự kiến trong nghiệp vụ được lưu vào `FactoryRuntime.error`, khóa
khởi chạy tự động và yêu cầu hủy các lệnh thuộc bộ tự động. UDP giám sát và
truy vấn vẫn hoạt động. Trạng thái fault không được tự coi là đã đối soát xong;
không khởi chạy lại tự động chỉ vì đã mất kết nối rồi nối lại.

Từ 09/11/2026, `DockRoutes` không chèn chặng `junction` tại tim góc nối
đường. Nav2 tự lập đường giữa các trạm và đi trực tiếp tới goal thủ công.
Các chặng `exit`/`approach` vào–ra IN/OUT và đích phục vụ cuối vẫn hoạt động.
Mã chọn tim góc cũ được lưu tại `archive/factory_transit.py` để tham khảo,
không được import trong luồng mô phỏng.

Nav2 dùng mask sàn đã co thêm một ô, còn gate kiểm sàn gốc. Nếu robot bị kẹt
trong phần đệm nhân tạo nhưng đĩa thân vẫn lọt hoàn toàn trên sàn gốc và map
vật lý, `FloorEscapeMixin` đợi goal cũ terminal và odom dừng mới, rồi cấp một
đoạn thoát riêng. Giới hạn: tốc độ 0,03 m/s, góc 0,4 rad/s, phạm vi 0,15 m,
pha chuyển động tối đa 8 giây và tối đa hai lần cho một mission.

Gate tự kiểm lại hình học, quyền peer, clock/TF, tuổi giấy phép và hạn của
đoạn thoát; heartbeat không gia hạn vô hạn. Collision Monitor vẫn kiểm scan
vật lý. Sau khi dừng có bằng chứng odom mới, coordinator trở lại đúng chặng
gốc, giữ `command_id`. Hủy chuyến trong lúc thoát không được tự tiếp tục muộn.


## 7. Pin giả lập factory (09/11/2026)

`warehouse_sim/battery_simulator.py` chạy cùng SIM, đọc ground-truth odometry
và `/clock`. Mô hình thuần Python ở `warehouse_sim/battery_model.py` giảm
0,1 điểm phần trăm mỗi mét, cả đi tiến và lùi; đứng yên không hao pin trong
mô hình theo quãng đường này. `config/battery_factory.yaml` đặt 100%=1000 m,
ngưỡng thấp 20%, dự phòng 5%, sạc 1 điểm phần trăm/giây và tối thiểu 60 giây.
Pin đầu R1–R5 lần lượt 60/70/80/100/30%. Chỉ tạo dữ liệu cho robot được bật.

Mỗi robot có `/robot_i/battery_state` (sensor_msgs/BatteryState),
`/robot_i/battery_sim_status` (JSON có session, SOC và thời gian sạc), và
service `/robot_i/battery/set_charging` (std_srvs/SetBool). Service bật sạc
chỉ thành công khi pose mới, đúng pad/hướng và đã dừng; SIM không tự sạc
ngay khi robot vừa spawn ở pad. Pause không cộng thời gian sạc. Nguồn pin
lưu theo sim_session_id; restart monitor không reset SOC hay thời gian sạc dở.

`battery_manager.py` nhận trạng thái nguồn, chặn nhận chuyến thiếu năng lượng,
đưa xe pin thấp về S riêng bằng `RosWarehouseDriver`/Nav2/traffic. Chưa lấy
hàng thì hủy chặng lấy, nhả đặt chỗ sau xác nhận dừng. Đang mang hàng thì
giao xong nếu đủ pin cho giao + về S + dự phòng; không đủ thì giữ hàng và
báo battery_insufficient_delivery. Đủ 60 giây có thể nhận việc với SOC hiện
tại, không buộc 80%; phải xác nhận ngắt sạc trước khi gửi chuyến mới. Chưa
có việc đúng vai trò thì sạc đến 100%, sau đó scheduler đưa xe về Q.

UDP telemetry có object `battery` tùy chọn: state, percent, phase, charger,
charge_seconds, ready_seconds, range_m và reason. Các trạng thái mới không
được gán vào nav.state. Mất nguồn/clock được báo stale/missing, không giả 0%.
C# nhận qua BatteryTelemetry/TelemetryPacket và hiển thị bằng Form1.Battery.cs
trong tab Dữ liệu robot, gồm thanh pin và cột Pin/sạc cho cả đội. UI/UDP vẫn
100 ms; nguồn pin phát khoảng 1 Hz.

Khởi động lại SIM/NAV/monitor cùng layout:=factory và robot_count:=5 để có
nguồn pin mới. Có thể dùng battery:=false cho cả SIM/monitor khi nghiệm thu
Nav2 độc lập; battery_config:=... chọn profile khác, truyền giống nhau ở hai
launch. Những profile regular/current vẫn vận hành như cũ.
