"""Chọn đúng robot_id cho từng gói lệnh; không dùng chung trạng thái lệnh giữa các xe."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
import re
import uuid

# 2. Luồng xử lý và các khối chức năng.
class FleetRouter:
    """Own the catalog and dispatch only to explicitly registered robot contexts."""

    # Chốt danh sách robot hợp lệ và kiểm tra danh sách vừa một datagram.
    # KHỞI TẠO: chuẩn bị dữ liệu, subscription/client/timer cần dùng; đọc phần này trước để biết đối tượng giữ những trạng thái nào.
    def __init__(self, contexts, catalog):
        if not contexts or len(contexts) > 32:
            raise ValueError('fleet must contain 1..32 robots')
        if set(contexts) != {robot['id'] for robot in catalog} or len(catalog) != len(contexts):
            raise ValueError('catalog must match robot contexts exactly')
        self.contexts = dict(contexts)
        self.catalog = catalog
        self.gateway_id = uuid.uuid4().hex
        # Refuse a catalog which cannot fit the existing protocol instead of truncating it.
        encode_control(dict(version=2, type='robots', request_id='0' * 32,
                            robot_id=next(iter(contexts)), bridge_id=self.gateway_id,
                            robots=catalog))

    # Không tìm thấy robot thì báo lỗi; tuyệt đối không gửi nhầm sang robot khác.
    def dispatch(self, data):
        """Reject unknown IDs; never fall back to a different robot."""
        fields = _decode_fields(data)
        if not isinstance(fields, dict):
            raise ProtocolError('invalid_object')
        robot_id = fields.get('robot_id')
        if (not isinstance(robot_id, str)
                or re.fullmatch(r'[A-Za-z0-9_-]{1,64}', robot_id) is None):
            raise ProtocolError('unknown_robot')
        context = self.contexts.get(robot_id)
        # STOP có phạm vi toàn đội, không phụ thuộc robot đang chọn còn
        # nằm trong roster hay không. Lệnh navigate/hủy vẫn buộc đúng ID.
        if fields.get('version') == 2 and fields.get('type') == 'fleet_stop':
            request = decode_control(data, robot_id)
            anchor = context or next(iter(self.contexts.values()))
            operator = getattr(anchor, '_operator', None)
            if operator is not None:
                try:
                    operator.stop_fleet(request['stop_id'])
                    return encode_control(dict(version=2, type='operator_state',
                        request_id=request['request_id'], robot_id=robot_id,
                        bridge_id=anchor._state.bridge_id,
                        **operator.snapshot(anchor._state.robot_id, request['client_id'])))
                except (ValueError, OSError) as error:
                    return encode_control(dict(version=2, type='error',
                        request_id=request['request_id'], robot_id=robot_id,
                        bridge_id=anchor._state.bridge_id, reason=str(error)[:96]))
        if context is not None:
            return context.handle_datagram(data)
        if fields.get('version') == 2:
            request = decode_control(data, robot_id)
            return encode_control(dict(
                version=2, type='error', request_id=request['request_id'],
                robot_id=robot_id, bridge_id=self.gateway_id, reason='unknown_robot'))
        raise ProtocolError('unknown_robot')

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.communication.protocol import ProtocolError
from warehouse_udp_bridge.factory.communication.protocol import _decode_fields
from warehouse_udp_bridge.factory.communication.protocol import decode_control
from warehouse_udp_bridge.factory.communication.protocol import encode_control
