"""Tạo ảnh chụp và chia trang dữ liệu cho SCADA; dữ liệu hiển thị không tự cấp quyền chuyển động."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from collections import OrderedDict
import hashlib
import json
import time

# 2. Luồng xử lý và các khối chức năng.
def path_confirmation(context, traffic, now=None):
    unknown = dict(confirmation_state='unconfirmed', confirmation_age_ms=None)
    if traffic is None or not traffic.map.spatial.get('native_navigation', False):
        return {}  # Giữ giao thức/hiển thị cũ ở chế độ không có tuyến native.
    now = time.monotonic() if now is None else now
    key, cache = context._state.robot_id, context._path
    mission = traffic.missions.get(key)
    if (mission is None or mission.record['state'] in TERMINAL
            or mission.cancel_requested or traffic.frozen or not cache.points
            or cache.path_id != getattr(mission, 'native_published_path_id', None)
            or mission.route is not getattr(mission, 'native_published_route', None)
            or cache.goal_id != mission.record.get('goal_id')
            or cache.goal_id != context._path_goal):
        return unknown
    simple = traffic.map.spatial.get('simple_traffic', False)
    if simple:
        # Chứng cứ từ đúng nhánh đã phát Path; không phụ thuộc một lần gọi
        # planner cũ sau 5 giây. Giữ cả serial để ACK chặng trước không hợp lệ.
        proof = getattr(mission, 'simple_path_proof', None)
        if (proof is None or proof[0] != mission.serial or proof[1] is not mission.route
                or proof[2:] != (cache.path_id, cache.goal_id)):
            return unknown
    else:
        cached = getattr(mission, 'native_last_plan', None)
        if cached is None or cached[0] != mission.serial:
            return unknown
    agreement = getattr(traffic.gateway, 'layout_agreement', None)
    if agreement is not None and agreement.readiness() != 'ready':
        return unknown
    ages = []
    # Màu tuyến xác nhận hình học của ĐÚNG xe này. Gate vẫn kiểm an toàn
    # toàn đội độc lập; một peer trễ không làm mất danh tính tuyến xe khác.
    sources = (context,) if simple else traffic.contexts.values()
    for ctx in sources:
        pose = ctx._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)
        velocity = ctx._state.velocity.snapshot(('linear', 'angular'), now, .6)
        advanced = ctx._state._clock_advanced_at
        if (pose['state'] != 'fresh' or velocity['state'] != 'fresh'
                or advanced is None or now-advanced > .6
                or ctx._state.navigation_ready() is not True or ctx._external_active()):
            return unknown
        ages.extend((pose['age_ms'], velocity['age_ms'], max(0., (now-advanced)*1000)))
    age = min(2147483647, max(0, int(max(ages, default=0))))
    recovery = getattr(mission, 'native_source_recovery', None)
    source_fault = mission.fault in ('native_source_timeout', 'native_source_unstable')
    recovering = bool(recovery and recovery.get('phase') in (
        'waiting_data', 'stopping', 'stable', 'replanning'))
    if mission.fault and not (source_fault and recovering):
        return unknown
    pair = getattr(traffic, 'pair_recovery', None)
    waiting = (key in traffic.coordinator._spatial_paused
               or bool(getattr(mission, 'native_replan_hold', None))
               or bool(getattr(mission, 'native_waiting_for_data', False))
               or recovering
               or bool(pair and key in pair.get('robots', ())))
    if simple:
        mode = getattr(traffic, 'motion', {}).get(key)
        waiting |= (getattr(mode, 'mode', None) == 'WAIT'
                    or getattr(mission, 'simple_effective_mode', None) == 'WAIT')
    if waiting:
        return dict(confirmation_state='waiting', confirmation_age_ms=age)
    if (mission.switching or mission.fault or not mission.path_valid
            or mission.handle is None or context._active_status.get(cache.goal_id) not in (1, 2)):
        return unknown
    return dict(confirmation_state='current', confirmation_age_ms=age)

def corridor_snapshot(traffic, robot_id, offset=0, client_id=None, snapshot_id=None):
    """Xuất đúng spatial_paths + bán kính; không vẽ lại từ path Nav2/lưới.

    Các trang dùng cùng ảnh chụp tối đa hai giây. Nếu ảnh chụp mất/hết hạn,
    từ chối trang tiếp theo thay vì ghép hai hình học khác thời điểm.
    """
    now = time.monotonic()
    pages = getattr(traffic, '_corridor_wire_pages', None)
    if pages is None:
        pages = traffic._corridor_wire_pages = OrderedDict()
    key = (client_id, robot_id, traffic.contexts[robot_id]._state.bridge_id)
    if offset:
        cached = pages.get(key)
        if cached is None or now-cached[0] > 2. or cached[1]['snapshot_id'] != snapshot_id:
            raise ValueError('corridor_snapshot_expired')
        _, fields, points = cached
    else:
        coordinator = traffic.coordinator
        old = traffic.snapshot(robot_id, 0)
        fields = {k: old[k] for k in ('enabled','state','reason','waiting_for','blocking_robot','wait_ms')}
        points = list(coordinator.spatial_paths.get(robot_id, ()))
        if len(points) > 4096:
            raise ValueError('corridor_too_large')
        fresh = not traffic.frozen and all(coordinator._fresh(r, now) for r in coordinator.robots.values())
        radius = coordinator.spatial_radius
        raw = json.dumps([points, radius, fresh, fields], separators=(',', ':'), sort_keys=True).encode()
        fields.update(snapshot_id=hashlib.sha256(raw).hexdigest()[:32], frame_id='map',
                      radius=radius, source_fresh=fresh)
        pages[key] = (now, fields, points)
        pages.move_to_end(key)
        while len(pages) > 128:
            pages.popitem(last=False)
    if type(offset) is not int or not 0 <= offset <= len(points):
        raise ValueError('invalid_offset')
    size = min(12, len(points)-offset)
    while True:
        page = dict(fields, offset=offset, total=len(points), more=offset+size < len(points),
                    points=points[offset:offset+size])
        envelope = dict(version=2, type='traffic_corridor', request_id='f'*32,
                        robot_id=robot_id, bridge_id=key[2], **page)
        if len(json.dumps(envelope, ensure_ascii=False, separators=(',', ':')).encode()) <= 1024:
            return page
        size -= 1
        if size < 1:
            raise ValueError('corridor_reply_too_large')

def _identity(traffic):
    rows = [dict(id=zone.id, rect=list(zone.rect)) for zone in traffic.map.zone_rows]
    raw = json.dumps(rows, separators=(',', ':'), sort_keys=True).encode()
    return hashlib.sha256(raw).hexdigest()[:32], rows

def _page(traffic, robot_id, kind, fields, rows, offset, limit):
    if type(offset) is not int or not 0 <= offset <= len(rows):
        raise ValueError('invalid_offset')
    context = traffic.contexts[robot_id]
    size = min(limit, len(rows) - offset)
    while True:
        page = dict(fields, offset=offset, total=len(rows),
                    more=offset + size < len(rows), zones=rows[offset:offset + size])
        envelope = dict(version=2, type=kind, request_id='f' * 32,
                        robot_id=robot_id, bridge_id=context._state.bridge_id, **page)
        # Kích thước envelope cũng phải được tính; tên robot dài vẫn không vượt MTU giao thức.
        if len(json.dumps(envelope, ensure_ascii=False, separators=(',', ':')).encode()) <= 1024:
            return page
        size -= 1
        if size <= 0:
            raise ValueError('traffic_reply_too_large')

def geometry_snapshot(traffic, robot_id, offset=0):
    cached = getattr(traffic, '_geometry_wire_cache', None)
    if cached is None:
        cached = traffic._geometry_wire_cache = _identity(traffic)
    identity, rows = cached
    return _page(traffic, robot_id, 'traffic_geometry', dict(geometry_id=identity),
                 rows, offset, 4)

def _sparse_rows(traffic, now):
    # Phần lưới dùng chung cho cả đội. Đây chỉ là cache HIỂN THỊ 100 ms;
    # coordinator/gate tiếp tục đọc pose thật ở mỗi nhịp, không dùng cache này.
    cached = getattr(traffic, '_sparse_wire_cache', None)
    epoch = tuple(context._state.bridge_id for context in traffic.contexts.values())
    if cached is not None and cached[2] == epoch and 0 <= now-cached[0] < .1:
        return cached[1]
    observed = []
    stale = False
    for peer_id, context in traffic.contexts.items():
        pose = context._state.pose.snapshot(('x', 'y', 'yaw'), now, .6)
        if pose['state'] != 'fresh':
            stale = True
        else:
            observed.append((peer_id, (pose['x'], pose['y'])))
    sparse = []
    for index, zone in enumerate(traffic.map.zone_rows):
        owner = traffic.coordinator.holders.get(zone.id)
        state = 'reserved' if owner else 'unknown' if stale else 'free'
        for peer_id, point in observed:
            if zone.contains(point, traffic.map.robot_radius):
                owner, state = peer_id, 'occupied'
                break
        if state != 'free':
            sparse.append([index, owner, state])
    traffic._sparse_wire_cache = (now, sparse, epoch)
    return sparse

def state_snapshot(traffic, robot_id, offset=0, client_id=None):
    now = time.monotonic()
    identity = geometry_snapshot(traffic, robot_id)['geometry_id']
    pages = getattr(traffic, '_state_wire_pages', None)
    if pages is None:
        pages = traffic._state_wire_pages = OrderedDict()
    key = (client_id, robot_id, traffic.contexts[robot_id]._state.bridge_id)
    cached = pages.get(key) if client_id is not None and offset else None
    if cached is not None and 0 <= now-cached[0] < 2.:
        # Một lượt tải nhiều trang phải cùng revision. Mất gói và tải lại
        # offset cũ vẫn dùng snapshot đó; offset=0 bắt đầu lượt mới.
        _, fields, sparse = cached
        return _page(traffic, robot_id, 'traffic_state', fields, sparse, offset, 8)
    old = traffic.snapshot(robot_id, 0)
    fields = {key: old[key] for key in ('enabled', 'state', 'reason', 'waiting_for',
                                       'blocking_robot', 'wait_ms')}
    recorder=getattr(traffic,'wait_recorder',None)
    if recorder is not None:
        measured=recorder.snapshot(robot_id,now)
        fields.update(wait_mode=measured['state'],wait_id=measured['id'],
                      wait_ms=measured['ms'],hold_cause=measured['cause'],hold_ms=measured['cause_ms'])
    sparse = _sparse_rows(traffic, now)
    # Tuổi chờ vẫn trả chính xác; chỉ lượng tử hóa nó khi tạo revision để trang không đổi
    # phiên bản chỉ vì vài mili giây trôi qua giữa hai datagram.
    revision_fields = dict(fields, wait_ms=fields['wait_ms'] // 1000)
    raw = json.dumps([sparse, revision_fields], separators=(',', ':'), sort_keys=True).encode()
    fields.update(geometry_id=identity, revision=hashlib.sha256(raw).hexdigest()[:32])
    if client_id is not None:
        pages[key] = (now, fields, sparse)
        pages.move_to_end(key)
        while len(pages) > 128:
            pages.popitem(last=False)
    return _page(traffic, robot_id, 'traffic_state', fields, sparse, offset, 8)

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.robot.state import TERMINAL
