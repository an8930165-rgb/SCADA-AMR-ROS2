"""Các phép tính tuyến và dải quyền: chiếu tiến độ, xét cùng chiều, kiểm vùng quét và khoảng hở tại biên sàn."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from functools import lru_cache
import math
import struct

# 2. Luồng xử lý và các khối chức năng.
floor_escape_MAX_TRAVEL = .15

floor_escape_MAX_SPEED = .03

floor_escape_MAX_ANGULAR = .4

floor_escape_TIMEOUT = 16.

def navigation_grid(topology):
    # Cùng phép co một ô ở tám hướng với warehouse_sim.operating_area.
    # Cache bất biến, dùng chung quy tắc cho coordinator và gate độc lập.
    if not hasattr(topology, '_floor_navigation_grid'):
        grid = getattr(topology, 'operating_area', None)
        result = None
        if grid is not None:
            blocked = set(grid.blocked)
            for x, y in grid.blocked:
                blocked.update((x+dx, y+dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                               if 0 <= x+dx < grid.width and 0 <= y+dy < grid.height)
            result = OccupancyGrid(grid.width, grid.height, grid.resolution, grid.origin, blocked)
        topology._floor_navigation_grid = result
    return topology._floor_navigation_grid

def floor_escape_clearance(grid, point, span=.5):
    x, y = grid._local(point);r = grid.resolution
    best = min(x, y, grid.width*r-x, grid.height*r-y, span)
    for gx in range(math.floor((x-span)/r), math.floor((x+span)/r)+1):
        for gy in range(math.floor((y-span)/r), math.floor((y+span)/r)+1):
            if (gx, gy) in grid.blocked:
                best = min(best, math.hypot(max(gx*r-x, 0., x-(gx+1)*r),
                                           max(gy*r-y, 0., y-(gy+1)*r)))
    return best

def floor_escape_eligible(topology, point):
    grid = navigation_grid(topology)
    if grid is None or not topology.spatial.get('native_navigation'):
        return False
    # Chỉ phần đệm mới sinh cho Nav2 gây kẹt. Thân+biên vẫn phải lọt trên
    # map vật lý VÀ sàn gốc, không cứu xe đã đi vào vùng xám thật.
    radius = topology.navigation_radius
    gap = floor_escape_clearance(grid, point)
    return (topology.navigation_robot_radius-.08 <= gap < radius+.015 and
            topology.occupancy.segment_clear(point, point, radius) and
            topology.operating_area.segment_clear(point, point, radius))

def floor_escape_segment_clear(topology, start, end, origin):
    grid = navigation_grid(topology)
    if (grid is None or not floor_escape_eligible(topology, origin) or
            max(math.dist(origin, start), math.dist(origin, end)) > floor_escape_MAX_TRAVEL+1e-6 or
            not topology.navigation_segment_clear(start, end)):
        return False
    previous = floor_escape_clearance(grid, origin)
    for i in range(max(1, math.ceil(math.dist(start, end)/.002))+1):
        n = max(1, math.ceil(math.dist(start, end)/.002))
        point = (start[0]+(end[0]-start[0])*i/n, start[1]+(end[1]-start[1])*i/n)
        gap = floor_escape_clearance(grid, point)
        # Chỉ bù 1 mm sai số pose so với mức tốt nhất, không cho trôi dần vào biên.
        if gap < previous-.001:
            return False
        previous = max(previous, gap)
    return True

def floor_escape_validate(topology, origin, target):
    if (not floor_escape_segment_clear(topology, origin, target, origin) or
            floor_escape_clearance(navigation_grid(topology), target) < topology.navigation_radius+.02):
        raise TrafficError('floor_escape_unavailable')

def floor_escape_find_route(coordinator, key, now):
    origin = coordinator.robots[key].pose;topology = coordinator.map
    if not floor_escape_eligible(topology, origin):
        return None
    yaw = coordinator._spatial_yaws[key];options = []
    for i in range(32):
        angle = i*math.pi/16
        target = (origin[0]+.12*math.cos(angle), origin[1]+.12*math.sin(angle))
        try:floor_escape_validate(topology, origin, target)
        except TrafficError:continue
        if coordinator._spatial_blockers(key, (origin, target), now):continue
        delta = abs(math.atan2(math.sin(angle-yaw), math.cos(angle-yaw)))
        options.append((min(delta, math.pi-delta), -floor_escape_clearance(navigation_grid(topology), target), target))
    if not options:return None
    target = min(options)[2]
    try:
        return topology.route_from_polyline((origin, target), start=origin, nav2_owned=True)
    except TrafficError:
        return None

def floor_escape_motion(pose, target, origin=None):
    # Đoạn thoát chỉ dài 12 cm: đuổi theo góc tới endpoint mỗi nhịp gây
    # dừng/quay liên tục khi gần endpoint. Bám hướng của đoạn đã kiểm tra,
    # chỉnh góc đồng thời lúc chạy; gate vẫn kiểm tra từng cung chuyển động.
    anchor = pose if origin is None else origin
    angle = math.atan2(target[1]-anchor[1], target[0]-anchor[0])
    delta = math.atan2(math.sin(angle-pose[2]), math.cos(angle-pose[2]));sign = 1.
    if abs(delta) > math.pi/2:
        sign = -1.;delta = math.atan2(math.sin(delta-math.pi), math.cos(delta-math.pi))
    angular = max(-floor_escape_MAX_ANGULAR, min(floor_escape_MAX_ANGULAR, delta))
    return (0. if abs(delta) > .15 else sign*floor_escape_MAX_SPEED, angular)

def settings(value, minimum):
    if not isinstance(value, dict):
        raise ValueError('same_direction must be a mapping')
    cfg = dict(enabled=False, target_distance=.8, reaction_time=.5,
               braking_deceleration=.35, max_speed=.20,
               parallel_clearance=max(.65, minimum), lateral_tolerance=.15,
               direction_degrees=15., preview_distance=1.4, confirm_time=.25)
    if set(value)-set(cfg):
        raise ValueError('Unknown same_direction setting')
    cfg.update(value)
    if type(cfg['enabled']) is not bool:
        raise ValueError('same_direction.enabled must be boolean')
    for key in set(cfg)-{'enabled'}:
        if type(cfg[key]) not in (int, float) or not math.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError('Invalid same_direction.'+key)
    if (cfg['target_distance'] <= minimum+.02 or cfg['parallel_clearance'] < minimum
            or cfg['direction_degrees'] > 20 or cfg['max_speed'] > .20
            or cfg['braking_deceleration'] > .5 or cfg['reaction_time'] < .35
            or cfg['preview_distance'] < 1.2 or cfg['confirm_time'] < .2):
        raise ValueError('Unsafe same_direction limits')
    return cfg

def _preview(coordinator, key, length):
    route = coordinator.routes.get(key)
    if route is None or route.length < .45:
        return ()
    rows, _, _ = coordinator._remaining(key, len(route.points)-1)
    if not rows:
        return ()
    return take(rows, length)

def take(points, length):
    """Cắt đường theo mét thật, giữ đúng các góc và điểm cuối đoạn được cấp."""
    if not points:
        return ()
    out = [tuple(points[0])]
    for a, b in zip(points, points[1:]):
        distance = math.dist(a, b)
        if distance < 1e-9:
            continue
        if distance > length:
            if length > 1e-9:
                out.append(tuple(a[i]+(b[i]-a[i])*length/distance for i in range(2)))
            break
        out.append(tuple(b))
        length -= distance
    return tuple(out)

def _relation(coordinator, owner, peer, now, confirmed=True):
    cfg = coordinator.map.spatial.get('same_direction', {})
    if not cfg.get('enabled') or not coordinator.map.spatial.get('native_navigation'):
        return None
    pair = tuple(sorted((owner, peer)))
    seen = getattr(coordinator, '_flow_seen', None)
    if seen is None:
        seen = coordinator._flow_seen = {}
    def invalid():
        seen.pop(pair, None)
        return None
    robots = [coordinator.robots[k] for k in (owner, peer)]
    motion = getattr(coordinator, '_motion', {})
    if any(not coordinator._fresh(r, now) or k in coordinator._spatial_paused
           or r.state == 'stopping' or k not in motion or now-motion[k][3] > .4
           or motion[k][0] < -.005 or abs(motion[k][1]) > .35
           for k, r in zip((owner, peer), robots)):
        return invalid()
    paths = [_preview(coordinator, k, cfg['preview_distance']) for k in (owner, peer)]
    directions = [coordinator._route_direction(k) for k in (owner, peer)]
    missing_route = any(len(p) < 2 for p in paths) or any(u is None for u in directions)
    u, v = directions
    targets = getattr(coordinator, '_flow_targets', {})
    def target_for(key):
        return targets.get(key) or (coordinator.routes[key].target if key in coordinator.routes else None)
    if any(target_for(key) is None for key in (owner, peer)):
        return invalid()
    # Bám đuôi là chế độ quá cảnh. Gần đích phải trả việc căn vị trí/yaw
    # cho Nav2; nếu tiếp tục ép khoảng cách mục tiêu 0,8 m khi leader dừng,
    # follower có thể bị giữ cách đích vài centimét rồi hủy/gửi lại chặng.
    if any(math.dist(robot.pose, target_for(key)) <= .30
           for key, robot in zip((owner, peer), robots)):
        return invalid()
    dot = lambda a, b: a[0]*b[0]+a[1]*b[1]
    cosine = math.cos(math.radians(cfg['direction_degrees']))
    def aligned(paths, axis):
        for path in paths:
            for a, b in zip(path, path[1:]):
                d = math.dist(a, b)
                if d > 1e-8 and dot(axis, ((b[0]-a[0])/d, (b[1]-a[1])/d)) < cosine:
                    return False
        return True
    if missing_route or dot(u, v) < cosine or not aligned(paths, u):
        # Planner có thể đã vòng qua THÂN peer đang chuyển động. Chỉ nhận
        # lại ý định thẳng nếu cả hai đích cùng hướng và đoạn thẳng tĩnh/vùng
        # hoạt động đều trống. Không bỏ qua một góc rẽ bắt buộc do tường.
        intent, straight = [], []
        for key, robot in zip((owner, peer), robots):
            index = 0 if key == owner else 1
            # Khi đã có path, dùng hướng chung của preview (bỏ vòng nhỏ do
            # peer động), không ép hai đích cuối phải cùng một đường thẳng.
            target = paths[index][-1] if len(paths[index]) >= 2 else target_for(key)
            # Hai xe đang thẳng hàng: đường vòng do snapshot thân leader cũ
            # không được tự phá hợp đồng bám đuôi. Chỉ phục hồi ý định tới
            # đích chặng nếu CẢ HAI đoạn thẳng tới đích đều thông và cùng
            # hướng. Xe song song/nhập tuyến vẫn xét preview thực như cũ.
            axis = (math.cos(motion[owner][2]), math.sin(motion[owner][2]))
            delta = tuple(robots[1].pose[i]-robots[0].pose[i] for i in range(2))
            inline = abs(delta[0]*axis[1]-delta[1]*axis[0]) <= cfg['lateral_tolerance']
            direct = [target_for(k) for k in (owner, peer)]
            direct_axes = []
            if inline:
                for k, r, end in zip((owner, peer), robots, direct):
                    length = math.dist(r.pose, end)
                    area = getattr(coordinator.map, 'operating_area', None)
                    if (length < .45 or not coordinator.map.navigation_segment_clear(r.pose, end)
                            or area is not None and not area.segment_clear(
                                r.pose, end, coordinator.map.navigation_radius)):
                        break
                    direct_axes.append(tuple((end[i]-r.pose[i])/length for i in range(2)))
            if len(direct_axes) == 2 and dot(*direct_axes) >= cosine:
                target = target_for(key)
            distance = math.dist(robot.pose, target)
            if distance < .45:
                return invalid()
            direction = tuple((target[i]-robot.pose[i])/distance for i in range(2))
            end = tuple(robot.pose[i]+direction[i]*min(distance, cfg['preview_distance']) for i in range(2))
            if not coordinator.map.navigation_segment_clear(robot.pose, end):
                return invalid()
            area = getattr(coordinator.map, 'operating_area', None)
            if area is not None and not area.segment_clear(robot.pose, end, coordinator.map.navigation_radius):
                return invalid()
            intent.append(direction);straight.append((robot.pose, end))
        u, v = intent
        if dot(u, v) < cosine:
            return invalid()
        paths = straight
    # Kiểm cả preview: đang cùng yaw nhưng sắp rẽ/nhập tuyến thì không miễn quyền.
    for key, path in zip((owner, peer), paths):
        yaw = motion[key][2]
        if dot(u, (math.cos(yaw), math.sin(yaw))) < math.cos(math.radians(35.)):
            return invalid()
        for a, b in zip(path, path[1:]):
            d = math.dist(a, b)
            if d > 1e-8 and dot(u, ((b[0]-a[0])/d, (b[1]-a[1])/d)) < cosine:
                return invalid()
    # Tiếp tuyến đầu Nav2 có thể chéo vài độ để sửa sai số ngang. Dùng
    # hướng thân chung cho phép chiếu trước/sau/ngang, tránh hai xe thật
    # đang song song bị xem là nhập tuyến vì một điểm hiệu chỉnh đầu path.
    yaws = [motion[k][2] for k in (owner, peer)]
    if math.cos(yaws[0]-yaws[1]) < math.cos(math.radians(20.)):
        return invalid()
    heading = (sum(math.cos(y) for y in yaws), sum(math.sin(y) for y in yaws))
    norm = math.hypot(*heading)
    u = (heading[0]/norm, heading[1]/norm)
    dx, dy = (robots[1].pose[i]-robots[0].pose[i] for i in range(2))
    along, lateral = dx*u[0]+dy*u[1], abs(dx*u[1]-dy*u[0])
    old = seen.get(pair)
    parallel_limit = cfg['parallel_clearance']
    if old is not None and old[0][0] == 'parallel':
        parallel_limit = max(2*coordinator.spatial_radius+.02, parallel_limit-.03)
    if lateral <= cfg['lateral_tolerance'] and abs(along) > 1e-4:
        kind, role = 'following', 'follower' if along > 0 else 'leader'
    elif lateral >= parallel_limit:
        pass
        if paths_conflict(*paths, 2*coordinator.spatial_radius):
            return invalid()
        kind, role = 'parallel', 'parallel'
    else:
        return invalid()
    # Tuyến cũ đang chờ controller bàn giao không được bỏ qua nếu hướng khác.
    for key in (owner, peer):
        for expires, prior in (getattr(coordinator, '_native_previous_paths', {}).get(key, []) if confirmed else []):
            if expires > now:
                for a, b in zip(prior, prior[1:]):
                    d = math.dist(a, b)
                    # Đoạn đầu cũ sát thân chỉ là bước snap/căn lại path,
                    # không phải bằng chứng hai tuyến nhập nhau. Phần đường
                    # xa hơn vẫn kiểm hướng; gate vẫn kiểm thân/quỹ đạo thật.
                    if d <= .15 and math.dist(a, coordinator.robots[key].pose) <= .25:
                        continue
                    if d > 1e-8 and dot(u, ((b[0]-a[0])/d, (b[1]-a[1])/d)) < cosine:
                        return invalid()
    row = dict(peer=peer, role=role, position=list(robots[1].pose),
               velocity=max(0., motion[peer][0]), heading=list(u))
    if not confirmed:
        return row
    old = seen.get(pair)
    leader = peer if role == 'follower' else owner if role == 'leader' else None
    identity = (kind, leader, tuple(target_for(k) for k in pair))
    if old is None or old[0] != identity:
        seen[pair] = (identity, now)
        return None
    if now-old[1] < cfg['confirm_time']:
        return None
    return dict(peer=peer, role=role, position=list(robots[1].pose),
                velocity=max(0., motion[peer][0]), heading=list(u))

def relation(coordinator, owner, peer, now):
    cache = getattr(coordinator, '_flow_relation_cache', None)
    if cache is None:
        cache = coordinator._flow_relation_cache = {}
    key = (owner, peer, now, tuple((k, r.version, id(coordinator.routes.get(k)),
        k in coordinator._spatial_paused, getattr(coordinator, '_motion', {}).get(k),
        getattr(coordinator, '_flow_targets', {}).get(k))
        for k, r in coordinator.robots.items()))
    if key not in cache:
        if len(cache) > 128:
            cache.clear()
        cache[key] = _relation(coordinator, owner, peer, now)
    return cache[key]

def candidate(coordinator, owner, peer, now):
    """Quan hệ hình học tức thời để không nhầm nhường đường thành đối đầu.

    Chỉ dùng bỏ khóa xe TRƯỚC và lọc vòng chờ do đặt chỗ; xe sau vẫn phải
    qua xác nhận flow và kiểm vận tốc. Hai thân sát biên không được miễn.
    """
    a, b = coordinator.robots[owner], coordinator.robots[peer]
    if a.pose is None or b.pose is None or math.dist(a.pose, b.pose) <= (
            2*coordinator.map.robot_radius+coordinator.map.spatial['safety_margin']+.02):
        return None
    return _relation(coordinator, owner, peer, now, confirmed=False)

def static_flow_path_valid(coordinator, owner, points, now):
    """IsPathValid có thể sai vì peer cùng chiều sẽ rời vị trí hiện tại.

    Chỉ thay thế kết luận đó khi đường tĩnh/vùng hoạt động vẫn sạch và
    không đè thân các peer KHÔNG thuộc hợp đồng cùng chiều. Gate/local
    tiếp tục kiểm thân và khoảng cách ở mỗi nhịp, không cấp trọn path này.
    """
    pass
    exempt = {key for key in coordinator.robots if key != owner
              and candidate(coordinator, owner, key, now) is not None}
    if not exempt or not points or any(not coordinator._fresh(r, now) for r in coordinator.robots.values()):
        return False
    area = getattr(coordinator.map, 'operating_area', None)
    for a, b in (tuple(zip(points, points[1:])) or ((points[0], points[0]),)):
        if not coordinator.map.navigation_segment_clear(a, b):
            return False
        if area is not None and not area.segment_clear(a, b, coordinator.map.navigation_radius):
            return False
    for key, robot in coordinator.robots.items():
        if key != owner and key not in exempt and paths_conflict(points, (robot.pose,), 2*coordinator.spatial_radius):
            return False
    return True

def peers(coordinator, owner, now):
    return [r for key in coordinator.robots if key != owner
            for r in [relation(coordinator, owner, key, now)] if r is not None]

def clipped(coordinator, owner, points, now):
    """Xe sau không chiếm trước vùng thân/đệm của xe trước."""
    if not points:
        return points
    length = math.inf
    for row in peers(coordinator, owner, now):
        if row['role'] == 'follower':
            p, u = row['position'], row['heading']
            gap = sum((p[i]-points[0][i])*u[i] for i in range(2))
            length = min(length, max(0., gap-2*coordinator.spatial_radius-.02))
    return take(points, length) if math.isfinite(length) else tuple(points)

def speed_limit(cfg, spatial_radius, pose, rows):
    """Giới hạn bám đuôi có tính phản ứng/phanh; xe trước có thể dừng ngay."""
    limit = cfg['max_speed']
    for row in rows:
        if row['role'] != 'follower':
            continue
        u, p = row['heading'], row['position']
        gap = sum((p[i]-pose[i])*u[i] for i in range(2))
        space = max(0., gap-2*spatial_radius-.02)
        a, reaction = cfg['braking_deceleration'], cfg['reaction_time']
        safe = math.sqrt((a*reaction)**2+2*a*space)-a*reaction
        tracking = max(0., row['velocity']+.7*(gap-cfg['target_distance']))
        limit = min(limit, safe, tracking)
    return max(0., limit)

def flow_validation_parts(coordinator, owner, points, now):
    """Chia các đoạn cần IsPathValid, chỉ bỏ vùng sát peer đã được xác nhận.

    Vật cản động khác ngoài vùng peer vẫn phải qua costmap Nav2, không được
    biến toàn bộ kết quả False thành True chỉ nhờ một cặp cùng chiều.
    """
    if not static_flow_path_valid(coordinator, owner, points, now):
        return None
    bodies = [r.pose for key,r in coordinator.robots.items() if key != owner
              and candidate(coordinator, owner, key, now) is not None]
    # Chừa footprint/inflation của peer và tối đa một nhịp global 1 Hz.
    radius = 2*coordinator.spatial_radius+.25
    parts, current = [], []
    for index, point in enumerate(points):
        if any(math.dist(point, body) <= radius for body in bodies):
            if current:
                parts.append(current);current=[]
        else:
            current.append(index)
    if current:
        parts.append(current)
    return parts

def project_progress(points, pose, previous=0., maximum=math.inf, step=math.inf):
    """Chiếu trong cửa sổ tiến về phía trước; không nhảy sang vòng tuyến tương lai."""
    offset, best = 0., None
    for index, (a, b) in enumerate(zip(points, points[1:])):
        length = math.dist(a, b)
        if length < 1e-9:
            continue
        lower, upper = max(previous, offset), min(maximum, previous+step, offset+length)
        if lower <= upper+1e-9:
            dot = ((pose[0]-a[0])*(b[0]-a[0]) + (pose[1]-a[1])*(b[1]-a[1]))/length
            arc = max(lower, min(upper, offset+dot))
            t = (arc-offset)/length
            point = (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]))
            candidate = (math.dist(pose, point), arc, index, point)
            if best is None or candidate[:2] < best[:2]:
                best = candidate
        offset += length
    return best

def rounded_path(points, clear, trim=.30, spacing=.025):
    """Bo Bézier tiếp tuyến hai cạnh; giữ góc cũ nếu cung mới cắt vật cản."""
    compact = []
    for point in points:
        point = tuple(point)
        if compact and math.dist(compact[-1], point) < 1e-8:
            continue
        while len(compact) >= 2:
            a, b = compact[-2:]
            dx, dy = point[0]-a[0], point[1]-a[1]
            cross = abs((b[0]-a[0])*dy-(b[1]-a[1])*dx)
            dot = (b[0]-a[0])*(point[0]-b[0])+(b[1]-a[1])*(point[1]-b[1])
            if cross > 1e-6*max(math.hypot(dx, dy), 1e-6) or dot < 0:
                break
            compact.pop()
        compact.append(point)
    if len(compact) < 3:
        return tuple(compact)
    output = [compact[0]]
    for i, vertex in enumerate(compact[1:-1], 1):
        before, after = compact[i-1], compact[i+1]
        left, right = math.dist(before, vertex), math.dist(vertex, after)
        incoming = ((vertex[0]-before[0])/left, (vertex[1]-before[1])/left)
        outgoing = ((after[0]-vertex[0])/right, (after[1]-vertex[1])/right)
        angle = math.acos(max(-1., min(1., sum(a*b for a, b in zip(incoming, outgoing)))))
        accepted = None
        if .12 < angle < 2.8:
            extent = min(trim, .45*left, .45*right)
            for factor in (1., .75, .5, .25):
                distance = extent*factor
                if distance < .025:
                    continue
                a = tuple(vertex[k]-incoming[k]*distance for k in (0, 1))
                b = tuple(vertex[k]+outgoing[k]*distance for k in (0, 1))
                count = max(2, math.ceil(2*distance/spacing))
                curve = [tuple((1-t)**2*a[k]+2*(1-t)*t*vertex[k]+t*t*b[k]
                               for k in (0, 1)) for t in (j/count for j in range(count+1))]
                rows = [output[-1], *curve, after]
                if all(clear(p, q) for p, q in zip(rows, rows[1:])):
                    accepted = curve
                    break
        output.extend(accepted if accepted is not None else [vertex])
    output.append(compact[-1])
    return tuple(output)

def smooth_route(traffic, route, live=None):
    """Chỉ đổi tuyến trước đăng ký quyền, không bo lại tuyến robot đang chạy."""
    from warehouse_udp_bridge.factory.traffic.validation import validate_path
    from warehouse_udp_bridge.factory.traffic.validation import TrafficError
    if not traffic.spatial.get('continuous_tracking') or route.escape_start is not None:
        return route

    def clear(a, b):
        return traffic.navigation_segment_clear(a, b) and (live is None or live.clear(a, b))

    points = rounded_path(route.points, clear, traffic.spatial['corner_rounding_distance'])
    try:
        validate_path(traffic, points, live)
        return traffic.route_from_polyline(points, start=route.points[0])
    except TrafficError:
        # Tuyến dài quá giới hạn hoặc không đủ chỗ bo: dùng lại tuyến đã kiểm.
        return route

def region_permit(coordinator, identity, now):
    """Snapshot hữu hạn; cả robot đứng yên cũng là một vùng đang chiếm."""
    sections = sorted(key for key, owner in coordinator.section_holders.items()
                      if owner == identity)
    blocked = []
    for peer, robot in coordinator.robots.items():
        if peer == identity or robot.pose is None:
            continue
        rows = [coordinator.spatial_paths.get(peer, ()), (robot.pose,)]
        rows += [path for expires, path in getattr(
            coordinator, '_native_previous_paths', {}).get(peer, []) if expires > now]
        pass
        flow = relation(coordinator, identity, peer, now)
        if flow is None:
            pass
            possible = candidate(coordinator, identity, peer, now)
            if possible is not None and possible['role'] == 'leader':
                flow = possible
        if flow is not None:
            # Quan hệ cùng chiều đã kiểm chứng: vẫn giữ đĩa thân thật.
            rows = [(robot.pose,)]
        for path in rows:
            if path:
                # Cấp quyền xét tổng hai dải. Khi kiểm chuyển động thực,
                # chế độ nhường tại chỗ tách thân xe thực khỏi biên của peer.
                point_only = all(math.dist(p, robot.pose) <= 1e-9 for p in path)
                if (not point_only and coordinator.stationary_peer(identity, peer, now)
                        and all(math.dist(p, path[0]) <= 1e-9 for p in path)
                        and math.dist(path[0], robot.pose) <=
                        coordinator.map.spatial['arrival_xy_tolerance']):
                    # Cùng hợp đồng với coordinator: quyền điểm của xe dừng
                    # dùng pose thật, không giữ một dải giả vì nhiễu odom.
                    path, point_only = (robot.pose,), True
                radius = coordinator.spatial_radius + (
                    coordinator.map.robot_radius if point_only else coordinator.spatial_radius)
                blocked.append({'points': list(path), 'radius': radius})
    result = dict(mode='regions', sections=sections, blocked_paths=blocked)
    pass
    flow_rows = peers(coordinator, identity, now)
    if flow_rows:
        result['flow'] = flow_rows
    return result

def validate_region_permit(topology, value):
    """Không tin bán kính/ID vùng từ gói lỗi; schema sai phải thu hồi quyền."""
    sections, blocked = value['sections'], value['blocked_paths']
    known = {section.id for section in topology.critical_sections}
    if (not isinstance(sections, list) or len(sections) > len(known)
            or any(not isinstance(key, str) or key not in known for key in sections)
            or len(set(sections)) != len(sections)
            or not isinstance(blocked, list) or len(blocked) > 128):
        raise TrafficError('Invalid region permit')
    result = []
    expected = 2*topology.robot_radius+topology.spatial['safety_margin']
    for row in blocked:
        if (not isinstance(row, dict) or set(row) != {'points', 'radius'}
                or type(row['radius']) not in (int, float)
                or not math.isfinite(row['radius'])
                or min(abs(row['radius']-expected), abs(row['radius'] -
                       2*(topology.robot_radius+topology.spatial['safety_margin']))) > 1e-9
                or not isinstance(row['points'], list) or not 1 <= len(row['points']) <= 1024):
            raise TrafficError('Invalid peer permission envelope')
        points = tuple(_point(point) for point in row['points'])
        if (row['radius'] < 2*(topology.robot_radius+topology.spatial['safety_margin'])-1e-9
                and any(math.dist(points[0], p) > 1e-9 for p in points)):
            raise TrafficError('Moving reservation needs both tracking margins')
        result.append((points, row['radius']))
    return frozenset(sections), tuple(result)

def motion_permitted(topology, regions, points):
    """Kiểm cung dự đoán với vùng chưa được cấp, không yêu cầu bám path 5 cm."""
    if regions is None:
        return False, 'no_region_snapshot'
    area = getattr(topology, 'operating_area', None)
    if area is not None and any(not area.segment_clear(a, b, topology.navigation_radius)
                                for a, b in zip(points, points[1:])):
        return False, 'outside_operating_area'
    owned, blocked = regions
    for section in topology.critical_sections:
        if section.id not in owned and any(
                _segment_rect(a, b, section.rect, topology.robot_radius)
                for a, b in zip(points, points[1:])):
            return False, 'unowned_critical_section'
    for path, radius in blocked:
        moving = any(math.dist(path[0], p) > 1e-9 for p in path)
        if moving and topology.spatial.get('stationary_yield'):
            # Tâm đường dự kiến đã có hai biên tracking ở coordinator.
            # Gate kiểm thân THỰC của xe mình với dải peer: r + (r + margin),
            # không cộng thêm margin của xe mình lần nữa vào chuyển động thực.
            radius -= topology.spatial['safety_margin']
        if paths_conflict(points, path, radius):
            return False, 'peer_region_occupied'
    return True, 'permitted'

MAX_DEFICIT = .005

padding_escape_MAX_TRAVEL = .15

padding_escape_MAX_SPEED = .03

padding_escape_MAX_ANGULAR = .4

padding_escape_TIMEOUT = 15.

BODY_MARGIN = .01

POSE_TOLERANCE = .001

GEOMETRY_EPSILON = 1e-6

def padding_escape_clearance(traffic, point):
    """Khoảng cách thật tới hình vuông ô PGM gần nhất, kể cả biên bản đồ."""
    grid = traffic.occupancy
    x, y = grid._local(point)
    r = grid.resolution
    best = min(x, y, grid.width*r-x, grid.height*r-y)
    span = traffic.navigation_radius + .10
    for gx in range(math.floor((x-span)/r), math.floor((x+span)/r)+1):
        for gy in range(math.floor((y-span)/r), math.floor((y+span)/r)+1):
            if (gx, gy) in grid.blocked:
                dx = max(gx*r-x, 0., x-(gx+1)*r)
                dy = max(gy*r-y, 0., y-(gy+1)*r)
                best = min(best, math.hypot(dx, dy))
    return min(best, span)

def padding_escape_eligible(traffic, point):
    """Chỉ nhận start lấn tối đa 5 mm vào đệm; thân vẫn dư ít nhất 1 cm."""
    if traffic.policy != 'spatial_horizon':
        return False
    gap = padding_escape_clearance(traffic, point)
    # Điểm bắt đầu có thể đang ở trong mask đệm: đó chính là lúc cần thoát.
    # Không yêu cầu đã nằm ngoài mask mới cho phục hồi. Giới hạn thiếu đệm
    # 5 mm và khoảng hở thân 1 cm vẫn bắt buộc; tuyến thường giữ kiểm tra cũ.
    return (traffic.navigation_radius-MAX_DEFICIT <= gap <= traffic.navigation_radius
            and gap > traffic.navigation_robot_radius+BODY_MARGIN)

def padding_escape_segment_clear(traffic, a, b, origin):
    """Mọi mẫu cách nhau tối đa 2 mm phải tăng/giữ khoảng hở, không cắt góc."""
    # Chỉ quyền thoát riêng được đi từ trong mask ra ngoài. Kiểm tra dải quét
    # của thân+1 cm trên PGM thật và khoảng hở không giảm bảo vệ toàn đoạn;
    # validate() vẫn buộc cuối đoạn trở về vùng hợp lệ của tuyến thường.
    if (not padding_escape_eligible(traffic, origin)
            or max(math.dist(origin, a), math.dist(origin, b)) > padding_escape_MAX_TRAVEL+1e-9
            or not traffic.occupancy.segment_clear(
                a, b, traffic.navigation_robot_radius+BODY_MARGIN)):
        return False
    previous = padding_escape_clearance(traffic, a)
    # Robot_2 đã bị chặn quay chỉ vì pose đổi vài micromét so với origin.
    # Bù nhiễu đúng một lần so với mốc cố định; kiểm thân ở trên vẫn bắt buộc.
    if previous+POSE_TOLERANCE < padding_escape_clearance(traffic, origin):
        return False
    count = max(1, math.ceil(math.dist(a, b)/.002))
    for i in range(1, count+1):
        p = (a[0]+(b[0]-a[0])*i/count, a[1]+(b[1]-a[1])*i/count)
        gap = padding_escape_clearance(traffic, p)
        if gap+GEOMETRY_EPSILON < previous:
            return False
        # Giữ mốc tốt nhất: không cho phép nhiều bước giảm nhỏ cộng dồn.
        previous = max(previous, gap)
    return True

def padding_escape_validate(traffic, points, origin):
    """Quyền thoát riêng chỉ chứa một đoạn ngắn; cuối đoạn phải về vùng chuẩn."""
    from warehouse_udp_bridge.factory.traffic.validation import TrafficError
    if (len(points) != 2 or math.dist(points[0], origin) > .01
            or not padding_escape_segment_clear(traffic, points[0], points[1], origin)
            or padding_escape_clearance(traffic, points[1]) < traffic.navigation_radius+.01
            or not traffic.navigation_segment_clear(points[1], points[1])):
        raise TrafficError('padding_escape_unavailable')

def padding_escape_find_route(coordinator, identity, now):
    """Tìm đoạn tiến/lùi ít phải quay, vẫn kiểm tra quyền và thân robot khác."""
    from warehouse_udp_bridge.factory.traffic.validation import Route
    traffic = coordinator.map
    start = coordinator.robots[identity].pose
    if not padding_escape_eligible(traffic, start):
        return None
    yaw = coordinator._spatial_yaws.get(identity, 0.)
    options = []
    for i in range(32):
        angle = i*2*math.pi/32
        end = (start[0]+.10*math.cos(angle), start[1]+.10*math.sin(angle))
        try:
            padding_escape_validate(traffic, (start, end), start)
        except ValueError:
            continue
        if coordinator._spatial_blockers(identity, (start, end), now):
            continue
        delta = abs(math.atan2(math.sin(angle-yaw), math.cos(angle-yaw)))
        turn = min(delta, math.pi-delta)
        options.append((turn, -padding_escape_clearance(traffic, end), end))
    if not options:
        return None
    end = min(options)[2]
    resources = traffic._resources((start, end), traffic.robot_radius+traffic.reservation_margin)
    return Route((start, end), resources, math.dist(start, end), escape_start=start)

def padding_escape_motion(traffic, pose, target):
    """Quay trước, tiến/lùi sau; không giả định robot quay tức thời khi đang tiến."""
    angle = math.atan2(target[1]-pose[1], target[0]-pose[0])
    delta = math.atan2(math.sin(angle-pose[2]), math.cos(angle-pose[2]))
    sign = 1.
    if abs(delta) > math.pi/2:
        sign = -1.
        delta = math.atan2(math.sin(delta-math.pi), math.cos(delta-math.pi))
    if abs(delta) > .03:
        return 0., max(-padding_escape_MAX_ANGULAR, min(padding_escape_MAX_ANGULAR, delta))
    return sign*padding_escape_MAX_SPEED, 0.

def _distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])

def _projection(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    square = dx * dx + dy * dy
    fraction = 0 if square < 1e-16 else max(0, min(1, (
        (point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / square))
    projected = (start[0] + fraction * dx, start[1] + fraction * dy)
    return _distance(point, projected)

@lru_cache(maxsize=32)
def _nav2_circle_inscribed_radius(radius, padding):
    """Tính bán kính nội tiếp của footprint tròn 16 đỉnh sau padding của Nav2."""
    # Nav2 Humble tạo 16 đỉnh rồi cộng padding theo từng tọa độ x/y.
    # Bán kính nội tiếp là khoảng cách tới cạnh, không phải radius+padding.
    # Xem nav2_costmap_2d/src/footprint.cpp; padding của Nav2 lưu dạng float.
    padding = struct.unpack('f', struct.pack('f', padding))[0]
    points = []
    for i in range(16):
        angle = i * (2 * math.pi / 16)
        x, y = radius * math.cos(angle), radius * math.sin(angle)
        points.append((x + (padding if x > 0 else -padding if x < 0 else 0.),
                       y + (padding if y > 0 else -padding if y < 0 else 0.)))
    return min(_projection((0., 0.), a, b)
               for a, b in zip(points, points[1:] + points[:1]))

def _segments_distance(a, b, c, d):
    # Hai đoạn cắt nhau có khoảng cách bằng 0; chỉ đo tới đầu mút sẽ bỏ sót ngã tư.
    ux, uy = b[0] - a[0], b[1] - a[1]
    vx, vy = d[0] - c[0], d[1] - c[1]
    cross = ux * vy - uy * vx
    if abs(cross) > 1e-12:
        wx, wy = c[0] - a[0], c[1] - a[1]
        first = (wx * vy - wy * vx) / cross
        second = (wx * uy - wy * ux) / cross
        if 0 <= first <= 1 and 0 <= second <= 1:
            return 0.0
    return min(_projection(a, c, d), _projection(b, c, d),
               _projection(c, a, b), _projection(d, a, b))

def _pairs(points):
    return tuple(zip(points, points[1:])) or ((points[0], points[0]),)

def _bounds(points, margin=0.0):
    # Hộp bao song song trục dùng để loại nhanh các đối tượng chắc chắn xa.
    # Hộp chỉ lọc sơ bộ; các đối tượng còn lại vẫn qua phép kiểm tra chính xác.
    xs, ys = zip(*points)
    return min(xs) - margin, min(ys) - margin, max(xs) + margin, max(ys) + margin

def _bounds_overlap(first, second):
    return not (first[2] < second[0] or first[0] > second[2] or
                first[3] < second[1] or first[1] > second[3])

def paths_conflict(first, second, separation):
    """Kiểm tra hai dải quét hình tròn, kể cả đoạn đứng yên."""
    if not first or not second:
        return False
    limit = separation + 1e-9
    # Chừa sai số số thực chỉ ở bước loại sơ bộ; ngưỡng exact bên dưới
    # vẫn bằng giá trị cũ, tránh bỏ nhầm trường hợp chạm biên ở một ulp.
    broad_limit = limit + 1e-12
    if not _bounds_overlap(_bounds(first, broad_limit), _bounds(second)):
        return False
    first_pairs = [(a, b, _bounds((a, b))) for a, b in _pairs(first)]
    second_pairs = [(c, d, _bounds((c, d))) for c, d in _pairs(second)]
    for a, b, first_box in first_pairs:
        for c, d, second_box in second_pairs:
            # Khoảng cách giữa hai hộp là cận dưới của khoảng cách hai đoạn.
            # Chỉ bỏ cặp khi cận dưới đã lớn hơn ngưỡng, kể cả epsilon cũ.
            dx = max(first_box[0] - second_box[2], second_box[0] - first_box[2], 0)
            if dx > broad_limit:
                continue
            dy = max(first_box[1] - second_box[3], second_box[1] - first_box[3], 0)
            if dx * dx + dy * dy > broad_limit * broad_limit:
                continue
            if _segments_distance(a, b, c, d) <= limit:
                return True
    return False

def reservation_polyline(points, tolerance=.003):
    """Giảm số cạnh tính quyền, giữ đường gốc trong sai số tối đa 3 mm."""
    from warehouse_udp_bridge.factory.traffic.validation import _point
    from warehouse_udp_bridge.factory.traffic.validation import _point_segment_distance
    rows = tuple(_point(point) for point in points)
    if not rows or len(rows) > 4096:
        raise TrafficError('native_path_point_count_invalid')
    keep = {0, len(rows)-1}
    pending = [(0, len(rows)-1)]
    while pending:
        first, last = pending.pop()
        if last-first < 2:
            continue
        distance, index = max(
            (_point_segment_distance(rows[i], rows[first], rows[last]), i)
            for i in range(first+1, last))
        if distance > tolerance:
            keep.add(index)
            pending.extend(((first, index), (index, last)))
    return tuple(rows[index] for index in sorted(keep))

# 3. Liên kết nội bộ sau định nghĩa để tránh vòng import.
from warehouse_udp_bridge.factory.traffic.validation import OccupancyGrid
from warehouse_udp_bridge.factory.traffic.validation import TrafficError
from warehouse_udp_bridge.factory.traffic.validation import _point
from warehouse_udp_bridge.factory.traffic.validation import _segment_rect
