"""Công cụ chuẩn bị world/map/vùng hoạt động; chạy khi sửa mặt bằng, không chạy mỗi nhịp điều hướng."""
# CÁCH ĐỌC: xem vai trò file ở trên, sau đó lần lượt đọc các khối bên dưới.
# Các hàm/lớp giữ nguyên thuật toán; chỉ đổi vị trí, gom chức năng và diễn giải.
# Đơn vị: tọa độ mét, góc ROS radian; UTC là giờ thực, /clock là giờ mô phỏng.

# 1. Thư viện nền dùng trong file này.
import xml.etree.ElementTree as ElementTree
from pathlib import Path
import argparse
import copy
import math
import yaml


# ────────────────────────────────────────────────────────────────────────
# 2. Khối factory_layout: Sinh world, map và graph từ cùng hình học nhà máy đã được duyệt.
# ────────────────────────────────────────────────────────────────────────
COLORS = ['0.55 0.72 0.40 1', '0.78 0.48 0.48 1', '0.35 0.64 0.82 1',
          '0.83 0.72 0.32 1', '0.35 0.68 0.75 1', '0.40 0.74 0.53 1',
          '0.83 0.58 0.34 1', '0.65 0.45 0.78 1']

def _box(parent, name, pose, size, color, collision=False):
    """Một hộp SDF; hình sàn và chữ chỉ có visual để laser không thấy vạch sơn."""
    if collision:
        shape = ElementTree.SubElement(parent, 'collision', name=name+'_collision')
        ElementTree.SubElement(shape, 'pose').text = ' '.join(map(str, pose))
        ElementTree.SubElement(ElementTree.SubElement(shape, 'geometry'), 'box')
        ElementTree.SubElement(shape.find('geometry/box'), 'size').text = ' '.join(map(str, size))
    shape = ElementTree.SubElement(parent, 'visual', name=name)
    ElementTree.SubElement(shape, 'pose').text = ' '.join(map(str, pose))
    ElementTree.SubElement(ElementTree.SubElement(shape, 'geometry'), 'box')
    ElementTree.SubElement(shape.find('geometry/box'), 'size').text = ' '.join(map(str, size))
    material = ElementTree.SubElement(shape, 'material')
    for field in ('ambient', 'diffuse'):
        ElementTree.SubElement(material, field).text = color

def _model(world, name):
    model = ElementTree.SubElement(world, 'model', name=name)
    ElementTree.SubElement(model, 'static').text = 'true'
    return ElementTree.SubElement(model, 'link', name='link')

# Chữ nét đơn bằng hộp mỏng: không cần tải font/mesh/texture bên ngoài Gazebo.
GLYPHS = {
    '0': ['abcdef'], '1': ['bc'], '2': ['abged'], '3': ['abgcd'],
    '4': ['fgbc'], '5': ['afgcd'], '6': ['afgecd'], '7': ['abc'],
    '8': ['abcdefg'], '9': ['abfgcd'],
    'I': ['ad', 'mid'], 'N': ['efbc', 'diag'], 'O': ['abcdef'],
    'U': ['efbcd'], 'T': ['a', 'mid'], 'Q': ['abcdef', 'tail'],
    'S': ['afgcd'],
}

def _label(link, text, x, y, height=.32, color='0.08 0.10 0.15 1', z=.012):
    """Vẽ mã ST/IN/OUT/Q/S trên mặt sàn, đọc từ góc nhìn trên xuống."""
    segments = {'a': (0, 1, .5, 1), 'b': (.5, 1, .5, .5),
                'c': (.5, .5, .5, 0), 'd': (0, 0, .5, 0),
                'e': (0, 0, 0, .5), 'f': (0, .5, 0, 1),
                'g': (0, .5, .5, .5), 'mid': (.25, 0, .25, 1),
                'diag': (0, 1, .5, 0), 'tail': (.3, .2, .65, -.15)}
    start = x - (len(text)*.72-.22)*height/2
    index = 0
    for char in text:
        for group in GLYPHS[char]:
            keys = [group] if group in ('mid', 'diag', 'tail') else list(group)
            for key in keys:
                ax, ay, bx, by = segments[key]
                _box(link, 'stroke_'+str(index),
                     [start+(ax+bx)*height/2, y+(ay+by-1)*height/2, z,
                      0, 0, math.atan2(by-ay, bx-ax)],
                     [math.hypot(bx-ax, by-ay)*height, .025, .004], color)
                index += 1
        start += .72*height

def make_world(spec):
    """Vùng máy có bệ kín cao 0,45 m: vật cản Gazebo trùng hình chiếu map."""
    sdf = ElementTree.Element('sdf', version='1.6')
    world = ElementTree.SubElement(sdf, 'world', name='factory_multistage')
    for uri in ('model://ground_plane', 'model://sun'):
        ElementTree.SubElement(ElementTree.SubElement(world, 'include'), 'uri').text = uri
    physics = ElementTree.SubElement(world, 'physics', name='factory_physics', type='ode')
    for key, value in (('max_step_size', '.001'), ('real_time_update_rate', '1000')):
        ElementTree.SubElement(physics, key).text = value
    scene = ElementTree.SubElement(world, 'scene')
    ElementTree.SubElement(scene, 'ambient').text = '.65 .65 .65 1'
    ElementTree.SubElement(scene, 'shadows').text = 'false'
    gui = ElementTree.SubElement(world, 'gui')
    camera = ElementTree.SubElement(gui, 'camera', name='factory_overview')
    ElementTree.SubElement(camera, 'pose').text = '0 -17 24 0 0.96 1.57079632679'
    ElementTree.SubElement(camera, 'view_controller').text = 'orbit'
    floor = _model(world, 'floor_markings')
    _box(floor, 'floor', [0, 0, -.012, 0, 0, 0], [24, 16, .02], '.88 .89 .87 1')
    for road in spec['roads']+spec['connectors']+spec.get('charging_access', []):
        x, y, w, h = road['rect']
        _box(floor, road['id'], [x+w/2, y+h/2, .001, 0, 0, 0],
             [w, h, .002], '.35 .78 .43 1' if road in spec.get('charging_access', [])
             else '.66 .70 .73 1')
    for obstacle in obstacle_rects(spec):
        name = obstacle['id']
        x, y, w, h = obstacle['rect']
        height = (spec['world']['wall_height'] if name.startswith('wall') else
                  spec['world']['cell_fence_height'] if name.startswith('fenced') else .45)
        color = '.45 .48 .51 1'
        if name.startswith('fenced'):
            color = COLORS[int(name[-2:])-1]
        if name.startswith('buffer'):
            color = '.80 .64 .21 1'
        link = _model(world, name)
        _box(link, 'body', [x+w/2, y+h/2, height/2, 0, 0, 0],
             [w, h, height], color, collision=True)
    for i, cell in enumerate(spec['cells']):
        x, y, w, h = cell['area']
        link = _model(world, cell['id']+'_machines')
        # Hai máy/bàn đơn giản, đặt hoàn toàn trên bệ đã được đánh dấu vật cản.
        for j, dx in enumerate((.9, 2.5)):
            if i == 0:  # Giá nguyên liệu nhiều tầng.
                for k in range(3):
                    _box(link, f'rack_{j}_{k}', [x+dx, y+1.4, .65+k*.35, 0, 0, 0],
                         [1.15, 1.25, .12], '.40 .46 .50 1')
            else:
                _box(link, f'machine_{j}', [x+dx, y+1.4, 1.0, 0, 0, 0],
                     [1.15, 1.25, 1.1], '.76 .79 .82 1')
                _box(link, f'window_{j}', [x+dx, y+.765, 1.15, 0, 0, 0],
                     [.70, .025, .50], '.12 .22 .29 1')
                _box(link, f'panel_{j}', [x+dx+.42, y+.74, .92, 0, 0, 0],
                     [.15, .045, .22], '.18 .56 .30 1')
        _label(link, cell['id'], x+w/2, y+.28, .48, z=.46)
        bx, by, bw, bh = cell['service_bay']
        _box(floor, cell['id']+'_bay', [bx+bw/2, by+bh/2, .003, 0, 0, 0],
             [bw, bh, .002], '.81 .84 .79 1')
        for kind, port in cell['ports'].items():
            px, py, _ = port['pose']
            pad = _model(world, port['id']+'_marker')
            _box(pad, 'pad', [px, py, .006, 0, 0, 0], [.8, .6, .004],
                 '.95 .80 .16 1' if kind == 'IN' else '.35 .75 .92 1')
            _label(pad, port['id'].replace('_', ''), px, py, .26)
        q = cell['waiting']
        qx, qy, _ = q['pose']
        pad = _model(world, q['id']+'_marker')
        _box(pad, 'pad', [qx, qy, .006, 0, 0, 0], [.65, .45, .004], '.83 .77 .94 1')
        _label(pad, q['id'], qx, qy, .25)
    for charge in spec['chargers']:
        x, y, _ = charge['pose']
        link = _model(world, charge['id']+'_marker')
        _box(link, 'pad', [x, y, .006, 0, 0, 0], [*charge['pad_size'], .004], '.35 .78 .43 1')
        _label(link, charge['id'], x, y, .35)
    ElementTree.indent(sdf, space='  ')
    return ElementTree.tostring(sdf, encoding='unicode', xml_declaration=True)+'\n'

def map_bytes(spec):
    """Raster bảo thủ: ô cắt vật cản là occupied; bên ngoài kho là unknown."""
    grid = spec['proposed_map']
    width, height = grid['pixels']
    ox, oy, _ = grid['origin']
    resolution = grid['resolution']
    x0, y0, x1, y1 = spec['world']['bounds']
    obstacles = [row['rect'] for row in obstacle_rects(spec)]
    pixels = bytearray()
    for row in range(height):
        bottom = oy+(height-row-1)*resolution
        top = bottom+resolution
        for col in range(width):
            left, right = ox+col*resolution, ox+(col+1)*resolution
            blocked = any(left < x+w-1e-9 and right > x+1e-9 and
                          bottom < y+h-1e-9 and top > y+1e-9
                          for x, y, w, h in obstacles)
            inside = left >= x0-1e-9 and right <= x1+1e-9 and bottom >= y0-1e-9 and top <= y1+1e-9
            pixels.append(0 if blocked else 254 if inside else 205)
    return f'P5\n# factory_multistage: same geometry as SDF\n{width} {height}\n255\n'.encode(
    )+pixels

def operating_area_bytes(spec):
    """Lớp cấm phần sàn xám; không biến ranh giới phần mềm thành tường vật lý."""
    grid = spec['proposed_map']
    width, height = grid['pixels']
    ox, oy, _ = grid['origin']
    resolution = grid['resolution']
    rectangles = operating_rects(spec)
    pixels = bytearray()
    for row in range(height):
        bottom = oy+(height-row-1)*resolution
        top = bottom+resolution
        for col in range(width):
            left, right = ox+col*resolution, ox+(col+1)*resolution
            # Mỗi ô phải nằm trọn trong vùng cho phép. Hình học sàn căn theo
            # lưới 5 cm; các vùng tiếp giáp không để lại khe cấm giả.
            allowed = any(left >= x-1e-9 and right <= x+w+1e-9 and
                          bottom >= y-1e-9 and top <= y+h+1e-9
                          for x, y, w, h in rectangles)
            pixels.append(254 if allowed else 0)
    header = f'P5\n# allowed operating floor; black is software keepout\n{width} {height}\n255\n'
    return header.encode()+pixels

def traffic_config(spec, template):
    """Graph dự phòng nối đường chính và dock; Nav2 vẫn tự lập đường thực."""
    data = copy.deepcopy(template)
    data['map'] = '../maps/factory_map.yaml'
    data['operating_area_map'] = '../maps/operating_area.yaml'
    # Chỉ cập nhật đường dẫn/hình học. Sinh lại mặt bằng không được ghi đè
    # các ngưỡng an toàn hay bật lại chính sách cũ mà người vận hành đã tắt.
    data.setdefault('dock_navigation', {}).update(
        geometry='layout.yaml',
        waypoint_behavior_tree='../behavior_trees/waypoint.xml')
    waypoints, edges = {}, []
    xs = sorted(set([-10.9, 10.9, *spec['circulation']['connectors_x'], -1.5, 1.5,
                     *[p['pose'][0] for c in spec['cells'] for p in c['ports'].values()],
                     *[c['waiting']['pose'][0] for c in spec['cells']],
                     *[p['pose'][0] for p in spec['chargers']]]))
    for row, y in [('upper', 1.), ('lower', -5.8)]:
        for i, x in enumerate(xs):
            waypoints[f'{row}_{i}'] = [x, y]
            if i:
                edges.append([f'{row}_{i-1}', f'{row}_{i}'])
    for x in [-10.9, 10.9, *spec['circulation']['connectors_x']]:
        i = xs.index(x)
        edges.append([f'upper_{i}', f'lower_{i}'])
    for name, pose in points(spec).items():
        x, y, _ = pose
        waypoints[name] = [x, y]
        road = 'upper' if y > 0 else 'lower'
        edges.append([name, f'{road}_{xs.index(x)}'])
    data['waypoints'], data['edges'] = waypoints, edges
    # Cell chỉ là ô tổng hợp trạng thái hiển thị; không khóa độc quyền cả ô.
    # 96 ô trong giới hạn 128 của UDP, quyền đi vẫn theo footprint/dải quét.
    data['zones'] = [dict(id=f'cell_{i:02}_{j:02}',
                          rect=[-12+2*i, -8+2*j, -10+2*i, -6+2*j])
                     for j in range(8) for i in range(12)]
    return data

def generate(root):
    """Chạy lại sau khi duyệt thay đổi tọa độ rồi build package để cài tài nguyên."""
    root = Path(root)
    spec = yaml.safe_load((root/'factory/config/layout.yaml').read_text())
    (root/'factory/worlds/factory.world').write_text(make_world(spec))
    (root/'factory/maps/factory_map.pgm').write_bytes(map_bytes(spec))
    meta = dict(image='factory_map.pgm', mode='trinary',
                resolution=spec['proposed_map']['resolution'],
                origin=spec['proposed_map']['origin'], negate=0,
                occupied_thresh=.65, free_thresh=.196)
    (root/'factory/maps/factory_map.yaml').write_text(yaml.safe_dump(meta, sort_keys=False))
    (root/'factory/maps/operating_area.pgm').write_bytes(operating_area_bytes(spec))
    area_meta = dict(meta, image='operating_area.pgm')
    (root/'factory/maps/operating_area.yaml').write_text(
        yaml.safe_dump(area_meta, sort_keys=False))
    robots = yaml.safe_load((root/'factory/config/robots.yaml').read_text())
    robots['fleet'].update(
        world='factory/worlds/factory.world',
        map='factory/maps/factory_map.yaml')
    catalog = {robot['id']: robot for robot in robots['robots']}
    # Mẫu Burger dùng chung; ID/namespace/entity của xe thêm được sinh riêng.
    robots['robots'] = []
    for pad in spec['chargers']:
        robot = copy.deepcopy(catalog.get(pad['robot'], next(iter(catalog.values()))))
        robot.update(id=pad['robot'], namespace=pad['robot'], gazebo_entity=pad['robot']+'_burger')
        robots['robots'].append(robot)
    robots['fleet']['localization'].update(
        source='ground_truth', publish_rate=30., map_from_world=dict(x=0., y=0., yaw=0.))
    for index, (robot, pad) in enumerate(zip(robots['robots'], spec['chargers'])):
        robot['enabled'] = index < spec['robot'].get('default_count', 3)
        x, y, yaw = pad['pose']
        robot['spawn'] = dict(x=x, y=y, yaw=math.radians(yaw))
    (root/'factory/config/robots.yaml').write_text(
        '# Sinh từ factory_stations.yaml; yaw của ROS dùng radian.\n'
        '# Catalog có 5 xe; enabled là mặc định, robot_count:=3/4/5 chọn số xe cho từng phiên.\n'
        '# Truyền cùng robot_count cho sim/nav/rviz/monitor; không ghi ngược lựa chọn vào YAML.\n'
        + yaml.safe_dump(robots, sort_keys=False))
    template_path = root/'factory/config/traffic.yaml'
    if not template_path.exists():
        template_path = root/'legacy/resources/config/traffic_regular.yaml'
    template = yaml.safe_load(template_path.read_text())
    (root/'factory/config/traffic.yaml').write_text(
        '# Cấu hình nhà máy: cell hiển thị, cấp quyền theo hình học.\n' +
        yaml.safe_dump(traffic_config(spec, template), sort_keys=False))

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[3])
    generate(parser.parse_args().root)


# PHỤ THUỘC NỘI BỘ: nạp sau các định nghĩa để tránh vòng import giữa
# hình học, trạng thái và điều phối; import chỉ nạp một lần, không tạo thêm node.
from warehouse_sim.factory.configuration.geometry import obstacle_rects
from warehouse_sim.factory.configuration.geometry import operating_rects
from warehouse_sim.factory.configuration.geometry import points
