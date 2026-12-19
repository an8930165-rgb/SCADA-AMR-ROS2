"""Hình học factory dùng chung: lấy tọa độ trạm và vùng được phép đi từ cùng cấu hình để tránh lệch các màn hình."""

# CÁCH ĐỌC CHO NGƯỜI MỚI
# 1. Đọc lớp/hàm chính để biết đầu vào và trạng thái được lưu.
# 2. Đọc các callback/tick để theo dõi dữ liệu và quyết định.
# 3. Đọc nhánh chờ/lỗi cuối cùng; tọa độ dùng mét, góc ROS dùng radian.

# 1. Phụ thuộc và kiểu dữ liệu.
from pathlib import Path
import copy
import yaml

# 2. Luồng xử lý và các khối chức năng.
def points(spec):
    """Lấy đủ 16 dock + 8 điểm chờ + các điểm sạc trong cấu hình, yaw vẫn theo độ."""
    result = {}
    for cell in spec['cells']:
        for port in cell['ports'].values():
            result[port['id']] = port['pose']
        result[cell['waiting']['id']] = cell['waiting']['pose']
    result.update({pad['id']: pad['pose'] for pad in spec['chargers']})
    return result

def obstacle_rects(spec):
    """Tường nằm ngoài mép kho; các vùng máy/buffer là vật cản tĩnh thật."""
    x0, y0, x1, y1 = spec['world']['bounds']
    t = spec['world']['wall_thickness']
    walls = [dict(id='wall_south', rect=[x0-t, y0-t, x1-x0+2*t, t]),
             dict(id='wall_north', rect=[x0-t, y1, x1-x0+2*t, t]),
             dict(id='wall_west', rect=[x0-t, y0, t, y1-y0]),
             dict(id='wall_east', rect=[x1, y0, t, y1-y0])]
    return walls + copy.deepcopy(spec['static_obstacles'])

def operating_rects(spec):
    """Sàn được phép chạy: đường, vùng phục vụ trắng và lối/pad sạc xanh."""
    result = [row['rect'] for row in spec['roads']+spec['connectors'] +
              spec.get('charging_access', [])]
    result += [cell['service_bay'] for cell in spec['cells']]
    for pad in spec['chargers']:
        x, y, _ = pad['pose']
        w, h = pad['pad_size']
        result.append([x-w/2, y-h/2, w, h])
    return result

def write_navigation_area(source, destination):
    """
    Chừa thêm một ô cho sai số raster của NavFn ở các góc sàn.

    Gate kiểm đĩa robot với cả hình vuông ô cấm, còn NavFn lập đường từ
    cost của tâm ô rồi nội suy. Dùng cùng một raster không đảm bảo hai
    cách kiểm tra thống nhất, nhất là góc nối pad sạc với đường chính.
    Lớp riêng này thu vùng sàn cho planner một ô ở tám hướng (5 cm với
    map factory), không giảm kiểm tra của gate và không đổi inflation.
    """
    from warehouse_udp_bridge.factory.traffic.validation import OccupancyGrid
    source, destination = Path(source), Path(destination)
    grid = OccupancyGrid.load(source)
    pixels = bytearray(grid.width*grid.height)
    offsets = tuple((dx, dy) for dy in (-1, 0, 1) for dx in (-1, 0, 1))
    for row in range(1, grid.height-1):
        for col in range(1, grid.width-1):
            if all((col+dx, row+dy) not in grid.blocked for dx, dy in offsets):
                pixels[(grid.height-row-1)*grid.width+col] = 254
    destination.mkdir(parents=True, exist_ok=True)
    raster = destination/'navigation_operating_area.pgm'
    header = f'P5\n# Nav2 floor with one-cell raster margin\n{grid.width} {grid.height}\n255\n'
    raster.write_bytes(header.encode()+pixels)
    metadata = yaml.safe_load(source.read_text())
    metadata['image'] = raster.name
    output = destination/'navigation_operating_area.yaml'
    output.write_text(yaml.safe_dump(metadata, sort_keys=False))
    return str(output)
