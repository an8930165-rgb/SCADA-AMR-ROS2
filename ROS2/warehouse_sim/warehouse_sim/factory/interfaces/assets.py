"""Xuất tài nguyên mặt bằng cho WinForms từ dữ liệu factory để ROS và SCADA cùng tọa độ."""
# CÁCH ĐỌC: xem vai trò file ở trên, sau đó lần lượt đọc các khối bên dưới.
# Các hàm/lớp giữ nguyên thuật toán; chỉ đổi vị trí, gom chức năng và diễn giải.
# Đơn vị: tọa độ mét, góc ROS radian; UTC là giờ thực, /clock là giờ mô phỏng.

# 1. Thư viện nền dùng trong file này.
import xml.etree.ElementTree as ElementTree
from pathlib import Path
import shutil
import yaml


# ────────────────────────────────────────────────────────────────────────
# 2. Khối factory_scada_assets: Xuất lớp vector WinForms từ cùng hình học factory; giữ nguyên định danh map ROS.
# ────────────────────────────────────────────────────────────────────────
def export(root, destination):
    root, destination = Path(root), Path(destination)
    destination.mkdir(parents=True, exist_ok=True)
    spec = yaml.safe_load((root/'factory/config/layout.yaml').read_text())
    info = select(root, 'factory')[2]
    meta = yaml.safe_load((root/'factory/maps/factory_map.yaml').read_text())
    shutil.copy2(root/'factory/maps/factory_map.pgm', destination/'warehouse_map.pgm')
    # Bộ đọc YAML C# dùng origin trên một dòng; metadata số và raster vẫn giống ROS.
    (destination/'warehouse_map.yaml').write_text(
        'image: warehouse_map.pgm\nmode: trinary\nresolution: 0.05\n'
        'origin: [-13.0, -9.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    layout = ElementTree.Element('warehouseLayout', version='1', frame='map', units='m',
                        sourceWorld='factory/worlds/factory.world',
                        sourceWorldSha256=info['world_hash'],
                        mapIdentity=info['map_identity'],
                        mapWidth='520', mapHeight='360', resolution=str(meta['resolution']),
                        originX='-13', originY='-9', originYaw='0')
    ElementTree.SubElement(layout, 'provenance').text = (
        'Factory geometry, buffers and docks from factory/config/layout.yaml; '
        'hashes match ROS.')

    def box(identity, role, label, rect):
        x, y, width, height = rect
        ElementTree.SubElement(layout, 'feature', id=identity, role=role, label=label,
                      shape='box', x=str(x+width/2), y=str(y+height/2), yaw='0',
                      width=str(width), height=str(height))
    for road in spec['roads']+spec['connectors']+spec.get('charging_access', []):
        box('factory_road_'+road['id'], 'zone', '', road['rect'])
    names = {c['id'][-2:]: c['name'] for c in spec['cells']}
    for item in obstacle_rects(spec):
        name = item['id']
        role = 'wall' if name.startswith('wall') else 'machine' if name.startswith(
            'fenced') else 'buffer' if name.startswith('buffer') else 'landmark'
        label = name[-2:]+'. '+names[name[-2:]] if role == 'machine' else ''
        box(name, role, label, item['rect'])
    for cell in spec['cells']:
        for port in cell['ports'].values():
            x, y, _ = port['pose']
            box(port['id'], 'zone', port['id'], [x-.4, y-.3, .8, .6])
        q = cell['waiting']
        x, y, _ = q['pose']
        box(q['id'], 'zone', q['id'], [x-.325, y-.225, .65, .45])
    for pad in spec['chargers']:
        x, y, _ = pad['pose']
        w, h = pad['pad_size']
        box(pad['id'], 'zone', pad['id'], [x-w/2, y-h/2, w, h])
    ElementTree.indent(layout, space='  ')
    ElementTree.ElementTree(layout).write(
        destination /
        'warehouse_layout.xml',
        encoding='utf-8',
        xml_declaration=True)


# PHỤ THUỘC NỘI BỘ: nạp sau các định nghĩa để tránh vòng import giữa
# hình học, trạng thái và điều phối; import chỉ nạp một lần, không tạo thêm node.
from warehouse_sim.factory.configuration.geometry import obstacle_rects
from warehouse_sim.factory.configuration.loader import select


def main():
    """Xuất sang thư mục đích do người vận hành chọn, không sửa SCADA tự động."""
    import argparse
    from warehouse_sim.factory.configuration.robot_builder import package_root
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path)
    parser.add_argument('--root', type=Path, default=package_root())
    args = parser.parse_args()
    export(args.root, args.destination)
