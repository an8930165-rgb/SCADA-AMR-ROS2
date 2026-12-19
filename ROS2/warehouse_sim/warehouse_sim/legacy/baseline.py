"""Nhánh tương thích được tách khỏi luồng factory; giữ để phục hồi và đối chiếu hành vi cũ."""
# CÁCH ĐỌC: xem vai trò file ở trên, sau đó lần lượt đọc các khối bên dưới.
# Các hàm/lớp giữ nguyên thuật toán; chỉ đổi vị trí, gom chức năng và diễn giải.
# Đơn vị: tọa độ mét, góc ROS radian; UTC là giờ thực, /clock là giờ mô phỏng.

# 1. Thư viện nền dùng trong file này.
from pathlib import Path
from pathlib import PurePosixPath
import hashlib
import json
import os
import re


# ────────────────────────────────────────────────────────────────────────
# 2. Khối baseline: Read-only integrity checks for the accepted single-robot source snapshot.
# ────────────────────────────────────────────────────────────────────────
# Manifest là JSON liệt kê các tệp; không chấp nhận khóa trùng làm mất một bản ghi.
def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('Duplicate JSON key: ' + key)
        result[key] = value
    return result

# JSON tiêu chuẩn không có NaN/Infinity; chặn để manifest không chứa số không hợp lệ.
def _invalid_constant(value):
    raise ValueError('Nonfinite JSON constant: ' + value)

# Chỉ nhận đường dẫn tương đối an toàn để phép kiểm tra không đi ra khỏi thư mục dự kiến.
def _relative_path(value, label):
    if not isinstance(value, str) or not value or '\\' in value:
        raise ValueError(label + ' must be a nonempty POSIX relative path')
    path = PurePosixPath(value)
    if path.is_absolute() or any(part in ('.', '..') for part in value.split('/')):
        raise ValueError(label + ' must not be absolute or traverse directories')
    if any(not part for part in value.split('/')):
        raise ValueError(label + ' contains an empty path component')
    return path

# Kiểm tra cấu trúc danh sách tệp, thư mục gốc và hash trước khi đọc nội dung snapshot.
def _read_manifest(path):
    manifest = json.loads(path.read_text(encoding='utf-8'),
                          object_pairs_hook=_unique_object,
                          parse_constant=_invalid_constant)
    if not isinstance(manifest, dict) or type(manifest.get('schema_version')) is not int:
        raise ValueError('Baseline must be an object with integer schema_version')
    if manifest['schema_version'] != 1:
        raise ValueError('Unsupported baseline schema_version')
    roots, files = manifest.get('roots'), manifest.get('files')
    if not isinstance(roots, dict) or not roots:
        raise ValueError('Baseline roots must be a nonempty object')
    if not isinstance(files, list) or not files or len(files) > 10000:
        raise ValueError('Baseline files must contain 1..10000 records')
    for name, value in roots.items():
        if not re.fullmatch(r'[a-z][a-z0-9_]*', name):
            raise ValueError('Invalid baseline root name: ' + name)
        if not isinstance(value, dict) or not isinstance(value.get('path'), str):
            raise ValueError('Baseline root needs a source path: ' + name)
        if not Path(value['path']).is_absolute():
            raise ValueError('Baseline source roots must be absolute: ' + name)
    # Một nguồn/một bản lưu chỉ được khai báo một lần, tránh kết quả đếm hoặc so sánh mơ hồ.
    seen_sources, seen_snapshots = set(), set()
    for record in files:
        if not isinstance(record, dict) or record.get('root') not in roots:
            raise ValueError('Invalid or unknown file root')
        relative = _relative_path(record.get('path'), 'File path')
        snapshot = _relative_path(record.get('snapshot'), 'Snapshot path')
        source_key = record['root'], str(relative)
        if source_key in seen_sources or str(snapshot) in seen_snapshots:
            raise ValueError('Duplicate source or snapshot file record')
        seen_sources.add(source_key)
        seen_snapshots.add(str(snapshot))
        if (not isinstance(record.get('sha256'), str) or
                not re.fullmatch(r'[0-9a-f]{64}', record['sha256'])):
            raise ValueError('File sha256 must contain 64 lowercase hex characters')
        if type(record.get('size')) is not int or record['size'] < 0:
            raise ValueError('File size must be a nonnegative integer')
        if type(record.get('compare_source', True)) is not bool:
            raise ValueError('compare_source must be a boolean')
    # same_content_groups ghi các tệp được kỳ vọng giống hệt nhau, ví dụ bản map ở hai chỗ.
    groups = manifest.get('same_content_groups', [])
    if not isinstance(groups, list):
        raise ValueError('same_content_groups must be a list')
    source_keys = {root + '/' + relative for root, relative in seen_sources}
    for group in groups:
        if (not isinstance(group, list) or len(group) < 2 or
                len(set(key for key in group if isinstance(key, str))) != len(group) or
                any(not isinstance(key, str) or key not in source_keys for key in group)):
            raise ValueError('Invalid same_content_groups reference')
    directory = manifest.get('baseline_dir')
    if not isinstance(directory, str) or not directory or Path(directory).is_absolute():
        raise ValueError('baseline_dir must be relative to the manifest')
    # Colcon symlink-install can place physical files outside the share directory.
    # Check lexical containment; hashes still verify the content of every symlink.
    package_root = path.parent.parent
    snapshot_root = Path(os.path.abspath(path.parent / directory))
    if not snapshot_root.is_relative_to(package_root):
        raise ValueError('baseline_dir must stay inside the package directory')
    return manifest, snapshot_root

# SHA-256 tạo dấu vân tay nội dung; thêm comment cũng đổi hash dù chương trình chạy như cũ.
def _verify_file(path, record):
    try:
        data = path.read_bytes()
    except OSError as error:
        return 'cannot read {}: {}'.format(path, error.strerror or str(error))
    if len(data) != record['size']:
        return 'size changed: {}'.format(path)
    if hashlib.sha256(data).hexdigest() != record['sha256']:
        return 'SHA-256 changed: {}'.format(path)
    return None

# Luôn kiểm tra snapshot bất biến; check_sources quyết định có so tệp đang làm việc hay không.
# root_overrides chỉ đổi nơi tìm nguồn khi chuyển máy, không đổi hash đã chốt.
def check_baseline(manifest_path, root_overrides=None, check_sources=True):
    """Verify frozen copies and selected current sources without modifying either."""
    # Source-root overrides support relocation to another workstation. Packaging
    # metadata edited during preparation stays frozen with compare_source=False.
    # Every archived file still needs to match its hash.
    result = dict(ok=False, errors=[], warnings=[], checked_files=0,
                  verified_snapshots=0, verified_sources=0, ignored_sources=[],
                  source_comparison=check_sources)
    path = Path(os.path.abspath(Path(manifest_path).expanduser()))
    try:
        manifest, snapshot_root = _read_manifest(path)
        overrides = {} if root_overrides is None else dict(root_overrides)
        unknown = set(overrides) - set(manifest['roots'])
        if unknown:
            raise ValueError('Unknown baseline source roots: ' + ', '.join(sorted(unknown)))
        roots = {name: Path(overrides.get(name, value['path'])).expanduser().absolute()
                 for name, value in manifest['roots'].items()}
    except (OSError, ValueError, TypeError) as error:
        result['errors'].append('Baseline manifest: ' + str(error))
        return result
    result['manifest'] = str(path)
    result['baseline_dir'] = str(snapshot_root)
    result['saved_on'] = manifest.get('saved_on')
    result['roots'] = {name: str(root) for name, root in roots.items()}
    records = {}
    # Kiểm lần lượt từng tệp rồi gom lỗi; không dừng ở lỗi đầu để thấy đủ khác biệt.
    for record in manifest['files']:
        result['checked_files'] += 1
        key = record['root'] + '/' + record['path']
        records[key] = record
        error = _verify_file(snapshot_root / record['snapshot'], record)
        if error:
            result['errors'].append('Snapshot ' + error)
        else:
            result['verified_snapshots'] += 1
        # compare_source=False giữ kiểm tra bản lưu nhưng cho phép nguồn tiếp tục phát triển.
        if not record.get('compare_source', True):
            result['ignored_sources'].append(key)
        elif check_sources:
            error = _verify_file(roots[record['root']] / record['path'], record)
            if error:
                result['errors'].append('Current source ' + error)
            else:
                result['verified_sources'] += 1
    for group in manifest.get('same_content_groups', []):
        if len({records[key]['sha256'] for key in group}) != 1:
            result['errors'].append('Expected identical map files differ: ' + ', '.join(group))
    # Chỉ PASS khi không còn lỗi; báo cáo có riêng số snapshot và số nguồn đã xác minh.
    result['ok'] = not result['errors']
    return result


# PHỤ THUỘC NỘI BỘ: nạp sau các định nghĩa để tránh vòng import giữa
# hình học, trạng thái và điều phối; import chỉ nạp một lần, không tạo thêm node.
