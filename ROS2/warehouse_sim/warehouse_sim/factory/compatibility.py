"""Package ROS: mã mới ở factory/, tên import cũ được giữ bởi một bộ chuyển tiếp.

Người mới bắt đầu đọc factory/__init__.py. Khối tương thích dưới đây chỉ giúp
công cụ/test cũ tìm hàm sau khi đổi thư mục; nó không sao chép thuật toán,
không chạy exec và không tự tạo node/socket/timer ROS.
"""
import importlib
import importlib.abc
import importlib.util
import json
from pathlib import Path
import sys
import types


_PACKAGE = __name__.split('.')[0]
_INDEX = json.loads((Path(__file__).parent/'module_index.json').read_text())


class _OldModule(types.ModuleType):
    """Tên cũ trỏ tới đúng hàm/biến thật; không chứa một bản thuật toán khác."""

    def __getattr__(self, name):
        target = self.__dict__['_targets'].get(name)
        if target is None:
            if name.startswith('__') and name!='__file__':
                raise AttributeError(name)
            return getattr(importlib.import_module(self.__dict__['_fallback']),name)
        return getattr(importlib.import_module(target[0]), target[1])

    def __setattr__(self, name, value):
        target = self.__dict__.get('_targets', {}).get(name)
        if target is not None:
            setattr(importlib.import_module(target[0]), target[1], value)
        elif not name.startswith('__') and name not in ('_targets', '_fallback') and '_fallback' in self.__dict__:
            setattr(importlib.import_module(self.__dict__['_fallback']),name,value)
        else:
            super().__setattr__(name, value)

    def __dir__(self):
        return sorted(set(super().__dir__()) | set(self.__dict__['_targets']))

    def __delattr__(self, name):
        target = self.__dict__['_targets'].get(name)
        if target is not None:
            delattr(importlib.import_module(target[0]),target[1])
        elif not name.startswith('__'):
            delattr(importlib.import_module(self.__dict__['_fallback']),name)
        else:
            super().__delattr__(name)


class _OldImports(importlib.abc.MetaPathFinder, importlib.abc.Loader):
    """Chỉ chuyển tên module một cấp đã có trong bảng ánh xạ; module mới dùng Python bình thường."""

    package = _PACKAGE

    def find_spec(self, fullname, path=None, target=None):
        if fullname.startswith(_PACKAGE+'.') and fullname[len(_PACKAGE)+1:] in _INDEX:
            return importlib.util.spec_from_loader(fullname, self)
        return None

    def create_module(self, spec):
        module = _OldModule(spec.name)
        values=dict(_INDEX[spec.name[len(_PACKAGE)+1:]])
        module.__dict__['_fallback']=values.pop('__fallback_module__')
        module.__dict__['_targets'] = values
        module.__dict__['__doc__'] = 'Tên import tương thích; xem module_index.json để tìm file mới.'
        return module

    def exec_module(self, module):
        pass


def install_legacy_imports():
    """Chỉ hỗ trợ tên import một cấp cũ; code runtime mới dùng đường dẫn trực tiếp."""
    if not any(getattr(finder, 'package', None) == _PACKAGE for finder in sys.meta_path):
        sys.meta_path.insert(0, _OldImports())
