"""Import the installed SDK first, or the explicitly configured SDK source."""
import importlib
from pathlib import Path
import re
import sys


def load_sdk(sdk_root):
    try:
        sdk = importlib.import_module('person_safety_sdk')
    except ModuleNotFoundError as exc:
        # Missing internal dependencies must not be mistaken for a missing SDK.
        if exc.name != 'person_safety_sdk':
            raise
        source = Path(sdk_root) / 'person_safety_sdk'
        if not (source / 'person_safety_sdk' / '__init__.py').is_file():
            raise RuntimeError(
                '未安装 person_safety_sdk，且未找到 SDK 源码: ' + str(source)
            ) from exc
        source_path = str(source)
        sys.path.insert(0, source_path)
        try:
            importlib.invalidate_caches()
            sdk = importlib.import_module('person_safety_sdk')
        finally:
            sys.path.remove(source_path)
    version = getattr(sdk, '__version__', '')
    if not isinstance(version, str) or not re.fullmatch(r'1[.]4[.][0-9]+', version):
        raise RuntimeError(
            '需要支持双向仲裁的 person_safety_sdk 1.4.x，实际版本为 ' + repr(version)
        )
    if not callable(getattr(sdk, 'PersonSafety', None)):
        raise RuntimeError('SDK 缺少 PersonSafety 接口')
    return sdk
