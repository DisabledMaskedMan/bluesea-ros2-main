"""SDK discovery tests never import or control the board SDK."""
from pathlib import Path
import sys
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from person_detect.sdk_loader import load_sdk


class LoaderTests(unittest.TestCase):
    def sdk(self, version='1.4.0'):
        return SimpleNamespace(__version__=version, PersonSafety=lambda root: None)

    def test_installed_sdk_has_priority(self):
        sdk = self.sdk('1.4.3')
        with patch('person_detect.sdk_loader.importlib.import_module', return_value=sdk) as importer:
            self.assertIs(load_sdk('/does/not/exist'), sdk)
        importer.assert_called_once_with('person_safety_sdk')

    def test_source_fallback_only_if_sdk_module_missing(self):
        with tempfile.TemporaryDirectory() as root:
            source = Path(root) / 'person_safety_sdk'
            package = source / 'person_safety_sdk'
            package.mkdir(parents=True)
            (package / '__init__.py').touch()
            sdk = self.sdk()
            paths_before = list(sys.path)
            calls = []

            def importer(name):
                calls.append(name)
                if len(calls) == 1:
                    raise ModuleNotFoundError(name='person_safety_sdk')
                self.assertEqual(sys.path[0], str(source))
                return sdk

            with patch('person_detect.sdk_loader.importlib.import_module', side_effect=importer):
                self.assertIs(load_sdk(root), sdk)
            self.assertEqual(sys.path, paths_before)
            self.assertEqual(len(calls), 2)

    def test_missing_source_has_clear_error(self):
        with patch('person_detect.sdk_loader.importlib.import_module',
                   side_effect=ModuleNotFoundError(name='person_safety_sdk')):
            with self.assertRaisesRegex(RuntimeError, 'SDK 源码'):
                load_sdk('/does/not/exist')

    def test_internal_dependency_error_is_not_hidden(self):
        error = ModuleNotFoundError(name='internal_dependency')
        with patch('person_detect.sdk_loader.importlib.import_module', side_effect=error) as importer:
            with self.assertRaises(ModuleNotFoundError) as raised:
                load_sdk('/does/not/exist')
        self.assertIs(raised.exception, error)
        self.assertEqual(importer.call_count, 1)

    def test_incompatible_installed_sdk_does_not_fall_back(self):
        for version in ('1.1.0', '1.2.0', '1.3.3', '1.4', '1.4.0rc1', '', None):
            with self.subTest(version=version):
                with patch('person_detect.sdk_loader.importlib.import_module',
                           return_value=self.sdk(version)) as importer:
                    with self.assertRaisesRegex(RuntimeError, '1.4.x'):
                        load_sdk('/does/not/exist')
                    self.assertEqual(importer.call_count, 1)

    def test_missing_interface_rejected(self):
        with patch('person_detect.sdk_loader.importlib.import_module',
                   return_value=SimpleNamespace(__version__='1.4.0')):
            with self.assertRaisesRegex(RuntimeError, 'PersonSafety'):
                load_sdk('/does/not/exist')

    def test_real_import_from_source_without_sdk_or_ros(self):
        # Exercise Python import semantics in a separate interpreter so the
        # synthetic module never contaminates subsequent tests.
        with tempfile.TemporaryDirectory() as root:
            source = Path(root) / 'person_safety_sdk'
            package = source / 'person_safety_sdk'
            package.mkdir(parents=True)
            (package / '__init__.py').write_text(
                '__version__ = "1.4.7"' + chr(10) +
                'class PersonSafety: pass' + chr(10), encoding='utf-8'
            )
            code = (
                'import sys; sys.path.insert(0, sys.argv[1]); '
                'from person_detect.sdk_loader import load_sdk; '
                'sdk = load_sdk(sys.argv[2]); '
                'assert sdk.__version__ == "1.4.7"; '
                'assert sdk.__file__.startswith(sys.argv[2]); '
                'assert str(__import__("pathlib").Path(sys.argv[2]) / '
                '"person_safety_sdk") not in sys.path'
            )
            result = subprocess.run(
                [sys.executable, '-I', '-B', '-c', code,
                 str(Path(__file__).resolve().parents[1]), root],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                universal_newlines=True, timeout=10
            )
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_source_import_failure_cleans_search_path(self):
        with tempfile.TemporaryDirectory() as root:
            package = Path(root) / 'person_safety_sdk' / 'person_safety_sdk'
            package.mkdir(parents=True)
            (package / '__init__.py').touch()
            paths_before = list(sys.path)
            with patch('person_detect.sdk_loader.importlib.import_module',
                       side_effect=[ModuleNotFoundError(name='person_safety_sdk'),
                                    ImportError('broken source')]):
                with self.assertRaisesRegex(ImportError, 'broken source'):
                    load_sdk(root)
            self.assertEqual(sys.path, paths_before)


if __name__ == '__main__':
    unittest.main()
