"""Agent 打包（zip → zlib → base64 → argv 分片）测试。"""

from __future__ import annotations

import base64
import io
import subprocess
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

import support  # noqa: F401

from vbotkit import bundle
from vbotkit.errors import Code, VbotError


class BuildBundleTests(unittest.TestCase):
    def test_deterministic(self):
        root = bundle.default_package_root()
        first = bundle.build_bundle(root)
        second = bundle.build_bundle(root)
        self.assertEqual(first, second)

    def test_contains_device_agent(self):
        names = set(zipfile.ZipFile(io.BytesIO(bundle.build_bundle(bundle.default_package_root()))).namelist())
        self.assertIn("vbotkit/device/agent.py", names)
        self.assertIn("vbotkit/device/runtime.py", names)
        self.assertIn("vbotkit/protocol.py", names)

    def test_data_excluded_by_default(self):
        names = set(
            zipfile.ZipFile(io.BytesIO(bundle.build_bundle(bundle.default_package_root()))).namelist()
        )
        self.assertFalse([name for name in names if name.startswith("data/")])

    def test_missing_modules_are_skipped(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "device").mkdir()
            (root / "__init__.py").write_text("")
            (root / "device" / "agent.py").write_text("x = 1\n")
            data = bundle.build_bundle(root, ["__init__.py", "device/agent.py", "does/not/exist.py"])
            self.assertEqual(
                sorted(zipfile.ZipFile(io.BytesIO(data)).namelist()),
                ["vbotkit/__init__.py", "vbotkit/device/agent.py"],
            )

    def test_bundle_is_importable_without_host_layer(self):
        """设备端只解出设备模块，宿主层（sdk/session/transport）缺失也要能 import。"""
        with tempfile.TemporaryDirectory() as tmp:
            archive = Path(tmp) / "bundle.zip"
            archive.write_bytes(bundle.build_bundle(bundle.default_package_root()))
            code = (
                "import sys; sys.path.insert(0, {!r}); "
                "from vbotkit.device.agent import main; import vbotkit; "
                "assert vbotkit._HOST_LAYER_AVAILABLE is False; print('ok')"
            ).format(str(archive))
            completed = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
            self.assertEqual(completed.returncode, 0, completed.stderr)
            self.assertIn("ok", completed.stdout)

    def test_requires_device_agent(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "__init__.py").write_text("")
            with self.assertRaises(VbotError) as ctx:
                bundle.build_bundle(root, ["__init__.py"])
            self.assertIs(ctx.exception.code, Code.AGENT_START_FAILED)

    def test_missing_package_root(self):
        with self.assertRaises(VbotError) as ctx:
            bundle.build_bundle(Path("/nonexistent/vbotkit-root"))
        self.assertIs(ctx.exception.code, Code.AGENT_START_FAILED)


class MinifyTests(unittest.TestCase):
    def test_minify_drops_docstrings(self):
        source = '"""mod doc"""\n\n\ndef f():\n    """fn doc"""\n    return 1\n'
        result = bundle.minify_source(source)
        self.assertNotIn("mod doc", result)
        self.assertNotIn("fn doc", result)
        self.assertIn("def f():", result)

    def test_minify_falls_back_on_syntax_error(self):
        self.assertEqual(bundle.minify_source("def broken(:"), "def broken(:")

    def test_bundle_payload_fits_single_ssh_command(self):
        payload = bundle.encode_payload(bundle.build_bundle(bundle.default_package_root()))
        self.assertLess(len(payload), 122000)


class PayloadTests(unittest.TestCase):
    def test_encode_roundtrip(self):
        raw = bundle.build_bundle(bundle.default_package_root())
        payload = bundle.encode_payload(raw)
        self.assertTrue(payload.isascii())
        decoded = base64.b64decode(payload.encode("ascii"))
        import zlib

        self.assertEqual(zlib.decompress(decoded), raw)

    def test_build_payload_fits(self):
        payload = bundle.build_payload(bundle.default_package_root())
        self.assertIsInstance(payload, str)
        self.assertTrue(payload.isascii())
        self.assertLess(len(payload), 122000)

    def test_payload_fits_boundary(self):
        from vbotkit.transport import payload_fits

        self.assertTrue(payload_fits(""))
        self.assertFalse(payload_fits("x" * 200000))


if __name__ == "__main__":
    unittest.main()


class PayloadHeadroomTests(unittest.TestCase):
    def test_payload_keeps_headroom_under_ssh_limit(self):
        # 单条 ssh 远程命令 127000 字符上限（见 transport.payload_fits）；留 3KB 余量。
        payload = bundle.build_payload(bundle.default_package_root())
        self.assertLess(len(payload), 119000, "payload {} 逼近 ssh 命令上限".format(len(payload)))
