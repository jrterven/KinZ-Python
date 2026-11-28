import importlib.util
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock


def _load_setup_module(monkeypatch):
    """Load setup.py with setuptools stubbed to avoid executing setup()."""
    base_build_ext = type("FakeBaseBuildExt", (), {})
    base_build_ext.build_extensions = MagicMock()

    setuptools_mod = types.ModuleType("setuptools")
    setuptools_mod.Extension = lambda name, sources, **kwargs: types.SimpleNamespace(
        name=name, sources=sources, **kwargs
    )
    setuptools_mod.setup = MagicMock()
    setuptools_mod.distutils = types.SimpleNamespace(
        errors=types.SimpleNamespace(CompileError=RuntimeError)
    )

    command_mod = types.ModuleType("setuptools.command")
    build_ext_mod = types.ModuleType("setuptools.command.build_ext")
    build_ext_mod.build_ext = base_build_ext

    monkeypatch.setitem(sys.modules, "setuptools", setuptools_mod)
    monkeypatch.setitem(sys.modules, "setuptools.command", command_mod)
    monkeypatch.setitem(sys.modules, "setuptools.command.build_ext", build_ext_mod)

    setup_path = Path(__file__).resolve().parents[1] / "setup.py"
    spec = importlib.util.spec_from_file_location("kinz_setup_under_test", setup_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module, base_build_ext


def _make_builder(setup_mod, compiler):
    builder = object.__new__(setup_mod.BuildExt)
    builder.compiler = compiler
    builder.distribution = types.SimpleNamespace(get_version=lambda: "1.0")
    builder.extensions = [
        types.SimpleNamespace(extra_compile_args=[], extra_link_args=[])
    ]
    return builder


def test_build_extensions_msvc_without_compiler_so(monkeypatch):
    setup_mod, base_build_ext = _load_setup_module(monkeypatch)

    class FakeMSVCCompiler:
        compiler_type = "msvc"

    builder = _make_builder(setup_mod, FakeMSVCCompiler())
    builder.build_extensions()

    ext = builder.extensions[0]
    assert "/EHsc" in ext.extra_compile_args
    assert '/DVERSION_INFO=\\"1.0\\"' in ext.extra_compile_args
    assert ext.extra_link_args == []
    base_build_ext.build_extensions.assert_called_once_with(builder)


def test_build_extensions_unix_strips_wstrict_prototypes(monkeypatch):
    setup_mod, base_build_ext = _load_setup_module(monkeypatch)

    class FakeUnixCompiler:
        compiler_type = "unix"

        def __init__(self):
            self.compiler_so = ["gcc", "-Wstrict-prototypes", "-O2"]

        def compile(self, sources, extra_postargs=None):
            return []

    compiler = FakeUnixCompiler()
    builder = _make_builder(setup_mod, compiler)
    builder.build_extensions()

    assert "-Wstrict-prototypes" not in compiler.compiler_so
    assert '-DVERSION_INFO="1.0"' in builder.extensions[0].extra_compile_args
    assert "-l:libk4a.so" in builder.extensions[0].extra_link_args
    base_build_ext.build_extensions.assert_called_once_with(builder)
