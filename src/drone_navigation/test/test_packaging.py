"""Every source directory must be an installable package."""

from pathlib import Path

from setuptools import find_packages

ROOT = Path(__file__).resolve().parents[1]


def test_all_code_directories_are_packages():
    packages = set(find_packages(str(ROOT), exclude=['test']))
    for init_dir in (ROOT / 'drone_navigation').rglob('*.py'):
        relative = init_dir.parent.relative_to(ROOT)
        assert '.'.join(relative.parts) in packages, relative
