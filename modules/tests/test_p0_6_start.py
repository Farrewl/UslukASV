"""test_p0_6_start.py — konfigurasi unit systemd."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def test_service_file_no_home_expansion():
    content = (ROOT / "modules" / "deploy" / "asv.service").read_text()
    assert "%h" not in content
    assert "Restart=on-failure" in content
    assert "Restart=always" not in content
    assert "run.sh" in content
