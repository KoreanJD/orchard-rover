"""K1: 제작 버전 태그 규칙과 산출물 매니페스트."""

from __future__ import annotations

import json
import subprocess

import pytest

from orchard_rover import manifest as mf

STEP_A = b"ISO-10303-21;\nHEADER;\nFILE_NAME('a.step','2026-11-09T10:00:00',(''),(''),'x','y','');\nENDSEC;\nDATA;\n#1=X();\n"
STEP_B = STEP_A.replace(b"10:00:00", b"11:30:00")
DXF = b"  0\nSECTION\n  2\nHEADER\n  9\n$TDCREATE\n 40\n%s\n  0\nENDSEC\n  0\nSECTION\n  2\nENTITIES\n  0\nLINE\n  0\nENDSEC\n"


def _tree(tmp_path, step=STEP_A):
    out = tmp_path / "output"
    (out / "dxf").mkdir(parents=True)
    (out / "parts").mkdir()
    (out / "freecad").mkdir()
    (out / "parts" / "a.step").write_bytes(step)
    (out / "dxf" / "p.dxf").write_bytes(DXF % b"1.0")
    (out / "calc_gate.md").write_text("# gate\n", encoding="utf-8")
    (out / "freecad" / "x.20261108-200254.FCBak").write_bytes(b"bak")
    return out


@pytest.mark.parametrize("tag, want", [("build/s1-r01", (1, 1)), ("build/s3-r12", (3, 12))])
def test_parse_tag(tag, want):
    assert mf.parse_tag(tag) == want


@pytest.mark.parametrize("tag", ["build/s4-r01", "build/s1-r1", "build/s1-r00", "v0.1.0", "build/S1-r01"])
def test_parse_tag_rejects(tag):
    with pytest.raises(ValueError):
        mf.parse_tag(tag)


def test_next_tag():
    tags = ["build/s1-r01", "build/s1-r02", "build/s2-r01", "v0.1", "build/s1-rX"]
    assert mf.next_tag(tags, 1) == "build/s1-r03"
    assert mf.next_tag(tags, 2) == "build/s2-r02"
    assert mf.next_tag([], 3) == "build/s3-r01"


def test_content_hash_ignores_step_header_and_dxf_header(tmp_path):
    a, b = tmp_path / "a.step", tmp_path / "b.step"
    a.write_bytes(STEP_A)
    b.write_bytes(STEP_B)
    assert a.read_bytes() != b.read_bytes()
    assert mf.content_bytes(a) == mf.content_bytes(b)
    d1, d2 = tmp_path / "1.dxf", tmp_path / "2.dxf"
    d1.write_bytes(DXF % b"1.0")
    d2.write_bytes(DXF % b"2.0")
    assert mf.content_bytes(d1) == mf.content_bytes(d2)


def test_manifest_lists_files_with_generator_and_excludes_backups(tmp_path):
    _tree(tmp_path)
    m = mf.build_manifest(tmp_path, "build/s1-r01", now="2026-11-09T00:00:00+09:00")
    paths = [f["path"] for f in m["files"]]
    assert paths == ["calc_gate.md", "dxf/p.dxf", "parts/a.step"]
    gens = {f["path"]: f["generator"] for f in m["files"]}
    assert "plate_dxf" in gens["dxf/p.dxf"]
    assert "rocker_bogie_cad" in gens["parts/a.step"]
    assert all(len(f["sha256"]) == 64 for f in m["files"])
    assert m["tag"] == "build/s1-r01" and m["count"] == 3


def test_verify_detects_change_missing_extra(tmp_path):
    out = _tree(tmp_path)
    path = mf.write_manifest(mf.build_manifest(tmp_path), out / mf.MANIFEST_NAME)
    # 매니페스트 자신은 목록에 없고, 재생성(STEP 시각만 변경)은 같음으로 본다
    (out / "parts" / "a.step").write_bytes(STEP_B)
    assert [p for p in mf.verify(tmp_path, path) if not p.startswith("manifest:")] == []

    (out / "calc_gate.md").write_text("# gate changed\n", encoding="utf-8")
    (out / "dxf" / "p.dxf").unlink()
    (out / "dxf" / "q.dxf").write_bytes(DXF % b"1.0")
    probs = mf.verify(tmp_path, path)
    assert "changed: calc_gate.md" in probs
    assert "missing: dxf/p.dxf" in probs
    assert "extra: dxf/q.dxf" in probs


def test_verify_checks_tag_against_git(tmp_path):
    out = _tree(tmp_path)
    git = ["git", "-c", "user.name=t", "-c", "user.email=t@t", "-c", "commit.gpgsign=false"]
    subprocess.run(["git", "init", "-q"], cwd=tmp_path, check=True)
    subprocess.run([*git, "add", "-A"], cwd=tmp_path, check=True)
    subprocess.run([*git, "commit", "-q", "-m", "x"], cwd=tmp_path, check=True)
    subprocess.run([*git, "tag", "build/s1-r01"], cwd=tmp_path, check=True)
    m = mf.build_manifest(tmp_path, "build/s1-r01")
    assert m["git"]["dirty"] is False
    path = mf.write_manifest(m, tmp_path / "MANIFEST.json")
    assert mf.verify(tmp_path, path, "build/s1-r01") == []
    probs = mf.verify(tmp_path, path, "build/s1-r02")
    assert any(p.startswith("tag:") for p in probs)


def test_unmapped_file_is_a_problem(tmp_path):
    out = _tree(tmp_path)
    (out / "stray.bin").write_bytes(b"x")
    m = mf.build_manifest(tmp_path)
    path = mf.write_manifest(m, tmp_path / "M.json")
    assert "unmapped: stray.bin" in mf.verify(tmp_path, path)


def test_cli_write_and_verify(tmp_path, capsys):
    _tree(tmp_path)
    target = tmp_path / "m.json"
    assert mf.main(["--root", str(tmp_path), "write", "--tag", "build/s2-r01", "--out", str(target)]) == 0
    assert json.loads(target.read_text(encoding="utf-8"))["tag"] == "build/s2-r01"
    rc = mf.main(["--root", str(tmp_path), "verify", "--manifest", str(target)])
    out = capsys.readouterr().out
    assert rc in (0, 1) and ("일치" in out or "불일치" in out)


def test_every_repo_output_file_has_a_generator():
    """저장소 output/의 모든 파일이 생성 규칙에 걸린다 (해시는 계산하지 않음)."""
    out = mf.REPO / mf.OUTPUT
    if not out.is_dir():
        pytest.skip("output/ 없음")
    rels = [p.relative_to(out).as_posix() for p in out.rglob("*") if p.is_file()]
    unmapped = [r for r in rels if not mf.excluded(r) and mf.generator_for(r) is None]
    assert unmapped == []
