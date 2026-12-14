"""scripts/publish-update.py: the manifest the iPad app checks files against."""

import hashlib
import importlib.util
import json
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "publish-update.py"
spec = importlib.util.spec_from_file_location("publish_update", SCRIPT)
publish_update = importlib.util.module_from_spec(spec)
spec.loader.exec_module(publish_update)


@pytest.fixture
def dist(tmp_path):
    d = tmp_path / "dist"
    (d / "assets").mkdir(parents=True)
    (d / "index.html").write_text("<html>hi</html>")
    (d / "assets" / "app.js").write_bytes(b"console.log(1)")
    (d / "assets" / "dog.mp3").write_bytes(bytes(range(256)))
    (d / "version.json").write_text(json.dumps({"version": "abc123def456", "built": "2026-11-25T00:00:00Z"}))
    return d


def test_manifest_lists_every_file_with_its_hash(dist):
    m = publish_update.build_manifest(dist, min_shell=3)
    assert (m["version"], m["minShell"]) == ("abc123def456", 3)
    by_path = {f["path"]: f for f in m["files"]}
    assert set(by_path) == {"index.html", "assets/app.js", "assets/dog.mp3", "version.json"}
    assert by_path["assets/dog.mp3"]["sha256"] == hashlib.sha256(bytes(range(256))).hexdigest()
    assert by_path["assets/dog.mp3"]["size"] == 256


def test_publish_writes_the_manifest_and_the_files(dist, tmp_path):
    out = tmp_path / "site"
    publish_update.publish(dist, out)
    manifest = json.loads((out / "manifest.json").read_text())
    for entry in manifest["files"]:
        data = (out / "files" / entry["path"]).read_bytes()
        assert hashlib.sha256(data).hexdigest() == entry["sha256"]


def test_publish_replaces_an_older_site(dist, tmp_path):
    out = tmp_path / "site"
    (out / "files").mkdir(parents=True)
    (out / "manifest.json").write_text("{}")                  # what an earlier publish left
    (out / "files" / "old.txt").write_text("gone")
    publish_update.publish(dist, out)
    assert not (out / "files" / "old.txt").exists()


def test_a_dist_without_a_version_is_refused(dist):
    (dist / "version.json").unlink()
    with pytest.raises(SystemExit):
        publish_update.build_manifest(dist)


def test_a_folder_with_other_files_is_not_wiped(dist, tmp_path):
    out = tmp_path / "docs"
    out.mkdir()
    (out / "my-notes.md").write_text("keep me")
    with pytest.raises(SystemExit):
        publish_update.publish(dist, out)
    assert (out / "my-notes.md").read_text() == "keep me"


def test_an_earlier_update_folder_is_replaced_and_serves_as_is_on_github_pages(dist, tmp_path):
    out = tmp_path / "docs"
    publish_update.publish(dist, out)
    publish_update.publish(dist, out)
    assert (out / ".nojekyll").exists() and (out / "manifest.json").exists()
