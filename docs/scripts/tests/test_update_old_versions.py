"""Tests for update_old_versions.py. Run with: pytest docs/scripts/tests"""

import subprocess
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import update_old_versions as uov  # noqa: E402

STUB = '<Redirect to="../flight_controller/autopilot_discontinued" />\n'


class Repo:
    def __init__(self, path):
        self.path = path
        self.git("init", "-q", "-b", "main")
        self.git("config", "user.name", "Test")
        self.git("config", "user.email", "test@example.com")
        self.git("config", "commit.gpgsign", "false")
        self.git("remote", "add", "origin", "unused")
        (path / ".vitepress").mkdir()

    def git(self, *args):
        return subprocess.run(["git", "-C", str(self.path), *args], check=True, capture_output=True, text=True).stdout

    def write(self, page, text):
        file = self.path / f"en/{page}.md"
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(text)

    def delete(self, page):
        (self.path / f"en/{page}.md").unlink()

    def commit(self):
        self.git("add", "-A")
        self.git("commit", "-q", "--allow-empty", "-m", "change")

    def release(self, version):
        self.commit()
        self.git("update-ref", f"refs/remotes/origin/release/{version}", "HEAD")

    @property
    def data(self):
        return uov.load(self.path)

    def save(self, **data):
        uov.save(self.path, data)

    def run(self, *args):
        return uov.main(list(args), root=self.path)


@pytest.fixture
def repo(tmp_path):
    repo = Repo(tmp_path)
    repo.write("flight_controller/autopilot_discontinued", "# Discontinued\n")
    repo.write("flight_controller/board", "# Board\n")
    return repo


def test_marked_page(repo):
    repo.release("1.17")
    repo.write("flight_controller/board", "---\ndiscontinued: true\n---\n\n# Board\n")
    assert repo.run() == 0
    assert repo.data["pages"] == {
        "flight_controller/board": {
            "status": "discontinued",
            "link": "flight_controller/board",
            "discontinuedDate": uov.this_month(),
        }
    }


def test_stub_gets_newest_live_version(repo):
    repo.release("1.9")  # Too old to matter, and must not sort after 1.16
    repo.release("1.16")
    repo.release("1.17")
    repo.write("flight_controller/board", STUB)
    repo.release("1.18")
    repo.run()
    assert repo.data["pages"] == {
        "flight_controller/board": {
            "status": "discontinued",
            "link": "flight_controller/autopilot_discontinued",
            "discontinuedDate": uov.this_month(),
            "lastVersion": "v1.17",
        }
    }


def test_stub_in_all_releases_is_skipped(repo):
    repo.write("flight_controller/board", STUB)
    repo.release("1.17")
    repo.run()
    assert repo.data["pages"] == {}


def test_other_redirects_are_skipped(repo):
    repo.release("1.17")
    repo.write("flight_controller/board", '<Redirect to="../flight_controller/new_name" />\n')
    repo.run()
    assert repo.data["pages"] == {}


def test_deleted_page_needs_review(repo, capsys):
    repo.write("msg_docs/Generated", "# Generated\n")
    repo.release("1.17")
    repo.delete("flight_controller/board")
    repo.delete("msg_docs/Generated")
    assert repo.run() == 0
    assert repo.data["pages"] == {"flight_controller/board": {"status": "review", "lastVersion": "v1.17"}}
    assert "needs a decision" in capsys.readouterr().out


def test_rerun_keeps_hand_edits(repo):
    repo.release("1.17")
    repo.delete("flight_controller/board")
    edited = {"flight_controller/board": {"status": "ignore", "lastVersion": "v1.16", "note": "by hand"}}
    repo.save(pages=edited, links={})
    repo.run()
    assert repo.data["pages"] == edited


def test_last_version_added_when_live_page_goes(repo):
    repo.release("1.17")
    entry = {"status": "discontinued", "link": "flight_controller/autopilot_discontinued"}
    repo.save(pages={"flight_controller/board": entry}, links={})
    repo.run()
    assert repo.data["pages"]["flight_controller/board"] == entry
    repo.write("flight_controller/board", STUB)
    repo.run()
    assert repo.data["pages"]["flight_controller/board"] == {**entry, "lastVersion": "v1.17"}


def test_check_finds_marked_page_not_in_file(repo, capsys):
    repo.write("flight_controller/a", "# A\n")
    repo.release("1.17")
    repo.write("flight_controller/a", "---\ndiscontinued: true\n---\n\n# A\n")
    repo.commit()
    repo.save(pages={}, links={})
    assert repo.run("--check") == 1
    assert "flight_controller/a: marked as discontinued" in capsys.readouterr().out
    repo.run()
    assert repo.run("--check") == 0


def test_check_date_format(repo, capsys):
    repo.release("1.17")
    entry = {"status": "discontinued", "link": "flight_controller/board"}
    for date, code in (("2026-08", 0), ("2026", 0), ("2026-13", 1), ("Aug 2026", 1)):
        repo.save(pages={"flight_controller/board": {**entry, "discontinuedDate": date}}, links={})
        assert repo.run("--check") == code


def test_check_supported_is_boolean(repo):
    repo.release("1.17")
    entry = {"status": "discontinued", "link": "flight_controller/board"}
    for supported, code in ((True, 0), (False, 0), ("yes", 1)):
        repo.save(pages={"flight_controller/board": {**entry, "supported": supported}}, links={})
        assert repo.run("--check") == code


def test_check_product_url_and_marker(repo, capsys):
    repo.release("1.17")
    repo.write("flight_controller/board", "---\ndiscontinued: true\n---\n\n# Board\n")
    entry = {"status": "discontinued", "link": "flight_controller/board"}
    for url, code in (("https://example.com/board", 0), ("example.com", 1)):
        repo.save(pages={"flight_controller/board": {**entry, "productUrl": url}}, links={})
        assert repo.run("--check") == code
    assert "not marked" not in capsys.readouterr().out
    repo.write("flight_controller/board", "# Board\n")
    repo.run("--check")
    assert "flight_controller/board: page in main is not marked" in capsys.readouterr().out


@pytest.mark.parametrize("status, replacement, code", [
    ("discontinued", None, 0),
    ("discontinued", {"name": "New"}, 0),
    ("superseded", {"name": "New", "link": "flight_controller/board"}, 0),
    ("superseded", {"name": "New", "link": "https://example.com/new"}, 0),
    ("superseded", None, 1),
    ("superseded", "New", 1),
    ("discontinued", {"link": "flight_controller/board"}, 1),
    ("discontinued", {"name": "New", "link": "flight_controller/missing"}, 1),
])
def test_check_superseded_by(repo, status, replacement, code):
    repo.release("1.17")
    entry = {"status": status, "link": "flight_controller/board"}
    if replacement:
        entry["supersededBy"] = replacement
    repo.save(pages={"flight_controller/board": entry}, links={})
    assert repo.run("--check") == code


def test_check(repo, capsys):
    repo.release("1.17")
    repo.save(
        pages={
            "a/no_status": {},
            "a/bad_link": {"status": "discontinued", "link": "a/missing"},
            "flight_controller/board": {"status": "ignore", "lastVersion": "v1.16"},
        },
        links={"https://a.com": "javascript:alert(1)", "https://b.com": "https://a.com"},
    )
    before = repo.data
    assert repo.run("--check") == 1
    assert repo.data == before
    out = capsys.readouterr().out
    assert "a/no_status: unknown status" in out
    assert "'a/missing' is not a page in main" in out
    assert "the release branches have v1.17" in out
    assert "not an http(s) URL" in out
    assert "is itself replaced" in out


@pytest.mark.parametrize(
    "old, new, pairs, unclear",
    [
        ("[a](https://x.com/1)", "[a](https://y.com/1)", {"https://x.com/1": "https://y.com/1"}, []),
        # Two links on one line, only one changed
        ("[a](https://x.com) [b](https://b.com/1)", "[a](https://x.com) [b](https://b.com/2)",
         {"https://b.com/1": "https://b.com/2"}, []),
        # Rewritten sentence, same link text
        ("See [a](https://x.com).", "Read [a](https://y.com) first.", {"https://x.com": "https://y.com"}, []),
        # Deleted, or replaced by something with different text
        ("See [a](https://x.com).", "See a.", {}, ["https://x.com"]),
        ("See [a](https://x.com).", "See [b](https://y.com).", {}, ["https://x.com"]),
        # Reordered, not replaced
        ("[a](https://x.com) [b](https://y.com)", "[b](https://y.com) [a](https://x.com)", {}, []),
        # Other forms of link
        ("[A]: https://x.com", "[A]: https://y.com", {"https://x.com": "https://y.com"}, []),
        ("<https://x.com/1>", "<https://x.com/2>", {"https://x.com/1": "https://x.com/2"}, []),
        ("[a](https://x.com/a_(b))", "[a](https://x.com/c)", {"https://x.com/a_(b)": "https://x.com/c"}, []),
        ('[a](https://x.com "T")', '[a](https://y.com "T")', {"https://x.com": "https://y.com"}, []),
    ],
)
def test_pair_links(old, new, pairs, unclear):
    assert uov.pair_links([old], [new]) == (pairs, unclear)


def test_links_from_commits(repo, capsys):
    page = "flight_controller/board"
    repo.write(page, "[a](https://a.com/1)\n\n[gone](https://gone.com)\n\n[own](https://docs.px4.io/main/en/x)\n")
    repo.release("1.17")
    repo.write(page, "[a](https://a.com/2)\n\ngone\n\n[own](https://docs.px4.io/main/en/y)\n")
    repo.commit()
    repo.write(page, "[a](https://a.com/3)\n\ngone\n\n[own](https://docs.px4.io/main/en/y)\n")
    repo.commit()
    args = ("--links", "origin/release/1.17..HEAD")
    assert repo.run(*args) == 0
    # The link in between was never released, so it is followed but not recorded
    expected = {"https://a.com/1": "https://a.com/3"}
    assert repo.data["links"] == expected
    assert "no clear replacement, add by hand if there is one: https://gone.com" in capsys.readouterr().out
    assert repo.run(*args) == 0
    assert repo.data["links"] == expected


def test_link_still_used_is_not_replaced(repo, capsys):
    repo.write("a/one", "[a](https://a.com/1)\n")
    repo.write("a/two", "[a](https://a.com/1)\n")
    repo.release("1.17")
    repo.write("a/one", "[a](https://a.com/2)\n")
    repo.commit()
    repo.run("--links", "HEAD~..HEAD")
    assert repo.data["links"] == {}
    assert "still used in main" in capsys.readouterr().out


def test_merge_links_conflicts():
    data = {"links": {"https://a.com": "https://b.com"}}
    changes, conflicts = uov.merge_links(
        data, [("https://a.com", "https://c.com"), ("https://b.com", "https://a.com")], {"https://a.com", "https://b.com"}
    )
    assert data["links"] == {"https://a.com": "https://b.com"}
    assert not changes
    assert len(conflicts) == 2
