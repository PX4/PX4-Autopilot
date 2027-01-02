#!/usr/bin/env python3
"""Update the files in .vitepress/ that keep old versions of the docs useful:

- discontinued_products.json: pages for products that have been discontinued
- external_redirects.json: replacements for external links

The files are curated: this script adds candidates to them, but never removes or
changes what is already there, so edits made by hand are kept.

Usage:
    update_old_versions.py            Add pages discontinued in, or deleted from, this checkout
    update_old_versions.py --links main..HEAD
                                      Also add external links that were replaced in those commits
    update_old_versions.py --check    Validate the files and list what needs a decision

Pages in this checkout (which should be up to date with main) are compared with
every supported release branch, so fetch those from the remote first.
See docs/en/contribute/docs.md for the file formats.
"""

import argparse
import datetime
import json
import posixpath
import re
import subprocess
import sys
from pathlib import Path

DOCS_DIR = Path(__file__).resolve().parent.parent
DATA_FILES = {
    "pages": ".vitepress/discontinued_products.json",
    "links": ".vitepress/external_redirects.json",
}
FIRST_RELEASE = (1, 16)  # Older versions of the docs do not read the files
DISCONTINUED_PAGE = "flight_controller/autopilot_discontinued"
STATUSES = ("discontinued", "superseded", "review", "ignore")
GENERATED = ("msg_docs/",)
OWN_SITE = "https://docs.px4.io/"

FRONTMATTER = re.compile(r"\A---\n(.*?)^---\n", re.S | re.M)
REDIRECT = re.compile(r"""\A\s*<Redirect\s+to=["']([^"']+)["']""")

# A URL, which may contain balanced brackets, such as https://example.com/a_(b)
URL = r"https?://[^\s()<>\"']*(?:\([^\s()<>]*\)[^\s()<>\"']*)*"
# [text](url), [label]: url, <url> and href="url"
LINK = re.compile(rf"""\[(?P<text>[^\[\]]*)\](?:\(|:\s+)(?P<a>{URL})|<(?P<b>{URL})>|href=["'](?P<c>{URL})""")


class Docs:
    """The English pages in the checkout and in the release branches."""

    def __init__(self, root, remote=None):
        self.root = Path(root)
        self.remote = remote or self._default_remote()
        self.releases = self._find_releases()  # Newest first: [("v1.18", ref)]
        self._pages = {}

    def git(self, *args):
        result = subprocess.run(["git", "-C", str(self.root), *args],
                                capture_output=True, text=True, errors="replace")
        if result.returncode:
            sys.exit(f"git {' '.join(args)}: {result.stderr.strip()}")
        return result.stdout

    def _default_remote(self):
        return "upstream" if "upstream" in self.git("remote").split() else "origin"

    def _find_releases(self):
        prefix = f"refs/remotes/{self.remote}/release/"
        found = []
        for ref in self.git("for-each-ref", "--format=%(refname)", prefix).split():
            match = re.fullmatch(r"(\d+)\.(\d+)", ref[len(prefix):])
            if match and tuple(map(int, match.groups())) >= FIRST_RELEASE:
                found.append((tuple(map(int, match.groups())), ref))
        if not found:
            sys.exit(f"No release branches found for remote '{self.remote}'. Fetch them, or use --remote.")
        return [(f"v{major}.{minor}", ref) for (major, minor), ref in sorted(found, reverse=True)]

    def pages(self, ref=None):
        """Names of the pages in a release, or in the checkout if ref is None."""
        if ref not in self._pages:
            if ref:
                files = self.git("ls-tree", "-r", "--name-only", ref, "en/").splitlines()
            else:
                files = [p.relative_to(self.root).as_posix() for p in self.root.glob("en/**/*.md")]
            self._pages[ref] = {
                f[len("en/"):-len(".md")] for f in files
                if f.endswith(".md") and not posixpath.basename(f).startswith("_") and f != "en/SUMMARY.md"
            }
        return self._pages[ref]

    def text(self, page, ref=None):
        if ref:
            return self.git("show", f"{ref}:./en/{page}.md")
        return (self.root / f"en/{page}.md").read_text(encoding="utf-8")

    def is_live(self, page, ref=None):
        """True if the page exists and is not just a redirect."""
        return page in self.pages(ref) and not redirect_target(page, self.text(page, ref))

    def last_version(self, page):
        """The newest release that has the page, or None."""
        return next((version for version, ref in self.releases if self.is_live(page, ref)), None)


def redirect_target(page, text):
    """The page that a redirect stub points to, or None if this is a real page."""
    match = REDIRECT.match(FRONTMATTER.sub("", text, count=1))
    if not match:
        return None
    target = re.sub(r"(\.md|\.html)?(#.*)?$", "", match.group(1))
    return posixpath.normpath(posixpath.join(posixpath.dirname(page), target))


def is_marked_discontinued(text):
    match = FRONTMATTER.match(text)
    return bool(match and re.search(r"^discontinued:\s*true\s*$", match.group(1), re.M))


def find_pages(docs):
    """Entries for pages that have been discontinued or deleted since a release."""
    found = {}
    for page in docs.pages():
        text = docs.text(page)
        if is_marked_discontinued(text):
            found[page] = {"status": "discontinued", "link": page}
        elif redirect_target(page, text) == DISCONTINUED_PAGE:
            version = docs.last_version(page)
            if version:
                found[page] = {"status": "discontinued", "link": DISCONTINUED_PAGE, "lastVersion": version}

    released = set().union(*(docs.pages(ref) for _, ref in docs.releases))
    for page in released - docs.pages():
        version = None if page.startswith(GENERATED) else docs.last_version(page)
        if version:
            found[page] = {"status": "review", "lastVersion": version}
    return found


def this_month():
    return datetime.date.today().strftime("%Y-%m")


def merge_pages(data, found, docs):
    """Add new entries and missing versions. Returns a description of each change."""
    changes = []
    for page, entry in sorted(found.items()):
        if page not in data["pages"]:
            if entry["status"] == "discontinued":
                entry["discontinuedDate"] = this_month()
            data["pages"][page] = entry
            changes.append(f"added {page} ({entry['status']})")
    for page, entry in sorted(data["pages"].items()):
        if "lastVersion" not in entry and not docs.is_live(page):
            version = docs.last_version(page)
            if version:
                entry["lastVersion"] = version
                changes.append(f"set last version of {page} to {version}")
    return changes


def links_in(lines):
    """[(text, url)] for each external link in some lines of markdown."""
    return [(m["text"], m["a"] or m["b"] or m["c"]) for line in lines for m in LINK.finditer(line)]


def without_urls(lines):
    return [re.sub(URL, "", line) for line in lines]


def pair_links(old, new):
    """Match links removed by one change with their replacements.

    Returns ({old url: new url}, [removed urls with no clear replacement]).
    A replacement is only clear if just the URL changed, or if the link text is
    the same and is used once on each side.
    """
    old_links, new_links = links_in(old), links_in(new)
    if len(old_links) == len(new_links) and without_urls(old) == without_urls(new):
        pairs = {a: b for (_, a), (_, b) in zip(old_links, new_links) if a != b}
        return pairs, []

    pairs, unclear = {}, []
    old_text, new_text = [t for t, _ in old_links], [t for t, _ in new_links]
    kept = {url for _, url in new_links}
    for text, url in old_links:
        if url in kept:
            continue
        if text and old_text.count(text) == 1 and new_text.count(text) == 1:
            pairs[url] = new_links[new_text.index(text)][1]
        else:
            unclear.append(url)
    return pairs, unclear


def changes_in(diff):
    """Yields (removed lines, added lines) for each change in a diff made with -U0."""
    old, new, in_change = [], [], False
    for line in diff.splitlines():
        if line.startswith(("@@", "diff ")):
            yield old, new
            old, new = [], []
            in_change = line.startswith("@@")
        elif line.startswith("-") and in_change:
            old.append(line[1:])
        elif line.startswith("+") and in_change:
            new.append(line[1:])
    yield old, new


def find_links(docs, revisions):
    """Links replaced in some commits, oldest first: ([(old, new)], [unclear urls])."""
    in_use = {url for page in docs.pages() for _, url in links_in(docs.text(page).splitlines())}
    found, unclear = [], []
    commits = docs.git("rev-list", "--reverse", "--no-merges", *revisions, "--", "en/").split()
    for commit in commits:
        diff = docs.git("show", "--format=", "-U0", "--no-ext-diff", "--no-color", commit, "--", "en/", ":!en/msg_docs")
        for old, new in changes_in(diff):
            pairs, no_match = pair_links(old, new)
            for before, after in pairs.items():
                if before.startswith(OWN_SITE) or after.startswith(OWN_SITE):
                    continue
                if before in in_use:
                    unclear.append(f"{before} (still used in main)")
                elif (before, after) not in found:
                    found.append((before, after))
            unclear += [url for url in no_match if not url.startswith(OWN_SITE) and url not in in_use]
    return found, list(dict.fromkeys(unclear))


def released_links(docs):
    """External links in any release."""
    text = "\n".join(docs.git("grep", "-hE", "https?://", ref, "--", "en/") for _, ref in docs.releases)
    return {url for _, url in links_in(text.splitlines())}


def merge_links(data, found, released):
    """Add replacements for released links. Returns (changes, conflicts)."""
    links, changes, conflicts = data["links"], [], []
    unreleased = set()  # Only needed to follow links that moved more than once
    for before, after in found:
        after = links.get(after, after)  # Already known to have moved again
        if before == after:
            conflicts.append(f"{before}: a replacement was changed back to this")
        elif before in links:
            if links[before] != after:
                conflicts.append(f"{before}: replaced by {after}, but the file has {links[before]}")
        else:
            links[before] = after
            if before in released:
                changes.append(f"added {before} -> {after}")
            else:
                unreleased.add(before)
            for source, target in links.items():
                if target == before:
                    links[source] = after
                    if source not in unreleased:
                        changes.append(f"updated {source} -> {after}")
    for url in unreleased:
        del links[url]
    return changes, conflicts


def check_links(data):
    """Returns a list of errors."""
    errors = []
    for before, after in sorted(data["links"].items()):
        for url in (before, after):
            if not re.fullmatch(r"https?://[^\s/]+\S*", url):
                errors.append(f"'{url}' is not an http(s) URL")
        if after in data["links"]:
            errors.append(f"{before}: replacement {after} is itself replaced")
    return errors


def check_pages(data, docs):
    """Returns (errors, warnings)."""
    errors, warnings = [], []
    for page, entry in sorted(data["pages"].items()):
        status = entry.get("status")
        if status not in STATUSES:
            errors.append(f"{page}: unknown status '{status}'")
        elif status == "review":
            warnings.append(f"{page}: needs a decision (set status to 'discontinued', 'superseded' or 'ignore')")
        elif status == "discontinued" and not entry.get("link"):
            errors.append(f"{page}: discontinued, but has no link")
        if not re.fullmatch(r"\d{4}(-(0[1-9]|1[0-2]))?", entry.get("discontinuedDate", "2000")):
            errors.append(f"{page}: discontinuedDate must be YYYY-MM or YYYY")
        if not isinstance(entry.get("supported", False), bool):
            errors.append(f"{page}: supported must be true or false")
        if not re.fullmatch(r"https?://[^\s/]+\S*", entry.get("productUrl", "https://example.com")):
            errors.append(f"{page}: productUrl is not an http(s) URL")
        replacement = entry.get("supersededBy")
        if replacement is not None or status == "superseded":
            replacement = replacement if isinstance(replacement, dict) else {}
            target = replacement.get("link")
            if not replacement.get("name"):
                errors.append(f"{page}: supersededBy must have a name")
            if target and not re.match(r"https?://", target) and not docs.is_live(target):
                errors.append(f"{page}: supersededBy link '{target}' is not a page in main or an http(s) URL")
        if status == "discontinued" and docs.is_live(page) and not is_marked_discontinued(docs.text(page)):
            warnings.append(f"{page}: page in main is not marked with 'discontinued: true'")
        if entry.get("link") and not docs.is_live(entry["link"]):
            errors.append(f"{page}: link '{entry['link']}' is not a page in main")
        if "lastVersion" in entry:
            actual = docs.last_version(page)
            if actual != entry["lastVersion"]:
                warnings.append(f"{page}: lastVersion is {entry['lastVersion']}, but the release branches have {actual}")
    for page in sorted(docs.pages()):
        if page not in data["pages"] and is_marked_discontinued(docs.text(page)):
            errors.append(f"{page}: marked as discontinued, but not in discontinued_products.json (run this script without --check)")
    return errors, warnings


def load(root):
    data = {}
    for key, name in DATA_FILES.items():
        path = Path(root) / name
        data[key] = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {}
    return data


def save(root, data):
    for key, name in DATA_FILES.items():
        text = json.dumps(dict(sorted(data[key].items())), indent=2, ensure_ascii=False)
        (Path(root) / name).write_text(text + "\n", encoding="utf-8")


def main(argv=None, root=DOCS_DIR):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--links", nargs="+", metavar="REV", default=[],
                        help="add external links replaced in these commits, given as for 'git rev-list' (such as main..HEAD)")
    parser.add_argument("--check", action="store_true", help="validate the files without changing them")
    parser.add_argument("--remote", help="remote with the release branches (default: upstream if it exists, or origin)")
    args = parser.parse_args(argv)

    docs = Docs(root, args.remote)
    data = load(root)

    if not args.check:
        changes = merge_pages(data, find_pages(docs), docs)
        conflicts, unclear = [], []
        if args.links:
            found, unclear = find_links(docs, args.links)
            link_changes, conflicts = merge_links(data, found, released_links(docs))
            changes += link_changes
        save(root, data)
        print("\n".join(changes) or "No changes")
        for message in conflicts:
            print(f"warning: not changed: {message}")
        for url in unclear:
            if url not in data["links"]:
                print(f"warning: no clear replacement, add by hand if there is one: {url}")

    errors, warnings = check_pages(data, docs)
    errors += check_links(data)
    for message in warnings:
        print(f"warning: {message}")
    for message in errors:
        print(f"error: {message}")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
