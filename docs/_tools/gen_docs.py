"""Assemble the documentation website from the Markdown spread across the repo.

MkDocs runs this script at build time (via the ``gen-files`` plugin). The site is
built from the top-level ``docs/`` folder; this script adds every package's
``README.md`` and ``docs/`` folder to it, *without* touching the
source files, and:

* rewrites relative links so they keep working on the website — links to other
  documentation pages are remapped, links to source files (``.yaml``, ``.msg``,
  ``urdf/``...) become GitHub URLs pinned to the commit being built;
* reports links whose target does not exist (``mkdocs build --strict`` then fails);
* writes the navigation menu (``.nav.md``, read by ``literate-nav``), so a new
  package appears on the site without any configuration change.

Contributors keep writing ordinary relative links, which work in local clones,
editors and on github.com.
"""

from __future__ import annotations

import logging
import os
import posixpath
import re
import subprocess
from pathlib import Path

import mkdocs_gen_files

log = logging.getLogger("mkdocs.plugins.gen_docs")

REPO = Path(__file__).resolve().parents[2]  # docs/_tools/gen_docs.py -> repo root
REPO_URL = "https://github.com/dsor-isr/farol2"

# Internal working notes that should not be published.
EXCLUDE = {"farol2_sim/docs/refactor_plan.md"}

# Grouping of packages in the menu. Packages not listed go to "Other packages".
CATEGORIES = {
    "Guidance and control": [
        "farol2_inner_loop",
        "farol2_allocation",
        "farol2_path_following",
        "farol2_cpf",
    ],
    "Navigation": ["farol2_nav"],
    "Planning and missions": ["farol2_planning", "farol2_waypoint"],
    "Vehicles and simulation": ["farol2_bringup", "farol2_description", "farol2_sim"],
    "Infrastructure": ["farol2_interfaces", "farol2_utils", "farol2_cli"],
}

LINK_RE = re.compile(r"(!?\[[^\]]*\]\()(<[^>]+>|[^)\s]+)((?:\s+\"[^\"]*\")?\))")
REF_DEF_RE = re.compile(r"^(\s{0,3}\[[^\]]+\]:\s*)(\S+)(.*)$", re.MULTILINE)
FENCE_RE = re.compile(r"^\s*(```|~~~)")


def git_ref() -> str:
    """Commit used for GitHub links, so they match the published docs."""
    if os.environ.get("GITHUB_SHA"):
        return os.environ["GITHUB_SHA"]
    try:
        return subprocess.run(
            ["git", "rev-parse", "HEAD"], cwd=REPO, capture_output=True, text=True, check=True
        ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "main"


REF = git_ref()


# --------------------------------------------------------------------------- #
# Collect files: repo path -> site path
# --------------------------------------------------------------------------- #
def rel(path: Path) -> str:
    return path.relative_to(REPO).as_posix()


def is_interface_page(path: str) -> bool:
    """Per-message/service pages (SetPF.md, sendWpType1.md, PathData.md...)."""
    stem = Path(path).stem
    return stem != "README" and "_" not in stem and "-" not in stem and stem != stem.lower()


site_map: dict[str, str] = {}  # repo-relative source -> site-relative destination
packages: dict[str, dict] = {}

# Guides: Markdown directly in docs/ (already part of the site; only their links
# are rewritten). index.md is the landing page; get-started.md and
# installation.md lead "Getting started". The root README is for GitHub and is
# not published.
GUIDE_ORDER = ["running.md", "architecture.md", "conventions.md", "contributing.md"]
guides = []
for f in sorted((REPO / "docs").glob("*.md")):
    site_map[rel(f)] = f.name
    if f.name not in ("index.md", "get-started.md", "installation.md"):
        guides.append(rel(f))
# Images the guides embed (docs/assets/) are already in the site, at the same path.
for f in sorted((REPO / "docs" / "assets").rglob("*")):
    if f.is_file():
        site_map[rel(f)] = f.relative_to(REPO / "docs").as_posix()
# The guides above first, in that order; any other guide after them.
guides.sort(key=lambda g: (GUIDE_ORDER.index(Path(g).name) if Path(g).name in GUIDE_ORDER else len(GUIDE_ORDER), g))

for pkg_dir in sorted(REPO.glob("farol2_*")):
    pkg = pkg_dir.name
    readme = pkg_dir / "README.md"
    docs = pkg_dir / "docs"
    if not (readme.is_file() or docs.is_dir()):
        continue
    pages = []
    if readme.is_file():
        site_map[rel(readme)] = f"packages/{pkg}/README.md"
        pages.append(rel(readme))
    if docs.is_dir():
        for f in sorted(docs.rglob("*"), key=lambda p: p.as_posix().lower()):
            if f.is_file() and rel(f) not in EXCLUDE:
                site_map[rel(f)] = f"packages/{pkg}/docs/" + f.relative_to(docs).as_posix()
                if f.suffix == ".md":
                    pages.append(rel(f))
    # The overview is the package README, or docs/README.md when there is none.
    docs_readme = f"{pkg}/docs/README.md"
    if docs_readme in pages:
        pages.remove(docs_readme)
        pages.insert(1 if readme.is_file() else 0, docs_readme)
    packages[pkg] = {"pages": pages}


# --------------------------------------------------------------------------- #
# Link rewriting
# --------------------------------------------------------------------------- #
def rewrite_target(src: str, target: str) -> str:
    raw = target[1:-1] if target.startswith("<") else target
    if re.match(r"^[a-zA-Z][a-zA-Z0-9+.-]*:", raw) or raw.startswith(("#", "/")):
        return target  # external URL, mailto:, in-page anchor or absolute path
    path, _, anchor = raw.partition("#")
    anchor = "#" + anchor if anchor else ""
    if not path:
        return target

    resolved = posixpath.normpath(posixpath.join(posixpath.dirname(src), path))
    if resolved.startswith(".."):
        log.warning("%s: link '%s' points outside the repository", src, raw)
        return target
    here = posixpath.dirname(site_map[src])

    if resolved in site_map:
        return posixpath.relpath(site_map[resolved], here) + anchor
    if resolved in packages:  # link to a package folder -> its overview page
        overview = site_map[packages[resolved]["pages"][0]]
        return posixpath.relpath(overview, here) + anchor
    if (REPO / resolved).is_dir():
        return f"{REPO_URL}/tree/{REF}/{resolved}{anchor}"
    if (REPO / resolved).is_file():
        return f"{REPO_URL}/blob/{REF}/{resolved}{anchor}"

    log.warning("%s: link '%s' points to a file that does not exist", src, raw)
    return target


def rewrite_links(src: str, text: str) -> str:
    out, in_fence = [], False
    chunk: list[str] = []

    def flush():
        if chunk:
            block = "".join(chunk)
            block = LINK_RE.sub(lambda m: m[1] + rewrite_target(src, m[2]) + m[3], block)
            block = REF_DEF_RE.sub(lambda m: m[1] + rewrite_target(src, m[2]) + m[3], block)
            out.append(block)
            chunk.clear()

    for line in text.splitlines(keepends=True):
        if FENCE_RE.match(line):
            if not in_fence:
                flush()
            in_fence = not in_fence
            out.append(line)
        elif in_fence:
            out.append(line)
        else:
            chunk.append(line)
    flush()
    return "".join(out)


# --------------------------------------------------------------------------- #
# Titles and navigation
# --------------------------------------------------------------------------- #
def page_title(src: str) -> str:
    lines = (REPO / src).read_text(encoding="utf-8").splitlines()
    title = Path(src).stem
    for i, line in enumerate(lines):
        if line.startswith("# "):
            title = line[2:]
            break
        if line.strip() and i + 1 < len(lines) and re.match(r"^=+\s*$", lines[i + 1]):
            title = line
            break
    title = re.sub(r"\[([^\]]*)\]\([^)]*\)", r"\1", title)  # drop link syntax
    title = title.replace("\\", "").replace("`", "").strip()
    return title.rsplit("/", 1)[-1].strip()


def nav_link(title: str, src: str) -> str:
    title = title.replace("[", "\\[").replace("]", "\\]")
    return f"[{title}]({site_map[src]})"


def package_nav(pkg: str) -> list[str]:
    pages = packages[pkg]["pages"]
    rest = pages[1:]
    if pages[0].endswith("README.md") and rest:
        # The README becomes the section's own page (navigation.indexes).
        lines = [f"        * {nav_link(pkg, pages[0])}"]
    else:
        # Always a section, so a lone README is not taken as the index page
        # of the surrounding category.
        lines = [f"        * {pkg}", f"            * {nav_link('Overview', pages[0])}"]
    regular = [p for p in rest if not is_interface_page(p)]
    interfaces = [p for p in rest if is_interface_page(p)]
    for p in regular:
        title = page_title(p)
        if title == pkg:
            title = "Package details"
        lines.append(f"            * {nav_link(title, p)}")
    if interfaces:
        lines.append("            * Interfaces")
        for p in interfaces:
            lines.append(f"                * {nav_link(page_title(p), p)}")
    return lines


def build_nav() -> str:
    nav = ["* [Home](index.md)", "* Getting started"]
    nav.append(f"    * {nav_link('Your first simulation', 'docs/get-started.md')}")
    nav.append(f"    * {nav_link('Installation', 'docs/installation.md')}")
    for g in guides:
        nav.append(f"    * {nav_link(page_title(g), g)}")
    nav.append("* Packages")
    groups = list(CATEGORIES.items())
    others = sorted(p for p in packages if not any(p in v for v in CATEGORIES.values()))
    if others:
        groups.append(("Other packages", others))
    for name, pkgs in groups:
        present = [p for p in pkgs if p in packages]
        if not present:
            continue
        nav.append(f"    * {name}")
        for pkg in present:
            nav.extend(package_nav(pkg))
    return "\n".join(nav) + "\n"


# --------------------------------------------------------------------------- #
# Emit files
# --------------------------------------------------------------------------- #
for src, dest in site_map.items():
    if src.endswith(".md"):
        text = rewrite_links(src, (REPO / src).read_text(encoding="utf-8"))
        with mkdocs_gen_files.open(dest, "w", encoding="utf-8") as fh:
            fh.write(text)
        # edit_uri points at docs/, so climb one level to reach the repo root.
        mkdocs_gen_files.set_edit_path(dest, "../" + src)
    else:
        with mkdocs_gen_files.open(dest, "wb") as fh:
            fh.write((REPO / src).read_bytes())

with mkdocs_gen_files.open(".nav.md", "w") as fh:
    fh.write(build_nav())
