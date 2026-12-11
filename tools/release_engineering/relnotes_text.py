"""Text-processing helpers for relnotes (no network access).

These functions operate on the release notes markdown as a string, so that
they can be unit tested without GitHub access.
"""

from collections import Counter
import re

# Matches the inline PR link format produced by relnotes.
_INLINE = re.compile(r"\[#(\d+)\]\[_#\1\]")

# Matches a link reference definition at the bottom of the file.
_DEFN = re.compile(r"^\[_#(\d+)\]:", re.MULTILINE)

# The record of PRs that relnotes has emitted, in the trailing comment block.
_EMITTED_PREFIX = "  Emitted by relnotes:"

# The release notes subsections, within some sections.
_SUBSECTIONS = ("New features", "Fixes")

# The record lines are wrapped at this width.
_RECORD_WIDTH = 79


def format_inline_pr_link(pr_num):
    """Returns an inline link to the PR `pr_num`."""
    return f"[#{pr_num}][_#{pr_num}]"


def items(text):
    """Yields each top-level bullet with its wrapped and nested lines joined
    into a single string. A bullet is a line starting with "* "; its
    continuation lines are indented by at least two spaces."""
    cur = None
    for line in text.splitlines():
        if line.startswith("* "):
            if cur is not None:
                yield cur
            cur = line
        elif cur is not None and line.startswith("  "):
            cur += " " + line.strip()
        else:
            if cur is not None:
                yield cur
            cur = None
    if cur is not None:
        yield cur


def cited_prs(text):
    """Returns a Counter of PR number (str) -> number of bullets citing it."""
    counts = Counter()
    for item in items(text):
        for n in set(_INLINE.findall(item)):
            counts[n] += 1
    return counts


# -----------------------------------------------------------------------------
# The emitted record.


def _parse_record_line(lines, prefix):
    result = {}
    for line in lines:
        if line.startswith(prefix):
            for token in line[len(prefix) :].split():
                if ":" in token:
                    num, count = token.split(":")
                    result[num] = int(count)
                else:
                    result[token] = 1
    return result


def parse_emitted(text):
    """Returns the {pr: count} record of what relnotes has emitted, or None if
    the file predates the record."""
    lines = text.splitlines()
    if not any(x.startswith(_EMITTED_PREFIX) for x in lines):
        return None
    return _parse_record_line(lines, _EMITTED_PREFIX)


def _wrap_record(prefix, tokens):
    out, cur = [], prefix
    for token in tokens:
        if len(cur) + 1 + len(token) > _RECORD_WIDTH and cur != prefix:
            out.append(cur)
            cur = prefix
        cur += " " + token
    out.append(cur)
    return out


def _record_sort_key(key):
    # PR numbers sort numerically; commit shas (no PR found) sort last.
    return (0, int(key), "") if key.isdigit() else (1, 0, key)


def write_emitted(text, emitted):
    """Returns `text` with its emitted record replaced by `emitted`. The record
    is placed directly after the "Current newest_commit" line."""
    lines = [x for x in text.split("\n") if not x.startswith(_EMITTED_PREFIX)]
    tokens = [
        f"{n}:{emitted[n]}" if emitted[n] != 1 else n
        for n in sorted(emitted, key=_record_sort_key)
    ]
    for i, line in enumerate(lines):
        if "Current newest_commit" in line:
            lines[i + 1 : i + 1] = _wrap_record(_EMITTED_PREFIX, tokens)
            return "\n".join(lines)
    raise RuntimeError("Could not find the newest_commit line")


# -----------------------------------------------------------------------------
# Dependencies.

# Paths that hold dependency configuration (not Drake code).
_DEP_CONFIG_PREFIXES = (
    "tools/workspace/",
    "cmake/",
    "setup/",
    "MODULE.bazel",
    ".bazelversion",
    "tools/flags/",
    "tools/skylark/",
    "tools/wheel/",
)

# Code paths that are not public API, when changed by a dependency update.
_INTERNAL = re.compile(
    r"(_internal\.(h|cc)$|/internal/|/dev/|/test/|_test\.|test_utilities/"
    r"|\.cc$|/benchmarking/)"
)

_DEP_SUBJECT = re.compile(
    r"^(?:\[[^\]]+\] *)*(?:Update|Upgrade|Bump) (?:dependency )?"
    r"(?P<name>[\w.\-]+) to (?P<ver>\S+(?: commit)?)$"
)
_BCR_SUBJECT = re.compile(
    r"^(?:\[[^\]]+\] *)*(?:Use|Depend on) (?P<name>[\w.\-]+) from "
    r"(?:BCR|Bazel Central Registry)$"
)
_LATEST_SUBJECT = re.compile(
    r"^(?:\[[^\]]+\] *)*(?:Update|Upgrade) .* to latest\b"
)

# Lines in Build dependencies that are not "Update dependency ..." lines.
_SPECIAL_NAMES = {
    "crate_universe": "Update crate_universe to latest",
    "Python venv": "Update Python venv to latest",
}


def normalize_version(ver):
    """Strips a leading 'v' before a digit (Renovate style) and spells
    'latest' as 'latest commit'."""
    ver = ver.strip().rstrip(".")
    if re.match(r"^v\d", ver):
        ver = ver[1:]
    if ver == "latest":
        ver = "latest commit"
    return ver


def workspace_names(filenames):
    """Returns the sorted set of tools/workspace/<name>/ names in filenames."""
    names = set()
    for f in filenames:
        m = re.match(r"^tools/workspace/([^/]+)/", f)
        if m:
            names.add(m.group(1))
    return sorted(names)


def classify_dependency_commit(subject, filenames):
    """Decides whether a commit (by its PR-number-stripped subject and the
    filenames it changed) is a dependency update. Returns a list of bullet
    bodies (without the PR link) for Build dependencies, or None if the commit
    is not recognized as a dependency update.
    """
    subject = subject.strip().rstrip(".")
    m = _BCR_SUBJECT.match(subject)
    if m:
        return [f"Use {m.group('name')} from Bazel Central Registry"]
    if re.search(r"\bPython venv\b", subject) and "latest" in subject:
        return [_SPECIAL_NAMES["Python venv"]]
    if re.search(r"\bcrate_universe\b", subject) and "latest" in subject:
        return [_SPECIAL_NAMES["crate_universe"]]
    m = _DEP_SUBJECT.match(subject)
    if m and m.group("name") not in ("CRU", "VGT"):
        name = m.group("name")
        ver = normalize_version(m.group("ver"))
        return [f"Update dependency {name} to {ver}"]
    if _LATEST_SUBJECT.match(subject):
        # E.g., "Update CRU and VGT to latest, plus consuming API updates".
        # Use the workspace names from the files changed.
        names = workspace_names(filenames)
        if names:
            return [f"Update dependency {n} to latest commit" for n in names]
    return None


def code_files_changed_by_dependency(filenames):
    """For a dependency-update commit, returns (public, internal) lists of the
    non-configuration files it changed. Only files that might be public API
    count as public: non-internal C++ headers, and the Python bindings
    (excluding their tests). Everything else (tests, *_internal.h headers,
    internal/ directories, implementation .cc files, BUILD files, ...) is
    internal."""
    public, internal = [], []
    for f in filenames:
        if f.startswith(_DEP_CONFIG_PREFIXES) or f.startswith("doc/"):
            continue
        if f.startswith("bindings/"):
            maybe_public = "/test/" not in f and f.endswith(
                (".py", ".cc", ".h")
            )
        else:
            maybe_public = f.endswith(".h") and not _INTERNAL.search(f)
        (public if maybe_public else internal).append(f)
    return public, internal


_DEP_LINE = re.compile(
    r"^\* (?P<body>Update dependency (?P<name>\S+) to (?P<ver>.+?)"
    r"|Update crate_universe to latest|Update Python venv to latest"
    r"|Use (?P<bcr>\S+) from Bazel Central Registry)"
    r" \((?P<links>(?:\[#\d+\]\[_#\d+\](?:, )?)+)\)$"
)


def _section_bounds(lines, anchor):
    """Returns (start, end) line indices of the bullets region for the section
    whose relnotes anchor names `anchor`: from the line after the anchor up to
    (not including) the next heading."""
    for i, line in enumerate(lines):
        m = re.search(r"<relnotes for (\S+) go here>", line)
        if m and anchor in m.group(1).split(","):
            j = i + 1
            while j < len(lines) and not lines[j].startswith("#"):
                j += 1
            return i + 1, j
    raise RuntimeError(f"Could not find anchor for {anchor}")


def insert_bullet(lines, anchor, bullet, subsection=None):
    """Inserts `bullet` into `lines` (a list of strings, each ending in
    "\n") in the section whose relnotes marker names `anchor`.

    If `subsection` ("New features" or "Fixes") is given and the section has
    that subsection, the bullet goes at the top of it; otherwise it goes at
    the top of the section, just below the marker. A "* None" placeholder in
    the region the bullet lands in is removed when it is the only item there
    (this only replaces a placeholder that is being filled; empty
    subsections are left alone until the release is finalized).
    """
    start, end = _section_bounds(lines, anchor)
    labels = [k for k in range(start, end) if lines[k].strip() in _SUBSECTIONS]
    if subsection is not None and any(
        lines[k].strip() == subsection for k in labels
    ):
        label = next(k for k in labels if lines[k].strip() == subsection)
        region_end = min([k for k in labels if k > label] + [end])
        at = label + 2  # Below the label and its blank line.
        region = range(label + 1, region_end)
    else:
        at = start + 1  # Below the marker and its blank line.
        region_end = min(labels + [end])
        region = range(start, region_end)
    bullets = [k for k in region if lines[k].startswith("* ")]
    if len(bullets) == 1 and lines[bullets[0]].strip() == "* None":
        del lines[bullets[0]]
        if bullets[0] < at:
            at -= 1
    lines.insert(at, f"{bullet}\n")


def tidy_dependencies(text):
    """Moves every polished dependency line (anywhere in the notes) into
    Build dependencies; merges repeated updates of the same dependency (newest
    PR's version wins, all PR links kept); and sorts them, with the
    non-"Update dependency" lines first. Unpolished ("* [fix] TBD ...") lines
    are left alone for a human."""
    lines = text.split("\n")
    found = []
    keep = []
    for line in lines:
        m = _DEP_LINE.match(line)
        if m:
            found.append(m)
        else:
            keep.append(line)
    if not found:
        return text
    merged = {}
    for m in found:
        prs = [int(x) for x in _INLINE.findall(m.group("links"))]
        if m.group("name"):
            key = ("2", m.group("name").lower())
            body_for = (max(prs), m.group("ver"), m.group("name"))
        else:
            key = ("1", m.group("body"))
            body_for = (max(prs), None, m.group("body"))
        old = merged.get(key)
        if old is None:
            merged[key] = [body_for, set(prs)]
        else:
            if body_for[0] > old[0][0]:
                old[0] = body_for
            old[1].update(prs)
    out = []
    for key in sorted(merged):
        (_, ver, name), prs = merged[key]
        body = f"Update dependency {name} to {ver}" if ver else name
        links = ", ".join(format_inline_pr_link(n) for n in sorted(prs))
        out.append(f"* {body} ({links})")
    start, end = _section_bounds(keep, "workspace")
    region = [x for x in keep[start:end] if x.strip() not in ("* None",)]
    # Keep any other (unpolished) bullets after the sorted dependency lines.
    others = [x for x in region if x.startswith("* ")]
    new_region = [""] + out + others + [""]
    keep[start:end] = new_region
    return "\n".join(keep)


# -----------------------------------------------------------------------------
# Code-change helpers.

_DEPRECATION_MARKER = re.compile(
    r"DRAKE_DEPRECATED|WrapDeprecated|deprecate_attribute|_deprecated\("
    r"|deprecation = \"|[Rr]emove(?:d)? (?:on|with deprecation|from Drake on"
    r" or after) 20\d\d-\d\d-01"
)


def deprecation_markers(diff_text):
    """Given unified-diff text, returns (added, removed) lists of the
    deprecation-marker lines it adds and removes."""
    added, removed = [], []
    for line in diff_text.splitlines():
        if line.startswith(("+++", "---")):
            continue
        if line.startswith("+") and _DEPRECATION_MARKER.search(line):
            added.append(line[1:].strip())
        elif line.startswith("-") and _DEPRECATION_MARKER.search(line):
            removed.append(line[1:].strip())
    return added, removed
