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

# PRs that an editor intentionally removed from the notes.
_OMITTED_PREFIX = "  Intentionally omitted:"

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
# The emitted / omitted record.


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


def parse_omitted(text):
    """Returns the set of PRs an editor marked as intentionally omitted."""
    return set(_parse_record_line(text.splitlines(), _OMITTED_PREFIX))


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
# Structure policy, check, and finalize.

_VERSION = re.compile(r"v\d+\.\d+\.\d+")


def _sections(lines):
    """Splits lines into [(heading_or_None, [body lines])]."""
    out, cur = [], (None, [])
    for line in lines:
        if line.startswith("#"):
            out.append(cur)
            cur = (line, [])
        else:
            cur[1].append(line)
    out.append(cur)
    return out


def _subsection_blocks(body):
    """Splits a section body into [(label_or_None, [lines])], where label is
    "New features" or "Fixes" (or None for the part before them)."""
    out, cur = [], (None, [])
    for line in body:
        if line in _SUBSECTIONS:
            out.append(cur)
            cur = (line, [])
        else:
            cur[1].append(line)
    out.append(cur)
    return out


def _bullets(lines):
    return [x for x in lines if x.startswith("* ")]


def _real(lines):
    return [x for x in _bullets(lines) if x.strip() != "* None"]


def template_structure(template_text):
    """Returns {normalized heading: has_subsections} from the template."""
    body = template_text.split("\n")
    result = {}
    for heading, sec in _sections(body):
        if heading is None or not heading.startswith("#"):
            continue
        result[
            _VERSION.sub(
                "vX",
                heading.replace("{prior_version}", "X").replace(
                    "v{version}", "vX"
                ),
            )
        ] = any(x in _SUBSECTIONS for x in sec)
    return result


def check(text, template_text):
    """Checks release notes text. Returns (errors, warnings, report_lines).

    Errors: PRs relnotes emitted that no bullet cites (unless recorded as
    intentionally omitted); inline links without definitions or unused
    definitions; headings that differ from the template; subsections in
    sections whose template has none; a section left completely empty.
    Warnings: PRs cited that relnotes never emitted (hand-added); PRs cited
    in fewer bullets than emitted.

    Once the release date has been set (by finalize), the structure policy
    is also enforced, as errors: no placeholder ("* None"-only) subsections
    and no "* None" beside real items. Before then, the template scaffolding
    is expected and only counted in the report.
    """
    errors, warnings, report = [], [], []
    lines = text.split("\n")
    final = not is_undated(text)
    scaffolding = 0
    cited = cited_prs(text)
    emitted = parse_emitted(text)
    omitted = parse_omitted(text)
    if emitted is None:
        warnings.append(
            "No 'Emitted by relnotes' record; PR accounting skipped. "
            "(Run --action=update once to create it.)"
        )
    else:
        # Only PR numbers can be cited; commits without a PR are skipped.
        emitted = {k: v for k, v in emitted.items() if k.isdigit()}
        dropped = set(emitted) - set(cited) - omitted
        if dropped:
            errors.append(
                "PRs emitted by relnotes but cited nowhere (add them back, "
                "or list them on an 'Intentionally omitted:' line): "
                + " ".join(sorted(dropped, key=int))
            )
        added = set(cited) - set(emitted)
        if added:
            warnings.append(
                "PRs cited but never emitted by relnotes (hand-added?): "
                + " ".join(sorted(added, key=int))
            )
        fewer = [
            f"#{n} {emitted[n]}->{cited[n]}"
            for n in sorted(emitted, key=int)
            if 0 < cited.get(n, 0) < emitted[n]
        ]
        if fewer:
            warnings.append(
                "PRs cited in fewer bullets than emitted (confirm intended): "
                + ", ".join(fewer)
            )
    inline_all = set(_INLINE.findall(text))
    defs = set(_DEFN.findall(text))
    if inline_all - defs:
        errors.append(
            "Inline links without definitions: "
            + " ".join(sorted(inline_all - defs, key=int))
        )
    if defs - inline_all:
        errors.append(
            "Unused link definitions: "
            + " ".join(sorted(defs - inline_all, key=int))
        )

    expected = template_structure(template_text)
    seen = []
    for heading, body in _sections(lines):
        if heading is None:
            continue
        norm = _VERSION.sub("vX", heading)
        seen.append(norm)
        if norm not in expected:
            if heading.startswith(("# ", "## ")):
                errors.append(f"Unexpected heading: {heading}")
            continue
        blocks = _subsection_blocks(body)
        labels = [b[0] for b in blocks if b[0]]
        if labels and not expected[norm]:
            errors.append(f"{heading}: has subsections the template lacks")
        has_anchor = any("<relnotes for" in x for x in body)
        if has_anchor and not _bullets(body):
            errors.append(f"{heading}: empty (needs '* None')")
        unpolished = 0
        for label, block in blocks:
            real = _real(block)
            nones = len(_bullets(block)) - len(real)
            if label and not real:
                scaffolding += 1
                if final:
                    errors.append(f"{heading} / {label}: empty subsection")
            elif label is None and real and nones and final:
                errors.append(f"{heading}: stray '* None' beside items")
            unpolished += sum(
                1
                for x in real
                if x.startswith("* [") and ("TBD" in x or "DEP-CHECK" in x)
            )
        n = len(_real(body))
        if n or unpolished:
            report.append(
                f"  {heading.lstrip('# ')}: {n}"
                + (f"  ({unpolished} unpolished)" if unpolished else "")
            )
    missing = [h for h in expected if h not in seen]
    if missing:
        errors.append("Missing headings: " + "; ".join(missing))
    if not final:
        report.append(
            f"  (Release date not yet set; {scaffolding} empty template "
            "subsections remain. --action=finalize sets the date and applies "
            "the structure policy at the end.)"
        )
    return errors, warnings, report


_DATE_PLACEHOLDER = "date: 2099-12-31"
_RELEASED_PLACEHOLDER = "released: YYYY-MM-DD"


def is_undated(text):
    """Returns True iff the notes still have the template's date
    placeholders (i.e., finalize has not yet been run)."""
    lines = text.split("\n")
    return _DATE_PLACEHOLDER in lines or _RELEASED_PLACEHOLDER in lines


def finalize(text, release_date):
    """The last edit before the release: sets the release date and applies
    the release notes structure policy. This is NOT meant to be run while the
    notes are still being polished; the template's empty subsections are
    useful scaffolding until the end.

    * The template's "date: 2099-12-31" and "released: YYYY-MM-DD" lines are
      set to `release_date` (a "YYYY-MM-DD" string).
    * Every top-level section stays.
    * A "New features" or "Fixes" subsection with no real items is removed.
    * A section left with no items at all gets exactly one "* None".
    * A "* None" beside real items is removed.
    """
    if not re.fullmatch(r"\d{4}-\d{2}-\d{2}", release_date):
        raise ValueError(f"Bad release date {release_date!r}; use YYYY-MM-DD")
    lines = text.split("\n")
    if _DATE_PLACEHOLDER not in lines or _RELEASED_PLACEHOLDER not in lines:
        raise ValueError(
            "The notes do not have the template's date placeholders; "
            "has finalize already been run?"
        )
    lines = [
        f"date: {release_date}"
        if x == _DATE_PLACEHOLDER
        else f"released: {release_date}"
        if x == _RELEASED_PLACEHOLDER
        else x
        for x in lines
    ]
    out = []
    for heading, body in _sections(lines):
        if heading is not None:
            out.append(heading)
        if heading is None or heading.startswith("# Notes"):
            out.extend(body)
            continue
        blocks = _subsection_blocks(body)
        has_subsections = any(label for label, _ in blocks)
        if not has_subsections and not _real(body):
            out.extend(body)
            continue
        new_body = []
        any_real = False
        for label, block in blocks:
            real = _real(block)
            if label and not real:
                continue
            any_real = any_real or bool(real)
            if label:
                new_body.append(label)
            new_body.extend(
                x for x in block if x.strip() != "* None" or not real
            )
        if not any_real:
            # Keep the leading part (anchor comment) and add a single None.
            lead = [x for x in blocks[0][1] if x.strip() != "* None"]
            while lead and lead[-1] == "":
                lead.pop()
            new_body = lead + ["", "* None", ""]
        # Collapse runs of blank lines.
        collapsed = []
        for x in new_body:
            if x == "" and collapsed and collapsed[-1] == "":
                continue
            collapsed.append(x)
        if collapsed and collapsed[-1] != "":
            collapsed.append("")
        out.extend(collapsed)
    return "\n".join(out)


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


def is_public_api_file(filename):
    """Heuristic: does changing this file possibly change public API?"""
    f = filename
    if re.search(r"(/test/|/dev/|test_utilities/|/benchmarking/)", f):
        return False
    if f.startswith("bindings/pydrake/"):
        return f.endswith((".py", ".cc", ".h"))
    if f.startswith(("tools/", "doc/", "examples/", "tutorials/")):
        return False
    if f.endswith(".h"):
        return not re.search(r"(_internal\.h$|/internal/)", f)
    return False
