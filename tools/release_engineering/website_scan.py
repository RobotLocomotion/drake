"""Offline helpers for check_website: scan downloaded / rendered HTML."""

import html
import json
import re

_PROBLEM = re.compile(
    r"Traceback|\b\w*Error\b(?!\s*as\b)|\w*Warning\b|\bERROR\b"
)
_RAW_TEX = re.compile(
    r"\$\$?[^$\n]{1,60}\$\$?|\\(?:frac|begin|mathbf|sum|left|right|dot)\b"
)


def strip_style_and_script(page):
    """Removes <style> and <script> elements (whose text contains words like
    "Traceback" and "merror" that would otherwise look like problems)."""
    return re.sub(r"<(script|style)[\s\S]*?</\1>", "", page)


def visible_text(page):
    stripped = strip_style_and_script(page)
    return html.unescape(re.sub(r"<[^>]+>", " ", stripped))


def count_pydrake_modules(index_html):
    return len(set(re.findall(r'href="pydrake\.[a-z_]+\.html"', index_html)))


def count_doxygen_topics(topics_html):
    return len(set(re.findall(r'href="group__[a-z_0-9]+\.html"', topics_html)))


def count_doxygen_classes(annotated_html):
    """Counts the distinct class and struct pages linked from the doxygen
    class list (namespaces and repeated links are not counted)."""
    return len(
        set(
            re.findall(
                r'class="el" href="((?:class|struct)[^"#]+\.html)',
                annotated_html,
            )
        )
    )


def tutorial_pages(index_html):
    return sorted(set(re.findall(r'href="\./([a-z_0-9]+)\.html"', index_html)))


def scan_rendered(dom):
    """Scans a post-JavaScript DOM dump. Returns a dict with: formulas
    (rendered MathJax count), mathjax_errors, raw_tex (list), problems
    (sorted distinct problem words in visible text)."""
    formulas = len(re.findall(r'class="MathJax(?:_Display)?"', dom))
    stripped = strip_style_and_script(dom)
    errors = len(
        re.findall(r'class="[^"]*\b(?:merror|MathJax_Error)\b', stripped)
    )
    text = visible_text(dom)
    return dict(
        formulas=formulas,
        mathjax_errors=errors,
        raw_tex=_RAW_TEX.findall(text),
        problems=sorted({m.group(0) for m in _PROBLEM.finditer(text)}),
    )


def notebook_formulas(notebook_json):
    """Returns the $...$ and $$...$$ formulas in a notebook's markdown."""
    cells = json.loads(notebook_json)["cells"]
    md = "\n".join(
        "".join(c["source"]) for c in cells if c["cell_type"] == "markdown"
    )
    found = re.findall(r"\$\$([\s\S]+?)\$\$|\$([^$\n]+)\$", md)
    return [(a or b).strip() for a, b in found]


def unmatched_formulas(notebook_json, dom):
    """Returns the notebook formulas that have no rendered counterpart (a
    MathJax <script type="math/tex"> with the same source) in the DOM."""
    rendered = re.findall(
        r'<script type="math/tex[^"]*"[^>]*>([\s\S]*?)</script>', dom
    )

    def norm(x):
        return re.sub(r"\s+", "", html.unescape(x))

    have = {norm(x) for x in rendered}
    return [x for x in notebook_formulas(notebook_json) if norm(x) not in have]


def compare_to_baseline(old, new):
    """Compares two check_website summaries (dicts with pydrake_modules,
    doxygen_topics, doxygen_classes, and tutorials: {page: {formulas,
    problems}}). Returns (problems, notes): problems are regressions worth
    investigating; notes are other changes, for information."""
    problems, notes = [], []
    for key in ("pydrake_modules", "doxygen_topics", "doxygen_classes"):
        a, b = old.get(key), new.get(key)
        if a is not None and b is not None and a != b:
            text = f"{key}: {a} -> {b}"
            if key == "pydrake_modules" and b < a:
                problems.append(text)
            else:
                notes.append(text)
    old_pages = old.get("tutorials", {})
    new_pages = new.get("tutorials", {})
    for page in sorted(set(old_pages) - set(new_pages)):
        problems.append(f"tutorial {page}: no longer present")
    for page in sorted(set(new_pages) - set(old_pages)):
        notes.append(f"tutorial {page}: new")
    for page in sorted(set(old_pages) & set(new_pages)):
        a, b = old_pages[page], new_pages[page]
        added = sorted(set(b.get("problems", [])) - set(a.get("problems", [])))
        if added:
            problems.append(f"tutorial {page}: new output text {added}")
        if a.get("formulas", 0) and not b.get("formulas", 0):
            problems.append(f"tutorial {page}: formulas no longer render")
        elif a.get("formulas") != b.get("formulas"):
            notes.append(
                f"tutorial {page}: formulas {a.get('formulas')} -> "
                f"{b.get('formulas')}"
            )
        gone = sorted(set(a.get("problems", [])) - set(b.get("problems", [])))
        if gone:
            notes.append(f"tutorial {page}: output text gone {gone}")
    return problems, notes
