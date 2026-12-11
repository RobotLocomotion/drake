"""Checks the drake.mit.edu documentation for regressions before a release
(release playbook, "Prior to release" step 9). Read-only.

- Python API: the module index lists every pydrake package.
- C++ API: reports the number of topics and classes.
- Tutorials: renders every tutorial with headless Chrome (so MathJax runs),
  then reports per page the number of rendered formulas, MathJax errors, raw
  TeX left in the text, and error/warning words in the output; and checks
  that every formula in the source notebook was rendered.

With --baseline=FILE (a JSON file outside the source tree), it compares
these results with the ones saved there earlier (typically, at the previous
release): a missing pydrake module or tutorial, new error/warning text in a
tutorial's output, or a tutorial whose formulas stopped rendering counts as
a problem; other changes (e.g., the number of classes) are listed for
information. Add --save_baseline to then save this run's results to that
file, so the next release compares against this one. (Leave it off for
dry runs and rehearsals, so they don't replace the real baseline.)

A person should still glance at a few pages; this catches what can be
counted.

Usage (needs google-chrome or chromium for the tutorial rendering):

  bazel run //tools/release_engineering:check_website -- \
      --work_dir=/tmp/drake-website-check \
      --baseline=$HOME/.config/drake_release/website_baseline.json \
      --save_baseline
"""

import argparse
import json
from pathlib import Path
import shutil
import subprocess
import sys
import urllib.request

from tools.release_engineering import website_scan

_SITE = "https://drake.mit.edu"


def _fetch(url):
    with urllib.request.urlopen(url, timeout=60) as f:
        return f.read().decode("utf-8", errors="replace")


def _find_chrome():
    for name in ("google-chrome", "chromium", "chromium-browser"):
        path = shutil.which(name)
        if path:
            return path
    return None


def _render(chrome, url, profile_dir):
    return subprocess.run(
        [
            chrome,
            "--headless=new",
            "--disable-gpu",
            "--no-sandbox",
            f"--user-data-dir={profile_dir}",
            "--virtual-time-budget=20000",
            "--dump-dom",
            url,
        ],
        capture_output=True,
        text=True,
        timeout=180,
        # Chrome can exit nonzero after dumping a usable DOM; an empty
        # result is treated as a render failure by the caller.
        check=False,
    ).stdout


def main():
    parser = argparse.ArgumentParser(
        prog="check_website",
        description=__doc__,
        formatter_class=argparse.RawTextHelpFormatter,
    )
    parser.add_argument(
        "--work_dir",
        required=True,
        help="Empty scratch directory for the Chrome profile",
    )
    parser.add_argument(
        "--baseline",
        help="JSON file of earlier results, to compare against",
    )
    parser.add_argument(
        "--save_baseline",
        action="store_true",
        help="Save this run's results to the --baseline file",
    )
    args = parser.parse_args()
    if args.save_baseline and not args.baseline:
        parser.error("--save_baseline requires --baseline")
    drake_root = Path(__file__).resolve().parent.parent.parent
    work = Path(args.work_dir)
    work.mkdir(parents=True, exist_ok=True)
    problems = []
    summary = dict(tutorials={})

    # Python API.
    n_modules = website_scan.count_pydrake_modules(
        _fetch(f"{_SITE}/pydrake/index.html")
    )
    packages = sorted(
        p.name
        for p in (drake_root / "bindings/pydrake").iterdir()
        if p.is_dir() and p.name not in ("test", "__pycache__")
    )
    print(f"pydrake index: {n_modules} modules; source packages: {packages}")
    summary["pydrake_modules"] = n_modules
    index_html = _fetch(f"{_SITE}/pydrake/index.html")
    missing = [p for p in packages if f"pydrake.{p}.html" not in index_html]
    if missing:
        problems.append(f"pydrake index lacks: {missing}")

    # C++ API.
    topics = website_scan.count_doxygen_topics(
        _fetch(f"{_SITE}/doxygen_cxx/topics.html")
    )
    classes = website_scan.count_doxygen_classes(
        _fetch(f"{_SITE}/doxygen_cxx/annotated.html")
    )
    print(f"doxygen: {topics} topics, {classes} classes")
    summary["doxygen_topics"] = topics
    summary["doxygen_classes"] = classes
    if topics == 0 or classes == 0:
        problems.append("doxygen index looks empty")

    # Tutorials.
    pages = website_scan.tutorial_pages(_fetch(f"{_SITE}/tutorials/index.html"))
    notebooks = sorted(
        p.stem
        for p in (drake_root / "tutorials").glob("*.ipynb")
        if p.stem != "index"
    )
    print(f"tutorials: {len(pages)} linked, {len(notebooks)} notebooks")
    if sorted(pages) != notebooks:
        problems.append(
            f"tutorial index vs notebooks differ: "
            f"{sorted(set(pages) ^ set(notebooks))}"
        )
    chrome = _find_chrome()
    if chrome is None:
        print("No Chrome/Chromium found; skipping tutorial rendering.")
    else:
        print(f"{'page':42} {'math':>5} {'mjerr':>5} {'rawTeX':>6}  output")
        for page in pages:
            dom = _render(
                chrome, f"{_SITE}/tutorials/{page}.html", work / "profile"
            )
            if not dom:
                problems.append(f"{page}: render failed")
                continue
            r = website_scan.scan_rendered(dom)
            summary["tutorials"][page] = dict(
                formulas=r["formulas"], problems=r["problems"]
            )
            print(
                f"{page:42} {r['formulas']:5d} {r['mathjax_errors']:5d} "
                f"{len(r['raw_tex']):6d}  {', '.join(r['problems'])}"
            )
            if r["mathjax_errors"] or r["raw_tex"]:
                problems.append(f"{page}: MathJax problems")
            notebook = drake_root / "tutorials" / f"{page}.ipynb"
            if notebook.exists():
                lost = website_scan.unmatched_formulas(
                    notebook.read_text(), dom
                )
                if lost:
                    problems.append(f"{page}: formulas not rendered: {lost}")
        print(
            "(The output column lists error/warning words seen in the page; "
            "with --baseline, only words new since the last run are "
            "problems.)"
        )

    if args.baseline:
        path = Path(args.baseline).expanduser()
        if path.exists():
            old = json.loads(path.read_text())
            new_problems, notes = website_scan.compare_to_baseline(old, summary)
            problems.extend(f"vs. baseline: {x}" for x in new_problems)
            print()
            print(f"Changes since the baseline ({path}):")
            print("\n".join(f"  {x}" for x in new_problems + notes) or "  none")
        else:
            print(f"No baseline at {path} yet.")
        if args.save_baseline and chrome is not None:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(summary, indent=2, sort_keys=True))
            print(f"Saved this run's results to {path}.")
        elif args.save_baseline:
            print("Not saving the baseline: the tutorials weren't rendered.")

    print()
    if problems:
        print("PROBLEMS:")
        for p in problems:
            print(f"  - {p}")
        sys.exit(1)
    print("No problems found.")


if __name__ == "__main__":
    main()
