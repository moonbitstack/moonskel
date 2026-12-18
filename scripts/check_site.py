"""Static checks for the docs site.

Verifies that every page carries the shared papercraft chrome (nav, GitHub links, favicon,
theme bootstrap), that local links resolve, that the CSS follows the scrollbar and corner rules,
that the compiled engine is present and exports every function the pages import, and that the API
page lists every public item from the packages' pkg.generated.mbti files.

Usage: python3 scripts/check_site.py
"""

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DOCS = ROOT / "docs"
PAGES = ["index.html", "guide.html", "api.html", "demo.html"]
REQUIRED_ASSETS = [
    "assets/site.css",
    "assets/site.js",
    "assets/paper.js",
    "assets/logo.svg",
    "assets/logo-chain.svg",
    "engine/moonskel.js",
]
GITHUB = "https://github.com/moonbitstack/moonskel"
errors = []


def fail(msg):
    errors.append(msg)


def check_pages():
    for name in PAGES:
        path = DOCS / name
        if not path.exists():
            fail(f"{name}: missing page")
            continue
        text = path.read_text(encoding="utf-8")
        if not text.startswith("<!DOCTYPE html>"):
            fail(f"{name}: missing doctype")
        if '<html lang="en">' not in text:
            fail(f"{name}: missing <html lang=en>")
        for needle, label in [
            ('<meta charset="utf-8">', "charset"),
            ('name="viewport"', "viewport"),
            ("<title>", "title"),
            ('rel="icon" href="data:image/svg+xml,', "favicon data uri"),
            ("xmlns='http://www.w3.org/2000/svg'", "favicon xmlns with single quotes"),
            ('rel="stylesheet" href="assets/site.css"', "stylesheet link"),
            ('src="assets/site.js"', "site script"),
            ('aria-controls="settings"', "settings button"),
            ('id="tz-select"', "timezone select"),
            ('data-theme-btn="scheduled"', "scheduled theme control"),
        ]:
            if needle not in text:
                fail(f"{name}: missing {label}")
        if "ms-theme" not in text:
            fail(f"{name}: missing early theme bootstrap")
        for target in ["index.html", "guide.html", "api.html", "demo.html"]:
            if f'href="{target}"' not in text:
                fail(f"{name}: navigation link to {target} missing")
        if text.count(GITHUB) < 2:
            fail(f"{name}: GitHub link must appear in the header and the footer")
        if "aria-current=\"page\"" not in text:
            fail(f"{name}: no active navigation marker")
        # every relative href/src must resolve inside docs/
        for attr in re.findall(r'(?:href|src)="([^"]+)"', text):
            if attr.startswith(("http://", "https://", "data:", "mailto:", "#")):
                continue
            rel = attr.split("#", 1)[0].split("?", 1)[0]
            if not rel:
                continue
            if not (DOCS / rel).exists():
                fail(f"{name}: broken local reference {attr!r}")
        # no inline hand-written fallbacks for the engine
        if name in ("index.html", "demo.html"):
            if "./engine/moonskel.js" not in text:
                fail(f"{name}: does not import the compiled engine")
        for flag in ["TODO", "FIXME", "CHANGE-ME"]:
            if flag in text:
                fail(f"{name}: contains {flag}")


def brace_blocks(css, start):
    """Given the index of an opening brace, return the index just past its matching close."""
    depth = 0
    for i in range(start, len(css)):
        ch = css[i]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return i + 1
    return len(css)


def check_css():
    css_path = DOCS / "assets" / "site.css"
    css = css_path.read_text(encoding="utf-8")

    # scrollbar-width / scrollbar-color are only legal inside @supports not selector(::-webkit-scrollbar)
    allowed = []
    for m in re.finditer(r"@supports\s+not\s+selector\(::-webkit-scrollbar\)\s*\{", css):
        allowed.append((m.start(), brace_blocks(css, m.end() - 1)))
    for prop in ("scrollbar-width", "scrollbar-color"):
        for m in re.finditer(prop, css):
            pos = m.start()
            if not any(lo <= pos < hi for lo, hi in allowed):
                line = css[:pos].count("\n") + 1
                fail(f"site.css:{line}: {prop} outside the @supports not selector(::-webkit-scrollbar) guard")

    # no single-side border (left/top) combined with a rounded corner in the same rule
    for m in re.finditer(r"([^{}]+)\{([^{}]*)\}", css):
        selector, body = m.group(1), m.group(2)
        side = False
        for decl in body.split(";"):
            if ":" not in decl:
                continue
            prop, val = decl.split(":", 1)
            if prop.strip() in ("border-left", "border-top") and val.strip() not in ("0", "0px", "none"):
                side = True
        if side:
            radius = re.search(r"border-radius\s*:\s*([^;]+)", body)
            if radius and radius.group(1).strip() not in ("0", "0px"):
                # a top border on a full-width band with rounded corners is still a single-side bar
                line = css[: m.start()].count("\n") + 1
                fail(f"site.css:{line}: single-side border with border-radius on {selector.strip()[:40]!r}")

    # ligatures off for form controls as well as html
    if "font-variant-ligatures: no-contextual" not in css:
        fail("site.css: missing font-variant-ligatures: no-contextual")

    # selection guards
    for needle in ("user-select: none", "user-select: text", "prefers-reduced-motion"):
        if needle not in css:
            fail(f"site.css: missing {needle}")

    # custom scrollbars: webkit rules exist and at-top hides the thumb
    for needle in ("::-webkit-scrollbar", "html.at-top::-webkit-scrollbar-thumb", "pre::-webkit-scrollbar"):
        if needle not in css:
            fail(f"site.css: missing custom scrollbar rule {needle}")


def check_engine():
    engine = DOCS / "engine" / "moonskel.js"
    if not engine.exists():
        fail("engine/moonskel.js is missing (build it with moon build --target js --release src/examples/browser)")
        return
    js = engine.read_text(encoding="utf-8")
    wanted = set()
    for name in ("index.html", "demo.html"):
        text = (DOCS / name).read_text(encoding="utf-8")
        for m in re.finditer(r'import\s*\{([^}]+)\}\s*from\s*["\']\./engine/moonskel\.js["\']', text):
            for item in m.group(1).split(","):
                item = item.strip()
                if item:
                    wanted.add(item)
    if not wanted:
        fail("no page imports found for engine/moonskel.js")
    for name in sorted(wanted):
        if not re.search(rf"export\s*\{{[^}}]*\bas\s+{re.escape(name)}\b", js) and not re.search(rf"export\s+function\s+{re.escape(name)}\b", js):
            fail(f"engine/moonskel.js does not export {name!r} used by the pages")
    # the engine must be the compiled bundle, not a stub
    if len(js) < 5000:
        fail("engine/moonskel.js looks too small to be the compiled library")
    print(f"engine: {len(wanted)} exported helpers checked: {', '.join(sorted(wanted))}")


def check_api():
    api_path = DOCS / "api.html"
    if not api_path.exists():
        fail("api.html is missing")
        return
    api = api_path.read_text(encoding="utf-8")
    count = 0
    for mbti in sorted((ROOT / "src").rglob("pkg.generated.mbti")):
        rel = mbti.relative_to(ROOT / "src").as_posix()
        if "examples" in rel.split("/"):
            continue
        text = mbti.read_text(encoding="utf-8")
        pkg = "moonskel" if "/" not in rel else rel.split("/", 1)[0]
        if f'id="pkg-{pkg}"' not in api:
            fail(f"api.html: package section {pkg} missing")
        for line in text.splitlines():
            s = line.strip()
            m = re.match(r"pub(?:\([a-z]+\))?\s+fn\s+([A-Za-z0-9_]+(?:::[A-Za-z0-9_]+)?)", s)
            if m:
                name = m.group(1)
                anchor = "api-" + pkg + "-" + name.replace("::", "-")
                if f'id="{anchor}"' not in api:
                    fail(f"api.html: missing function/method {pkg}:{name}")
                count += 1
                continue
            m = re.match(r"pub(?:\([a-z]+\))?\s+(?:struct|enum|trait)\s+([A-Za-z0-9_]+)", s)
            if m:
                name = m.group(1)
                anchor = "api-" + pkg + "-" + name
                if f'id="{anchor}"' not in api:
                    fail(f"api.html: missing type {pkg}:{name}")
                count += 1
    print(f"api: {count} public items present in api.html")


def main():
    for rel in REQUIRED_ASSETS:
        if not (DOCS / rel).exists():
            fail(f"missing asset docs/{rel}")
    for page in PAGES:
        pass
    check_pages()
    check_css()
    check_engine()
    check_api()

    guide = (DOCS / "guide.html").read_text(encoding="utf-8")
    n_blocks = len(re.findall(r'<pre\b[^>]*data-lang="mbt"', guide))
    if n_blocks < 6:
        fail(f"guide.html: expected at least 6 MoonBit blocks, found {n_blocks}")
    if not (DOCS / "skills" / "moonskel" / "SKILL.md").exists():
        fail("docs/skills/moonskel/SKILL.md is missing")

    if errors:
        print("check_site: FAILED", file=sys.stderr)
        for e in errors:
            print("  - " + e, file=sys.stderr)
        return 1
    print(f"check_site: OK · {len(PAGES)} pages · {n_blocks} guide snippets · css guards · engine · api")
    return 0


if __name__ == "__main__":
    sys.exit(main())
