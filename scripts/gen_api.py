"""Generate docs/api.html from the packages' pkg.generated.mbti files and the `///` docs in src/.

Usage: python3 scripts/gen_api.py
The output is deterministic (LF newlines, no timestamps) so CI can rerun it and check `git diff`.
"""

import html
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "docs" / "api.html"

PACKAGES = [
    ("moonskel", "", "Entry points that tie the packages together: solve IK with any solver, run forward kinematics, skin one vertex and solve a planar two-bone arm."),
    ("spec", "spec", "The contracts: TRS transforms, bones, skeletons, bone masks, keyframes, clips, poses, configs and open traits (`IkSolver`, `BlendNode`, `GroundCast`)."),
    ("sample", "sample", "Quaternion SLERP, clip sampling, 48-bit SOA compressed tracks, sampling cursor, root motion, dual-mode `SkinPalette`, humanoid retargeting and `AnimStateMachine`."),
    ("blend", "blend", "Additive and bone-mask layered pose blending, composable `BlendTree`, 1D `BlendSpace1D` and 2D Bowyer-Watson `DelaunayBlendSpace`."),
    ("fsm", "fsm", "Parameter-driven `AnimFsm` with `SyncGroup` phase alignment, wrap-aware `AnimNotify` events and quintic polynomial `Inertializer`."),
    ("ik", "ik", "Analytical 2D and 3D pole-target two-bone IK, multi-bone `solve_aim_ik`, limit-aware `FabrikSolver`/`CcdSolver` and ground-cast `FootPlantSolver`."),
    ("spring", "spring", "Verlet secondary-motion `SpringChain`/`SpringWorld` aligned with `VRMC_springBone-1.0` plus sphere, capsule and plane colliders."),
    ("d2", "d2", "Planar 2D bones with scale/shear, draw-order `Slot2D`, two-bone IK, weighted `Mesh2D` with FFD and `DragonBones` JSON loader."),
    ("laws", "laws", "Executable Z3 proof laws checked with `moon prove src/laws`."),
]

FAVICON = (
    "data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 64 64'%3E%3Crect width='64' height='64' rx='10' fill='%23241610'/%3E%3Cg stroke='%234a2c22' stroke-width='3'%3E%3Cpath d='M32 18V8M32 46V56M22 49L12 55M42 49L52 55'/%3E%3Cpath d='M14 18a20 20 0 0 1 10-8' fill='none' stroke='%23e6b75e' stroke-width='4'/%3E%3Cpath d='M40 10a20 20 0 0 1 10 8' fill='none' stroke='%23e6b75e' stroke-width='4'/%3E%3Ccircle cx='32' cy='32' r='12' fill='%23b04f2f'/%3E%3Ccircle cx='32' cy='18' r='6' fill='%23b04f2f'/%3E%3Ccircle cx='22' cy='49' r='6' fill='%23b04f2f'/%3E%3Ccircle cx='42' cy='49' r='6' fill='%23b04f2f'/%3E%3Ccircle cx='32' cy='32' r='5' fill='%23d9a441'/%3E%3Ccircle cx='32' cy='18' r='2.5' fill='%23d9a441'/%3E%3Ccircle cx='22' cy='49' r='2.5' fill='%23d9a441'/%3E%3Ccircle cx='42' cy='49' r='2.5' fill='%23d9a441'/%3E%3C/g%3E%3C/svg%3E"
)

EARLY_THEME = """<script>
(() => {
  try {
    const stored = sessionStorage.getItem("ms-theme");
    const query = new URLSearchParams(location.search).get("theme");
    const pref = (stored === "light" || stored === "dark" || stored === "scheduled") ? stored
      : ((query === "light" || query === "dark" || query === "scheduled") ? query : "system");
    const tz = sessionStorage.getItem("ms-tz") || Intl.DateTimeFormat().resolvedOptions().timeZone;
    let dark;
    if (pref === "dark") dark = true;
    else if (pref === "light") dark = false;
    else if (pref === "scheduled") {
      const hour = Number(new Intl.DateTimeFormat("en-GB", { timeZone: tz, hour: "2-digit", hour12: false }).format(new Date()));
      dark = hour < 7 || hour >= 19;
    } else dark = matchMedia("(prefers-color-scheme: dark)").matches;
    document.documentElement.dataset.theme = dark ? "dark" : "light";
  } catch (err) {
    document.documentElement.dataset.theme = "light";
  }
})();
</script>
<script src="assets/site.js" defer></script>"""

HEADER = """  <header class="top">
    <div class="top-in">
      <a class="brand" href="index.html" title="moonskel">
        <img class="brand-mark" src="assets/logo.svg" data-src-hub="assets/logo.svg" data-src-chain="assets/logo-chain.svg" width="36" height="36" alt="">
        <span class="word">moonskel</span>
      </a>
      <nav class="tabs" aria-label="Site">
        <a href="index.html" data-i18n="nav.home">Home</a>
        <a href="guide.html" data-i18n="nav.guide">Guide</a>
        <a href="api.html" aria-current="page" data-i18n="nav.api">API</a>
        <a href="demo.html" data-i18n="nav.lab">Lab</a>
      </nav>
      <div class="tools">
        <button class="tool" id="settings-btn" type="button" aria-expanded="false" aria-controls="settings" aria-label="Page settings" data-i18n-aria="tools.label">
          <svg viewBox="0 0 20 20" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" aria-hidden="true"><path d="M3 6h8M14 6h3M3 14h3M9 14h8"/><circle cx="12.5" cy="6" r="2.2" fill="var(--page-light)"/><circle cx="7.5" cy="14" r="2.2" fill="var(--page-light)"/></svg>
        </button>
        <a class="tool gh" href="https://github.com/moonbitstack/moonskel" target="_blank" rel="noopener" aria-label="moonskel on GitHub" data-i18n-aria="gh.label">
          <svg viewBox="0 0 16 16" fill="currentColor" aria-hidden="true"><path d="M8 0C3.58 0 0 3.58 0 8a8 8 0 0 0 5.47 7.59c.4.07.55-.17.55-.38v-1.34c-2.23.48-2.7-1.07-2.7-1.07-.36-.93-.89-1.18-.89-1.18-.73-.5.06-.49.06-.49.81.06 1.23.83 1.23.83.72 1.23 1.88.87 2.34.67.07-.52.28-.87.51-1.07-1.78-.2-3.64-.89-3.64-3.95 0-.87.31-1.59.82-2.15-.08-.2-.36-1.02.08-2.12 0 0 .67-.21 2.2.82a7.6 7.6 0 0 1 4 0c1.53-1.03 2.2-.82 2.2-.82.44 1.1.16 1.92.08 2.12.51.56.82 1.28.82 2.15 0 3.07-1.87 3.75-3.65 3.95.29.25.54.73.54 1.48v2.2c0 .21.15.46.55.38A8 8 0 0 0 16 8c0-4.42-3.58-8-8-8Z"/></svg>
        </a>
      </div>
      <div class="settings" id="settings" hidden>
        <h2 data-i18n="set.title">Paper &amp; ink</h2>
        <p class="sub" data-i18n="set.sub">Saved for this visit only.</p>
        <div class="field">
          <span class="lbl" data-i18n="set.theme">Theme</span>
          <div class="seg" role="group">
            <button type="button" data-theme-btn="system" aria-pressed="true" data-i18n="theme.system">System</button>
            <button type="button" data-theme-btn="light" aria-pressed="false" data-i18n="theme.light">Light</button>
            <button type="button" data-theme-btn="dark" aria-pressed="false" data-i18n="theme.dark">Dark</button>
            <button type="button" data-theme-btn="scheduled" aria-pressed="false" data-i18n="theme.scheduled">Scheduled</button>
          </div>
        </div>
        <div class="field">
          <label class="lbl" for="tz-select" data-i18n="set.tz">Time zone</label>
          <div class="select-wrap"><select class="select" id="tz-select"></select></div>
        </div>
        <div class="field">
          <span class="lbl" data-i18n="set.lang">Language</span>
          <div class="seg" role="group">
            <button type="button" data-locale-btn="en" aria-pressed="true">EN</button>
            <button type="button" data-locale-btn="zh" aria-pressed="false">中文</button>
          </div>
        </div>
      </div>
    </div>
  </header>"""

FOOTER = """  <footer class="foot">
    <div class="wrap foot-in">
      <a class="foot-brand" href="index.html" title="moonskel">
        <img class="brand-mark" src="assets/logo.svg" data-src-hub="assets/logo.svg" data-src-chain="assets/logo-chain.svg" alt="">
        <span>moonskel</span>
      </a>
      <p class="foot-note">Papercraft edition · skeletal rigs, clip sampling, blending and IK in pure MoonBit.</p>
      <div class="foot-links">
        <a href="https://github.com/moonbitstack/moonskel" target="_blank" rel="noopener">GitHub ↗</a>
        <a href="https://mooncakes.io/docs/moonbitstack/moonskel" target="_blank" rel="noopener">mooncakes ↗</a>
        <a href="guide.html">Guide</a>
        <a href="api.html">API</a>
        <a href="demo.html">Lab</a>
      </div>
    </div>
  </footer>"""


def escape(text):
    return html.escape(text, quote=False)


def inline_md(text):
    parts = text.split("`")
    out = []
    for i, part in enumerate(parts):
        if i % 2 == 1:
            out.append(f"<code>{escape(part)}</code>")
        else:
            out.append(escape(part))
    return "".join(out)


def doc_html(lines):
    out = []
    para = []
    items = []

    def flush_para():
        if para:
            out.append("<p>" + inline_md(" ".join(para)) + "</p>")
            para.clear()

    def flush_items():
        if items:
            out.append("<ul>" + "".join("<li>" + inline_md(it) + "</li>" for it in items) + "</ul>")
            items.clear()

    for line in lines:
        s = line.strip()
        if not s:
            flush_para()
            flush_items()
        elif s.startswith("- "):
            flush_para()
            items.append(s[2:])
        else:
            flush_items()
            para.append(s)
    flush_para()
    flush_items()
    return "\n".join(out)


def highlight(sig):
    text = escape(sig)
    text = re.sub(
        r"\b(pub\(all\)|pub\(open\)|pub|fn|struct|trait|impl|for|mut)\b",
        r'<span class="kw">\1</span>',
        text,
    )
    text = re.sub(
        r"\b(Double|Int32|Int64|Bool|String|Unit|Array|Self)\b",
        r'<span class="ty">\1</span>',
        text,
    )
    return text


def collect_docs():
    docs = {}
    src = ROOT / "src"
    for mbt in sorted(src.rglob("*.mbt")):
        rel = mbt.relative_to(src).as_posix()
        if "examples" in rel.split("/") or mbt.name.endswith(("_test.mbt", "_wbtest.mbt")):
            continue
        pkg = "moonskel" if "/" not in rel else rel.split("/", 1)[0]
        if pkg not in {p[0] for p in PACKAGES}:
            continue
        pending = []
        for line in mbt.read_text(encoding="utf-8").splitlines():
            if line == "///|":
                pending = []
            elif line.startswith("///"):
                pending.append(line[3:].lstrip())
            elif line.startswith("#derive") or line.startswith("#alias") or not line.strip():
                continue
            else:
                m = re.match(r"pub(?:\((?:all|open)\))?\s+(?:fn\s+([A-Za-z0-9_]+(?:::[A-Za-z0-9_]+)?)|(struct|enum|suberror|trait)\s+([A-Za-z0-9_]+))", line)
                if m:
                    if m.group(1):
                        key = (pkg, "fn", m.group(1))
                    else:
                        key = (pkg, "type", m.group(3))
                    if pending:
                        docs[key] = pending
                pending = []
    return docs


def parse_mbti(text):
    """Returns a list of entries: {kind, name, section, sig, fields, methods, impls}."""
    lines = text.splitlines()
    entries = []
    section = None
    i = 0
    while i < len(lines):
        raw = lines[i]
        line = raw.strip()
        i += 1
        if not line:
            continue
        if line.startswith("// "):
            label = line[3:].strip()
            if label in ("Values", "Errors", "Types and methods", "Type aliases", "Traits"):
                section = label
            continue
        if section is None:
            continue
        if line.startswith("#derive") or line.startswith("#alias"):
            continue
        if re.match(r"pub(?:\([a-z]+\))?\s+(?:struct|enum|suberror)\s+", line):
            block = [raw.rstrip()]
            while i < len(lines):
                nxt = lines[i]
                block.append(nxt.rstrip())
                i += 1
                if nxt.strip() == "}":
                    break
            m = re.match(r"pub(?:\([a-z]+\))?\s+(?:struct|enum|suberror)\s+([A-Za-z0-9_]+)", line)
            name = m.group(1)
            fields = [b.strip() for b in block[1:-1] if b.strip()]
            entries.append({
                "kind": "type",
                "name": name,
                "section": section,
                "sig": "\n".join(block),
                "fields": fields,
                "methods": [],
                "impls": [],
            })
            continue
        if re.match(r"pub(?:\([a-z]+\))?\s+trait\s+", line):
            block = [raw.rstrip()]
            while i < len(lines):
                nxt = lines[i]
                block.append(nxt.rstrip())
                i += 1
                if nxt.strip() == "}":
                    break
            m = re.match(r"pub(?:\([a-z]+\))?\s+trait\s+([A-Za-z0-9_]+)", line)
            entries.append({
                "kind": "trait",
                "name": m.group(1),
                "section": section,
                "sig": "\n".join(block),
                "fields": [],
                "methods": [],
                "impls": [],
            })
            continue
        if line.startswith("pub impl"):
            m = re.search(r"\bfor\s+([A-Za-z0-9_]+)", line)
            entries.append({
                "kind": "impl",
                "name": m.group(1) if m else line,
                "section": section,
                "sig": line,
                "fields": [],
                "methods": [],
                "impls": [],
            })
            continue
        if line.startswith("pub fn") or line.startswith("pub const") or line.startswith("pub let"):
            sig_lines = [raw.rstrip()]
            depth = line.count("(") - line.count(")")
            while depth > 0 and i < len(lines):
                nxt = lines[i]
                sig_lines.append(nxt.rstrip())
                i += 1
                depth += nxt.count("(") - nxt.count(")")
            sig = " ".join(s.strip() for s in sig_lines)
            m = re.search(r"\bpub fn\s+([A-Za-z0-9_]+(?:::[A-Za-z0-9_]+)?)", sig)
            name = m.group(1) if m else sig
            entries.append({
                "kind": "fn",
                "name": name,
                "section": section,
                "sig": sig,
                "fields": [],
                "methods": [],
                "impls": [],
            })
            continue
        if line.startswith("fn ") or line.startswith("type ") or line.startswith("pub impl") or line.startswith("#"):
            continue
        if line in ("import {", "}") or line.startswith('"') or line.startswith("package "):
            continue
        raise SystemExit(f"gen_api: unparsed mbti line: {line!r}")
    return entries


def build():
    docs = collect_docs()
    nav = []
    body = []
    total = 0
    parsed_pkgs = []

    for short, folder, blurb in PACKAGES:
        mbti_path = ROOT / "src" / (folder + "/" if folder else "") / "pkg.generated.mbti"
        if not mbti_path.exists():
            raise SystemExit(f"gen_api: missing {mbti_path}")
        mbti_text = mbti_path.read_text(encoding="utf-8")
        mod_path = re.search(r'^package\s+"([^"]+)"', mbti_text, re.M)
        mod_name = mod_path.group(1) if mod_path else f"moonbitstack/moonskel{('/' + short) if short != 'moonskel' else ''}"
        entries = parse_mbti(mbti_text)

        types = []
        methods = []
        values = []
        impls = [e for e in entries if e["kind"] == "impl"]
        for e in entries:
            if e["kind"] in ("type", "trait"):
                types.append(e)
            elif e["kind"] == "fn":
                if "::" in e["name"]:
                    methods.append(e)
                else:
                    values.append(e)
        for e in methods:
            owner = e["name"].split("::", 1)[0]
            for t in types:
                if t["name"] == owner:
                    t["methods"].append(e)
                    break
            else:
                values.append(e)
        for imp in impls:
            for t in types:
                if t["name"] == imp["name"]:
                    t["impls"].append(imp)
                    break
            else:
                values.append(imp)
        types.sort(key=lambda e: e["name"].lower())
        methods.sort(key=lambda e: e["name"].lower())
        values.sort(key=lambda e: e["name"].lower())

        for e in entries:
            if e["kind"] == "impl":
                continue
            key = (short, "type" if e["kind"] in ("type", "trait") else "fn", e["name"])
            if key not in docs:
                raise SystemExit(f"gen_api: missing /// docs for {short}: {e['name']}")

        count = len(types) + len(methods) + len(values)
        total += count
        parsed_pkgs.append((short, mod_name, blurb, types, methods, values, impls, count))
        nav.append(f'<li><a href="#pkg-{short}"><code>{short}</code><span>{count}</span></a></li>')

    for short, mod_name, blurb, types, methods, values, impls, count in parsed_pkgs:
        parts = [f'<section class="pkg" id="pkg-{short}">']
        parts.append('<div class="pkg-head">')
        parts.append(f'<div class="mod">{escape(mod_name)}</div>')
        parts.append(f"<h2><code>{short}</code></h2>")
        parts.append(f"<p>{inline_md(blurb)}</p>")
        parts.append("</div>")

        def item_html(e):
            anchor = "api-" + short + "-" + e["name"].replace("::", "-")
            out = [f'<article class="api-item" id="{anchor}">']
            out.append(f'<pre class="sig"><code>{highlight(e["sig"])}</code></pre>')
            if e["kind"] == "impl":
                out.append('<div class="doc"><p>Implements the open solver trait for this package.</p></div>')
            else:
                key = (short, "type" if e["kind"] in ("type", "trait") else "fn", e["name"])
                out.append('<div class="doc">')
                out.append(doc_html(docs[key]))
                out.append("</div>")
                chips = []
                if e.get("methods"):
                    links = ", ".join(
                        f'<a href="#api-{short}-{m["name"].replace("::", "-")}"><code>{escape(m["name"].split("::", 1)[1])}</code></a>'
                        for m in e["methods"]
                    )
                    chips.append(f"<span><b>methods</b> {links}</span>")
                if e.get("impls"):
                    chips.append("<span><b>impl</b> " + escape(e["impls"][0]["sig"]) + "</span>")
                if chips:
                    out.append('<div class="members">' + "".join(chips) + "</div>")
            out.append("</article>")
            return "\n".join(out)

        if types:
            parts.append('<div class="api-group"><h3>Types</h3>')
            for t in types:
                parts.append(item_html(t))
                for m in t["methods"]:
                    parts.append(item_html(m))
            parts.append("</div>")
        extra_methods = [m for m in methods if not any(m in t["methods"] for t in types)]
        if extra_methods:
            parts.append('<div class="api-group"><h3>Methods</h3>')
            for m in extra_methods:
                parts.append(item_html(m))
            parts.append("</div>")
        if values:
            heading = "Functions" if all(v["kind"] != "impl" for v in values) else "Values"
            parts.append(f'<div class="api-group"><h3>{heading}</h3>')
            for v in values:
                parts.append(item_html(v))
            parts.append("</div>")
        parts.append("</section>")
        body.append("\n".join(parts))

    body_html = "\n".join(body)
    nav_html = "\n".join(nav)

    page = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>API reference — moonskel</title>
<meta name="description" content="Complete API reference for moonskel: every public type, method, function and trait across moonskel, spec, sample, ik, d2 and laws.">
<link rel="icon" href="{FAVICON}">
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Young+Serif&family=Source+Serif+4:ital,opsz,wght@0,8..60,400;0,8..60,500;0,8..60,600;1,8..60,400;1,8..60,600&family=DM+Mono:wght@400;500&display=swap" rel="stylesheet">
<link rel="stylesheet" href="assets/site.css">
{EARLY_THEME}
</head>
<body>
<div class="sheet">
{HEADER}

  <main>
    <section class="wrap page-head">
      <div class="kicker">API reference · {len(PACKAGES)} packages · {total} entries</div>
      <h1>Every public bone, <em>listed.</em></h1>
      <p>Every type, method, function, trait and impl in the module's <code>pkg.generated.mbti</code> files, with the documentation comments from the source. Generated by <code>scripts/gen_api.py</code>; do not edit by hand.</p>
    </section>

    <div class="wrap api-layout">
      <aside class="api-nav" aria-label="Packages">
        <span class="lbl">Packages</span>
        <ul>
{nav_html}
        </ul>
      </aside>
      <div class="api-body">
{body_html}
      </div>
    </div>
  </main>

{FOOTER}
</div>
</body>
</html>
"""
    OUT.write_text(page, encoding="utf-8", newline="\n")
    print(f"gen_api: wrote {OUT.relative_to(ROOT).as_posix()} · {len(PACKAGES)} packages · {total} entries")
    return 0


if __name__ == "__main__":
    sys.exit(build())
