"""Static checks for the moonphys journal site under docs/.

Run from the repository root:

    python scripts/check_site.py

The checker verifies the five-piece structure, per-page chrome, the CSS
interaction contract (custom scrollbars, selection policy, no rounded side
rules), the browser-glue wiring, and that docs/api.html lists every public
name declared by every package interface.
"""
import pathlib
import re
import sys
import urllib.parse

ROOT = pathlib.Path(__file__).resolve().parent.parent
DOCS = ROOT / "docs"
PAGES = ["index.html", "guide.html", "api.html", "demo.html"]
PACKAGES = ["src", "src/spec", "src/p2d", "src/p3d", "src/drivers/wgpu", "src/laws"]

errors = []
notes = []


def fail(message):
    errors.append(message)


def ok(message):
    notes.append(message)


def read(path):
    return path.read_text(encoding="utf-8")


# ---------------------------------------------------------------------------
# 1. Five-piece structure
# ---------------------------------------------------------------------------
for rel in PAGES + ["assets/site.css", "assets/site.js", "assets/demo.js", "assets/logo.svg"]:
    if not (DOCS / rel).is_file():
        fail(f"missing docs/{rel}")
if not (DOCS / "skills" / "moonphys" / "SKILL.md").is_file():
    fail("missing docs/skills/moonphys/SKILL.md")
ok(f"checked {len(PAGES)} pages and shared assets")

# ---------------------------------------------------------------------------
# 2. Per-page chrome and links
# ---------------------------------------------------------------------------
anchor_cache = {}
for name in PAGES:
    path = DOCS / name
    if not path.is_file():
        continue
    text = read(path)
    anchor_cache[name] = set(re.findall(r'\bid="([^"]+)"', text))
    if not text.lower().startswith("<!doctype html>"):
        fail(f"{name}: missing doctype")
    if not re.search(r'<html lang="en">', text):
        fail(f"{name}: html element must default to lang=\"en\"")
    if not re.search(r'<meta name="viewport"', text):
        fail(f"{name}: missing viewport meta")
    icon = re.search(r'<link rel="icon" type="image/svg\+xml" href="([^"]+)">', text)
    if not icon:
        fail(f"{name}: missing svg data-URI favicon")
    else:
        href = icon.group(1)
        if not href.startswith("data:image/svg+xml,"):
            fail(f"{name}: favicon is not an svg data URI")
        else:
            raw = href.split(",", 1)[1]
            decoded = urllib.parse.unquote(raw)
            if "#" in raw:
                fail(f"{name}: favicon data URI has a raw '#' (it truncates to a fragment)")
            if "xmlns='http://www.w3.org/2000/svg'" not in decoded:
                fail(f"{name}: favicon data URI must carry xmlns in single quotes")
            if '"' in decoded.split("xmlns=", 1)[1][:40]:
                fail(f"{name}: favicon attributes must use single quotes")
            if not decoded.startswith("<svg ") or not decoded.endswith("</svg>"):
                fail(f"{name}: favicon data URI must decode to one complete svg document")
    if 'href="assets/site.css"' not in text:
        fail(f"{name}: does not link assets/site.css")
    if 'src="assets/site.js"' not in text:
        fail(f"{name}: does not load assets/site.js")
    for target in ("index.html", "guide.html", "api.html", "demo.html"):
        if target == name:
            if f'href="{target}" aria-current="page"' not in text:
                fail(f"{name}: active link missing aria-current")
        elif f'href="{target}"' not in text:
            fail(f"{name}: missing navigation link to {target}")
    gh = "https://github.com/moonbitstack/moonphys"
    if text.count(gh) < 2:
        fail(f"{name}: repository link must appear in header and footer")
    if "data-zh=" not in text:
        fail(f"{name}: no translatable zh strings found")
    if "CHANGE-ME" in text or "TODO" in text:
        fail(f"{name}: template leftovers found")

    # Internal href resolution.
    for m in re.finditer(r'href="([^"#][^"]*)"', text):
        href = m.group(1)
        if href.startswith(("http://", "https://", "mailto:", "data:")):
            continue
        path_part, _, frag = href.partition("#")
        target = DOCS / (path_part or name)
        if path_part and not target.is_file():
            fail(f"{name}: broken link {href}")
        if frag and path_part in anchor_cache and frag not in anchor_cache[path_part]:
            fail(f"{name}: broken anchor {href}")

    # Same-page anchors.
    for m in re.finditer(r'href="#([^"]+)"', text):
        if m.group(1) not in anchor_cache[name]:
            fail(f"{name}: broken local anchor #{m.group(1)}")

ok("per-page chrome, favicon, links and anchors checked")

# ---------------------------------------------------------------------------
# 3. Demo wiring
# ---------------------------------------------------------------------------
demo = read(DOCS / "demo.html")
demo_js = read(DOCS / "assets" / "demo.js")
if '<script type="module" src="assets/demo.js"></script>' not in demo:
    fail("demo.html: must load assets/demo.js as a module")
if 'id="lab-canvas"' not in demo:
    fail("demo.html: missing canvas#lab-canvas")
if '"../engine/moonphys.js"' not in demo_js:
    fail("demo.js: must import the compiled engine from ../engine/moonphys.js")
for symbol in ("w2_reset", "w2_add_circle", "w2_add_box", "w2_add_joint", "w2_step", "w2_state", "w2_toi", "w3_reset", "w3_add_sphere", "w3_add_box", "w3_step", "w3_state", "w3_probe_gjk", "w3_probe_ray"):
    if symbol not in demo_js:
        fail(f"demo.js: does not call engine export {symbol}")
if not (ROOT / "src" / "examples" / "browser" / "main.mbt").is_file():
    fail("missing browser glue package src/examples/browser")
ok("demo wiring calls the compiled library exports")

# ---------------------------------------------------------------------------
# 4. CSS contract
# ---------------------------------------------------------------------------
css = read(DOCS / "assets" / "site.css")
if ".scroll::-webkit-scrollbar" not in css or "html::-webkit-scrollbar" not in css:
    fail("site.css: missing custom scrollbar rules")
if "@supports not selector(::-webkit-scrollbar)" not in css:
    fail("site.css: missing standard-scrollbar fallback block")
if "@supports selector(::-webkit-scrollbar)" not in css:
    fail("site.css: missing webkit-scrollbar guard block")


def strip_supports_not(text):
    """Remove the bodies of `@supports not selector(::-webkit-scrollbar)` blocks."""
    out = []
    i = 0
    needle = "@supports not selector(::-webkit-scrollbar)"
    while True:
        j = text.find(needle, i)
        if j < 0:
            out.append(text[i:])
            break
        out.append(text[i:j])
        brace = text.find("{", j)
        depth = 0
        k = brace
        while k < len(text):
            if text[k] == "{":
                depth += 1
            elif text[k] == "}":
                depth -= 1
                if depth == 0:
                    k += 1
                    break
            k += 1
        i = k
    return "".join(out)


outside = strip_supports_not(css)
if re.search(r"scrollbar-(?:width|color)\s*:", outside):
    fail("site.css: scrollbar-width/scrollbar-color must appear only inside @supports not selector(::-webkit-scrollbar)")
if "::-webkit-scrollbar" not in outside:
    fail("site.css: webkit scrollbar rules missing outside fallback")

# No rounded box that also carries a single side rule (border-left/border-top).
for block in re.finditer(r"([^{}]+)\{([^{}]*)\}", css):
    selector, body = block.group(1), block.group(2)
    if "border-radius" in body and re.search(r"border-(?:left|top)\s*:", body):
        fail(f"site.css: rounded single-side rule in {selector.strip()[:60]}")
if "border-radius" in css:
    for m in re.finditer(r"border-radius\s*:\s*([^;]+);", css):
        if m.group(1).strip() not in ("0", "0px", "99px"):
            fail(f"site.css: unexpected border-radius value {m.group(1).strip()}")

for needle in (
    "user-select: none",
    "-webkit-user-select: none",
    "pre,",
    "-webkit-user-drag: none",
    "font-variant-ligatures: no-contextual",
    "prefers-reduced-motion: reduce",
    "color-mix(",
    ":has(",
):
    if needle not in css:
        fail(f"site.css: missing required pattern {needle!r}")
if re.search(r"^\s*select\s*\{", css, re.M):
    pass
if "user-select: text" not in css:
    fail("site.css: missing text-selection allowance for code/inputs")
ok("css scrollbar, selection, motion and corner contracts checked")

# ---------------------------------------------------------------------------
# 5. Shared script contract
# ---------------------------------------------------------------------------
js = read(DOCS / "assets" / "site.js")
for needle in (
    "navigator.languages",
    "sessionStorage",
    "data-zh",
    "prefers-color-scheme: dark",
    "scheduled",
    "timeZone",
    "Intl.supportedValuesOf",
    "at-top",
    "dragstart",
    "[data-lang]",
    "[data-impression]",
    'event.key || ""',
):
    if needle not in js:
        fail(f"site.js: missing required behaviour {needle!r}")
if re.search(r"\bhour\s*>=\s*7\s*&&\s*h\s*<\s*19", js) is None and "h >= 7 && h < 19" not in js:
    fail("site.js: scheduled theme must cover 07:00-19:00")
if re.search(r"localStorage", js):
    fail("site.js: preferences must live in sessionStorage, not localStorage")
ok("shared script contract checked")

# ---------------------------------------------------------------------------
# 6. API reference completeness
# ---------------------------------------------------------------------------
api = read(DOCS / "api.html")
if "<!-- nav -->" in api or "<!-- body -->" in api:
    fail("api.html: template placeholders were not replaced")
for placeholder in ("api.template.html",):
    if not (DOCS / placeholder).is_file():
        fail(f"missing docs/{placeholder}")


def declared_names(folder):
    text = read(ROOT / folder / "pkg.generated.mbti")
    names = []
    for line in text.splitlines():
        m = re.match(
            r"^pub(?:\((?:all|open)\))?\s+(?:(?:async\s+)?fn(?:\[[^\]]*\])?|let|struct|enum|suberror|trait|typealias|type)\s+"
            r"([A-Za-z_]\w*(?:::[A-Za-z_]\w*)?)",
            line,
        )
        if m:
            names.append(m.group(1))
    return names


expected = []
for folder in PACKAGES:
    expected.extend(declared_names(folder))
missing = [name for name in expected if name not in api]
if missing:
    fail(f"api.html: missing public entries: {', '.join(sorted(set(missing)))}")
for folder in PACKAGES:
    text = read(ROOT / folder / "pkg.generated.mbti")
    if not (
        text.startswith("// Generated using `moon info`")
        or text.startswith("// Generated file, DON'T EDIT IT")
    ):
        fail(f"{folder}/pkg.generated.mbti is not generated")
ok(f"api.html lists all {len(expected)} declared public names")

if errors:
    for message in errors:
        print(f"FAIL {message}")
    sys.exit(1)
for message in notes:
    print(f"ok   {message}")
print("check_site OK")
