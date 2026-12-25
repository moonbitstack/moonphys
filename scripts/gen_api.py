"""Typeset docs/api.html from every package's pkg.generated.mbti and the `///`
doc comments in its sources. Run from the repository root:

    python scripts/gen_api.py
"""
import html
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parent.parent
PACKAGES = [
    ("moonphys", "src", "One-call constructors for 2D and 3D worlds, plus the material helper."),
    ("spec", "src/spec", "Shared contracts: shapes, materials, body kinds, contact records, and the open broad-phase traits."),
    ("p2d", "src/p2d", "2D rigid bodies, the deterministic world solver, distance joints, swept continuous collision, and parallel helpers."),
    ("p3d", "src/p3d", "3D rigid bodies, the world solver, sphere-box overlap, and sphere ray casts."),
    ("drivers/wgpu", "src/drivers/wgpu", "Opt-in WebGPU broad-phase and XPBD tile-kernel acceleration driver via moontile."),
    ("laws", "src/laws", "Proof lemmas for `moon prove`: ordered intervals, non-negative penetration, clamped restitution, conserved momentum, and symmetric overlap."),
]
DECL = re.compile(
    r"^pub(?:\((?:all|open)\))?\s+(?:(?:async\s+)?fn(?:\[[^\]]*\])?|let|struct|enum|suberror|trait|typealias|type)\s+"
    r"([A-Za-z_]\w*(?:::[A-Za-z_]\w*)?)"
)
MBTI_DECL = re.compile(
    r"^pub(?:\((?:all|open)\))?\s+(?:(?:async\s+)?fn(?:\[[^\]]*\])?|let|struct|enum|suberror|trait|typealias|type)\s+"
    r"([A-Za-z_]\w*(?:::[A-Za-z_]\w*)?)"
)
TRAIT_METHODS = re.compile(r"::(equal|not_equal|output|to_string|to_repr|hash|hash_combine|compare)\(")
FENCE = re.compile(r"```[^\n`]*\n(.*?)```", re.S)


def sources(folder):
    for path in sorted((ROOT / folder).glob("*.mbt")):
        if path.name.endswith(("_test.mbt", "_wbtest.mbt")):
            continue
        yield path.read_text(encoding="utf-8").splitlines()


def docs_of(folder):
    """Doc comment for each declared name, and inline `//` notes for variants."""
    out = {}
    for lines in sources(folder):
        pending, owner = [], None
        for line in lines:
            stripped = line.strip()
            if stripped == "///|":
                pending = []
                continue
            if stripped.startswith("///"):
                pending.append(stripped[3:].strip())
                continue
            if stripped.startswith("#"):
                # Attributes sit between a doc comment and its declaration.
                continue
            m = DECL.match(line)
            if m:
                if pending:
                    out[m.group(1)] = "\n".join(pending)
                owner = m.group(1) if line.rstrip().endswith("{") and "enum" in line.split()[0:2] else None
                pending = []
                continue
            if owner:
                if line.startswith("}"):
                    owner = None
                else:
                    v = re.match(r"\s+([A-Z]\w*)(?:\([^)]*\))?\s*(?://\s*(.*))?$", line)
                    if v and v.group(2):
                        out[owner + "." + v.group(1)] = v.group(2)
            pending = []
    return out


def items_of(folder):
    """Public declarations from the interface file, in the order it lists them."""
    lines = (ROOT / folder / "pkg.generated.mbti").read_text(encoding="utf-8").splitlines()
    items, block, derives = [], None, []
    for line in lines:
        m = re.match(r"#derive\((.*)\)$", line)
        if m:
            derives = [part.strip().split(".")[-1].lstrip("@") for part in m.group(1).split(",")]
            continue
        if block is not None:
            if line.startswith("}"):
                items.append(block)
                block = None
            else:
                block["members"].append(line.strip())
            continue
        m = re.match(r"pub(?:\((?:all|open)\))?\s+(enum|struct|suberror|trait)\s+(\w+)", line)
        if m:
            block = {
                "kind": m.group(1),
                "name": m.group(2),
                "sig": line.rstrip(" {"),
                "members": [],
                "derives": derives,
            }
            derives = []
            if not line.rstrip().endswith("{"):
                items.append(block)
                block = None
            continue
        m = re.match(r"pub(?:\([a-z]+\))?\s+fn(?:\[[^\]]*\])?\s+(\w+)::(\w+)", line)
        if m:
            if not TRAIT_METHODS.search(line):
                items.append({"kind": "method", "name": m.group(1) + "::" + m.group(2), "owner": m.group(1), "sig": line})
            continue
        m = re.match(r"pub(?:\([a-z]+\))?\s+fn(?:\[[^\]]*\])?\s+(\w+)", line)
        if m:
            items.append({"kind": "fn", "name": m.group(1), "sig": line})
            continue
        m = re.match(r"pub\s+impl\s+(\w+)\s+for\s+(\w+)", line)
        if m:
            items.append({"kind": "impl", "name": m.group(1), "owner": m.group(2), "sig": line})
            continue
        m = re.match(r"pub(?:\((?:all|open)\))?\s+(let|type|typealias)\s+(\w+)", line)
        if m:
            items.append({"kind": m.group(1), "name": m.group(2), "sig": line})
    if block is not None:
        items.append(block)
    return items


def inline(text):
    if not text:
        return ""
    escaped = html.escape(text, quote=False)
    escaped = re.sub(r"`([^`]+)`", r"<code>\1</code>", escaped)
    return f"<p>{escaped}</p>"


def prose(text):
    if not text:
        return ""
    out, pos = [], 0
    for m in FENCE.finditer(text):
        out.append(inline(text[pos:m.start()].strip()))
        code = html.escape(m.group(1).strip("\n"), quote=False)
        out.append(f'<pre class="sig scroll">{code}</pre>')
        pos = m.end()
    out.append(inline(text[pos:].strip()))
    return "".join(part for part in out if part)


def sig(text):
    return f'<pre class="sig scroll">{html.escape(text.strip(), quote=False)}</pre>'


def anchor(pkg, name):
    return f"api-{pkg}-{name}".replace("::", "-").replace("_", "-").lower()


def declared(folder):
    """Every public name the interface file declares, so nothing can be left off."""
    names, impls = set(), set()
    text = (ROOT / folder / "pkg.generated.mbti").read_text(encoding="utf-8")
    for line in text.splitlines():
        m = MBTI_DECL.match(line)
        if m:
            names.add(m.group(1))
            continue
        m = re.match(r"pub\s+impl\s+\w+\s+for\s+(\w+)", line)
        if m:
            impls.add(m.group(1))
    return names, impls


def declared_names_of(folder):
    return declared(folder)[0]


def render():
    nav, body = [], []
    for pkg, folder, intro in PACKAGES:
        docs, items = docs_of(folder), items_of(folder)
        declared_names, impls_rendered = declared(folder)
        route = "moonbitstack/moonphys" if pkg == "moonphys" else f"moonbitstack/moonphys/{pkg}"
        types = [i for i in items if i["kind"] in ("enum", "struct", "suberror", "trait")]
        values = [i for i in items if i["kind"] in ("fn", "let", "type", "typealias")]
        methods, impls = {}, {}
        for i in items:
            if i["kind"] == "method":
                methods.setdefault(i["owner"], []).append(i)
            if i["kind"] == "impl":
                impls.setdefault(i["owner"], []).append(i["name"])

        nav.append(f'<li><a href="#{anchor(pkg, "top")}">{html.escape(pkg)}</a><ol class="sub">')
        for i in values + types:
            nav.append(f'<li><a href="#{anchor(pkg, i["name"])}">{html.escape(i["name"])}</a></li>')
        nav.append("</ol></li>")

        body.append(f'<section class="api-pkg" id="{anchor(pkg, "top")}">')
        body.append(f'<div class="band-head"><h2>{html.escape(pkg)}</h2><span class="route">{html.escape(route)}</span></div>')
        body.append(prose(intro))

        for f in values:
            body.append(f'<div class="entry" id="{anchor(pkg, f["name"])}" data-entry="{html.escape(f["name"].lower())}">')
            body.append(f'<h3><span class="kind">{f["kind"]}</span>{html.escape(f["name"])}</h3>')
            body.append(sig(f["sig"]))
            body.append(prose(docs.get(f["name"], "")))
            body.append("</div>")

        for t in types:
            body.append(f'<div class="entry" id="{anchor(pkg, t["name"])}" data-entry="{html.escape(t["name"].lower())}">')
            body.append(f'<h3><span class="kind">{t["kind"]}</span>{html.escape(t["name"])}</h3>')
            body.append(prose(docs.get(t["name"], "")))
            if t["kind"] == "trait":
                trait_sig = t["sig"] + " {\n" + "\n".join("  " + m for m in t["members"]) + "\n}"
                body.append(sig(trait_sig))
                if t["members"]:
                    rows = "".join(f"<li>{html.escape(m)}</li>" for m in t["members"])
                    body.append(f'<ul class="variants">{rows}</ul>')
            else:
                body.append(sig(t["sig"] + (" {" if t["members"] else "")))
                if t["members"]:
                    rows = "".join(f"<li>{html.escape(m)}</li>" for m in t["members"])
                    body.append(f'<ul class="variants">{rows}</ul>')
            traits = []
            if impls.get(t["name"]):
                traits.append("implements " + ", ".join(f"`{n}`" for n in impls[t["name"]]))
            if t.get("derives"):
                traits.append("derives " + ", ".join(f"`{n}`" for n in t["derives"]))
            if traits:
                body.append(prose("The type " + ", and ".join(traits) + "."))
            for m in methods.get(t["name"], []):
                body.append(f'<div class="member" id="{anchor(pkg, m["name"])}">{sig(m["sig"])}{prose(docs.get(m["name"], ""))}</div>')
            body.append("</div>")

        body.append("</section>")

        shown = {f["name"] for f in values} | {t["name"] for t in types}
        shown |= {m["name"] for group in methods.values() for m in group}
        shown |= impls_rendered
        shown_types = {t["name"] for t in types}
        missing = sorted(
            name for name in declared_names
            if name not in shown and name.split("::")[0] not in shown_types
        )
        if missing:
            raise SystemExit(f"{pkg}: the reference leaves out {', '.join(missing)}")

    total = sum(len(declared_names_of(folder)) for _, folder, _ in PACKAGES)
    count_label = f"{total} entries · {len(PACKAGES)} packages"
    page = (ROOT / "docs" / "api.template.html").read_text(encoding="utf-8")
    page = (
        page.replace("<!-- nav -->", "\n".join(nav))
        .replace("<!-- body -->", "\n".join(body))
        .replace("<!-- count -->", count_label)
    )
    (ROOT / "docs" / "api.html").write_text(page, encoding="utf-8", newline="\n")


if __name__ == "__main__":
    render()
