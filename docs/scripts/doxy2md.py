#!/usr/bin/env python3
"""Convert Doxygen XML for namespace mple into Hugo Markdown pages under docs/content/docs/api/."""

from __future__ import annotations

from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET


def slugify(text: str) -> str:
    return re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-")


def clean_ws(text: str) -> str:
    return re.sub(r"[ \t\n]+", " ", text).strip()


def toml_escape(text: str) -> str:
    return text.replace("\\", "\\\\").replace('"', '\\"')


def short_name(qualified: str) -> str:
    return qualified.split("::")[-1]


def make_link(
    refid: str,
    current_page: str,
    targets: dict[str, tuple[str, str]],
) -> str | None:
    if refid not in targets:
        return None
    target_page, target_anchor = targets[refid]
    if target_page == current_page:
        return f"#{target_anchor}" if target_anchor else "#"
    if target_anchor:
        return f"../{target_page}/#{target_anchor}"
    return f"../{target_page}/"


def render_inline(
    elem: ET.Element,
    current_page: str,
    targets: dict[str, tuple[str, str]],
) -> str:
    parts: list[str] = []
    if elem.text:
        parts.append(elem.text)
    for child in elem:
        tag = child.tag
        if tag == "computeroutput":
            parts.append(f"`{''.join(child.itertext())}`")
        elif tag == "emphasis":
            parts.append(f"*{render_inline(child, current_page, targets)}*")
        elif tag == "bold":
            parts.append(f"**{render_inline(child, current_page, targets)}**")
        elif tag == "ref":
            label = "".join(child.itertext())
            href = make_link(child.attrib.get("refid", ""), current_page, targets)
            parts.append(f"[`{label}`]({href})" if href else f"`{label}`")
        elif tag == "ulink":
            label = render_inline(child, current_page, targets)
            url = child.attrib.get("url", "")
            parts.append(f"[{label}]({url})" if url else label)
        elif tag in ("parameterlist", "simplesect", "itemizedlist"):
            pass
        else:
            parts.append(render_inline(child, current_page, targets))
        if child.tail:
            parts.append(child.tail)
    return clean_ws("".join(parts))


def parse_description(
    brief_el: ET.Element | None,
    detail_el: ET.Element | None,
    current_page: str,
    targets: dict[str, tuple[str, str]],
) -> tuple[list[str], list[tuple[str, str]], list[str], list[tuple[str, str]]]:
    """Return (paragraphs, params, returns, exceptions)."""
    paragraphs: list[str] = []
    params: list[tuple[str, str]] = []
    returns: list[str] = []
    exceptions: list[tuple[str, str]] = []

    def walk_block(container: ET.Element | None) -> None:
        if container is None:
            return
        for para in container.findall("para"):
            text = render_inline(para, current_page, targets)
            if text:
                paragraphs.append(text)
            for ul in para.findall("itemizedlist"):
                items = []
                for li in ul.findall("listitem"):
                    li_text = " ".join(
                        render_inline(p, current_page, targets) for p in li.findall("para")
                    ).strip()
                    if li_text:
                        items.append(f"- {li_text}")
                if items:
                    paragraphs.append("\n".join(items))
            for plist in para.findall("parameterlist"):
                kind = plist.attrib.get("kind", "")
                for item in plist.findall("parameteritem"):
                    names = [
                        clean_ws("".join(n.itertext()))
                        for n in item.findall("parameternamelist/parametername")
                    ]
                    desc_el = item.find("parameterdescription")
                    desc = " ".join(
                        render_inline(p, current_page, targets)
                        for p in (desc_el.findall("para") if desc_el is not None else [])
                    ).strip()
                    name = ", ".join(names)
                    if kind == "param":
                        params.append((name, desc))
                    elif kind == "exception":
                        exceptions.append((name, desc))
            for sect in para.findall("simplesect"):
                if sect.attrib.get("kind") == "return":
                    ret = " ".join(
                        render_inline(p, current_page, targets) for p in sect.findall("para")
                    ).strip()
                    if ret:
                        returns.append(ret)

    walk_block(brief_el)
    walk_block(detail_el)
    return paragraphs, params, returns, exceptions


def plain_brief(el: ET.Element) -> str:
    brief = el.find("briefdescription")
    if brief is None:
        return ""
    return clean_ws("".join(brief.itertext()))


def has_docs(member: ET.Element) -> bool:
    for tag in ("briefdescription", "detaileddescription"):
        el = member.find(tag)
        if el is not None and clean_ws("".join(el.itertext())):
            return True
    return False


def format_signature(member: ET.Element) -> str:
    definition = clean_ws("".join(member.find("definition").itertext()))
    args = clean_ws("".join(member.find("argsstring").itertext()))
    definition = re.sub(r"=\s*typedef\s+", "= ", definition)
    init = member.find("initializer")
    init_str = f" {clean_ws(''.join(init.itertext()))}" if init is not None and init.text else ""
    return f"{definition}{args}{init_str}"


def escape_pipe(text: str) -> str:
    return text.replace("|", "\\|")


def render_member_func(
    member: ET.Element,
    heading_level: str,
    title: str,
    anchor: str,
    current_page: str,
    targets: dict[str, tuple[str, str]],
) -> list[str]:
    lines = [f"{heading_level} `{title}` {{#{anchor}}}", ""]
    lines.extend(["```cpp", format_signature(member), "```", ""])
    paragraphs, params, returns, exceptions = parse_description(
        member.find("briefdescription"), member.find("detaileddescription"), current_page, targets
    )
    for p in paragraphs:
        lines.extend([p, ""])
    if params:
        lines.append("| Parameter | Description |")
        lines.append("| --- | --- |")
        for name, desc in params:
            lines.append(f"| `{escape_pipe(name)}` | {escape_pipe(desc)} |")
        lines.append("")
    if returns:
        lines.append(f"**Returns:** {' '.join(returns)}")
        lines.append("")
    if exceptions:
        lines.append("| Throws | Condition |")
        lines.append("| --- | --- |")
        for exc, desc in exceptions:
            lines.append(f"| `{escape_pipe(exc)}` | {escape_pipe(desc)} |")
        lines.append("")
    return lines


def load_compound(xml_dir: Path, refid: str) -> ET.Element:
    return ET.parse(xml_dir / f"{refid}.xml").getroot().find("compounddef")


def write_page(path: Path, lines: list[str]) -> None:
    path.write_text("\n".join(lines).rstrip() + "\n", encoding="utf-8")


def main() -> int:
    docs_dir = Path(__file__).resolve().parent.parent
    xml_dir = docs_dir / ".doxygen" / "xml"
    out_dir = docs_dir / "content" / "docs" / "api"

    ns_file = xml_dir / "namespacemple.xml"
    if not ns_file.exists():
        print(f"error: {ns_file} not found; run 'doxygen Doxyfile' first", file=sys.stderr)
        return 1

    ns = ET.parse(ns_file).getroot().find("compounddef")

    class_refs = [
        el.attrib["refid"]
        for el in ns.findall("innerclass")
        if el.attrib.get("prot") == "public"
    ]
    compounds = [load_compound(xml_dir, refid) for refid in class_refs]
    compounds = [c for c in compounds if has_docs(c)]
    compounds.sort(key=lambda c: c.findtext("compoundname", ""))

    # Map Doxygen refid -> (page_slug, anchor_id)
    targets: dict[str, tuple[str, str]] = {}
    compound_slugs: dict[str, str] = {}
    for c in compounds:
        cname = c.findtext("compoundname", "")
        slug = slugify(short_name(cname))
        compound_slugs[c.attrib["id"]] = slug
        targets[c.attrib["id"]] = (slug, "")
        for m in c.findall("sectiondef/memberdef"):
            if m.attrib.get("prot") == "public":
                mname = m.findtext("name", "")
                targets[m.attrib["id"]] = (slug, slugify(mname))

    ns_page_slug = "functions-and-types"
    for m in ns.findall("sectiondef/memberdef"):
        if m.attrib.get("prot") == "public":
            mname = m.findtext("name", "")
            targets[m.attrib["id"]] = (ns_page_slug, slugify(mname))

    out_dir.mkdir(parents=True, exist_ok=True)
    for old_md in out_dir.glob("*.md"):
        old_md.unlink()

    # Section index page
    write_page(
        out_dir / "_index.md",
        [
            "+++",
            "title = 'C++ API'",
            "description = 'Auto-generated C++ API reference for mple'",
            "weight = 30",
            "+++",
            "",
            "<!-- Generated by docs/scripts/doxy2md.py from Doxygen XML. Do not edit by hand. -->",
        ],
    )

    # One page per class/struct
    for idx, c in enumerate(compounds, start=1):
        cname = c.findtext("compoundname", "")
        sname = short_name(cname)
        kind = c.attrib.get("kind", "class")
        slug = compound_slugs[c.attrib["id"]]
        desc = plain_brief(c)

        lines = [
            "+++",
            f'title = "{toml_escape(sname)}"',
            f'description = "{toml_escape(desc)}"',
            f"weight = {idx * 10}",
            "+++",
            "",
            "<!-- Generated by docs/scripts/doxy2md.py from Doxygen XML. Do not edit by hand. -->",
            "",
        ]

        meta: list[str] = [f"**Kind:** `{kind} {cname}`"]
        loc = c.find("location")
        if loc is not None and loc.attrib.get("file"):
            meta.append(f"**Header:** `{loc.attrib['file']}`")
        bases = []
        for b in c.findall("basecompoundref"):
            href = make_link(b.attrib.get("refid", ""), slug, targets)
            bases.append(f"[`{b.text}`]({href})" if href else f"`{b.text}`")
        if bases:
            meta.append(f"**Inherits:** {', '.join(bases)}")
        derived = []
        for d in c.findall("derivedcompoundref"):
            href = make_link(d.attrib.get("refid", ""), slug, targets)
            derived.append(f"[`{d.text}`]({href})" if href else f"`{d.text}`")
        if derived:
            meta.append(f"**Derived:** {', '.join(derived)}")
        lines.extend([" · ".join(meta), ""])

        paragraphs, _, _, _ = parse_description(
            c.find("briefdescription"), c.find("detaileddescription"), slug, targets
        )
        for p in paragraphs:
            lines.extend([p, ""])

        # Public fields
        fields = [
            m
            for m in c.findall("sectiondef[@kind='public-attrib']/memberdef")
            if m.attrib.get("prot") == "public" and has_docs(m)
        ]
        if fields:
            lines.extend(["## Fields {#fields}", ""])
            lines.append("| Field | Type | Description |")
            lines.append("| --- | --- | --- |")
            for f in fields:
                fname = f.findtext("name", "")
                ftype = clean_ws("".join(f.find("type").itertext()))
                init = f.find("initializer")
                if init is not None and init.text:
                    ftype = f"{ftype} {clean_ws(''.join(init.itertext()))}"
                fparas, _, _, _ = parse_description(
                    f.find("briefdescription"), f.find("detaileddescription"), slug, targets
                )
                lines.append(
                    f"| `{escape_pipe(fname)}` | `{escape_pipe(ftype)}` | {escape_pipe(' '.join(fparas))} |"
                )
            lines.append("")

        # Public methods
        funcs = [
            m
            for m in c.findall("sectiondef[@kind='public-func']/memberdef")
            if m.attrib.get("prot") == "public" and has_docs(m)
        ]
        if funcs:
            lines.extend(["## Methods {#methods}", ""])
            for fn in funcs:
                fn_name = fn.findtext("name", "")
                _, anchor = targets[fn.attrib["id"]]
                lines.extend(
                    render_member_func(fn, "###", fn_name, anchor, slug, targets)
                )

        write_page(out_dir / f"{slug}.md", lines)

    # Namespace functions, enums, typedefs, constants page
    ns_funcs = [
        m
        for m in ns.findall("sectiondef[@kind='func']/memberdef")
        if m.attrib.get("prot") == "public" and has_docs(m)
    ]
    ns_enums = [
        m
        for m in ns.findall("sectiondef[@kind='enum']/memberdef")
        if m.attrib.get("prot") == "public" and has_docs(m)
    ]
    ns_types = [
        m
        for m in ns.findall("sectiondef[@kind='typedef']/memberdef")
        if m.attrib.get("prot") == "public" and has_docs(m)
    ]
    ns_vars = [
        m
        for m in ns.findall("sectiondef[@kind='var']/memberdef")
        if m.attrib.get("prot") == "public" and has_docs(m)
    ]

    if ns_funcs or ns_enums or ns_types or ns_vars:
        lines = [
            "+++",
            "title = 'Functions & Types'",
            "description = 'Namespace-level functions, enums, type aliases, and constants in mple'",
            f"weight = {(len(compounds) + 1) * 10}",
            "+++",
            "",
            "<!-- Generated by docs/scripts/doxy2md.py from Doxygen XML. Do not edit by hand. -->",
            "",
        ]
        if ns_funcs:
            lines.extend(["## Functions {#functions}", ""])
            for fn in ns_funcs:
                fn_name = fn.findtext("name", "")
                _, anchor = targets[fn.attrib["id"]]
                lines.extend(
                    render_member_func(
                        fn, "###", f"mple::{fn_name}", anchor, ns_page_slug, targets
                    )
                )
        if ns_enums:
            lines.extend(["## Enums {#enums}", ""])
            for en in ns_enums:
                ename = en.findtext("name", "")
                _, anchor = targets[en.attrib["id"]]
                lines.extend([f"### `enum class mple::{ename}` {{#{anchor}}}", ""])
                eparas, _, _, _ = parse_description(
                    en.find("briefdescription"),
                    en.find("detaileddescription"),
                    ns_page_slug,
                    targets,
                )
                for p in eparas:
                    lines.extend([p, ""])
                values = en.findall("enumvalue")
                if values:
                    lines.append("| Value | Description |")
                    lines.append("| --- | --- |")
                    for v in values:
                        vname = v.findtext("name", "")
                        vparas, _, _, _ = parse_description(
                            v.find("briefdescription"),
                            v.find("detaileddescription"),
                            ns_page_slug,
                            targets,
                        )
                        lines.append(
                            f"| `{escape_pipe(vname)}` | {escape_pipe(' '.join(vparas))} |"
                        )
                    lines.append("")
        if ns_types or ns_vars:
            lines.extend(["## Types and Constants {#types-and-constants}", ""])
            for m in ns_types + ns_vars:
                mname = m.findtext("name", "")
                _, anchor = targets[m.attrib["id"]]
                lines.extend([f"### `mple::{mname}` {{#{anchor}}}", ""])
                lines.extend(["```cpp", format_signature(m), "```", ""])
                mparas, _, _, _ = parse_description(
                    m.find("briefdescription"),
                    m.find("detaileddescription"),
                    ns_page_slug,
                    targets,
                )
                for p in mparas:
                    lines.extend([p, ""])

        write_page(out_dir / f"{ns_page_slug}.md", lines)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
