#!/usr/bin/env python3
"""Convert Doxygen XML (.doxygen/xml) into content/docs/api.md for Hugo."""
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

XML = Path(__file__).parent / ".doxygen" / "xml"
OUT = Path(__file__).parent / "content" / "docs" / "api.md"


def text(el):
    if el is None:
        return ""
    out = [el.text or ""]
    for c in el:
        if c.tag == "ref":
            out.append(text(c))
        elif c.tag == "computeroutput":
            out.append("`" + text(c) + "`")
        elif c.tag == "linebreak":
            out.append("\n")
        elif c.tag in ("parameterlist", "simplesect"):
            pass
        else:
            out.append(text(c))
        out.append(c.tail or "")
    return "".join(out)


def paras(el):
    if el is None:
        return ""
    return "\n\n".join(p for p in (re.sub(r"[ \t]+", " ", text(p)).strip() for p in el.findall("para")) if p)


def params(el):
    rows = []
    if el is None:
        return rows
    for pl in el.iter("parameterlist"):
        for item in pl.iter("parameteritem"):
            name = ", ".join(text(n).strip() for n in item.iter("parametername"))
            rows.append(f"- `{name}`: {paras(item.find('parameterdescription'))}")
    return rows


def returns(el):
    if el is None:
        return ""
    for s in el.iter("simplesect"):
        if s.get("kind") == "return":
            return paras(s)
    return ""


def documented(m):
    return bool(paras(m.find("briefdescription")) or paras(m.find("detaileddescription")))


def signature(m):
    t = text(m.find("type")).strip()
    name = m.find("name").text
    args = text(m.find("argsstring")).strip()
    kind = m.get("kind")
    if kind == "function":
        pre = "virtual " if m.get("virt") != "non-virtual" and t else ""
        pre = "virtual " if m.get("virt") in ("virtual", "pure-virtual") else ""
        sig = f"{pre}{t + ' ' if t else ''}{name}{args}"
        return re.sub(r"\s+", " ", sig).strip()
    if kind == "variable":
        return f"{t} {name}"
    return re.sub(r"\s+", " ", m.find("definition").text or name)


def member_md(m):
    lines = [f"### `{m.find('name').text}`", "", "```cpp", signature(m), "```", ""]
    brief = paras(m.find("briefdescription"))
    detail = paras(m.find("detaileddescription"))
    if brief:
        lines += [brief, ""]
    if detail:
        lines += [detail, ""]
    ps = params(m.find("detaileddescription"))
    if ps:
        lines += ["**Parameters**", ""] + ps + [""]
    r = returns(m.find("detaileddescription"))
    if r:
        lines += [f"**Returns:** {r}", ""]
    return lines


def compound_md(c):
    name = c.find("compoundname").text
    lines = [f"## `{name}`", ""]
    lines += ["```cpp", f"{c.get('kind')} {name}", "```", ""]
    brief = paras(c.find("briefdescription"))
    detail = paras(c.find("detaileddescription"))
    if brief:
        lines += [brief, ""]
    if detail:
        lines += [detail, ""]
    inc = c.find("includes")
    if inc is not None:
        lines += [f"Header: `{inc.text}`", ""]
    members = [
        m
        for s in c.findall("sectiondef")
        for m in s.findall("memberdef")
        if m.get("prot") == "public" and documented(m)
    ]
    for m in members:
        lines += member_md(m)
    return lines, bool(brief or detail or members)


def main():
    body = []
    for f in sorted(XML.glob("*.xml")):
        if not f.name.startswith(("class", "struct")):
            continue
        c = ET.parse(f).getroot().find("compounddef")
        if c.get("prot") != "public":
            continue
        lines, keep = compound_md(c)
        if keep:
            body += lines
    head = [
        "+++",
        "title = 'API'",
        "description = 'C++ API reference'",
        "weight = 30",
        "+++",
        "",
        "Generated with Doxygen from the headers in `mpleApp/src`. "
        "Only documented items are listed.",
        "",
    ]
    OUT.write_text("\n".join(head + body) + "\n")
    print(f"wrote {OUT}")


if __name__ == "__main__":
    sys.exit(main())
