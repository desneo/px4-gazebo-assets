#!/usr/bin/env python3
"""从外部产品规格书与报文协议文档提取 Markdown 文本与完整表格。

仅使用 Python 标准库及系统 pdftotext，支持 .docx / .pdf / .txt / .md / .ini / .json。
"""
from __future__ import annotations

import argparse
from pathlib import Path
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
import zipfile

W_NS = "{http://schemas.openxmlformats.org/wordprocessingml/2006/main}"


def _normalize_cell(text: str) -> str:
    lines = [re.sub(r"\s+", " ", line).strip() for line in text.splitlines()]
    lines = [line for line in lines if line]
    joined = " / ".join(lines)
    return joined.replace("|", "\\|")


def _extract_paragraph_text(p: ET.Element) -> str:
    parts: list[str] = []
    for elem in p.iter():
        tag = elem.tag
        if tag == f"{W_NS}t" and elem.text:
            parts.append(elem.text)
        elif tag == f"{W_NS}tab":
            parts.append("\t")
        elif tag in (f"{W_NS}br", f"{W_NS}cr"):
            parts.append("\n")
    return "".join(parts).strip()


def _heading_level(p: ET.Element) -> int:
    ppr = p.find(f"{W_NS}pPr")
    if ppr is None:
        return 0
    outline = ppr.find(f"{W_NS}outlineLvl")
    if outline is not None:
        val = outline.attrib.get(f"{W_NS}val")
        if val is not None and val.isdigit():
            lvl = int(val) + 1
            if 1 <= lvl <= 6:
                return lvl
    pstyle = ppr.find(f"{W_NS}pStyle")
    if pstyle is not None:
        val = pstyle.attrib.get(f"{W_NS}val", "")
        match = re.search(r"(?:Heading|标题)\s*([1-6])", val, re.IGNORECASE)
        if match:
            return int(match.group(1))
    return 0


def _extract_docx_table(tbl: ET.Element) -> list[str]:
    rows: list[list[str]] = []
    for tr in tbl.findall(f"{W_NS}tr"):
        row_cells: list[str] = []
        for tc in tr.findall(f"{W_NS}tc"):
            tc_pr = tc.find(f"{W_NS}tcPr")
            span = 1
            vmerge_continue = False
            if tc_pr is not None:
                grid_span = tc_pr.find(f"{W_NS}gridSpan")
                if grid_span is not None:
                    val = grid_span.attrib.get(f"{W_NS}val", "1")
                    if val.isdigit():
                        span = max(1, int(val))
                vmerge = tc_pr.find(f"{W_NS}vMerge")
                if vmerge is not None:
                    val = vmerge.attrib.get(f"{W_NS}val", "")
                    if val != "restart":
                        vmerge_continue = True

            para_texts = [_extract_paragraph_text(p) for p in tc.findall(f"{W_NS}p")]
            cell_text = _normalize_cell("\n".join(t for t in para_texts if t))
            if vmerge_continue and not cell_text:
                cell_text = "↑"
            row_cells.append(cell_text)
            for _ in range(span - 1):
                row_cells.append("←")
        if any(cell for cell in row_cells):
            rows.append(row_cells)

    if not rows:
        return []
    width = max(len(r) for r in rows)
    normalized = [r + [""] * (width - len(r)) for r in rows]
    out = [
        "| " + " | ".join(normalized[0]) + " |",
        "| " + " | ".join(["---"] * width) + " |",
    ]
    for r in normalized[1:]:
        out.append("| " + " | ".join(r) + " |")
    return out


def extract_docx(path: Path) -> str:
    with zipfile.ZipFile(path, "r") as zf:
        if "word/document.xml" not in zf.namelist():
            raise ValueError(f"无效的 docx 文件（缺少 word/document.xml）：{path}")
        root = ET.fromstring(zf.read("word/document.xml"))
    body = root.find(f"{W_NS}body")
    if body is None:
        return ""
    blocks: list[str] = []
    for child in body:
        if child.tag == f"{W_NS}p":
            text = _extract_paragraph_text(child)
            if not text:
                continue
            level = _heading_level(child)
            if level > 0:
                blocks.append(f"{'#' * min(level + 1, 6)} {text}")
            else:
                blocks.append(text)
        elif child.tag == f"{W_NS}tbl":
            table_lines = _extract_docx_table(child)
            if table_lines:
                blocks.append("\n".join(table_lines))
    return "\n\n".join(blocks)


def extract_pdf(path: Path) -> str:
    pdftotext = shutil.which("pdftotext")
    if not pdftotext:
        raise RuntimeError(
            "未找到 pdftotext 命令；请安装 poppler-utils 或直接用 read_file 读取 PDF")
    result = subprocess.run(
        [pdftotext, "-layout", str(path), "-"],
        check=True,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    cleaned = re.sub(r"\n{3,}", "\n\n", result.stdout.replace("\x0c", "\n---\n")).strip()
    note = "> 注：PDF 文本由 `pdftotext -layout` 提取；若包含外形图或复杂跨页位域图，请配合 `read_file` 复核原页。"
    return f"{note}\n\n```text\n{cleaned}\n```"


def extract_plain(path: Path) -> str:
    raw = path.read_bytes()
    for enc in ("utf-8", "utf-8-sig", "gb18030"):
        try:
            return raw.decode(enc).strip()
        except UnicodeDecodeError:
            continue
    return raw.decode("utf-8", errors="replace").strip()


def extract_file(path: Path) -> str:
    if not path.is_file():
        raise FileNotFoundError(f"文件不存在：{path}")
    suffix = path.suffix.lower()
    if suffix == ".docx":
        content = extract_docx(path)
    elif suffix == ".pdf":
        content = extract_pdf(path)
    elif suffix in (".txt", ".md", ".ini", ".json", ".yaml", ".yml", ".csv"):
        content = extract_plain(path)
    else:
        raise ValueError(
            f"不支持的文档格式 {suffix}（支持 .docx/.pdf/.txt/.md/.ini/.json；图片请直接用 read_file 查看）：{path}")
    return f"# 文档来源：`{path}`\n\n{content}\n"


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="提取外部导引头规格书与报文协议文档为 Markdown（保留完整表格）")
    parser.add_argument("files", nargs="+", help="待提取的一个或多个文档路径")
    parser.add_argument("-o", "--output", help="可选输出 Markdown 文件路径；不指定则打印到 stdout")
    args = parser.parse_args(argv)

    sections: list[str] = []
    for raw_path in args.files:
        sections.append(extract_file(Path(raw_path)))

    combined = "\n---\n\n".join(sections)
    if args.output:
        out_path = Path(args.output)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(combined, encoding="utf-8")
    else:
        sys.stdout.write(combined)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
