#!/usr/bin/env python3
"""
@file    Tools/MudGen/generate_mud.py
@brief   Module Unit Design (MUD) C-to-Mermaid Flowchart Generator & Batch PNG Renderer.

Scans every C module in the BldcMtrDrv repository, parses each function's
control-flow structure (if/else, switch/case, for, while, do-while, return,
break, continue, and grouped sequential actions), emits one Mermaid (.mmd)
flowchart per function under Docs/MUD/<Module>/, and batch-renders crisp
high-DPI (.png) images offline using local Tools/ArchRender/mermaid.min.js
inside a single persistent headless Microsoft Edge / Chromium instance via CDP.
"""

import argparse
import base64
import html
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import urllib.request
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

TOOL_DIR = Path(__file__).resolve().parent
REPO_ROOT = TOOL_DIR.parent.parent
MUD_ROOT = REPO_ROOT / "Docs" / "MUD"
MERMAID_JS = REPO_ROOT / "Tools" / "ArchRender" / "mermaid.min.js"

# Module folder mapping: (MUD subfolder name, list of relative source files)
MODULES: List[Tuple[str, List[str]]] = [
    ("App_SpeedController", ["App/SpeedController.c"]),
    ("Rte", ["Rte/Rte.c"]),
    ("Os", ["Os/Os.c"]),
    ("CplxDrv_BldcMtrDrv", ["CplxDrv/BldcMtrDrv/BldcMtrDrv.c"]),
    ("Core_Ctn", ["CplxDrv/BldcMtrDrv/Core/Ctn/Ctn.c"]),
    ("Core_Mtr", ["CplxDrv/BldcMtrDrv/Core/Mtr/Mtr.c"]),
    ("Core_Ipd", ["CplxDrv/BldcMtrDrv/Core/Ipd/Ipd.c"]),
    ("Core_Strt", ["CplxDrv/BldcMtrDrv/Core/Strt/Strt.c"]),
    ("Core_Sense", ["CplxDrv/BldcMtrDrv/Core/Sense/Sense.c"]),
    ("Core_Math_Q15", ["CplxDrv/BldcMtrDrv/Core/Math/Q15.h"]),
    ("Core_Telemetry", ["CplxDrv/BldcMtrDrv/Core/Telemetry/Telemetry.c"]),
    (
        "GateDrv_TLE956x",
        [
            "CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x.c",
            "CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x_Adapter.c",
        ],
    ),
    ("GateDrv_Discrete", ["CplxDrv/BldcMtrDrv/GateDrv/discrete/Discrete_GateDrv.c"]),
    ("Bsp_HostSim", ["CplxDrv/BldcMtrDrv/Bsp/host_sim/Bsp_HostSim.c"]),
    ("Bsp_Ra4m1Tle9563", ["CplxDrv/BldcMtrDrv/Bsp/ra4m1_tle9563/Bsp_Ra4m1Tle9563.c"]),
    ("Bsp_NucleoG431", ["CplxDrv/BldcMtrDrv/Bsp/stm32g431rb/Bsp_NucleoG431Tle9563.c"]),
    (
        "Bsw_Ra4m1",
        [
            "Bsw/ra4m1_fsp/Ra4m1_BldcMtrDrv_Hal.c",
            "Bsw/ra4m1_fsp/Ra4m1_Main.c",
            "Bsw/ra4m1_fsp/Ra4m1_Startup.c",
        ],
    ),
    (
        "Bsw_Stm32g431",
        [
            "Bsw/stm32g431rb/Stm32g431_BldcMtrDrv_Hal.c",
            "Bsw/stm32g431rb/Stm32g431_Main.c",
            "Bsw/stm32g431rb/Stm32g431_Startup.c",
        ],
    ),
    (
        "Bsw_HostSim",
        [
            "Bsw/host_sim/HostSim_BldcMtrDrv_Hal.c",
            "Bsw/host_sim/MotorPlant_Sim.c",
        ],
    ),
    ("Tests", ["Tests/test_bldcmtrdrv.c"]),
    (
        "Tools_SimServer",
        [
            "Tools/SimServer/SimServer_Main.c",
            "Tools/SimServer/DesktopLauncher_Win32.c",
        ],
    ),
]

C_KEYWORDS = {
    "if", "else", "for", "while", "do", "switch", "case", "default",
    "return", "break", "continue", "goto", "sizeof", "typedef", "struct",
    "union", "enum", "static", "inline", "extern", "const", "volatile",
}


# ---------------------------------------------------------------------------
# C Function Extractor (handles AUTOSAR FUNC(), #ifdefs, comments, strings)
# ---------------------------------------------------------------------------

@dataclass
class ExtractedFunc:
    name: str
    params: str
    ret_type: str
    brief: str
    body: str
    source_file: str
    start_line: int


def strip_comments_and_strings_mask(src: str) -> str:
    """Return a same-length string with comments & string/char literals replaced by spaces."""
    out = list(src)
    n = len(src)
    i = 0
    while i < n:
        c = src[i]
        nxt = src[i + 1] if i + 1 < n else ""
        if c == "/" and nxt == "/":
            while i < n and src[i] != "\n":
                out[i] = " "
                i += 1
        elif c == "/" and nxt == "*":
            out[i] = " "
            out[i + 1] = " "
            i += 2
            while i < n:
                if src[i] == "*" and i + 1 < n and src[i + 1] == "/":
                    out[i] = " "
                    out[i + 1] = " "
                    i += 2
                    break
                if src[i] != "\n":
                    out[i] = " "
                i += 1
        elif c in ('"', "'"):
            quote = c
            out[i] = " "
            i += 1
            while i < n:
                if src[i] == "\\" and i + 1 < n:
                    if src[i] != "\n":
                        out[i] = " "
                    if src[i + 1] != "\n":
                        out[i + 1] = " "
                    i += 2
                    continue
                if src[i] == quote:
                    out[i] = " "
                    i += 1
                    break
                if src[i] != "\n":
                    out[i] = " "
                i += 1
        else:
            i += 1
    return "".join(out)


def extract_doxygen_brief(src: str, pos: int) -> str:
    """Extract @brief text from the Doxygen block immediately preceding pos."""
    window = src[max(0, pos - 2500):pos]
    m_end = window.rfind("*/")
    if m_end == -1:
        return ""
    # Ensure only whitespace/preprocessor lines between */ and pos
    between = window[m_end + 2:].strip()
    if between and not all(ln.strip().startswith("#") for ln in between.splitlines() if ln.strip()):
        return ""
    m_start = window.rfind("/**", 0, m_end)
    if m_start == -1:
        return ""
    block = window[m_start + 3:m_end]
    m_brief = re.search(r"@brief\s+([^\n@]+(?:\n\s*\*\s+[^\n@]+)*)", block)
    if not m_brief:
        return ""
    txt = re.sub(r"\n\s*\*\s*", " ", m_brief.group(1)).strip()
    return re.sub(r"\s+", " ", txt)


def extract_functions_from_file(path: Path, rel_str: str) -> List[ExtractedFunc]:
    """Extract all top-level C function definitions from a .c or .h file."""
    src = path.read_text(encoding="utf-8", errors="replace")
    masked = strip_comments_and_strings_mask(src)
    n = len(src)
    funcs: List[ExtractedFunc] = []

    depth = 0
    i = 0
    while i < n:
        ch = masked[i]
        # Skip preprocessor directive lines at depth 0
        if ch == "#" and (i == 0 or masked[i - 1] == "\n"):
            while i < n and masked[i] != "\n":
                if masked[i] == "\\" and i + 1 < n and masked[i + 1] == "\n":
                    i += 2
                    continue
                i += 1
            i += 1
            continue

        if ch == "{":
            if depth == 0:
                # Look backward for a function signature ending with ')'
                j = i - 1
                while j >= 0 and masked[j].isspace():
                    j -= 1
                if j >= 0 and masked[j] == ")":
                    # Find matching '(' for parameter list
                    pdepth = 1
                    k = j - 1
                    while k >= 0 and pdepth > 0:
                        if masked[k] == ")":
                            pdepth += 1
                        elif masked[k] == "(":
                            pdepth -= 1
                        k -= 1
                    open_paren = k + 1
                    # Find function name before open_paren
                    m_end = open_paren - 1
                    while m_end >= 0 and masked[m_end].isspace():
                        m_end -= 1
                    m_start = m_end
                    while m_start >= 0 and (masked[m_start].isalnum() or masked[m_start] == "_"):
                        m_start -= 1
                    m_start += 1
                    fname = masked[m_start:m_end + 1].strip()

                    # Find start of declaration (after previous ';', '}', or '#...\n')
                    sig_start = m_start - 1
                    while sig_start >= 0 and masked[sig_start] not in ";{}":
                        sig_start -= 1
                    sig_start += 1
                    # Trim leading preprocessor lines inside sig_start..m_start
                    prefix_raw = masked[sig_start:m_start]
                    prefix_lines = []
                    for ln in prefix_raw.splitlines():
                        if ln.lstrip().startswith("#"):
                            prefix_lines = []
                        else:
                            prefix_lines.append(ln)
                    ret_type = re.sub(r"\s+", " ", " ".join(prefix_lines)).strip()

                    # Find matching '}' for body
                    bdepth = 1
                    b = i + 1
                    while b < n and bdepth > 0:
                        if masked[b] == "{":
                            bdepth += 1
                        elif masked[b] == "}":
                            bdepth -= 1
                        b += 1
                    body_end = b - 1

                    # Filter out structs/unions/enums/initializers/macros
                    is_valid = (
                        fname
                        and fname not in C_KEYWORDS
                        and not ret_type.endswith("=")
                        and "=" not in ret_type
                        and "typedef" not in ret_type.split()
                        and not fname.startswith("__")
                    )
                    if is_valid:
                        params_txt = re.sub(r"\s+", " ", src[open_paren + 1:j]).strip()
                        # Find real doc position just before ret_type in original src
                        real_sig_pos = sig_start
                        while real_sig_pos < m_start and masked[real_sig_pos].isspace():
                            real_sig_pos += 1
                        brief = extract_doxygen_brief(src, real_sig_pos)
                        start_line = src.count("\n", 0, m_start) + 1
                        funcs.append(
                            ExtractedFunc(
                                name=fname,
                                params=params_txt,
                                ret_type=ret_type,
                                brief=brief,
                                body=src[i + 1:body_end],
                                source_file=rel_str,
                                start_line=start_line,
                            )
                        )
                    i = body_end + 1
                    continue
            depth += 1
        elif ch == "}":
            if depth > 0:
                depth -= 1
        i += 1

    return funcs


# ---------------------------------------------------------------------------
# Lightweight C Statement & Control-Flow Parser
# ---------------------------------------------------------------------------

def clean_c_body(body: str) -> str:
    """Remove comments and preprocessor directives from a C function body while keeping code."""
    # Remove block and line comments cleanly (preserving string literals)
    out = []
    n = len(body)
    i = 0
    while i < n:
        c = body[i]
        nxt = body[i + 1] if i + 1 < n else ""
        if c == "/" and nxt == "/":
            while i < n and body[i] != "\n":
                i += 1
        elif c == "/" and nxt == "*":
            i += 2
            while i < n:
                if body[i] == "*" and i + 1 < n and body[i + 1] == "/":
                    i += 2
                    break
                i += 1
        elif c in ('"', "'"):
            q = c
            out.append(c)
            i += 1
            while i < n:
                out.append(body[i])
                if body[i] == "\\" and i + 1 < n:
                    out.append(body[i + 1])
                    i += 2
                    continue
                if body[i] == q:
                    i += 1
                    break
                i += 1
        else:
            out.append(c)
            i += 1
    no_comments = "".join(out)

    # Drop preprocessor lines (#if, #ifdef, #else, #endif, #define, etc.)
    cleaned_lines = []
    cont = False
    for ln in no_comments.splitlines():
        s = ln.lstrip()
        if cont:
            cont = ln.rstrip().endswith("\\")
            continue
        if s.startswith("#"):
            cont = ln.rstrip().endswith("\\")
            continue
        cleaned_lines.append(ln)
    return "\n".join(cleaned_lines)


def find_matching(text: str, start: int, open_ch: str, close_ch: str) -> int:
    """Find index of matching close_ch starting at open_ch, skipping strings/chars."""
    n = len(text)
    depth = 0
    i = start
    while i < n:
        c = text[i]
        if c in ('"', "'"):
            q = c
            i += 1
            while i < n:
                if text[i] == "\\" and i + 1 < n:
                    i += 2
                    continue
                if text[i] == q:
                    i += 1
                    break
                i += 1
            continue
        if c == open_ch:
            depth += 1
        elif c == close_ch:
            depth -= 1
            if depth == 0:
                return i
        i += 1
    return n - 1


def skip_ws(text: str, i: int) -> int:
    n = len(text)
    while i < n and text[i].isspace():
        i += 1
    return i


def match_kw(text: str, i: int, kw: str) -> bool:
    if not text.startswith(kw, i):
        return False
    end = i + len(kw)
    if end < len(text) and (text[end].isalnum() or text[end] == "_"):
        return False
    return True


def compact_expr(expr: str, max_len: int = 62) -> str:
    s = re.sub(r"\s+", " ", expr).strip()
    if len(s) > max_len:
        s = s[: max_len - 3].rstrip() + "..."
    return s


# AST Node types for CFG generation
@dataclass
class Stmt:
    kind: str  # "action", "return", "break", "continue", "if", "while", "for", "do_while", "switch", "block"
    text: str = ""
    cond: str = ""
    body: List["Stmt"] = field(default_factory=list)
    else_body: List["Stmt"] = field(default_factory=list)
    cases: List[Tuple[str, List["Stmt"]]] = field(default_factory=list)


def parse_block_stmts(text: str, start: int, end: int) -> List[Stmt]:
    """Parse C statements inside text[start:end] into structured Stmt nodes."""
    stmts: List[Stmt] = []
    i = start
    while i < end:
        i = skip_ws(text, i)
        if i >= end:
            break
        stmt, i = parse_one_stmt(text, i, end)
        if stmt is not None:
            if stmt.kind == "block":
                stmts.extend(stmt.body)
            else:
                stmts.append(stmt)
    return stmts


def parse_one_stmt(text: str, i: int, end: int) -> Tuple[Optional[Stmt], int]:
    """Parse a single C statement starting at i within text[:end]."""
    i = skip_ws(text, i)
    if i >= end:
        return None, end

    ch = text[i]
    if ch == ";":
        return None, i + 1

    if ch == "{":
        close = find_matching(text, i, "{", "}")
        inner = parse_block_stmts(text, i + 1, min(close, end))
        return Stmt(kind="block", body=inner), min(close + 1, end)

    # if (...) stmt [else stmt]
    if match_kw(text, i, "if"):
        p = skip_ws(text, i + 2)
        if p < end and text[p] == "(":
            p_end = find_matching(text, p, "(", ")")
            cond = text[p + 1:p_end]
            then_stmt, nxt = parse_one_stmt(text, p_end + 1, end)
            then_list = then_stmt.body if (then_stmt and then_stmt.kind == "block") else ([then_stmt] if then_stmt else [])
            nxt2 = skip_ws(text, nxt)
            else_list: List[Stmt] = []
            if nxt2 < end and match_kw(text, nxt2, "else"):
                e_stmt, nxt = parse_one_stmt(text, nxt2 + 4, end)
                else_list = e_stmt.body if (e_stmt and e_stmt.kind == "block") else ([e_stmt] if e_stmt else [])
            return Stmt(kind="if", cond=cond, body=then_list, else_body=else_list), nxt

    # while (...) stmt
    if match_kw(text, i, "while"):
        p = skip_ws(text, i + 5)
        if p < end and text[p] == "(":
            p_end = find_matching(text, p, "(", ")")
            cond = text[p + 1:p_end]
            b_stmt, nxt = parse_one_stmt(text, p_end + 1, end)
            b_list = b_stmt.body if (b_stmt and b_stmt.kind == "block") else ([b_stmt] if b_stmt else [])
            return Stmt(kind="while", cond=cond, body=b_list), nxt

    # for (...) stmt
    if match_kw(text, i, "for"):
        p = skip_ws(text, i + 3)
        if p < end and text[p] == "(":
            p_end = find_matching(text, p, "(", ")")
            cond = text[p + 1:p_end]
            b_stmt, nxt = parse_one_stmt(text, p_end + 1, end)
            b_list = b_stmt.body if (b_stmt and b_stmt.kind == "block") else ([b_stmt] if b_stmt else [])
            return Stmt(kind="for", cond=cond, body=b_list), nxt

    # do stmt while (...);
    if match_kw(text, i, "do"):
        b_stmt, nxt = parse_one_stmt(text, i + 2, end)
        b_list = b_stmt.body if (b_stmt and b_stmt.kind == "block") else ([b_stmt] if b_stmt else [])
        nxt = skip_ws(text, nxt)
        cond = ""
        if nxt < end and match_kw(text, nxt, "while"):
            p = skip_ws(text, nxt + 5)
            if p < end and text[p] == "(":
                p_end = find_matching(text, p, "(", ")")
                cond = text[p + 1:p_end]
                nxt = skip_ws(text, p_end + 1)
                if nxt < end and text[nxt] == ";":
                    nxt += 1
        return Stmt(kind="do_while", cond=cond, body=b_list), nxt

    # switch (...) { case ...: ... }
    if match_kw(text, i, "switch"):
        p = skip_ws(text, i + 6)
        if p < end and text[p] == "(":
            p_end = find_matching(text, p, "(", ")")
            cond = text[p + 1:p_end]
            b = skip_ws(text, p_end + 1)
            if b < end and text[b] == "{":
                b_end = find_matching(text, b, "{", "}")
                cases = parse_switch_cases(text, b + 1, min(b_end, end))
                return Stmt(kind="switch", cond=cond, cases=cases), min(b_end + 1, end)

    # return ...;
    if match_kw(text, i, "return"):
        semi = find_stmt_semicolon(text, i, end)
        expr = text[i + 6:semi].strip()
        return Stmt(kind="return", text=expr), min(semi + 1, end)

    # break;
    if match_kw(text, i, "break"):
        semi = find_stmt_semicolon(text, i, end)
        return Stmt(kind="break"), min(semi + 1, end)

    # continue;
    if match_kw(text, i, "continue"):
        semi = find_stmt_semicolon(text, i, end)
        return Stmt(kind="continue"), min(semi + 1, end)

    # Skip standalone labels like `done:`
    m_lbl = re.match(r"([A-Za-z_]\w*)\s*:(?!:)", text[i:end])
    if m_lbl and m_lbl.group(1) not in ("case", "default"):
        return None, i + m_lbl.end()

    # Plain expression / declaration statement up to ';'
    semi = find_stmt_semicolon(text, i, end)
    raw = text[i:semi].strip()
    if not raw:
        return None, min(semi + 1, end)
    return Stmt(kind="action", text=raw), min(semi + 1, end)


def find_stmt_semicolon(text: str, i: int, end: int) -> int:
    """Find the terminating ';' of a statement, respecting (), {}, and string literals."""
    pdepth = 0
    bdepth = 0
    while i < end:
        c = text[i]
        if c in ('"', "'"):
            q = c
            i += 1
            while i < end:
                if text[i] == "\\" and i + 1 < end:
                    i += 2
                    continue
                if text[i] == q:
                    i += 1
                    break
                i += 1
            continue
        if c == "(":
            pdepth += 1
        elif c == ")":
            pdepth = max(0, pdepth - 1)
        elif c == "{":
            bdepth += 1
        elif c == "}":
            if bdepth > 0:
                bdepth -= 1
            else:
                return i
        elif c == ";" and pdepth == 0 and bdepth == 0:
            return i
        i += 1
    return end


def parse_switch_cases(text: str, start: int, end: int) -> List[Tuple[str, List[Stmt]]]:
    """Parse case/default groups inside a switch body."""
    cases: List[Tuple[str, List[Stmt]]] = []
    cur_labels: List[str] = []
    cur_stmts: List[Stmt] = []
    i = start
    while i < end:
        i = skip_ws(text, i)
        if i >= end:
            break
        if match_kw(text, i, "case") or match_kw(text, i, "default"):
            if cur_labels and cur_stmts:
                cases.append((" / ".join(cur_labels), cur_stmts))
                cur_labels = []
                cur_stmts = []
            # Read up to ':'
            colon = text.find(":", i, end)
            if colon == -1:
                break
            lbl = re.sub(r"\s+", " ", text[i:colon]).strip()
            lbl = re.sub(r"^case\s+", "", lbl)
            cur_labels.append(lbl)
            i = colon + 1
            continue
        st, i = parse_one_stmt(text, i, end)
        if st is not None:
            if st.kind == "block":
                cur_stmts.extend(st.body)
            else:
                cur_stmts.append(st)
    if cur_labels:
        cases.append((" / ".join(cur_labels), cur_stmts))
    return cases


# ---------------------------------------------------------------------------
# Mermaid Flowchart Builder
# ---------------------------------------------------------------------------

def sanitize_mmd(text: str) -> str:
    """Escape text for safe rendering inside quoted Mermaid labels."""
    s = text.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    s = s.replace('"', "'").replace("`", "'").replace("\r", " ").replace("\n", " ")
    s = re.sub(r"\s+", " ", s).strip()
    return s


def is_pure_var_decl(stmt_text: str) -> bool:
    """Return True if statement is an uninitialized local variable declaration (e.g. `uint8_t i`)."""
    if "=" in stmt_text or "(" in stmt_text:
        return False
    return bool(re.match(r"^(?:const\s+|volatile\s+|static\s+)?[A-Za-z_]\w*(?:\s*\*+)?\s+[A-Za-z_]\w*(?:\s*\[\s*[^\]]*\s*\])?$", stmt_text.strip()))


class MermaidBuilder:
    def __init__(self, func: ExtractedFunc) -> None:
        self.func = func
        self.nid = 0
        self.lines: List[str] = []
        self.edges: List[str] = []
        self.node_classes: Dict[str, List[str]] = {
            "startNode": [],
            "endNode": [],
            "decNode": [],
            "actNode": [],
            "retNode": [],
        }
        self.end_id: Optional[str] = None

    def new_id(self, prefix: str = "N") -> str:
        self.nid += 1
        return f"{prefix}{self.nid}"

    def add_node(self, shape: str, label: str, cls: str, prefix: str = "N") -> str:
        nid = self.new_id(prefix)
        if shape == "stadium":
            self.lines.append(f'    {nid}(["{label}"])')
        elif shape == "diamond":
            self.lines.append(f'    {nid}{{"{label}"}}')
        else:
            self.lines.append(f'    {nid}["{label}"]')
        self.node_classes[cls].append(nid)
        return nid

    def add_edge(self, src: str, dst: str, label: str = "") -> None:
        if label:
            lbl = sanitize_mmd(label)
            self.edges.append(f'    {src} -->|"{lbl}"| {dst}')
        else:
            self.edges.append(f"    {src} --> {dst}")

    def connect_exits(self, exits: List[Tuple[str, str]], dst: str) -> None:
        for src, lbl in exits:
            self.add_edge(src, dst, lbl)

    def get_end_id(self) -> str:
        if self.end_id is None:
            self.end_id = self.add_node("stadium", "End", "endNode", "E")
        return self.end_id

    def build(self) -> str:
        params_short = compact_expr(self.func.params, 56) if self.func.params else "void"
        title = f"<b>{sanitize_mmd(self.func.name)}({sanitize_mmd(params_short)})</b>"
        if self.func.brief:
            brief_short = compact_expr(self.func.brief, 72)
            title += f"<br/>{sanitize_mmd(brief_short)}"
        start_id = self.add_node("stadium", title, "startNode", "S")

        cleaned = clean_c_body(self.func.body)
        stmts = parse_block_stmts(cleaned, 0, len(cleaned))
        exits = self.emit_stmts(stmts, [(start_id, "")], break_exits=None, cont_target=None)

        if exits:
            end_id = self.get_end_id()
            self.connect_exits(exits, end_id)

        out = [
            "flowchart TD",
            f"    %% Module Unit Design (MUD) — {self.func.source_file}:{self.func.start_line}",
            f"    %% Function: {self.func.name}",
            "    classDef startNode fill:#0f172a,stroke:#0284c7,stroke-width:2px,color:#f8fafc",
            "    classDef endNode fill:#1e293b,stroke:#64748b,stroke-width:2px,color:#f8fafc",
            "    classDef decNode fill:#fef3c7,stroke:#d97706,stroke-width:2px,color:#451a03",
            "    classDef actNode fill:#eff6ff,stroke:#2563eb,stroke-width:1.6px,color:#1e3a8a",
            "    classDef retNode fill:#dcfce7,stroke:#16a34a,stroke-width:2px,color:#14532d",
            "",
        ]
        out.extend(self.lines)
        out.append("")
        out.extend(self.edges)
        out.append("")
        for cls, nids in self.node_classes.items():
            if nids:
                out.append(f"    class {','.join(nids)} {cls}")
        return "\n".join(out) + "\n"

    def emit_stmts(
        self,
        stmts: List[Stmt],
        incoming: List[Tuple[str, str]],
        break_exits: Optional[List[Tuple[str, str]]],
        cont_target: Optional[str],
    ) -> List[Tuple[str, str]]:
        """Emit Mermaid nodes/edges for a statement list; return open fall-through exits."""
        cur = incoming
        idx = 0
        n = len(stmts)

        while idx < n and cur:
            st = stmts[idx]

            # Group up to 4 consecutive non-branching action statements into one readable box
            if st.kind == "action":
                batch: List[str] = []
                while idx < n and stmts[idx].kind == "action":
                    txt = stmts[idx].text.strip()
                    if not is_pure_var_decl(txt):
                        batch.append(compact_expr(txt, 62))
                    idx += 1
                    if len(batch) >= 4:
                        break
                if batch:
                    lbl = "<br/>".join(sanitize_mmd(x) for x in batch)
                    nid = self.add_node("rect", lbl, "actNode", "A")
                    self.connect_exits(cur, nid)
                    cur = [(nid, "")]
                continue

            idx += 1

            if st.kind == "return":
                ret_lbl = f"Return {sanitize_mmd(compact_expr(st.text, 52))}" if st.text else "Return"
                nid = self.add_node("stadium", ret_lbl, "retNode", "R")
                self.connect_exits(cur, nid)
                cur = []

            elif st.kind == "break":
                if break_exits is not None:
                    break_exits.extend(cur)
                cur = []

            elif st.kind == "continue":
                if cont_target is not None:
                    self.connect_exits(cur, cont_target)
                cur = []

            elif st.kind == "if":
                cond_lbl = sanitize_mmd(compact_expr(st.cond, 54)) + "?"
                did = self.add_node("diamond", cond_lbl, "decNode", "D")
                self.connect_exits(cur, did)
                then_exits = self.emit_stmts(st.body, [(did, "Yes")], break_exits, cont_target)
                if st.else_body:
                    else_exits = self.emit_stmts(st.else_body, [(did, "No")], break_exits, cont_target)
                else:
                    else_exits = [(did, "No")]
                cur = then_exits + else_exits

            elif st.kind in ("while", "for"):
                prefix = "Loop: " if st.kind == "for" else "While: "
                cond_lbl = prefix + sanitize_mmd(compact_expr(st.cond, 50)) + "?"
                did = self.add_node("diamond", cond_lbl, "decNode", "L")
                self.connect_exits(cur, did)
                local_breaks: List[Tuple[str, str]] = []
                body_exits = self.emit_stmts(st.body, [(did, "Yes")], local_breaks, did)
                # Back-edge from loop body end to loop condition
                self.connect_exits(body_exits, did)
                cur = [(did, "No")] + local_breaks

            elif st.kind == "do_while":
                entry_id = self.add_node("rect", "Do loop body", "actNode", "L")
                self.connect_exits(cur, entry_id)
                local_breaks = []
                body_exits = self.emit_stmts(st.body, [(entry_id, "")], local_breaks, entry_id)
                cond_lbl = "While: " + sanitize_mmd(compact_expr(st.cond, 50)) + "?"
                did = self.add_node("diamond", cond_lbl, "decNode", "D")
                self.connect_exits(body_exits, did)
                self.add_edge(did, entry_id, "Yes")
                cur = [(did, "No")] + local_breaks

            elif st.kind == "switch":
                cond_lbl = "Switch: " + sanitize_mmd(compact_expr(st.cond, 50))
                sid = self.add_node("diamond", cond_lbl, "decNode", "SW")
                self.connect_exits(cur, sid)
                local_breaks = []
                fall_exits: List[Tuple[str, str]] = []
                has_default = False
                for case_lbl, case_stmts in st.cases:
                    if "default" in case_lbl:
                        has_default = True
                    case_in = [(sid, compact_expr(case_lbl, 34))] + fall_exits
                    fall_exits = self.emit_stmts(case_stmts, case_in, local_breaks, cont_target)
                cur = local_breaks + fall_exits
                if not has_default:
                    cur.append((sid, "Other"))

        return cur


# ---------------------------------------------------------------------------
# Fast Offline Batch Mermaid -> PNG Renderer (Persistent Headless Edge + CDP)
# ---------------------------------------------------------------------------

def find_browser() -> Path:
    candidates = [
        Path(r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"),
        Path(r"C:\Program Files\Microsoft\Edge\Application\msedge.exe"),
        Path(r"C:\Program Files\Google\Chrome\Application\chrome.exe"),
        Path(r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe"),
    ]
    for p in candidates:
        if p.exists():
            return p
    for name in ("msedge", "chromium", "chrome"):
        found = shutil.which(name)
        if found:
            return Path(found)
    raise RuntimeError("No headless Edge/Chromium browser found.")


def find_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class CdpSession:
    """Minimal synchronous Chrome DevTools Protocol client over websocket-client."""

    def __init__(self, ws_url: str) -> None:
        import websocket  # type: ignore

        self.ws = websocket.create_connection(ws_url, timeout=30)
        self.msg_id = 0

    def send(self, method: str, params: Optional[dict] = None) -> dict:
        self.msg_id += 1
        req_id = self.msg_id
        payload = {"id": req_id, "method": method}
        if params:
            payload["params"] = params
        self.ws.send(json.dumps(payload))
        while True:
            raw = self.ws.recv()
            msg = json.loads(raw)
            if msg.get("id") == req_id:
                if "error" in msg:
                    raise RuntimeError(f"CDP {method} error: {msg['error']}")
                return msg.get("result", {})

    def close(self) -> None:
        try:
            self.ws.close()
        except Exception:
            pass


def batch_render_pngs(mmd_files: List[Path], scale: float = 2.0) -> Tuple[int, List[str]]:
    """Render all .mmd files to sibling .png files via one headless Edge instance."""
    browser = find_browser()
    port = find_free_port()
    tmp_dir = Path(tempfile.mkdtemp(prefix="mud_render_"))
    user_data = tmp_dir / "profile"
    user_data.mkdir()

    # Create host HTML page that loads local mermaid.min.js once
    host_html = tmp_dir / "host.html"
    mermaid_uri = MERMAID_JS.resolve().as_uri()
    host_html.write_text(
        f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<style>
  html, body {{ margin: 0; padding: 0; background: #ffffff; font-family: "Segoe UI", Arial, sans-serif; }}
  #wrap {{ display: inline-block; padding: 16px; background: #ffffff; }}
</style>
<script src="{mermaid_uri}"></script>
</head>
<body>
<div id="wrap"><div id="out"></div></div>
<script>
mermaid.initialize({{
  startOnLoad: false,
  theme: "default",
  securityLevel: "loose",
  flowchart: {{
    useMaxWidth: false,
    htmlLabels: true,
    curve: "basis",
    nodeSpacing: 34,
    rankSpacing: 46,
    padding: 14
  }},
  fontFamily: "Segoe UI, Arial, sans-serif",
  fontSize: 13
}});
let renderSeq = 0;
window.renderMmd = async function(code) {{
  renderSeq++;
  const out = document.getElementById("out");
  out.innerHTML = "";
  try {{
    const {{ svg }} = await mermaid.render("mud_svg_" + renderSeq, code);
    out.innerHTML = svg;
    const svgEl = out.querySelector("svg");
    if (svgEl) {{
      svgEl.style.maxWidth = "none";
    }}
    const rect = document.getElementById("wrap").getBoundingClientRect();
    return JSON.stringify({{
      ok: true,
      width: Math.ceil(rect.width),
      height: Math.ceil(rect.height)
    }});
  }} catch (e) {{
    return JSON.stringify({{ ok: false, error: String(e) }});
  }}
}};
</script>
</body>
</html>
""",
        encoding="utf-8",
    )

    cmd = [
        str(browser),
        "--headless=new",
        "--disable-gpu",
        "--no-sandbox",
        "--disable-dev-shm-usage",
        "--allow-file-access-from-files",
        f"--remote-debugging-port={port}",
        f"--user-data-dir={user_data}",
        host_html.resolve().as_uri(),
    ]
    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    ok_count = 0
    errors: List[str] = []
    cdp: Optional[CdpSession] = None
    try:
        # Wait for DevTools JSON endpoint
        ws_url = None
        for _ in range(80):
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}/json/list", timeout=1.0) as resp:
                    targets = json.loads(resp.read().decode("utf-8"))
                    for t in targets:
                        if t.get("type") == "page" and "webSocketDebuggerUrl" in t:
                            ws_url = t["webSocketDebuggerUrl"]
                            break
                if ws_url:
                    break
            except Exception:
                time.sleep(0.15)
        if not ws_url:
            raise RuntimeError("Timed out waiting for headless Edge CDP endpoint.")

        cdp = CdpSession(ws_url)
        cdp.send("Page.enable")
        cdp.send("Runtime.enable")
        # Ensure mermaid script has loaded
        for _ in range(50):
            r = cdp.send("Runtime.evaluate", {"expression": "typeof window.renderMmd === 'function'", "returnByValue": True})
            if r.get("result", {}).get("value") is True:
                break
            time.sleep(0.1)

        total = len(mmd_files)
        for idx, mmd_path in enumerate(mmd_files, 1):
            code = mmd_path.read_text(encoding="utf-8")
            expr = f"window.renderMmd({json.dumps(code)})"
            res = cdp.send("Runtime.evaluate", {"expression": expr, "awaitPromise": True, "returnByValue": True})
            val_str = res.get("result", {}).get("value", "")
            meta = json.loads(val_str) if val_str else {"ok": False, "error": "empty result"}
            if not meta.get("ok"):
                errors.append(f"{mmd_path.relative_to(REPO_ROOT)}: {meta.get('error')}")
                continue

            w = max(64, int(meta["width"]))
            h = max(64, int(meta["height"]))
            # Cap effective scale for huge diagrams so Chromium screenshot stays crisp & fast
            eff_scale = scale
            if max(w, h) * eff_scale > 12000:
                eff_scale = max(1.0, 12000.0 / max(w, h))

            shot = cdp.send(
                "Page.captureScreenshot",
                {
                    "format": "png",
                    "captureBeyondViewport": True,
                    "fromSurface": True,
                    "clip": {"x": 0, "y": 0, "width": w, "height": h, "scale": eff_scale},
                },
            )
            png_bytes = base64.b64decode(shot["data"])
            png_path = mmd_path.with_suffix(".png")
            png_path.write_bytes(png_bytes)
            ok_count += 1
            if idx % 50 == 0 or idx == total:
                print(f"  Rendered {idx}/{total} PNGs ({ok_count} OK, {len(errors)} errors)...", flush=True)
    finally:
        if cdp is not None:
            cdp.close()
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except Exception:
            proc.kill()
        shutil.rmtree(tmp_dir, ignore_errors=True)

    return ok_count, errors


# ---------------------------------------------------------------------------
# Main CLI Entry Point
# ---------------------------------------------------------------------------

def main() -> int:
    parser = argparse.ArgumentParser(description="Generate Docs/MUD/ Mermaid flowcharts (.mmd + .png) for all SW modules.")
    parser.add_argument("--no-png", action="store_true", help="Generate .mmd and README.md only (skip PNG rendering).")
    parser.add_argument("--scale", type=float, default=1.5, help="PNG device scale factor (default: 1.5).")
    parser.add_argument("--only", type=str, default="", help="Only generate a single module folder name.")
    args = parser.parse_args()

    MUD_ROOT.mkdir(parents=True, exist_ok=True)
    all_mmd_files: List[Path] = []
    module_summary: List[Tuple[str, List[str], List[Tuple[str, str]]]] = []

    for mod_name, rel_files in MODULES:
        if args.only and mod_name != args.only:
            continue
        mod_dir = MUD_ROOT / mod_name
        if mod_dir.exists():
            shutil.rmtree(mod_dir)
        mod_dir.mkdir(parents=True, exist_ok=True)

        used_names: Dict[str, int] = {}
        mod_funcs: List[Tuple[str, str]] = []

        for rel in rel_files:
            src_path = REPO_ROOT / rel
            if not src_path.exists():
                print(f"[WARN] Missing source file: {rel}", file=sys.stderr)
                continue
            funcs = extract_functions_from_file(src_path, rel)
            for fn in funcs:
                base_name = fn.name
                count = used_names.get(base_name, 0) + 1
                used_names[base_name] = count
                stem = base_name if count == 1 else f"{base_name}_{count}"

                mmd_text = MermaidBuilder(fn).build()
                mmd_path = mod_dir / f"{stem}.mmd"
                mmd_path.write_text(mmd_text, encoding="utf-8")
                all_mmd_files.append(mmd_path)
                mod_funcs.append((stem, fn.brief or f"Flowchart for {fn.name} ({rel}:{fn.start_line})"))

        module_summary.append((mod_name, rel_files, mod_funcs))
        print(f"[{mod_name}] Generated {len(mod_funcs)} flowcharts (.mmd)")

    # Write Docs/MUD/README.md master index (when full run)
    if not args.only:
        readme_lines = [
            "# Module Unit Design (MUD) — Function Flowcharts",
            "",
            "Auto-generated Mermaid flowcharts (`.mmd` and `.png`) for every function across all software modules in **BldcMtrDrv**.",
            "",
            f"- **Total Modules**: {len(module_summary)}",
            f"- **Total Function Flowcharts**: {len(all_mmd_files)} (`.mmd` + `.png` pairs)",
            "- **Generator**: `Tools/MudGen/generate_mud.py`",
            "",
            "## Module Index",
            "",
            "| Module Folder | Source Files | Functions |",
            "|---|---|---:|",
        ]
        for mod_name, rel_files, mod_funcs in module_summary:
            srcs = ", ".join(f"`{r}`" for r in rel_files)
            readme_lines.append(f"| [`{mod_name}/`](./{mod_name}/) | {srcs} | {len(mod_funcs)} |")
        readme_lines.append("")
        (MUD_ROOT / "README.md").write_text("\n".join(readme_lines), encoding="utf-8")

    print(f"\nTotal .mmd flowcharts generated: {len(all_mmd_files)}")

    if not args.no_png and all_mmd_files:
        print(f"Batch-rendering {len(all_mmd_files)} PNGs via persistent headless Edge (scale={args.scale})...")
        t0 = time.time()
        ok_count, errors = batch_render_pngs(all_mmd_files, scale=args.scale)
        elapsed = time.time() - t0
        print(f"Done in {elapsed:.1f}s: {ok_count}/{len(all_mmd_files)} PNGs rendered, {len(errors)} errors.")
        if errors:
            for e in errors[:20]:
                print(f"  [ERROR] {e}", file=sys.stderr)
            return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
