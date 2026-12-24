#!/usr/bin/env python3
"""P02：檢查圖與程式是否一致（AGENTS.md II-4）。只用 Python 標準函式庫。

    python tools/check_diagrams.py          # 有不一致時結束碼 1

檢查三件事：
1. PNG：每個 diagrams/*.puml 都有 PNG，而且 PNG 內嵌的原始碼（PlantUML 會寫進 iTXt「plantuml」）
   和目前的 .puml 相同；不同代表 .puml 改了但沒重新產生 PNG。
2. 類別圖：所有 diagrams/class_*.puml 合起來看（同一個套件可以分散在幾張圖），每個套件對應的程式檔裡，
   - 已實作的類別：欄位與公開方法要和圖逐字相同（雙向：圖有程式沒有、程式有圖沒有都算錯）；
   - 程式裡有、圖裡沒有的公開類別算錯；
   - common/ 底下不屬於任何套件的 .py 算錯；
   - 圖裡有、程式還沒寫的類別只列為「未實作」，不算錯（各工作陸續完成）；
   - 標 <<ref>> 的類別只是參照，必須在另一張圖有完整定義；同一個類別定義兩次算錯。
3. 狀態機：state_mission_fsm.puml 與 common/mission/states.py 的 MissionState、MissionEvent、TRANSITIONS
   （dict：(MissionState, MissionEvent) → MissionState）逐一比對；群組（ACTIVE）的轉移展開到每個子狀態，
   同一條線上用 \\n 分開的多個事件展開成多個轉移。
   states.py 還不存在時列為「未檢查」，不算錯。

比對的是名稱，不比對型別註記。
"""
from __future__ import annotations

import argparse
import ast
import importlib.util
import re
import struct
import sys
import zlib
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]

_IDENT = r"[A-Za-z_]\w*"


@dataclass
class Report:
    errors: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)


# ---------------------------------------------------------------- 1. PNG

def png_embedded_source(png: Path) -> str | None:
    data = png.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        return None
    i = 8
    while i + 8 <= len(data):
        (n,) = struct.unpack(">I", data[i:i + 4])
        ctype, body = data[i + 4:i + 8], data[i + 8:i + 8 + n]
        if ctype == b"iTXt" and body.startswith(b"plantuml\0"):
            rest = body.split(b"\0", 1)[1]
            compressed, rest = rest[0], rest[2:]
            _lang, rest = rest.split(b"\0", 1)
            _translated, text = rest.split(b"\0", 1)
            return (zlib.decompress(text) if compressed else text).decode("utf-8")
        i += 12 + n
    return None


def _normalize_source(text: str) -> str:
    # PlantUML 內嵌時會把 en dash、em dash 換成連字號
    text = text.replace("\r\n", "\n").replace("–", "-").replace("—", "-").lstrip("﻿")
    return "\n".join(line.rstrip() for line in text.strip().splitlines())


def check_pngs(diagrams: Path, report: Report) -> None:
    for puml in sorted(diagrams.glob("*.puml")):
        png = puml.with_suffix(".png")
        if not png.is_file():
            report.errors.append(f"{png.name} 不存在：重新產生 PNG")
            continue
        embedded = png_embedded_source(png)
        if embedded is None:
            report.errors.append(f"{png.name} 沒有內嵌 PlantUML 原始碼，無法確認是否最新：重新產生 PNG")
        elif _normalize_source(puml.read_text(encoding="utf-8")) not in _normalize_source(embedded):
            report.errors.append(f"{png.name} 比 {puml.name} 舊（內嵌原始碼不同）：重新產生 PNG")


# ---------------------------------------------------------------- 2. 類別圖

@dataclass
class DiagramClass:
    name: str
    kind: str          # class、enum、interface
    package: str
    fields: set[str] = field(default_factory=set)
    methods: set[str] = field(default_factory=set)
    members: set[str] = field(default_factory=set)
    is_ref: bool = False   # <<ref>>：完整定義在別張圖
    members_listed: bool = True   # enum 的成員寫成說明文字（例如「見 state_mission_fsm」）時不比對


_MODIFIERS = re.compile(r"^(\{(static|abstract|classifier)\}\s*)+")   # PlantUML 成員修飾字

def parse_class_diagram(text: str) -> list[DiagramClass]:
    classes: list[DiagramClass] = []
    package = None
    current: DiagramClass | None = None
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("'"):
            continue
        if current is None and line == "}":
            package = None
            continue
        if current is not None:
            if line == "}":
                current = None
                continue
            line = _MODIFIERS.sub("", line)   # {static} from_yaml(...)、{abstract} step(...) 照一般成員比對
            m = re.match(rf"^({_IDENT})\s*\(.*\)\s*(:.*)?$", line)
            if m:
                current.methods.add(m.group(1))
                continue
            m = re.match(rf"^({_IDENT})\s*:", line)
            if m:
                current.fields.add(m.group(1))
                continue
            if current.kind == "enum":
                if re.fullmatch(r"[A-Z][A-Z0-9_]*", line):
                    current.members.add(line)
                else:
                    current.members_listed = False
            continue
        m = re.match(r'^package\s+"([^"]+)"', line)
        if m:
            package = m.group(1)
            continue
        m = re.match(rf"^(class|enum|interface)\s+({_IDENT})(\s*<<[^>]*>>)?\s*(\{{)?\s*$", line)
        if m:
            is_ref = (m.group(3) or "").strip() == "<<ref>>"
            if package is None and not is_ref:
                raise ValueError(f"類別 {m.group(2)} 不在任何 package 裡")
            cls = DiagramClass(name=m.group(2), kind=m.group(1), package=package or "", is_ref=is_ref)
            classes.append(cls)
            if m.group(4):
                current = cls
            continue
    return classes


def package_paths(package: str, root: Path) -> list[Path]:
    """套件名稱 → 對應的程式檔或資料夾，例如 common.detection／geometry（A）→ common/detection.py、common/geometry.py。"""
    name = re.split(r"[（(]", package, maxsplit=1)[0].strip()
    if name.startswith("ros2/"):
        pkg = name.split("/", 1)[1]
        return [root / "ros2" / pkg / pkg]
    paths = []
    for part in name.split("／"):
        part = part.strip()
        if not part.startswith("common."):
            part = "common." + part
        rel = Path(*part.split("."))
        paths.append(root / rel.with_suffix(".py") if (root / rel.with_suffix(".py")).is_file() else root / rel)
    return paths


def _python_files(paths: list[Path]) -> list[Path]:
    files = []
    for p in paths:
        if p.is_file() and p.suffix == ".py":
            files.append(p)
        elif p.is_dir():
            files.extend(sorted(p.rglob("*.py")))
    return files


@dataclass
class CodeClass:
    name: str
    path: Path
    is_enum: bool
    fields: set[str]
    methods: set[str]


def _is_public(name: str) -> bool:
    return not name.startswith("_")


def parse_code_classes(path: Path) -> list[CodeClass]:
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    out = []
    for node in tree.body:
        if not isinstance(node, ast.ClassDef) or not _is_public(node.name):
            continue
        bases = {ast.unparse(b) for b in node.bases}
        is_enum = any(b.split(".")[-1] in ("Enum", "IntEnum", "StrEnum") for b in bases)
        fields: set[str] = set()
        methods: set[str] = set()
        for item in node.body:
            if isinstance(item, ast.AnnAssign) and isinstance(item.target, ast.Name):
                fields.add(item.target.id)
            elif isinstance(item, ast.Assign):
                for t in item.targets:
                    if isinstance(t, ast.Name):
                        fields.add(t.id)
            elif isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef)):
                if _is_public(item.name):
                    methods.add(item.name)
                if item.name == "__init__":
                    for sub in ast.walk(item):
                        targets = sub.targets if isinstance(sub, ast.Assign) else (
                            [sub.target] if isinstance(sub, ast.AnnAssign) else [])
                        for t in targets:
                            if (isinstance(t, ast.Attribute) and isinstance(t.value, ast.Name)
                                    and t.value.id == "self"):
                                fields.add(t.attr)
        out.append(CodeClass(node.name, path, is_enum, {f for f in fields if _is_public(f)}, methods))
    return out


def load_class_diagrams(diagrams: Path, report: Report) -> list[DiagramClass]:
    """讀所有 class_*.puml，回傳有完整定義的類別；重複定義與找不到定義的 <<ref>> 記成錯誤。"""
    defined: dict[str, tuple[DiagramClass, str]] = {}
    refs: list[tuple[str, str]] = []
    pumls = sorted(diagrams.glob("class_*.puml"))
    if not pumls:
        report.errors.append("diagrams/ 沒有任何 class_*.puml")
    for puml in pumls:
        for c in parse_class_diagram(puml.read_text(encoding="utf-8")):
            if c.is_ref:
                refs.append((c.name, puml.name))
            elif c.name in defined:
                report.errors.append(f"{puml.name}：{c.name} 已在 {defined[c.name][1]} 定義，這裡要改成 <<ref>>")
            else:
                defined[c.name] = (c, puml.name)
    for name, where in refs:
        if name not in defined:
            report.errors.append(f"{where}：<<ref>> {name} 在其他類別圖找不到定義")
    return [c for c, _ in defined.values()]


def check_classes(root: Path, report: Report) -> None:
    by_package: dict[str, list[DiagramClass]] = {}
    for c in load_class_diagrams(root / "diagrams", report):
        by_package.setdefault(c.package, []).append(c)

    covered: set[Path] = set()
    for package, dclasses in by_package.items():
        files = _python_files(package_paths(package, root))
        covered.update(f.resolve() for f in files)
        code = {c.name: c for f in files for c in parse_code_classes(f)}
        names = {d.name for d in dclasses}
        for d in dclasses:
            c = code.get(d.name)
            if c is None:
                report.notes.append(f"未實作：{d.name}（{package}）")
                continue
            where = c.path.relative_to(root).as_posix()
            if d.kind == "enum":
                if not c.is_enum:
                    report.errors.append(f"{where}：{d.name} 在圖上是 enum，程式不是 Enum")
                elif d.members_listed:
                    _diff_names(report, where, d.name, "成員", d.members, c.fields)
                _diff_names(report, where, d.name, "方法", d.methods, c.methods)
                continue
            if d.kind != "interface":
                _diff_names(report, where, d.name, "欄位", d.fields, c.fields)
            _diff_names(report, where, d.name, "方法", d.methods, c.methods)
        for name, c in code.items():
            if name not in names:
                report.errors.append(f"{c.path.relative_to(root).as_posix()}：公開類別 {name} 不在類別圖（class_*.puml）的"
                                     f"「{package}」：先改圖，或改成私有（前加底線）")

    for f in _python_files([root / "common"]):
        if f.resolve() not in covered and f.name != "__init__.py":
            report.errors.append(f"{f.relative_to(root).as_posix()} 不屬於類別圖（class_*.puml）的任何套件")


def _diff_names(report: Report, where: str, cls: str, what: str, diagram: set[str], code: set[str]) -> None:
    if diagram - code:
        report.errors.append(f"{where}：{cls} 缺少圖上的{what} {sorted(diagram - code)}")
    if code - diagram:
        report.errors.append(f"{where}：{cls} 有圖上沒有的公開{what} {sorted(code - diagram)}")


# ---------------------------------------------------------------- 3. 狀態機

@dataclass
class Fsm:
    states: set[str]
    events: set[str]
    transitions: set[tuple[str, str, str]]


def _fsm_lines(text: str) -> Iterator[str]:
    """去掉空行、註解（' 與 /' '/）、note 區塊，只留狀態與轉移會出現的行。"""
    end: tuple[str, ...] = ()        # 正在略過的區塊的結尾
    for raw in text.splitlines():
        line = raw.strip()
        if end:
            if line.endswith(end):
                end = ()
        elif line.startswith("/'"):
            end = () if "'/" in line[2:] else ("'/",)
        elif re.match(r"^note\b", line):
            end = () if ":" in line else ("end note", "endnote")
        elif line and not line.startswith("'"):
            yield line


def parse_fsm(text: str) -> Fsm:
    """群組的轉移展開到群組內每個狀態；寫法不支援的箭頭（例如 -[#red]->、沒空白）直接報錯，不靜默略過。"""
    groups: dict[str, set[str]] = {}
    stack: list[str] = []
    states: set[str] = set()
    raw_transitions: list[tuple[str, str, str]] = []
    for line in _fsm_lines(text):
        m = re.match(rf"^state\s+({_IDENT})\s*\{{\s*$", line)
        if m:
            groups[m.group(1)] = set()
            stack.append(m.group(1))
            continue
        if line == "}" and stack:
            stack.pop()
            continue
        m = re.match(rf"^state\s+({_IDENT})\b", line)
        if m:
            states.add(m.group(1))
            for g in stack:
                groups[g].add(m.group(1))
            continue
        m = re.match(rf"^(\[\*\]|{_IDENT})\s*-[\w-]*->\s*(\[\*\]|{_IDENT})\s*(?::\s*({_IDENT}(?:\\n{_IDENT})*))?\s*$", line)
        if m:
            src, dst, label = m.groups()
            for s in (src, dst):
                if s != "[*]":
                    states.add(s)
                    for g in stack:
                        groups[g].add(s)
            if "[*]" in (src, dst):
                continue
            if label is None:
                raise ValueError(f"轉移沒有事件：{line}")
            raw_transitions.extend((src, event, dst) for event in label.split("\\n"))
        elif "->" in line:
            raise ValueError(f"無法解析的轉移：{line!r}")
    states -= set(groups)
    transitions = set()
    for src, event, dst in raw_transitions:
        if dst in groups:
            raise ValueError(f"轉移指向群組 {dst}，無法對應到單一狀態")
        sources = sorted(groups[src] - set(groups)) if src in groups else [src]
        for s in sources:
            transitions.add((s, event, dst))
    return Fsm(states, {e for _, e, _ in transitions}, transitions)


def load_code_fsm(path: Path, root: Path) -> Fsm:
    sys.path.insert(0, str(root))
    try:
        spec = importlib.util.spec_from_file_location("_wildbot_states_under_check", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        sys.path.remove(str(root))
    for name in ("MissionState", "MissionEvent", "TRANSITIONS"):
        if not hasattr(module, name):
            raise ValueError(f"{path.name} 沒有 {name}")

    def nm(x) -> str:
        return x.name if hasattr(x, "name") else str(x)
    transitions = {(nm(s), nm(e), nm(d)) for (s, e), d in module.TRANSITIONS.items()}
    return Fsm({m.name for m in module.MissionState}, {m.name for m in module.MissionEvent}, transitions)


def check_fsm(root: Path, report: Report) -> None:
    code_path = root / "common" / "mission" / "states.py"
    if not code_path.is_file():
        report.notes.append("未檢查狀態機：common/mission/states.py 還不存在（M03）")
        return
    diagram = parse_fsm((root / "diagrams" / "state_mission_fsm.puml").read_text(encoding="utf-8"))
    try:
        code = load_code_fsm(code_path, root)
    except Exception as e:  # noqa: BLE001 — 匯入失敗本身就是要回報的錯誤
        report.errors.append(f"common/mission/states.py 無法載入或格式不符：{e}")
        return
    where = "common/mission/states.py"
    _diff_names(report, where, "MissionState", "狀態", diagram.states, code.states)
    _diff_names(report, where, "MissionEvent", "事件", diagram.events, code.events)
    for t in sorted(diagram.transitions - code.transitions):
        report.errors.append(f"{where}：TRANSITIONS 缺少 {t[0]} --{t[1]}--> {t[2]}")
    for t in sorted(code.transitions - diagram.transitions):
        report.errors.append(f"{where}：TRANSITIONS 有圖上沒有的 {t[0]} --{t[1]}--> {t[2]}")


# ---------------------------------------------------------------- main

def run(root: Path) -> Report:
    report = Report()
    check_pngs(root / "diagrams", report)
    check_classes(root, report)
    check_fsm(root, report)
    return report


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=REPO_ROOT)
    args = ap.parse_args()
    report = run(args.root)
    for n in report.notes:
        print(f"提醒：{n}")
    for e in report.errors:
        print(f"錯誤：{e}")
    print(f"圖表檢查：{len(report.errors)} 個錯誤、{len(report.notes)} 個提醒")
    return 1 if report.errors else 0


if __name__ == "__main__":
    sys.exit(main())
