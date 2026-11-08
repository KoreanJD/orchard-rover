"""KiCad S-expression 읽기·쓰기 (최소 구현).

리스트는 파이썬 list, 기호는 str, 따옴표 문자열은 QStr, 수는 원문 str로 둔다.
원문을 그대로 다시 쓸 수 있게 수를 float로 바꾸지 않는다.
"""

from __future__ import annotations

import re


class QStr(str):
    """따옴표로 쓰는 문자열."""


_TOKEN = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))', re.S)


def parse(text: str):
    """S-expression 문자열 하나를 파싱한다."""
    stack: list[list] = [[]]
    pos = 0
    n = len(text)
    while pos < n:
        m = _TOKEN.match(text, pos)
        if not m:
            if text[pos:].strip() == "":
                break
            raise ValueError(f"parse error near {text[pos:pos + 40]!r}")
        pos = m.end()
        if m.group(1):
            stack.append([])
        elif m.group(2):
            done = stack.pop()
            stack[-1].append(done)
        elif m.group(3) is not None:
            raw = m.group(3)
            stack[-1].append(QStr(raw.replace('\\"', '"').replace("\\\\", "\\").replace("\\n", "\n")))
        else:
            stack[-1].append(m.group(4))
    return stack[0][0] if len(stack[0]) == 1 else stack[0]


def _q(s: str) -> str:
    return '"' + s.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n") + '"'


def dumps(node, indent: int = 0) -> str:
    """보기 좋게 쓴다. 짧은 리스트는 한 줄로."""
    if isinstance(node, QStr):
        return _q(node)
    if isinstance(node, str):
        return node
    if isinstance(node, (int,)):
        return str(node)
    if isinstance(node, float):
        return fmt(node)
    flat = "(" + " ".join(dumps(x, 0) for x in node) + ")"
    if len(flat) < 100 and "\n" not in flat:
        return flat
    pad = "  " * (indent + 1)
    head = []
    rest = []
    for i, x in enumerate(node):
        if isinstance(x, list):
            rest = node[i:]
            break
        head.append(dumps(x, 0))
    else:
        rest = []
    out = "(" + " ".join(head)
    for x in rest:
        out += "\n" + pad + dumps(x, indent + 1)
    return out + "\n" + "  " * indent + ")"


def fmt(v: float) -> str:
    """mm 값을 짧게."""
    s = f"{v:.4f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def find(node, key):
    """첫 번째 (key ...) 자식."""
    for x in node:
        if isinstance(x, list) and x and x[0] == key:
            return x
    return None


def find_all(node, key):
    return [x for x in node if isinstance(x, list) and x and x[0] == key]
