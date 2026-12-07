"""MkDocs hook that protects LaTeX math spans from Python-Markdown mangling.

Python-Markdown's built-in emphasis, backslash-escape, and attr_list processors
corrupt standard GitHub/MathJax math syntax (such as ``\\\\`` matrix row breaks,
multiple subscripts ``a_1 + a_2``, or ``<`` / ``>`` inequalities). This hook
extracts ``$$...$$`` and ``$...$`` spans outside fenced/inline code before
Markdown parsing and restores them HTML-escaped for MathJax v3 afterward, with
zero third-party Python extension dependencies.
"""

from __future__ import annotations

import html
import re

# Match fenced code blocks, ATX headings, inline code spans, display math ($$...$$), or inline math ($...$).
_TOKEN_RE = re.compile(
    r"(?P<fence>^```[^\n]*\n.*?^```[ \t]*$)"
    r"|(?P<heading>^#{1,6}[ \t]+[^\n]*)"
    r"|(?P<code>`+[^`\n]*?`+)"
    r"|(?P<display>\$\$[\s\S]+?\$\$)"
    r"|(?P<inline>(?<!\\)(?<!\$)\$(?!\$)(?!\s)(?:\\.|[^$\\\n])*?(?<!\s)(?<!\\)\$(?!\$))",
    re.MULTILINE | re.DOTALL,
)

_PAGE_STORE: dict[str, list[tuple[str, str]]] = {}


def on_page_markdown(markdown: str, page, config, files) -> str:
    store: list[tuple[str, str]] = []

    def _replace(match: re.Match[str]) -> str:
        if (
            match.group("fence") is not None
            or match.group("heading") is not None
            or match.group("code") is not None
        ):
            return match.group(0)
        raw = match.group("display") if match.group("display") is not None else match.group("inline")
        idx = len(store)
        token = f"MSIMMATHPLACEHOLDER{idx}TOKEN"
        store.append((token, html.escape(raw, quote=False)))
        return token

    protected = _TOKEN_RE.sub(_replace, markdown)
    _PAGE_STORE[page.file.src_path] = store
    return protected


def on_page_content(html_content: str, page, config, files) -> str:
    store = _PAGE_STORE.pop(page.file.src_path, [])
    for token, escaped_math in store:
        html_content = html_content.replace(token, escaped_math)
    return html_content
