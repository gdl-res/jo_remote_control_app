#!/usr/bin/env python3
"""Builds docs/architecture/architecture.html from docs/ARCHITECTURE.md and the inline SVGs.

  python3 docs/architecture/make_diagrams.py && python3 docs/architecture/build_html.py

Needs `mistune` 3 (pip install mistune).
"""

from __future__ import annotations

import html
import os
import re

import mistune

HERE = os.path.dirname(os.path.abspath(__file__))
MD = os.path.join(HERE, '..', 'ARCHITECTURE.md')
OUT = os.path.join(HERE, 'architecture.html')
TEMPLATE = os.path.join(HERE, 'page_template.html')


def slug(s: str) -> str:
    s = re.sub(r'<[^>]+>', '', s)
    s = re.sub(r'^\d+(\.\d+)*\s*', '', html.unescape(s)).lower()
    return re.sub(r'[^a-z0-9]+', '-', s).strip('-')


def main():
    with open(MD) as f:
        md = f.read()
    # The page has its own header: drop the H1, the version line and the status paragraph.
    body_md = md.split('\n---\n', 1)[1]
    # Relative links do not exist inside the artifact: keep them as code.
    body_md = re.sub(r'\[([^\]]+)\]\((\.\./[^)]+|[^)]+\.md)\)', r'`\1`', body_md)

    render = mistune.create_markdown(plugins=['table'], escape=False)
    body = render(body_md)

    # Figures: image paragraph + italic caption paragraph -> <figure> with the inline SVG.
    def fig(m):
        name = os.path.splitext(os.path.basename(m.group(2)))[0]
        with open(os.path.join(HERE, 'inline', name + '.svg')) as f:
            svg = f.read()
        return (f'<figure class="diagram" id="fig-{name}"><div class="diagram-scroll">{svg}</div>'
                f'<figcaption>{m.group(3)}</figcaption></figure>')
    body = re.sub(r'<p><img src="([^"]*?)?architecture/([^"]+\.svg)" alt="[^"]*" ?/?></p>\s*<p><em>(.*?)</em></p>',
                  fig, body, flags=re.S)
    body = re.sub(r'<p><img alt="[^"]*" src="([^"]*?)?architecture/([^"]+\.svg)" ?/?></p>\s*<p><em>(.*?)</em></p>',
                  fig, body, flags=re.S)
    assert '<img' not in body, 'an image was not converted to an inline figure'

    body = body.replace('<table>', '<div class="table-scroll"><table>').replace('</table>', '</table></div>')

    toc = []

    def h2(m):
        inner = m.group(1)
        sid = slug(inner)
        num = re.match(r'(\d+)\.\s*(.*)', inner)
        label = num.group(2) if num else inner
        plain = re.sub(r'\s*\(<code>.*?</code>\)', '', label)
        toc.append((sid, num.group(1) if num else '', re.sub(r'<[^>]+>', '', plain)))
        n = f'<span class="sec-num">{num.group(1)}</span>' if num else ''
        return f'<h2 id="{sid}">{n}<span>{label}</span></h2>'
    body = re.sub(r'<h2>(.*?)</h2>', h2, body)
    body = re.sub(r'<h3>(.*?)</h3>', lambda m: f'<h3 id="{slug(m.group(1))}">{m.group(1)}</h3>', body)

    toc_html = '\n'.join(f'<li><a href="#{sid}"><span class="toc-num">{n}</span>{label}</a></li>'
                         for sid, n, label in toc)
    with open(TEMPLATE) as f:
        page = f.read()
    page = page.replace('{{TOC}}', toc_html).replace('{{BODY}}', body)
    with open(OUT, 'w') as f:
        f.write(page)
    print(f'{OUT}: {len(page) // 1024} KB, {len(toc)} sections')


if __name__ == '__main__':
    main()
