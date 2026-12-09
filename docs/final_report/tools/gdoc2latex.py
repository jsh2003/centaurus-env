#!/usr/bin/env python3
"""
Convert the Google Docs Markdown export of the final report into the LaTeX project.

Usage (from docs/final_report)::

    python3 tools/gdoc2latex.py path/to/Draft_final_report.md

Google Docs: File > Download > Markdown (.md). The export holds every image as
base64. The script writes ``figures/imageN.png``, one ``chapters/*.tex`` per
chapter and per appendix, ``chapters/_order.tex`` (included by ``main.tex``)
and ``extras/`` (comment archive and working notes, not built). Needs pandoc
(3.x) and Pillow.

What it fixes compared with a plain pandoc run:

- "Table X.Y. ..." and "Figure X.Y. ..." paragraphs become real captions
  (\\captionof), so the lists of figures and tables are filled; the number is
  kept as written in the document.
- Paragraphs that are LaTeX formulas (the Doc keeps their source) become
  display math; known plain-text formulas are set as math (``FORMULAS``).
- Images keep their size from the Doc instead of filling the text width.
- Heading anchors, bold in headings and empty headings are removed; each
  appendix becomes its own chapter.
"""

import base64
import re
import subprocess
import sys
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
FIG = ROOT / 'figures'
CHAP = ROOT / 'chapters'
EXTRAS = ROOT / 'extras'

# Text width of the Google Doc in exported pixels (largest images are ~602 px).
DOC_WIDTH_PX = 602.0

# Plain-text formulas in prose (subscripts were lost in the Doc) -> inline math.
FORMULAS = {
    'θB = atan2(uy, ux)': r'$\theta_B = \operatorname{atan2}(u_y, u_x)$',
    'θ = atan2(u_y, u_x)': r'$\theta = \operatorname{atan2}(u_y, u_x)$',
    'p_B = p_T − d·u − R(θ)·t': r'$p_B = p_T - d\,u - R(\theta)\,t$',
    'pB = pT − d·u − R(θB)·t': r'$p_B = p_T - d\,u - R(\theta_B)\,t$',
}

# Paragraphs that are a formula on a line of their own -> display math.
FORMULA_LINES = {
    "ψ = atan2(y_F’ - y_R’, x_F’ - x_R’)":
        r"\psi = \operatorname{atan2}(y_F' - y_R',\ x_F' - x_R')",
}

MATH_CMD = re.compile(
    r'\\(frac|operatorname|theta|omega|begin\{[bp]?matrix\}|qquad|quad|mathsf|'
    r'mathrm|left|right|tau|psi|sum|cdot|max|min|sqrt|Delta|alpha|beta|mathbf|rho|pi|mu|'
    r'sigma|times|approx|leq|geq|text|varepsilon|lambda)\b')
CAPTION = re.compile(
    r'^[*_]{0,2}\s*(Table|Figure)\s+([A-Z]?\d+(?:\.\d+)*)\.\s+(?![a-z0-9])(.*?)\s*[*_]{0,2}\s*$')
INLINE_VAR = re.compile(r'(?<![\w\\.\-/])([A-Za-zωθτψ])\\_([A-Za-z0-9]{1,3})(?![\w\\/])')
GREEK = {'ω': r'\omega', 'θ': r'\theta', 'τ': r'\tau', 'ψ': r'\psi'}
IMG_REF = re.compile(r'!\[([^\]]*)\]\[(image\d+)\]')
HEADING = re.compile(r'^(#{1,6})\s+(.*?)\s*$')
APPENDIX = re.compile(r'^([A-Z])(?:\s+|\.\s+)(\S.*)$')
DROP_CHAPTERS = ('Table of Contents', 'List of Figures', 'List of Tables')
EXTRA_CHAPTERS = ('Comment archive', 'Working notes')


def extract_images(text):
    """Write the base64 images to figures/ and return text and pixel widths."""
    FIG.mkdir(exist_ok=True)
    for old in FIG.glob('image*.png'):
        old.unlink()
    widths = {}

    def save(m):
        name, kind, data = m.group(1), m.group(2), m.group(3)
        path = FIG / f'{name}.png'
        raw = base64.b64decode(data)
        if kind == 'png':
            path.write_bytes(raw)
        else:  # convert jpeg/gif etc. to png
            tmp = FIG / f'{name}.{kind}'
            tmp.write_bytes(raw)
            Image.open(tmp).convert('RGB').save(path)
            tmp.unlink()
        widths[name] = Image.open(path).size[0]
        return ''

    text = re.sub(r'^\[(image\d+)\]: <data:image/([a-z]+);base64,([^>]*)>\s*$',
                  save, text, flags=re.M)
    return text, widths


def clean_heading(title):
    title = re.sub(r'\s*\{#[^}]*\}\s*$', '', title)
    title = title.replace('**', '').strip()
    return title


def latex_escape(s):
    s = re.sub(r'\\([\\`*_{}\[\]()#+\-.!>~|])', r'\1', s)  # undo markdown escapes
    s = re.sub(r'[*`]', '', s)
    rep = {'\\': r'\textbackslash{}', '&': r'\&', '%': r'\%', '$': r'\$',
           '#': r'\#', '_': r'\_', '{': r'\{', '}': r'\}', '~': r'\textasciitilde{}',
           '^': r'\textasciicircum{}'}
    return ''.join(rep.get(c, c) for c in s)


def short_caption(kind, num, rest):
    """List entry: number and first sentence of the caption, plain text."""
    first = re.split(r'(?<=[a-z0-9)])\.\s', rest, maxsplit=1)[0].rstrip('.')
    if len(first) > 110:
        first = first[:107].rsplit(' ', 1)[0] + '...'
    return latex_escape(f'{kind} {num}. {first}')


def caption_md(kind, num, rest):
    env = 'table' if kind == 'Table' else 'figure'
    short = short_caption(kind, num, rest)
    return (f'`\\captionof{{{env}}}[{short}]{{`{{=latex}}'
            f'{kind} {num}. {rest}`}}`{{=latex}}')


def image_block(refs, widths):
    """Raw LaTeX for a paragraph made only of images (side by side)."""
    n = len(refs)
    parts = []
    for _, name in refs:
        rel = min(widths.get(name, DOC_WIDTH_PX) / DOC_WIDTH_PX, 1.0)
        rel = min(rel, 0.98 / n) if n > 1 else rel
        parts.append(f'\\includegraphics[width={rel:.2f}\\linewidth]{{figures/{name}}}')
    return '```{=latex}\n\\begin{center}\n' + '\\hfill'.join(parts) + \
        '\n\\end{center}\n```'


def unescape_math(b):
    """Undo the Markdown escapes Google puts into some formulas (\\rho, \\=, \\_)."""
    if re.search(r'\\\\[a-zA-Z,;!]', b) or re.search(r'\\[=_\-+*]', b):
        b = re.sub(r'\\([\\=_\-+*()\[\]{}.!#|<>])', r'\1', b)
    return b


def transform_blocks(md, widths):
    """Captions, formulas and image paragraphs, block by block."""
    blocks = re.split(r'\n\s*\n', md)
    out = []
    for i, block in enumerate(blocks):
        b = block.strip()
        # formula kept as a code block in the Doc
        fence = re.match(r'^```[a-z]*\n(.*)\n```$', b, flags=re.S)
        if fence and MATH_CMD.search(fence.group(1)):
            out.append('$$' + unescape_math(' '.join(fence.group(1).split('\n'))) + '$$')
            continue
        # formula on its own line
        if b in FORMULA_LINES:
            out.append(f'$${FORMULA_LINES[b]}$$')
            continue
        if '\n' not in b and MATH_CMD.search(b) and not b.startswith('|') \
                and not b.startswith('`'):
            out.append(f'$${unescape_math(b)}$$')
            continue
        # caption paragraph
        m = CAPTION.match(b)
        if m and '\n' not in b:
            out.append(caption_md(*m.groups()))
            continue
        # paragraph of images only
        stripped = IMG_REF.sub('', b).replace('*', '').strip()
        refs = IMG_REF.findall(b)
        if refs and not stripped:
            out.append(image_block(refs, widths))
            alt = refs[0][0].strip()
            nxt = blocks[i + 1].strip() if i + 1 < len(blocks) else ''
            cm = CAPTION.match(alt)
            if len(refs) == 1 and cm and not CAPTION.match(nxt):
                out.append(caption_md(*cm.groups()))
            continue
        for plain, tex in FORMULAS.items():
            b = b.replace(plain, tex)
        # single-letter variables with a short subscript in prose: l\_x -> $l_{x}$
        b = INLINE_VAR.sub(lambda m: f'${GREEK.get(m.group(1), m.group(1))}_{{{m.group(2)}}}$', b)
        out.append(b if b != block.strip() else block)
    md = '\n\n'.join(out) + '\n'
    # remaining image references (e.g. photos in table cells) -> inline images
    md = IMG_REF.sub(lambda m: f'![](figures/{m.group(2)}.png)', md)
    # e-mail addresses as links, so that they can break in narrow columns
    md = re.sub(r'(?<![<\w.@\\])((?:[\w.+-]|\\_)+@[\w-]+(?:\.[\w-]+)+)(?![\w>])',
                lambda m: '<' + m.group(1).replace('\\_', '_') + '>', md)
    return md


def split_parts(md):
    """Return (front, [(kind, title, level, lines)]) split at chapters/appendices."""
    lines = md.split('\n')
    parts = []
    cur = None
    in_appendix = False
    app_level = None
    for line in lines:
        h = HEADING.match(line)
        if h:
            level, title = len(h.group(1)), clean_heading(h.group(2))
            if not title:
                continue
            if level == 1 and not in_appendix or title == 'Appendices' or \
                    any(title.startswith(x) for x in EXTRA_CHAPTERS):
                in_appendix = title == 'Appendices'
                if any(title.startswith(x) for x in EXTRA_CHAPTERS):
                    in_appendix = False
                cur = ['chapter', title, level, []]
                parts.append(cur)
                continue
            if in_appendix and APPENDIX.match(title) and \
                    (app_level is None or level <= app_level) and \
                    not re.match(r'^[A-Z]\.\d', title):
                app_level = level
                cur = ['appendix', title, level, []]
                parts.append(cur)
                continue
            if cur is not None:
                base = cur[2]
                new_level = max(2, level - base + 1)
                cur[3].append('#' * new_level + ' ' + title)
                continue
        if cur is not None:
            cur[3].append(line)
    return parts


def slug(title):
    s = re.sub(r'[^a-z0-9]+', '_', title.lower()).strip('_')
    return s[:40].rstrip('_')


def pandoc(md):
    res = subprocess.run(
        ['pandoc', '-f', 'markdown-auto_identifiers-smart-implicit_figures+pipe_tables',
         '-t', 'latex', '--top-level-division=chapter', '--wrap=preserve'],
        input=md, capture_output=True, text=True, check=True)
    return res.stdout


def main(src):
    text = Path(src).read_text(encoding='utf-8')
    text, widths = extract_images(text)
    parts = split_parts(text)
    CHAP.mkdir(exist_ok=True)
    EXTRAS.mkdir(exist_ok=True)
    for old in CHAP.glob('*.tex'):
        old.unlink()
    order, extras = [], []
    front_done = False
    n_main = n_app = 0
    for kind, title, _, body in parts:
        if title in DROP_CHAPTERS:
            continue
        if title.startswith('Collaboration of Mobile-Manipulator'):
            continue  # title page is in main.tex
        md = f'# {title}\n\n' + transform_blocks('\n'.join(body), widths)
        if any(title.startswith(x) for x in EXTRA_CHAPTERS):
            extras.append(md.replace('figures/', '../figures/'))
            continue
        if title == 'Appendices':
            name = '19_appendices_intro'
            order.append('\\appendixpart')
        elif kind == 'appendix':
            n_app += 1
            name = f'{20 + n_app:02d}_app_{slug(title)}'
        else:
            if title not in ('Acknowledgements', 'Glossary') and not front_done:
                front_done = True
                order.append('\\mainmatterstart')
            n_main += 1
            name = f'{n_main:02d}_{slug(title)}'
        (CHAP / f'{name}.tex').write_text(pandoc(md), encoding='utf-8')
        order.append(f'\\input{{chapters/{name}}}')
        if title == 'Acknowledgements':
            order.append('\\frontlists')
    (CHAP / '_order.tex').write_text(
        '% Generated by tools/gdoc2latex.py: order of the chapters.\n' +
        '\n'.join(order) + '\n', encoding='utf-8')
    if extras:
        (EXTRAS / 'comment_archive_and_working_notes.tex').write_text(
            pandoc('\n\n'.join(extras)), encoding='utf-8')
    print(f'{len(order)} entries, {len(widths)} images')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
