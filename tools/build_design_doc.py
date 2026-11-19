"""Build the design document page and PDF that go to the teammate.

Combines feasibility_and_design.md, discussion_summary.md (as the appendix), the four
figures in blueprint.html and the SVGs under figures/ into one page. The <!-- fig:... -->
blocks in the design doc are replaced by the drawings; in plain Markdown they still show
the ASCII sketches.

    uv run --no-project --with markdown --with pypdf python tools/build_design_doc.py OUT_DIR [PDF]

OUT_DIR gets design_document.html (artifact page, no <html> skeleton) and
design_document_print.html (light theme, used for the PDF). With PDF, Chrome prints it there.
"""
import base64, re, subprocess, sys
from pathlib import Path
import markdown
from markdown.extensions.toc import slugify_unicode

ROOT = Path(__file__).resolve().parent.parent
TITLE = '自動接垃圾桶設計文件'
AUTHOR = '陳彥璋 (114522125)'
CHROME = '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome'

DOC_CSS = """
.toc { background: var(--sheet); border: 1px solid var(--line); padding: 16px 20px; display: grid; gap: 8px; }
.toc h2 { font-size: 15px; letter-spacing: .08em; color: var(--muted); font-weight: 500; }
.toc ul { margin: 0; padding: 0; list-style: none; columns: 2 18em; column-gap: 32px; font-size: 15px; line-height: 1.9; }
.toc a { color: var(--ink); text-decoration: none; }
.toc a:hover { color: var(--blue); text-decoration: underline; }
.doc { display: grid; gap: 14px; min-width: 0; }
.doc > h2 { font-size: 24px; margin-top: 30px; padding-top: 22px; border-top: 2px solid var(--ink); }
.doc > h2:first-child { margin-top: 0; }
.doc > h3 { font-size: 18px; margin-top: 12px; }
.doc > p, .doc > ul, .doc > ol, .doc > blockquote { max-width: 50em; margin: 0; }
.doc ul, .doc ol { padding-left: 1.3em; display: grid; gap: 6px; }
.doc li > ul, .doc li > ol { margin-top: 6px; }
.doc blockquote { border-left: 3px solid var(--blue); background: var(--sheet); padding: 10px 16px; }
.doc code { font-family: var(--font-mono); font-size: .88em; background: var(--fill); padding: 1px 5px; border-radius: 3px; }
.doc pre { margin: 0; overflow-x: auto; background: var(--sheet); border: 1px solid var(--line); padding: 12px 14px; font-size: 13px; line-height: 1.45; }
.doc pre code { background: none; padding: 0; }
.doc strong { font-weight: 700; }
.doc a { color: var(--blue); }
.fold { margin-top: 30px; padding-top: 22px; border-top: 2px solid var(--ink); }
.fold > summary { cursor: pointer; list-style: none; display: flex; gap: 10px; align-items: baseline; }
.fold > summary::-webkit-details-marker { display: none; }
.fold > summary::before { content: "▸"; color: var(--blue); font-size: 18px; }
.fold[open] > summary::before { content: "▾"; }
.fold > summary > h2 { font-size: 24px; display: inline; }
.fold > summary > h1.part-title { border-top: 0; padding-top: 0; display: inline; }
.fold > summary::after { content: "（點開）"; color: var(--muted); font-size: 14px; }
.fold[open] > summary::after { content: ""; }
.fold-body { display: grid; gap: 14px; margin-top: 14px; min-width: 0; }
.fold-body > h2 { font-size: 24px; margin-top: 30px; padding-top: 22px; border-top: 2px solid var(--ink); }
.fold-body > h3 { font-size: 18px; margin-top: 12px; }
.fold-body > p, .fold-body > ul, .fold-body > ol, .fold-body > blockquote { max-width: 50em; margin: 0; }
.part-title { font-size: clamp(26px, 4vw, 32px); padding-top: 26px; border-top: 4px double var(--ink); }
.part-note { color: var(--muted); font-size: 15px; }
@page { size: A4; margin: 14mm 12mm 16mm; }
@media print {
  * { -webkit-print-color-adjust: exact; print-color-adjust: exact; }
  body { padding: 0 !important; }
  .page { gap: 28px; }
  .side, .plan, .time, .blocks { min-width: 0; }
  .scroll { overflow: visible; }
  figure, .table-wrap, .card, .spec, blockquote { break-inside: avoid; }
  h2, h3 { break-after: avoid; }
  .part-title { break-before: page; }
  .toc a { color: var(--ink); }
}
"""


def figures(blueprint):
    figs = re.findall(r'<figure class="sheet">.*?</figure>', blueprint, re.S)
    pick = lambda key: next(f for f in figs if f'class="drawing {key}' in f)
    # the design doc shows the block diagram before the timeline, so swap their numbers
    blocks = pick('blocks').replace('圖 4　電路方塊圖', '圖 3　電路方塊圖')
    timeline = pick('time').replace('圖 3　時間軸', '圖 4　時間軸')
    return {
        'VIEWS': '<div class="fig-pair">' + pick('side') + pick('plan') + '</div>',
        'BLOCKS': blocks,
        'TIMELINE': timeline,
    }


def inline_svg(m):
    """Replace a Markdown image of figures/*.svg or mechanical/*.png with a data URI.

    An <img> keeps the page's CSS from restyling the drawing; PNGs get their alt as a caption."""
    alt, path = m.group(1), m.group(2)
    mime = 'image/svg+xml' if path.endswith('.svg') else 'image/png'
    data = base64.b64encode((ROOT / path).read_bytes()).decode()
    cap = f'<figcaption>{alt}</figcaption>' if mime == 'image/png' else ''
    return (f'<figure class="sheet"><img alt="{alt}" style="display:block;width:100%;height:auto" '
            f'src="data:{mime};base64,{data}">{cap}</figure>')


def md_to_html(text, prefix=''):
    text = re.sub(r'\A# .*\n', '', text)  # the page header carries the title
    for key in ('views', 'blocks', 'timeline'):
        text = re.sub(rf'<!-- fig:{key} -->.*?<!-- /fig -->', f'\n\nFIG{key.upper()}\n\n', text, flags=re.S)
    md = markdown.Markdown(extensions=['tables', 'fenced_code', 'toc'], extension_configs={
        'toc': {'slugify': lambda v, sep: prefix + slugify_unicode(v, sep)}})
    html = md.convert(text)
    html = re.sub(r'<p><img alt="([^"]*)" src="((?:figures/[^"]+\.svg)|(?:mechanical/[^"]+\.png))" ?/?></p>', inline_svg, html)
    html = html.replace('<table>', '<div class="table-wrap"><table>').replace('</table>', '</table></div>')
    return html


# sections the page folds away (opened in the printed version): background and history
FOLDED = ('6.', '7.', '8.', '9.', '10.', '13.', '版本紀錄')


def fold(html):
    """Wrap the FOLDED h2 sections in closed <details>, so the page shows the current design first."""
    parts = re.split(r'(?=<h2 id=")', html)
    out = []
    for part in parts:
        m = re.match(r'(<h2 id="[^"]+">(.*?)</h2>)(.*)', part, re.S)
        if m and m.group(2).startswith(FOLDED):
            out.append(f'<details class="fold"><summary>{m.group(1)}</summary>\n'
                       f'<div class="fold-body">{m.group(3)}</div></details>\n')
        else:
            out.append(part)
    return ''.join(out)


def build(out_dir, pdf=None):
    out_dir = Path(out_dir); out_dir.mkdir(parents=True, exist_ok=True)
    bp = (ROOT / 'blueprint.html').read_text(encoding='utf-8')
    style = re.search(r'<style>(.*?)</style>', bp, re.S).group(1)
    fonts = re.search(r'<link rel="stylesheet" href="https://fonts\.googleapis\.com[^>]*>', bp).group(0)
    spec = re.search(r'<dl class="spec">.*?</dl>', bp, re.S).group(0)

    doc_md = (ROOT / 'feasibility_and_design.md').read_text(encoding='utf-8')
    doc_md = doc_md.replace('討論過的問題整理在 `discussion_summary.md`。', '討論過的問題整理在附錄。')
    doc_md = doc_md.replace('訊息草稿在 `discussion_summary.md` 第 8 節', '訊息草稿在附錄第 8 節')
    sum_md = (ROOT / 'discussion_summary.md').read_text(encoding='utf-8')
    sum_md = re.sub(r'整體圖在\[藍圖頁\]\([^)]*\)', '整體圖在設計文件第 2 節', sum_md)

    doc = md_to_html(doc_md)
    for key, fig in figures(bp).items():
        doc = doc.replace(f'<p>FIG{key}</p>', fig)
    doc = fold(doc)
    appendix = md_to_html(sum_md, prefix='a-')

    toc = ''.join(f'<li><a href="#{i}">{t}</a></li>'
                  for i, t in re.findall(r'<h2 id="([^"]+)">(.*?)</h2>', doc))
    toc += '<li><a href="#appendix">附錄：討論紀錄與結論</a></li>'

    body = f"""<div class="page">
<header class="top">
  <div class="intro">
    <p class="eyebrow">嵌入式系統設計　期末專題</p>
    <h1>{TITLE}</h1>
    <p class="lede">丟的人站在桶子前方約 2&nbsp;m，把橘色樂樂棒球丟向桶子。底板前面的兩台攝影機拍下球的路徑，車上的主控在球落下前算出落點，四個麥克納姆輪把桶子移過去接。所有東西都裝在車上，場地不用另外架設備。</p>
  </div>
  {spec}
</header>
<nav class="toc" aria-label="目錄"><h2>目錄</h2><ul>{toc}</ul></nav>
<article class="doc">
{doc}
</article>
<article class="doc">
<details class="fold"><summary><h1 class="part-title" id="appendix">附錄：討論紀錄與結論</h1></summary>
<div class="fold-body">
{appendix}
</div></details>
</article>
<footer>版次 2026-11-19。原始檔是 <code>feasibility_and_design.md</code> 和 <code>discussion_summary.md</code>，模擬程式在 <code>sim/</code>。</footer>
</div>
"""
    head = f'<title>{TITLE}</title>\n<meta name="claude:viewport-fit-sides" content="cover">\n{fonts}\n<style>{style}{DOC_CSS}</style>\n'
    (out_dir / 'design_document.html').write_text(head + body, encoding='utf-8')
    body_print = body.replace('<details class="fold">', '<details class="fold" open>')
    printable = ('<!doctype html>\n<html lang="zh-Hant" data-theme="light">\n<head>\n<meta charset="utf-8">\n'
                 '<meta name="viewport" content="width=device-width, initial-scale=1">\n'
                 f'<meta name="author" content="{AUTHOR}">\n{head}</head>\n<body>\n{body_print}</body>\n</html>\n')
    pr = out_dir / 'design_document_print.html'
    pr.write_text(printable, encoding='utf-8')

    if pdf:
        pdf = Path(pdf).resolve()
        subprocess.run([CHROME, '--headless=new', '--disable-gpu', '--no-pdf-header-footer',
                        '--print-to-pdf-no-header', '--virtual-time-budget=8000',
                        f'--print-to-pdf={pdf}', pr.resolve().as_uri()],
                       check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        from pypdf import PdfReader, PdfWriter
        w = PdfWriter(clone_from=PdfReader(pdf))
        w.add_metadata({'/Title': TITLE, '/Author': AUTHOR, '/Creator': '', '/Producer': ''})
        with open(pdf, 'wb') as f:
            w.write(f)


if __name__ == '__main__':
    build(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
