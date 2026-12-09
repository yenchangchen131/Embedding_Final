"""Build the project page (two tabs) and its PDF from the Markdown in this repo.

Tab "實作紀錄": implementation.md, then notes/experiments/E*.md folded at the end. Tab "設計":
feasibility_and_design.md without its version log, with the four figures in blueprint.html and
the SVGs under figures/. The build logs, the decision log and discussion_summary.md stay in the
repo only (12-08: the page keeps the current state and the key results). The <!-- fig:... -->
blocks in the design doc are replaced by the drawings; in plain Markdown they still show the
ASCII sketches. PNGs under mechanical/ and diagrams/ are embedded (diagrams scaled down to
MAX_W pixels wide with macOS sips); other relative links point to the GitHub repo, so the page
stays readable without a checkout.

    uv run --no-project --with markdown --with pypdf python tools/build_design_doc.py OUT_DIR [PDF]

OUT_DIR gets design_document.html (artifact page, no <html> skeleton) and
design_document_print.html (light theme, used for the PDF). With PDF, Chrome prints it there.
"""
import base64, re, subprocess, sys, tempfile
from pathlib import Path
import markdown
from markdown.extensions.toc import slugify_unicode

ROOT = Path(__file__).resolve().parent.parent
TITLE = '自動接垃圾桶'
REPO = 'https://github.com/yenchangchen131/esp32-trash-catcher'
DATE = '2026-12-09'
MAX_W = 1400  # px, width of the diagrams on the page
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
.fold.rec { margin-top: 8px; padding-top: 10px; border-top: 1px solid var(--line); }
.fold.rec > summary > h3 { font-size: 17px; display: inline; }
.fold > summary > h1.part-title { border-top: 0; padding-top: 0; display: inline; }
.fold > summary::after { content: "（點開）"; color: var(--muted); font-size: 14px; }
.fold[open] > summary::after { content: ""; }
.fold-body { display: grid; gap: 14px; margin-top: 14px; min-width: 0; }
.fold-body > h2 { font-size: 24px; margin-top: 30px; padding-top: 22px; border-top: 2px solid var(--ink); }
.fold-body > h3 { font-size: 18px; margin-top: 12px; }
.fold-body > p, .fold-body > ul, .fold-body > ol, .fold-body > blockquote { max-width: 50em; margin: 0; }
.part-title { font-size: clamp(26px, 4vw, 32px); padding-top: 26px; border-top: 4px double var(--ink); }
.part-note { color: var(--muted); font-size: 15px; }
.tabs { display: flex; gap: 4px; border-bottom: 2px solid var(--ink); position: sticky; top: 0; z-index: 5; background: var(--paper); padding-top: 8px; }
.tabs a { padding: 10px 22px; font-size: 17px; font-weight: 700; color: var(--muted); text-decoration: none; border: 1px solid var(--line); border-bottom: 0; background: var(--fill); }
.tabs a[aria-selected="true"] { color: var(--ink); background: var(--sheet); border-color: var(--ink); margin-bottom: -2px; border-bottom: 2px solid var(--sheet); }
.tab { display: grid; gap: 28px; min-width: 0; }
.tab[hidden] { display: none; }
.tab > span { display: none; }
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
  .tabs { display: none; }
  .tab[hidden] { display: grid !important; }
  #tab-design { break-before: page; }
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


def image_bytes(path):
    """The file's bytes; diagrams (exported at 2x) are scaled down to MAX_W pixels wide."""
    f = ROOT / path
    if path.startswith('diagrams/') and f.suffix == '.png':
        info = subprocess.run(['sips', '-g', 'pixelWidth', str(f)], capture_output=True, text=True).stdout
        if int(re.search(r'pixelWidth: (\d+)', info).group(1)) > MAX_W:
            with tempfile.TemporaryDirectory() as d:
                out = Path(d) / f.name
                subprocess.run(['sips', '--resampleWidth', str(MAX_W), str(f), '--out', str(out)],
                               check=True, capture_output=True)
                return out.read_bytes()
    return f.read_bytes()


def inline_svg(m):
    """Replace a Markdown image of figures/*.svg, mechanical/*.png|jpg or diagrams/*.png with a data URI.

    An <img> keeps the page's CSS from restyling the drawing; PNGs and JPGs get their alt as a caption."""
    alt, path = m.group(1), m.group(2)
    mime = {'.svg': 'image/svg+xml', '.png': 'image/png', '.jpg': 'image/jpeg'}[Path(path).suffix]
    data = base64.b64encode(image_bytes(path)).decode()
    cap = f'<figcaption>{alt}</figcaption>' if mime != 'image/svg+xml' else ''
    return (f'<figure class="sheet"><img alt="{alt}" style="display:block;width:100%;height:auto" '
            f'src="data:{mime};base64,{data}">{cap}</figure>')


def github_links(text, base):
    """Point relative Markdown links (not the mechanical, figures or diagrams images, which get embedded) at the repo."""
    def fix(m):
        bang, label, target = m.groups()
        if re.match(r'[a-z]+:|#', target):
            return m.group(0)
        path = (Path(base) / target).as_posix()
        parts = []
        for seg in path.split('/'):
            if seg == '..' and parts:
                parts.pop()
            elif seg not in ('', '.'):
                parts.append(seg)
        path = '/'.join(parts)
        if bang and re.match(r'(mechanical/[^/]+\.(?:png|jpg)|figures/[^/]+\.svg|diagrams/[^/]+\.png)$', path):
            return f'![{label}]({path})'
        return f'{bang}[{label}]({REPO}/blob/main/{path})'
    return re.sub(r'(!?)\[([^\]]*)\]\(([^)\s]+)\)', fix, text)


def md_to_html(text, prefix='', base='.', keep_title=False):
    if not keep_title:
        text = re.sub(r'\A# .*\n', '', text)  # the page header carries the title
    text = github_links(text, base)
    for key in ('views', 'blocks', 'timeline'):
        text = re.sub(rf'<!-- fig:{key} -->.*?<!-- /fig -->', f'\n\nFIG{key.upper()}\n\n', text, flags=re.S)
    md = markdown.Markdown(extensions=['tables', 'fenced_code', 'toc'], extension_configs={
        'toc': {'slugify': lambda v, sep: prefix + slugify_unicode(v, sep)}})
    html = md.convert(text)
    html = re.sub(r'<p><img alt="([^"]*)" src="((?:figures/[^"]+\.svg)|(?:mechanical/[^"]+\.(?:png|jpg))|(?:diagrams/[^"]+\.png))" ?/?></p>', inline_svg, html)
    # any other image (photos): a link to the file on GitHub instead of embedding it
    html = re.sub(r'<img alt="([^"]*)" src="([^"]+)" ?/?>', lambda m: f'<a href="{m.group(2)}">照片：{m.group(1)}</a>', html)
    html = html.replace('<table>', '<div class="table-wrap"><table>').replace('</table>', '</table></div>')
    return html


SPEC = """<dl class="spec">
    <div><dt>接住</dt><dd>丟紅色可樂空罐，三組各 10 次：改寫後 7 次（E14），回原位後先待機 9 次（E15），再加自動曝光和晚出發 9 次（E16）。丟法沒固定</dd></div>
    <div><dt>鏡頭</dt><dd>240×176、29.6 fps，拍下到主控收到約 28 ms</dd></div>
    <div><dt>移動</dt><dd>30 cm 到 90% 516～532 ms（門檻 550 ms）</dd></div>
    <div><dt>花費</dt><dd>實付 <span class="num">NT$4,689</span>（含運），加桶子和棋盤格約 <span class="num">NT$4,750</span></dd></div>
    <div><dt>版次</dt><dd><span class="num">2026-12-09</span></dd></div>
  </dl>"""

# sections the page folds away (opened in the printed version): background and history
FOLDED = ('7.', '8.', '9.', '10.', '11.')


def fold(html, folded=FOLDED):
    """Wrap the folded h2 sections in closed <details>, so the page shows the current state first."""
    parts = re.split(r'(?=<h2 id=")', html)
    out = []
    for part in parts:
        m = re.match(r'(<h2 id="[^"]+">(.*?)</h2>)(.*)', part, re.S)
        if m and m.group(2).startswith(folded):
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
    spec = SPEC

    doc_md = (ROOT / 'feasibility_and_design.md').read_text(encoding='utf-8')
    doc_md = re.sub(r'\n## 版本紀錄\n.*\Z', '\n', doc_md, flags=re.S)  # history stays in the repo

    doc = md_to_html(doc_md)
    for key, fig in figures(bp).items():
        doc = doc.replace(f'<p>FIG{key}</p>', fig)
    doc = fold(doc)

    impl = md_to_html((ROOT / 'implementation.md').read_text(encoding='utf-8'), prefix='i-')
    impl = fold(impl, ('紀錄索引',))
    # the experiments behind implementation.md, folded
    records = [(None, f) for f in sorted((ROOT / 'notes' / 'experiments').glob('E*.md'))]
    rec_html = ''
    for title, f in records:
        text = f.read_text(encoding='utf-8')
        first = re.match(r'# (.*)\n', text)
        title = title or (first.group(1) if first else f.stem)
        body_html = md_to_html(text, prefix=f'r-{f.stem}-', base=f.parent.relative_to(ROOT).as_posix())
        body_html = re.sub(r'<h([23]) ', lambda m: f'<h{int(m.group(1)) + 1} ', body_html)
        body_html = re.sub(r'</h([23])>', lambda m: f'</h{int(m.group(1)) + 1}>', body_html)
        rel = f.relative_to(ROOT).as_posix()
        rec_html += (f'<details class="fold rec"><summary><h3>{title}</h3></summary>\n<div class="fold-body">'
                     f'<p class="part-note">原始檔 <a href="{REPO}/blob/main/{rel}"><code>{rel}</code></a></p>'
                     f'{body_html}</div></details>\n')

    def toc(html, extra=''):
        items = ''.join(f'<li><a href="#{i}">{re.sub("<[^>]+>", "", t)}</a></li>'
                        for i, t in re.findall(r'<h2 id="([^"]+)">(.*?)</h2>', html))
        return f'<nav class="toc" aria-label="目錄"><h2>目錄</h2><ul>{items}{extra}</ul></nav>'

    body = f"""<div class="page">
<header class="top">
  <div class="intro">
    <p class="eyebrow">嵌入式系統設計　期末專題</p>
    <h1>{TITLE}</h1>
    <p class="lede">丟的人站在桶子前方約 2&nbsp;m，把紅色可樂空罐丟向桶子。底板前面的兩台攝影機拍下罐子的路徑，車上的主控在落下前算出落點，四個麥克納姆輪把桶子移過去接。「實作紀錄」是成果、遇到的問題和未來優化，「設計」是設計文件。程式、上機紀錄、照片和期末報告都在 <a href="{REPO}">GitHub repo</a>。</p>
  </div>
  {spec}
</header>
<nav class="tabs" role="tablist"><a href="#impl" id="tab-btn-impl" role="tab" aria-selected="true">實作紀錄</a><a href="#design" id="tab-btn-design" role="tab" aria-selected="false">設計</a></nav>
<section class="tab" id="tab-impl" role="tabpanel">
<span id="impl"></span>
{toc(impl, '<li><a href="#records">實驗紀錄全文</a></li>')}
<article class="doc">
{impl}
<h2 id="records">實驗紀錄全文</h2>
<p>點開看每個實驗的目的、設定、結果和結論。每次上機的紀錄和決策紀錄在 repo 的 <a href="{REPO}/tree/main/logs"><code>logs/</code></a> 和 <a href="{REPO}/blob/main/notes/decisions.md"><code>notes/decisions.md</code></a>。</p>
{rec_html}
</article>
</section>
<section class="tab" id="tab-design" role="tabpanel" hidden>
<span id="design"></span>
{toc(doc)}
<article class="doc">
{doc}
</article>
</section>
<footer>版次 {DATE}。原始檔是 repo 裡的 <code>implementation.md</code>、<code>feasibility_and_design.md</code> 和 <code>notes/experiments/</code>，用 <code>tools/build_design_doc.py</code> 產生這一頁。</footer>
</div>
<script>
(function () {{
  function show(hash) {{
    var id = decodeURIComponent((hash || '').replace(/^#/, ''));
    var el = id ? document.getElementById(id) : null;
    var tab = el ? el.closest('.tab') : null;
    if (!tab) tab = document.getElementById('tab-impl');
    document.querySelectorAll('.tab').forEach(function (t) {{ t.hidden = t !== tab; }});
    document.querySelectorAll('.tabs a').forEach(function (a) {{
      a.setAttribute('aria-selected', a.id === 'tab-btn-' + tab.id.slice(4) ? 'true' : 'false');
    }});
    if (el) {{
      var d = el.closest('details');
      if (d) d.open = true;
      if (el.tagName !== 'SPAN') el.scrollIntoView();
      else document.querySelector('.tabs').scrollIntoView();
    }}
  }}
  window.addEventListener('hashchange', function () {{ show(location.hash); }});
  show(location.hash);
}})();
</script>
"""
    head = f'<title>{TITLE}</title>\n<meta name="claude:viewport-fit-sides" content="cover">\n{fonts}\n<style>{style}{DOC_CSS}</style>\n'
    (out_dir / 'design_document.html').write_text(head + body, encoding='utf-8')
    body_print = body.replace('<details class="fold">', '<details class="fold" open>').replace('<details class="fold rec">', '<details class="fold rec" open>')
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
