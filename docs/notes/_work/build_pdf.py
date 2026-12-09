import base64
import re
import sys

# usage: build_pdf.py <output html>
# Joins the approved chapters into one printable page that looks like a
# standard LaTeX article: Latin Modern throughout, black on white.
CHAPTERS = range(1, 9)
FONTS = "/usr/share/texmf-dist/fonts/opentype/public/lm/"


def font_face(family, file_name, weight, style):
    data = base64.b64encode(open(FONTS + file_name, "rb").read()).decode()
    return (
        f'@font-face {{ font-family: "{family}"; font-weight: {weight}; '
        f"font-style: {style}; "
        f'src: url("data:font/otf;base64,{data}") format("opentype"); }}\n'
    )


PRINT_STYLE = (
    "<style>\n"
    + font_face("LM Roman", "lmroman10-regular.otf", "normal", "normal")
    + font_face("LM Roman", "lmroman10-bold.otf", "bold", "normal")
    + font_face("LM Roman", "lmroman10-italic.otf", "normal", "italic")
    + font_face("LM Roman", "lmroman10-bolditalic.otf", "bold", "italic")
    + font_face("LM Mono", "lmmono10-regular.otf", "normal", "normal")
    + font_face("LM Math", "../lm-math/latinmodern-math.otf", "normal", "normal")
    + """
  @page { size: A4; margin: 22mm 24mm; }
  :root {
    --serif: "LM Roman", "LM Math", serif;
    --sans: "LM Roman", "LM Math", serif;
    --mono: "LM Mono", "LM Math", monospace;
    --bg: #fff; --surface: #fff; --fg: #000; --muted: #000; --accent: #000;
    --line: #000; --spin: #000;
    --accent-bg: #fff; --assume-bg: #fff; --ex-bg: #fff;
  }
  html { font-size: 14.6px; }
  body { background: #fff; line-height: 1.32; }
  .page { max-width: 100%; margin: 0; padding: 0; }
  p, li { text-align: justify; hyphens: auto; }
  a { color: inherit; text-decoration: none; }
  h1 { text-align: center; font-size: 1.75rem; font-weight: normal;
       margin: 1.5rem 0 2.5rem; }
  h2 { font-size: 1.45rem; font-weight: bold; border-top: 0; padding-top: 0;
       margin: 0 0 1rem; break-before: page; }
  h2.first { break-before: auto; }
  h3 { font-size: 1.2rem; font-weight: bold; margin: 1.6rem 0 0.6rem; }
  h2, h3 { break-after: avoid; }
  h2 .n, h3 .n { margin-right: 1em; }
  .eq .no { font-size: 1rem; }
  .eq .m { overflow: visible; }
  .box, .assume { border: 0.5pt solid #000; }
  .box .lbl { font-size: 1rem; font-weight: bold; letter-spacing: 0;
              text-transform: none; }
  .fig { border: 0; }
  figcaption, .tbl caption { font-size: 0.95rem; text-align: center; }
  table { font-size: 1rem; border-top: 1pt solid #000;
          border-bottom: 1pt solid #000; }
  th { font-size: 1rem; font-weight: normal; letter-spacing: 0;
       text-transform: none; border-bottom: 0.6pt solid #000; }
  td { border-bottom: 0; }
  pre { font-size: 0.8rem; border: 0.5pt solid #000; background: #fff;
        overflow: visible; white-space: pre; }
  svg text { font-size: 14px; }
  figure, .fig, table, svg, mjx-container, .eq, .box { break-inside: avoid; }
</style>
"""
)

chapters = []
for number in CHAPTERS:
    chapter = open(f"../ch{number}.html").read()
    # the template already carries the document title
    chapter = re.sub(r"<h1>.*?</h1>", "", chapter, flags=re.S)
    chapters.append(chapter)
body = "\n".join(chapters).replace('<h2 id="s1">', '<h2 id="s1" class="first">')

shell = open("shell.html").read()
assert shell.count("<!--CHAPTER-->") == 1
page = shell.replace("<!--CHAPTER-->", body)
page = (
    '<!doctype html>\n<html lang="en" data-theme="light">\n<head>\n'
    '<meta charset="utf-8">\n<title>The physics of ttsim</title>\n</head>\n<body>\n'
    + page
    + PRINT_STYLE
    + "\n</body>\n</html>\n"
)
open(sys.argv[1], "w").write(page)
print("chapters joined:", list(CHAPTERS), "|", len(page), "characters")
