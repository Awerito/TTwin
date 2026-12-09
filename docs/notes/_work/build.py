import html
import re
import sys

# usage: build.py <chapter body file> <code file>
# Puts one chapter and its code listing into the page template and writes page.html,
# the file that gets published.
chapter = open(sys.argv[1]).read()

# the listing is the code that ran, without the lines that load earlier chapters
lines = open(sys.argv[2]).read().rstrip().split("\n")
lines = [line for line in lines if not line.startswith("from ch")]
code = html.escape("\n".join(lines).strip(), quote=False)
assert chapter.count("@@CODE@@") == 1
chapter = chapter.replace("@@CODE@@", "<pre>" + code + "</pre>")
assert "@@" not in chapter, "a placeholder was left unfilled"

shell = open("shell.html").read()
assert shell.count("<!--CHAPTER-->") == 1
page = shell.replace("<!--CHAPTER-->", chapter)
open("page.html", "w").write(page)

# the chapter must sit inside the reading column
column_start = page.index('<div class="page">')
column_end = page.index("</div>", page.index('class="todo"'))
column = page[column_start:column_end]
assert column.count("<div") - column.count("</div>") == 1, "reading column closes early"

number = re.search(r'<h2 id="s(\d+)"', chapter).group(1)
equations = [int(n) for n in re.findall(rf'id="eq-{number}-(\d+)"', chapter)]
labels = [
    int(n)
    for n in re.findall(rf'<span class="no">\s*\({number}\.(\d+)\)\s*</span>', chapter)
]
assert equations == labels == list(range(1, len(equations) + 1)), (equations, labels)
cited = {int(n) for n in re.findall(rf"\({number}\.(\d+)\)", chapter)}
print(
    "chapter",
    number,
    "| equations 1 to",
    len(equations),
    "| citations to missing equations:",
    sorted(cited - set(equations)),
)
print(
    "figures:",
    re.findall(r"<b>\s*(Figure \d+\.\d+)\.\s*</b>", chapter),
    "| tables:",
    re.findall(r"<b>\s*(Table \d+\.\d+)\.\s*</b>", chapter),
)
others = re.findall(
    rf"\((?!{number}\.)\d+\.\d+\)|(?:Figure|Table) (?!{number}\.)\d+\.\d+", chapter
)
print(
    "citations by number to other chapters:",
    others,
    "| 'engine':",
    "engine" in chapter,
    "| 'Python':",
    "Python" in chapter,
)
print(
    "paragraphs opening with a bold label:",
    re.findall(r"<p>\s*<b>([^<]{0,50})</b>", chapter),
)
print("longest listing line:", max(len(line) for line in lines), "characters")
print("reading column encloses the chapter: True")
