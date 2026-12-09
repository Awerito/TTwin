import re, sys
# prints a chapter without figure geometry: each svg is reduced to its text labels
s = open(sys.argv[1]).read()
s = re.sub(r"<style>.*?</style>", "", s, flags=re.S)
def figure(m):
    labels = [re.sub(r"\s+", " ", re.sub(r"<[^>]+>", "", t)).strip() for t in re.findall(r"<text[^>]*>(.*?)</text>", m.group(0), flags=re.S)]
    return "[SVG labels: " + " | ".join(labels) + "]"
s = re.sub(r"<svg.*?</svg>", figure, s, flags=re.S)
s = re.sub(r"\n\s*\n", "\n", s)
print(s)
