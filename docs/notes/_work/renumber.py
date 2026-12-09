import glob
import re
import sys
from pathlib import Path

# usage: renumber.py <chapter number>
# Numbers the equations of one chapter 1, 2, 3... in the order they appear and
# rewrites every citation of them in all chapters and in the code of the notes.
NOTES = str(Path(__file__).resolve().parent.parent) + "/"
chapter = sys.argv[1]
text = open(f"{NOTES}ch{chapter}.html").read()
labels = re.findall(rf'id="eq-{chapter}-(\w+)"', text)
assert len(labels) == len(set(labels)), "repeated equation label"
new_number = {label: str(position + 1) for position, label in enumerate(labels)}

files = glob.glob(NOTES + "ch*.html") + glob.glob(NOTES + "_work/*.py")
files += [NOTES + "_work/ch8-body.html"]
for path in files:
    content = open(path).read()
    # through a placeholder, so a new number never collides with an old one
    content = re.sub(
        rf"\({chapter}\.(\w+)\)",
        lambda m: f"(@{chapter}.{new_number[m.group(1)]}@)" if m.group(1) in new_number else m.group(0),
        content,
    )
    content = re.sub(
        rf"eq-{chapter}-(\w+)\b",
        lambda m: f"eq-@{chapter}-{new_number[m.group(1)]}@" if m.group(1) in new_number else m.group(0),
        content,
    )
    content = re.sub(rf"\(@({chapter}\.\d+)@\)", r"(\1)", content)
    content = re.sub(rf"eq-@({chapter}-\d+)@", r"eq-\1", content)
    open(path, "w").write(content)
changed = {old: new for old, new in new_number.items() if old != new}
print(f"chapter {chapter}: {len(labels)} equations, renumbered: {changed}")
