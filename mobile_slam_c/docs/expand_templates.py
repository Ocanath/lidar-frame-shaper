#!/usr/bin/env python3
"""
Turn docs/NN_name.md.in into docs/NN_name.md by filling in facts straight from ../src, so a
line number or a code excerpt in the docs can never disagree with the code.

    python docs/expand_templates.py

Markers inside a .md.in file:
    {{L file.c @@ regex}}                       line number of the first line matching regex
    {{CODE file.c @@ start-regex @@ end-regex}} the lines from the first match of start-regex
                                                through the next match of end-regex, as a code block
If a pattern is not found the script stops with an error (so renamed code is noticed).
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "src")


def read(name):
    with open(os.path.join(SRC, name), encoding="utf-8") as f:
        return f.read().split("\n")


def find(lines, pattern, start=0):
    rx = re.compile(pattern)
    for i in range(start, len(lines)):
        if rx.search(lines[i]):
            return i
    sys.exit(f"pattern not found: {pattern!r}")


def expand(text):
    def code(m):
        name, a, b = [x.strip() for x in m.group(1).split("@@")]
        lines = read(name)
        i = find(lines, a)
        j = find(lines, b, i)
        body = "\n".join(lines[i:j + 1])
        return f"```c\n// {name}, lines {i + 1}-{j + 1}\n{body}\n```"

    def line(m):
        name, a = [x.strip() for x in m.group(1).split("@@")]
        return str(find(read(name), a) + 1)

    text = re.sub(r"\{\{CODE (.*?)\}\}", code, text)
    return re.sub(r"\{\{L (.*?)\}\}", line, text)


def main():
    for f in sorted(os.listdir(HERE)):
        if f.endswith(".md.in"):
            out = os.path.join(HERE, f[:-3])
            with open(os.path.join(HERE, f), encoding="utf-8") as fh:
                text = expand(fh.read())
            with open(out, "w", encoding="utf-8", newline="\n") as fh:
                fh.write(text)
            print("wrote", out)


if __name__ == "__main__":
    main()
