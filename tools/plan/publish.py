"""Rebuild rebuild-plan.html's body and navigation from docs/PLAN.md, keeping its head and styles."""
import re, sys, os
sys.path.insert(0, os.path.dirname(__file__))
from md2html import convert
root = os.path.join(os.path.dirname(__file__), '..', '..')
page = os.path.join(root, 'rebuild-plan.html')
old = open(page).read()
body = convert(open(os.path.join(root, 'docs', 'PLAN.md')).read())
body = body[body.index('<hr>') + 4:]
mark = '<main class="band"><div class="doc">'
i = old.index(mark) + len(mark)
new = old[:i] + body + '</div></main>\n</body></html>\n'
heads = re.findall(r'<h2 id="([^"]+)">(.+?)</h2>', body)
new = re.sub(r'<nav>.*?</nav>', lambda m: '<nav>' + ''.join('<a href="#%s">%s</a>' % (a, re.sub('<[^>]+>', '', b)) for a, b in heads) + '</nav>', new, flags=re.S)
open(page, 'w').write(new)
print(len(heads), 'sections')
