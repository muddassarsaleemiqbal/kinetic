"""Build catalogue.html from docs/catalogue/*.md, with the plan page's styles (publish it as an artifact)."""
import os, re, sys
sys.path.insert(0, os.path.dirname(__file__))
from md2html import convert, inline
root = os.path.join(os.path.dirname(__file__), '..', '..')
cat = os.path.join(root, 'docs', 'catalogue')
plan = open(os.path.join(root, 'rebuild-plan.html')).read()
style = plan[plan.index('<style>'):plan.index('</style>') + 8]
style = style.replace('</style>', '.doc h4{font-size:16.5px;margin:22px 0 6px;font-weight:600}\n'
                      '.doc h2 .file{display:block;font-size:13px;color:var(--mute);font-weight:500;letter-spacing:0}\n</style>')
readme = open(os.path.join(cat, 'README.md')).read()
files = [f for f in sorted(os.listdir(cat)) if f.endswith('.md')]
order = ['README.md', 'connections.md']
for f in re.findall(r'`([a-z0-9-]+\.md)`', readme):
    if f in files and f not in order and not f.startswith(('coverage', 'old-game')):
        order.append(f)
order += [f for f in files if f not in order and not f.startswith(('coverage', 'old-game'))]
order += sorted(f for f in files if f.startswith('coverage')) + [f for f in ('old-game-audit.md',) if f in files]
sections, nav = [], []
for f in order:
    md = open(os.path.join(cat, f)).read()
    md = re.sub(r'^(#{1,5}) ', lambda m: '#' + m.group(1) + ' ', md, flags=re.M)  # demote one level
    body = convert(md)
    m = re.search(r'<h2 id="([^"]+)">(.+?)</h2>', body)
    sid = 'f-' + f[:-3]
    if m:
        body = body.replace(m.group(0), '<h2 id="%s">%s<span class="file">%s</span></h2>' % (sid, m.group(2), f), 1)
        nav.append('<a href="#%s">%s</a>' % (sid, re.sub('<[^>]+>', '', m.group(2))))
    sections.append(body)
fam = sum(len(re.findall(r'^### `', open(os.path.join(cat, f)).read(), flags=re.M)) for f in files)
alltext = ''.join(open(os.path.join(cat, f)).read() for f in files)
phase2 = len(re.findall(r'^- \*\*Phase:\*\* 2\b', alltext, flags=re.M))
presets = sum(int(n) for n in re.findall(r'Presets \((\d+)\)', alltext))
subs = re.search(r'That is (\d+) standard sub-assemblies', readme)
subs = subs.group(1) if subs else '?'
head = ('<!DOCTYPE html>\n<html lang="en"><head><meta charset="utf-8">\n<meta name="viewport" content="width=device-width, initial-scale=1">\n<title>Kinetic parts catalogue</title>\n'
        '<meta name="claude:search" content="A long reference page listing every part family planned for a vehicle-building '
        'simulation game: electrical, hydraulic, pneumatic, engines, gearboxes, structure and more. Each family has its '
        'parameters, presets and the vehicles that use it, with section links along the top. A parts catalogue or '
        'specification document.">\n<meta name="claude:viewport-fit-sides" content="cover">\n'
        '<link rel="preconnect" href="https://fonts.googleapis.com"><link href="https://fonts.googleapis.com/css2?'
        'family=Hanken+Grotesk:wght@400;500;600;700&display=swap" rel="stylesheet">\n' + style)
hero = ('<header class="band hero"><div class="wrap"><h1>The parts catalogue</h1>'
        '<p class="ask">Every part family in the game: modular, stretched and shaped in the builder, joined through real '
        'standard interfaces, with no part made for one vehicle.</p>'
        f'<p class="status">Specification from <code>docs/catalogue/</code>. {fam} family blocks across {len(order)} files.</p>'
        f'<div class="figs"><div><strong>{fam}</strong>families</div><div><strong>{phase2}</strong>in Phase 2</div>'
        f'<div><strong>{presets:,}</strong>presets</div><div><strong>{subs}</strong>ready sub-assemblies</div>'
        f'<div><strong>21</strong>vehicles, no special parts</div><div><strong>1,250 → {fam}</strong>old parts to families</div></div>'
        f'<nav>{"".join(nav)}</nav></div></header>')
out = head + '\n</head><body>\n' + hero + '\n<main class="band"><div class="doc">' + '\n'.join(sections) + '</div></main>\n</body></html>\n'
open(os.path.join(root, 'catalogue.html'), 'w').write(out)
print(len(order), 'files,', fam, 'families,', len(out) // 1024, 'KB')
