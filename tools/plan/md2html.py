"""Turn docs/PLAN.md into the body HTML of the published plan page (headings, lists, tables, inline marks)."""
import html, re, sys

def inline(t):
    t = html.escape(t, quote=False)
    t = re.sub(r'`([^`]+)`', r'<code>\1</code>', t)
    t = re.sub(r'\*\*(.+?)\*\*', r'<strong>\1</strong>', t)
    t = re.sub(r'(?<![\w*])\*(?!\s)(.+?)(?<!\s)\*(?![\w*])', r'<em>\1</em>', t)
    t = re.sub(r'\[([^\]]+)\]\(([^)]+)\)', r'<a href="\2">\1</a>', t)
    t = re.sub(r'&lt;(https?://[^&]+)&gt;', r'<a href="\1">\1</a>', t)
    return t

def slug(t):
    s = re.sub(r'[^a-z0-9]+', '-', t.lower()).strip('-')
    return s[:40].rstrip('-')

ITEM = re.compile(r'^(\s*)([-*]|\d+\.)\s+(.*)$')

def convert(md):
    lines = md.split('\n')
    out, i, n = [], 0, len(lines)
    para = []
    def flush():
        if para:
            out.append('<p>' + inline(' '.join(para)) + '</p>'); para.clear()
    while i < n:
        ln = lines[i]
        if not ln.strip():
            flush(); i += 1; continue
        if ln.startswith('#'):
            flush(); lvl = len(ln) - len(ln.lstrip('#')); txt = ln[lvl:].strip()
            out.append('<h%d id="%s">%s</h%d>' % (lvl, slug(txt), inline(txt), lvl)); i += 1; continue
        if ln.strip() == '---':
            flush(); out.append('<hr>'); i += 1; continue
        if ln.lstrip().startswith('|'):
            flush(); rows = []
            while i < n and lines[i].lstrip().startswith('|'):
                rows.append([c.strip() for c in lines[i].strip().strip('|').split('|')]); i += 1
            head, body = rows[0], [r for r in rows[1:] if not all(re.fullmatch(r':?-+:?', c) for c in r)]
            h = '<table class="stack"><thead><tr>' + ''.join('<th>%s</th>' % inline(c) for c in head) + '</tr></thead><tbody>'
            for r in body:
                h += '<tr>' + ''.join('<td data-l="%s">%s</td>' % (html.escape(head[k] if k < len(head) else '', quote=True), inline(c)) for k, c in enumerate(r)) + '</tr>'
            out.append(h + '</tbody></table>'); continue
        if ITEM.match(ln):
            flush(); block = []
            while i < n:
                l2 = lines[i]
                if not l2.strip():
                    # a blank line ends the list unless an indented line or another item follows
                    j = i + 1
                    if j < n and (ITEM.match(lines[j]) or (lines[j].startswith(' ') and lines[j].strip())):
                        block.append(''); i += 1; continue
                    break
                if ITEM.match(l2) or l2.startswith(' '):
                    block.append(l2); i += 1; continue
                break
            out.append(render_list(block)); continue
        para.append(ln.strip()); i += 1
    flush()
    return '\n'.join(out)

def render_list(block):
    # parse into a tree: items at the shallowest indent of this block
    items = []  # (marker, [lines of content incl nested])
    base = None
    for l in block:
        m = ITEM.match(l)
        ind = len(l) - len(l.lstrip()) if l.strip() else None
        if m and (base is None or ind <= base):
            base = ind if base is None else base
            items.append([m.group(2), [m.group(3)], []])
        elif items:
            items[-1][2].append(l)
    ordered = items and items[0][0][0].isdigit()
    tag = 'ol' if ordered else 'ul'
    h = '<%s>' % tag
    for mk, first, rest in items:
        text = list(first); sub = []; k = 0
        while k < len(rest) and rest[k].strip() and not ITEM.match(rest[k]):
            text.append(rest[k].strip()); k += 1
        h += '<li>\n' + inline(' '.join(text)) + '\n'
        tail = rest[k:]
        # strip common indent and convert the remainder (nested lists and paragraphs)
        if tail:
            ind = min(len(t) - len(t.lstrip()) for t in tail if t.strip())
            h += convert('\n'.join(t[ind:] if t.strip() else '' for t in tail)) + '\n'
        h += '</li>'
    return h + '</%s>' % tag

if __name__ == '__main__':
    print(convert(open(sys.argv[1]).read()))
