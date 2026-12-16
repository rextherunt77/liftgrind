# Keeps every earlier release openable at v/<version>/ (Settings > Older versions).
# Run after committing a release: python3 versions.py  (reads git history, writes v/).
import json, os, re, subprocess
def git(*a): return subprocess.run(['git', *a], capture_output=True, text=True).stdout
cur = re.search(r"liftgrind-([\d.]+)'", open('sw.js').read()).group(1)
out = []
for line in git('log', '--reverse', '--format=%h|%ad|%s', '--date=format:%Y-%m-%d', '--', 'index.html').splitlines():
    h, d, msg = line.split('|', 2)
    sw = git('show', h + ':sw.js'); m = re.search(r"liftgrind-([\d.]+)'", sw)
    ver = m.group(1) if m else '0.1.0'
    if ver == cur: continue
    s = git('show', h + ':index.html')
    if not s: continue
    s = (s.replace('href="icons/', 'href="../../icons/').replace('href="manifest.webmanifest"', 'href="../../manifest.webmanifest"')
          .replace('src="trystero.js"', 'src="../../trystero.js"')
          .replace("navigator.serviceWorker.register('sw.js')", 'Promise.resolve()')
          .replace("location.href = 'v/' + v + '/'", "location.href = '../' + v + '/'").replace("fetch('v/versions.json'", "fetch('../versions.json'"))
    s = re.sub(r"<script>try \{ var pv = localStorage.*?</script>\n?", '', s, count=1)  # the start-up redirect lives only in the latest
    bar = ('<a href="../../?latest=1" onclick="try{localStorage.removeItem(\'liftgrind.ver\')}catch(e){}" style="position:fixed;left:50%;bottom:8px;transform:translateX(-50%);z-index:99999;'
           'background:#ff8c00;color:#111;font:600 13px system-ui;padding:6px 12px;white-space:nowrap;border-radius:16px;text-decoration:none;'
           'box-shadow:0 2px 8px #0008">Old version ' + ver + ' · back to latest</a>')
    s = s.replace('</body>', bar + '\n</body>', 1)
    os.makedirs('v/' + ver, exist_ok=True)
    open('v/%s/index.html' % ver, 'w').write(s)
    open('v/%s/version.json' % ver, 'w').write('{"version": "%s"}\n' % ver)
    out = [o for o in out if o['v'] != ver] + [{'v': ver, 'date': d, 'note': msg}]
out.reverse()
json.dump(out, open('v/versions.json', 'w'), indent=1)
print(len(out), 'versions:', ' '.join(o['v'] for o in out))
