# Builds index.html from src/app.html with src/core.js inlined (single-file app for GitHub Pages).
# The version shown in the header comes from the service worker cache name in sw.js (bump it on each release).
import re
ver = re.search(r"liftgrind-([\d.]+)'", open('sw.js', encoding='utf8').read()).group(1)
s = open('src/app.html', encoding='utf8').read()
s = s.replace('/*CORE*/', open('src/core.js', encoding='utf8').read()).replace('__VERSION__', ver)
open('index.html', 'w', encoding='utf8').write(s)
open('version.json', 'w', encoding='utf8').write('{"version": "%s"}\n' % ver)
