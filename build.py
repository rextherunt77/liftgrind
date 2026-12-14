# Builds index.html from src/app.html with src/core.js inlined (single-file app for GitHub Pages).
s = open('src/app.html', encoding='utf8').read()
open('index.html', 'w', encoding='utf8').write(s.replace('/*CORE*/', open('src/core.js', encoding='utf8').read()))
