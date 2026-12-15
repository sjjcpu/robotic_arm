"""Headless browser smoke test. Pass a local Chromium/Edge/Chrome executable."""
from pathlib import Path
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
html = (root / 'tools/ui/index.html').read_text(encoding='utf-8')
js = (root / 'tests/ui_check.js').read_text(encoding='utf-8')
(root / 'build').mkdir(exist_ok=True)
with tempfile.TemporaryDirectory(dir=root / 'build', ignore_cleanup_errors=True) as tmp:
    page = Path(tmp) / 'check.html'
    page.write_text(html.replace('</script>', '\n'+js+'\n</script>'), encoding='utf-8')
    proc = subprocess.run([sys.argv[1], '--headless', '--disable-gpu', '--no-first-run',
                           '--disable-background-networking', '--user-data-dir='+str(Path(tmp)/'profile'),
                           '--dump-dom', page.as_uri()], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                          timeout=40, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
    dom = proc.stdout.decode('utf-8', errors='replace')
    if '<body>UI_TEST_PASS' not in dom:
        print(dom[-900:], proc.stderr[-400:])
        sys.exit(1)
    print('PASS: Web Serial framing, manual sync, teach, mode display, playback, stop and guard state')
