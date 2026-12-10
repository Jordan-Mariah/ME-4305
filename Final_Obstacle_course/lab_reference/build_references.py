"""Generate native TI-Nspire Notes documents with the bundled Luna converter."""
from pathlib import Path
from xml.sax.saxutils import escape
import hashlib
import io
import json
import re
import subprocess
import textwrap
import xml.etree.ElementTree as ET
import zipfile

BASE = Path(__file__).resolve().parent


def make_xml(body, name):
    # One scrollable Notes page per topic; preserve code indentation.
    paragraphs = []
    display_lines = []
    for raw in body.splitlines():
        indent = len(raw) - len(raw.lstrip())
        lines = textwrap.wrap(raw, width=43, subsequent_indent=' ' * indent,
                              replace_whitespace=False) or [' ']
        display_lines.extend(lines)
    for line in display_lines:
        leaves = ''.join('<leaf name="1word">' + escape(word + ' ') + '</leaf>'
                         for word in line.split(' '))
        paragraphs.append('<node name="1para"><node name="1rtline">' + leaves
                          + '</node></node>')
    tree = '<r2dtotree><node name="1doc">' + ''.join(paragraphs) + '</node></r2dtotree>'
    xml = ('<?xml version="1.0" encoding="UTF-8" ?>\n'
           '<prob xmlns="urn:TI.Problem" ver="1.0" pbname="' + escape(name) + '">'
           '<sym></sym><card clay="0" h1="10000" h2="10000" w1="10000" w2="10000">'
           '<isDummyCard>0</isDummyCard><flag>0</flag>'
           '<wdgt xmlns:np="urn:TI.Notepad" type="TI.Notepad" ver="2.0">'
           '<np:mFlags>1024</np:mFlags><np:value>' + str(len(body))
           + '</np:value><np:fmtxt>' + escape(tree)
           + '</np:fmtxt></wdgt></card></prob>')
    ET.fromstring(xml)
    ET.fromstring(tree)
    return xml


def main():
    out, texts, xmls = [BASE / n for n in ('tns', 'text', 'xml')]
    for folder in (out, texts, xmls):
        folder.mkdir(exist_ok=True)
    sections = re.split(r'^@@ ', (BASE / 'reference.txt').read_text(encoding='utf-8'), flags=re.M)[1:]
    records, names = [], set()
    for section in sections:
        name, body = section.split('\n', 1)
        body = body.strip() + '\n'
        names.add(name)
        (texts / (name + '.txt')).write_text(body, encoding='utf-8')
        folder = xmls / name
        folder.mkdir(exist_ok=True)
        source = folder / 'Problem1.xml'
        source.write_text(make_xml(body, name), encoding='utf-8')
        target = out / (name + '.tns')
        result = subprocess.run([str(BASE / 'tools' / 'luna.exe'), str(source), str(target)],
                                capture_output=True)
        if result.returncode:
            raise RuntimeError((name, result.returncode, result.stdout, result.stderr))
        data = target.read_bytes()
        assert data.startswith(b'*TIMLP'), (name, data[:16])
        # TNS uses a ZIP directory with a TI-specific end marker.
        end = data.rfind(b'TIPD')
        assert end >= 0, name
        inspection = data[:end] + b'PK\x05\x06' + data[end+4:]
        with zipfile.ZipFile(io.BytesIO(inspection)) as archive:
            assert 'Problem1.xml' in archive.namelist(), archive.namelist()
        records.append({'name': name, 'bytes': len(data),
                        'sha256': hashlib.sha256(data).hexdigest()})
    expected = {p.stem for p in BASE.parent.glob('*.py')}
    assert expected == names - {'00_INDEX'}, (expected - names, names - expected)
    (BASE / 'manifest.json').write_text(json.dumps(records, indent=2), encoding='utf-8')
    with zipfile.ZipFile(BASE / 'Romi_Lab_References.zip', 'w', zipfile.ZIP_DEFLATED) as archive:
        for path in sorted(out.glob('*.tns')):
            archive.write(path, 'Romi_Lab_References/' + path.name)
    print(f'Created {len(expected)} matching Notes documents plus 00_INDEX.tns')
    print(f'Total size: {sum(r["bytes"] for r in records):,} bytes')


if __name__ == '__main__':
    main()
