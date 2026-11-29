#!/usr/bin/env python3
"""Markdown의 명시적 코드 참조와 원본 SHA-256, 텍스트 무결성을 검증."""
from pathlib import Path
import hashlib
import re
import sys

root = Path(__file__).resolve().parents[2]
pack = root / 'handover'
errors = []
count = 0
for doc in sorted(pack.glob('*.md')):
    raw = doc.read_bytes()
    try:
        text = raw.decode('utf-8')
    except UnicodeDecodeError as exc:
        errors.append(f'{doc.name}: UTF-8 {exc}')
        continue
    if b'\r' in raw or '?' in text or '\ufffd' in text:
        errors.append(f'{doc.name}: CR, 물음표 또는 대체 문자')
    for path, line, symbol in re.findall(r'`(tables/archive_1127/pkg_h4_stuck/mppi_racer/[\w.]+\.py):(\d+)#([\w]+)`', text):
        count += 1
        target = root / path
        if not target.is_file():
            errors.append(f'{doc.name}: 파일 없음 {path}')
            continue
        lines = target.read_text(encoding='utf-8').splitlines()
        n = int(line)
        if n > len(lines) or symbol not in lines[n-1]:
            errors.append(f'{doc.name}: 참조 불일치 {path}:{line}#{symbol}')
for line in (pack/'source_hashes.sha256').read_text(encoding='utf-8-sig').splitlines():
    digest, path = line.split('  ', 1)
    target = root / path
    if not target.exists() or hashlib.sha256(target.read_bytes()).hexdigest().upper() != digest.upper():
        errors.append(f'원본 해시 불일치 {path}')
print(f'코드 참조 {count}개, 원본 해시, UTF-8 및 CR 검사: '+ ('실패' if errors else '통과'))
for error in errors: print(error)
sys.exit(bool(errors))
