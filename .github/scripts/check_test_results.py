#!/usr/bin/env python3
"""Fail only when a test outside the known-failure list fails.

Usage: check_test_results.py <colcon build dir> <known failures file>
"""
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def result_files(build_dir):
    yield from sorted(build_dir.glob('*/test_results/**/*.xml'))  # ament_cmake
    yield from sorted(build_dir.glob('*/pytest.xml'))             # ament_python


def test_id(package, case):
    # Lint test names contain line numbers, which move whenever the file is edited.
    name = re.sub(r':\d+', '', f"{case.get('classname', '')}.{case.get('name', '')}")
    return f'{package}: {name}'


def main():
    build_dir, known_file = Path(sys.argv[1]), Path(sys.argv[2])
    lines = (line.strip() for line in known_file.read_text().splitlines())
    known = {line for line in lines if line and not line.startswith('#')}

    ran, failed = set(), set()
    for path in result_files(build_dir):
        package = path.relative_to(build_dir).parts[0]
        for case in ET.parse(path).getroot().iter('testcase'):
            name = test_id(package, case)
            ran.add(name)
            if case.find('failure') is not None or case.find('error') is not None:
                failed.add(name)
    if not ran:
        sys.exit(f'No test results found under {build_dir}')

    new = sorted(failed - known)
    fixed = sorted((known & ran) - failed)
    report = [f'### 단위 테스트 {len(ran)}개: 새로 실패 {len(new)}개, '
              f'원래 실패하던 것 {len(failed & known)}개']
    for title, names in (('새로 실패한 테스트', new),
                         ('이제 통과하는 테스트 (known_test_failures.txt에서 지워 주세요)', fixed),
                         ('원래 실패하던 테스트', sorted(failed & known))):
        if names:
            report += ['', f'**{title}**', ''] + [f'- `{name}`' for name in names]
    text = '\n'.join(report)
    print(text)
    if 'GITHUB_STEP_SUMMARY' in os.environ:
        with open(os.environ['GITHUB_STEP_SUMMARY'], 'a') as summary:
            summary.write(text + '\n')
    for name in new:
        print(f'::error title=New test failure::{name}')
    sys.exit(1 if new else 0)


if __name__ == '__main__':
    main()
