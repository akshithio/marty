"""Every check, then the parts list, the files to build from and the pictures, with what each printed saved in results/."""
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).parent
CHECKS = ['fea', 'links', 'check_fit', 'check_torque', 'check_strength', 'check_layout', 'check_reach', 'check_power', 'simulate', 'bom', 'export', 'pictures']


def main():
    (HERE / 'results').mkdir(exist_ok=True)
    bad = 0
    for c in CHECKS:
        t = time.time()
        p = subprocess.run([sys.executable, '-B', '-u', str(HERE / f'{c}.py')], capture_output=True, text=True, cwd=HERE)
        (HERE / 'results' / f'{c}.txt').write_text(p.stdout + p.stderr)
        bad += p.returncode != 0
        print(f'{c}: {"pass" if p.returncode == 0 else "FAIL"}, {time.time() - t:.0f} s', flush=True)
    return bad


if __name__ == '__main__':
    sys.exit(main())
