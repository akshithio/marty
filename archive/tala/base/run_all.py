"""Every check, one after another, with what each printed saved in results/."""
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).parent
CHECKS = ['fea', 'check_fit', 'simulate', 'check_strength', 'check_reach', 'check_power']  # simulate leaves the hardest wheel load for check_strength


def main():
    (HERE / 'results').mkdir(exist_ok=True)
    bad = 0
    for c in CHECKS:
        t = time.time()
        p = subprocess.run([sys.executable, '-u', str(HERE / f'{c}.py')], capture_output=True, text=True, cwd=HERE)
        (HERE / 'results' / f'{c}.txt').write_text(p.stdout + p.stderr)
        bad += p.returncode != 0
        print(f'{c}: {"pass" if p.returncode == 0 else "FAIL"}, {time.time() - t:.0f} s', flush=True)
    return bad


if __name__ == '__main__':
    sys.exit(main())
