import argparse
import math
from pathlib import Path
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--distance', type=float)
    parser.add_argument('--angle', type=float)
    args = parser.parse_args()

    if args.distance is None and args.angle is None:
        parser.error('Укажи --distance, --angle или оба параметра')

    if args.distance is not None:
        if not math.isfinite(args.distance) or not 0.1 <= args.distance <= 1.0:
            parser.error('Расстояние должно быть от 0.1 до 1.0 м')

    if args.angle is not None:
        if not math.isfinite(args.angle) or not -0.5 < args.angle < 0.8:
            parser.error('Угол должен быть строго между -0.5 и 0.8 рад')

    folder = Path(__file__).resolve().parent
    checks = []

    if args.distance is not None:
        checks.append([
            sys.executable, '-u', str(folder / 'check_base.py'),
            '--distance', str(args.distance),
        ])

    if args.angle is not None:
        checks.append([
            sys.executable, '-u', str(folder / 'check_arm.py'),
            '--angle', str(args.angle),
        ])

    for command in checks:
        print(f'\nЗапускаем: {Path(command[2]).name}', flush=True)

        try:
            result = subprocess.run(command, timeout=120)
        except subprocess.TimeoutExpired:
            print('Ошибка: проверка не завершилась вовремя', flush=True)
            return 1

        if result.returncode != 0:
            print('Проверка завершилась с ошибкой', flush=True)
            return 1

    print('\nВсе запрошенные проверки пройдены', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())