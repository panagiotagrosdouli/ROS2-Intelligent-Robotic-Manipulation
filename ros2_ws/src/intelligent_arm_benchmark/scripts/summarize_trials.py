#!/usr/bin/env python3
"""Summarize measured trials CSV; does not synthesize missing trials or metrics."""
import argparse
import csv
import json
from pathlib import Path

REQUIRED = {'trial_id', 'pick_success', 'grasp_success', 'planning_latency_sec', 'execution_time_sec', 'collision', 'recovery_success', 'position_error_m'}


def summarize(path: Path) -> dict:
    with path.open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        missing = REQUIRED - set(reader.fieldnames or [])
        if missing:
            raise ValueError(f'Missing columns: {", ".join(sorted(missing))}')
        rows = list(reader)
    if not rows:
        raise ValueError('No measured trial rows found')
    n = len(rows)
    mean = lambda key: sum(float(row[key]) for row in rows) / n
    rate = lambda key: sum(row[key].strip().lower() in {'1', 'true', 'yes'} for row in rows) / n
    return {'source': str(path), 'trials': n, 'pick_success_rate': rate('pick_success'), 'grasp_success_rate': rate('grasp_success'), 'collision_rate': rate('collision'), 'recovery_success_rate': rate('recovery_success'), 'mean_planning_latency_sec': mean('planning_latency_sec'), 'mean_execution_time_sec': mean('execution_time_sec'), 'mean_position_error_m': mean('position_error_m')}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('csv', type=Path, help='CSV emitted by actual recorded experiment runs')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = summarize(args.csv)
    encoded = json.dumps(report, indent=2, sort_keys=True)
    if args.output:
        args.output.write_text(encoded + '\n', encoding='utf-8')
    print(encoded)


if __name__ == '__main__':
    main()
