"""Analyze an existing Studio JSONL entirely offline, without controller access."""
import argparse
import json
from pathlib import Path
import sys

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

from lite6lab.analysis.native_capture import export_analysis


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--record', type=Path, required=True)
    parser.add_argument('--plan', type=Path, required=True, help='Explicit audited reference-plan JSON')
    parser.add_argument('--output', type=Path, required=True, help='New report directory')
    args = parser.parse_args()
    result = export_analysis(args.record, json.loads(args.plan.read_text(encoding='utf-8-sig')), args.output)
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
