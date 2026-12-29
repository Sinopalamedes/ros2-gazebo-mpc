"""python -m feedback_agent.planning.check --input request.json [--output result.json]."""
import argparse
import json
from pathlib import Path

from .geometry import validate_candidate


def main():
    parser=argparse.ArgumentParser(description='离线地图/足迹/候选路径校验，不搜索路径或下发P1')
    parser.add_argument('--input',type=Path,required=True)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    try:
        if args.input.stat().st_size>4*1024*1024:raise ValueError('INPUT_TOO_LARGE')
        if args.output and args.output.exists():raise ValueError('OUTPUT_EXISTS')
        result=validate_candidate(json.loads(args.input.read_text(encoding='utf-8')))
        encoded=json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)
        if args.output:
            args.output.parent.mkdir(parents=True,exist_ok=True)
            with args.output.open('x',encoding='utf-8') as stream:stream.write(encoded+'\n')
        print(encoded)
        return 0 if result['status']=='valid' else 1
    except (OSError,ValueError,TypeError,RecursionError) as error:
        code=str(error) if isinstance(error,ValueError) and str(error).isupper() else 'INVALID_INPUT'
        parser.error(code)


if __name__=='__main__':raise SystemExit(main())
