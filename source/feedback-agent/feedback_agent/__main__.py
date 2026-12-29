"""Run local demonstrations or reproducible mechanism comparisons."""
import argparse
import json
import sys
from pathlib import Path
from .core import Budget, JsonModel, RulePolicy, parse_task, run, audit_trace
from .environment import ScriptEnvironment
from .execution.p1 import P1Adapter
from .execution.transport import HttpTransport
from .planning.reference import ReferenceCatalog
from .decision.baseline import run_baseline, SupervisorConfig


from .evaluation.runner import evaluate, evaluate_baseline

def main():
    parser = argparse.ArgumentParser(description="反馈 Agent 本地 MVP（无外部 API 调用）")
    parser.add_argument("--task", default="前往A")
    parser.add_argument("--scenario", choices=("normal", "recoverable", "unrecoverable", "stale"), default="normal")
    parser.add_argument("--evaluate", action="store_true")
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--journal", type=Path, help="实时 JSONL 轨迹；文件必须不存在")
    parser.add_argument("--replay", type=Path, help="离线审查 JSONL 轨迹，不执行工具")
    parser.add_argument("--p1-url", help="显式指定 P1 loopback HTTP 地址")
    parser.add_argument("--references", type=Path, help="world 坐标外部参考集合 JSON")
    parser.add_argument("--steps", type=int, default=30)
    parser.add_argument("--calls", type=int, default=10)
    parser.add_argument("--seconds", type=float, default=5.0)
    parser.add_argument("--poll-interval", type=float, default=0.05)
    parser.add_argument("--runtime", choices=("baseline", "legacy"), default="baseline",
                        help="默认M0确定性任务基线；legacy保留历史模型循环")
    parser.add_argument("--io-timeout", type=float, default=2.0)
    parser.add_argument("--cleanup-timeout", type=float, default=4.0)
    parser.add_argument("--no-recovery", action="store_true", help="关闭有限原参考重试")
    parser.add_argument("--transitions", type=Path, help="M0转移JSONL，文件必须不存在；不是训练数据验收")
    args = parser.parse_args()
    if not 1 <= args.repeats <= 100:
        parser.error("repeats 必须在 1..100")
    if bool(args.p1_url) != bool(args.references):
        parser.error("P1 需要同时指定 --p1-url 与 --references")
    if args.p1_url and (args.evaluate or args.replay):
        parser.error("P1 执行不能与离线评测/回放混用")
    if args.transitions and (args.runtime != "baseline" or args.evaluate or args.replay):
        parser.error("--transitions仅适用于baseline任务执行")
    if args.transitions and args.transitions.exists():
        parser.error("转移文件必须不存在")
    destinations = [p.resolve() for p in (args.output, args.journal, args.transitions) if p is not None]
    if len(destinations) != len(set(destinations)):
        parser.error("结果、实时日志和转移文件必须使用不同路径")
    try:
        if args.replay:
            result = audit_trace([json.loads(line) for line in args.replay.read_text(encoding="utf-8").splitlines() if line.strip()])
        elif args.evaluate:
            result = evaluate_baseline(args.repeats) if args.runtime == "baseline" else evaluate(args.repeats)
        else:
            task = parse_task(args.task)
            budget = Budget(steps=args.steps, calls=args.calls, seconds=args.seconds)
            settings = SupervisorConfig(io_timeout_s=args.io_timeout, cleanup_timeout_s=args.cleanup_timeout,
                                        poll_interval_s=args.poll_interval)
            environment = (P1Adapter(HttpTransport(args.p1_url), ReferenceCatalog.load(args.references),
                                     poll_interval_s=args.poll_interval)
                           if args.p1_url else ScriptEnvironment(args.scenario))
            def execute(journal=None):
                if args.runtime == "legacy":
                    return run(task, environment, RulePolicy(recovery=not args.no_recovery), budget, journal=journal)
                return run_baseline(task, environment, budget, config=settings,
                                    recovery=not args.no_recovery, journal=journal)

            if args.journal:
                args.journal.parent.mkdir(parents=True, exist_ok=True)
                with args.journal.open("x", encoding="utf-8") as journal:
                    result = execute(journal)
            else:
                result = execute()
            if args.transitions:
                args.transitions.parent.mkdir(parents=True, exist_ok=True)
                with args.transitions.open("x", encoding="utf-8") as stream:
                    for event in result["trace"]:
                        if event["event"] == "transition":
                            stream.write(json.dumps(event["transition"], ensure_ascii=False, allow_nan=False) + "\n")
    except (ValueError, OSError, KeyError) as error:
        parser.error(str(error))
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(result.get("summary", {k: v for k, v in result.items() if k != "trace"}), ensure_ascii=False, indent=2))
    return 0 if args.evaluate or args.replay or result.get("state") == "completed" else 1


if __name__ == "__main__":
    sys.exit(main())
