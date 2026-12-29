"""Explicit test-only references; production src never imports this helper."""
import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location('test_route_generator', Path(__file__).resolve().parents[1] / 'scripts/generate_test_routes.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
plan = module.plan
make_routes = module.make_routes
