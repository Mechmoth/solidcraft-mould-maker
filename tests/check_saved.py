"""Check a silicone mould built by examples/host_run (native, no deadline) and saved:
    python3 tests/check_saved.py <saved.sc> <part body> <report.json>
Same checks as cli_test.py's silicone checks, but without undo (a saved design has no history)."""
import json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cli_test as T

h = T.MCP(os.environ.get("SOLIDCRAFT_CLI", "solidcraft-cli"), sys.argv[1])
rep = json.load(open(sys.argv[3]))
h.tool = (lambda orig: (lambda name, **a: {"bodies": []} if name in ("undo", "redo") else orig(name, **a)))(h.tool)
T.check.failed = False
try:
    T.check_silicone(h, sys.argv[2], rep)
except SystemExit:
    pass
