#!/usr/bin/env python3
"""Private stdin/stdout JSONL gateway; no listening port, no CARLA dependencies."""
import contextlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def main():
    session = None
    output = sys.stdout
    try:
        for line in sys.stdin:
            try:
                if len(line) > 262144:
                    raise ValueError("Request too large")
                request = json.loads(line)
                with contextlib.redirect_stdout(sys.stderr):
                    from simulator.external import ExternalSession
                    op = request.pop("op")
                    if op == "init":
                        if session is not None:
                            raise ValueError("Session already initialized")
                        session = ExternalSession(**request)
                        result = {"ready": True}
                    elif op == "close":
                        break
                    elif session is None:
                        raise ValueError("Initialize first")
                    elif op == "advance":
                        result = session.advance(**request)
                    elif op == "set_power":
                        result = session.set_power(**request)
                    elif op == "submit":
                        result = session.submit(**request)
                    else:
                        raise ValueError("Unknown operation")
                response = {"ok": True, "result": result}
            except Exception as exc:
                response = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
            output.write(json.dumps(response, allow_nan=False) + '\n')
            output.flush()
    finally:
        if session is not None:
            session.close()


if __name__ == '__main__':
    main()
