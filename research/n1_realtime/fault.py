"""Development-only transport faults, never loaded during real runs."""

import json
import time


class Delayed:
    def __init__(self, kind):
        assert kind in ("dev", "recovery")
        self.first = True

    def __call__(self, prompt, schema, notify, cancel):
        packet = json.loads(prompt.splitlines()[-1])
        if packet["request"] != "grid" and self.first:
            self.first = False
            time.sleep(1.4)
            raise TimeoutError("injected")
        cancel.wait(1.75 if packet["request"] == "grid" else 2.2)
        return dict(
            source="test_double",
            output=dict(
                decision="plan" if packet["idle"] else "continue",
                steps=packet["pending"][:4] if packet["idle"] else [],
                why="fault injection",
            ),
        )
