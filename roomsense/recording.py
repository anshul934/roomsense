"""Save raw radar frames to a file so a walk-through can be replayed later."""

import json


class Recorder:
    def __init__(self, path):
        self.handle = open(path, "w", encoding="utf-8")

    def write(self, radar_id, stamped):
        for stamp, targets in stamped:
            self.handle.write(json.dumps({
                "radar": radar_id, "t": round(stamp, 4),
                "targets": [[t.x, t.y, t.speed] for t in targets]}) + "\n")
        self.handle.flush()

    def close(self):
        self.handle.close()