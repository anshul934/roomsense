"""Immersive control output: OSC messages for Unreal, TouchDesigner, lighting desks."""


class OscOutput:
    def __init__(self, host, port, max_tracks):
        from pythonosc.udp_client import SimpleUDPClient
        self.client = SimpleUDPClient(host, port)
        self.max_tracks = max_tracks

    def send(self, state):
        send = self.client.send_message
        send("/room/occupied", int(state["occupied"]))
        send("/room/count", state["count"])
        send("/room/movement", float(state["movement"]))
        by_slot = {track["slot"]: track for track in state["tracks"]}
        for slot in range(self.max_tracks):     # fixed slots, so receivers can bind once
            track = by_slot.get(slot)
            send(f"/track/{slot}/active", int(track is not None))
            if track:
                send(f"/track/{slot}/position", [track["x"], track["y"]])
                send(f"/track/{slot}/normalized", [track["nx"], track["ny"]])
                send(f"/track/{slot}/speed", float(track["speed"]))
                send(f"/track/{slot}/confidence", float(track["confidence"]))
        for name, count in state["zones"].items():
            send(f"/zone/{name}/count", count)
            send(f"/zone/{name}/occupied", int(count > 0))
        for kind, zone, slot in state["events"]:
            send(f"/event/{kind}", [zone, slot] if zone else 1)


def status_line(state):
    zones = " ".join(f"{name}:{count}" for name, count in state["zones"].items())
    tracks = " ".join(f"#{t['slot']}({t['x']:.1f},{t['y']:.1f})" for t in state["tracks"])
    return (f"room={'OCCUPIED' if state['occupied'] else 'empty':8s} "
            f"people={state['count']} movement={state['movement']:.2f} "
            f"zones[{zones}] {tracks}")
