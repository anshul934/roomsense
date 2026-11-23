"""Immersive control output: OSC messages for Unreal, TouchDesigner, lighting desks."""


class OscOutput:
    def __init__(self, host, port, max_tracks, simulated=False):
        from pythonosc.udp_client import SimpleUDPClient
        self.client = SimpleUDPClient(host, port)
        self.max_tracks = max_tracks
        self.simulated = simulated

    def send(self, state):
        send = self.client.send_message
        send("/room/simulated", int(self.simulated))
        send("/room/occupied", int(state["occupied"]))
        send("/room/count", state["count"])
        send("/room/movement", float(state["movement"]))
        send("/room/unseen_presence", int(state["unseen_presence"]))
        send("/room/wifi_occupied", int(state["wifi"]["occupied"]))
        send("/room/wifi_level", float(state["wifi"]["level"]))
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
        for vital in state.get("vitals", ()):
            base = f"/vitals/{vital['id']}"
            send(base + "/present", int(vital["present"]))
            send(base + "/valid", int(vital["quality"] == "ok"))
            send(base + "/breathing", float(vital["breathing_bpm"] or 0.0))
            send(base + "/heart", float(vital["heart_bpm"] or 0.0))
        for kind, zone, slot in state["events"]:
            send(f"/event/{kind}", [zone, slot] if zone else 1)


def status_line(state, simulated):
    wifi = state["wifi"]
    zones = " ".join(f"{name}:{count}" for name, count in state["zones"].items())
    tracks = " ".join(f"#{t['slot']}({t['x']:.1f},{t['y']:.1f})" for t in state["tracks"])
    vitals = " ".join(
        f"{v['id']}:{v['quality']}"
        + (f"(br {v['breathing_bpm']} hr {v['heart_bpm']})" if v["quality"] == "ok" else "")
        for v in state.get("vitals", ()))
    if vitals:
        tracks = f"{tracks} vitals[{vitals}]"
    return (f"{'[SIMULATED] ' if simulated else ''}"
            f"room={'OCCUPIED' if state['occupied'] else 'empty':8s} "
            f"people={state['count']} movement={state['movement']:.2f} "
            f"wifi={wifi['state']}({wifi['level']:.2f}) "
            f"zones[{zones}] {tracks}")
