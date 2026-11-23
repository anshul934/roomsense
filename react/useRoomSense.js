// React hook for the RoomSense hub.
//
//   const { connected, hello, state, events } = useRoomSense("ws://localhost:8765");
//
//   state.occupied          true / false
//   state.count             people the radars can see
//   state.movement          0 to 1
//   state.tracks            [{ slot, x, y, nx, ny, speed, confidence, zone }]
//   state.zones             { zoneName: peopleCount }
//   state.vitals            [{ id, present, breathing_bpm, heart_bpm, quality }]
//   events                  the latest zone and room events, newest first
//   hello.simulated         true when the hub is running on simulated data

import { useEffect, useState } from "react";
import { connectRoomSense } from "./roomsenseClient.js";

export function useRoomSense(url = "ws://localhost:8765", { maxEvents = 40 } = {}) {
  const [connected, setConnected] = useState(false);
  const [hello, setHello] = useState(null);
  const [state, setState] = useState(null);
  const [events, setEvents] = useState([]);

  useEffect(() => {
    const stop = connectRoomSense(url, {
      onStatus: setConnected,
      onHello: setHello,
      onState: (next) => {
        setState(next);
        if (next.events.length) {
          const stamped = next.events.map((event) => ({ ...event, at: Date.now() }));
          setEvents((previous) => [...stamped.reverse(), ...previous].slice(0, maxEvents));
        }
      },
    });
    return stop;
  }, [url, maxEvents]);

  return { connected, hello, state, events };
}
