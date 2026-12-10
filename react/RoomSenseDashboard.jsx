// Drop-in React dashboard for the RoomSense hub.
//
//   import { RoomSenseDashboard } from "./RoomSenseDashboard.jsx";
//   <RoomSenseDashboard url="ws://localhost:8765" />
//
// RoomSenseView is the same display without the connection, if you already
// hold the data (for example from useRoomSense in a parent component).

import React from "react";
import { useRoomSense } from "./useRoomSense.js";

const COLOURS = ["#ffc400", "#4ea8ff", "#3ecf8e", "#ff7ad9", "#ff9f5a", "#c8ccd2"];
const card = { background: "#181d24", border: "1px solid #2a323d", borderRadius: 10, padding: 14 };
const label = { fontSize: 12, color: "#8b97a6", textTransform: "uppercase", letterSpacing: "0.08em" };

export function RoomMap({ hello, state, size = 520, mirrorMovement = true }) {
  const { width, depth } = hello.room;
  const pad = 20;
  const scale = Math.min((size - 2 * pad) / width, (size - 2 * pad) / depth);
  const w = width * scale + 2 * pad;
  const h = depth * scale + 2 * pad;
  const px = (x) => pad + x * scale;
  const trackPx = (x) => px(mirrorMovement ? width - x : x);
  const py = (y) => pad + (depth - y) * scale; // depth runs up the screen
  return (
    <svg viewBox={`0 0 ${w} ${h}`} width="100%" role="img" aria-label="Room map">
      {hello.zones.map((zone) => (
        <g key={zone.name}>
          <rect x={px(zone.x)} y={py(zone.y + zone.h)} width={zone.w * scale} height={zone.h * scale}
                fill={state.zones[zone.name] > 0 ? "rgba(62,207,142,0.16)" : "none"} stroke="#2a323d" />
          <text x={px(zone.x) + 8} y={py(zone.y + zone.h) + 20} fill="#8b97a6" fontSize="14">{zone.name}</text>
        </g>
      ))}
      <rect x={px(0)} y={py(depth)} width={width * scale} height={depth * scale}
            fill="none" stroke="#e8ecf1" strokeWidth="2" />
      {hello.radars.map((radar) => (
        <circle key={radar.id} cx={px(radar.x)} cy={py(radar.y)} r="6" fill="#ff5a5a" />
      ))}
      {state.tracks.map((track) => {
        const colour = COLOURS[track.slot % COLOURS.length];
        return (
          <g key={track.slot}>
            <polyline points={track.trail.map(([x, y]) => `${trackPx(x)},${py(y)}`).join(" ")}
                      fill="none" stroke={colour} strokeWidth="2" opacity="0.6" />
            <circle cx={trackPx(track.x)} cy={py(track.y)} r="13" fill={colour} />
            <text x={trackPx(track.x)} y={py(track.y) + 5} textAnchor="middle" fontSize="14"
                  fontWeight="700" fill="#10141a">{track.slot}</text>
          </g>
        );
      })}
    </svg>
  );
}

export function RoomSenseView({ connected, hello, state, events = [] }) {
  const [mirrorMovement, setMirrorMovement] = React.useState(true);
  if (!hello || !state) {
    return <div style={{ ...card, color: "#8b97a6" }}>{connected ? "Waiting for data" : "Connecting to RoomSense"}</div>;
  }
  return (
    <div style={{ color: "#e8ecf1", fontFamily: "system-ui, sans-serif", display: "grid", gap: 14 }}>
      {hello.simulated && (
        <div style={{ background: "#f5a524", color: "#1a1205", padding: "8px 14px", borderRadius: 8, fontWeight: 600 }}>
          SIMULATED DATA: invented people, not real sensors
        </div>
      )}
      <div style={{ ...card, display: "grid", gap: 10 }}>
        <button type="button" aria-pressed={mirrorMovement}
                onClick={() => setMirrorMovement((enabled) => !enabled)}
                style={{ justifySelf: "end", border: "1px solid #2a323d", borderRadius: 6,
                         padding: "5px 9px", background: "#0f1216", color: "#e8ecf1", cursor: "pointer" }}>
          Mirroring: {mirrorMovement ? "on" : "off"}
        </button>
        <RoomMap hello={hello} state={state} mirrorMovement={mirrorMovement} />
      </div>
      <div style={{ ...card, display: "grid", gridTemplateColumns: "repeat(3, 1fr)", gap: 12 }}>
        <div><div style={label}>Status</div>
          <div style={{ fontSize: 22, fontWeight: 600, color: state.occupied ? "#3ecf8e" : "#56606e" }}>
            {state.occupied ? "Occupied" : "Empty"}</div></div>
        <div><div style={label}>People seen</div><div style={{ fontSize: 22, fontWeight: 600 }}>{state.count}</div></div>
        <div><div style={label}>Movement</div>
          <div style={{ fontSize: 22, fontWeight: 600 }}>{Math.round(state.movement * 100)}%</div></div>
      </div>
      {state.vitals.length > 0 && (
        <div style={card}>
          <div style={label}>Breathing and heart rate</div>
          {state.vitals.map((vital) => (
            <div key={vital.id} style={{ display: "flex", justifyContent: "space-between", padding: "6px 0" }}>
              <span>{vital.breathing_bpm ?? "-"} breaths/min, {vital.heart_bpm ?? "-"} beats/min</span>
              <span style={{ color: vital.quality === "ok" ? "#3ecf8e" : "#8b97a6" }}>{vital.quality.replace("_", " ")}</span>
            </div>
          ))}
          <div style={{ fontSize: 12, color: "#8b97a6" }}>One still person, 0.4 to 1.5 m from the sensor. Not a medical device.</div>
        </div>
      )}
      <div style={card}>
        <div style={label}>Events</div>
        {events.length === 0 && <div style={{ color: "#8b97a6" }}>Waiting for events.</div>}
        {events.slice(0, 8).map((event, index) => (
          <div key={`${event.at}-${index}`} style={{ fontSize: 13, padding: "3px 0" }}>
            {event.kind.replace("_", " ")} {event.zone} {event.slot >= 0 ? `(person ${event.slot})` : ""}
          </div>
        ))}
      </div>
    </div>
  );
}

export function RoomSenseDashboard({ url = "ws://localhost:8765" }) {
  return <RoomSenseView {...useRoomSense(url)} />;
}
