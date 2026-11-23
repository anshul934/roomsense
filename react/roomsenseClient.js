// Plain JavaScript connection to the RoomSense hub. No React needed.
//
//   const stop = connectRoomSense("ws://localhost:8765", {
//     onHello: (hello) => {},   // room layout, sent once per connection
//     onState: (state) => {},   // live room state, about 20 times a second
//     onStatus: (connected) => {},
//   });
//   stop();                     // call to disconnect
//
// It reconnects by itself if the hub restarts.

export function connectRoomSense(url, handlers = {}, options = {}) {
  const retryMs = options.retryMs ?? 1500;
  const Socket = options.WebSocket ?? globalThis.WebSocket;
  let socket = null;
  let timer = null;
  let stopped = false;

  function open() {
    const current = new Socket(url);
    socket = current;
    let finished = false;

    // Some runtimes report a failed connection as "error" only, others as
    // "error" then "close". Either way, retry exactly once per attempt.
    function finish() {
      if (finished) return;
      finished = true;
      try {
        current.close();          // make sure a half-open socket is gone
      } catch {
        // already closed
      }
      handlers.onStatus?.(false);
      if (!stopped) timer = setTimeout(open, retryMs);
    }

    current.onopen = () => handlers.onStatus?.(true);
    current.onmessage = (event) => {
      let message;
      try {
        message = JSON.parse(event.data);
      } catch {
        return;
      }
      if (message.type === "hello") handlers.onHello?.(message);
      else if (message.type === "state") handlers.onState?.(message);
    };
    current.onclose = finish;
    current.onerror = finish;
  }

  open();
  return function stop() {
    stopped = true;
    clearTimeout(timer);
    try {
      if (socket) socket.close();
    } catch {
      // already closed
    }
  };
}
