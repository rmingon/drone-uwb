import { Subject } from "rxjs";
import { WS_PORT } from "./ports";
import { buildSnapshot } from "./snapshot";
const TOPIC = "state" as const;
const TICK_MS = 250;

const incoming = new Subject<any>();

const server = Bun.serve({
  port: WS_PORT,
  fetch(req, server) {
    if (server.upgrade(req)) return;
    return new Response("this endpoint speaks websocket", { status: 426 });
  },
  websocket: {
    open(ws) {
      ws.subscribe(TOPIC);
      ws.send(JSON.stringify(buildSnapshot()));
    },
    message(_ws, message) {
      try {
        incoming.next(JSON.parse(message.toString()));
      } catch {
      }
    },
    close() {},
  },
});

setInterval(() => {
  server.publish(TOPIC, JSON.stringify(buildSnapshot()));
}, TICK_MS);

export const $wsIncoming = incoming;
export const wsPort = WS_PORT;
