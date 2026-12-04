import { reactive, shallowReadonly } from "vue";
import type { Snapshot } from "../types";
import { demoSnapshot } from "./demo";
import { observe, type Point } from "./history";

const RECONNECT_MS = 2000;

const serverUrl = () => {
  const configured = import.meta.env.VITE_SERVER_WS;
  if (configured) return configured as string;
  return `ws://${location.hostname || "localhost"}:1227`;
};

const controlUrl = () => {
  const configured = import.meta.env.VITE_SERVER_HTTP;
  if (configured) return configured as string;
  return `http://${location.hostname || "localhost"}:7052`;
};

export const updateAnchors = async (): Promise<string | null> => {
  try {
    const response = await fetch(`${controlUrl()}/update`, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: "{}",
    });
    if (response.ok) return null;
    const body = (await response.json().catch(() => ({}))) as { error?: string };
    return body.error ?? `the server answered ${response.status}`;
  } catch {
    return `cannot reach ${controlUrl()}`;
  }
};

const state = reactive({
  connected: false,
  demo: false,
  snapshot: null as Snapshot | null,
  spread: new Map<string, number>(),
  trails: new Map<string, Point[]>(),
  lastError: "",
});

const accept = (snapshot: Snapshot) => {
  const { spread, trails } = observe(snapshot);
  state.snapshot = snapshot;
  state.spread = spread;
  state.trails = trails;
};

let socket: WebSocket | null = null;
let retry: ReturnType<typeof setTimeout> | null = null;

const connect = () => {
  try {
    socket = new WebSocket(serverUrl());
  } catch (error) {
    state.lastError = String(error);
    scheduleRetry();
    return;
  }

  socket.onopen = () => {
    state.connected = true;
    state.lastError = "";
  };

  socket.onmessage = (event) => {
    try {
      const message = JSON.parse(event.data) as Snapshot;
      if (message.type === "state") accept(message);
    } catch {
    }
  };

  socket.onclose = () => {
    state.connected = false;
    scheduleRetry();
  };

  socket.onerror = () => {
    state.lastError = `cannot reach ${serverUrl()}`;
  };
};

const scheduleRetry = () => {
  if (retry) return;
  retry = setTimeout(() => {
    retry = null;
    connect();
  }, RECONNECT_MS);
};

export const startNetworkState = () => {
  if (new URLSearchParams(location.search).has("demo")) {
    state.demo = true;
    state.connected = true;
    setInterval(() => accept(demoSnapshot()), 100);
    return;
  }
  connect();
};

export const networkState = shallowReadonly(state);
export const serverAddress = serverUrl;
