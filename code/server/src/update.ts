import { OTA_PATH, OTA_PORT } from "./ports";
import { readFirmware } from "./firmware";
import { getAnchors, type AnchorInfo } from "./network";

export type UpdateState =
  | "queued"
  | "sent"
  | "downloading"
  | "restarting"
  | "done"
  | "failed"
  | "skipped";

export interface AnchorUpdate {
  address: number;
  state: UpdateState;
  progress: number;
  error: string | null;
  at: number;
}

export interface UpdateJob {
  hash: string;
  startedAt: number;
  finishedAt: number | null;
  error: string | null;
  anchors: AnchorUpdate[];
}

export interface AnchorOtaReport {
  state: "start" | "progress" | "failed" | "done";
  progress: number;
  error?: string;
}

type Sender = (anchorId: string, command: object) => void;

const ANSWER_TIMEOUT_MS = 15000;
const DOWNLOAD_TIMEOUT_MS = 45000;
const RESTART_TIMEOUT_MS = 60000;
const TICK_MS = 500;

const SETTLED: UpdateState[] = ["done", "failed", "skipped"];

let job: UpdateJob | null = null;
let send: Sender = () => {};
let timer: ReturnType<typeof setInterval> | null = null;

export const setSender = (sender: Sender) => {
  send = sender;
};

export const getUpdate = () => job;

const running = () => job !== null && job.finishedAt === null;

const move = (anchor: AnchorUpdate, state: UpdateState, now: number, error: string | null = null) => {
  anchor.state = state;
  anchor.error = error;
  anchor.at = now;
};

const finish = (now: number, error: string | null) => {
  if (!job) return;
  job.finishedAt = now;
  job.error = error;
  for (const anchor of job.anchors) {
    if (!SETTLED.includes(anchor.state)) move(anchor, "skipped", now);
  }
  if (timer) clearInterval(timer);
  timer = null;
};

const fail = (anchor: AnchorUpdate, now: number, error: string) => {
  move(anchor, "failed", now, error);
  finish(now, `anchor ${anchor.address}: ${error}`);
};

export const tick = (now = Date.now()) => {
  if (!job || !running()) return;

  const current = job.anchors.find((anchor) => !SETTLED.includes(anchor.state));
  if (!current) {
    finish(now, null);
    return;
  }

  const info = getAnchors(now).find((anchor) => anchor.address === current.address);
  const waited = now - current.at;

  switch (current.state) {
    case "queued":
      if (!info) {
        fail(current, now, "not connected");
        return;
      }
      send(info.id, { ota: { port: OTA_PORT, path: OTA_PATH } });
      move(current, "sent", now);
      return;

    case "sent":
      if (waited > ANSWER_TIMEOUT_MS) fail(current, now, "no answer to the update command");
      return;

    case "downloading":
      if (waited > DOWNLOAD_TIMEOUT_MS) fail(current, now, "download stalled");
      return;

    case "restarting":
      if (info && info.hash === job.hash && info.lastSeen > current.at) {
        move(current, "done", now);
      } else if (waited > RESTART_TIMEOUT_MS) {
        fail(current, now, "did not come back with the new firmware");
      }
      return;
  }
};

export const noteReport = (anchor: AnchorInfo | undefined, report: AnchorOtaReport, now = Date.now()) => {
  if (!job || !running() || !anchor) return;

  const current = job.anchors.find((entry) => entry.address === anchor.address);
  if (!current || SETTLED.includes(current.state) || current.state === "queued") return;

  switch (report.state) {
    case "start":
    case "progress":
      current.progress = report.progress;
      move(current, "downloading", now);
      return;
    case "done":
      current.progress = 100;
      move(current, "restarting", now);
      return;
    case "failed":
      fail(current, now, report.error ?? "the anchor reported a failure");
      return;
  }
};

export interface UpdateRequest {
  addresses?: number[];
  force?: boolean;
}

export type UpdateStart = { ok: true; job: UpdateJob } | { ok: false; error: string };

export const startUpdate = ({ addresses, force = false }: UpdateRequest = {}, now = Date.now()): UpdateStart => {
  if (running()) return { ok: false, error: "an update is already running" };

  const firmware = readFirmware();
  if (!firmware) return { ok: false, error: "no anchor firmware built, run pio run in base/code" };

  const connected = getAnchors(now);
  const wanted = addresses ?? connected.map((anchor) => anchor.address);
  const missing = wanted.filter((address) => !connected.some((anchor) => anchor.address === address));
  if (missing.length > 0) return { ok: false, error: `not connected: anchor ${missing.join(", ")}` };

  const targets = connected
    .filter((anchor) => wanted.includes(anchor.address))
    .filter((anchor) => force || anchor.hash !== firmware.hash)
    .sort((l, r) => Number(l.main) - Number(r.main) || r.address - l.address);

  job = {
    hash: firmware.hash,
    startedAt: now,
    finishedAt: targets.length === 0 ? now : null,
    error: null,
    anchors: targets.map((anchor) => ({
      address: anchor.address,
      state: "queued",
      progress: 0,
      error: null,
      at: now,
    })),
  };

  if (targets.length > 0 && !timer) timer = setInterval(() => tick(), TICK_MS);
  return { ok: true, job };
};

export const reset = () => {
  if (timer) clearInterval(timer);
  timer = null;
  job = null;
  send = () => {};
};
