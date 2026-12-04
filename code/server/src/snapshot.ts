import { readFirmware, type FirmwareInfo } from "./firmware";
import { solveLayout, type AnchorPoint } from "./layout";
import { getAnchors, getPeerDistance, getPeerLinks } from "./network";
import { solvePosition, type Position } from "./position";
import { getKnownTags, getRanges } from "./ranging";
import { getTelemetry, type Telemetry } from "./telemetry";
import { getUpdate, type UpdateJob } from "./update";

export interface SnapshotAnchor {
  id: string;
  address: number;
  main: boolean;
  ip: string;
  lastSeen: number;
  version: string | null;
  hash: string | null;
  current: boolean | null;
}

export interface SnapshotLink {
  a: number;
  b: number;
  distance: number;
  los: boolean;
  at: number;
}

export interface SnapshotTagRange {
  anchor: number;
  distance: number;
  los: boolean;
}

export interface SnapshotTag {
  eui: string;
  ranges: SnapshotTagRange[];
  position: Position | null;
  telemetry: Telemetry | null;
}

export interface Snapshot {
  type: "state";
  at: number;
  anchors: SnapshotAnchor[];
  links: SnapshotLink[];
  layout: AnchorPoint[] | null;
  tags: SnapshotTag[];
  firmware: FirmwareInfo | null;
  update: UpdateJob | null;
}

export const buildSnapshot = (now = Date.now()): Snapshot => {
  const anchors = getAnchors(now);
  const firmware = readFirmware();
  const byAddress = new Map(anchors.map((a) => [a.id, a.address]));

  const layout = solveLayout(
    anchors.map((a) => a.address),
    (a, b) => getPeerDistance(a, b, now),
  );

  const tags: SnapshotTag[] = [];
  for (const eui of getKnownTags()) {
    const ranges = getRanges(eui, now)
      .map((sample) => ({
        anchor: byAddress.get(sample.anchor) ?? 0,
        distance: sample.distance,
        los: sample.los,
      }))
      .sort((l, r) => l.anchor - r.anchor);
    if (ranges.length === 0) continue;

    const clear = ranges.filter((r) => r.los);
    const position = layout
      ? solvePosition(layout, clear.length >= 4 ? clear : ranges)
      : null;
    tags.push({ eui, ranges, position, telemetry: getTelemetry(eui, now) });
  }

  return {
    type: "state",
    at: now,
    anchors: anchors
      .map(({ id, address, main, ip, lastSeen, version, hash }) => ({
        id,
        address,
        main,
        ip,
        lastSeen,
        version: version ?? null,
        hash: hash ?? null,
        current: firmware && hash ? hash === firmware.hash : null,
      }))
      .sort((l, r) => l.address - r.address),
    links: getPeerLinks(now).sort((l, r) => l.a - r.a || l.b - r.b),
    layout,
    tags,
    firmware,
    update: getUpdate(),
  };
};
