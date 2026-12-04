export interface AnchorPoint {
  address: number;
  x: number;
  y: number;
  z: number;
}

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

export interface TagRange {
  anchor: number;
  distance: number;
  los: boolean;
}

export interface Position {
  x: number;
  y: number;
  z: number;
  used: number;
  zAssumed: boolean;
}

export interface Telemetry {
  altitude: number | null;
  battery: number | null;
  at: number;
}

export interface SnapshotTag {
  eui: string;
  ranges: TagRange[];
  position: Position | null;
  telemetry: Telemetry | null;
}

export interface FirmwareInfo {
  version: string;
  project: string;
  built: string;
  hash: string;
  size: number;
}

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
