import type { SnapshotTag } from "./types";

export const anchorName = (address: number) => `A${address}`;

export const droneNames = (tags: readonly SnapshotTag[]) =>
  new Map(
    tags
      .map((tag) => tag.eui)
      .sort()
      .map((eui, index) => [eui, `D${index + 1}`]),
  );
