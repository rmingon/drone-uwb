/* Short names, the same on the plan and in the tables. */

import type { SnapshotTag } from "./types";

export const anchorName = (address: number) => `A${address}`;

/** D1, D2... in EUI order, so a drone keeps its name while others come and go. */
export const droneNames = (tags: readonly SnapshotTag[]) =>
  new Map(
    tags
      .map((tag) => tag.eui)
      .sort()
      .map((eui, index) => [eui, `D${index + 1}`]),
  );
