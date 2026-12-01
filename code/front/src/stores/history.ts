/*
 * The last few seconds of every reading.
 *
 * A snapshot only holds the latest value, and a single distance says nothing
 * about how much it wanders. Keeping a short window gives the spread shown next
 * to each number and the trail a drone leaves on the plan.
 */

import type { Snapshot } from "../types";

const WINDOW_MS = 10_000;
/** Anchors only range each other every few seconds, so their legs need longer. */
const SURVEY_WINDOW_MS = 60_000;
/** Fewer samples than this and a standard deviation means nothing. */
const MIN_SAMPLES = 5;

export interface Point {
  x: number;
  y: number;
  z: number;
}

interface Sample {
  at: number;
  value: number;
}

interface Fix extends Point {
  at: number;
}

const series = new Map<string, Sample[]>();
const fixes = new Map<string, Fix[]>();
/** when each leg was last measured, so one survey is not counted on every snapshot */
const measured = new Map<string, number>();

const trim = <T extends { at: number }>(samples: T[], now: number, window = WINDOW_MS) => {
  while (samples.length > 0 && now - samples[0]!.at > window) samples.shift();
};

const record = (key: string, at: number, value: number) => {
  let samples = series.get(key);
  if (!samples) series.set(key, (samples = []));
  samples.push({ at, value });
};

const deviation = (samples: Sample[]) => {
  const mean = samples.reduce((sum, s) => sum + s.value, 0) / samples.length;
  return Math.sqrt(samples.reduce((sum, s) => sum + (s.value - mean) ** 2, 0) / samples.length);
};

const SURVEY = "link:";
export const linkKey = (a: number, b: number) => `${SURVEY}${a}-${b}`;
export const rangeKey = (eui: string, anchor: number) => `range:${eui}:${anchor}`;
export const axisKey = (eui: string, axis: "x" | "y" | "z") => `${axis}:${eui}`;

export interface History {
  /** Standard deviation over the window, in metres, by reading key. */
  spread: Map<string, number>;
  /** Recent positions of each drone, oldest first, by EUI. */
  trails: Map<string, Point[]>;
}

export const observe = (snapshot: Snapshot): History => {
  const now = snapshot.at;

  for (const link of snapshot.links) {
    const key = linkKey(link.a, link.b);
    if (measured.get(key) === link.at) continue;
    measured.set(key, link.at);
    record(key, now, link.distance);
  }

  for (const tag of snapshot.tags) {
    for (const range of tag.ranges) record(rangeKey(tag.eui, range.anchor), now, range.distance);

    if (!tag.position) continue;
    const { x, y, z } = tag.position;
    record(axisKey(tag.eui, "x"), now, x);
    record(axisKey(tag.eui, "y"), now, y);
    record(axisKey(tag.eui, "z"), now, z);

    let trail = fixes.get(tag.eui);
    if (!trail) fixes.set(tag.eui, (trail = []));
    trail.push({ at: now, x, y, z });
  }

  const spread = new Map<string, number>();
  for (const [key, samples] of series) {
    trim(samples, now, key.startsWith(SURVEY) ? SURVEY_WINDOW_MS : WINDOW_MS);
    if (samples.length === 0) {
      series.delete(key);
      measured.delete(key);
    } else if (samples.length >= MIN_SAMPLES) {
      spread.set(key, deviation(samples));
    }
  }

  const trails = new Map<string, Point[]>();
  for (const [eui, trail] of fixes) {
    trim(trail, now);
    if (trail.length === 0) fixes.delete(eui);
    else trails.set(eui, trail.map(({ x, y, z }) => ({ x, y, z })));
  }

  return { spread, trails };
};
