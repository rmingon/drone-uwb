export const RANGE_MAX_AGE_MS = 2000;

export interface RangeSample {
  anchor: string;
  tag: string;
  distance: number;
  rawDistance: number;
  rxPower: number;
  fpPower: number;
  los: boolean;
  at: number;
}

const tagAddresses = new Map<number, string>();
const samples = new Map<string, RangeSample>();

const key = (anchor: string, tag: string) => `${anchor}|${tag}`;

export const registerTagAddress = (address: number, eui: string) => {
  tagAddresses.set(address, eui);
};

export const resolveTagAddress = (address: number) => tagAddresses.get(address);

export const getKnownTags = () => [...new Set(tagAddresses.values())];

export const setRange = (sample: RangeSample) => {
  samples.set(key(sample.anchor, sample.tag), sample);
};

export const getRange = (anchor: string, tag: string, now = Date.now()) => {
  const sample = samples.get(key(anchor, tag));
  if (!sample || now - sample.at >= RANGE_MAX_AGE_MS) return undefined;
  return sample;
};

export const getRanges = (tag: string, now = Date.now()) =>
  [...samples.values()].filter((s) => s.tag === tag && now - s.at < RANGE_MAX_AGE_MS);

export const getAllRanges = (now = Date.now()) =>
  [...samples.values()].filter((s) => now - s.at < RANGE_MAX_AGE_MS);

export const getUsableRanges = (tag: string, now = Date.now()) =>
  getRanges(tag, now).filter((s) => s.los);

export const reset = () => {
  samples.clear();
  tagAddresses.clear();
};
