export const ANCHOR_TIMEOUT_MS = 15000;

export const LINK_MAX_AGE_MS = 60000;

export interface AnchorInfo {
  id: string;
  ip: string;
  address: number;
  main: boolean;
  next?: number;
  peers?: number[];
  version?: string;
  built?: string;
  hash?: string;
  lastSeen: number;
}

export interface PeerLink {
  a: number;
  b: number;
  distance: number;
  los: boolean;
  at: number;
}

const anchors = new Map<string, AnchorInfo>();
const links = new Map<string, PeerLink>();

const linkKey = (a: number, b: number) => (a < b ? `${a}|${b}` : `${b}|${a}`);

export const registerAnchor = (info: Omit<AnchorInfo, "lastSeen">, now = Date.now()) => {
  anchors.set(info.id, { ...info, lastSeen: now });
};

export const touchAnchor = (id: string, now = Date.now()) => {
  const anchor = anchors.get(id);
  if (anchor) anchor.lastSeen = now;
};

export const getAnchor = (id: string) => anchors.get(id);

export const getAnchors = (now = Date.now()) =>
  [...anchors.values()].filter((a) => now - a.lastSeen < ANCHOR_TIMEOUT_MS);

export const getAllAnchors = () => [...anchors.values()];

export const setPeerLink = (
  from: number,
  to: number,
  distance: number,
  los: boolean,
  now = Date.now(),
) => {
  if (from === to) return;
  links.set(linkKey(from, to), {
    a: Math.min(from, to),
    b: Math.max(from, to),
    distance,
    los,
    at: now,
  });
};

export const getPeerLinks = (now = Date.now()) =>
  [...links.values()].filter((l) => now - l.at < LINK_MAX_AGE_MS);

export const getPeerDistance = (a: number, b: number, now = Date.now()) => {
  const link = links.get(linkKey(a, b));
  if (!link || now - link.at >= LINK_MAX_AGE_MS) return undefined;
  return link.distance;
};

export const reset = () => {
  anchors.clear();
  links.clear();
};
