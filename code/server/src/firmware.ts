import { readFileSync, statSync } from "node:fs";
import { fileURLToPath } from "node:url";

export interface FirmwareInfo {
  version: string;
  project: string;
  built: string;
  hash: string;
  size: number;
}

const DESCRIPTION_OFFSET = 0x20;
const DESCRIPTION_MAGIC = 0xabcd5432;
const VERSION_AT = 16;
const PROJECT_AT = 48;
const TIME_AT = 80;
const DATE_AT = 96;
const HASH_AT = 144;
const DESCRIPTION_LEN = 176;
export const HASH_CHARS = 16;

const text = (bytes: Uint8Array, at: number, length: number) => {
  const field = bytes.subarray(at, at + length);
  const end = field.indexOf(0);
  return new TextDecoder().decode(end < 0 ? field : field.subarray(0, end));
};

export const parseDescription = (image: Uint8Array): Omit<FirmwareInfo, "size"> | null => {
  if (image.length < DESCRIPTION_OFFSET + DESCRIPTION_LEN) return null;

  const block = image.subarray(DESCRIPTION_OFFSET, DESCRIPTION_OFFSET + DESCRIPTION_LEN);
  const magic = new DataView(block.buffer, block.byteOffset, 4).getUint32(0, true);
  if (magic !== DESCRIPTION_MAGIC) return null;

  const hash = [...block.subarray(HASH_AT, HASH_AT + HASH_CHARS / 2)]
    .map((byte) => byte.toString(16).padStart(2, "0"))
    .join("");

  return {
    version: text(block, VERSION_AT, 32),
    project: text(block, PROJECT_AT, 32),
    built: `${text(block, DATE_AT, 16)} ${text(block, TIME_AT, 16)}`,
    hash,
  };
};

const DEFAULT_PATH = fileURLToPath(
  new URL("../../../base/code/.pio/build/esp32dev/firmware.bin", import.meta.url),
);

export const firmwarePath = () => process.env["ANCHOR_FIRMWARE"] ?? DEFAULT_PATH;

let cache: { path: string; modified: number; info: FirmwareInfo | null } | null = null;

export const readFirmware = (): FirmwareInfo | null => {
  const path = firmwarePath();
  try {
    const { mtimeMs, size } = statSync(path);
    if (cache && cache.path === path && cache.modified === mtimeMs) return cache.info;

    const description = parseDescription(readFileSync(path));
    cache = { path, modified: mtimeMs, info: description ? { ...description, size } : null };
    return cache.info;
  } catch {
    return null;
  }
};
