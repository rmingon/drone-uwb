import { expect, test, describe, beforeEach, afterEach } from "bun:test";
import { mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join } from "node:path";
import { parseDescription } from "../src/firmware";
import { registerAnchor, reset as resetNetwork } from "../src/network";
import { getUpdate, noteReport, reset, setSender, startUpdate, tick } from "../src/update";

const NEW_HASH = "00112233445566778899aabbccddeeff";
const OLD_HASH = "ffffffffffffffff";

const image = (hashHex = NEW_HASH) => {
  const bytes = new Uint8Array(0x20 + 256);
  const put = (at: number, text: string) => bytes.set(new TextEncoder().encode(text), 0x20 + at);
  new DataView(bytes.buffer).setUint32(0x20, 0xabcd5432, true);
  put(16, "1a2b3c4-dirty");
  put(48, "base-anchor");
  put(80, "22:06:00");
  put(96, "Dec  1 2026");
  bytes.set(Buffer.from(hashHex, "hex"), 0x20 + 144);
  return bytes;
};

const anchor = (address: number, over: { main?: boolean; hash?: string } = {}, now?: number) =>
  registerAnchor(
    { id: `a${address}`, ip: `10.0.0.${address}`, address, main: over.main ?? false, hash: over.hash ?? OLD_HASH },
    now,
  );

describe("firmware description", () => {
  test("reads version, build time and the start of the hash", () => {
    expect(parseDescription(image())).toEqual({
      version: "1a2b3c4-dirty",
      project: "base-anchor",
      built: "Dec  1 2026 22:06:00",
      hash: NEW_HASH.slice(0, 16),
    });
  });

  test("refuses a file that is not an image", () => {
    expect(parseDescription(new Uint8Array(512))).toBeNull();
    expect(parseDescription(new Uint8Array(8))).toBeNull();
  });
});

describe("anchor update", () => {
  const hash = NEW_HASH.slice(0, 16);
  let directory: string;
  let sent: { id: string; command: object }[];

  beforeEach(() => {
    reset();
    resetNetwork();
    directory = mkdtempSync(join(tmpdir(), "anchor-firmware-"));
    process.env["ANCHOR_FIRMWARE"] = join(directory, "firmware.bin");
    writeFileSync(process.env["ANCHOR_FIRMWARE"], image());
    sent = [];
    setSender((id, command) => sent.push({ id, command }));
  });

  afterEach(() => {
    reset();
    rmSync(directory, { recursive: true, force: true });
    delete process.env["ANCHOR_FIRMWARE"];
  });

  const succeed = (address: number, now: number) => {
    tick(now);
    noteReport({ id: `a${address}`, ip: "", address, main: false, lastSeen: now }, { state: "start", progress: 0 }, now + 100);
    noteReport({ id: `a${address}`, ip: "", address, main: false, lastSeen: now }, { state: "done", progress: 100 }, now + 200);
    anchor(address, { hash, main: address === 1 }, now + 5000);
    tick(now + 5000);
  };

  test("does one anchor at a time and keeps the main one for last", () => {
    anchor(1, { main: true }, 0);
    anchor(2, {}, 0);
    anchor(3, {}, 0);

    const started = startUpdate({}, 0);
    expect(started.ok).toBe(true);
    expect(getUpdate()?.anchors.map((a) => a.address)).toEqual([3, 2, 1]);

    tick(0);
    expect(sent).toEqual([{ id: "a3", command: { ota: { port: 7052, path: "/firmware.bin" } } }]);

    tick(1000);
    expect(sent).toHaveLength(1);

    succeed(3, 1000);
    anchor(1, { main: true }, 6000);
    anchor(2, {}, 6000);
    tick(6000);
    expect(sent.map((s) => s.id)).toEqual(["a3", "a2"]);
  });

  test("is finished once every anchor announces the new hash", () => {
    anchor(2, {}, 0);
    startUpdate({}, 0);
    succeed(2, 0);
    tick(5001);

    const job = getUpdate();
    expect(job?.anchors[0]?.state).toBe("done");
    expect(job?.finishedAt).not.toBeNull();
    expect(job?.error).toBeNull();
  });

  test("leaves alone the anchors that already run the image", () => {
    anchor(2, { hash }, 0);
    anchor(3, {}, 0);

    startUpdate({}, 0);
    expect(getUpdate()?.anchors.map((a) => a.address)).toEqual([3]);

    reset();
    setSender(() => {});
    startUpdate({ force: true }, 0);
    expect(getUpdate()?.anchors.map((a) => a.address)).toEqual([3, 2]);
  });

  test("stops at the first failure and leaves the rest untouched", () => {
    anchor(2, {}, 0);
    anchor(3, {}, 0);
    startUpdate({}, 0);

    tick(0);
    noteReport({ id: "a3", ip: "", address: 3, main: false, lastSeen: 0 }, { state: "failed", progress: 40, error: "ESP_FAIL" }, 500);

    const job = getUpdate();
    expect(job?.anchors.map((a) => a.state)).toEqual(["failed", "skipped"]);
    expect(job?.error).toBe("anchor 3: ESP_FAIL");
    expect(sent).toHaveLength(1);
  });

  test("gives up on an anchor that does not come back with the new image", () => {
    anchor(2, {}, 0);
    startUpdate({}, 0);
    tick(0);
    noteReport({ id: "a2", ip: "", address: 2, main: false, lastSeen: 0 }, { state: "done", progress: 100 }, 1000);

    anchor(2, {}, 10000);
    tick(10000);
    expect(getUpdate()?.finishedAt).toBeNull();

    anchor(2, {}, 62000);
    tick(62000);
    expect(getUpdate()?.error).toBe("anchor 2: did not come back with the new firmware");
  });

  test("refuses to start without an image, or for an anchor that is not there", () => {
    anchor(2, {}, 0);
    expect(startUpdate({ addresses: [7] }, 0)).toEqual({ ok: false, error: "not connected: anchor 7" });

    rmSync(process.env["ANCHOR_FIRMWARE"]!);
    expect(startUpdate({}, 0).ok).toBe(false);
  });
});
