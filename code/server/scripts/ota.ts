import { existsSync } from "node:fs";
import { homedir } from "node:os";
import { join } from "node:path";
import { fileURLToPath } from "node:url";
import { OTA_PORT } from "../src/ports";

const args = process.argv.slice(2);
const force = args.includes("--force");
const build = !args.includes("--no-build");
const addresses = args.filter((arg) => /^\d+$/.test(arg)).map(Number);

const server = process.env["SERVER"] ?? `http://localhost:${OTA_PORT}`;
const project = fileURLToPath(new URL("../../../base/code", import.meta.url));

interface Status {
  firmware: { version: string; built: string; hash: string; size: number } | null;
  update: {
    finishedAt: number | null;
    error: string | null;
    anchors: { address: number; state: string; progress: number; error: string | null }[];
  } | null;
  anchors: { address: number; main: boolean; hash: string | null; current: boolean | null }[];
}

const fail = (message: string): never => {
  console.error(message);
  process.exit(1);
};

const pio = () => {
  const bundled = join(homedir(), ".platformio", "penv", "bin", "pio");
  return existsSync(bundled) ? bundled : "pio";
};

const request = async (path: string, init?: RequestInit) => {
  const response = await fetch(`${server}${path}`, init).catch(() =>
    fail(`no answer from ${server}: start the server first, bun run start`),
  );
  const body = (await response.json()) as Status & { error?: string };
  if (!response.ok) fail(body.error ?? `the server answered ${response.status}`);
  return body;
};

if (build) {
  console.log("building base/code");
  const built = Bun.spawnSync([pio(), "run", "-d", project], { stdout: "ignore", stderr: "inherit" });
  if (built.exitCode !== 0) fail("the build failed, nothing was sent");
}

const before = await request("/status");
if (!before.firmware) fail("the server finds no firmware in base/code/.pio, build it first");
console.log(`image ${before.firmware!.hash}, version ${before.firmware!.version}, built ${before.firmware!.built}`);

if (before.anchors.length === 0) fail("no anchor is connected");
for (const anchor of before.anchors) {
  const state = anchor.current === null ? "too old to say what it runs" : anchor.current ? "up to date" : `runs ${anchor.hash}`;
  console.log(`  anchor ${anchor.address}${anchor.main ? " (main)" : ""}: ${state}`);
}

const started = await request("/update", {
  method: "POST",
  headers: { "Content-Type": "application/json" },
  body: JSON.stringify({ addresses: addresses.length > 0 ? addresses : undefined, force }),
});

if (started.update?.anchors.length === 0) {
  console.log("nothing to do, every anchor already runs this image");
  process.exit(0);
}

const said = new Map<number, string>();
for (;;) {
  const { update } = await request("/status");
  if (!update) fail("the server lost track of the update");

  for (const anchor of update!.anchors) {
    const line =
      anchor.state === "downloading" ? `downloading ${anchor.progress} %` :
      anchor.state === "failed" ? `failed: ${anchor.error}` :
      anchor.state;
    if (anchor.state !== "queued" && said.get(anchor.address) !== line) {
      said.set(anchor.address, line);
      console.log(`  anchor ${anchor.address}: ${line}`);
    }
  }

  if (update!.finishedAt !== null) {
    if (update!.error) fail(`stopped, ${update!.error}`);
    console.log("done");
    process.exit(0);
  }
  await Bun.sleep(500);
}
