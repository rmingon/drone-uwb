import { firmwarePath, readFirmware } from "./firmware";
import { getAnchors } from "./network";
import { OTA_PATH, OTA_PORT } from "./ports";
import { getUpdate, startUpdate, type UpdateRequest } from "./update";

const CORS = {
  "Access-Control-Allow-Origin": "*",
  "Access-Control-Allow-Methods": "GET, POST, OPTIONS",
  "Access-Control-Allow-Headers": "Content-Type",
};

const json = (body: unknown, status = 200) =>
  new Response(JSON.stringify(body), {
    status,
    headers: { ...CORS, "Content-Type": "application/json" },
  });

const status = () => {
  const firmware = readFirmware();
  return {
    firmware,
    update: getUpdate(),
    anchors: getAnchors()
      .map(({ address, main, version, built, hash }) => ({
        address,
        main,
        version: version ?? null,
        built: built ?? null,
        hash: hash ?? null,
        current: firmware && hash ? hash === firmware.hash : null,
      }))
      .sort((l, r) => l.address - r.address),
  };
};

const readRequest = async (request: Request): Promise<UpdateRequest> => {
  const body = (await request.json().catch(() => ({}))) as UpdateRequest;
  return {
    addresses: Array.isArray(body.addresses) ? body.addresses.map(Number) : undefined,
    force: body.force === true,
  };
};

Bun.serve({
  port: OTA_PORT,
  async fetch(request) {
    const { pathname } = new URL(request.url);

    if (request.method === "OPTIONS") return new Response(null, { status: 204, headers: CORS });

    if (request.method === "GET" && pathname === OTA_PATH) {
      const image = Bun.file(firmwarePath());
      if (!(await image.exists())) return json({ error: "no firmware built" }, 404);
      return new Response(image, { headers: { "Content-Type": "application/octet-stream" } });
    }

    if (request.method === "GET" && pathname === "/status") return json(status());

    if (request.method === "POST" && pathname === "/update") {
      const started = startUpdate(await readRequest(request));
      return json(started.ok ? status() : { error: started.error }, started.ok ? 200 : 409);
    }

    return json({ error: "not found" }, 404);
  },
});
