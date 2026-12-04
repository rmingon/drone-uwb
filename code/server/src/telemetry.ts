export const TELEMETRY_MAX_AGE_MS = 5000;

export interface Telemetry {
  altitude: number | null;
  battery: number | null;
  at: number;
}

const latest = new Map<string, Telemetry>();

export const setTelemetry = (
  eui: string,
  reading: { altitude?: number; battery?: number },
  now = Date.now(),
) => {
  if (reading.altitude === undefined && reading.battery === undefined) return;
  latest.set(eui, {
    altitude: reading.altitude ?? null,
    battery: reading.battery ?? null,
    at: now,
  });
};

export const getTelemetry = (eui: string, now = Date.now()) => {
  const telemetry = latest.get(eui);
  if (!telemetry || now - telemetry.at >= TELEMETRY_MAX_AGE_MS) return null;
  return telemetry;
};

export const reset = () => latest.clear();
