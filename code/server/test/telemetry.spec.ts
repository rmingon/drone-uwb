import { expect, test, describe, beforeEach } from "bun:test";
import { Anchor } from "../src/anchor";
import { reset as resetRanging } from "../src/ranging";
import { getTelemetry, reset, setTelemetry, TELEMETRY_MAX_AGE_MS } from "../src/telemetry";

const eui = "aabbccddeeff0001";

const measurement = (over: { altitude?: number; battery?: number } = {}) => ({
  address: 5,
  range: 3.42,
  raw_range: 3.51,
  rx_power: -82.3,
  fp_power: -85.1,
  los: true,
  ...over,
});

describe("drone telemetry", () => {
  beforeEach(() => {
    reset();
    resetRanging();
  });

  test("comes in with a distance, through whichever anchor measured it", () => {
    const main = new Anchor("anchor1", "10.0.0.1", 1, true);
    main.registerTag({ eui, address: 5 });
    main.setRange(measurement({ altitude: 0.42, battery: 7.61 }));

    expect(getTelemetry(eui)).toMatchObject({ altitude: 0.42, battery: 7.61 });
  });

  test("is absent for a drone that reports nothing", () => {
    const main = new Anchor("anchor1", "10.0.0.1", 1, true);
    main.registerTag({ eui, address: 5 });
    main.setRange(measurement());

    expect(getTelemetry(eui)).toBeNull();
  });

  test("keeps a field the drone could not measure as null", () => {
    setTelemetry(eui, { battery: 7.4 }, 0);
    expect(getTelemetry(eui, 1)).toEqual({ altitude: null, battery: 7.4, at: 0 });
  });

  test("goes stale", () => {
    setTelemetry(eui, { altitude: 1 }, 0);
    expect(getTelemetry(eui, TELEMETRY_MAX_AGE_MS - 1)).not.toBeNull();
    expect(getTelemetry(eui, TELEMETRY_MAX_AGE_MS)).toBeNull();
  });
});
