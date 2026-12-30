import { describe, expect, it } from "vitest";
import type { GroundMessage, Vec3 } from "../contracts";
import { getMoonStateEci, vecNorm, vecNormalize, vecScale } from "../physics";
import { RadioLink, SPEED_OF_LIGHT_MPS } from "./radioLink";
import { TelemetryLink } from "./telemetryLink";

const message: GroundMessage = { kind: "NO_BURN", burn: "MCC2" };

/** A point on the line from Earth through the Moon, `beyondM` past its centre. */
function onMoonLine(tSec: number, beyondM: number): Vec3 {
  const moon = getMoonStateEci(tSec).positionEciM;
  return vecScale(vecNormalize(moon), vecNorm(moon) + beyondM);
}

describe("RadioLink", () => {
  it("delivers one light time after transmission, and only once", () => {
    const link = new RadioLink();
    const spacecraft: Vec3 = [3e8, 0, 0];
    const delay = 3e8 / SPEED_OF_LIGHT_MPS;
    link.transmit(message, 100);
    expect(link.receive(100, spacecraft)).toEqual([]);
    expect(link.receive(100 + delay - 1e-3, spacecraft)).toEqual([]);
    expect(link.receive(100 + delay + 1e-3, spacecraft)).toEqual([{ message, sentSec: 100 }]);
    expect(link.receive(200, spacecraft)).toEqual([]);
  });

  it("is silent behind the Moon and delivers when the spacecraft reappears", () => {
    const link = new RadioLink();
    const t = 270_000;
    link.transmit(message, t);
    expect(link.receive(t + 1_000, onMoonLine(t + 1_000, 2e6))).toEqual([]);
    expect(link.receive(t + 2_000, onMoonLine(t + 2_000, -2e6))).toHaveLength(1);
  });
});

describe("TelemetryLink", () => {
  it("is heard one light time late, and not from behind the Moon", () => {
    const link = new TelemetryLink<string>();
    const t = 270_000;
    const near = onMoonLine(t, -2e6);
    const delay = vecNorm(near) / SPEED_OF_LIGHT_MPS;
    expect(link.latest(t)).toBeNull();
    link.transmit("first", t, near);
    link.transmit("second", t + 1, near);
    link.transmit("hidden", t + 2, onMoonLine(t + 2, 2e6));
    expect(link.latest(t + delay - 1e-3)).toBeNull();
    expect(link.latest(t + delay + 1e-3)).toBe("first");
    expect(link.latest(t + 60)).toBe("second");
  });
});
