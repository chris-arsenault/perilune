/** Mission event log and flight path history. Observes the flight; never influences it. */

import type { GuidancePhase, MissionEvent, Vec3, VehicleState6Dof } from "../contracts";
import { getAltitudeAboveDatum } from "../physics";
import type { readProgramState } from "./agcDownlink";
import { FlightRecorder } from "./flightRecorder";

type ProgramState = ReturnType<typeof readProgramState>;

export class MissionLog {
  private readonly recorder = new FlightRecorder({
    idPrefix: "evt",
    maxEvents: 80,
    maxHistoryPoints: 400,
    minSpacingFn: (posEnuM) => {
      const alt = getAltitudeAboveDatum(posEnuM);
      return alt < 500 ? 4 : alt < 3_000 ? 40 : 400;
    },
  });

  private missionTimeSec = 0;
  private prevPhase: GuidancePhase = "P63_BRAKING";
  private prevAlarmCode: number | null = null;
  private prevRestartCount = 0;
  private prevRadarDataGood = false;
  private prevLowFuel = false;
  private prevContactLight = false;
  private prevTouchdownStatus: VehicleState6Dof["touchdownStatus"] = "IN_FLIGHT";

  public reset(vehicle: VehicleState6Dof, phase: GuidancePhase): void {
    this.missionTimeSec = vehicle.missionTimeSec;
    this.recorder.reset(vehicle.positionEnuM);
    this.prevPhase = phase;
    this.prevAlarmCode = null;
    this.prevRestartCount = 0;
    this.prevRadarDataGood = vehicle.radar.dataGood;
    this.prevLowFuel = vehicle.propellant.lowLevelLight;
    this.prevContactLight = vehicle.contactLight;
    this.prevTouchdownStatus = vehicle.touchdownStatus;
  }

  public getEvents(): MissionEvent[] {
    return this.recorder.getEvents();
  }

  public getTrajectory(): Vec3[] {
    return this.recorder.getTrajectoryHistory();
  }

  public add(
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void {
    this.recorder.addEvent(this.missionTimeSec, kind, severity, title, detail);
  }

  /** Log whatever changed since the last call. */
  public observe(program: ProgramState, v: VehicleState6Dof): void {
    this.missionTimeSec = v.missionTimeSec;
    const { alarmCode, restartCount, phase, progId } = program;

    if (
      alarmCode !== null &&
      (alarmCode !== this.prevAlarmCode || restartCount > this.prevRestartCount)
    ) {
      this.add(
        "ALARM",
        "critical",
        `PROGRAM ALARM ${alarmCode.toString(8).padStart(4, "0")}`,
        alarmCode === 0o1202
          ? "Executive Overflow (No Core Sets) — BAILOUT restart preserved state vector."
          : "Executive Overflow (No VAC Areas) — BAILOUT restart preserved state vector."
      );
    }
    this.prevAlarmCode = alarmCode;
    this.prevRestartCount = restartCount;

    if (phase !== this.prevPhase) {
      this.add(
        "PHASE",
        phase === "P68_LANDED" ? "success" : "info",
        `Guidance Phase: ${phase}`,
        `LUMINARY-099 transitioned from ${this.prevPhase} to ${phase} (P${progId}).`
      );
      this.prevPhase = phase;
    }

    if (v.radar.dataGood && !this.prevRadarDataGood) {
      this.add(
        "RADAR",
        "success",
        "Landing Radar Lock",
        `4-beam LR converged at alt ${Math.round(v.altitudeM)} m (Pos ${v.radar.antennaPosition}).`
      );
    }
    this.prevRadarDataGood = v.radar.dataGood;

    if (v.propellant.lowLevelLight && !this.prevLowFuel) {
      this.add(
        "PROP",
        "warn",
        "Propellant Quantity Low",
        `${Math.round(v.propellant.dpsPropellantTotalKg)} kg DPS propellant (~${Math.round(v.propellant.hoverSecondsRemaining)} s hover).`
      );
    }
    this.prevLowFuel = v.propellant.lowLevelLight;

    if (v.contactLight && !this.prevContactLight) {
      this.add(
        "CONTACT",
        "success",
        "CONTACT LIGHT",
        `Lunar surface probe contact at alt ${v.altitudeM.toFixed(2)} m; AGC cutting DPS.`
      );
    }
    this.prevContactLight = v.contactLight;

    if (v.touchdownStatus !== this.prevTouchdownStatus) {
      if (v.touchdownStatus === "LANDED_NOMINAL") {
        this.add(
          "CONTACT",
          "success",
          "EAGLE HAS LANDED (NOMINAL)",
          `Touchdown: Vz=${(v.touchdownVerticalSpeedMps ?? 0).toFixed(2)} m/s, Vh=${(v.touchdownHorizontalSpeedMps ?? 0).toFixed(2)} m/s, Tilt=${(v.touchdownTiltDeg ?? 0).toFixed(1)} deg.`
        );
      } else if (v.touchdownStatus === "LANDED_HARD") {
        this.add(
          "CONTACT",
          "warn",
          "LANDED HARD",
          `Hard touchdown: Vz=${(v.touchdownVerticalSpeedMps ?? 0).toFixed(2)} m/s, Tilt=${(v.touchdownTiltDeg ?? 0).toFixed(1)} deg.`
        );
      } else if (v.touchdownStatus === "CRASHED") {
        this.add(
          "CONTACT",
          "critical",
          "LOSS OF VEHICLE",
          `Excessive impact velocity or tip-over during touchdown.`
        );
      }
      this.prevTouchdownStatus = v.touchdownStatus;
    }
  }

  public recordPosition(vehicle: VehicleState6Dof): void {
    this.recorder.recordPosition(vehicle.positionEnuM);
  }
}
