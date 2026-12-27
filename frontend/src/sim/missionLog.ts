/** Mission event log and flight path history. Observes the flight; never influences it. */

import type { GuidancePhase, MissionEvent, Vec3, VehicleState6Dof } from "../contracts";
import { vecDistance } from "../physics";
import type { readProgramState } from "./agcDownlink";

type ProgramState = ReturnType<typeof readProgramState>;

const MAX_HISTORY_POINTS = 400;
const MAX_MISSION_EVENTS = 80;

export class MissionLog {
  private missionTimeSec = 0;
  private eventSeq = 0;
  private events: MissionEvent[] = [];
  private trajectoryHistoryEnuM: Vec3[] = [];

  private prevPhase: GuidancePhase = "P63_BRAKING";
  private prevAlarmCode: number | null = null;
  private prevRestartCount = 0;
  private prevRadarDataGood = false;
  private prevLowFuel = false;
  private prevContactLight = false;
  private prevTouchdownStatus: VehicleState6Dof["touchdownStatus"] = "IN_FLIGHT";

  public reset(vehicle: VehicleState6Dof, phase: GuidancePhase): void {
    this.missionTimeSec = vehicle.missionTimeSec;
    this.eventSeq = 0;
    this.events = [];
    this.trajectoryHistoryEnuM = [vehicle.positionEnuM];
    this.prevPhase = phase;
    this.prevAlarmCode = null;
    this.prevRestartCount = 0;
    this.prevRadarDataGood = vehicle.radar.dataGood;
    this.prevLowFuel = vehicle.propellant.lowLevelLight;
    this.prevContactLight = vehicle.contactLight;
    this.prevTouchdownStatus = vehicle.touchdownStatus;
  }

  public getEvents(): MissionEvent[] {
    return [...this.events];
  }

  public getTrajectory(): Vec3[] {
    return [...this.trajectoryHistoryEnuM];
  }

  public add(
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void {
    this.eventSeq += 1;
    this.events.push({
      id: `evt-${this.eventSeq}`,
      missionTimeSec: this.missionTimeSec,
      kind,
      severity,
      title,
      detail,
    });
    if (this.events.length > MAX_MISSION_EVENTS) {
      this.events.shift();
    }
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
    const last = this.trajectoryHistoryEnuM[this.trajectoryHistoryEnuM.length - 1];
    const minSpacingM = vehicle.altitudeM < 500 ? 4 : vehicle.altitudeM < 3_000 ? 40 : 400;
    if (!last || vecDistance(last, vehicle.positionEnuM) >= minSpacingM) {
      this.trajectoryHistoryEnuM.push(vehicle.positionEnuM);
      if (this.trajectoryHistoryEnuM.length > MAX_HISTORY_POINTS) {
        // Uniform decimation keeping first and recent points
        const compacted: Vec3[] = [];
        for (let i = 0; i < this.trajectoryHistoryEnuM.length; i += 2) {
          compacted.push(this.trajectoryHistoryEnuM[i]);
        }
        compacted.push(vehicle.positionEnuM);
        this.trajectoryHistoryEnuM = compacted;
      }
    }
  }
}
