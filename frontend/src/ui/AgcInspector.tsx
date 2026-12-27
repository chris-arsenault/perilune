import { useEffect, useRef, useState } from "react";
import { AgcChannelIds, type AgcSnapshot, type AgcWord } from "../contracts";
import { decodeAgc16, formatOctal, safeFinite } from "./format";
import { useExplain } from "./observatoryPopupContext";
import {
  buildAgcChannelPopup,
  buildAgcCounterPopup,
  buildAgcExecPopup,
  buildAgcFlagPopup,
  buildAgcRegisterPopup,
  buildAgcTracePopup,
  buildErasableWordPopup,
} from "./popupContentInspectors";

export interface AgcInspectorProps {
  agc: AgcSnapshot | null;
  agcCyclesPerStep: number;
}

interface ChannelSpec {
  id: number;
  tag: string;
  label: string;
  accent: "cyan" | "amber" | "emerald" | "violet";
}

const OSCILLOSCOPE_CHANNELS: readonly ChannelSpec[] = [
  { id: AgcChannelIds.CHAN_PYJETS, tag: "CH05", label: "PYJETS", accent: "amber" },
  { id: AgcChannelIds.CHAN_ROLLJETS, tag: "CH06", label: "ROLLJETS", accent: "amber" },
  { id: AgcChannelIds.CHAN_DSKY_OUT, tag: "CH10", label: "DSKY", accent: "emerald" },
  { id: AgcChannelIds.CHAN_DSALMOUT, tag: "CH11", label: "DSALMOUT", accent: "emerald" },
  { id: AgcChannelIds.CHAN_GIMBAL_CMD, tag: "CH12", label: "GIMBAL", accent: "violet" },
  { id: AgcChannelIds.CHAN_RADAR_CTRL, tag: "CH13", label: "RADAR", accent: "cyan" },
  { id: AgcChannelIds.CHAN_DPS_THROTTLE, tag: "CH14", label: "THROTTLE", accent: "amber" },
  { id: AgcChannelIds.CHAN_MODE_FLAGS, tag: "CH30", label: "MODE", accent: "cyan" },
  { id: AgcChannelIds.CHAN_HAND_CTRL, tag: "CH31", label: "HAND", accent: "violet" },
  { id: AgcChannelIds.CHAN_PROCEED, tag: "CH32", label: "PRO", accent: "cyan" },
  { id: AgcChannelIds.CHAN_RADAR_DATA, tag: "CH33", label: "RDR DATA", accent: "cyan" },
];

const BIT_POSITIONS: readonly number[] = [14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0];

function routineTone(routine: string): string {
  const upper = routine.toUpperCase();
  if (upper.includes("DAP") || upper.includes("T5") || upper.includes("T6")) {
    return "violet";
  }
  if (upper.includes("KLUMPP") || upper.includes("SERVICER") || upper.includes("P6")) {
    return "cyan";
  }
  if (upper.includes("DSKY") || upper.includes("PINBALL")) {
    return "emerald";
  }
  if (upper.includes("BAIL") || upper.includes("ALARM") || upper.includes("ERR")) {
    return "crimson";
  }
  return "amber";
}

const MAX_VISIBLE_TRACE_ROWS = 48;

interface ErasableDiffState {
  sample: readonly AgcWord[] | undefined;
  changed: ReadonlySet<number>;
}

export function AgcInspector({ agc, agcCyclesPerStep }: AgcInspectorProps) {
  const [autoScroll, setAutoScroll] = useState(true);
  const traceScrollRef = useRef<HTMLDivElement | null>(null);
  const explain = useExplain();
  const [diffState, setDiffState] = useState<ErasableDiffState>({
    sample: undefined,
    changed: new Set<number>(),
  });

  const erasableSample = agc?.erasableSample;
  if (erasableSample !== diffState.sample) {
    const prev = diffState.sample;
    const nextChanged = new Set<number>();
    if (prev && erasableSample) {
      const len = Math.min(prev.length, erasableSample.length);
      for (let i = 0; i < len; i++) {
        if (prev[i] !== erasableSample[i]) {
          nextChanged.add(i);
        }
      }
    }
    setDiffState({ sample: erasableSample, changed: nextChanged });
  }
  const changedIndices = diffState.changed;

  const traceLen = agc?.trace.length ?? 0;
  const lastTraceCycle = agc && traceLen > 0 ? agc.trace[traceLen - 1].cycle : 0;

  useEffect(() => {
    if (autoScroll && traceScrollRef.current) {
      traceScrollRef.current.scrollTop = traceScrollRef.current.scrollHeight;
    }
  }, [autoScroll, traceLen, lastTraceCycle]);

  if (!agc) {
    return (
      <div className="obs-empty-state">
        <span>AWAITING BLOCK II AGC TELEMETRY...</span>
      </div>
    );
  }

  const { registers, counters, channels, trace, waitlist } = agc;
  const visibleTrace =
    trace.length > MAX_VISIBLE_TRACE_ROWS
      ? trace.slice(trace.length - MAX_VISIBLE_TRACE_ROWS)
      : trace;
  const aInfo = decodeAgc16(registers.a);
  const qInfo = decodeAgc16(registers.q);
  const execLoadPct = Math.max(0, safeFinite(agc.execLoadPct, 0));
  const execBarTone = execLoadPct >= 85 ? "crimson" : execLoadPct >= 65 ? "amber" : "emerald";

  const regCells = [
    {
      name: "A",
      octal: formatOctal(registers.a, 6),
      highlight: aInfo.overflow !== 0 ? "amber" : undefined,
    },
    {
      name: "L",
      octal: formatOctal(registers.l, 5),
    },
    {
      name: "Q",
      octal: formatOctal(registers.q, 6),
      highlight: qInfo.overflow !== 0 ? "amber" : undefined,
    },
    {
      name: "Z",
      octal: formatOctal(registers.z, 4),
      highlight: "cyan",
    },
    {
      name: "EB",
      octal: formatOctal(registers.eb, 5),
    },
    {
      name: "FB",
      octal: formatOctal(registers.fb, 5),
    },
    {
      name: "BB",
      octal: formatOctal(registers.bb, 5),
    },
    {
      name: "SBNK",
      octal: formatOctal(registers.superbank, 5),
    },
    {
      name: "CYC",
      octal: String(registers.cycles),
    },
    {
      name: "MCT/S",
      octal: String(agcCyclesPerStep),
    },
  ];

  const hwCounters = [
    { name: "TIME1", val: counters.time1 },
    { name: "TIME2", val: counters.time2 },
    { name: "TIME3", val: counters.time3 },
    { name: "TIME4", val: counters.time4 },
    { name: "TIME5", val: counters.time5 },
    { name: "TIME6", val: counters.time6 },
    { name: "CDUX", val: counters.cdux },
    { name: "CDUY", val: counters.cduy },
    { name: "CDUZ", val: counters.cduz },
    { name: "PIPAX", val: counters.pipax },
    { name: "PIPAY", val: counters.pipay },
    { name: "PIPAZ", val: counters.pipaz },
    { name: "RNRAD", val: counters.radarRng },
    { name: "RNVEL", val: counters.radarVel },
  ];

  return (
    <div className="obs-inspector-stack" data-testid="agc-inspector">
      {/* CPU Registers & Flags */}
      <section className="obs-subpanel" aria-label="AGC CPU Register File">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">CPU REGISTERS</span>
          <div className="obs-flag-strip">
            <span
              className={`obs-flag ${registers.extr ? "is-on obs-flag--cyan" : ""}`}
              {...explain("flag-extr", () => buildAgcFlagPopup("EXTEND", registers.extr), "left")}
            >
              EXTEND
            </span>
            <span
              className={`obs-flag ${registers.inhint ? "is-on obs-flag--amber" : ""}`}
              {...explain(
                "flag-inhint",
                () => buildAgcFlagPopup("INHINT", registers.inhint),
                "left"
              )}
            >
              INHINT
            </span>
            <span
              className={`obs-flag ${registers.inrupt ? "is-on obs-flag--violet" : ""}`}
              {...explain(
                "flag-inrupt",
                () => buildAgcFlagPopup("INRUPT", registers.inrupt),
                "left"
              )}
            >
              INRUPT
            </span>
          </div>
        </header>

        <div className="obs-reg-grid" data-testid="agc-registers">
          {regCells.map((cell) => (
            <div
              key={cell.name}
              className={`obs-reg-cell ${cell.highlight ? `obs-reg-cell--${cell.highlight}` : ""}`}
              data-testid={`agc-reg-${cell.name}`}
              {...explain(
                `reg-${cell.name}`,
                () => buildAgcRegisterPopup(cell.name, agc, agcCyclesPerStep),
                "left"
              )}
            >
              <span className="obs-reg-name">{cell.name}</span>
              <span className="obs-reg-val">{cell.octal}</span>
            </div>
          ))}
        </div>
      </section>

      {/* Executive Health & WAITLIST */}
      <section className="obs-subpanel" aria-label="Luminary Executive Health and WAITLIST">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">EXECUTIVE &amp; WAITLIST</span>
          <span className={`obs-badge obs-badge--${routineTone(agc.currentRoutine)}`}>
            {agc.currentRoutine}
          </span>
        </header>

        <div
          className="obs-exec-bar-row"
          {...explain("exec-load", () => buildAgcExecPopup("LOAD", agc), "left")}
        >
          <span className="obs-micro-label">EXEC LOAD</span>
          <div className="obs-meter">
            <div
              className={`obs-meter-fill obs-meter-fill--${execBarTone}`}
              style={{ width: `${Math.min(100, execLoadPct).toFixed(1)}%` }}
            />
          </div>
          <span className={`obs-mono-val obs-txt-${execBarTone}`}>{execLoadPct.toFixed(0)}%</span>
        </div>

        <div className="obs-exec-stats">
          <div
            className="obs-stat-mini"
            {...explain("exec-coresets", () => buildAgcExecPopup("CORESETS", agc), "left")}
          >
            <span>CORE SETS</span>
            <strong>
              {agc.coreSetsUsed}/{agc.coreSetsMax}
            </strong>
          </div>
          <div
            className="obs-stat-mini"
            {...explain("exec-vacs", () => buildAgcExecPopup("VACS", agc), "left")}
          >
            <span>VACS</span>
            <strong>
              {agc.vacUsed}/{agc.vacMax}
            </strong>
          </div>
          <div
            className="obs-stat-mini"
            {...explain("exec-restarts", () => buildAgcExecPopup("RESTARTS", agc), "left")}
          >
            <span>RESTARTS</span>
            <strong className={agc.restartCount > 0 ? "obs-txt-amber" : undefined}>
              {agc.restartCount}
            </strong>
          </div>
          <div
            className="obs-stat-mini"
            {...explain("exec-alarm", () => buildAgcExecPopup("LAST_ALARM", agc), "left")}
          >
            <span>LAST ALARM</span>
            <strong className={agc.lastAlarmCode !== null ? "obs-txt-crimson" : undefined}>
              {agc.lastAlarmCode !== null ? formatOctal(agc.lastAlarmCode, 4) : "NONE"}
            </strong>
          </div>
        </div>

        <div
          className="obs-table-wrap obs-table-wrap--short"
          data-testid="agc-waitlist-wrap"
          {...explain("exec-waitlist", () => buildAgcExecPopup("WAITLIST", agc), "left")}
        >
          <table className="obs-table obs-table--waitlist" aria-label="WAITLIST Queue">
            <colgroup>
              <col style={{ width: "46%" }} />
              <col style={{ width: "22%" }} />
              <col style={{ width: "18%" }} />
              <col style={{ width: "14%" }} />
            </colgroup>
            <thead>
              <tr>
                <th>ROUTINE</th>
                <th>ADDR</th>
                <th className="obs-th-num">TICKS</th>
                <th className="obs-th-num">PRI</th>
              </tr>
            </thead>
            <tbody>
              {waitlist.length === 0 ? (
                <tr>
                  <td colSpan={4} className="obs-table-empty">
                    WAITLIST IDLE
                  </td>
                </tr>
              ) : (
                waitlist.map((entry) => (
                  <tr
                    key={entry.id}
                    data-testid="agc-waitlist-row"
                    className={entry.active ? "is-highlight" : ""}
                  >
                    <td title={entry.routine}>
                      <span className={`obs-dot ${entry.active ? "obs-dot--emerald" : ""}`} />
                      {entry.routine}
                    </td>
                    <td>{formatOctal(entry.address, 5)}</td>
                    <td className="obs-td-num">{entry.ticksRemaining}</td>
                    <td className="obs-td-num">P{entry.priority}</td>
                  </tr>
                ))
              )}
            </tbody>
          </table>
        </div>
      </section>

      {/* Source-Mapped Live Opcode Trace */}
      <section className="obs-subpanel" aria-label="Source-Mapped Opcode Trace">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">SOURCE-MAPPED OPCODE TRACE</span>
          <button
            type="button"
            className={`obs-btn obs-btn--xxs ${autoScroll ? "is-active" : ""}`}
            onClick={() => setAutoScroll((prev) => !prev)}
            aria-pressed={autoScroll}
            {...explain(
              "trace-follow",
              () => buildAgcTracePopup("FOLLOW", agc, autoScroll),
              "left"
            )}
          >
            FOLLOW
          </button>
        </header>

        <div
          className={`obs-src-comment ${agc.currentLocation ? "" : "is-empty"}`}
          data-testid="agc-current-comment"
          {...explain(
            "trace-comment",
            () => buildAgcTracePopup("COMMENT", agc, autoScroll),
            "left"
          )}
        >
          {agc.currentLocation ? (
            <>
              <span className="obs-src-loc">
                {formatOctal(agc.currentLocation.bank, 2)}:
                {formatOctal(agc.currentLocation.offset, 4)}
                {agc.currentLocation.label ? ` ${agc.currentLocation.label}` : ""}
              </span>
              <span className="obs-src-text">; {agc.currentLocation.comment}</span>
            </>
          ) : (
            <span className="obs-src-placeholder">—</span>
          )}
        </div>

        <div className="obs-trace-scroll" ref={traceScrollRef} data-testid="agc-trace-table">
          <table className="obs-table obs-table--trace">
            <colgroup>
              <col style={{ width: "11%" }} />
              <col style={{ width: "11%" }} />
              <col style={{ width: "17%" }} />
              <col style={{ width: "11%" }} />
              <col style={{ width: "14%" }} />
              <col style={{ width: "15%" }} />
              <col style={{ width: "21%" }} />
            </colgroup>
            <thead>
              <tr>
                <th>CYC</th>
                <th>ADDR</th>
                <th>RTN</th>
                <th>WORD</th>
                <th>OP</th>
                <th>OPERAND</th>
                <th>A / L</th>
              </tr>
            </thead>
            <tbody>
              {visibleTrace.length === 0 ? (
                <tr>
                  <td colSpan={7} className="obs-table-empty">
                    NO TRACE SAMPLES YET
                  </td>
                </tr>
              ) : (
                visibleTrace.map((entry, idx) => (
                  <tr
                    key={`${entry.cycle}-${entry.address}-${idx}`}
                    data-testid="agc-trace-row"
                    className={idx === visibleTrace.length - 1 ? "is-latest" : ""}
                  >
                    <td className="obs-txt-muted">{entry.cycle % 100000}</td>
                    <td className="obs-txt-cyan">{formatOctal(entry.address, 5)}</td>
                    <td>
                      <span className={`obs-rtn-pill obs-rtn-pill--${routineTone(entry.routine)}`}>
                        {entry.routine.slice(0, 8)}
                      </span>
                    </td>
                    <td>{formatOctal(entry.word, 5)}</td>
                    <td>
                      {entry.extended && <span className="obs-ext-tag">E</span>}
                      <strong>{entry.mnemonic}</strong>
                    </td>
                    <td className="obs-txt-dim" title={entry.operand}>
                      {entry.operand}
                    </td>
                    <td className="obs-txt-muted">
                      {formatOctal(entry.aAfter, 6)}/{formatOctal(entry.lAfter, 5)}
                    </td>
                  </tr>
                ))
              )}
            </tbody>
          </table>
        </div>
      </section>

      {/* I/O Channel Bit Oscilloscope */}
      <section className="obs-subpanel" aria-label="I/O Channel Bit Oscilloscope">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">I/O CHANNEL OSCILLOSCOPE</span>
          <span className="obs-micro-tag">15-BIT LEDS</span>
        </header>

        <div className="obs-chan-list" data-testid="agc-channels">
          {OSCILLOSCOPE_CHANNELS.map((ch) => {
            const val = channels.values[ch.id] ?? 0;
            return (
              <div
                key={ch.id}
                className="obs-chan-row"
                data-testid={`agc-chan-${ch.tag}`}
                {...explain(
                  `chan-${ch.tag}`,
                  () => buildAgcChannelPopup(ch.id, ch.tag, ch.label, val),
                  "left"
                )}
              >
                <span className="obs-chan-id">{ch.tag}</span>
                <span className="obs-chan-label">{ch.label}</span>
                <div className="obs-bit-strip" aria-label={`${ch.tag} bits`}>
                  {BIT_POSITIONS.map((bit) => {
                    const isHigh = ((val >> bit) & 1) === 1;
                    return (
                      <span
                        key={bit}
                        className={`obs-bit ${isHigh ? `is-high obs-bit--${ch.accent}` : ""}`}
                        data-bit={bit + 1}
                        data-high={isHigh ? "true" : "false"}
                      />
                    );
                  })}
                </div>
                <span className="obs-chan-oct">{formatOctal(val, 5)}</span>
              </div>
            );
          })}
        </div>

        <div
          className="obs-chan-writes"
          aria-label="Recent Channel Writes"
          data-testid="agc-chan-writes"
        >
          {channels.recentWrites.length === 0 ? (
            <div className="obs-chan-writes-empty">NO RECENT CHANNEL WRITES</div>
          ) : (
            channels.recentWrites.slice(-4).map((w, idx) => (
              <div key={`${w.cycle}-${w.channel}-${idx}`} className="obs-chan-write-line">
                <span className="obs-txt-muted">@{w.cycle % 100000}</span>
                <span className="obs-txt-cyan">CH{formatOctal(w.channel, 2)}</span>
                <span>
                  {formatOctal(w.prevValue, 5)} → <strong>{formatOctal(w.value, 5)}</strong>
                </span>
              </div>
            ))
          )}
        </div>
      </section>

      {/* Hardware Counters & Erasable Core Matrix */}
      <section className="obs-subpanel" aria-label="Hardware Counters and Erasable Core Memory">
        <header className="obs-subpanel-header">
          <span className="obs-subhead">COUNTERS &amp; ERASABLE CORE</span>
          <span className="obs-micro-tag">{agc.erasableSample.length} WDS</span>
        </header>

        <div className="obs-counter-grid">
          {hwCounters.map((c) => (
            <div
              key={c.name}
              className="obs-counter-cell"
              {...explain(`cnt-${c.name}`, () => buildAgcCounterPopup(c.name, c.val), "left")}
            >
              <span>{c.name}</span>
              <strong>{formatOctal(c.val, 5)}</strong>
            </div>
          ))}
        </div>

        {agc.erasableSample.length > 0 && (
          <div className="obs-erasable-grid" data-testid="agc-erasable-matrix">
            {agc.erasableSample.slice(0, 48).map((word, idx) => {
              const changed = changedIndices.has(idx);
              return (
                <span
                  key={idx}
                  className={`obs-core-word ${changed ? "is-changed" : ""}`}
                  {...explain(
                    `core-${idx}`,
                    () => buildErasableWordPopup(idx, word, changed),
                    "left"
                  )}
                >
                  {formatOctal(word, 5)}
                </span>
              );
            })}
          </div>
        )}
      </section>
    </div>
  );
}
