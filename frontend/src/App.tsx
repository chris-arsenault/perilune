import { AGC_MCT_HZ, MOON_RADIUS, TRANQUILITY_LAT_DEG, TRANQUILITY_LON_DEG } from "./contracts";

export function App() {
  return (
    <main className="perilune-shell">
      <section className="perilune-card" aria-label="Perilune Observatory Status">
        <p className="perilune-kicker">LM-5 EAGLE // BLOCK II AGC OBSERVATORY</p>
        <h1 className="perilune-title">Perilune</h1>
        <p className="perilune-subtitle">
          Opcode-level Block II Apollo Guidance Computer &amp; 6-DOF super-HD wireframe simulator of
          Apollo 11 Powered Descent to Statio Tranquillitatis.
        </p>
        <div className="perilune-telemetry-grid">
          <div className="perilune-telemetry-cell">
            <span className="perilune-telemetry-label">Landing Site</span>
            <span className="perilune-telemetry-value">
              {TRANQUILITY_LAT_DEG.toFixed(5)}°N {TRANQUILITY_LON_DEG.toFixed(5)}°E
            </span>
          </div>
          <div className="perilune-telemetry-cell">
            <span className="perilune-telemetry-label">Lunar Radius</span>
            <span className="perilune-telemetry-value">{(MOON_RADIUS / 1000).toFixed(1)} km</span>
          </div>
          <div className="perilune-telemetry-cell">
            <span className="perilune-telemetry-label">AGC MCT Clock</span>
            <span className="perilune-telemetry-value">{(AGC_MCT_HZ / 1000).toFixed(3)} kHz</span>
          </div>
        </div>
      </section>
    </main>
  );
}
