import react from "@vitejs/plugin-react";
import { voltaflora } from "voltaflora/vite";
import { defineConfig } from "vitest/config";

export default defineConfig({
  base: "./",
  plugins: [voltaflora(), react()],
  optimizeDeps: { include: ["volvelle", "volvelle/react"] },
  build: {
    outDir: "dist-web",
    assetsInlineLimit: 0,
    rollupOptions: {
      output: {
        manualChunks(id) {
          if (
            id.includes("node_modules/react") ||
            id.includes("node_modules/react-dom") ||
            id.includes("node_modules/scheduler")
          ) {
            return "vendor-react";
          }
          if (id.includes("node_modules/volvelle/")) return "learning-volvelle";
          if (id.includes("/src/renderer/") || id.includes("/src/vector-engine/")) {
            return "renderer-webgl";
          }
          if (id.includes("node_modules/voltaflora") || id.includes("/src/audio/")) {
            return "audio-voltaflora";
          }
          if (
            id.includes("/src/ui/popupContent") ||
            id.includes("/src/ui/ObservatoryPopup") ||
            id.includes("/src/ui/observatoryPopupContext")
          ) {
            return "ui-popups";
          }
          if (
            id.includes("/src/ui/AgcInspector") ||
            id.includes("/src/ui/GuidanceInspector") ||
            id.includes("/src/ui/VehicleInspector")
          ) {
            return "ui-inspectors";
          }
          return undefined;
        },
      },
    },
  },
  worker: {
    format: "es",
  },
  test: {
    environment: "node",
    include: ["src/**/*.test.ts", "src/**/*.test.tsx"],
    exclude: ["src/**/*.sim.test.ts", "src/**/*.sim.test.tsx"],
  },
});
