import { defineConfig } from "vitest/config";
import baseConfig from "./vite.config";

export default defineConfig({
  ...baseConfig,
  test: {
    ...baseConfig.test,
    include: ["src/**/*.sim.test.ts", "src/**/*.sim.test.tsx"],
    exclude: [],
  },
});
