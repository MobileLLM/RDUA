import type { NextConfig } from "next";

const nextConfig: NextConfig = {
  output: "standalone",
  // TypeScript is checked by `npm run typecheck`. Next's child-process output
  // capture is not compatible with the repository host's Node 26 runtime.
  typescript: { ignoreBuildErrors: true },
  experimental: {
    cpus: 1,
    webpackBuildWorker: false,
  },
};

export default nextConfig;
