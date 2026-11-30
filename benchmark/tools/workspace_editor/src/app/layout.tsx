import type { Metadata } from "next";
import "./globals.css";

export const metadata: Metadata = {
  title: "SwarmAgent Editor",
  description: "Visual workspace, robot, and task authoring for SwarmAgent",
};

export default function RootLayout({ children }: Readonly<{ children: React.ReactNode }>) {
  return (
    <html lang="en">
      <body>{children}</body>
    </html>
  );
}
