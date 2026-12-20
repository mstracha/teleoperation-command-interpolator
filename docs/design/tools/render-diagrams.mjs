import fs from "node:fs";
import path from "node:path";
import { spawnSync } from "node:child_process";
import { fileURLToPath } from "node:url";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const sourceDirectory = path.join(root, "diagrams", "src");
const outputDirectory = path.join(root, "diagrams", "rendered");
const configurationPath = path.join(root, "tools", "puppeteer-config.json");
const cliPath = path.join(
  root,
  "node_modules",
  "@mermaid-js",
  "mermaid-cli",
  "src",
  "cli.js"
);

const renderedWidths = new Map([
  ["01-system-class-diagram", 760],
  ["02-use-case-diagram", 760],
  ["03-command-ingress-sequence", 620],
  ["04-control-loop-sequence", 700],
  ["05-fault-shutdown-sequence", 620],
  ["06-buffer-class-details", 720],
  ["07-trajectory-class-details", 680],
  ["08-control-class-details", 600],
  ["09-harness-class-details", 680],
  ["10-state-machine", 480],
]);

function centerForMarkdown(svg, renderedWidth) {
  const match = svg.match(/viewBox="([^"]+)"/);
  if (!match) {
    throw new Error("Rendered SVG is missing its viewBox");
  }

  const [x, y, width, height] = match[1].split(/\s+/).map(Number);
  const canvasWidth = width * 1000 / renderedWidth;
  const canvasX = x - (canvasWidth - width) / 2;

  return svg
    .replace(/(<svg id="my-svg" )width="[^"]+"/, '$1width="100%"')
    .replace(/style="max-width: [^;]+;/, 'style="max-width: 100%;')
    .replace(match[0], `viewBox="${canvasX} ${y} ${canvasWidth} ${height}"`);
}

fs.mkdirSync(outputDirectory, { recursive: true });

const sources = fs.readdirSync(sourceDirectory)
  .filter((name) => name.endsWith(".mmd"))
  .sort();

for (const sourceName of sources) {
  const inputPath = path.join(sourceDirectory, sourceName);
  const stem = path.basename(sourceName, ".mmd");

  for (const extension of ["svg", "png"]) {
    const outputPath = path.join(outputDirectory, `${stem}.${extension}`);
    const result = spawnSync(process.execPath, [
      cliPath,
      "-p", configurationPath,
      "-i", inputPath,
      "-o", outputPath,
      "-b", "transparent",
      "-s", "2"
    ], { stdio: "inherit" });

    if (result.status !== 0) {
      throw new Error(`Mermaid rendering failed for ${sourceName} (${extension})`);
    }

    if (extension === "svg") {
      const width = renderedWidths.get(stem);
      if (width) {
        const svg = fs.readFileSync(outputPath, "utf8");
        fs.writeFileSync(outputPath, centerForMarkdown(svg, width));
      }
    }
  }
}

console.log(`Rendered ${sources.length} diagrams as SVG and PNG in ${outputDirectory}`);
