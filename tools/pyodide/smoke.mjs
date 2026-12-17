// Load the converter's Pyodide wheel under Node, convert a trajectory log in
// Pyodide's virtual filesystem and copy the .rrd out.
//
//   node smoke.mjs WHEEL LOG OUT_RRD [MAP_OSM]
//
// Needs only the `pyodide` npm package of the wheel's Pyodide release
// (package.json: `npm install` here): the wheel is unpacked into
// site-packages by hand, so nothing is downloaded.
// PYODIDE_MODULE names another copy of pyodide.mjs to load instead; PARSER
// the converter's JSON parser (serde_json, the default, or simd_json). Prints
// one JSON line: the converter's stats, the sizes and the timings.
import fs from "node:fs";
import path from "node:path";

const [wheel, log, outRrd, mapOsm] = process.argv.slice(2);
if (!wheel || !log || !outRrd) {
  console.error("usage: node smoke.mjs WHEEL LOG OUT_RRD [MAP_OSM]");
  process.exit(2);
}

const { loadPyodide } = await import(process.env.PYODIDE_MODULE || "pyodide");
const t0 = performance.now();
const py = await loadPyodide();
const tBoot = performance.now();

py.FS.mkdirTree("/data/map");
// Under its own name: the recording id is the log's name.
const logIn = `/data/${path.basename(log)}`;
py.FS.writeFile(logIn, fs.readFileSync(log));
const result = log.replace(/\.trajectory\.jsonl$/, "_result.json");
if (fs.existsSync(result)) py.FS.writeFile(`/data/${path.basename(result)}`, fs.readFileSync(result));
const mapIn = mapOsm && `/data/map/${path.basename(mapOsm)}`;
if (mapOsm) py.FS.writeFile(mapIn, fs.readFileSync(mapOsm));
py.FS.writeFile("/tmp/w.whl", fs.readFileSync(wheel));
py.runPython(`
import sysconfig, zipfile
zipfile.ZipFile("/tmp/w.whl").extractall(sysconfig.get_path("purelib"))
`);
const tInstall = performance.now();

let stats;
try {
  const parser = process.env.PARSER || "serde_json";
  const kwargs = (mapOsm ? `map_path="${mapIn}"` : "no_map=True") + `, parser="${parser}"`;
  const t1 = performance.now();
  py.runPython(`import autoware_carla_scenario_rerun as m`);
  const tImport = performance.now();
  const json = py.runPython(`
import json, time
t = time.perf_counter()
s = m.convert("${logIn}", "/data/out.rrd", ${kwargs})
s = dict(s); s["py_convert_ms"] = round((time.perf_counter() - t) * 1000, 1)
json.dumps(s, default=str)
`);
  const tConvert = performance.now();
  stats = JSON.parse(json);
  stats.import_ms = Math.round(tImport - t1);
  stats.convert_ms = Math.round(tConvert - tImport);
} catch (error) {
  console.error(String(error.message || error));
  process.exit(1);
}
const rrd = py.FS.readFile("/data/out.rrd");
fs.writeFileSync(outRrd, rrd);
console.log(JSON.stringify({
  wheel: path.basename(wheel),
  wheel_bytes: fs.statSync(wheel).size,
  boot_ms: Math.round(tBoot - t0),
  install_ms: Math.round(tInstall - tBoot),
  rrd_bytes: rrd.length,
  ...stats,
}));
