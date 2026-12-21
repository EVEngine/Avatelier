// Run with Node.js and @napi-rs/canvas. Inputs are Avatelier OBJ exports.
const { createCanvas } = require("@napi-rs/canvas"),
  fs = require("node:fs");
const [file, mode, out, zoom = "2"] = process.argv.slice(2);
const details = {
  thorax:
    /^(rib|cartilage|T\d|spinous|sternum|xiphoid|manubrium|thoracolumbar)/,
  pelvis: /^(ilium|iliac_crest|sacrum|ischium|pubis|inferior_ramus|acetabulum)/,
  scapula: /^(scapula|acromion|glenoid|coracoid|clavicle|humeral_head)/,
};
const detail = Object.hasOwn(details, mode);
const heat = mode === "fat",
  bone = mode === "bones" || detail;
if ((!detail && !["muscles", "bones", "fat"].includes(mode)) || !out)
  throw Error(
    "input.obj muscles|bones|fat|thorax|pelvis|scapula outputPrefix [scale]",
  );
const scale = +zoom,
  cv = createCanvas(1520 * scale, 850 * scale),
  c = cv.getContext("2d");
c.scale(scale, scale);
c.fillStyle = "#101b25";
c.fillRect(0, 0, 1520, 850);
function text(s, x, y, h, color = "#d3e1ed") {
  c.font = h + "px Arial";
  c.fillStyle = color;
  c.fillText(s, x, y);
}
const verts = [],
  indices = [],
  colors = [],
  values = [],
  names = [],
  parts = [],
  palette = new Map();
const rgb = (s) => s.match(/../g).map((v) => parseInt(v, 16));
const stops = [
  "283957",
  "3366a4",
  "20b8bf",
  "a4df87",
  "ffd054",
  "ff7346",
  "de365b",
].map(rgb);
function heatColor(x) {
  let f = Math.max(0, Math.min(x / 5, 6)),
    j = Math.min(5, Math.floor(f));
  return stops[j].map((a, i) => a + (stops[j + 1][i] - a) * (f - j));
}
const swatches =
  "ff745e 65cddd f9c64a 8dd98f bf91ee 39d1ae f698c9 75a2fc e59244 d0ec5d e65486 49a6cb af88fe 5fe9da efad96 c8ae62 81bb7c fe8758 a1c4fa db86bc e2e4a7 e88661 6ecf93 c7a3d9 d4a2ed 74d3ac f5e77e e77c93 84baef"
    .split(" ")
    .map(rgb);
const families = {
  rib1: "rib 1-12",
  cartilage1: "cartilage 1-10",
  T1: "T1-12",
  spinous1: "spinous 1-12",
};
let name,
  group,
  active = heat;
const lines = fs
  .readFileSync(file, "utf8")
  .replace(/^\uFEFF/, "")
  .split(/\r?\n/);
for (const row of lines) {
  let [type, ...args] = row.split(/\s+/);
  if (type === "#" && args[0] === "fat_mm") values.push(+args[1]);
  if (type === "o") name = args[0];
  if (type === "g") {
    group = args[0];
    active = detail
      ? group === "bones" &&
        details[mode].test(name) &&
        (mode !== "scapula" || name.endsWith(".L"))
      : group === mode;
    if (active) {
      let key = name.replace(/\.[LR]$/, "");
      if (bone)
        key = key.replace(
          /^(T|spinous|rib|cartilage)\d+$/,
          (_, prefix) => prefix + "1",
        );
      if (!names.includes(key)) names.push(key);
      let id = names.indexOf(key),
        color = [...swatches[id % swatches.length]];
      if (bone) {
        const tissue = {
          rib1: "e5cfaa",
          cartilage1: "5bc8c6",
          T1: "af9ddd",
          spinous1: "a584cc",
          sternum: "e88859",
          manubrium: "f59167",
          xiphoid: "f7b964",
          sacrum: "f28566",
          ilium: "63c8d0",
          iliac_crest: "ffd36d",
          ischium: "f3c16a",
          pubis: "a0db90",
          acetabulum: "b5a1ee",
          scapula: "f698a0",
          clavicle: "6ce6cb",
          scapular_spine: "6bb5eb",
          glenoid: "78c997",
          acromion: "f7be61",
          coracoid: "c387fa",
        };
        if (tissue[key]) color = rgb(tissue[key]);
      }
      if (name.endsWith(".R"))
        color = color.map((x, i) => Math.round(x * 0.69 + [48, 20, 72][i]));
      palette.set(name, color);
      parts.push(name);
    }
  }
  if (type === "v") {
    colors.push(heat ? heatColor(values[verts.length]) : palette.get(name));
    verts.push([...args.map(Number), 0, 0, 0]);
  }
  if (type === "f" && active) {
    let ids = args.map((x) => +x - 1);
    indices.push(...ids);
    let [a, b, d] = ids.map((i) => verts[i]);
    let u = b.map((x, j) => x - a[j]),
      v = d.map((x, j) => x - a[j]);
    for (let j = 0; j < 3; j++) {
      let k = (j + 1) % 3,
        l = (j + 2) % 3;
      for (let i of ids) verts[i][j + 3] += u[k] * v[l] - u[l] * v[k];
    }
  }
}
if (!indices.length || (heat && values.length !== verts.length))
  throw Error("Missing layer or per-vertex fat_mm input");
for (let p of verts) {
  let l = Math.hypot(...p.slice(3)) || 1;
  for (let i = 3; i < 6; i++) p[i] /= l;
}
function render(vp, angle, twist, cx, cy = 374, sz = 328, ox = 0, oy = 0.875) {
  let w = vp * 2 * scale,
    h = 615 * 2 * scale,
    can = createCanvas(w, h),
    ctx = can.getContext("2d"),
    data = ctx.createImageData(w, h),
    buf = data.data,
    Z = new Float32Array(w * h).fill(-99);
  let C = Math.cos(angle),
    S = Math.sin(angle);
  const ct = Math.cos(twist),
    st = Math.sin(twist);
  let ps = verts.map(([x, y, z, u, v, q]) => [
    (x * C + z * S - ox) * sz * 2 * scale + w / 2,
    h / 2 - ((y - oy) * ct - (z * C - x * S) * st) * sz * 2 * scale,
    (z * C - x * S) * ct + (y - oy) * st,
    u * C + q * S,
    v * ct - (q * C - u * S) * st,
    (q * C - u * S) * ct + v * st,
  ]);
  for (let i = 0; i < indices.length; i += 3) {
    let a = ps[indices[i]],
      b = ps[indices[i + 1]],
      d = ps[indices[i + 2]],
      X = b[0] - a[0],
      Y = b[1] - a[1],
      U = d[0] - a[0],
      V = d[1] - a[1],
      den = X * V - Y * U;
    if (den >= 0) continue;
    for (
      let y = Math.max(0, Math.ceil(Math.min(a[1], b[1], d[1])));
      y <= Math.min(h - 1, Math.max(a[1], b[1], d[1]));
      y++
    )
      for (
        let x = Math.max(0, Math.ceil(Math.min(a[0], b[0], d[0])));
        x <= Math.min(w - 1, Math.max(a[0], b[0], d[0]));
        x++
      ) {
        let f = ((x - a[0]) * V - (y - a[1]) * U) / den,
          g = ((y - a[1]) * X - (x - a[0]) * Y) / den,
          r = 1 - f - g;
        if (f < 0 || g < 0 || r < 0) continue;
        let ix = y * w + x,
          z = a[2] * r + b[2] * f + d[2] * g;
        if (z < Z[ix]) continue;
        Z[ix] = z;
        let u = a[3] * r + b[3] * f + d[3] * g,
          v = a[4] * r + b[4] * f + d[4] * g,
          q = a[5] * r + b[5] * f + d[5] * g;
        let l = Math.hypot(u, v, q);
        u /= l;
        v /= l;
        q /= l;
        let k =
            0.33 +
            0.55 * Math.max(0, -0.48 * u + 0.66 * v + 0.58 * q) +
            0.15 * q +
            0.17 * Math.pow(Math.max(0, -0.35 * u + 0.41 * v + 0.84 * q), 18),
          rim = 0.29 * Math.max(0, u * 0.84 + v * 0.36 - q * 0.27);
        let j = ix * 4,
          A = colors[indices[i]],
          B = colors[indices[i + 1]],
          D = colors[indices[i + 2]];
        for (let t = 0; t < 3; t++)
          buf[j + t] =
            (A[t] * r + B[t] * f + D[t] * g) *
            (heat ? 0.86 + 0.14 * k : 0.32 + 0.74 * k);
        buf[j + 3] = 255;
      }
  }
  ctx.putImageData(data, 0, 0);
  c.drawImage(can, cx - vp / 2, cy - 307.5, vp, 615);
}

text(
  "AVATELIER    /    " +
    (heat ? "FAT DISTRIBUTION" : bone ? "SKELETAL PROXIES" : "MUSCLE PROXIES"),
  42,
  51,
  24,
  "#8ee2d3",
);
text(
  "BIND POSE     /     " +
    (heat ? "PRE-FIT OFFSET" : parts.length + " OBJECTS"),
  1190,
  50,
  15,
  "#92a9bc",
);
if (detail) {
  let lo = Infinity,
    hi = -Infinity,
    radius = 0;
  for (const index of indices) {
    const [x, y, z] = verts[index];
    lo = Math.min(lo, y);
    hi = Math.max(hi, y);
    radius = Math.max(radius, Math.hypot(x, z));
  }
  const zoom = Math.min(540 / (hi - lo), 228 / radius);
  const pelvis = mode === "pelvis",
    scapula = mode === "scapula";
  for (let [i, a] of [
    0,
    scapula ? 2.3 : pelvis ? 0 : Math.PI / 2,
    Math.PI,
  ].entries()) {
    let cx = 255 + 505 * i;
    let left = Infinity,
      right = -Infinity;
    for (let j of indices) {
      let x = verts[j][0] * Math.cos(a) + verts[j][2] * Math.sin(a);
      left = Math.min(left, x);
      right = Math.max(right, x);
    }
    render(
      502,
      a,
      i === 1 && pelvis ? 1.15 : 0,
      cx,
      428,
      scapula ? Math.min(515 / (hi - lo), 435 / (right - left)) : zoom,
      (left + right) / 2,
      (lo + hi) / 2,
    );
    text(
      ["FRONT", pelvis ? "INLET" : scapula ? "OBLIQUE" : "PROFILE", "BACK"][i],
      cx - 33,
      770,
      16,
    );
  }
  text(scapula ? "LEFT SCAPULA + SHOULDER" : mode.toUpperCase(), 42, 95, 20);
} else
  for (let [i, a] of [0, Math.PI / 2, Math.PI].entries()) {
    const cx = [208, 579, 950][i];
    render(410, a, 0, cx, 438, 339, 0, 0.875);
    text(["FRONT", "PROFILE", "BACK"][i], cx - 25, 786, 15);
  }
if (heat) {
  text("Layer gain  /  mm", 1184, 169, 21);
  for (let j = 0; j <= 300; j++) {
    c.fillStyle = "rgb(" + heatColor(j / 10).join(",") + ")";
    c.fillRect(1184, 550 - j, 48, 2);
    if (j % 50 === 0)
      text(j === 300 ? "30+" : String(j / 10), 1250, 555 - j, 16);
  }
  text("Peak   " + Math.max(...values).toFixed(1) + " mm", 1184, 619, 19);
  text("Before clearance and girth fitting", 1184, 662, 15, "#92a9bc");
} else if (!detail) {
  text("ID        L       R       OBJECT", 1170, 102, 14, "#92a9bc");
  names.forEach((key, i) => {
    let y = 128 + i * Math.min(28, 680 / names.length);
    text(String(i + 1).padStart(2, "0"), 1170, y, 14, "#92a9bc");
    for (let [j, s] of [".L", ".R"].entries()) {
      let color = palette.get(key + s) || palette.get(key);
      c.fillStyle = "rgb(" + color.join(",") + ")";
      c.fillRect(1212 + 34 * j, y - 14, 25, 15);
    }
    text(families[key] || key, 1293, y, 16);
  });
}
text(
  "Procedural model    /    " +
    (heat
      ? "Artist controls, not measured tissue"
      : "L and R refer to character sides    /    Unpaired objects use a single color"),
  42,
  827,
  14,
  "#92a9bc",
);
fs.writeFileSync(out + ".png", cv.toBuffer("image/png"));
let mapped = new Map(),
  obj = [];
for (let i = 0; i < verts.length; i++)
  if (colors[i]) {
    mapped.set(i, mapped.size + 1);
    obj.push(
      "v " +
        verts[i].slice(0, 3).join(" ") +
        " " +
        colors[i].map((x) => (x / 255).toFixed(5)).join(" "),
    );
  }
let current;
for (let i = 0; i < indices.length; i += 3) {
  let id = colors[indices[i]];
  if (!heat && id !== current) {
    current = id;
    obj.push("o " + parts.find((k) => palette.get(k) === id));
  }
  obj.push(
    "f " +
      indices
        .slice(i, i + 3)
        .map((k) => mapped.get(k))
        .join(" "),
  );
}
fs.writeFileSync(out + ".obj", obj.join("\n") + "\n");
if (!heat) {
  let models = parts.map((key) => {
    let points = [],
      faces = [],
      index = new Map();
    for (let i = 0; i < verts.length; i++)
      if (colors[i] === palette.get(key)) {
        index.set(i, points.length);
        points.push(verts[i].map((x) => +x.toFixed(6)));
      }
    for (let id of indices) if (index.has(id)) faces.push(index.get(id));
    return [key, palette.get(key), points, faces];
  });
  fs.writeFileSync(out + ".json", JSON.stringify(models));
}
if (mode === "bones" && process.argv[6]) {
  const muscles = JSON.parse(fs.readFileSync(process.argv[6], "utf8"));
  const bones = JSON.parse(fs.readFileSync(out + ".json", "utf8"));
  const html = fs.readFileSync(
    require("node:path").join(__dirname, "viewer.html"),
    "utf8",
  );
  fs.writeFileSync(
    out + ".html",
    html.replace("DATA", () =>
      JSON.stringify([muscles, bones]).replaceAll("<", "\\u003c"),
    ),
  );
}
