// Shows the robot's last run: the maze as the robot found it, with the route
// it drove drawn on top. Kept apart from app.js, which it only reads from.
//
// Expects the planner to write RUN_FILE into the data folder, shaped like:
//   { "map": [[0, 1, 2, 3, ...], ...], "path": [[x, y], [x, y], ...] }
// map uses 0 free, 1 wall, 2 mapped as a wall but found free, 3 mapped as free
// but found blocked. path is every square the robot was on, in order, with
// [x, y] counted from the top-left like map.json. "start" and "targets" are
// optional and use the same shape as map.json. "error" is set when the run
// stopped early; a file with only "error" means the run never started.
(() => {
  const RUN_FILE = "run.json";
  const UNIT = 40; // SVG units per square
  const LANE = 5; // sideways shift, so driving out and back shows as two lines
  const SVG = "http://www.w3.org/2000/svg";
  const KINDS = ["open", "wall", "freed", "blocked"];

  const panel = document.getElementById("run");
  const picture = document.getElementById("run-map");
  const summary = document.getElementById("run-summary");
  let shownFolder = null;
  let shownVersion = -1;

  function make(name, attributes, text) {
    const node = document.createElementNS(SVG, name);
    for (const key in attributes) node.setAttribute(key, attributes[key]);
    if (text !== undefined) node.textContent = text;
    return node;
  }

  const isCell = value => Array.isArray(value) && value.length === 2 && value.every(Number.isInteger);
  const plural = (count, word) => count + " " + word + (count === 1 ? "" : "s");

  function square(x, y, kind, label) {
    const group = make("g", { class: kind });
    group.append(make("rect", { x: x * UNIT + 2, y: y * UNIT + 2, width: UNIT - 4, height: UNIT - 4, rx: 5 }));
    if (label) group.append(make("text", { x: (x + 0.5) * UNIT, y: (y + 0.5) * UNIT }, label));
    return group;
  }

  function draw(run) {
    const map = run.map;
    const path = run.path;
    if (!Array.isArray(map) || !map.length || !map.every(row => Array.isArray(row) && row.length === map[0].length)) {
      throw new Error("map must be a rectangular grid");
    }
    if (!Array.isArray(path) || !path.every(isCell)) throw new Error("path must be a list of [x, y] pairs");

    const columns = map[0].length;
    const rows = map.length;
    const start = isCell(run.start) ? run.start : path[0];
    // Targets come from the file, or from the map being edited if it is the same size.
    let marks = [];
    if (Array.isArray(run.targets) && run.targets.every(isCell)) marks = run.targets;
    else if (typeof targets !== "undefined" && width === columns && height === rows) marks = targets.map(coordinates);

    picture.replaceChildren();
    picture.setAttribute("viewBox", "0 0 " + columns * UNIT + " " + rows * UNIT);
    picture.style.maxWidth = columns * 46 + "px";

    const head = make("marker", { id: "run-arrow", viewBox: "0 0 8 8", refX: 6, refY: 4, markerWidth: 4, markerHeight: 4, orient: "auto" });
    head.append(make("path", { d: "M0 0 8 4 0 8z" }));
    const defs = make("defs", {});
    defs.append(head);
    picture.append(defs);

    const changed = { freed: 0, blocked: 0 };
    map.forEach((row, y) => row.forEach((value, x) => {
      const kind = KINDS[value] || "open";
      if (kind in changed) changed[kind]++;
      picture.append(square(x, y, kind));
    }));
    marks.forEach(([x, y], index) => picture.append(square(x, y, "target", index + 1)));
    if (start) picture.append(square(start[0], start[1], "start", "S"));

    const route = make("g", { class: "route" });
    for (let index = 1; index < path.length; index++) {
      const [fromX, fromY] = path[index - 1];
      const [toX, toY] = path[index];
      const length = Math.hypot(toX - fromX, toY - fromY);
      if (!length) continue;
      // Shift each move to the right of its direction of travel.
      const shiftX = (-(toY - fromY) / length) * LANE;
      const shiftY = ((toX - fromX) / length) * LANE;
      route.append(make("line", {
        x1: (fromX + 0.5) * UNIT + shiftX,
        y1: (fromY + 0.5) * UNIT + shiftY,
        x2: (toX + 0.5) * UNIT + shiftX,
        y2: (toY + 0.5) * UNIT + shiftY,
        "marker-end": "url(#run-arrow)"
      }));
    }
    picture.append(route);

    const moves = Math.max(path.length - 1, 0);
    const differences = [];
    if (changed.freed) differences.push(plural(changed.freed, "mapped wall") + " turned out to be open");
    if (changed.blocked) differences.push(plural(changed.blocked, "open square") + " turned out to be blocked");
    summary.textContent = (run.error ? "The run did not go as planned. " + run.error + ". " : "") +
      "The robot made " + plural(moves, "move") + ". " +
      (differences.length ? "Compared with your map, " + differences.join(" and ") + "." : "The maze matched your map.");
    picture.setAttribute("aria-label", "Maze as the robot found it, with its route. " + summary.textContent);
  }

  async function loadRun() {
    if (typeof dataFolder === "undefined" || !dataFolder) return;
    let file;
    try {
      const handle = await dataFolder.getFileHandle(RUN_FILE);
      file = await handle.getFile();
    } catch {
      // No run file (yet, or the planner cleared it for a new mission).
      panel.hidden = true;
      if (shownVersion !== -1) document.dispatchEvent(new CustomEvent("maze-run", { detail: null }));
      shownVersion = -1;
      return;
    }
    if (dataFolder === shownFolder && file.lastModified === shownVersion) return;
    try {
      const run = JSON.parse(await file.text());
      const started = Boolean(run.map);
      if (started) draw(run);
      else if (run.error) summary.textContent = "The robot could not start the run. " + run.error + ".";
      else throw new Error("no map");
      // Without a map there is only the message to show.
      picture.style.display = started ? "" : "none";
      panel.querySelector(".legend").style.display = started ? "" : "none";
      panel.classList.toggle("failed", Boolean(run.error));
      panel.hidden = false;
      // The 3D view listens for this to show the same run.
      document.dispatchEvent(new CustomEvent("maze-run", { detail: started ? run : null }));
      shownFolder = dataFolder;
      shownVersion = file.lastModified;
    } catch {
      // Half-written or malformed file: keep what is on screen and try again.
    }
  }

  setInterval(loadRun, 2000);
})();
