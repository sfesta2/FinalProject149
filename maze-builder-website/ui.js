// Presentation only. app.js owns the maze logic and state; this file mirrors
// that state into the header, the number tiles and the square size.
// The page still works without it.
(() => {
  const byId = id => document.getElementById(id);
  const stage = document.querySelector(".stage");
  const stepNames = ["Size", "Walls", "Start", "Targets", "Save"];
  const progress = [...byId("progress").children];
  const grid = byId("grid");
  const message = byId("message");
  const folderName = byId("folder-name");

  function show(id, value) {
    const node = byId(id);
    if (node.textContent !== String(value)) node.textContent = value;
  }
  const plural = (count, word) => count + " " + word + (count === 1 ? "" : "s");

  // `step`, `width`, `height`, `walls`, `targets`, `targetCount`,
  // `coordinates` and `dataFolder` are top-level names in app.js.
  function sync() {
    stage.dataset.step = step;
    const saved = /saved/i.test(message.textContent);
    message.classList.toggle("ok", saved);
    show("step-name", "Step " + (step + 1) + " of " + stepNames.length + " · " + stepNames[step]);
    progress.forEach((dot, index) => dot.classList.toggle("on", index <= step));

    // Before the grid exists, the big number follows what is typed in the form.
    const columns = width || byId("width").valueAsNumber || 0;
    const rows = height || byId("height").valueAsNumber || 0;
    const wanted = targetCount || Number(byId("target-count").value);
    show("stat-size", columns + "×" + rows);
    show("stat-squares", "/" + plural(columns * rows, "square"));

    const share = width ? walls.size / (width * height) : 0;
    show("stat-walls", Math.round(share * 100) + "%");
    show("desc-walls", width ? walls.size + " of " + plural(width * height, "square") + " are walls." : "Create the grid to start.");

    const left = wanted - targets.length;
    show("stat-targets", targets.length + "/" + wanted);
    show("desc-targets", !targets.length ? "Placed in step 4."
      : (left ? left + " more to place. " : "") + "At " + targets.map(id => "(" + coordinates(id).join(", ") + ")").join(" and ") + ".");

    const connected = Boolean(dataFolder) && dataFolder.name === folderName.textContent;
    byId("folder").classList.toggle("is-connected", connected);
    show("desc-folder", connected ? "Connected. The map is saved here." : "Shared with the planner.");

    const photos = byId("photos").children.length;
    show("stat-photos", photos);
    show("desc-photos", photos ? "Back from the robot's last run." : connected ? "Waiting for the robot to finish a run." : "Choose the data folder to receive results.");
  }

  // Size the squares to the map tile: never smaller than 20px (bigger mazes
  // scroll inside the tile instead) and never larger than 26px.
  const labelColumn = 20;
  const gap = 2;
  function fitGrid() {
    if (!width || !grid.children.length) return;
    const room = grid.parentElement.clientWidth - labelColumn - gap * width;
    if (room <= 0) return;
    const size = Math.max(20, Math.min(26, Math.floor(room / width)));
    grid.style.setProperty("--cell", size + "px");
    grid.style.gridTemplateColumns = labelColumn + "px repeat(" + width + ", " + size + "px)";
  }

  // app.js rewrites these elements whenever its state changes, so watching
  // them keeps everything in step without editing app.js.
  const text = { childList: true, characterData: true, subtree: true };
  for (const node of [byId("heading"), byId("guide"), message, folderName, byId("photos")]) {
    new MutationObserver(sync).observe(node, text);
  }
  new MutationObserver(records => {
    if (records.some(record => record.type === "childList")) fitGrid();
    sync();
  }).observe(grid, { childList: true, subtree: true, attributes: true, attributeFilter: ["class"] });
  addEventListener("resize", fitGrid);
  byId("size-form").addEventListener("input", sync);
  sync();
})();
