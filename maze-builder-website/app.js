const byId = id => document.getElementById(id);
const grid = byId("grid");
const form = byId("size-form");
const message = byId("message");
const headingSelect = byId("start-heading");
const arrows = ["→", "↑", "←", "↓"];
const directions = ["right", "up", "left", "down"];

let width = 0;
let height = 0;
let targetCount = 0;
let step = 0;
const walls = new Set();
let start = null;
let initialHeading = null;
let targets = [];
const cells = [];
let dataFolder = null;
let lastResults = -1;

function coordinates(id) {
  return [id % width, Math.floor(id / width)];
}

function cellName(x, y) {
  return String.fromCharCode(65 + y) + (x + 1);
}

function paintCell(id) {
  const cell = cells[id];
  const number = targets.indexOf(id) + 1;
  cell.className = "cell";
  cell.textContent = "";
  let name = "empty";
  if (id === start) {
    cell.classList.add("start");
    cell.textContent = initialHeading === null ? "S" : "S" + arrows[initialHeading];
    name = initialHeading === null ? "start" : "start, facing " + directions[initialHeading];
  } else if (number > 0) {
    cell.classList.add("target");
    cell.textContent = number;
    name = "target " + number;
  } else if (walls.has(id)) {
    cell.classList.add("wall");
    name = "wall";
  }
  const [x, y] = coordinates(id);
  cell.setAttribute("aria-label", cellName(x, y) + " " + name);
}

function addLabel(value) {
  const label = document.createElement("small");
  label.textContent = value;
  grid.append(label);
}

function buildGrid() {
  grid.replaceChildren();
  cells.length = 0;
  grid.style.gridTemplateColumns = "2em repeat(" + width + ", 32px)";
  addLabel("");
  for (let x = 0; x < width; x++) addLabel(x + 1);
  for (let y = 0; y < height; y++) {
    addLabel(String.fromCharCode(65 + y));
    for (let x = 0; x < width; x++) {
      const cell = document.createElement("button");
      const id = cells.length;
      cell.onclick = () => selectCell(id);
      cells.push(cell);
      paintCell(id);
      grid.append(cell);
    }
  }
}

const headings = ["Maze builder", "Define the maze", "Set the start", "Place targets", "Map ready"];
const guides = [
  "",
  "Click a square to add or remove a wall.",
  "Click an empty square to place S, then choose its heading.",
  "Click a square to add a target. Targets are occupied cells. Click a target to remove it.",
  "Save the map in the selected data folder."
];
const nextLabels = ["", "Next", "Next", "Finish", "Save map"];

function showStep(value) {
  step = value;
  message.textContent = "";
  form.hidden = step !== 0;
  byId("editor").hidden = step === 0;
  byId("heading").textContent = headings[step];
  byId("guide").textContent = guides[step];
  byId("direction-controls").hidden = step !== 2 || start === null;
  if (step === 3) byId("guide").textContent += " Selected: " + targets.length + "/" + targetCount + ".";
  byId("next").textContent = nextLabels[step];
  byId("next").disabled = false;
  byId("new").hidden = step !== 4;
}

form.onsubmit = event => {
  event.preventDefault();
  const x = byId("width").valueAsNumber;
  const y = byId("height").valueAsNumber;
  const count = Number(byId("target-count").value);
  if (![x, y].every(n => Number.isInteger(n) && n > 0)) {
    message.textContent = "Enter a positive whole number for each dimension.";
    return;
  }
  if (!Number.isInteger(count) || count < 1 || count > 4) {
    message.textContent = "Choose between 1 and 4 targets.";
    return;
  }
  if (x * y < count + 1) {
    message.textContent = "Use at least " + (count + 1) + " squares for the start and targets.";
    return;
  }
  if (x > 4 || y > 7) {
    message.textContent = "Use at most 4 columns and 7 rows.";
    return;
  }
  if (x !== width || y !== height || count !== targetCount) {
    width = x;
    height = y;
    targetCount = count;
    walls.clear();
    start = null;
    initialHeading = null;
    headingSelect.value = "";
    targets = [];
    buildGrid();
  }
  showStep(1);
  byId("heading").focus();
};

function selectCell(id) {
  message.textContent = "";
  if (step === 1) {
    if (id === start || targets.includes(id)) {
      message.textContent = "The start or a target already occupies this square.";
      return;
    }
    if (walls.has(id)) walls.delete(id);
    else walls.add(id);
  } else if (step === 2) {
    if (walls.has(id) || targets.includes(id)) {
      message.textContent = "Choose an empty square for the start.";
      return;
    }
    const previous = start;
    start = id;
    if (previous !== null) paintCell(previous);
    byId("direction-controls").hidden = false;
  } else if (step === 3) {
    if (id === start) {
      message.textContent = "Choose a square other than the start.";
      return;
    }
    if (targets.includes(id)) targets = targets.filter(target => target !== id);
    else if (targets.length < targetCount) targets.push(id);
    else {
      message.textContent = "Remove a target before placing another one.";
      return;
    }
    targets.forEach(paintCell);
    showStep(3);
  } else return;
  paintCell(id);
}

headingSelect.onchange = () => {
  initialHeading = Number(headingSelect.value);
  message.textContent = "";
  if (start !== null) paintCell(start);
};

async function saveMap() {
  if (!dataFolder) {
    message.textContent = "Choose the data folder first.";
    return;
  }
  const map = {
    map: Array.from({ length: height }, (_, y) =>
      Array.from({ length: width }, (_, x) =>
        Number(walls.has(y * width + x) || targets.includes(y * width + x)))),
    start: coordinates(start),
    heading: initialHeading,
    num_targets: targetCount,
    targets: targets.map(coordinates)
  };
  byId("next").disabled = true;
  try {
    const file = await dataFolder.getFileHandle("map.json", { create: true });
    const writer = await file.createWritable();
    await writer.write(JSON.stringify(map, null, 2));
    await writer.close();
    message.textContent = "Map saved.";
  } catch {
    byId("next").disabled = false;
    message.textContent = "Could not save the map. Select the data folder and allow access.";
  }
}

byId("back").onclick = () => {
  showStep(step - 1);
  byId("heading").focus();
};
byId("next").onclick = () => {
  if (step === 1 && width * height - walls.size < 1) {
    message.textContent = "Leave at least one square open for the start.";
  } else if (step === 2 && start === null) {
    message.textContent = "Choose a starting square first.";
  } else if (step === 2 && initialHeading === null) {
    message.textContent = "Choose an initial heading first.";
  } else if (step === 3 && targets.length !== targetCount) {
    message.textContent = "Place all selected targets first.";
  } else if (step === 4) {
    return saveMap();
  } else {
    showStep(step + 1);
    byId("heading").focus();
  }
};

byId("new").onclick = () => {
  width = 0;
  height = 0;
  targetCount = 0;
  walls.clear();
  start = null;
  initialHeading = null;
  headingSelect.value = "";
  targets = [];
  cells.length = 0;
  grid.replaceChildren();
  showStep(0);
  byId("width").focus();
};

byId("choose-folder").onclick = async () => {
  try {
    dataFolder = await window.showDirectoryPicker({ mode: "readwrite" });
    byId("folder-name").textContent = dataFolder.name;
    lastResults = -1;
    clearPictures();
    await loadPictures();
  } catch {
    byId("folder-name").textContent = "Use Chrome or Edge and allow folder access.";
  }
};

function clearPictures() {
  byId("photos").querySelectorAll("img").forEach(image => URL.revokeObjectURL(image.src));
  byId("photos").replaceChildren();
}

async function loadPictures() {
  if (!dataFolder) return;
  try {
    const handle = await dataFolder.getFileHandle("results.json");
    const file = await handle.getFile();
    if (file.lastModified === lastResults) return;
    const records = JSON.parse(await file.text());
    const pictures = [];
    for (const record of records) {
      if (!record.image) {
        pictures.push(record);
        continue;
      }
      const handle = await dataFolder.getFileHandle(record.image);
      const image = await handle.getFile();
      pictures.push({ ...record, image: new Blob([await image.arrayBuffer()], { type: "image/jpeg" }) });
    }
    const figures = pictures.map(photo => {
      const figure = document.createElement("figure");
      const caption = document.createElement("figcaption");
      caption.textContent = "Target " + photo.target + " — " + cellName(...photo.position);
      if (photo.class) {
        caption.textContent += " — " + photo.class;
        if (Number.isFinite(photo.confidence)) caption.textContent += " " + Math.round(photo.confidence * 100) + "%";
      }
      figure.append(caption);
      if (!photo.image) {
        caption.textContent += " (found, photo unavailable)";
        return figure;
      }
      const image = document.createElement("img");
      image.src = URL.createObjectURL(photo.image);
      image.alt = "Target " + photo.target + (photo.class ? ": " + photo.class : "");
      figure.append(image);
      return figure;
    });
    clearPictures();
    byId("photos").append(...figures);
    byId("photo-message").textContent = pictures.length ? "" : "No photos received yet.";
    lastResults = file.lastModified;
  } catch {
    byId("photo-message").textContent = "Waiting for photos.";
  }
}

setInterval(loadPictures, 2000);
