# The mission state machine. The robot supplies the five I/O methods below.
from search import MazeSearchProblem, aStarSearch, manhattanTourHeuristic


def loadMap(data):
    grid = data["map"]
    if not grid or not grid[0] or any(len(row) != len(grid[0]) for row in grid):
        raise ValueError("map must be a nonempty rectangular matrix")
    if any(type(cell) is not int or cell not in (0, 1) for row in grid for cell in row):
        raise ValueError("map cells must be 0 (free) or 1 (wall)")

    #check targets on map and blocked cells 
    count = data["num_targets"]
    if type(count) is not int or not (1 <= count <= 4) or count != len(data["targets"]):
        raise ValueError("num_targets must be 1 to 4 and match the targets list")

    cells = data["targets"]
    for cell in cells:
        if len(cell) != 2 or any(type(value) is not int for value in cell):
            raise ValueError("coordinates must be integer pairs [x, y]")
        x, y = cell
        if not (0 <= y < len(grid) and 0 <= x < len(grid[0])):
            raise ValueError("targets must be inside the map")
        if grid[y][x] != 1: 
            raise ValueError("targets cells must not be free cells")
        
    #check start cell
    x, y = data["start"]
    if not (0 <= y < len(grid) and 0 <= x < len(grid[0])):
        raise ValueError("start must be inside the map")
    if grid[y][x] != 0: 
        raise ValueError("start must be a free cells")

    #target cell should not overlap
    targets = tuple(tuple(cell) for cell in data["targets"])
    if len(set(targets)) != count:
        raise ValueError("target cells must be distinct")

    #return data ready to use
    return [row[:] for row in grid], tuple(data["start"]), targets

class Mission:
    def __init__(self, robot):
        self.robot = robot
        self.state = "WAIT_FOR_MAP"
        self.grid, self.path, self.pictures = [], [], []
        self.original, self.visited = [], []
        self.position, self.start = None, None
        self.targets, self.remaining = (), ()
        self.picturePositions = {}
        self.target = None

    def neighbours(self, cell, diagonal=False):
        x, y = cell
        steps = [(-1, 0), (1, 0), (0, -1), (0, 1)] + ([(-1, -1), (-1, 1), (1, -1), (1, 1)] if diagonal else [])
        return [(x+dx, y+dy) for dx, dy in steps
                if 0 <= y+dy < len(self.grid) and 0 <= x+dx < len(self.grid[0])]

    def updatePicturePositions(self, passable=(0,)):
        self.picturePositions = {
            target: {(x, y) for x, y in self.neighbours(target) if self.grid[y][x] in passable}
            for target in self.targets
        }

    def visible(self, readings):
        seen = {cell: readings[cell] for cell in self.neighbours(self.position, True) if cell in readings}
        x, y = self.position
        for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            cell = (x+dx, y+dy)
            while cell in readings or cell == self.start:
                if cell in readings:
                    seen[cell] = readings[cell]
                    if readings[cell]:
                        break
                cell = (cell[0]+dx, cell[1]+dy)
        return seen

    def run(self):
        return {
            "map": [[min(new, 1) + 2 * (min(new, 1) != old) for new, old in zip(row, oldRow)]
                    for row, oldRow in zip(self.grid, self.original)],
            "path": [list(cell) for cell in self.visited],
            "start": list(self.start),
            "targets": [list(target) for target in self.targets]
        }

    def recordPicture(self, image, detection=None):
        photo = {
            "target": self.targets.index(self.target) + 1,
            "position": self.target,
            "image": image
        }
        if detection is not None:
            photo.update(detection)
        self.pictures.append(photo)
        self.robot.sendPictures(self.pictures)

        self.remaining = tuple(
            target for target in self.remaining if target != self.target
        )
        self.state = "CHECK_TARGET"

    def step(self):
        if self.state == "WAIT_FOR_MAP":
            data = self.robot.receiveMap()
            if data is None:
                return

            self.grid, self.start, self.targets = loadMap(data)
            self.original = [row[:] for row in self.grid]
            for x, y in self.targets:
                self.grid[y][x] = 2
            self.visited = [self.start]
            self.position = self.start
            self.remaining = self.targets
            self.path, self.pictures = [], []
            self.target = None
            self.updatePicturePositions()
            self.state = "CHECK_TARGET"

        elif self.state == "PLAN":
            self.path = []
            for passable in ((0,), (0, 1)):
                self.updatePicturePositions(passable)
                if any(not self.picturePositions[t] for t in self.remaining):
                    continue
                problem = MazeSearchProblem(
                    self.grid, self.position, self.start,
                    self.remaining, self.picturePositions, passable
                )
                self.path = aStarSearch(problem, manhattanTourHeuristic)
                if self.path:
                    break

            if not self.path and (self.remaining or self.position != self.start):
                raise RuntimeError("No route photographs all targets and returns home")

            self.state = "SCAN" if self.path else "CHECK_DONE"

        elif self.state == "SCAN":
            x, y = self.position
            line = [(i, y) for i in range(len(self.grid[0]))] + [(x, j) for j in range(len(self.grid))]
            cells = list(dict.fromkeys(cell for cell in self.neighbours(self.position, True) + line
                                       if cell not in self.targets and cell not in (self.start, self.position)))
            replan = False
            readings = self.visible({cell: 2 * state for cell, state in self.robot.readLidar(self.position, cells).items()})
            changed = [(x, y) for (x, y), state in readings.items() if state != self.grid[y][x]]
            confirmed = self.robot.readLidar(self.position, changed) if changed else {}

            for (x, y), state in confirmed.items():
                if 2 * state != readings[(x, y)]:
                    continue
                self.grid[y][x] = 2 * state
                onPath = (x, y) in self.path
                if (state == 1 and onPath) or (state == 0 and not onPath):
                    replan = True

            self.updatePicturePositions()
            self.state = "PLAN" if replan else "MOVE"

        elif self.state == "MOVE":
            nextPosition = self.path[0]
            self.robot.move(self.position, nextPosition)
            self.position = self.path.pop(0)
            self.visited.append(self.position)
            self.state = "CHECK_TARGET"

        elif self.state == "CHECK_TARGET":
            self.target = next(
                (target for target in self.remaining
                 if self.position in self.picturePositions[target]),
                None
            )
            self.state = "PHOTO" if self.target is not None else "CHECK_DONE"

            if self.target is not None and getattr(self.robot, "stickers", None):
                self.robot.faceTarget(self.position, self.target)
                used_classes = {photo["class"] for photo in self.pictures if photo.get("class")}
                self.robot.stickers.start(self.target, used_classes=used_classes,
                                         target_number=self.targets.index(self.target) + 1)
                self.state = "SEARCH_STICKER"

        elif self.state in ("SEARCH_STICKER", "PHOTO_PAUSED"):
            self.state, image = self.robot.stickers.step(self.state)
            if self.state == "CHECK_TARGET":
                self.recordPicture(image, self.robot.stickers.detection)

        elif self.state == "PHOTO":
            image = self.robot.takePicture(self.position, self.target)

            self.recordPicture(image)

        elif self.state == "CHECK_DONE":
            if not self.remaining and self.position == self.start:
                self.state = "SEND"
            else:
                self.state = "SCAN" if self.path else "PLAN"

        elif self.state == "SEND":
            self.robot.sendPictures(self.pictures)
            self.robot.sendRun(self.run())
            self.state = "WAIT_FOR_MAP"


if __name__ == "__main__":
    import sys
    from simulator import run
    run(sys.argv[1] if len(sys.argv) > 1 else None)
