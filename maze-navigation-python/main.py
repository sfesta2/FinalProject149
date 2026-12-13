# The mission state machine. The robot supplies the six I/O methods it calls:
# receiveMap, readLidar, move, takePicture, sendPictures and sendRun.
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
        self.seen = set()     # Squares the LiDAR has looked at.
        self.rejected = {}    # Target -> sides photographed without finding a sticker.
        self.spare = {}       # Target -> the photo taken from such a side.
        self.unreached = ()   # Targets given up because no route reaches them.

    def neighbours(self, cell):
        x, y = cell
        return [(nx, ny) for nx, ny in [(x-1, y), (x+1, y), (x, y-1), (x, y+1)]
                if 0 <= ny < len(self.grid) and 0 <= nx < len(self.grid[0])]

    def viewpoints(self, grid):
        # The free squares next to each target from which it can still be photographed.
        return {
            target: {(x, y) for x, y in self.neighbours(target)
                     if grid[y][x] == 0 and (x, y) not in self.rejected.get(target, ())}
            for target in self.targets
        }

    def updatePicturePositions(self):
        self.picturePositions = self.viewpoints(self.grid)

    def route(self, grid, remaining=None):
        # The shortest tour of these targets on this grid, or None when there is none.
        remaining = self.remaining if remaining is None else remaining
        viewpoints = self.viewpoints(grid)
        if any(not viewpoints[target] for target in remaining):
            return None

        problem = MazeSearchProblem(
            grid, self.position, self.start,
            remaining, viewpoints
        )
        path = aStarSearch(problem, manhattanTourHeuristic)

        if not path and (problem.getStartState()[1] or self.position != self.start):
            return None
        return path

    def hopefulGrid(self):
        # Drawn walls the LiDAR has not looked at yet may be wrong: treat them as open,
        # so the robot drives up to them and looks before it gives up.
        return [[0 if cell == 1 and (x, y) not in self.seen and (x, y) not in self.targets else cell
                 for x, cell in enumerate(row)]
                for y, row in enumerate(self.grid)]

    def keepPicture(self, target, image, sticker):
        self.pictures.append({
            "target": self.targets.index(target) + 1,
            "position": target,
            "image": image,
            "sticker": sticker
        })
        self.remaining = tuple(t for t in self.remaining if t != target)

    def run(self, error=None):
        run = {
            "map": [[new if new == old else new + 2 for new, old in zip(row, oldRow)]
                    for row, oldRow in zip(self.grid, self.original)],
            "path": [list(cell) for cell in self.visited],
            "start": list(self.start),
            "targets": [list(target) for target in self.targets]
        }
        if error:
            run["error"] = error
        return run

    def fail(self, error):
        # The run stopped early: hand over what was collected so far and say why.
        if self.state == "WAIT_FOR_MAP" or not self.grid:
            self.robot.sendRun({"error": str(error)})
            return
        self.robot.sendPictures(self.pictures)
        self.robot.sendRun(self.run(
            f"{error}. The robot stopped at ({self.position[0]}, {self.position[1]})"
        ))

    def step(self):
        if self.state == "WAIT_FOR_MAP":
            data = self.robot.receiveMap()
            if data is None:
                return

            self.grid, self.start, self.targets = loadMap(data)
            self.original = [row[:] for row in self.grid]
            self.visited = [self.start]
            self.position = self.start
            self.remaining = self.targets
            self.path, self.pictures = [], []
            self.target = None
            self.seen, self.rejected, self.spare, self.unreached = set(), {}, {}, ()
            self.updatePicturePositions()
            self.state = "CHECK_TARGET"

        elif self.state == "PLAN":
            # PLAN always follows a SCAN from the same square, so the first move is checked.
            path = self.route(self.grid)
            if path is None:
                path = self.route(self.hopefulGrid())

            if path is None and self.remaining:
                # No tour of everything, so some target cannot be reached on its own.
                # Drop only those and carry on with the rest.
                hopeful = self.hopefulGrid()
                blocked = [t for t in self.remaining if self.route(hopeful, (t,)) is None]
                for target in blocked:
                    if target in self.spare:
                        # Its other sides cannot be reached: settle for the photo already taken.
                        self.keepPicture(target, self.spare.pop(target), None)
                    else:
                        # It cannot be reached at all: come home without it and say so.
                        self.unreached += (target,)
                        self.remaining = tuple(t for t in self.remaining if t != target)
                return

            if path is None:
                raise RuntimeError("No route back to the start")

            self.path = path
            self.state = "MOVE" if self.path else "CHECK_DONE"

        elif self.state == "SCAN":
            cells = [cell for cell in self.neighbours(self.position) if cell not in self.targets and cell != self.start]
            replan = False

            for (x, y), state in self.robot.readLidar(self.position, cells).items():
                self.seen.add((x, y))
                if state == self.grid[y][x]:
                    continue
                self.grid[y][x] = state
                onPath = (x, y) in self.path
                if (state == 1 and onPath) or (state == 0 and not onPath):
                    replan = True

            # A route planned through a drawn wall in the hope it was open, and it is not.
            if any(self.grid[y][x] == 1 and (x, y) in self.seen for x, y in self.path):
                replan = True

            self.updatePicturePositions()
            self.state = "PLAN" if replan or not self.path else "MOVE"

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

        elif self.state == "PHOTO":
            # stickers: the names of the stickers found in the photo,
            # or None when the robot has no way to check.
            image, stickers = self.robot.takePicture(self.position, self.target)

            otherSides = [
                (x, y) for x, y in self.neighbours(self.target)
                if (x, y) != self.position and (x, y) not in self.targets
                and (x, y) not in self.rejected.get(self.target, ())
                and not (self.grid[y][x] == 1 and (x, y) in self.seen)
            ]

            if stickers is not None and not stickers and otherSides:
                # No sticker on this side: keep the photo as a spare and try another side.
                self.rejected.setdefault(self.target, set()).add(self.position)
                self.spare[self.target] = image
                self.updatePicturePositions()
                self.path = []
            else:
                self.keepPicture(self.target, image, stickers[0] if stickers else None)

            self.state = "CHECK_TARGET"

        elif self.state == "CHECK_DONE":
            if not self.remaining and self.position == self.start:
                self.state = "SEND"
            else:
                # Always look before planning or moving.
                self.state = "SCAN"

        elif self.state == "SEND":
            error = None
            if self.unreached:
                numbers = ", ".join(str(self.targets.index(t) + 1) for t in self.unreached)
                error = f"No route reaches target {numbers}. The robot came home without it"
            self.robot.sendPictures(self.pictures)
            self.robot.sendRun(self.run(error))
            self.state = "WAIT_FOR_MAP"


if __name__ == "__main__":
    import sys
    from simulator import run
    run(*sys.argv[1:3])
