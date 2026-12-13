# A stand-in for the robot, so the mission can be tried without ROS or the car.
#
#   python main.py                      wait for data/map.json, like the real robot,
#                                       and write the results back for the interface
#   python main.py map.json             run this map once and print what happens
#   python main.py map.json real.json   the same, in a maze that really looks like
#                                       the "map" of real.json (to test re-planning)
import base64
import json
import time
from pathlib import Path

DATA_DIR = Path(__file__).resolve().parent.parent / "data"

# A small placeholder photo (a green chequerboard), so the interface has something to show.
PHOTO = base64.b64decode(
    "/9j/4AAQSkZJRgABAQAASABIAAD/4QBMRXhpZgAATU0AKgAAAAgAAYdpAAQAAAABAAAAGgAAAAAAA6ABAAMAAAAB"
    "AAEAAKACAAQAAAABAAAAQKADAAQAAAABAAAAMAAAAAD/7QA4UGhvdG9zaG9wIDMuMAA4QklNBAQAAAAAAAA4QklN"
    "BCUAAAAAABDUHYzZjwCyBOmACZjs+EJ+/8AAEQgAMABAAwEiAAIRAQMRAf/EAB8AAAEFAQEBAQEBAAAAAAAAAAAB"
    "AgMEBQYHCAkKC//EALUQAAIBAwMCBAMFBQQEAAABfQECAwAEEQUSITFBBhNRYQcicRQygZGhCCNCscEVUtHwJDNi"
    "coIJChYXGBkaJSYnKCkqNDU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6g4SFhoeIiYqSk5SV"
    "lpeYmZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2drh4uPk5ebn6Onq8fLz9PX29/j5+v/EAB8B"
    "AAMBAQEBAQEBAQEAAAAAAAABAgMEBQYHCAkKC//EALURAAIBAgQEAwQHBQQEAAECdwABAgMRBAUhMQYSQVEHYXET"
    "IjKBCBRCkaGxwQkjM1LwFWJy0QoWJDThJfEXGBkaJicoKSo1Njc4OTpDREVGR0hJSlNUVVZXWFlaY2RlZmdoaWpz"
    "dHV2d3h5eoKDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uLj5OXm"
    "5+jp6vLz9PX29/j5+v/bAEMACQkJCQkJEAkJEBYQEBAWHhYWFhYeJh4eHh4eJi4mJiYmJiYuLi4uLi4uLjc3Nzc3"
    "N0BAQEBASEhISEhISEhISP/bAEMBCwwMEhESHxERH0szKjNLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tLS0tL"
    "S0tLS0tLS0tLS0tLS0tLS0tLS//dAAQABP/aAAwDAQACEQMRAD8A9IrxuivZKg5viCvG6K9koD4grxuivZKA+IK8"
    "bor2SgPiP//Q9IrxuivZKg5viCvG6K9koD4grxuivZKA+IK8bor2SgPiP//R9IrxuivZKg5viCvG6K9koD4grxui"
    "vZKA+IK8bor2SgPiP//Z"
)


class SimulatedRobot:
    def __init__(self, data=None, real=None):
        self.watching = data is None  # Use the data folder, like the real robot.
        self.data, self.real = data, real
        self.finished = False

    def receiveMap(self):
        if not self.watching:
            data, self.data = self.data, None
            return data

        from main import loadMap
        file = DATA_DIR / "map.json"
        try:
            data = json.loads(file.read_text(encoding="utf-8-sig"))
        except (FileNotFoundError, json.JSONDecodeError):
            return None

        file.unlink()
        try:
            loadMap(data)
        except (ValueError, KeyError, TypeError) as error:
            print(f"Invalid map: {error}", flush=True)
            self.sendRun({"error": f"Invalid map: {error}"})
            return None

        (DATA_DIR / "run.json").unlink(missing_ok=True)
        self.real = data["map"]  # The simulated maze is exactly the drawn one.
        print("Map received.", flush=True)
        return data

    def readLidar(self, position, cells):
        return {(x, y): self.real[y][x] for x, y in cells}

    def move(self, position, nextPosition):
        x, y = nextPosition
        if self.real[y][x] == 1:
            raise RuntimeError(f"The robot drove into the wall at ({x}, {y})")
        print(f"  move   {position} -> {nextPosition}", flush=True)
        if self.watching:
            time.sleep(0.15)

    def takePicture(self, position, target):
        print(f"  photo  of {target} from {position}", flush=True)
        return PHOTO, None  # None: this robot cannot look for stickers.

    def sendPictures(self, pictures):
        if not self.watching:
            return

        (DATA_DIR / "results.json").unlink(missing_ok=True)
        for file in DATA_DIR.glob("target-*.jpg"):
            file.unlink()

        records = []
        for photo in pictures:
            name = f"target-{photo['target']}.jpg"
            (DATA_DIR / name).write_bytes(photo["image"])
            records.append({
                "target": photo["target"],
                "position": photo["position"],
                "image": name,
                "sticker": photo.get("sticker")
            })

        (DATA_DIR / "results.json").write_text(json.dumps(records), encoding="utf-8")

    def sendRun(self, run):
        self.finished = True
        if self.watching:
            (DATA_DIR / "run.json").write_text(json.dumps(run), encoding="utf-8")

        if "map" in run:
            # . free, # wall, o drawn as a wall but found free, X drawn free but found blocked.
            for row in run["map"]:
                print("  " + "".join(".#oX"[value] for value in row), flush=True)
            print(f"  {len(run['path']) - 1} moves", flush=True)
        if "error" in run:
            print(f"  Stopped early: {run['error']}", flush=True)


def run(mapFile=None, realFile=None):
    from main import Mission

    def read(name):
        return json.loads(Path(name).read_text(encoding="utf-8-sig"))

    if mapFile is None:
        DATA_DIR.mkdir(exist_ok=True)
        robot = SimulatedRobot()
        print(f"Simulated robot: waiting for {DATA_DIR / 'map.json'} (Ctrl-C to stop).", flush=True)
    else:
        data = read(mapFile)
        robot = SimulatedRobot(data, read(realFile)["map"] if realFile else data["map"])

    mission = Mission(robot)
    try:
        while robot.watching or not robot.finished:
            try:
                mission.step()
            except Exception as error:
                print(f"Error: {error}", flush=True)
                mission.fail(error)
                mission = Mission(robot)
            if robot.watching and mission.state == "WAIT_FOR_MAP":
                time.sleep(0.2)
    except KeyboardInterrupt:
        pass
