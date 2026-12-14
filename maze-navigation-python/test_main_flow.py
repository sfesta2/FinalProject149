import copy
import unittest

from main import Mission, loadMap
from auto_task import run_route


class FakeRobot:
    def __init__(self, data, actual=None):
        self.data = copy.deepcopy(data)
        self.actual = actual if actual is not None else data['map']
        self.moves, self.photos = [], []
        self.sent_run = self.sent_pictures = None

    def receiveMap(self):
        data, self.data = self.data, None
        return data

    def readLidar(self, position, cells):
        return {cell: int(self.actual[cell[1]][cell[0]] != 0) for cell in cells}

    def move(self, here, target):
        assert abs(here[0]-target[0])+abs(here[1]-target[1]) == 1
        assert self.actual[target[1]][target[0]] == 0
        self.moves.append((here, target))

    def takePicture(self, position, target):
        self.photos.append((position, target))
        return b'photo'

    def sendPictures(self, photos):
        self.sent_pictures = photos

    def sendRun(self, run):
        self.sent_run = run

    def reference(self, cell, heading):
        self.reference_value = cell, heading


class MissionFlowTests(unittest.TestCase):
    def data(self):
        grid = [[0]*4 for _ in range(5)]
        grid[1][3] = grid[3][2] = 1
        return {'map': grid, 'start': [0, 0], 'heading': 3,
                'targets': [[3, 1], [2, 3]], 'num_targets': 2}

    def run_mission(self, robot):
        mission = Mission(robot)
        for _ in range(500):
            mission.step()
            if robot.sent_run is not None:
                break
        self.assertIsNotNone(robot.sent_run)
        self.assertEqual(mission.position, (0, 0))
        self.assertEqual(len(robot.photos), 2)
        self.assertGreater(len(robot.moves), 2)
        self.assertEqual(len(robot.sent_pictures), 2)
        return mission

    def test_complete_rectangular_task_photos_and_return(self):
        data = self.data()
        self.assertEqual((len(data['map']), len(data['map'][0])), (5, 4))
        self.run_mission(FakeRobot(data))

    def test_new_obstacle_changes_route_and_still_finishes(self):
        data = self.data()
        actual = copy.deepcopy(data['map'])
        actual[0][1] = 1
        robot = FakeRobot(data, actual)
        mission = self.run_mission(robot)
        self.assertEqual(mission.grid[0][1], 2)
        self.assertFalse(any(target == (1, 0) for _, target in robot.moves))

    def test_unconfirmed_scan_preserves_prior_map(self):
        robot = FakeRobot(self.data())
        robot.readLidar = lambda position, cells: {}
        self.run_mission(robot)

    def test_validation_route_runs_every_visit_and_returns(self):
        robot = FakeRobot({'map': [[0]*4 for _ in range(5)]})
        labels = 'A1 B1 B2 B3 A3 A4 A5 B5 C5 D5 D4 D3 D2 C2 B2 B3 A3 B3 B2 B1 A1'.split()
        visited = run_route(robot, {'heading': 3, 'cells': labels})
        self.assertEqual(len(robot.moves), 20)
        self.assertEqual(len(visited), 21)
        self.assertEqual(visited[-1], (0, 0))


if __name__ == '__main__':
    unittest.main()
