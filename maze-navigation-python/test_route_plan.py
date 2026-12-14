import unittest
from route_plan import load_route, cell_label


class RouteTests(unittest.TestCase):
    def test_twenty_one_stop_route_preserves_all_revisits(self):
        route = 'A1 B1 B2 B3 A3 A4 A5 B5 C5 D5 D4 D3 D2 C2 B2 B3 A3 B3 B2 B1 A1'.split()
        cells, heading = load_route({'heading': 3, 'cells': route})
        self.assertEqual(len(cells), 21)
        self.assertEqual(cells[0], cells[-1])
        self.assertEqual(cells.count(cell_label('B3')), 3)
        self.assertEqual(cell_label('A5'), (0, 4))

    def test_unknown_heading_or_nonadjacent_cells_cannot_start(self):
        for data in [{'heading': None, 'cells': ['A1','B1']},
                     {'heading': True, 'cells': ['A1','B1']},
                     {'heading': 0, 'cells': ['A1','C1']}]:
            with self.assertRaises(ValueError):
                load_route(data)

    def test_bad_labels_rejected(self):
        for value in ['A0','12','AA1','A-1',None,'A']:
            with self.assertRaises(ValueError):
                cell_label(value)
