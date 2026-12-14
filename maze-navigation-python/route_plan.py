"""Explicit route validation inputs, in the editor's existing x/y convention."""


def cell_label(label):
    # A-D are editor columns; 1-5 are editor rows. The user's physical view
    # rotates this drawing counterclockwise, placing A1 in the lower left.
    if not isinstance(label, str) or len(label) < 2 or not label[0].isalpha() or not label[1:].isdigit():
        raise ValueError('Route cells must be labels such as A1 or B3')
    column, row = ord(label[0].upper())-ord('A'), int(label[1:])-1
    if not 0 <= column < 26 or row < 0:
        raise ValueError('Invalid route cell')
    return column, row


def load_route(data):
    heading = data['heading']
    if type(heading) is not int or heading not in range(4):
        raise ValueError('Set the actual start heading: 0=right, 1=up, 2=left, 3=down in the editor')
    labels = data['cells']
    if not isinstance(labels, list) or len(labels) < 2:
        raise ValueError('Route needs at least two cell labels')
    cells = [cell_label(label) for label in labels]
    for a, b in zip(cells, cells[1:]):
        if abs(a[0]-b[0])+abs(a[1]-b[1]) != 1:
            raise ValueError('Consecutive route cells must be adjacent')
    return cells, heading
