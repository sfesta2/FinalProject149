# search.py
# ---------
# Licensing Information:  You are free to use or extend these projects for
# educational purposes provided that (1) you do not distribute or publish
# solutions, (2) you retain this notice, and (3) you provide clear
# attribution to UC Berkeley, including a link to http://ai.berkeley.edu.
# 
# Attribution Information: The Pacman AI projects were developed at UC Berkeley.
# The core projects and autograders were primarily created by John DeNero
# (denero@cs.berkeley.edu) and Dan Klein (klein@cs.berkeley.edu).
# Student side autograding was added by Brad Miller, Nick Hay, and
# Pieter Abbeel (pabbeel@cs.berkeley.edu).


import itertools

import util


class SearchProblem:
    def getStartState(self):
        raise NotImplementedError

    def isGoalState(self, state):
        raise NotImplementedError

    def getSuccessors(self, state):
        raise NotImplementedError


def nullHeuristic(state, problem=None):
    """
    A heuristic function estimates the cost from the current state to the nearest
    goal in the provided SearchProblem.  This heuristic is trivial.
    """
    return 0

def aStarSearch(problem: SearchProblem, heuristic=nullHeuristic):
    """Search the node that has the lowest combined cost and heuristic first."""
    "*** YOUR CODE HERE ***"
    expandedStates = set()
    frontier = util.PriorityQueue()
    frontier.push([(problem.getStartState(),'',0)], 0)
    StateList = None
    while not frontier.isEmpty() :
        node  = frontier.pop()
        if problem.isGoalState(node[-1][0]) :
            StateList = node
            break
        if node[-1][0] not in expandedStates: 
            expandedStates.add(node[-1][0])
            for child_node in problem.getSuccessors(node[-1][0]) :
                newNode = node + [child_node]
                frontier.push(newNode, sum(x[2] for x in newNode) + heuristic(newNode[-1][0], problem))
            
    if StateList is None:
        return []
    result = [x[1] for x in StateList[1:]]
    return result

class MazeSearchProblem(SearchProblem):
    def __init__(self, grid, position, start, remaining, picturePositions, passable=(0,)):
        self.grid = grid
        self.passable = passable
        self.start = start
        self.picturePositions = picturePositions
        self.state = (
            position,
            tuple(t for t in remaining if position not in picturePositions[t])
        )

    def getStartState(self):
        return self.state

    def isGoalState(self, state):
        position, remaining = state
        return position == self.start and not remaining

    def getSuccessors(self, state):
        (x, y), remaining = state
        successors = []

        for nextPosition in [(x-1, y), (x+1, y), (x, y-1), (x, y+1)]:
            nx, ny = nextPosition

            if 0 <= ny < len(self.grid) and 0 <= nx < len(self.grid[0]):
                if self.grid[ny][nx] in self.passable:
                    nextRemaining = tuple(
                        target for target in remaining
                        if nextPosition not in self.picturePositions[target]
                    )

                    successors.append(
                        ((nextPosition, nextRemaining), nextPosition, 1)
                    )

        return successors


def manhattanTourHeuristic(state, problem):
    position, remaining = state
    estimate = util.manhattanDistance(position, problem.start)

    for target in remaining:
        cost = min(
            util.manhattanDistance(position, viewpoint)
            + util.manhattanDistance(viewpoint, problem.start)
            for viewpoint in problem.picturePositions[target]
        )
        estimate = max(estimate, cost)

    return estimate