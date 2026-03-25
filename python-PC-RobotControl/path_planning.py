# -*- coding: utf-8 -*-
import math
import numpy as np

class AStarPlanner:
    def __init__(self, grid_size=20, robot_radius=15):
        self.grid_size = grid_size
        self.robot_radius = robot_radius
        self.motion = [
            [1, 0, 1], [0, 1, 1], [-1, 0, 1], [0, -1, 1],
            [1, 1, math.sqrt(2)], [1, -1, math.sqrt(2)], 
            [-1, 1, math.sqrt(2)], [-1, -1, math.sqrt(2)]
        ]

    class Node:
        def __init__(self, x, y, cost, parent_idx):
            self.x, self.y, self.cost, self.parent_idx = x, y, cost, parent_idx

    def calc_grid_position(self, pos):
        return round(pos / self.grid_size)

    def calc_world_position(self, grid_pos):
        return grid_pos * self.grid_size

    def calc_heuristic(self, n1, n2):
        return math.hypot(n1.x - n2.x, n1.y - n2.y)

    def verify_node(self, node, grid_map, grid_x_max, grid_y_max):
        if node.x < 0 or node.x >= grid_x_max or node.y < 0 or node.y >= grid_y_max:
            return False
        if grid_map[node.x][node.y] > 0:
            return False
        return True

    def plan(self, start_pos, goal_pos, obstacle_map):
        start_x, start_y = self.calc_grid_position(start_pos[0]), self.calc_grid_position(start_pos[1])
        goal_x, goal_y = self.calc_grid_position(goal_pos[0]), self.calc_grid_position(goal_pos[1])
        grid_x_max, grid_y_max = len(obstacle_map), len(obstacle_map[0]) if len(obstacle_map) > 0 else 0

        start_node = self.Node(start_x, start_y, 0.0, -1)
        goal_node = self.Node(goal_x, goal_y, 0.0, -1)
        open_set, closed_set = {(start_x, start_y): start_node}, {}

        while open_set:
            current_idx = min(open_set.keys(), key=lambda k: open_set[k].cost + self.calc_heuristic(open_set[k], goal_node))
            current_node = open_set[current_idx]

            if current_idx == (goal_x, goal_y):
                goal_node.parent_idx = current_node.parent_idx
                break

            del open_set[current_idx]
            closed_set[current_idx] = current_node

            for move in self.motion:
                new_node = self.Node(current_node.x + move[0], current_node.y + move[1], current_node.cost + move[2], current_idx)
                new_idx = (new_node.x, new_node.y)

                if not self.verify_node(new_node, obstacle_map, grid_x_max, grid_y_max): continue
                if new_idx in closed_set: continue

                if new_idx not in open_set or new_node.cost < open_set[new_idx].cost:
                    open_set[new_idx] = new_node

        path = []
        current_idx = (goal_x, goal_y)
        while current_idx != -1 and (current_idx in closed_set or current_idx in open_set):
            node = closed_set.get(current_idx, open_set.get(current_idx))
            path.append((self.calc_world_position(node.x), self.calc_world_position(node.y)))
            current_idx = node.parent_idx
        path.reverse()
        return path