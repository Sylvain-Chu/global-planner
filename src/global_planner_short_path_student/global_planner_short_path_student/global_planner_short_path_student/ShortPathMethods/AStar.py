__author__ = 'Jacques saraydaryan'

from global_planner_short_path_student.ShortPathMethods.AbstractShortPath import AbstractShortPath
import math
import rclpy
from visualization_msgs.msg import MarkerArray


# sys.path.append('../')


class AStar(AbstractShortPath):
    def __init__(self):
        print('')

    def goto(self, source, target, matrix, pub_marker, marker_container):
        prev = {}
        from queue import PriorityQueue

        self.logger.info('[A*] Start Processing')

        # Grid size
        height = len(matrix)
        width = len(matrix[0]) if height > 0 else 0

        # Helpers
        def in_bounds(x, y):
            return 0 <= x < width and 0 <= y < height

        def is_free(x, y):
            return matrix[y][x] != self.MAP_OBSTACLE_VALUE

        def heuristic(ax, ay, bx, by):
            # Euclidean distance as admissible heuristic on grid
            return math.hypot(bx - ax, by - ay)

        # Coordinates
        start = (int(source['x']), int(source['y']))
        goal = (int(target['x']), int(target['y']))

        # Data structures
        frontier = PriorityQueue()            # (f_score, (x, y))
        g_score = {}                          # (x, y) -> g
        closed = set()

        # Init
        g_score[start] = 0.0
        frontier.put((heuristic(*start, *goal), start))
        prev[f"{start[0]}_{start[1]}"] = None
        # Toolbox: créer une information visuelle en frontière (nœud source)
        # self.createFontierUnitMarkerPt({'x': x, 'y': y}, marker_container)
        self.createFontierUnitMarkerPt({'x': start[0], 'y': start[1]}, marker_container)
        # Toolbox: publier les informations visuelles
        # pub_marker.publish(marker_container)
        pub_marker.publish(marker_container)

        # 4-connected neighborhood moves
        directions = [(1, 0), (-1, 0), (0, 1), (0, -1)]

        while not frontier.empty():
            f_curr, u = frontier.get()
            if u in closed:
                continue
            closed.add(u)

            ux, uy = u
            # Toolbox: marquer le noeud comme exploré (closed)
            # self.createClosedMarkerPt(u, marker_container)
            self.createClosedMarkerPt({'x': ux, 'y': uy}, marker_container)

            # Goal reached
            if u == goal:
                self.logger.info('[A*] Target reached!')
                break

            for dx, dy in directions:
                vx, vy = ux + dx, uy + dy
                if not in_bounds(vx, vy):
                    continue
                if not is_free(vx, vy):
                    continue

                # Move cost: unit step on 4-neighborhood
                step = 1.0
                tentative_g = g_score.get(u, float('inf')) + step

                if tentative_g < g_score.get((vx, vy), float('inf')):
                    g_score[(vx, vy)] = tentative_g
                    prev[f"{vx}_{vy}"] = f"{ux}_{uy}"

                    f_next = tentative_g + heuristic(vx, vy, *goal)
                    frontier.put((f_next, (vx, vy)))
                    # Toolbox: ajouter en frontière le voisin sélectionné
                    # self.createFontierUnitMarkerPt(v, marker_container)
                    self.createFontierUnitMarkerPt({'x': vx, 'y': vy}, marker_container)

            # Toolbox: publier les informations visuelles
            # pub_marker.publish(marker_container)
            pub_marker.publish(marker_container)

        self.logger.info('[A*] Search finished.')
        pub_marker.publish(marker_container)

        return prev
