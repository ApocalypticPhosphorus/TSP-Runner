
import sys
import math
import time
from itertools import permutations
from copy import deepcopy

from PyQt6.QtCore import Qt, QPointF
from PyQt6.QtGui import QPainter, QPen, QColor
from PyQt6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QComboBox, QLabel, QFileDialog
)

# -----------------------------
# Geometry helpers
# -----------------------------

def distance(a: QPointF, b: QPointF) -> float:
    return math.hypot(a.x() - b.x(), a.y() - b.y())

def distance_sq(a: QPointF, b: QPointF) -> float:
    dx = a.x() - b.x()
    dy = a.y() - b.y()
    return dx * dx + dy * dy

def orientation(a, b, c):
    return (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x())

def tour_length(path):
    if len(path) < 2:
        return 0.0
    total = 0.0
    for i in range(len(path)):
        total += distance(path[i], path[(i + 1) % len(path)])
    return total

def point_to_segment_distance(p, a, b):
    ab = QPointF(b.x() - a.x(), b.y() - a.y())
    ap = QPointF(p.x() - a.x(), p.y() - a.y())
    ab_len_sq = ab.x() ** 2 + ab.y() ** 2
    if ab_len_sq == 0:
        return distance(p, a)
    t = max(0.0, min(1.0, (ap.x() * ab.x() + ap.y() * ab.y()) / ab_len_sq))
    proj = QPointF(a.x() + t * ab.x(), a.y() + t * ab.y())
    return distance(p, proj)

# -----------------------------
# TSPLIB loader
# -----------------------------

def load_tsp_coords(filename):
    coords = []
    with open(filename, "r") as f:
        in_section = False
        for line in f:
            line = line.strip()
            if line == "NODE_COORD_SECTION":
                in_section = True
                continue
            if line == "EOF":
                break
            if in_section:
                _, y, x = line.split()[:3]
                coords.append(QPointF(float(x), -float(y)))
    return coords

# -----------------------------
# Algorithms with step support
# -----------------------------

def tsp_bruteforce(points):
    best = None
    best_len = float("inf")
    for perm in permutations(points):
        l = tour_length(perm)
        if l < best_len:
            best_len = l
            best = list(perm)
    return best, []

def tsp_nearest_neighbor(points, start_index=0):
    if not points:
        return [], []
    steps = []
    unvisited = points[:]
    path = [unvisited.pop(start_index)]
    while unvisited:
        last = path[-1]
        nxt = min(unvisited, key=lambda p: distance(p, last))
        steps.append(("add_edge", last, nxt))
        path.append(nxt)
        unvisited.remove(nxt)
    return path, steps

def tsp_nearest_neighbor_multistart(points):
    best = None
    best_len = float("inf")
    best_steps = []
    for i in range(len(points)):
        path, steps = tsp_nearest_neighbor(points, i)
        l = tour_length(path)
        if l < best_len:
            best_len = l
            best = path
            best_steps = steps
    return best, best_steps

def jarvis_march(points):
    if len(points) < 3:
        return points[:], []

    steps = []
    hull = []

    start = min(points, key=lambda p: (p.x(), p.y()))
    point_on_hull = start

    while True:
        hull.append(point_on_hull)
        endpoint = points[0]

        for p in points[1:]:
            if endpoint == point_on_hull:
                endpoint = p
                continue
            cross = orientation(point_on_hull, endpoint, p)
            if cross < 0 or (cross == 0 and distance_sq(point_on_hull, p) > distance_sq(point_on_hull, endpoint)):
                endpoint = p

        steps.append(("add_edge", point_on_hull, endpoint))
        point_on_hull = endpoint
        if point_on_hull == start:
            break

    return hull, steps

def insert_point_at_closest_edge(point, polygon, steps):
    min_dist = float("inf")
    insert_idx = 0
    for i in range(len(polygon)):
        a = polygon[i]
        b = polygon[(i + 1) % len(polygon)]
        d = point_to_segment_distance(point, a, b)
        if d < min_dist:
            min_dist = d
            insert_idx = i + 1
            best_edge = (a, b)
    steps.append(("remove_edge", best_edge[0], best_edge[1]))
    steps.append(("add_edge", best_edge[0], point))
    steps.append(("add_edge", point, best_edge[1]))
    polygon.insert(insert_idx, point)

def convex_hull_tsp(points):
    hull, steps = jarvis_march(points)
    remaining = [p for p in points if p not in hull]
    #remaining.sort(key=lambda p: min(distance(p, h) for h in hull))
    for p in remaining:
        insert_point_at_closest_edge(p, hull, steps)
    return hull, steps

def repeated_hull_insertion(points):
    initial_hull, initial_steps = jarvis_march(points)

    remaining = [p for p in points if p not in initial_hull]
    final_hull = []
    final_steps = []
    while len(remaining) > 2:
        hull, steps = jarvis_march(remaining)
        remaining = [p for p in remaining if p not in hull]
        print(len(remaining))
        final_hull = final_hull + hull
        final_steps = final_steps + steps
    
    final_hull += remaining

    final_hull.reverse()

    for p in final_hull:
        insert_point_at_closest_edge(p, initial_hull, initial_steps)

    return final_hull, initial_steps

ALGORITHMS = {
    "Brute Force": tsp_bruteforce,
    "Nearest Neighbor": lambda pts: tsp_nearest_neighbor(pts, 0),
    "Nearest Neighbor (All Starts)": tsp_nearest_neighbor_multistart,
    "Convex Hull": jarvis_march,
    "Convex Hull + Insertion": convex_hull_tsp,
    "Repeated Convex Hull": repeated_hull_insertion
}

# -----------------------------
# Canvas widget
# -----------------------------

class TSPCanvas(QWidget):
    def __init__(self):
        super().__init__()
        self.points = []
        self.edges = []
        self.drag_point = None
        self.setMinimumSize(800, 600)

    def clear(self):
        self.points.clear()
        self.edges.clear()
        self.update()

    def mousePressEvent(self, e):
        pos = QPointF(e.position())
        if e.button() == Qt.MouseButton.LeftButton:
            for p in self.points:
                if distance(p, pos) < 8:
                    self.drag_point = p
                    return
            self.points.append(pos)
            self.update()
        elif e.button() == Qt.MouseButton.RightButton:
            self.points = [p for p in self.points if distance(p, pos) > 8]
            self.update()

    def mouseMoveEvent(self, e):
        if self.drag_point:
            self.drag_point.setX(e.position().x())
            self.drag_point.setY(e.position().y())
            self.update()

    def mouseReleaseEvent(self, e):
        self.drag_point = None

    def paintEvent(self, _):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        painter.setPen(QPen(QColor("cyan"), 2))
        for a, b in self.edges:
            painter.drawLine(a, b)

        painter.setPen(QPen(QColor("white"), 2))
        for p in self.points:
            painter.drawEllipse(p, 5, 5)

# -----------------------------
# Main window
# -----------------------------

class MainWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("TSP Research Tool")

        self.canvas = TSPCanvas()
        self.algorithm_box = QComboBox()
        self.algorithm_box.addItems(ALGORITHMS.keys())
        self.info_label = QLabel()

        solve_btn = QPushButton("Solve")
        step_fwd_btn = QPushButton("Step Forward")
        step_back_btn = QPushButton("Step Back")
        clear_btn = QPushButton("Clear")
        load_btn = QPushButton("Load TSPLIB")
        solve_all_btn = QPushButton("Skip to End")


        solve_btn.clicked.connect(self.solve)
        step_fwd_btn.clicked.connect(self.step_forward)
        step_back_btn.clicked.connect(self.step_backward)
        clear_btn.clicked.connect(self.clear)
        load_btn.clicked.connect(self.load_tsp)
        solve_all_btn.clicked.connect(self.step_to_end)

        top = QHBoxLayout()
        top.addWidget(self.algorithm_box)
        top.addWidget(load_btn)
        top.addWidget(solve_btn)
        top.addWidget(step_back_btn)
        top.addWidget(step_fwd_btn)
        top.addWidget(solve_all_btn)
        top.addWidget(clear_btn)
        
        layout = QVBoxLayout(self)
        layout.addLayout(top)
        layout.addWidget(self.canvas)
        layout.addWidget(self.info_label)
        
        self.steps = []
        self.step_index = 0
        self.final_path = []

        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)


    def keyPressEvent(self, event):
        if event.key() == Qt.Key.Key_A:
            self.step_backward()
        elif event.key() == Qt.Key.Key_D:
            self.step_forward()
        else:
            print(f"Key pressed: {event.text()}") # event.text() gives the string representati

    def clear(self):
        self.canvas.clear()
        self.steps.clear()
        self.step_index = 0
        self.final_path.clear()
        self.info_label.setText("")

    def load_tsp(self):
        path, _ = QFileDialog.getOpenFileName(self, "Load TSPLIB", "", "*.tsp")
        if not path:
            return
        world = load_tsp_coords(path)

        min_x = min(p.x() for p in world)
        min_y = min(p.y() for p in world)
        max_x = max(p.x() for p in world)
        max_y = max(p.y() for p in world)

        w, h = self.canvas.width(), self.canvas.height()
        if max_x - min_x == 0:
            scale = 1
        elif max_y - min_y == 0:
            scale = 1
        else:
            scale = min(w / (max_x - min_x), h / (max_y - min_y)) * 0.9

        self.canvas.points = [
            QPointF(
                (p.x() - min_x) * scale + 20,
                (p.y() - min_y) * scale + 20
            )
            for p in world
        ]
        self.canvas.update()

    def solve(self):
        algo = ALGORITHMS[self.algorithm_box.currentText()]

        self.canvas.edges.clear()
        self.steps.clear()
        self.step_index = 0
        self.final_path.clear()

        start = time.perf_counter()
        path, steps = algo(self.canvas.points)
        elapsed = time.perf_counter() - start

        self.steps = steps
        self.final_path = path

        self.info_label.setText(
            f"Time: {elapsed:.6f}s | Path length: {tour_length(path):.2f}"
        )

        self.canvas.update()
    
    def step_forward(self):
        if self.step_index >= len(self.steps):
            return

        action, a, b = self.steps[self.step_index]

        if action == "add_edge":
            self.canvas.edges.append((a, b))
        elif action == "remove_edge":
            self.canvas.edges = [
                e for e in self.canvas.edges
                if not (e[0] == a and e[1] == b or e[0] == b and e[1] == a)
            ]

        self.step_index += 1

        if self.step_index == len(self.steps) and self.final_path:
            # Close the final tour
            self.canvas.edges.clear()
            for i in range(len(self.final_path)):
                self.canvas.edges.append(
                    (self.final_path[i],
                     self.final_path[(i + 1) % len(self.final_path)])
                )

        self.canvas.update()
    
    def step_backward(self):
        if self.step_index == 0:
            return

        self.step_index -= 1
        action, a, b = self.steps[self.step_index]

        if action == "add_edge":
            self.canvas.edges = [
                e for e in self.canvas.edges
                if not (e[0] == a and e[1] == b or e[0] == b and e[1] == a)
            ]
        elif action == "remove_edge":
            self.canvas.edges.append((a, b))

        self.canvas.update()
    
    def step_to_end(self):
        if not self.steps:
            print("no steps")
            self.canvas.edges.clear()
            for i in range(len(self.final_path)):
                self.canvas.edges.append(
                    (self.final_path[i],
                    self.final_path[(i + 1) % len(self.final_path)])
                )

            self.canvas.update()
            return

        # Apply all remaining steps
        while self.step_index < len(self.steps):
            action, a, b = self.steps[self.step_index]

            if action == "add_edge":
                self.canvas.edges.append((a, b))
            elif action == "remove_edge":
                self.canvas.edges = [
                    e for e in self.canvas.edges
                    if not (e[0] == a and e[1] == b or e[0] == b and e[1] == a)
                ]

            self.step_index += 1

        # Draw final closed tour
        self.canvas.edges.clear()
        for i in range(len(self.final_path)):
            self.canvas.edges.append(
                (self.final_path[i],
                self.final_path[(i + 1) % len(self.final_path)])
            )

        self.canvas.update()

# -----------------------------
# Run
# -----------------------------

if __name__ == "__main__":
    app = QApplication(sys.argv)
    w = MainWindow()
    w.show()
    sys.exit(app.exec())