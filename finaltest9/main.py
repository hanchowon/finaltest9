import heapq
import os
from flask import Flask, jsonify, request

app = Flask(__name__)


def run_astar(rows, cols, start, goal, obstacles):
    obs_set = set(tuple(p) for p in obstacles)
    sr, sc = start
    gr, gc = goal

    def h(r, c):
        return abs(r - gr) + abs(c - gc)

    open_heap = [(h(sr, sc), 0, sr, sc)]
    came_from = {}
    g_score = {(sr, sc): 0}
    visited = []
    frontier_set = {(sr, sc)}

    while open_heap:
        _, g, r, c = heapq.heappop(open_heap)
        frontier_set.discard((r, c))

        if (r, c) in visited:
            continue
        visited.append([r, c])

        if (r, c) == (gr, gc):
            path = []
            cur = (gr, gc)
            while cur in came_from:
                path.append([cur[0], cur[1]])
                cur = came_from[cur]
            path.append([sr, sc])
            path.reverse()
            return {
                "found": True,
                "path": path,
                "visited": visited,
                "frontier": [[x, y] for x, y in sorted(frontier_set)],
                "cost": len(path) - 1,
            }

        for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and (nr, nc) not in obs_set:
                ng = g + 1
                if ng < g_score.get((nr, nc), 10**9):
                    came_from[(nr, nc)] = (r, c)
                    g_score[(nr, nc)] = ng
                    heapq.heappush(open_heap, (ng + h(nr, nc), ng, nr, nc))
                    frontier_set.add((nr, nc))

    return {
        "found": False,
        "path": [],
        "visited": visited,
        "frontier": [[x, y] for x, y in sorted(frontier_set)],
        "cost": -1,
    }


@app.after_request
def add_cors(resp):
    resp.headers["Access-Control-Allow-Origin"] = "*"
    resp.headers["Access-Control-Allow-Headers"] = "Content-Type"
    resp.headers["Access-Control-Allow-Methods"] = "POST, OPTIONS"
    return resp


@app.route("/api/astar", methods=["POST", "OPTIONS"])
def api_astar():
    if request.method == "OPTIONS":
        return "", 204
    data = request.get_json(force=True, silent=True) or {}
    rows = int(data.get("rows", 15))
    cols = int(data.get("cols", 15))
    start = data.get("start", [0, 0])
    goal = data.get("goal", [rows - 1, cols - 1])
    obstacles = data.get("obstacles", [])
    result = run_astar(rows, cols, start, goal, obstacles)
    return jsonify(result)


if __name__ == "__main__":
    port = int(os.environ.get("PORT", 8080))
    app.run(host="0.0.0.0", port=port)
