// 복도 전용 A* 탐색 알고리즘
(function () {
  function pointOf(node) {
    // [안전 장치 1] 노드가 삭제되었거나 좌표가 없어도 크래시 방지
    const p = window.SIM_MAP.sensors?.[node] || window.SIM_MAP.exits?.[node];
    return p || { x: 0, y: 0 }; 
  }

  function routeKey(a, b) {
    return [a, b].sort().join("|");
  }

  function routePoints(a, b) {
    const custom = window.SIM_MAP.corridorRoutes?.[routeKey(a, b)];
    const pa = pointOf(a);
    const pb = pointOf(b);

    if (!custom) return [pa, pb];

    const first = custom[0];
    
    // [안전 장치 2] 커스텀 경로 좌표나 시작 좌표(x)가 없는 경우 안전하게 원본 반환
    if (!first || first.x === undefined || pa.x === undefined) {
      return custom;
    }

    const forward =
      Math.hypot(first.x - pa.x, first.y - pa.y) < 0.01;

    return forward ? custom : [...custom].reverse();
  }

  function polylineDistance(points) {
    let total = 0;
    if (!points) return 0;
    
    for (let i = 1; i < points.length; i++) {
      // [안전 장치 3] points 배열 안의 점들이 유효한지 꼼꼼히 확인
      if (points[i] && points[i - 1] && points[i].x !== undefined && points[i - 1].x !== undefined) {
        total += Math.hypot(
          points[i].x - points[i - 1].x,
          points[i].y - points[i - 1].y
        ) / 10;
      }
    }
    return total;
  }

  function distance(a, b) {
    return polylineDistance(routePoints(a, b));
  }

  function buildGraph() {
    const graph = {};
    const add = (a, b) => {
      // [핵심] E4와 연결되는 길은 그래프에 아예 생성하지 않음!
      if (a === "E4" || b === "E4") return;

      graph[a] ||= [];
      graph[a].push({ node: b, distance: distance(a, b) });
    };

    window.SIM_MAP.edges.forEach(([a, b]) => {
      add(a, b);
      add(b, a);
    });

    return graph;
  }

  const graph = buildGraph();

  function heuristic(node, goal) {
    const a = pointOf(node);
    const b = pointOf(goal);
    // [안전 장치 4] 혹시라도 좌표 계산을 못 하면 0으로 넘김
    if (!a || !b || a.x === undefined || b.x === undefined) return 0;
    
    return Math.hypot(a.x - b.x, a.y - b.y) / 10;
  }

  function reconstruct(cameFrom, current) {
    const path = [current];
    while (cameFrom[current]) {
      current = cameFrom[current];
      path.unshift(current);
    }
    return path;
  }

  function aStar(start, goal, risks) {
    const open = new Set([start]);
    const cameFrom = {};
    const g = { [start]: 0 };
    const f = { [start]: heuristic(start, goal) };

    while (open.size > 0) {
      let current = [...open].reduce((best, node) =>
        (f[node] ?? Infinity) < (f[best] ?? Infinity) ? node : best
      );

      if (current === goal) {
        return { path: reconstruct(cameFrom, current), cost: g[current] };
      }

      open.delete(current);

      for (const edge of graph[current] || []) {
        const next = edge.node;
        const risk = next.startsWith("S") ? Number(risks[next] || 0) : 0;

        if (risk >= 95 && next !== start) continue;

        const riskCost = Math.pow(risk / 32, 2);
        const tentative =
          (g[current] ?? Infinity) + edge.distance + riskCost;

        if (tentative < (g[next] ?? Infinity)) {
          cameFrom[next] = current;
          g[next] = tentative;
          f[next] = tentative + heuristic(next, goal);
          open.add(next);
        }
      }
    }

    return null;
  }

  function findSafestExit(start, risks) {
    const results = Object.keys(window.SIM_MAP.exits)
      // [핵심] 탐색할 최종 탈출구 목록에서 E4를 완전히 제외!
      .filter(exit => exit !== "E4")
      .map(exit => ({ exit, result: aStar(start, exit, risks) }))
      .filter(item => item.result);

    if (!results.length) return null;

    results.sort((a, b) => a.result.cost - b.result.cost);
    return { exit: results[0].exit, ...results[0].result };
  }

  function expandPath(path) {
    if (!path || path.length < 2) return [];

    const result = [];

    for (let i = 1; i < path.length; i++) {
      const segment = routePoints(path[i - 1], path[i]);
      // [안전 장치 5] 화면에 그릴 좌표 배열에 undefined가 섞이지 않도록 완벽히 걸러냄
      const validSegment = (segment || []).filter(p => p && p.x !== undefined);
      
      if (i > 1 && validSegment.length > 0) validSegment.shift();
      result.push(...validSegment);
    }

    return result;
  }

  function graphDistances(start) {
    const distances = { [start]: 0 };
    const queue = [start];

    while (queue.length) {
      const current = queue.shift();

      for (const edge of graph[current] || []) {
        if (!edge.node.startsWith("S")) continue;

        if (distances[edge.node] === undefined) {
          distances[edge.node] = distances[current] + 1;
          queue.push(edge.node);
        }
      }
    }

    return distances;
  }

  window.PathFinder = {
    findSafestExit,
    graphDistances,
    expandPath,
    routePoints
  };
})();
