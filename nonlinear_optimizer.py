# -*- coding: utf-8 -*-
"""Convex nonlinear route-flow optimizer (Frank-Wolfe), dependency-light.

Model: minimize F(x)=L(x)+alpha*Q(x)^2/L_ref over the convex hull of
feasible s-t paths. x_e is the (possibly fractional) edge-flow variable,
L=sum(length_e*x_e), Q=sum(exposure_e*x_e). The squared aggregate exposure
makes the objective genuinely nonlinear and convex. Each linearized subproblem
is solved by a shortest-path oracle. The displayed route is the best feasible
whole path generated during the iterations; the flow relaxation and its gap are
reported separately so they are not confused with an integer-optimality proof.
"""
from __future__ import annotations
import math
import networkx as nx


def _edge_exposure(net, u, v, data, zones, avoid_radius, avoid_weight):
    if not zones and avoid_radius <= 0:
        return 0.0
    a, b = net.coords[u], net.coords[v]
    mid = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0)
    length = max(0.001, float(data.get("length", 0.001)))
    risk = 0.0
    for z in zones:
        d = net_distance(net, mid, (float(z["lat"]), float(z["lon"])))
        radius = max(1.0, float(z.get("radius", 1.0)))
        weight = max(0.0, float(z.get("weight", 0.0)))
        risk += weight / (1.0 + (d / radius) ** 2)
        if avoid_radius > 0 and d < avoid_radius:
            risk += max(0.0, avoid_weight) * ((avoid_radius - d) / avoid_radius) ** 2
    return length * risk


def net_distance(net, a, b):
    earth = 6371000.0
    p1, p2 = math.radians(a[0]), math.radians(b[0])
    dp, dl = math.radians(b[0] - a[0]), math.radians(b[1] - a[1])
    h = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * earth * math.asin(min(1.0, math.sqrt(h)))


def evaluate_path(net, path, zones=None, alpha=1.0, avoid_radius=0.0, avoid_weight=0.0):
    """Evaluate one complete path with exactly the nonlinear model used by FW."""
    zones = zones or []
    alpha = max(0.0, float(alpha))
    lengths, exposures = [], []
    for u, v in zip(path, path[1:]):
        data = net.g[u][v]
        lengths.append(max(0.001, float(data.get("length", 0.001))))
        exposures.append(_edge_exposure(net, u, v, data, zones, avoid_radius, avoid_weight))
    L, Q = sum(lengths), sum(exposures)
    scale = getattr(net, "reference_length", 1000.0)
    return {"distance_m": L, "exposure": Q, "objective": L + alpha * Q * Q / scale}


def optimize_nonlinear(net, start, finish, zones=None, alpha=1.0,
                       avoid_radius=0.0, avoid_weight=0.0,
                       max_iterations=80, tolerance=1e-5):
    """Return best feasible route plus Frank-Wolfe relaxation diagnostics."""
    zones = zones or []
    alpha = max(0.0, float(alpha))
    avoid_radius = max(0.0, float(avoid_radius))
    avoid_weight = max(0.0, float(avoid_weight))
    s, t = net.nearest(start), net.nearest(finish)
    graph = net.g
    # With no penalty zones (or alpha=0), the objective is pure distance.
    # Solve it once instead of running Frank-Wolfe over a huge graph.
    if not zones or alpha <= 0:
        distance, path = nx.bidirectional_dijkstra(graph, s, t, weight="length")
        distance = sum(max(0.001, float(graph[u][v].get("length", 0.001)))
                       for u, v in zip(path, path[1:]))
        metrics = evaluate_path(net, path, zones, alpha, avoid_radius, avoid_weight)
        route = {"nodes": path, "coords": [net.coords[n] for n in path],
                 **metrics, "node_count": len(path), "method": "nonlinear_fw",
                 "iterations": 0, "relaxation_objective": metrics["objective"],
                 "frank_wolfe_gap": 0.0, "converged": True,
                 "model": "F(x)=L(x)+alpha*Q(x)^2/L_ref"}
        return route, [metrics["objective"]], [0.0]
    edges = list(graph.edges(data=True))
    if not edges:
        raise ValueError("Дорожный граф пуст.")

    length = {}
    exposure = {}
    for u, v, data in edges:
        key = (u, v)
        length[key] = max(0.001, float(data.get("length", 0.001)))
        exposure[key] = _edge_exposure(net, u, v, data, zones, avoid_radius, avoid_weight)

    # A stable scale keeps the nonlinear term numerically comparable to metres.
    reference_length = getattr(net, "reference_length",
                               max(1000.0, sum(length.values()) / max(1, len(length))))

    def path_edges(path):
        return list(zip(path, path[1:]))

    def totals(path_or_flow):
        if isinstance(path_or_flow, dict):
            L = sum(length[e] * amount for e, amount in path_or_flow.items())
            Q = sum(exposure[e] * amount for e, amount in path_or_flow.items())
        else:
            es = path_edges(path_or_flow)
            L = sum(length[e] for e in es)
            Q = sum(exposure[e] for e in es)
        return L, Q

    def objective(L, Q):
        return L + alpha * Q * Q / reference_length

    def route_result(path, method="nonlinear_fw"):
        L, Q = totals(path)
        return {"nodes": path, "coords": [net.coords[n] for n in path],
                "distance_m": L, "objective": objective(L, Q),
                "exposure": Q, "node_count": len(path), "method": method}

    # Initial feasible point: shortest-distance path.
    initial = nx.shortest_path(graph, s, t, weight=lambda u, v, d: length[(u, v)])
    x = {}
    for e in path_edges(initial):
        x[e] = 1.0
    current_path = initial
    best_route = route_result(initial)
    Lx, Qx = totals(x)
    history = [objective(Lx, Qx)]
    gaps = []
    converged = False

    for iteration in range(1, max_iterations + 1):
        factor = (2.0 * alpha * Qx / reference_length) if alpha else 0.0
        # Linear minimization oracle: minimize the gradient over all s-t paths.
        def gradient_cost(u, v, data):
            return length[(u, v)] + factor * exposure[(u, v)]
        oracle_path = nx.shortest_path(graph, s, t, weight=gradient_cost)
        y = {}
        for e in path_edges(oracle_path):
            y[e] = 1.0
        Ly, Qy = totals(y)
        grad_dot_direction = (Ly - Lx) + factor * (Qy - Qx)
        gap = max(0.0, -grad_dot_direction)
        gaps.append(gap)

        # Exact line search for the one-dimensional convex quadratic.
        dL, dQ = Ly - Lx, Qy - Qx
        curvature = alpha * dQ * dQ / reference_length
        if curvature > 1e-18:
            gamma = -(dL + 2.0 * alpha * Qx * dQ / reference_length) / (2.0 * curvature)
            gamma = min(1.0, max(0.0, gamma))
        else:
            gamma = 1.0 if dL + factor * dQ < 0 else 0.0

        if gamma > 0:
            keys = set(x) | set(y)
            x = {e: (1.0 - gamma) * x.get(e, 0.0) + gamma * y.get(e, 0.0)
                 for e in keys}
            x = {e: value for e, value in x.items() if value > 1e-12}
            Lx, Qx = totals(x)
        history.append(objective(Lx, Qx))

        candidate = route_result(oracle_path)
        if candidate["objective"] < best_route["objective"]:
            best_route = candidate
        if gap <= tolerance * max(1.0, abs(objective(Lx, Qx))):
            converged = True
            break

    best_route.update({"iterations": len(history) - 1,
                       "relaxation_objective": objective(Lx, Qx),
                       "frank_wolfe_gap": gaps[-1] if gaps else 0.0,
                       "converged": converged,
                       "model": "F(x)=L(x)+alpha*Q(x)^2/L_ref"})
    return best_route, history, gaps


def generate_alternatives(net, start, finish, zones=None, alpha=1.0,
                          avoid_radius=0.0, avoid_weight=0.0, count=5,
                          max_distance_m=0.0, candidate_limit=None):
    """Generate distinct simple s-t paths, then rank them by the exact nonlinear objective.

    Yen's k-shortest-simple-path generator uses an additive proxy only to produce
    candidates. Every returned candidate is re-evaluated with F=L+alpha*Q^2/L_ref.
    The proxy ranking is never reported as the nonlinear objective.
    """
    if count <= 0:
        return []
    zones = zones or []
    s, t = net.nearest(start), net.nearest(finish)
    graph = net.g
    if graph.number_of_edges() == 0:
        raise ValueError("Дорожный граф пуст.")
    alpha = max(0.0, float(alpha))
    # Avoid materializing every graph edge in RAM for the common no-penalty case.
    scale = getattr(net, "reference_length", 1000.0)
    has_penalties = bool(zones) and (alpha > 0 or avoid_radius > 0)
    exposure = ({(u, v): _edge_exposure(net, u, v, d, zones, avoid_radius, avoid_weight)
                 for u, v, d in graph.edges(data=True)} if has_penalties else {})
    def proxy(u, v, data):
        length = max(0.001, float(data.get("length", 0.001)))
        return length + alpha * exposure.get((u, v), 0.0) / max(1.0, scale)

    if candidate_limit is None:
        candidate_limit = max(30, count * 12)
    results, seen = [], set()
    if max_distance_m <= 0:
        max_distance_m = float("inf")
    try:
        paths = nx.shortest_simple_paths(graph, s, t, weight=proxy)
        for path in paths:
            key = tuple(path)
            if key in seen:
                continue
            seen.add(key)
            metrics = evaluate_path(net, path, zones, alpha, avoid_radius, avoid_weight)
            if metrics["distance_m"] <= max_distance_m:
                results.append({"nodes": path, "coords": [net.coords[n] for n in path],
                                **metrics, "node_count": len(path), "method": "nonlinear_alternative"})
            if len(seen) >= candidate_limit:
                break
            if len(results) >= count and len(seen) >= max(count * 3, 10):
                break
    except (nx.NetworkXNoPath, nx.NodeNotFound):
        return []
    results.sort(key=lambda r: (r["objective"], r["distance_m"], r["node_count"]))
    return results[:count]
