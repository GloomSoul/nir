import unittest
import networkx as nx
from nonlinear_optimizer import optimize_nonlinear, evaluate_path, generate_alternatives

class FakeNetwork:
    def __init__(self):
        self.g = nx.DiGraph()
        self.coords = {
            's': (0.0, 0.0), 'm': (0.0, 0.01), 't': (0.0, 0.02),
            'u': (0.01, 0.0), 'v': (0.01, 0.01), 'w': (0.01, 0.02),
        }
        for n, (lat, lon) in self.coords.items():
            self.g.add_node(n, lat=lat, lon=lon)
        # Short central corridor and a longer northern detour.
        for a, b, length in [('s','m',1000),('m','t',1000),
                             ('s','u',1300),('u','v',1000),('v','w',1000),('w','t',1300)]:
            self.g.add_edge(a,b,length=length)
    def nearest(self, p):
        return min(self.coords, key=lambda n: (self.coords[n][0]-p[0])**2 + (self.coords[n][1]-p[1])**2)

class NonlinearOptimizerTests(unittest.TestCase):
    def setUp(self):
        self.net = FakeNetwork()
        self.start, self.finish = self.net.coords['s'], self.net.coords['t']

    def test_zero_alpha_returns_shortest_distance_path(self):
        route, history, gaps = optimize_nonlinear(self.net, self.start, self.finish, alpha=0)
        self.assertEqual(route['nodes'], ['s','m','t'])
        self.assertTrue(all(b <= a + 1e-8 for a,b in zip(history, history[1:])))

    def test_nonlinear_model_prefers_lower_exposure_detour(self):
        zone = [{'lat':0.0, 'lon':0.01, 'radius':700, 'weight':20}]
        short, _, _ = optimize_nonlinear(self.net, self.start, self.finish, zones=zone, alpha=0)
        safer, history, gaps = optimize_nonlinear(self.net, self.start, self.finish, zones=zone, alpha=100)
        self.assertEqual(short['nodes'], ['s','m','t'])
        self.assertGreater(safer['exposure'], 0)
        self.assertLess(safer['exposure'], short['exposure'])
        self.assertTrue(all(b <= a + 1e-7 for a,b in zip(history, history[1:])))
        self.assertGreaterEqual(safer['frank_wolfe_gap'], 0)

    def test_evaluate_path_matches_optimizer_result(self):
        route, _, _ = optimize_nonlinear(self.net, self.start, self.finish, alpha=2)
        metrics = evaluate_path(self.net, route['nodes'], alpha=2)
        self.assertAlmostEqual(metrics['objective'], route['objective'], places=6)

    def test_alternatives_are_distinct_and_ranked_by_common_objective(self):
        routes = generate_alternatives(self.net, self.start, self.finish, alpha=0, count=5)
        keys = [tuple(r["nodes"]) for r in routes]
        self.assertEqual(len(keys), len(set(keys)))
        self.assertEqual(routes[0]["nodes"], ["s", "m", "t"])
        self.assertTrue(all(routes[i]["objective"] <= routes[i+1]["objective"]
                            for i in range(len(routes)-1)))

    def test_alternatives_obey_maximum_distance(self):
        routes = generate_alternatives(self.net, self.start, self.finish, alpha=0,
                                       count=5, max_distance_m=2500)
        self.assertTrue(routes)
        self.assertTrue(all(r["distance_m"] <= 2500 for r in routes))

if __name__ == '__main__':
    unittest.main(verbosity=2)
