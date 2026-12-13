# -*- coding: utf-8 -*-
"""Моделирование работы нелинейного программирования в задачах поиска оптимального маршрута."""
from __future__ import annotations
import math, os, pickle, sys

if sys.version_info[:2] != (3, 11):
    raise SystemExit(f"Требуется Python 3.11.x (рекомендуется 3.11.9). Сейчас: {sys.version.split()[0]}")
try:
    import osmium
    import networkx as nx
except ImportError as exc:
    raise SystemExit("Не установлены зависимости osmium/networkx.") from exc

EARTH = 6371000.0
HIGHWAYS = {"motorway","motorway_link","trunk","trunk_link","primary","primary_link","secondary","secondary_link","tertiary","tertiary_link","unclassified","residential","living_street","service","road","track"}
COLORS = ["#1976d2", "#e67e22", "#239b56", "#8e44ad", "#c0392b"]

def haversine(a, b):
    p1, p2 = math.radians(a[0]), math.radians(b[0])
    dp, dl = math.radians(b[0]-a[0]), math.radians(b[1]-a[1])
    h = math.sin(dp/2)**2 + math.cos(p1)*math.cos(p2)*math.sin(dl/2)**2
    return 2*EARTH*math.asin(min(1, math.sqrt(h)))

class OSMBuilder(osmium.SimpleHandler):
    """Reads routable roads plus closed-way land-cover features from local OSM PBF."""
    def __init__(self):
        super().__init__()
        self.coords = {}; self.ways = []; self.features = []; self.graph = nx.DiGraph()
        self.street_geometries = []
    def node(self, n):
        if n.location.valid(): self.coords[n.id] = (n.location.lat, n.location.lon)
    def way(self, w):
        t = w.tags
        refs = [nd.ref for nd in w.nodes]
        if len(refs) < 2: return
        # Collect common closed-way polygons. Relation-only multipolygons are not
        # assembled here; this keeps memory and parsing time predictable.
        if refs[0] == refs[-1] and len(refs) >= 4:
            kind = None
            if t.get("building") and t.get("building") != "no": kind = "building"
            elif t.get("natural") in {"water", "wood", "wetland", "scrub", "heath"}: kind = t.get("natural")
            elif t.get("waterway") in {"riverbank", "dock", "canal"}: kind = "water"
            elif t.get("landuse") in {"forest", "grass", "meadow", "farmland", "residential", "industrial", "recreation_ground", "cemetery"}: kind = t.get("landuse")
            elif t.get("leisure") in {"park", "garden", "nature_reserve", "golf_course", "playground"}: kind = t.get("leisure")
            if kind and len(self.features) < 16000:
                pts = [self.coords.get(r) for r in refs]
                if all(pts) and len(pts) <= 500: self.features.append((kind, pts))
        if t.get("highway") not in HIGHWAYS or t.get("access") in {"no","private"} or t.get("motor_vehicle") in {"no","private"}: return
        road_name = t.get("name") or t.get("ref")
        if road_name and len(self.street_geometries) < 50000 and len(refs) <= 5000:
            pts = [self.coords.get(r) for r in refs]
            if len(pts) >= 2 and all(pts):
                self.street_geometries.append((road_name, pts))
        if len(refs) > 1: self.ways.append((refs, t.get("oneway","no"), t.get("highway","road")))
    def finish(self):
        for refs, oneway, kind in self.ways:
            refs = [r for r in refs if r in self.coords]
            for a,b in zip(refs, refs[1:]):
                if a == b: continue
                d = haversine(self.coords[a], self.coords[b])
                self.graph.add_node(a, lat=self.coords[a][0], lon=self.coords[a][1])
                self.graph.add_node(b, lat=self.coords[b][0], lon=self.coords[b][1])
                edge = {"length": d, "highway": kind}
                if oneway == "-1": self.graph.add_edge(b,a,**edge)
                else:
                    self.graph.add_edge(a,b,**edge)
                    if oneway not in {"yes","1","true"}: self.graph.add_edge(b,a,**edge)
        self.ways.clear()

class RoadNetwork:
    def __init__(self, filename):
        # Локальный кэш ускоряет повторную загрузку одного и того же PBF.
        # Ключ включает размер и время изменения исходного файла.
        cache_file = filename + ".routecache.pkl"
        try:
            st = os.stat(filename)
            cache_key = (os.path.abspath(filename), st.st_size, st.st_mtime_ns, 4)
        except OSError:
            cache_key = None
        cached = None
        if cache_key and os.path.isfile(cache_file):
            try:
                with open(cache_file, "rb") as f:
                    payload = pickle.load(f)
                if isinstance(payload, dict) and payload.get("key") == cache_key:
                    cached = payload
            except Exception:
                cached = None

        if cached is not None:
            self.g = cached["graph"]
            self.features = cached.get("features", [])
            self.street_geometries = cached.get("streets", [])
            self.cache_used = True
        else:
            b = OSMBuilder()
            b.apply_file(filename, locations=True, idx="flex_mem")
            b.finish()
            if not b.graph.number_of_edges():
                raise ValueError("В PBF не найдены подходящие дорожные сегменты.")
            self.g = b.graph
            self.features = b.features
            self.street_geometries = b.street_geometries
            self.cache_used = False
            if cache_key:
                try:
                    temp_cache = cache_file + ".tmp"
                    with open(temp_cache, "wb") as f:
                        pickle.dump({
                            "key": cache_key, "graph": self.g,
                            "features": self.features, "streets": self.street_geometries
                        }, f, protocol=pickle.HIGHEST_PROTOCOL)
                    os.replace(temp_cache, cache_file)
                except OSError:
                    try:
                        if os.path.exists(temp_cache): os.remove(temp_cache)
                    except OSError:
                        pass

        # Старый кэш совместим: ограничиваем только слой визуальных полигонов,
        # не заставляя пользователя повторно разбирать большой PBF-файл.
        self.features = [(kind, pts) for kind, pts in self.features
                         if len(pts) <= 500][:16000]
        if not self.g.number_of_edges():
            raise ValueError("В кэше или PBF не найдены подходящие дорожные сегменты.")
        self.street_names = sorted({name for name, _ in self.street_geometries}, key=str.casefold)
        self.coords = {n:(d["lat"],d["lon"]) for n,d in self.g.nodes(data=True)}
        self.ids = list(self.g.nodes)
        self.bounds = (min(p[0] for p in self.coords.values()), max(p[0] for p in self.coords.values()), min(p[1] for p in self.coords.values()), max(p[1] for p in self.coords.values()))
        # Separate feature buckets: only polygons near the current viewport are queried.
        self.feature_grid = {}; self.feature_grid_size = 48
        lat0, lat1, lon0, lon1 = self.bounds
        self._feature_lat_span=max(1e-12,lat1-lat0); self._feature_lon_span=max(1e-12,lon1-lon0)
        for fi, (kind, pts) in enumerate(self.features):
            ys=[p[0] for p in pts]; xs=[p[1] for p in pts]
            gx0=max(0,min(47,int((min(xs)-lon0)/self._feature_lon_span*48))); gx1=max(0,min(47,int((max(xs)-lon0)/self._feature_lon_span*48)))
            gy0=max(0,min(47,int((min(ys)-lat0)/self._feature_lat_span*48))); gy1=max(0,min(47,int((max(ys)-lat0)/self._feature_lat_span*48)))
            # Avoid pathological huge polygons occupying every bucket.
            if (gx1-gx0+1)*(gy1-gy0+1)>180: continue
            for gy in range(gy0,gy1+1):
                for gx in range(gx0,gx1+1): self.feature_grid.setdefault((gx,gy),[]).append(fi)
        # Индекс отрисовки: дороги заранее раскладываются по географической сетке.
        # Благодаря этому при масштабировании не приходится перебирать весь граф.
        # Отдельный облегчённый индекс только для изображения карты. Граф маршрутизации
        # остаётся полным; визуальный индекс ограничен, чтобы не расходовать всю RAM.
        self.render_grid_size = 32
        self.render_grid = {}
        self.render_segments = []
        lat0, lat1, lon0, lon1 = self.bounds
        self._render_lat_span = max(1e-12, lat1-lat0)
        self._render_lon_span = max(1e-12, lon1-lon0)
        seen = set()
        for u, v in self.g.edges():
            if len(self.render_segments) >= 180000:
                break
            key = (u, v) if repr(u) < repr(v) else (v, u)
            if key in seen: continue
            seen.add(key)
            idx = len(self.render_segments)
            self.render_segments.append((u, v))
            a, b = self.coords[u], self.coords[v]
            x0 = max(0, min(31, int((min(a[1],b[1])-lon0)/self._render_lon_span*32)))
            x1 = max(0, min(31, int((max(a[1],b[1])-lon0)/self._render_lon_span*32)))
            y0 = max(0, min(31, int((min(a[0],b[0])-lat0)/self._render_lat_span*32)))
            y1 = max(0, min(31, int((max(a[0],b[0])-lat0)/self._render_lat_span*32)))
            # Соседние точки обычно занимают 1–2 ячейки; длинные сегменты
            # индексируем по центру, не размножая ссылки на десятки ячеек.
            if (x1-x0+1)*(y1-y0+1) > 9:
                gx=(x0+x1)//2; gy=(y0+y1)//2
                self.render_grid.setdefault((gx,gy), []).append(idx)
            else:
                for gy in range(y0, y1+1):
                    for gx in range(x0, x1+1):
                        self.render_grid.setdefault((gx,gy), []).append(idx)
    def visible_render_segments(self, bounds):
        # bounds = (min_lat, max_lat, min_lon, max_lon)
        lat0, lat1, lon0, lon1 = self.bounds
        a,b,c,d = bounds
        a,b = max(lat0,min(a,b)), min(lat1,max(a,b))
        c,d = max(lon0,min(c,d)), min(lon1,max(c,d))
        if a>b or c>d: return []
        gx0=max(0,min(31,int((c-lon0)/self._render_lon_span*32))); gx1=max(0,min(31,int((d-lon0)/self._render_lon_span*32)))
        gy0=max(0,min(31,int((a-lat0)/self._render_lat_span*32))); gy1=max(0,min(31,int((b-lat0)/self._render_lat_span*32)))
        ids=set()
        for gy in range(gy0,gy1+1):
            for gx in range(gx0,gx1+1): ids.update(self.render_grid.get((gx,gy),()))
        return [self.render_segments[i] for i in ids]
    def visible_features(self, bounds):
        a,b,c,d=bounds; lat0,lat1,lon0,lon1=self.bounds
        a,b=max(lat0,min(a,b)),min(lat1,max(a,b)); c,d=max(lon0,min(c,d)),min(lon1,max(c,d))
        if a>b or c>d:return []
        gx0=max(0,min(47,int((c-lon0)/self._feature_lon_span*48))); gx1=max(0,min(47,int((d-lon0)/self._feature_lon_span*48)))
        gy0=max(0,min(47,int((a-lat0)/self._feature_lat_span*48))); gy1=max(0,min(47,int((b-lat0)/self._feature_lat_span*48)))
        ids=set()
        for gy in range(gy0,gy1+1):
            for gx in range(gx0,gx1+1): ids.update(self.feature_grid.get((gx,gy),()))
        return [self.features[i] for i in ids]
    def nearest(self, p): return min(self.ids, key=lambda n: haversine(p,self.coords[n]))
    def edge_cost(self, u, v, data, zones, alpha, avoid_radius, avoid_weight):
        mid = ((self.coords[u][0]+self.coords[v][0])/2,(self.coords[u][1]+self.coords[v][1])/2)
        penalty = 0.0
        for z in zones:
            d = haversine(mid,(z["lat"],z["lon"]))
            # Smooth nonlinear penalty, strongest at zone centre and decaying with distance.
            penalty += z["weight"] / (1.0 + (d/max(1.0,z["radius"]))**2)
        # Optional soft constraint for proximity to restricted areas.
        if avoid_radius > 0:
            for z in zones:
                d = haversine(mid,(z["lat"],z["lon"]))
                if d < avoid_radius: penalty += avoid_weight * ((avoid_radius-d)/avoid_radius)**2
        return max(0.001, data["length"] * (1.0 + alpha*penalty))
    def find(self, start, finish, method="astar", zones=None, alpha=1.0, banned=None, avoid_radius=0, avoid_weight=0):
        zones = zones or []; banned = banned or set(); s,t = self.nearest(start), self.nearest(finish)
        def weight(u,v,d): return math.inf if (u,v) in banned else self.edge_cost(u,v,d,zones,alpha,avoid_radius,avoid_weight)
        heuristic = (lambda u,v: haversine(self.coords[u],self.coords[v])) if method == "astar" else None
        path = nx.astar_path(self.g,s,t,heuristic=heuristic,weight=weight) if method == "astar" else nx.dijkstra_path(self.g,s,t,weight=weight)
        length = sum(self.g[u][v]["length"] for u,v in zip(path,path[1:]))
        objective = sum(weight(u,v,self.g[u][v]) for u,v in zip(path,path[1:]))
        return {"nodes":path,"coords":[self.coords[n] for n in path],"distance_m":length,"objective":objective,"node_count":len(path),"method":method}
