# -*- coding: utf-8 -*-
"""Моделирование работы нелинейного программирования в задачах поиска оптимального маршрута."""
from __future__ import annotations
import csv, json, math, os, sys, time, threading, pickle, shutil, uuid, subprocess, tempfile
from nonlinear_optimizer import optimize_nonlinear, evaluate_path, generate_alternatives
from datetime import datetime
from tkinter import Tk, Toplevel, Canvas, StringVar, DoubleVar, IntVar, END, BOTH, LEFT, RIGHT, X, Y, W, E, N, S
from tkinter import ttk, filedialog, messagebox

if sys.version_info[:2] != (3, 11):
    raise SystemExit(f"Требуется Python 3.11.x (рекомендуется 3.11.9). Сейчас: {sys.version.split()[0]}")
try:
    import osmium
    import networkx as nx
except ImportError as exc:
    raise SystemExit("Не установлены зависимости. Запустите install_offline_windows.bat или py -3.11 -m pip install -r requirements.txt") from exc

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

class App:
    def __init__(self, root):
        self.root=root; root.title("Моделирование работы нелинейного программирования в задачах поиска оптимального маршрута"); root.geometry("1360x860"); root.minsize(1050,700)
        self.net=None; self.map_file=""; self.start=None; self.finish=None; self.zones=[]; self.routes=[]; self.events=[]; self.comparison=[]
        self._map_draw_token=0; self._map_draw_job=None; self._map_load_token=0
        self._qt_process=None; self._qt_paths=None; self._qt_last_seq=0; self._qt_map_enabled=True
        self._qt_view_seq=0; self._qt_view_action=""; self._qt_view_factor=1.0
        self.pick_mode=StringVar(value="start"); self.alpha=DoubleVar(value=1.0); self.zone_radius=DoubleVar(value=300); self.zone_weight=DoubleVar(value=3.0)
        self.avoid_radius=DoubleVar(value=0); self.avoid_weight=DoubleVar(value=10); self.max_distance=DoubleVar(value=0)
        self.route_count=IntVar(value=5); self.zoom=1.0; self.pan=(0.0,0.0); self.pan_anchor=None; self._zoom_job=None; self._calculation_running=False
        # Буферный холст вдвое больше окна просмотра: при перетаскивании
        # перемещается целое окно Canvas, а не тысячи отдельных объектов.
        self._buffer_view_w=0; self._buffer_view_h=0
        self._surface_left=0; self._surface_top=0
        self._viewport_resize_job=None
        self._pan_rebuild_job=None
        self._style(); self._build_ui(); self.log("Программа запущена.")
    def _style(self):
        st=ttk.Style();
        try: st.theme_use("clam")
        except Exception: pass
        st.configure("TNotebook.Tab",padding=(16,8),font=("Segoe UI",10,"bold")); st.configure("Title.TLabel",font=("Segoe UI",12,"bold")); st.configure("Accent.TButton",font=("Segoe UI",10,"bold"),padding=7)
    def _build_ui(self):
        header=ttk.Frame(self.root,padding=(12,10)); header.pack(fill=X)
        ttk.Label(header,text="Моделирование работы нелинейного программирования в задачах поиска оптимального маршрута.",style="Title.TLabel",wraplength=1180).pack(side=LEFT)
        bar=ttk.Frame(self.root,padding=(10,0,10,8)); bar.pack(fill=X)
        ttk.Button(bar,text="Открыть карту",style="Accent.TButton",command=self.load_map).pack(side=LEFT)
        ttk.Button(bar,text="Библиотека карт",command=self.map_library_dialog).pack(side=LEFT,padx=(6,0))
        self.map_label=ttk.Label(bar,text="Карта не загружена"); self.map_label.pack(side=LEFT,padx=12)
        ttk.Button(bar,text="Рассчитать маршруты",style="Accent.TButton",command=self.calculate).pack(side=RIGHT)
        self.nb=ttk.Notebook(self.root); self.nb.pack(fill=BOTH,expand=True,padx=10,pady=(0,8))
        self.tab_map=ttk.Frame(self.nb); self.tab_alg=ttk.Frame(self.nb); self.tab_constraints=ttk.Frame(self.nb); self.tab_log=ttk.Frame(self.nb); self.tab_report=ttk.Frame(self.nb)
        for tab,title in [(self.tab_map,"Карта и маршруты"),(self.tab_alg,"Сравнение алгоритмов"),(self.tab_constraints,"Ограничения и штрафы"),(self.tab_log,"Журнал событий"),(self.tab_report,"Статистика и отчёты")]: self.nb.add(tab,text=title)
        self._map_tab(); self._algorithm_tab(); self._constraints_tab(); self._log_tab(); self._report_tab()
        self.status=StringVar(value="Готово. Откройте карту и выберите начало и финиш маршрута."); ttk.Label(self.root,textvariable=self.status,relief="sunken",anchor=W,padding=5).pack(fill=X,side="bottom")
    def _map_tab(self):
        outer=ttk.Panedwindow(self.tab_map,orient="horizontal"); outer.pack(fill=BOTH,expand=True,padx=8,pady=8)
        left=ttk.Frame(outer); right=ttk.Frame(outer,width=300); outer.add(left,weight=4); outer.add(right,weight=1)
        tools=ttk.Frame(left); tools.pack(fill=X,pady=(0,5))
        ttk.Button(tools,text="Показать карту здесь",command=self.open_qt_map).pack(side=LEFT,padx=4)
        for label,mode in [("Выбрать начало","start"),("Выбрать финиш","finish"),("Добавить зону штрафа","zone")]:
            ttk.Radiobutton(tools,text=label,value=mode,variable=self.pick_mode,
                            command=self._qt_write_state).pack(side=LEFT,padx=4)
        self.show_buildings=IntVar(value=0); self.show_green=IntVar(value=0); self.show_water=IntVar(value=1)
        ttk.Checkbutton(tools,text="Здания",variable=self.show_buildings,command=self.draw_map).pack(side=LEFT,padx=3)
        ttk.Checkbutton(tools,text="Зелень",variable=self.show_green,command=self.draw_map).pack(side=LEFT,padx=3)
        ttk.Checkbutton(tools,text="Вода",variable=self.show_water,command=self.draw_map).pack(side=LEFT,padx=3)
        self.show_street_names=IntVar(value=0)
        self._highlighted_street = None
        self.street_toggle_button = ttk.Button(tools, text="Показать улицы", command=self.toggle_street_names)
        self.street_toggle_button.pack(side=LEFT,padx=3)
        ttk.Button(tools,text="＋",width=3,command=lambda:self.zoom_at(1.5)).pack(side=RIGHT); ttk.Button(tools,text="－",width=3,command=lambda:self.zoom_at(1/1.5)).pack(side=RIGHT,padx=3); ttk.Button(tools,text="Вся карта",command=self.fit_map).pack(side=RIGHT,padx=4)
        searchbar=ttk.Frame(left); searchbar.pack(fill=X,pady=(0,5))
        ttk.Label(searchbar,text="Поиск улицы:").pack(side=LEFT,padx=(3,5))
        self.street_query=StringVar()
        self.street_combo=ttk.Combobox(searchbar,textvariable=self.street_query,width=34)
        self.street_combo.pack(side=LEFT,padx=2)
        ttk.Button(searchbar,text="Найти улицу",command=self.search_street).pack(side=LEFT,padx=4)
        self.map_viewport=ttk.Frame(left)
        self.map_viewport.pack(fill=BOTH,expand=True)
        self.canvas=Canvas(self.map_viewport,bg="#f4f6f4",highlightthickness=1,highlightbackground="#ccd4ce")
        self.canvas.place(x=0,y=0,width=100,height=100)
        # Размер окна просмотра отслеживается отдельно от увеличенного Canvas.
        self.map_viewport.bind("<Configure>", self._on_map_viewport_configure)
        # ЛКМ: щелчок выбирает точку, перетаскивание перемещает карту.
        # ПКМ: только перемещение карты, без изменения точек маршрута.
        self.canvas.bind("<ButtonPress-1>", self.pan_start)
        self.canvas.bind("<B1-Motion>", self.pan_move)
        self.canvas.bind("<ButtonRelease-1>", self.pan_end)
        self.canvas.bind("<MouseWheel>",lambda e:self.zoom_at(1.3 if e.delta>0 else 1/1.3,e.x,e.y))
        self.canvas.bind("<Button-4>",lambda e:self.zoom_at(1.3,e.x,e.y))
        self.canvas.bind("<Button-5>",lambda e:self.zoom_at(1/1.3,e.x,e.y))
        self.canvas.bind("<ButtonPress-3>", lambda e: self.pan_start(e, select_on_click=False))
        self.canvas.bind("<B3-Motion>", self.pan_move)
        self.canvas.bind("<ButtonRelease-3>", self.pan_end)
        ttk.Label(right,text="Точки маршрута",font=("Segoe UI",11,"bold")).pack(anchor=W,pady=(3,8))
        self.start_label=ttk.Label(right,text="Начало: не выбрано",wraplength=260); self.start_label.pack(anchor=W,pady=4)
        self.finish_label=ttk.Label(right,text="Финиш: не выбран",wraplength=260); self.finish_label.pack(anchor=W,pady=4)
        ttk.Separator(right).pack(fill=X,pady=8); ttk.Label(right,text="Найденные варианты",font=("Segoe UI",11,"bold")).pack(anchor=W)
        self.route_list=ttk.Treeview(right,columns=("km","score"),show="headings",height=10); self.route_list.heading("km",text="Длина, км"); self.route_list.heading("score",text="Цель"); self.route_list.column("km",width=90); self.route_list.column("score",width=100); self.route_list.pack(fill=X,pady=5)
        self.route_list.bind("<<TreeviewSelect>>",self.select_route)
        ttk.Label(right,text="В плавном окне карты: щелчок — поставить выбранную точку, перетаскивание — переместить карту, колесо — масштаб. Режим выбирается переключателями сверху.",wraplength=270).pack(anchor=W,pady=8)
    def _algorithm_tab(self):
        top=ttk.Frame(self.tab_alg,padding=10); top.pack(fill=X)
        ttk.Label(top,text="Сравнение выполняется для выбранных начала и финиша и текущих настроек штрафов. Нажмите кнопку, чтобы заново рассчитать все три метода.").pack(anchor=W)
        ttk.Button(top,text="Пересчитать и сравнить алгоритмы",command=self.compare_algorithms).pack(anchor=W,pady=7)
        self.alg_table=ttk.Treeview(self.tab_alg,columns=("alg","km","objective","seconds","nodes"),show="headings",height=7)
        for c,t,w in [("alg","Алгоритм",230),("km","Длина, км",120),("objective","Целевая функция",150),("seconds","Время, с",120),("nodes","Узлов пути",110)]: self.alg_table.heading(c,text=t); self.alg_table.column(c,width=w,anchor="center")
        self.alg_table.pack(fill=X,padx=10,pady=5)
        chart=ttk.LabelFrame(self.tab_alg,text="График сходимости нелинейной оптимизации",padding=8); chart.pack(fill=BOTH,expand=True,padx=10,pady=8)
        self.conv_canvas=Canvas(chart,bg="white",height=300,highlightthickness=0); self.conv_canvas.pack(fill=BOTH,expand=True); self.conv_canvas.bind("<Configure>",lambda e:self.draw_convergence())
        self.conv_note=ttk.Label(chart,text="График появится после расчёта нелинейного маршрута."); self.conv_note.pack(anchor=W)
    def _constraints_tab(self):
        outer=ttk.Frame(self.tab_constraints,padding=14)
        outer.pack(fill=BOTH,expand=True)
        outer.columnconfigure(0,weight=3)
        outer.columnconfigure(1,weight=2)
        outer.rowconfigure(0,weight=1)

        controls=ttk.LabelFrame(outer,text="Настройки расчёта",padding=12)
        controls.grid(row=0,column=0,sticky="nsew",padx=(0,10))
        help_panel=ttk.LabelFrame(outer,text="Что означают параметры",padding=12)
        help_panel.grid(row=0,column=1,sticky="nsew")
        ttk.Label(controls,text="Параметры нелинейной целевой функции",
                  font=("Segoe UI",12,"bold")).grid(row=0,column=0,columnspan=3,sticky=W,pady=(0,10))

        self._spin(controls,"Коэффициент влияния штрафов α",self.alpha,0,100,.1,1)
        self._spin(controls,"Радиус новой зоны, м",self.zone_radius,25,10000,25,2)
        self._spin(controls,"Вес новой зоны",self.zone_weight,0,100,.5,3)
        self._spin(controls,"Радиус мягкого запретного ограничения, м (0 — выкл.)",self.avoid_radius,0,10000,50,4)
        self._spin(controls,"Вес мягкого ограничения",self.avoid_weight,0,1000,1,5)
        self._spin(controls,"Максимальная длина маршрута, км (0 — без лимита)",self.max_distance,0,10000,1,6)
        self._spin(controls,"Число альтернативных вариантов (3–5)",self.route_count,3,5,1,7)
        ttk.Button(controls,text="Добавить зону в центр карты",
                   command=self.add_zone_center).grid(row=8,column=1,sticky=W,pady=8)
        ttk.Label(controls,text="Зоны можно добавить на вкладке «Карта и маршруты»: выберите «Добавить зону штрафа» и щёлкните по карте.",
                  wraplength=570,justify=LEFT).grid(row=9,column=0,columnspan=3,sticky=W,pady=5)
        self.zones_view=ttk.Treeview(controls,columns=("radius","weight"),show="headings",height=6)
        self.zones_view.heading("radius",text="Радиус, м")
        self.zones_view.heading("weight",text="Вес")
        self.zones_view.grid(row=10,column=0,columnspan=2,sticky="nsew",pady=5)
        ttk.Button(controls,text="Удалить выбранную зону",
                   command=self.remove_zone).grid(row=10,column=2,padx=8,sticky=N)
        controls.columnconfigure(0,weight=1)

        help_text=(
            ("α — влияние штрафов",
             "Умножает влияние зон на итоговую стоимость пути. 0 — зоны не влияют; чем выше значение, тем сильнее алгоритм старается обходить их."),
            ("Радиус новой зоны",
             "Размер области вокруг точки зоны в метрах. Внутри этого расстояния маршрут получает дополнительный штраф."),
            ("Вес новой зоны",
             "Сила штрафа конкретной зоны. Увеличьте вес, если участок желательно избегать; 0 отключает её влияние."),
            ("Радиус мягкого ограничения",
             "Расстояние вокруг опасного/нежелательного участка. При 0 ограничение выключено; за пределами радиуса его штраф не действует."),
            ("Вес мягкого ограничения",
             "Насколько сильно повышается стоимость пути рядом с мягким ограничением. Большое значение сильнее отталкивает маршрут."),
            ("Максимальная длина",
             "Ограничивает допустимую длину маршрута в километрах. 0 означает, что ограничение по длине не применяется."),
            ("Число альтернатив",
             "Сколько различных маршрутов программа пытается найти и показать. Каждый вариант оценивается по одной и той же целевой функции."),
            ("Как рассчитывается штраф",
             "Для каждого участка дороги оценивается близость к зонам и мягким ограничениям. Чем ближе участок к центру зоны и чем больше её вес, тем выше добавочная стоимость этого участка."),
            ("Как выбирается лучший маршрут",
             "Нелинейная модель минимизирует F = L + α·Q²/Lref: L — длина пути, Q — суммарная оценка воздействия зон, Lref — масштаб длины для устойчивого сравнения. Поэтому алгоритм может выбрать более длинный, но менее рискованный путь.")
        )
        for title,desc in help_text:
            item=ttk.Frame(help_panel)
            item.pack(fill=X,anchor=N,pady=(0,9))
            ttk.Label(item,text=title,font=("Segoe UI",9,"bold")).pack(anchor=W)
            ttk.Label(item,text=desc,wraplength=330,justify=LEFT).pack(anchor=W,pady=(2,0))
        ttk.Label(help_panel,
                  text="Подсказка: начните со значений по умолчанию. Меняйте по одному параметру и сравнивайте длину и целевую функцию маршрута. Штрафы не являются физическим запретом: они увеличивают стоимость прохождения рядом с нежелательной зоной.",
                  wraplength=340,justify=LEFT).pack(anchor=W,pady=(5,0))
    def _spin(self,parent,label,var,lo,hi,step,row):
        ttk.Label(parent,text=label).grid(row=row,column=0,sticky=W,pady=5); ttk.Spinbox(parent,textvariable=var,from_=lo,to=hi,increment=step,width=14).grid(row=row,column=1,sticky=W,padx=10)
    def _log_tab(self):
        f=ttk.Frame(self.tab_log,padding=8); f.pack(fill=BOTH,expand=True)
        row=ttk.Frame(f); row.pack(fill=X); ttk.Button(row,text="Сохранить журнал CSV",command=self.export_log).pack(side=LEFT); ttk.Button(row,text="Очистить отображение",command=self.clear_log_view).pack(side=LEFT,padx=5)
        self.logbox=ttk.Treeview(f,columns=("time","event"),show="headings"); self.logbox.heading("time",text="Время"); self.logbox.heading("event",text="Событие"); self.logbox.column("time",width=180); self.logbox.column("event",width=950); self.logbox.pack(fill=BOTH,expand=True,pady=8)
    def _report_tab(self):
        f=ttk.Frame(self.tab_report,padding=12); f.pack(fill=X)
        ttk.Label(f,text="Сводная статистика",font=("Segoe UI",13,"bold")).pack(anchor=W)
        self.report_text=ttk.Treeview(self.tab_report,columns=("name","value"),show="headings",height=12); self.report_text.heading("name",text="Показатель"); self.report_text.heading("value",text="Значение"); self.report_text.column("name",width=340); self.report_text.column("value",width=600); self.report_text.pack(fill=X,padx=12,pady=8)
        buttons=ttk.Frame(f); buttons.pack(anchor=W,pady=8)
        ttk.Button(buttons,text="Экспорт Excel (.xlsx)",command=self.export_excel).pack(side=LEFT,padx=3); ttk.Button(buttons,text="Экспорт CSV",command=self.export_csv).pack(side=LEFT,padx=3); ttk.Button(buttons,text="Экспорт PDF",command=self.export_pdf).pack(side=LEFT,padx=3); ttk.Button(buttons,text="Экспорт JSON",command=self.export_json).pack(side=LEFT,padx=3)
    def log(self,msg):
        event={"time":datetime.now().isoformat(timespec="seconds"),"event":str(msg)}; self.events.append(event)
        if hasattr(self,"logbox"):
            self.logbox.insert("","end",values=(event["time"],event["event"]))
        if hasattr(self,"status"): self.status.set(str(msg))
    def _maps_directory(self):
        """Папка импорта PBF с коротким ASCII-путём для Windows/libosmium."""
        candidates = []
        # Сначала короткий путь без имени пользователя, кириллицы и пробелов.
        # Это снижает риск проблем нативного libosmium с путями Windows.
        if os.name == "nt":
            candidates.append(r"C:\RouteOptimizerData\Maps")
        local_app_data = os.environ.get("LOCALAPPDATA")
        if local_app_data:
            candidates.append(os.path.join(local_app_data, "RouteOptimizer", "Maps"))
        candidates.append(os.path.join(os.path.expanduser("~"), "RouteOptimizer", "Maps"))

        errors = []
        for folder in candidates:
            try:
                os.makedirs(folder, exist_ok=True)
                probe = os.path.join(folder, ".write_test.tmp")
                with open(probe, "wb") as stream:
                    stream.write(b"ok")
                os.remove(probe)
                chosen = os.path.abspath(folder)
                # Переносим старые карты из предыдущей версии библиотеки,
                # которая хранилась в %LOCALAPPDATA%\RouteOptimizer\Maps.
                legacy = os.path.join(local_app_data, "RouteOptimizer", "Maps") if local_app_data else None
                if legacy and os.path.isdir(legacy) and os.path.normcase(os.path.abspath(legacy)) != os.path.normcase(chosen):
                    for old_name in os.listdir(legacy):
                        if not old_name.lower().endswith((".pbf", ".osm.pbf")):
                            continue
                        old_file = os.path.join(legacy, old_name)
                        if not os.path.isfile(old_file):
                            continue
                        new_file = os.path.join(chosen, old_name)
                        if os.path.exists(new_file):
                            continue
                        try:
                            shutil.copy2(old_file, new_file)
                        except OSError:
                            # Не мешаем запуску: старый файл останется на месте.
                            pass
                return chosen
            except OSError as exc:
                errors.append(f"{folder}: {exc}")
        raise OSError("Не удалось создать доступную папку библиотеки карт:\n" + "\n".join(errors))

    def map_library_dialog(self):
        win = Toplevel(self.root)
        win.title("Библиотека карт")
        win.geometry("760x430")
        win.transient(self.root)
        win.grab_set()
        ttk.Label(win, text="Добавляйте карты из любой папки. Программа копирует их в рабочую библиотеку с коротким путём Windows.", wraplength=700).pack(anchor="w", padx=12, pady=(12, 8))
        table = ttk.Treeview(win, columns=("name", "size", "modified"), show="headings", height=12)
        for col, title, width in (("name", "Файл карты", 360), ("size", "Размер", 110), ("modified", "Добавлена / изменена", 180)):
            table.heading(col, text=title); table.column(col, width=width, anchor="w")
        table.pack(fill=BOTH, expand=True, padx=12, pady=6)
        maps_dir = self._maps_directory()

        def refresh():
            table.delete(*table.get_children())
            for name in sorted(os.listdir(maps_dir), key=str.lower):
                full = os.path.join(maps_dir, name)
                if not os.path.isfile(full) or not name.lower().endswith((".pbf", ".osm.pbf")):
                    continue
                st = os.stat(full)
                table.insert("", "end", iid=name, values=(name, f"{st.st_size/(1024*1024):.1f} МБ", datetime.fromtimestamp(st.st_mtime).strftime("%d.%m.%Y %H:%M")))

        def add_map():
            source = filedialog.askopenfilename(parent=win, title="Добавить файл карты", filetypes=[("Файлы карт", "*.osm.pbf *.pbf"), ("Все файлы", "*.*")])
            if not source: return
            name = os.path.basename(source)
            target = os.path.join(maps_dir, name)
            if os.path.abspath(source) != os.path.abspath(target):
                if os.path.exists(target):
                    stem, ext = os.path.splitext(name)
                    target = os.path.join(maps_dir, f"{stem}_{datetime.now():%Y%m%d_%H%M%S}{ext}")
                try: shutil.copy2(source, target)
                except OSError as exc:
                    messagebox.showerror("Ошибка добавления", str(exc), parent=win); return
            self.log(f"Карта добавлена в библиотеку: {os.path.basename(target)}")
            refresh()

        def load_selected():
            selected = table.selection()
            if not selected:
                messagebox.showinfo("Библиотека карт", "Выберите карту в списке.", parent=win); return
            path = os.path.join(maps_dir, selected[0])
            win.destroy()
            self._start_map_load(path)

        def remove_selected():
            selected = table.selection()
            if not selected:
                messagebox.showinfo("Библиотека карт", "Выберите карту в списке.", parent=win); return
            name = selected[0]
            if not messagebox.askyesno("Удалить карту", f"Удалить {name} из библиотеки? Файл будет удалён с диска.", parent=win): return
            try:
                os.remove(os.path.join(maps_dir, name))
                cache = os.path.join(maps_dir, name + ".routecache.pkl")
                if os.path.exists(cache): os.remove(cache)
                self.log(f"Карта удалена из библиотеки: {name}")
                refresh()
            except OSError as exc: messagebox.showerror("Ошибка удаления", str(exc), parent=win)

        buttons = ttk.Frame(win); buttons.pack(fill="x", padx=12, pady=10)
        ttk.Button(buttons, text="Добавить карту…", command=add_map).pack(side=LEFT)
        ttk.Button(buttons, text="Загрузить выбранную", command=load_selected).pack(side=LEFT, padx=6)
        ttk.Button(buttons, text="Удалить", command=remove_selected).pack(side=LEFT)
        ttk.Button(buttons, text="Закрыть", command=win.destroy).pack(side=RIGHT)
        table.bind("<Double-1>", lambda _event: load_selected())
        refresh()

    def load_map(self):
        p = filedialog.askopenfilename(
            title="Выберите файл карты",
            filetypes=[("Файлы карт", "*.osm.pbf *.pbf"), ("Все файлы", "*.*")]
        )
        if not p:
            return
        self._start_map_load(p)

    def _prepare_map_file(self, selected_path):
        """Импортирует PBF из любой папки в постоянную рабочую библиотеку."""
        source = os.path.abspath(os.path.expanduser(str(selected_path)))
        if not os.path.isfile(source):
            raise FileNotFoundError(
                f"Файл карты не найден:\n{source}\n\n"
                "Выберите существующий файл карты заново."
            )
        if not source.lower().endswith((".pbf", ".osm.pbf")):
            raise ValueError("Выберите файл карты в формате .pbf или .osm.pbf.")
        try:
            size = os.path.getsize(source)
            if size < 16:
                raise ValueError("Файл слишком маленький и не похож на полноценную карту.")
            # Читаем начало обычным Python до передачи пути нативной библиотеке.
            with open(source, "rb") as stream:
                header = stream.read(128)
            if b"OSMHeader" not in header:
                raise ValueError(
                    "Файл выбран, но его содержимое не похоже на карту. "
                    "Возможно, это HTML-страница загрузки, ZIP или повреждённый файл."
                )
        except OSError as exc:
            raise OSError(f"Не удалось прочитать выбранный файл:\n{source}\n\n{exc}") from exc

        maps_dir = self._maps_directory()
        # Если файл уже находится в нашей библиотеке, используем его без лишней копии.
        try:
            in_library = os.path.commonpath([os.path.realpath(source), os.path.realpath(maps_dir)]) == os.path.realpath(maps_dir)
        except ValueError:
            in_library = False
        if in_library and source.isascii():
            return source

        suffix = ".osm.pbf" if source.lower().endswith(".osm.pbf") else ".pbf"
        # Уникальное ASCII-имя исключает конфликт со старым/неполным файлом
        # с тем же названием и убирает кириллицу из пути для libosmium.
        target = os.path.join(maps_dir, f"map_{datetime.now():%Y%m%d_%H%M%S}_{uuid.uuid4().hex[:8]}{suffix}")
        try:
            shutil.copyfile(source, target)
            shutil.copystat(source, target)
            if not os.path.isfile(target) or os.path.getsize(target) != size:
                raise OSError("Размер копии не совпадает с исходным файлом.")
            with open(target, "rb") as stream:
                copied_header = stream.read(128)
            if copied_header != header:
                raise OSError("Проверка копии карты не пройдена: содержимое отличается от оригинала.")
        except OSError as exc:
            try:
                if os.path.exists(target):
                    os.remove(target)
            except OSError:
                pass
            raise OSError(
                f"Не удалось импортировать карту в рабочую библиотеку:\n{target}\n\n{exc}"
            ) from exc
        self.log(f"Карта импортирована из: {source}; рабочая копия: {target}")
        return target

    def _start_map_load(self, p):
        """Запускает загрузку карты; восстанавливает путь, если файл перемещён.

        Ранее выбранная карта могла остаться в списке/ярлыке со старым путём
        (например, после перемещения из Downloads в Documents или на флешку).
        Не передаём такой путь в libosmium: сначала предлагаем указать файл заново.
        """
        p = os.path.abspath(os.path.expanduser(str(p)))
        if not os.path.isfile(p):
            messagebox.showwarning(
                "Файл карты не найден",
                "Сохранённый путь к карте больше не существует:\n\n"
                f"{p}\n\n"
                "Возможно, файл перемещён или удалён. Сейчас выберите исходный "
                "файл карты в новой папке."
            )
            replacement = filedialog.askopenfilename(
                parent=self.root,
                title="Найдите файл карты заново",
                filetypes=[("Файлы карт", "*.osm.pbf *.pbf"), ("Все файлы", "*.*")]
            )
            if not replacement:
                self.log("Загрузка карты отменена: файл по сохранённому пути не найден.")
                self.status.set("Карта не загружена. Укажите существующий файл карты.")
                return
            p = os.path.abspath(replacement)
            if not os.path.isfile(p):
                messagebox.showerror(
                    "Файл не найден",
                    "Выбранный файл не существует или недоступен. Проверьте путь и попробуйте ещё раз."
                )
                return
        self._map_load_token += 1
        token = self._map_load_token
        self.status.set("Проверка и загрузка карты в фоне… окно останется доступным.")
        self.root.configure(cursor="watch")
        self._load_started = time.perf_counter()

        def worker():
            try:
                actual_path = self._prepare_map_file(p)
                net = RoadNetwork(actual_path)
                self.root.after(0, lambda path=actual_path, result=net: self._map_loaded(path, result, token))
            except Exception as exc:
                error_text = str(exc)
                self.root.after(0, lambda err=error_text: self._map_load_failed(err, token))

        threading.Thread(target=worker, daemon=True).start()

    def _map_loaded(self, p, net, token=None):
        if token is not None and token != self._map_load_token:
            return
        self.net=net; self.map_file=p
        if hasattr(self, "street_combo"):
            self.street_combo["values"] = net.street_names[:10000]
        cache_note = " • кэш" if getattr(net, "cache_used", False) else ""
        self.map_label.configure(text=f"{os.path.basename(p)} • {net.g.number_of_nodes():,} узлов • {len(net.features):,} объектов{cache_note}")
        self.start=self.finish=None; self.routes=[]; self.comparison=[]; self.zoom=1; self.pan=(0,0); self.refresh_points(); self.draw_map(); self.root.configure(cursor="")
        elapsed=time.perf_counter()-self._load_started
        self.log(f"Карта загружена за {elapsed:.1f} с: {net.g.number_of_nodes()} узлов, {net.g.number_of_edges()} связей, {len(net.features)} площадных объектов; названий улиц: {len(net.street_names)}; кэш: {'да' if net.cache_used else 'нет'}.")
        messagebox.showinfo("Карта загружена","Карта готова. Выберите начало и финиш щелчками.")
    def _map_load_failed(self, error, token=None):
        if token is not None and token != self._map_load_token:
            return
        self.root.configure(cursor="")
        self.log(f"Ошибка чтения карты: {error}")
        error_text = str(error)
        lower_error = error_text.casefold()

        # libosmium иногда возвращает ошибку открытия даже после того, как
        # путь прошёл предварительную проверку (например, файл исчез между
        # проверкой и чтением, был перемещён или оказался недоступен).
        # В таком случае предлагаем выбрать исходный PBF ещё раз.
        open_error = (
            "open failed" in lower_error
            or "cannot find the file specified" in lower_error
            or "no such file or directory" in lower_error
            or "не удается найти указанный файл" in lower_error
        )
        if open_error:
            messagebox.showwarning(
                "Не удалось открыть файл карты",
                "Не удалось открыть сохранённый файл карты. Возможно, "
                "он перемещён, удалён или недоступен. Выберите исходный файл "
                "заново. Программа скопирует его в библиотеку карт.\n\n"
                f"Последний путь:\n{error_text}"
            )
            replacement = filedialog.askopenfilename(
                parent=self.root,
                title="Найдите файл карты заново",
                filetypes=[("Файлы карт", "*.osm.pbf *.pbf"), ("Все файлы", "*.*")]
            )
            if replacement:
                self._start_map_load(replacement)
                return
            self.status.set("Карта не загружена. Откройте библиотеку карт и добавьте существующий файл карты.")
            return

        messagebox.showerror("Ошибка загрузки карты", error_text)
    def extents(self):
        a,b,c,d=self.net.bounds; return a,b,c,d,max(.05,math.cos(math.radians((a+b)/2)))
    def _on_map_viewport_configure(self, event=None):
        if not self.net:
            return
        if self._viewport_resize_job is not None:
            try:
                self.root.after_cancel(self._viewport_resize_job)
            except Exception:
                pass
        self._viewport_resize_job = self.root.after(140, self._finish_viewport_resize)

    def _finish_viewport_resize(self):
        self._viewport_resize_job = None
        self.draw_map()

    def _center_map_surface(self):
        """Place the oversized map canvas in its neutral, centered position."""
        if not hasattr(self, "canvas"):
            return
        if self._buffer_view_w > 0 and self._buffer_view_h > 0:
            self._surface_left = -self._buffer_view_w / 2
            self._surface_top = -self._buffer_view_h / 2
            self.canvas.place_configure(x=round(self._surface_left), y=round(self._surface_top))

    def project(self,lat,lon,canvas=None):
        # Координаты возвращаются в системе увеличенного Canvas (2x2 окна).
        vw=max(100,self._buffer_view_w or self.map_viewport.winfo_width())
        vh=max(100,self._buffer_view_h or self.map_viewport.winfo_height())
        a,b,lo,hi,cl=self.extents(); x0,x1=lo*cl,hi*cl
        dx=max(1e-12,x1-x0); dy=max(1e-12,b-a); pad=24
        sc=min((vw-2*pad)/dx,(vh-2*pad)/dy)
        ox=(vw-dx*sc)/2; oy=(vh-dy*sc)/2
        bx=ox+(lon*cl-x0)*sc
        by=vh-(oy+(lat-a)*sc)
        px,py=self.pan
        return vw+(bx-vw/2)*self.zoom+px, vh+(by-vh/2)*self.zoom+py

    def unproject(self,x,y):
        # e.x/e.y Tkinter уже задаёт в локальных координатах Canvas,
        # даже когда само окно Canvas сдвинуто внутри map_viewport.
        vw=max(100,self._buffer_view_w or self.map_viewport.winfo_width())
        vh=max(100,self._buffer_view_h or self.map_viewport.winfo_height())
        a,b,lo,hi,cl=self.extents(); x0,x1=lo*cl,hi*cl
        dx=max(1e-12,x1-x0); dy=max(1e-12,b-a); pad=24
        sc=min((vw-2*pad)/dx,(vh-2*pad)/dy)
        ox=(vw-dx*sc)/2; oy=(vh-dy*sc)/2; px,py=self.pan
        bx=vw/2+(x-vw-px)/self.zoom
        by=vh/2+(y-vh-py)/self.zoom
        return a+(vh-oy-by)/sc, ((bx-ox)/sc+x0)/cl

    def zoom_at(self,factor,x=None,y=None):
        if not self.net:return
        if getattr(self,"_qt_map_enabled",False):
            self._qt_send_view_action("zoom", factor)
            return
        w,h=self.canvas.winfo_width(),self.canvas.winfo_height()
        x=w/2 if x is None else x; y=h/2 if y is None else y
        old=self.zoom; new=max(.12,min(100.0,old*factor)); px,py=self.pan
        self.pan=(x-w/2-(x-w/2-px)*new/old,y-h/2-(y-h/2-py)*new/old)
        self.zoom=new
        # Wheel events are coalesced: redraw once after the user stops zooming.
        if self._zoom_job is not None:
            try:self.root.after_cancel(self._zoom_job)
            except Exception:pass
        self._zoom_job=self.root.after(110,self._finish_zoom)
    def _finish_zoom(self):
        self._zoom_job=None
        self.draw_map()
    def pan_start(self, e, select_on_click=True):
        if self._pan_rebuild_job is not None:
            try: self.root.after_cancel(self._pan_rebuild_job)
            except Exception: pass
            self._pan_rebuild_job = None
        # Запоминаем экранную позицию мыши и самого Canvas. Во время движения
        # перемещается только окно Canvas — количество объектов карты не влияет
        # на частоту кадров.
        self.pan_anchor = {
            "root_x": e.x_root, "root_y": e.y_root,
            "surface_x": self._surface_left, "surface_y": self._surface_top,
            "moved": False, "select": select_on_click,
        }

    def pan_move(self, e):
        anchor = self.pan_anchor
        if not anchor or not self.net:
            return
        dx = e.x_root - anchor["root_x"]
        dy = e.y_root - anchor["root_y"]
        if not anchor["moved"] and (dx * dx + dy * dy) < 25:
            return
        anchor["moved"] = True
        vw=max(100,self._buffer_view_w); vh=max(100,self._buffer_view_h)
        # Ограничиваем сдвиг только физическими границами буфера, чтобы
        # область просмотра не открывала пустое место даже при резком движении.
        left=anchor["surface_x"]+dx
        top=anchor["surface_y"]+dy
        left=max(-vw+2, min(-2, left))
        top=max(-vh+2, min(-2, top))
        self._surface_left=left; self._surface_top=top
        self.canvas.place_configure(x=round(left),y=round(top))

    def pan_end(self, e):
        anchor = self.pan_anchor
        if not anchor:
            return
        self.pan_anchor = None
        dx = e.x_root - anchor["root_x"]
        dy = e.y_root - anchor["root_y"]
        dragged = anchor["moved"] or (dx * dx + dy * dy) >= 25
        if not dragged and anchor["select"]:
            self.map_click(e)
            return
        if dragged:
            vw=max(100,self._buffer_view_w); vh=max(100,self._buffer_view_h)
            # Пока остаётся запас буфера, карту не перерисовываем вообще.
            # К его краю смещаем накопленное положение в pan и обновляем буфер.
            near_edge = (
                self._surface_left > -0.15*vw or self._surface_left < -0.85*vw or
                self._surface_top > -0.15*vh or self._surface_top < -0.85*vh
            )
            if near_edge:
                # Не запускаем тяжёлую отрисовку сразу после отпускания мыши:
                # пользователь может быстро начать следующий сдвиг.
                if self._pan_rebuild_job is not None:
                    try: self.root.after_cancel(self._pan_rebuild_job)
                    except Exception: pass
                self._pan_rebuild_job = self.root.after(280, self._finish_pan_rebuild)

    def _finish_pan_rebuild(self):
        self._pan_rebuild_job = None
        if self.net:
            self.draw_map()

    def fit_map(self):
        if getattr(self,"_qt_map_enabled",False):
            self._qt_send_view_action("fit")
            return
        self._center_map_surface()
        self.zoom=1
        self.pan=(0,0)
        self.draw_map()

    def search_street(self):
        if not self.net:
            return messagebox.showinfo("Нет карты", "Сначала загрузите карту.")
        query = self.street_query.get().strip().casefold()
        if not query:
            return messagebox.showinfo("Поиск улицы", "Введите название улицы или выберите его из списка.")
        matches = [(name, pts) for name, pts in self.net.street_geometries if query in name.casefold()]
        if not matches:
            self.log(f"Улица не найдена: {self.street_query.get().strip()}")
            return messagebox.showinfo("Поиск улицы", "Совпадений нет. Попробуйте другую часть названия.")
        name, pts = matches[0]
        lat = sum(p[0] for p in pts) / len(pts)
        lon = sum(p[1] for p in pts) / len(pts)
        self._center_map_surface()
        self.zoom = 3.0
        self.pan = (0.0, 0.0)
        x, y = self.project(lat, lon)
        self.pan = (self.canvas.winfo_width()/2 - x, self.canvas.winfo_height()/2 - y)
        self._highlighted_street = (name, pts)
        self._street_focus_seq = int(getattr(self,"_street_focus_seq",0)) + 1
        self.show_street_names.set(1)
        self._sync_street_button()
        self.draw_map()
        self.log(f"Найден участок улицы: {name}")
    def map_click(self,e):
        if not self.net:return
        p=self.unproject(e.x,e.y); mode=self.pick_mode.get()
        if mode=="start":
            self.start=p;self.comparison=[];self.routes=[];self.pick_mode.set("finish")
            self.log("Начальная точка выбрана на карте.")
            self.status.set("Начальная точка установлена. Теперь выберите финиш.")
        elif mode=="finish":
            self.finish=p;self.comparison=[];self.routes=[]
            self.log("Конечная точка выбрана на карте.")
            self.status.set("Начальная и конечная точки установлены. Можно рассчитывать маршрут.")
        else:
            self.zones.append({"lat":p[0],"lon":p[1],"radius":float(self.zone_radius.get()),"weight":float(self.zone_weight.get())});self.comparison=[];self.routes=[]
            self.refresh_zones();self.log("Добавлена зона нелинейного штрафа.")
            self.status.set("Зона штрафа добавлена.")
        self.refresh_points()
        # Обновляем только динамические маркеры. Дороги и полигоны остаются
        # на Canvas: выбор точек больше не запускает тяжёлую отрисовку карты.
        self.refresh_map_overlays()
    def refresh_points(self):
        self.start_label.configure(text=f"Начало: {self.start[0]:.6f}, {self.start[1]:.6f}" if self.start else "Начало: не выбрано")
        self.finish_label.configure(text=f"Финиш: {self.finish[0]:.6f}, {self.finish[1]:.6f}" if self.finish else "Финиш: не выбран")
    def refresh_zones(self):
        for i in self.zones_view.get_children():self.zones_view.delete(i)
        for i,z in enumerate(self.zones):self.zones_view.insert("","end",iid=str(i),values=(z["radius"],z["weight"]))
    def add_zone_center(self):
        if not self.net:return messagebox.showwarning("Нет карты","Сначала загрузите карту.")
        a,b,c,d=self.net.bounds;p=((a+b)/2,(c+d)/2);self.zones.append({"lat":p[0],"lon":p[1],"radius":float(self.zone_radius.get()),"weight":float(self.zone_weight.get())});self.comparison=[];self.routes=[];self.refresh_zones();self.refresh_map_overlays();self.log("Добавлена зона в центре карты.")
    def remove_zone(self):
        sel=self.zones_view.selection()
        if sel:self.zones.pop(int(sel[0]));self.comparison=[];self.routes=[];self.refresh_zones();self.refresh_map_overlays();self.log("Зона штрафа удалена.")
    def settings(self):return dict(alpha=max(0,float(self.alpha.get())),avoid_radius=max(0,float(self.avoid_radius.get())),avoid_weight=max(0,float(self.avoid_weight.get())),zones=self.zones)
    def _alternatives(self,method,base,settings,count):
        limit = max(0.0, float(self.max_distance.get())) * 1000.0
        return generate_alternatives(
            self.net, self.start, self.finish, settings["zones"], settings["alpha"],
            settings["avoid_radius"], settings["avoid_weight"], count, limit)
    def calculate(self):
        if self._calculation_running:
            return
        if not self.net or not self.start or not self.finish:
            return messagebox.showwarning("Не хватает данных","Загрузите карту и выберите начальную и конечную точки.")
        self._calculation_running=True
        self.root.configure(cursor="watch")
        self.status.set("Выполняются расчёты Дейкстры, A* и нелинейной оптимизации…")
        self._calc_started=time.perf_counter()
        net=self.net; start_point=tuple(self.start); finish_point=tuple(self.finish)
        settings=self.settings(); settings["zones"]=[dict(z) for z in settings["zones"]]; count=int(self.route_count.get())
        limit=max(0.0,float(self.max_distance.get()))*1000.0
        def worker():
            try:
                t0=time.perf_counter()
                t=time.perf_counter(); d=net.find(start_point,finish_point,"dijkstra"); d_time=time.perf_counter()-t
                d.update(evaluate_path(net,d["nodes"],settings["zones"],settings["alpha"],settings["avoid_radius"],settings["avoid_weight"]))
                t=time.perf_counter(); a=net.find(start_point,finish_point,"astar"); a_time=time.perf_counter()-t
                a.update(evaluate_path(net,a["nodes"],settings["zones"],settings["alpha"],settings["avoid_radius"],settings["avoid_weight"]))
                t=time.perf_counter()
                nonlinear,history,fw_gaps=optimize_nonlinear(net,start_point,finish_point,settings["zones"],settings["alpha"],settings["avoid_radius"],settings["avoid_weight"],max_iterations=80)
                nl_time=time.perf_counter()-t
                alts=generate_alternatives(net,start_point,finish_point,settings["zones"],settings["alpha"],settings["avoid_radius"],settings["avoid_weight"],count,limit)
                if limit<=0 or nonlinear["distance_m"]<=limit:
                    best_metrics=evaluate_path(net,nonlinear["nodes"],settings["zones"],settings["alpha"],settings["avoid_radius"],settings["avoid_weight"])
                    candidate={**nonlinear,**best_metrics,"method":"nonlinear_fw_route"}
                    if not any(tuple(r["nodes"])==tuple(candidate["nodes"]) for r in alts):alts.append(candidate)
                alts.sort(key=lambda r:(r["objective"],r["distance_m"]))
                alts=alts[:count]
                # Даже если ограничение длины отфильтровало все альтернативы,
                # таблица сравнения трёх алгоритмов должна быть доступна.
                comparison=[]
                for label,r,seconds in [("Дейкстра (кратчайший путь)",d,d_time),("A* (кратчайший путь)",a,a_time),("Нелинейная оптимизация",nonlinear,nl_time)]:
                    comparison.append({"algorithm":label,"distance_m":r["distance_m"],"objective":r["objective"],"seconds":seconds,"node_count":r["node_count"]})
                payload={"routes":alts,"comparison":comparison,"convergence":history,"fw_gaps":fw_gaps,
                         "nonlinear":{k:nonlinear.get(k) for k in ("iterations","relaxation_objective","frank_wolfe_gap","converged","exposure","model")},
                         "elapsed":time.perf_counter()-t0}
                self.root.after(0,lambda result=payload:self._calculation_done(result))
            except Exception as exc:
                error=str(exc)
                self.root.after(0,lambda err=error:self._calculation_failed(err))
        threading.Thread(target=worker,daemon=True,name="RouteCalculation").start()

    def _calculation_done(self,result):
        self._calculation_running=False
        self.root.configure(cursor="")
        self.routes=result["routes"]; self.comparison=result["comparison"]
        self.convergence=result["convergence"]; self.fw_gaps=result["fw_gaps"]
        self.nonlinear_diagnostics=result["nonlinear"]
        self.refresh_results(); self.draw_map(); self.draw_convergence()
        self.refresh_report(result["elapsed"])
        self.conv_note.configure(text=f"Frank–Wolfe: {len(self.convergence)-1} итераций • gap: {self.nonlinear_diagnostics.get('frank_wolfe_gap',0):.6g} • релаксация: {self.nonlinear_diagnostics.get('relaxation_objective',0):.2f} • {'критерий выполнен' if self.nonlinear_diagnostics.get('converged') else 'лимит итераций'}")
        self.status.set("Расчёт завершён. Сравнение трёх алгоритмов обновлено.")
        self.log(f"Расчёт завершён: {len(self.routes)} альтернатив; сравнение 3 алгоритмов; {result['elapsed']:.3f} с.")
        if getattr(self,"_open_comparison_after_calc",False):
            self._open_comparison_after_calc=False
            self._show_comparison()

    def _calculation_failed(self,error):
        self._calculation_running=False; self.root.configure(cursor="")
        self.status.set("Не удалось завершить расчёт.")
        self.log(f"Ошибка расчёта: {error}")
        messagebox.showerror("Ошибка расчёта",error)

    def compare_algorithms(self):
        # Каждый запуск сравнения пересчитывает все методы на текущих точках
        # и настройках, а не показывает устаревшие результаты предыдущего запуска.
        if self._calculation_running:
            self._open_comparison_after_calc=True
            self.status.set("Сравнение откроется после завершения расчётов…")
            return
        if not self.net or not self.start or not self.finish:
            return messagebox.showwarning("Не хватает данных","Сначала загрузите карту и выберите начало и финиш.")
        self._open_comparison_after_calc=True
        self.calculate()

    def _show_comparison(self):
        for i in self.alg_table.get_children():self.alg_table.delete(i)
        for r in self.comparison:
            self.alg_table.insert("","end",values=(r["algorithm"],f'{r["distance_m"]/1000:.3f}',f'{r["objective"]:.2f}',f'{r["seconds"]:.4f}',r["node_count"]))
        self.nb.select(self.tab_alg)
        self.log("Показано сравнение Дейкстры, A* и нелинейной оптимизации.")
    def refresh_results(self):
        for i in self.route_list.get_children():self.route_list.delete(i)
        for i,r in enumerate(self.routes):self.route_list.insert("","end",iid=str(i),values=(f'{r["distance_m"]/1000:.3f}',f'{r["objective"]:.2f}'))
        for i in self.alg_table.get_children():self.alg_table.delete(i)
        for r in self.comparison:self.alg_table.insert("","end",values=(r["algorithm"],f'{r["distance_m"]/1000:.3f}',f'{r["objective"]:.2f}',f'{r["seconds"]:.4f}',r["node_count"]))
    def select_route(self,e=None):
        sel=self.route_list.selection()
        if sel and self.routes:
            # Меняем только толщину/выделение маршрута, не перестраивая карту.
            self.refresh_map_overlays(int(sel[0]))
    def draw_map(self,selected=0):
        if not hasattr(self,"canvas"): return
        if getattr(self,"_qt_map_enabled",False):
            self.canvas.delete("all")
            self.canvas.create_text(
                max(100,self.map_viewport.winfo_width())/2,
                max(100,self.map_viewport.winfo_height())/2,
                text="Нажмите «Показать карту здесь», чтобы открыть карту в этой вкладке.",
                fill="#52645a",font=("Segoe UI",13),justify="center")
            self._qt_write_state()
            return
        c=self.canvas
        # Перед перерисовкой переносим физический сдвиг окна Canvas в логическую
        # pan-позицию. Для обычного движения мыши этот код не вызывается.
        if self.net and self._buffer_view_w > 0 and self._buffer_view_h > 0:
            shift_x = self._surface_left + self._buffer_view_w/2
            shift_y = self._surface_top + self._buffer_view_h/2
            if shift_x or shift_y:
                self.pan = (self.pan[0] + shift_x, self.pan[1] + shift_y)
        self._map_draw_token += 1
        token=self._map_draw_token
        if self._map_draw_job is not None:
            try: self.root.after_cancel(self._map_draw_job)
            except Exception: pass
            self._map_draw_job=None
        c.delete("all")
        if not self.net:
            vw=max(100,self.map_viewport.winfo_width()); vh=max(100,self.map_viewport.winfo_height())
            c.place_configure(x=0,y=0,width=vw,height=vh)
            self._surface_left=0; self._surface_top=0
            c.create_text(vw/2,vh/2,text="Откройте файл карты",fill="#68756b",font=("Segoe UI",14))
            return
        # Буфер 2x2 окна: пользователь может сдвигать его, не создавая
        # новые линии/полигоны при каждом событии мыши.
        vw=max(100,self.map_viewport.winfo_width()); vh=max(100,self.map_viewport.winfo_height())
        self._buffer_view_w=vw; self._buffer_view_h=vh
        w=2*vw; h=2*vh
        self._surface_left=-vw/2; self._surface_top=-vh/2
        c.place_configure(x=round(self._surface_left),y=round(self._surface_top),width=w,height=h)
        # Кэшируем преобразование координат один раз на кадр: раньше
        # project() повторно вычислял географические границы и масштаб
        # для каждой вершины каждой дороги и каждого полигона.
        a,b,lo,hi,cl=self.extents()
        x0,x1=lo*cl,hi*cl; dx=max(1e-12,x1-x0); dy=max(1e-12,b-a)
        pad=24; scale=min((vw-2*pad)/dx,(vh-2*pad)/dy)
        ox=(vw-dx*scale)/2; oy=(vh-dy*scale)/2
        zoom=self.zoom; pan_x,pan_y=self.pan
        def map_project(lat,lon):
            bx=ox+(lon*cl-x0)*scale
            by=vh-(oy+(lat-a)*scale)
            return vw+(bx-vw/2)*zoom+pan_x, vh+(by-vh/2)*zoom+pan_y
        corners=[self.unproject(0,0),self.unproject(w,0),self.unproject(0,h),self.unproject(w,h)]
        view=(min(q[0] for q in corners),max(q[0] for q in corners),min(q[1] for q in corners),max(q[1] for q in corners))
        segments=self.net.visible_render_segments(view)
        features=self.net.visible_features(view)
        # На общем обзоре показываем все найденные в окне дороги:
        # прореживание давало визуальные разрывы и короткие обрывки улиц.
        # При сильном приближении сохраняем ограничение нагрузки, а отрисовка
        # всё равно выполняется небольшими пакетами через after().
        if self.zoom >= 1.5:
            road_budget = 18000 if self.zoom < 3.0 else 26000
            if len(segments) > road_budget:
                stride = math.ceil(len(segments) / road_budget)
                segments = segments[::stride]
        feature_budget = 0 if self.zoom < 1.25 else (900 if self.zoom < 2.5 else 2200)
        c.create_rectangle(0,0,w,h,fill="#f3f1e9",outline="",tags="base")
        # Сводная информация отображается в верхней панели, а не поверх карты.
        if hasattr(self, "map_label"):
            self.map_label.configure(
                text=(f"{os.path.basename(self.map_file)} • "
                      f"{self.net.g.number_of_nodes():,} узлов • "
                      f"{self.net.g.number_of_edges():,} связей • "
                      f"{len(self.net.features):,} объектов • "
                      f"масштаб {self.zoom:.1f}×")
            )
        # Draw land cover and buildings first, roads on top. Polygon rendering is chunked too.
        palette={"building":("#d8d2c8","#c4bbae"),"water":("#a9d8ec","#79bddb"),"riverbank":("#a9d8ec","#79bddb"),"lake":("#a9d8ec","#79bddb"),"forest":("#c8dfbd","#a9c99c"),"wood":("#c8dfbd","#a9c99c"),"park":("#d7e9c8","#b7d5a8"),"garden":("#dcebcf","#bfd8b0"),"grass":("#e0ebd2","#c9ddb8"),"meadow":("#e6edcf","#d0dfb4"),"farmland":("#eee6c9","#d9cda9"),"residential":("#eee9df","#ded6c9"),"industrial":("#e8e1dc","#d3c7be"),"wetland":("#d3e6df","#b3d3c9"),"scrub":("#d9e5c9","#bfd1a8"),"heath":("#e1e7ce","#c9d4ae"),"cemetery":("#d9e5d2","#bdcfb6"),"playground":("#e8e9c7","#d4d69f"),"recreation_ground":("#dce9cc","#c2d8b2"),"nature_reserve":("#cfe2c5","#a9c99d"),"golf_course":("#d6e8c8","#b7d5a8"),"wetland":("#d3e6df","#b3d3c9")}
        def feature_enabled(kind):
            if kind=="building": return bool(self.show_buildings.get())
            if kind in {"water","riverbank","lake"}: return bool(self.show_water.get())
            return bool(self.show_green.get())
        # Не перебираем отключённые слои. На дальнем масштабе полигоны
        # вообще не нужны: достаточно дорожного каркаса.
        if feature_budget <= 0:
            features = []
        else:
            features = [item for item in features if feature_enabled(item[0])]
            if len(features) > feature_budget:
                stride=math.ceil(len(features)/feature_budget)
                features=features[::stride]
        def draw_features(pos=0):
            if token != self._map_draw_token:return
            stop=min(pos+100,len(features))
            for kind,poly in features[pos:stop]:
                if not feature_enabled(kind):continue
                coords=[]
                for lat,lon in poly:
                    x,y=map_project(lat,lon)
                    coords.extend((x,y))
                if len(coords)>=6:
                    fill,outline=palette.get(kind,("#e2e6dc","#cbd2c5"))
                    c.create_polygon(*coords,fill=fill,outline=outline,width=1,tags="land_feature")
            if stop<len(features):self._map_draw_job=self.root.after(3,lambda:draw_features(stop))
            else:draw_roads()
        c.create_text(1.5*vw-12,vh/2+10,anchor="ne",text="Отрисовка карты…",fill="#65756a",tags="draw_status")
        def finish_overlay():
            if token != self._map_draw_token: return
            c.delete("draw_status")
            self.refresh_map_overlays(selected, project=map_project, viewport=(vw, vh, w, h))
            self._map_draw_job=None
        # Рисуем небольшими порциями, чтобы Tkinter не зависал и окно не белело.
        batch_size=650
        def draw_chunk(pos=0):
            if token != self._map_draw_token: return
            stop=min(pos+batch_size,len(segments))
            for u,v in segments[pos:stop]:
                x1,y1=map_project(*self.net.coords[u]); x2,y2=map_project(*self.net.coords[v])
                # Отсекаем линии далеко за экраном.
                if max(x1,x2)<-20 or min(x1,x2)>w+20 or max(y1,y2)<-20 or min(y1,y2)>h+20: continue
                kind=self.net.g[u][v].get("highway","road")
                if kind in {"motorway","motorway_link","trunk","trunk_link"}: color,width="#e7a36d",2
                elif kind in {"primary","primary_link","secondary","secondary_link"}: color,width="#f4c982",1.6
                else: color,width="#ffffff",1.0
                c.create_line(x1,y1,x2,y2,fill=color,width=width,tags="road")
            if stop < len(segments):
                self._map_draw_job=self.root.after(3,lambda:draw_chunk(stop))
            else: finish_overlay()
        def draw_roads():
            if token==self._map_draw_token: draw_chunk()
        draw_features()
    def _qt_write_state(self):
        if not self.net:
            return
        if hasattr(self,"map_label"):
            self.map_label.configure(
                text=(f"{os.path.basename(self.map_file)} • "
                      f"{self.net.g.number_of_nodes():,} узлов • "
                      f"{self.net.g.number_of_edges():,} связей • "
                      f"{len(self.net.features):,} объектов")
            )
        if not self._qt_paths:
            return
        state_path, result_path, data_path = self._qt_paths
        highlighted=getattr(self,"_highlighted_street",None)
        focus=None
        if highlighted and highlighted[1]:
            pts=highlighted[1]
            focus=[sum(p[0] for p in pts)/len(pts),sum(p[1] for p in pts)/len(pts)]
        payload = {
            "pick_mode": self.pick_mode.get(),
            "start": list(self.start) if self.start else None,
            "finish": list(self.finish) if self.finish else None,
            "zones": self.zones,
            "routes": [{"coords":[list(p) for p in r.get("coords",[])]} for r in self.routes],
            "selected_route": int(self.route_list.selection()[0]) if hasattr(self,"route_list") and self.route_list.selection() else 0,
            "buildings": bool(self.show_buildings.get()) if hasattr(self,"show_buildings") else False,
            "green": bool(self.show_green.get()) if hasattr(self,"show_green") else True,
            "water": bool(self.show_water.get()) if hasattr(self,"show_water") else True,
            "street_names": bool(self.show_street_names.get()) if hasattr(self,"show_street_names") else False,
            "focus": focus,
            "focus_seq": int(getattr(self,"_street_focus_seq",0)),
            "highlight": [list(p) for p in highlighted[1]] if highlighted else [],
            "view_seq": int(self._qt_view_seq),
            "view_action": self._qt_view_action,
            "view_factor": float(self._qt_view_factor),
        }
        try:
            tmp=state_path+".tmp"
            with open(tmp,"w",encoding="utf-8") as f: json.dump(payload,f,ensure_ascii=False)
            os.replace(tmp,state_path)
        except OSError as exc:
            self.log(f"Не удалось обновить состояние карты Qt: {exc}")

    def _qt_send_view_action(self, action, factor=1.0):
        if not self._qt_paths:
            return
        self._qt_view_seq += 1
        self._qt_view_action = action
        self._qt_view_factor = float(factor)
        self._qt_write_state()

    def open_qt_map(self):
        if not self.net:
            return messagebox.showwarning("Нет карты","Сначала загрузите PBF-карту.")
        if self._qt_process is not None and self._qt_process.poll() is None:
            self.status.set("Окно плавной карты уже открыто.")
            return
        try:
            base=os.path.join(tempfile.gettempdir(),"RouteOptimizerQt")
            os.makedirs(base,exist_ok=True)
            data_path=os.path.join(base,"map_data.pkl")
            state_path=os.path.join(base,"map_state.json")
            result_path=os.path.join(base,"map_result.json")
            # Передаём только данные отображения. Полный граф маршрутизации остаётся
            # в главном процессе и продолжает использоваться исходными алгоритмами.
            # Rebuild a display-only index that includes long segments in every
            # intersected cell, preventing visible road fragments at viewport edges.
            qgrid={}; qedges=[]
            b0,b1,l0,l1=self.net.bounds; n=32
            latspan=max(1e-12,b1-b0); lonspan=max(1e-12,l1-l0)
            for u,v in self.net.render_segments:
                qedges.append((u,v,self.net.g[u][v].get("highway","road")))
                a,b=self.net.coords[u],self.net.coords[v]
                gx0=max(0,min(n-1,int((min(a[1],b[1])-l0)/lonspan*n)))
                gx1=max(0,min(n-1,int((max(a[1],b[1])-l0)/lonspan*n)))
                gy0=max(0,min(n-1,int((min(a[0],b[0])-b0)/latspan*n)))
                gy1=max(0,min(n-1,int((max(a[0],b[0])-b0)/latspan*n)))
                if (gx1-gx0+1)*(gy1-gy0+1)>100:
                    cells=[((gx0+gx1)//2,(gy0+gy1)//2)]
                else:
                    cells=[(gx,gy) for gy in range(gy0,gy1+1) for gx in range(gx0,gx1+1)]
                idx=len(qedges)-1
                for cell in cells: qgrid.setdefault(cell,[]).append(idx)
            # Re-index polygon features to the same 32x32 cells as roads.
            qfgrid={}
            for fi,(kind,poly) in enumerate(self.net.features):
                if not poly: continue
                xs=[pt[1] for pt in poly]; ys=[pt[0] for pt in poly]
                fx0=max(0,min(n-1,int((min(xs)-l0)/lonspan*n)))
                fx1=max(0,min(n-1,int((max(xs)-l0)/lonspan*n)))
                fy0=max(0,min(n-1,int((min(ys)-b0)/latspan*n)))
                fy1=max(0,min(n-1,int((max(ys)-b0)/latspan*n)))
                if (fx1-fx0+1)*(fy1-fy0+1)>180:
                    continue
                feature_cells=[(gx,gy) for gy in range(fy0,fy1+1) for gx in range(fx0,fx1+1)]
                for cell in feature_cells: qfgrid.setdefault(cell,[]).append(fi)
            display_ids={node for edge in qedges for node in edge[:2]}
            display_coords={node:self.net.coords[node] for node in display_ids}
            payload={
                "bounds":self.net.bounds,
                "coords":display_coords,
                "edges":qedges,
                "features":self.net.features,
                "grid":qgrid,
                "grid_size":n,
                "feature_grid":qfgrid,
                "streets":self.net.street_geometries[:6000],
            }
            tmp=data_path+".tmp"
            with open(tmp,"wb") as f: pickle.dump(payload,f,protocol=pickle.HIGHEST_PROTOCOL)
            os.replace(tmp,data_path)
            self._qt_paths=(state_path,result_path,data_path)
            self._qt_last_seq=0
            self._qt_write_state()
            if os.path.exists(result_path): os.remove(result_path)
            app_dir=(os.path.dirname(sys.executable) if getattr(sys,"frozen",False)
                     else os.path.dirname(os.path.abspath(__file__)))
            self.map_viewport.update_idletasks()
            host_hwnd = str(int(self.map_viewport.winfo_id()))
            if getattr(sys,"frozen",False):
                viewer=os.path.join(app_dir,"RouteMap","RouteMap.exe")
                command=[viewer,data_path,state_path,result_path,host_hwnd]
            else:
                viewer=os.path.join(app_dir,"qt_map_viewer.py")
                command=[sys.executable,viewer,data_path,state_path,result_path,host_hwnd]
            if not os.path.isfile(viewer):
                raise FileNotFoundError("Не найден модуль карты рядом с программой: "+viewer)
            self._qt_process=subprocess.Popen(command,cwd=app_dir)
            self.status.set("Карта встроена во вкладку. Перетаскивание и масштабирование выполняются прямо здесь.")
            self.log("Запущен встроенный просмотр карты Qt.")
            self.root.after(350,self._qt_poll_result)
        except Exception as exc:
            self._qt_process=None
            messagebox.showerror("Не удалось открыть карту Qt",
                f"{exc}\n\nПроверьте установку PySide6: py -3.11 -m pip install PySide6")
            self.log(f"Ошибка запуска карты Qt: {exc}")

    def _qt_poll_result(self):
        if not self._qt_paths:
            return
        state_path,result_path,data_path=self._qt_paths
        try:
            if os.path.isfile(result_path):
                with open(result_path,"r",encoding="utf-8") as f: action=json.load(f)
                seq=int(action.get("seq",0))
                if seq>self._qt_last_seq:
                    self._qt_last_seq=seq
                    if action.get("action")=="pick":
                        point=tuple(action.get("point",()))
                        mode=action.get("mode")
                        if len(point)==2 and self.net:
                            if mode=="start":
                                self.start=point; self.pick_mode.set("finish")
                                self.routes=[]; self.comparison=[]
                                self.status.set("Начальная точка выбрана. Выберите финиш в окне карты.")
                            elif mode=="finish":
                                self.finish=point; self.routes=[]; self.comparison=[]
                                self.status.set("Конечная точка выбрана. Можно рассчитывать маршрут.")
                            else:
                                self.zones.append({"lat":point[0],"lon":point[1],
                                    "radius":float(self.zone_radius.get()),
                                    "weight":float(self.zone_weight.get())})
                                self.refresh_zones()
                                self.status.set("Добавлена зона нелинейного штрафа.")
                            self.refresh_points()
                            self._qt_write_state()
                            self.log("Точка выбрана в окне Qt: "+str(mode))
        except (OSError,ValueError,TypeError) as exc:
            self.log(f"Ошибка обмена с окном карты Qt: {exc}")
        if self._qt_process is not None and self._qt_process.poll() is None:
            self.root.after(300,self._qt_poll_result)
        else:
            self._qt_process=None

    def _sync_street_button(self):
        if hasattr(self, "street_toggle_button"):
            self.street_toggle_button.configure(
                text="Скрыть улицы" if self.show_street_names.get() else "Показать улицы"
            )

    def toggle_street_names(self):
        if not self.net:
            return messagebox.showinfo("Нет карты", "Сначала загрузите карту.")
        self.show_street_names.set(0 if self.show_street_names.get() else 1)
        self._sync_street_button()
        # Подписи — отдельный слой: переключение не перерисовывает базовую карту.
        self.refresh_map_overlays()

    def refresh_map_overlays(self, selected=0, project=None, viewport=None):
        """Обновляет только маршрут, маркеры, зоны и подписи улиц."""
        if not getattr(self, "net", None) or not hasattr(self, "canvas"):
            return
        if getattr(self, "_qt_map_enabled", False):
            self._qt_write_state()
            return
        c = self.canvas
        if project is None:
            project = self.project
        if viewport is None:
            vw=max(100,self._buffer_view_w or self.map_viewport.winfo_width())
            vh=max(100,self._buffer_view_h or self.map_viewport.winfo_height())
            w, h = 2*vw, 2*vh
        else:
            vw, vh, w, h = viewport
        for tag in ("route", "marker", "zone", "street_label", "street_highlight"):
            c.delete(tag)
        for i, route in enumerate(self.routes):
            pts=[q for point in route.get("coords", []) for q in project(*point)]
            if len(pts)>=4:
                c.create_line(*pts,fill=COLORS[i%len(COLORS)],width=4 if i==selected else 2,tags="route")
        for point,col,tag in [(self.start,"#16803c","A"),(self.finish,"#c62828","B")]:
            if point:
                x,y=project(*point)
                c.create_oval(x-8,y-8,x+8,y+8,fill=col,outline="white",width=2,tags="marker")
                c.create_text(x+13,y-11,text=tag,fill=col,font=("Segoe UI",11,"bold"),tags="marker")
        for i,z in enumerate(self.zones):
            x,y=project(z["lat"],z["lon"])
            # Радиус зоны масштабируется с картой и остаётся читаемым.
            rr=max(7,min(42,float(z.get("radius",0))*self.zoom/250.0))
            c.create_oval(x-rr,y-rr,x+rr,y+rr,outline="#d97706",fill="#f59e0b",stipple="gray25",dash=(4,3),width=2,tags="zone")
            c.create_oval(x-5,y-5,x+5,y+5,fill="#b45309",outline="white",width=1,tags="zone")
            c.create_text(x,y-rr-9,text=f"Штраф {i+1}",fill="#92400e",font=("Segoe UI",8,"bold"),tags="zone")
        if self.show_street_names.get() and self.zoom >= 0.95:
            # На карте показываем только подписи, попадающие в видимую область.
            # Простая сетка не даёт надписям накладываться друг на друга.
            occupied=set(); shown=0
            streets=self.net.street_geometries
            for street_name, street_pts in streets[:2500]:
                if not street_pts: continue
                if self._highlighted_street and street_name == self._highlighted_street[0]:
                    pts=[q for point in street_pts for q in project(*point)]
                    if len(pts)>=4:
                        c.create_line(*pts,fill="#2563eb",width=5,capstyle="round",joinstyle="round",tags="street_highlight")
                lat,lon=street_pts[len(street_pts)//2]
                sx,sy=project(lat,lon)
                # Canvas находится в 2x2 буфере, окно просмотра — центральная четверть.
                if not (vw/2+12 <= sx <= 1.5*vw-12 and vh/2+12 <= sy <= 1.5*vh-12):
                    continue
                cell=(int(sx//190),int(sy//42))
                if cell in occupied: continue
                occupied.add(cell)
                label=street_name.strip()
                if not label: continue
                width=min(220,max(42,len(label)*6.5+16))
                c.create_rectangle(sx-width/2,sy-9,sx+width/2,sy+9,
                                   fill="#fffdf5",outline="#cbd5c0",width=1,tags="street_label")
                c.create_text(sx,sy,text=label,fill="#344b3b",
                              font=("Segoe UI",9,"bold"),tags="street_label")
                shown+=1
                if shown>=55: break
        self._sync_street_button()

    def draw_convergence(self):
        if not hasattr(self,"conv_canvas"):return
        c=self.conv_canvas;c.delete("all");w=max(300,c.winfo_width());h=max(160,c.winfo_height());pad=42
        if not getattr(self,"convergence",None):c.create_text(w/2,h/2,text="Нет данных для графика",fill="#777");return
        vals=self.convergence;lo=min(vals);hi=max(vals);span=max(1e-9,hi-lo)
        c.create_line(pad,pad,pad,h-pad,fill="#68756b");c.create_line(pad,h-pad,w-pad,h-pad,fill="#68756b")
        pts=[]
        for i,v in enumerate(vals):pts.extend((pad+i*(w-2*pad)/max(1,len(vals)-1),h-pad-(v-lo)/span*(h-2*pad)))
        if len(pts)>=4:c.create_line(*pts,fill="#1976d2",width=3,smooth=True)
        c.create_text(pad,12,anchor="w",text=f"Целевая функция: {hi:.2f} → {lo:.2f}",fill="#34495e")
        for i in range(len(vals)):c.create_oval(pts[2*i]-3,pts[2*i+1]-3,pts[2*i]+3,pts[2*i+1]+3,fill="#1976d2",outline="")
        c.create_text(w/2,h-8,text="Номер итерации",fill="#555")
    def refresh_report(self,elapsed=None):
        for i in self.report_text.get_children():self.report_text.delete(i)
        rows=[("Файл карты",os.path.basename(self.map_file)),("Узлы дорожного графа",f"{self.net.g.number_of_nodes():,}"), ("Направленные связи",f"{self.net.g.number_of_edges():,}"),("Число зон штрафа",str(len(self.zones))),("Найдено альтернатив",str(len(self.routes))),("Коэффициент α",str(self.alpha.get())),("Мягкое ограничение, радиус",f"{self.avoid_radius.get():.0f} м"),("Событий в журнале",str(len(self.events)))]
        if elapsed is not None:rows.append(("Время последнего расчёта",f"{elapsed:.4f} с"))
        diag=getattr(self,"nonlinear_diagnostics",{})
        if diag:
            rows.extend([("Итерации Frank–Wolfe",str(diag.get("iterations"))),
                         ("Frank–Wolfe gap",f"{diag.get('frank_wolfe_gap',0):.6g}"),
                         ("Критерий сходимости", "выполнен" if diag.get("converged") else "лимит итераций"),
                         ("Экспозиция выбранного пути",f"{diag.get('exposure',0):.6f}")])
        for i,r in enumerate(self.routes,1):rows.append((f"Маршрут {i}",f"{r['distance_m']/1000:.3f} км; цель {r['objective']:.2f}; узлов {r['node_count']}"))
        for row in rows:self.report_text.insert("","end",values=row)
    def report_data(self):
        return {"created_at":datetime.now().isoformat(timespec="seconds"),"map_file":self.map_file,"settings":self.settings(),"max_distance_km":self.max_distance.get(),"routes":[{"route_number":i+1,"method":r["method"],"distance_m":r["distance_m"],"exposure":r.get("exposure"),"objective":r["objective"],"node_count":r["node_count"],"coordinates":r["coords"]} for i,r in enumerate(self.routes)],"algorithm_comparison":self.comparison,"nonlinear_diagnostics":getattr(self,"nonlinear_diagnostics",{}),"convergence":getattr(self,"convergence",[]),"frank_wolfe_gaps":getattr(self,"fw_gaps",[]),"events":self.events}
    def export_csv(self):
        if not self.routes and not self.events:return messagebox.showinfo("Нет данных","Сначала выполните расчёт или соберите журнал.")
        p=filedialog.asksaveasfilename(defaultextension=".csv",filetypes=[("CSV","*.csv")],initialfile="route_optimizer_report.csv")
        if not p:return
        with open(p,"w",newline="",encoding="utf-8-sig") as f:
            w=csv.writer(f,delimiter=";");w.writerow(["Маршрут","Алгоритм","Длина, м","Экспозиция","Целевая функция","Количество узлов"])
            for i,r in enumerate(self.routes,1):w.writerow([i,r["method"],f'{r["distance_m"]:.2f}',f'{r.get("exposure",0):.6f}',f'{r["objective"]:.4f}',r["node_count"]])
            w.writerow([]);w.writerow(["Сравнение алгоритмов"])
            w.writerow(["Алгоритм","Длина, м","Экспозиция/цель","Время, с","Узлов"])
            for r in self.comparison:w.writerow([r["algorithm"],f'{r["distance_m"]:.2f}',f'{r["objective"]:.4f}',f'{r["seconds"]:.4f}',r["node_count"]])
            w.writerow([]);w.writerow(["Диагностика нелинейной оптимизации"])
            for k,v in getattr(self,"nonlinear_diagnostics",{}).items():w.writerow([k,v])
            w.writerow([]);w.writerow(["Время","Событие"])
            for e in self.events:w.writerow([e["time"],e["event"]])
        self.log(f"CSV экспортирован: {p}");messagebox.showinfo("Экспорт",f"CSV сохранён:\n{p}")
    def export_json(self):
        if not self.routes and not self.events:return messagebox.showinfo("Нет данных","Сначала выполните расчёт или соберите журнал.")
        p=filedialog.asksaveasfilename(defaultextension=".json",filetypes=[("JSON","*.json")],initialfile="route_optimizer_report.json")
        if not p:return
        with open(p,"w",encoding="utf-8") as f:json.dump(self.report_data(),f,ensure_ascii=False,indent=2)
        self.log(f"JSON экспортирован: {p}");messagebox.showinfo("Экспорт",f"JSON сохранён:\n{p}")
    def export_log(self):
        p=filedialog.asksaveasfilename(defaultextension=".csv",filetypes=[("CSV","*.csv")],initialfile="events.csv")
        if not p:return
        with open(p,"w",newline="",encoding="utf-8-sig") as f:w=csv.DictWriter(f,fieldnames=["time","event"],delimiter=";");w.writeheader();w.writerows(self.events)
        self.log(f"Журнал сохранён: {p}")
    def clear_log_view(self):
        for i in self.logbox.get_children():self.logbox.delete(i)
        self.log("Очищено только отображение журнала; история событий сохранена в памяти.")
    def export_excel(self):
        try:from openpyxl import Workbook
        except ImportError:return messagebox.showerror("Нет библиотеки","Установите openpyxl из локальной папки wheels.")
        p=filedialog.asksaveasfilename(defaultextension=".xlsx",filetypes=[("Excel","*.xlsx")],initialfile="route_optimizer_report.xlsx")
        if not p:return
        wb=Workbook();ws=wb.active;ws.title="Маршруты";ws.append(["№","Алгоритм","Длина, м","Экспозиция","Целевая функция","Узлов"])
        for i,r in enumerate(self.routes,1):ws.append([i,r["method"],r["distance_m"],r.get("exposure",0),r["objective"],r["node_count"]])
        ws2=wb.create_sheet("Сравнение");ws2.append(["Алгоритм","Длина, м","Целевая функция","Время, с","Узлов"])
        for r in self.comparison:ws2.append([r["algorithm"],r["distance_m"],r["objective"],r["seconds"],r["node_count"]])
        ws3=wb.create_sheet("Параметры оптимизации");ws3.append(["Показатель","Значение"])
        for k,v in getattr(self,"nonlinear_diagnostics",{}).items():ws3.append([k,str(v)])
        ws4=wb.create_sheet("Сходимость");ws4.append(["Итерация","Целевая функция релаксации","Frank-Wolfe gap"])
        hist=getattr(self,"convergence",[]);gaps=getattr(self,"fw_gaps",[])
        for j,value in enumerate(hist):ws4.append([j,value,gaps[j-1] if j>0 and j-1<len(gaps) else None])
        ws5=wb.create_sheet("Журнал");ws5.append(["Время","Событие"])
        for e in self.events:ws5.append([e["time"],e["event"]])
        for sh in wb.worksheets:
            sh.freeze_panes="A2"
            for col in sh.columns:
                letter=col[0].column_letter;sh.column_dimensions[letter].width=min(55,max(14,max(len(str(cell.value or "")) for cell in col)+2))
        wb.save(p);self.log(f"Excel экспортирован: {p}");messagebox.showinfo("Экспорт",f"Excel сохранён:\n{p}")
    def export_pdf(self):
        try:from reportlab.lib.pagesizes import A4;from reportlab.pdfbase import pdfmetrics;from reportlab.pdfbase.ttfonts import TTFont;from reportlab.platypus import SimpleDocTemplate,Paragraph,Spacer,Table,TableStyle;from reportlab.lib import colors;from reportlab.lib.styles import getSampleStyleSheet
        except ImportError:return messagebox.showerror("Нет библиотеки","Установите reportlab из локальной папки wheels.")
        p=filedialog.asksaveasfilename(defaultextension=".pdf",filetypes=[("PDF","*.pdf")],initialfile="route_optimizer_report.pdf")
        if not p:return
        styles=getSampleStyleSheet();font="Helvetica";font_path=os.path.join(os.environ.get("WINDIR","C:\\Windows"),"Fonts","arial.ttf")
        if os.path.exists(font_path):pdfmetrics.registerFont(TTFont("ArialLocal",font_path));font="ArialLocal"
        styles["Title"].fontName=font;styles["Normal"].fontName=font
        doc=SimpleDocTemplate(p,pagesize=A4);story=[Paragraph("Отчёт — Моделирование работы нелинейного программирования в задачах поиска оптимального маршрута",styles["Title"]),Spacer(1,12),Paragraph(f"Дата: {datetime.now():%d.%m.%Y %H:%M:%S}",styles["Normal"]),Paragraph(f"Карта: {os.path.basename(self.map_file) or 'не загружена'}",styles["Normal"]),Spacer(1,10)]
        data=[["№","Метод","Длина, км","Целевая функция","Узлы"]]
        for i,r in enumerate(self.routes,1):data.append([str(i),r["method"],f'{r["distance_m"]/1000:.3f}',f'{r["objective"]:.2f}',str(r["node_count"])])
        if len(data)==1:data.append(["—","Нет рассчитанных маршрутов","—","—","—"])
        table=Table(data,repeatRows=1);table.setStyle(TableStyle([("BACKGROUND",(0,0),(-1,0),colors.HexColor("#dce7e0")),("GRID",(0,0),(-1,-1),.5,colors.grey),("FONTNAME",(0,0),(-1,-1),font),("FONTSIZE",(0,0),(-1,-1),8)]));story.extend([table,Spacer(1,14),Paragraph("Сравнение алгоритмов",styles["Heading2"])])
        cmp=[["Алгоритм","Длина, м","Цель","Время, с"]]+[[r["algorithm"],f'{r["distance_m"]:.1f}',f'{r["objective"]:.2f}',f'{r["seconds"]:.4f}'] for r in self.comparison]
        if len(cmp)>1:
            t=Table(cmp,repeatRows=1);t.setStyle(TableStyle([("GRID",(0,0),(-1,-1),.5,colors.grey),("FONTNAME",(0,0),(-1,-1),font)]));story.append(t)
        story.extend([Spacer(1,12),Paragraph(f"Зон штрафа: {len(self.zones)}; α = {self.alpha.get():.2f}; событий журнала: {len(self.events)}",styles["Normal"])])
        diag=getattr(self,"nonlinear_diagnostics",{})
        if diag:
            story.extend([Spacer(1,8),Paragraph("Диагностика нелинейной оптимизации",styles["Heading2"])])
            diag_table=[["Показатель","Значение"]]+[[str(k),str(v)] for k,v in diag.items()]
            dt=Table(diag_table,repeatRows=1);dt.setStyle(TableStyle([("GRID",(0,0),(-1,-1),.5,colors.grey),("FONTNAME",(0,0),(-1,-1),font)]));story.append(dt)
        doc.build(story)
        self.log(f"PDF экспортирован: {p}");messagebox.showinfo("Экспорт",f"PDF сохранён:\n{p}")

if __name__ == "__main__":
    root=Tk(); app=App(root); root.mainloop()
