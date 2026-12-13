# -*- coding: utf-8 -*-
"""Единое настольное приложение Route Optimizer на PySide6."""
from __future__ import annotations
import os, sys, csv, json, math, time, shutil, tempfile, threading, uuid
from datetime import datetime
from pathlib import Path

from PySide6.QtCore import Qt, QObject, Signal, QTimer
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QTabWidget, QSplitter, QFrame, QLabel, QPushButton, QFileDialog, QMessageBox,
    QComboBox, QDoubleSpinBox, QSpinBox, QCheckBox, QRadioButton, QButtonGroup,
    QTableWidget, QTableWidgetItem, QListWidget, QListWidgetItem, QHeaderView,
    QGroupBox, QFormLayout, QPlainTextEdit, QProgressBar, QAbstractItemView
)

from routing_core import RoadNetwork
from nonlinear_optimizer import optimize_nonlinear, evaluate_path, generate_alternatives
from qt_map_viewer import MapView

APP_TITLE = "Моделирование работы нелинейного программирования в задачах поиска оптимального маршрута"

class Signals(QObject):
    loaded = Signal(object, object, str, float)
    failed = Signal(str)
    calculated = Signal(object, float)
    calc_failed = Signal(str)

class ConvergencePlot(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.values = []
        self.setMinimumHeight(230)
    def set_values(self, values):
        self.values = list(values or [])
        self.update()
    def paintEvent(self, event):
        from PySide6.QtGui import QPainter, QPen
        from PySide6.QtCore import QPointF
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        r = self.rect().adjusted(48, 18, -22, -34)
        p.setPen(QPen(Qt.gray, 1)); p.drawLine(r.left(), r.top(), r.left(), r.bottom()); p.drawLine(r.left(), r.bottom(), r.right(), r.bottom())
        if len(self.values) < 2:
            p.drawText(r, Qt.AlignCenter, "График появится после расчёта Frank–Wolfe")
            return
        lo, hi = min(self.values), max(self.values); span = max(1e-12, hi-lo)
        pts = [QPointF(r.left()+i*r.width()/(len(self.values)-1), r.bottom()-(v-lo)/span*r.height()) for i,v in enumerate(self.values)]
        p.setPen(QPen(Qt.GlobalColor.darkBlue, 2))
        for a,b in zip(pts,pts[1:]): p.drawLine(a,b)
        p.setPen(Qt.darkGray); p.drawText(4,16,f"{hi:.2f}"); p.drawText(4,self.height()-22,f"{lo:.2f}")
        p.drawText(r.left(),self.height()-8,"Итерация"); p.drawText(r.right()-170,14,f"{len(self.values)-1} итераций")

class RouteOptimizerWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle(APP_TITLE)
        self.resize(1500, 920); self.setMinimumSize(1120, 720)
        self.net = None; self.map_file = ""; self.start = None; self.finish = None
        self.zones = []; self.routes = []; self.comparison = []; self.events = []
        self.convergence = []; self.fw_gaps = []; self.nonlinear_diagnostics = {}
        self.selected_route = 0; self.loading = False; self.calculating = False
        self.pick_mode = "start"; self._map_view = None; self._map_paths = None
        self._map_seq = 0; self._load_started = 0
        self.signals = Signals()
        self.signals.loaded.connect(self._map_loaded); self.signals.failed.connect(self._map_failed)
        self.signals.calculated.connect(self._calculation_done); self.signals.calc_failed.connect(self._calculation_failed)
        self._build_ui()
        self._log("Программа запущена. Интерфейс работает в одном окне Qt.")

    def _style(self):
        self.setStyleSheet("""
        QWidget { background:#f4f6f9; color:#243247; font-family:'Segoe UI'; font-size:10pt; }
        QMainWindow { background:#eef1f5; }
        QFrame#Header { background:#ffffff; border:1px solid #e1e6ed; border-radius:10px; }
        QTabWidget::pane { border:1px solid #dce2ea; background:#fff; border-radius:8px; }
        QTabBar::tab { background:#e9edf3; padding:11px 18px; margin-right:3px; border-top-left-radius:7px; border-top-right-radius:7px; }
        QTabBar::tab:selected { background:#ffffff; color:#1769aa; font-weight:600; }
        QPushButton { background:#e7edf5; border:1px solid #d4dce7; border-radius:6px; padding:8px 13px; }
        QPushButton:hover { background:#dce8f6; }
        QPushButton#Primary { background:#1769aa; color:white; border:0; font-weight:600; }
        QPushButton#Primary:hover { background:#12588f; }
        QGroupBox { background:#fff; border:1px solid #e0e5ec; border-radius:8px; margin-top:12px; padding:12px; font-weight:600; }
        QGroupBox::title { subcontrol-origin:margin; left:12px; padding:0 5px; }
        QTableWidget, QListWidget, QPlainTextEdit { background:white; border:1px solid #dfe5ec; border-radius:6px; gridline-color:#e7ebf0; }
        QHeaderView::section { background:#edf1f6; border:0; padding:7px; font-weight:600; }
        QComboBox, QDoubleSpinBox, QSpinBox { background:white; border:1px solid #d5dde7; border-radius:5px; padding:6px; }
        QStatusBar { background:#e8edf3; }
        """)
    def _build_ui(self):
        self._style()
        central = QWidget(); root = QVBoxLayout(central); root.setContentsMargins(14,12,14,8); root.setSpacing(10)
        header = QFrame(); header.setObjectName("Header"); hl = QHBoxLayout(header); hl.setContentsMargins(16,12,16,12)
        title = QLabel(APP_TITLE); title.setFont(QFont("Segoe UI", 12, QFont.Bold)); title.setWordWrap(True)
        hl.addWidget(title,1)
        self.open_btn = QPushButton("Открыть карту"); self.open_btn.setObjectName("Primary"); self.open_btn.clicked.connect(self.choose_map); hl.addWidget(self.open_btn)
        lib_btn = QPushButton("Библиотека карт"); lib_btn.clicked.connect(self.show_map_library); hl.addWidget(lib_btn)
        self.calculate_btn = QPushButton("Рассчитать маршруты"); self.calculate_btn.setObjectName("Primary"); self.calculate_btn.clicked.connect(self.calculate); hl.addWidget(self.calculate_btn)
        root.addWidget(header)
        self.tabs = QTabWidget(); root.addWidget(self.tabs,1)
        self._build_map_tab(); self._build_algorithm_tab(); self._build_constraints_tab(); self._build_log_tab(); self._build_report_tab()
        self.setCentralWidget(central)
        self.statusBar().showMessage("Готово. Загрузите карту и выберите начало и финиш.")
        self.map_timer = QTimer(self); self.map_timer.timeout.connect(self._poll_map_pick); self.map_timer.start(250)

    def _build_map_tab(self):
        tab = QWidget(); layout = QVBoxLayout(tab); layout.setContentsMargins(10,10,10,10)
        toolbar = QHBoxLayout()
        self.map_name = QLabel("Карта не загружена"); self.map_name.setMinimumWidth(170)
        self.street_combo = QComboBox(); self.street_combo.setEditable(True); self.street_combo.setMinimumWidth(220); self.street_combo.setPlaceholderText("Название улицы")
        find = QPushButton("Найти улицу"); find.clicked.connect(self.find_street)
        fit = QPushButton("Вся карта"); fit.clicked.connect(self.fit_map)
        self.buildings = QCheckBox("Здания"); self.buildings.setChecked(True); self.buildings.toggled.connect(self._write_map_state)
        self.green = QCheckBox("Зелень"); self.green.setChecked(True); self.green.toggled.connect(self._write_map_state)
        self.water = QCheckBox("Вода"); self.water.setChecked(True); self.water.toggled.connect(self._write_map_state)
        self.street_names = QCheckBox("Названия улиц"); self.street_names.toggled.connect(self._write_map_state)
        for w in (self.map_name,self.street_combo,find,fit,self.buildings,self.green,self.water,self.street_names): toolbar.addWidget(w)
        toolbar.addStretch(1); layout.addLayout(toolbar)
        split = QSplitter(Qt.Horizontal)
        self.map_placeholder = QLabel("Откройте локальный файл карты OSM PBF"); self.map_placeholder.setAlignment(Qt.AlignCenter)
        self.map_placeholder.setStyleSheet("background:#e8eee8;border:1px solid #ccd6cf;border-radius:6px;color:#52645a;")
        self.map_splitter = split
        split.addWidget(self.map_placeholder)
        side = QWidget(); side.setMinimumWidth(260); side.setMaximumWidth(360); sl = QVBoxLayout(side)
        pts = QGroupBox("Точки маршрута"); pl = QVBoxLayout(pts)
        self.start_label = QLabel("Начало: не выбрано"); self.finish_label = QLabel("Финиш: не выбран")
        pl.addWidget(self.start_label); pl.addWidget(self.finish_label)
        mode_row = QHBoxLayout(); self.mode_group = QButtonGroup(self)
        for label,mode,checked in [("Начало","start",True),("Финиш","finish",False),("Зона штрафа","zone",False)]:
            rb=QRadioButton(label); rb.setProperty("pick_mode",mode); self.mode_group.addButton(rb); mode_row.addWidget(rb)
            if checked: rb.setChecked(True)
        self.mode_group.buttonToggled.connect(self._mode_changed); pl.addLayout(mode_row); sl.addWidget(pts)
        routes_box = QGroupBox("Альтернативные маршруты"); rl = QVBoxLayout(routes_box)
        self.route_table = QTableWidget(0,3); self.route_table.setHorizontalHeaderLabels(["№","Длина, км","Целевая функция"])
        self.route_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch); self.route_table.setSelectionBehavior(QAbstractItemView.SelectRows); self.route_table.itemSelectionChanged.connect(self._route_selected)
        rl.addWidget(self.route_table); sl.addWidget(routes_box,1)
        hint=QLabel("Щелчок по карте ставит выбранную точку. Перетаскивание перемещает карту, колесо мыши меняет масштаб.")
        hint.setWordWrap(True); sl.addWidget(hint)
        split.addWidget(side); split.setStretchFactor(0,1); split.setSizes([1100,320])
        layout.addWidget(split,1); self.tabs.addTab(tab,"Карта и маршруты")

    def _build_algorithm_tab(self):
        tab=QWidget(); l=QVBoxLayout(tab)
        row=QHBoxLayout(); info=QLabel("Сравнение трёх методов на одинаковых начальной и конечной точках и настройках штрафов."); info.setWordWrap(True); row.addWidget(info,1)
        b=QPushButton("Пересчитать сравнение"); b.clicked.connect(self.compare_algorithms); row.addWidget(b); l.addLayout(row)
        self.alg_table=QTableWidget(0,5); self.alg_table.setHorizontalHeaderLabels(["Алгоритм","Длина, км","Целевая функция","Время, с","Узлов пути"])
        self.alg_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch); l.addWidget(self.alg_table)
        group=QGroupBox("Сходимость нелинейной оптимизации Frank–Wolfe"); gl=QVBoxLayout(group)
        self.plot=ConvergencePlot(); gl.addWidget(self.plot)
        self.conv_note=QLabel("График появится после расчёта."); gl.addWidget(self.conv_note)
        l.addWidget(group,1); self.tabs.addTab(tab,"Сравнение алгоритмов")

    def _build_constraints_tab(self):
        tab=QWidget(); outer=QHBoxLayout(tab)
        box=QGroupBox("Параметры нелинейной модели"); form=QFormLayout(box)
        self.alpha=self._double(1,0,100,.1); self.zone_radius=self._double(300,25,10000,25)
        self.zone_weight=self._double(3,0,100,.5); self.avoid_radius=self._double(0,0,10000,50)
        self.avoid_weight=self._double(10,0,1000,1); self.max_distance=self._double(0,0,10000,1)
        self.route_count=QSpinBox(); self.route_count.setRange(3,5); self.route_count.setValue(5)
        for label,w in [("Коэффициент влияния штрафов α",self.alpha),("Радиус зоны, м",self.zone_radius),("Вес зоны",self.zone_weight),("Радиус мягкого ограничения, м (0 — выкл.)",self.avoid_radius),("Вес мягкого ограничения",self.avoid_weight),("Максимальная длина маршрута, км (0 — без лимита)",self.max_distance),("Число альтернатив",self.route_count)]: form.addRow(label,w)
        add=QPushButton("Добавить зону в центр карты"); add.clicked.connect(self.add_zone_center); form.addRow(add)
        self.zone_table=QTableWidget(0,4); self.zone_table.setHorizontalHeaderLabels(["№","Широта","Долгота","Радиус / вес"]); self.zone_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        form.addRow(self.zone_table)
        remove=QPushButton("Удалить выбранную зону"); remove.clicked.connect(self.remove_zone); form.addRow(remove)
        outer.addWidget(box,3)
        helpbox=QGroupBox("Математическая модель"); hl=QVBoxLayout(helpbox)
        helptext=QLabel("Нелинейная оптимизация Frank–Wolfe решает выпуклую релаксацию потока по рёбрам. Целевая функция: F(x) = L(x) + α·Q(x)²/Lref.\n\nL — суммарная длина; Q — суммарная экспозиция зон; Lref — масштаб длины. Для каждой зоны штраф зависит от расстояния до её центра.\n\nДейкстра и A* служат базовыми алгоритмами кратчайшего пути. Нелинейная модель выбирает путь с учётом длины и штрафов. Мягкое ограничение увеличивает стоимость прохождения рядом с зоной, но не является физическим запретом.")
        helptext.setWordWrap(True); hl.addWidget(helptext); hl.addStretch(1); outer.addWidget(helpbox,2)
        self.tabs.addTab(tab,"Ограничения и штрафы")

    def _build_log_tab(self):
        tab=QWidget(); l=QVBoxLayout(tab); row=QHBoxLayout()
        save=QPushButton("Сохранить журнал CSV"); save.clicked.connect(self.export_log); clear=QPushButton("Очистить отображение"); clear.clicked.connect(self.clear_log_view)
        row.addWidget(save); row.addWidget(clear); row.addStretch(1); l.addLayout(row)
        self.log_view=QPlainTextEdit(); self.log_view.setReadOnly(True); l.addWidget(self.log_view,1)
        self.tabs.addTab(tab,"Журнал событий")

    def _build_report_tab(self):
        tab=QWidget(); l=QVBoxLayout(tab)
        self.report_table=QTableWidget(0,2); self.report_table.setHorizontalHeaderLabels(["Показатель","Значение"]); self.report_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch); l.addWidget(self.report_table,1)
        row=QHBoxLayout()
        for label,fn in [("Excel",self.export_excel),("CSV",self.export_csv),("PDF",self.export_pdf),("JSON",self.export_json)]:
            b=QPushButton("Экспорт "+label); b.clicked.connect(fn); row.addWidget(b)
        row.addStretch(1); l.addLayout(row); self.tabs.addTab(tab,"Статистика и отчёты")

    @staticmethod
    def _double(value,lo,hi,step):
        w=QDoubleSpinBox(); w.setRange(lo,hi); w.setSingleStep(step); w.setDecimals(3); w.setValue(value); return w

    def _log(self,message):
        stamp=datetime.now().strftime("%d.%m.%Y %H:%M:%S")
        self.events.append({"time":datetime.now().isoformat(timespec="seconds"),"event":str(message)})
        if hasattr(self,"log_view"): self.log_view.appendPlainText(f"[{stamp}] {message}")
        if hasattr(self,"statusBar"): self.statusBar().showMessage(str(message),8000)

    def _maps_directory(self):
        # Единая постоянная папка. Для Windows возвращаем короткий DOS-путь,
        # чтобы нативный OSM/PyOsmium загрузчик не спотыкался о Unicode в имени профиля.
        base=os.environ.get("LOCALAPPDATA") or tempfile.gettempdir()
        folder=os.path.join(base,"RouteOptimizer","Maps")
        os.makedirs(folder,exist_ok=True)
        return self._windows_native_path(folder)

    @staticmethod
    def _windows_native_path(path):
        path=os.path.abspath(os.fspath(path))
        if os.name!="nt" or path.isascii():
            return path
        try:
            import ctypes
            get_short=ctypes.windll.kernel32.GetShortPathNameW
            get_short.argtypes=[ctypes.c_wchar_p,ctypes.c_wchar_p,ctypes.c_uint]
            get_short.restype=ctypes.c_uint
            size=get_short(path,None,0)
            if size:
                buf=ctypes.create_unicode_buffer(size+1)
                if get_short(path,buf,len(buf)) and buf.value and buf.value.isascii():
                    return buf.value
        except Exception:
            pass
        # Fallback: staging folder directly under the system drive (ASCII path).
        drive=os.environ.get("SystemDrive","C:")
        fallback=os.path.join(drive+os.sep,"RouteOptimizerMaps")
        os.makedirs(fallback,exist_ok=True)
        return fallback

    def show_map_library(self):
        from PySide6.QtWidgets import QDialog, QDialogButtonBox
        dlg=QDialog(self); dlg.setWindowTitle("Библиотека офлайн-карт"); dlg.resize(620,420)
        v=QVBoxLayout(dlg); v.addWidget(QLabel("Карты хранятся локально и доступны без интернета."))
        listing=QListWidget(); v.addWidget(listing,1); folder=self._maps_directory()
        def refresh():
            listing.clear()
            for f in sorted(Path(folder).glob("*.pbf")):
                item=QListWidgetItem(f"{f.name}  ({f.stat().st_size/1024/1024:.1f} МБ)"); item.setData(Qt.UserRole,str(f)); listing.addItem(item)
        def add():
            src,_=QFileDialog.getOpenFileName(dlg,"Добавить карту","","OSM PBF (*.osm.pbf *.pbf)")
            if not src:return
            try:
                dest=os.path.join(folder,f"map_{datetime.now():%Y%m%d_%H%M%S}_{uuid.uuid4().hex[:6]}.osm.pbf")
                shutil.copy2(src,dest); refresh(); self._log("Карта добавлена в библиотеку: "+os.path.basename(dest))
            except Exception as e: QMessageBox.critical(dlg,"Ошибка",str(e))
        def load():
            item=listing.currentItem()
            if item:self._load_map(item.data(Qt.UserRole)); dlg.accept()
        def delete():
            item=listing.currentItem()
            if not item:return
            path=item.data(Qt.UserRole)
            if QMessageBox.question(dlg,"Удалить карту?",f"Удалить {os.path.basename(path)} из библиотеки?")==QMessageBox.Yes:
                try:os.remove(path); refresh()
                except OSError as e:QMessageBox.critical(dlg,"Ошибка",str(e))
        buttons=QHBoxLayout()
        for label,fn in [("Добавить карту…",add),("Загрузить выбранную",load),("Удалить",delete)]:
            b=QPushButton(label); b.clicked.connect(fn); buttons.addWidget(b)
        v.addLayout(buttons); refresh(); listing.itemDoubleClicked.connect(lambda _:load())
        close=QDialogButtonBox(QDialogButtonBox.Close); close.rejected.connect(dlg.reject); close.accepted.connect(dlg.accept); v.addWidget(close)
        dlg.exec()

    def choose_map(self):
        p,_=QFileDialog.getOpenFileName(self,"Выберите локальную карту OSM PBF","","OSM PBF (*.osm.pbf *.pbf)")
        if p:self._load_map(p)

    def _prepare_map(self,path):
        # Берём ровно тот файл, который пользователь выбрал в диалоге.
        # Никакого поиска по старым/предполагаемым путям.
        src=os.path.abspath(os.fspath(path))
        if not os.path.isfile(src):
            raise FileNotFoundError(f"Выбранный файл карты больше недоступен:\\n{src}")
        if not src.lower().endswith((".pbf",".osm.pbf")):
            raise ValueError("Выберите файл карты OpenStreetMap формата .pbf или .osm.pbf.")
        try:
            with open(src,"rb") as stream:
                header=stream.read(256)
        except OSError as exc:
            raise OSError(f"Не удалось прочитать выбранный файл карты:\\n{src}\\n{exc}") from exc
        if b"OSMHeader" not in header:
            raise ValueError("Выбранный файл не является корректной картой OSM PBF.")
        folder=self._maps_directory()
        suffix=".osm.pbf" if src.lower().endswith(".osm.pbf") else ".pbf"
        dest=os.path.join(folder,f"map_{datetime.now():%Y%m%d_%H%M%S}_{uuid.uuid4().hex[:8]}{suffix}")
        try:
            shutil.copyfile(src,dest)
            if not os.path.isfile(dest) or os.path.getsize(src)!=os.path.getsize(dest):
                raise IOError("Копия карты не прошла проверку размера.")
            with open(dest,"rb") as stream:
                if b"OSMHeader" not in stream.read(256):
                    raise IOError("Копия карты повреждена или не читается.")
        except Exception as exc:
            try:
                if os.path.exists(dest): os.remove(dest)
            except OSError:
                pass
            raise OSError(f"Не удалось подготовить выбранную карту для загрузки.\\nИсходный файл: {src}\\nПапка хранения: {folder}\\nПричина: {exc}") from exc
        # Возвращаем реальный, проверенный путь; Windows native loader gets ASCII path if possible.
        return self._windows_native_path(dest)

    def _load_map(self,path):
        if self.loading:return
        self.loading=True
        self.open_btn.setEnabled(False)
        self.statusBar().showMessage("Загрузка выбранной карты…")
        started=time.perf_counter()
        selected_path=os.path.abspath(os.fspath(path))
        def worker():
            try:
                actual=self._prepare_map(selected_path)
                if not os.path.isfile(actual):
                    raise FileNotFoundError(f"Подготовленная карта не найдена: {actual}")
                net=RoadNetwork(actual)
                display_data=self._build_display_data(net)
                self.signals.loaded.emit(net,display_data,actual,time.perf_counter()-started)
            except Exception as e:
                self.signals.failed.emit(f"{type(e).__name__}: {e}")
        threading.Thread(target=worker,daemon=True,name="MapLoader").start()

    def _build_display_data(self,net):
        n=32; b0,b1,l0,l1=net.bounds; latspan=max(1e-12,b1-b0); lonspan=max(1e-12,l1-l0)
        edges=[]; grid={}
        def cell(lat,lon):
            gx=max(0,min(n-1,int((lon-l0)/lonspan*n))); gy=max(0,min(n-1,int((lat-b0)/latspan*n)))
            return gx,gy
        for u,v,d in net.g.edges(data=True):
            a,b=net.coords[u],net.coords[v]; idx=len(edges); edges.append((u,v,d.get("highway","road")))
            x0,y0=cell(*a); x1,y1=cell(*b)
            # Растеризуем сегмент по сетке, чтобы длинные дороги не обрывались на границах ячеек.
            steps=max(abs(x1-x0),abs(y1-y0),1)
            for k in range(steps+1):
                gx=round(x0+(x1-x0)*k/steps); gy=round(y0+(y1-y0)*k/steps)
                grid.setdefault((gx,gy),[]).append(idx)
        features=net.features; fgrid={}
        for i,(kind,poly) in enumerate(features):
            if len(poly)<3:continue
            xs=[p[1] for p in poly]; ys=[p[0] for p in poly]
            x0,y0=cell(min(ys),min(xs)); x1,y1=cell(max(ys),max(xs))
            for gy in range(y0,y1+1):
                for gx in range(x0,x1+1):fgrid.setdefault((gx,gy),[]).append(i)
        used={n for edge in edges for n in edge[:2]}
        return {"bounds":net.bounds,"coords":{node:net.coords[node] for node in used},"edges":edges,
                "features":features,"grid":grid,"grid_size":n,"feature_grid":fgrid,"streets":net.street_geometries[:12000]}

    def _map_loaded(self,net,display_data,path,elapsed):
        self.loading=False; self.open_btn.setEnabled(True); self.net=net; self.map_file=path
        self.start=self.finish=None; self.zones=[]; self.routes=[]; self.comparison=[]
        self.street_combo.clear(); self.street_combo.addItems(net.street_names[:12000])
        self.map_name.setText(f"{os.path.basename(path)}  •  {net.g.number_of_nodes():,} узлов")
        try:
            tmp=tempfile.mkdtemp(prefix="routeoptimizer_map_")
            state_path=os.path.join(tmp,"state.json"); result_path=os.path.join(tmp,"result.json")
            self._map_paths=(state_path,result_path,""); self._map_seq=0; self._last_pick_seq=0
            self._write_map_state()
            self._map_view=MapView(display_data,state_path,result_path)
            previous = self.map_splitter.widget(0)
            self.map_splitter.replaceWidget(0, self._map_view)
            if previous is not self._map_view:
                previous.deleteLater()
            self.map_placeholder = self._map_view
        except Exception as e:
            QMessageBox.critical(self,"Ошибка отображения карты",f"Карта загружена, но не удалось подготовить отображение:\n{e}")
        self._refresh_points(); self._refresh_zones(); self._refresh_report()
        self._log(f"Карта загружена за {elapsed:.1f} с: {net.g.number_of_nodes():,} узлов, {net.g.number_of_edges():,} связей, {len(net.features):,} площадных объектов. Кэш: {'да' if net.cache_used else 'нет'}.")
        self.statusBar().showMessage("Карта готова. Выберите начало и финиш щелчками.",10000)

    def _map_failed(self,error):
        self.loading=False; self.open_btn.setEnabled(True); self._log("Ошибка загрузки карты: "+error); QMessageBox.critical(self,"Ошибка загрузки карты",error)

    def _mode_changed(self,button,checked):
        if checked:self.pick_mode=button.property("pick_mode"); self._write_map_state()

    def _write_map_state(self):
        if not self._map_paths:return
        state_path,_,_=self._map_paths
        self._map_seq+=1
        payload={"pick_mode":self.pick_mode,"start":list(self.start) if self.start else None,"finish":list(self.finish) if self.finish else None,
                 "zones":self.zones,"routes":[{"coords":[list(p) for p in r.get("coords",[])]} for r in self.routes],
                 "selected_route":self.selected_route,"buildings":self.buildings.isChecked(),"green":self.green.isChecked(),
                 "water":self.water.isChecked(),"street_names":self.street_names.isChecked(),"view_seq":self._map_seq,
                 "view_action":"fit" if getattr(self,"_fit_requested",False) else ""}
        self._fit_requested=False
        try:
            tmp=state_path+".tmp"
            with open(tmp,"w",encoding="utf-8") as f:json.dump(payload,f,ensure_ascii=False)
            os.replace(tmp,state_path)
        except OSError as e:self._log("Не удалось обновить состояние карты: "+str(e))

    def _poll_map_pick(self):
        if not self._map_paths:return
        _,result_path,_=self._map_paths
        try:
            if not os.path.isfile(result_path):return
            with open(result_path,"r",encoding="utf-8") as f:action=json.load(f)
            seq=int(action.get("seq",0))
            if seq<=getattr(self,"_last_pick_seq",0):return
            self._last_pick_seq=seq
            point=tuple(action.get("point",[])); mode=action.get("mode")
            if len(point)!=2:return
            if mode=="start":
                self.start=point; self.pick_mode="finish"; self.routes=[]; self.comparison=[]
                for b in self.mode_group.buttons():
                    if b.property("pick_mode")=="finish":b.setChecked(True)
                self._log("Начальная точка выбрана на карте.")
            elif mode=="finish":
                self.finish=point; self.routes=[]; self.comparison=[]; self._log("Конечная точка выбрана на карте.")
            else:
                self.zones.append({"lat":point[0],"lon":point[1],"radius":self.zone_radius.value(),"weight":self.zone_weight.value()})
                self._refresh_zones(); self._log("Добавлена зона нелинейного штрафа.")
            self._refresh_points(); self._write_map_state(); self._refresh_report()
        except (OSError,ValueError,TypeError) as e:self._log("Ошибка выбора точки: "+str(e))

    def _refresh_points(self):
        self.start_label.setText("Начало: "+(f"{self.start[0]:.6f}, {self.start[1]:.6f}" if self.start else "не выбрано"))
        self.finish_label.setText("Финиш: "+(f"{self.finish[0]:.6f}, {self.finish[1]:.6f}" if self.finish else "не выбран"))

    def _refresh_zones(self):
        self.zone_table.setRowCount(len(self.zones))
        for i,z in enumerate(self.zones):
            vals=[str(i+1),f"{z['lat']:.6f}",f"{z['lon']:.6f}",f"{z['radius']:.0f} м / {z['weight']:.2f}"]
            for j,v in enumerate(vals):self.zone_table.setItem(i,j,QTableWidgetItem(v))
        self._write_map_state()

    def add_zone_center(self):
        if not self.net:return QMessageBox.warning(self,"Нет карты","Сначала загрузите карту.")
        a,b,c,d=self.net.bounds; self.zones.append({"lat":(a+b)/2,"lon":(c+d)/2,"radius":self.zone_radius.value(),"weight":self.zone_weight.value()})
        self._refresh_zones(); self._log("Добавлена зона в центре карты.")

    def remove_zone(self):
        row=self.zone_table.currentRow()
        if 0<=row<len(self.zones):self.zones.pop(row); self._refresh_zones(); self._log("Зона штрафа удалена.")

    def find_street(self):
        if not self.net:return
        name=self.street_combo.currentText().strip()
        match=next(((n,pts) for n,pts in self.net.street_geometries if n.casefold()==name.casefold()),None)
        if not match:
            QMessageBox.information(self,"Улица не найдена","Выберите название улицы из списка.")
            return
        n,pts=match; self._map_seq+=1
        state_path,_,_=self._map_paths
        with open(state_path,"r",encoding="utf-8") as f:state=json.load(f)
        state["highlight"]=[list(p) for p in pts]; state["focus"]=[sum(p[0] for p in pts)/len(pts),sum(p[1] for p in pts)/len(pts)]
        state["focus_seq"]=self._map_seq; state["view_seq"]=self._map_seq
        tmp=state_path+".tmp"
        with open(tmp,"w",encoding="utf-8") as f:json.dump(state,f,ensure_ascii=False)
        os.replace(tmp,state_path); self._log("Найдена улица: "+n)

    def fit_map(self):
        if self._map_paths:
            self._map_seq+=1; state_path,_,_=self._map_paths
            with open(state_path,"r",encoding="utf-8") as f:state=json.load(f)
            state["view_seq"]=self._map_seq; state["view_action"]="fit"
            tmp=state_path+".tmp"
            with open(tmp,"w",encoding="utf-8") as f:json.dump(state,f,ensure_ascii=False)
            os.replace(tmp,state_path)

    def _route_selected(self):
        row=self.route_table.currentRow()
        if row>=0:self.selected_route=row; self._write_map_state()

    def _settings(self):
        return {"zones":[dict(z) for z in self.zones],"alpha":self.alpha.value(),
                "avoid_radius":self.avoid_radius.value(),"avoid_weight":self.avoid_weight.value()}

    def calculate(self):
        if self.calculating:return
        if not self.net or not self.start or not self.finish:
            QMessageBox.warning(self,"Не хватает данных","Загрузите карту и выберите начало и финиш."); return
        self.calculating=True; self.calculate_btn.setEnabled(False); self.statusBar().showMessage("Расчёт Дейкстры, A* и Frank–Wolfe…")
        net=self.net; start=tuple(self.start); finish=tuple(self.finish); settings=self._settings()
        count=self.route_count.value(); limit=self.max_distance.value()*1000
        def worker():
            try:
                t0=time.perf_counter()
                t=time.perf_counter(); d=net.find(start,finish,"dijkstra"); dt=time.perf_counter()-t
                d.update(evaluate_path(net,d["nodes"],settings["zones"],settings["alpha"],settings["avoid_radius"],settings["avoid_weight"]))
                t=time.perf_counter(); a=net.find(start,finish,"astar"); at=time.perf_counter()-t
                a.update(evaluate_path(net,a["nodes"],settings["zones"],settings["alpha"],settings["avoid_radius"],settings["avoid_weight"]))
                t=time.perf_counter(); nl,hist,gaps=optimize_nonlinear(net,start,finish,settings["zones"],settings["alpha"],settings["avoid_radius"],settings["avoid_weight"],max_iterations=80); nt=time.perf_counter()-t
                alts=generate_alternatives(net,start,finish,settings["zones"],settings["alpha"],settings["avoid_radius"],settings["avoid_weight"],count,limit)
                if (limit<=0 or nl["distance_m"]<=limit) and not any(tuple(x["nodes"])==tuple(nl["nodes"]) for x in alts):
                    alts.append({**nl,**evaluate_path(net,nl["nodes"],settings["zones"],settings["alpha"],settings["avoid_radius"],settings["avoid_weight"]),"method":"nonlinear_fw_route"})
                alts.sort(key=lambda x:(x["objective"],x["distance_m"])); alts=alts[:count]
                cmp=[]
                for label,r,sec in [("Дейкстра",d,dt),("A*",a,at),("Нелинейная оптимизация Frank–Wolfe",nl,nt)]:
                    cmp.append({"algorithm":label,"distance_m":r["distance_m"],"objective":r["objective"],"seconds":sec,"node_count":r["node_count"]})
                diag={k:nl.get(k) for k in ("iterations","relaxation_objective","frank_wolfe_gap","converged","exposure","model")}
                self.signals.calculated.emit({"routes":alts,"comparison":cmp,"history":hist,"gaps":gaps,"diagnostics":diag},time.perf_counter()-t0)
            except Exception as e:self.signals.calc_failed.emit(str(e))
        threading.Thread(target=worker,daemon=True,name="RouteCalculation").start()

    def compare_algorithms(self):
        if not self.net or not self.start or not self.finish:
            QMessageBox.warning(self,"Не хватает данных","Сначала выберите начало и финиш."); return
        self._compare_after=True; self.calculate()

    def _calculation_done(self,result,elapsed):
        self.calculating=False; self.calculate_btn.setEnabled(True)
        self.routes=result["routes"]; self.comparison=result["comparison"]; self.convergence=result["history"]; self.fw_gaps=result["gaps"]; self.nonlinear_diagnostics=result["diagnostics"]
        self.route_table.setRowCount(len(self.routes))
        for i,r in enumerate(self.routes):
            for j,v in enumerate([str(i+1),f"{r['distance_m']/1000:.3f}",f"{r['objective']:.2f}"]):self.route_table.setItem(i,j,QTableWidgetItem(v))
        self.alg_table.setRowCount(len(self.comparison))
        for i,r in enumerate(self.comparison):
            vals=[r["algorithm"],f"{r['distance_m']/1000:.3f}",f"{r['objective']:.2f}",f"{r['seconds']:.4f}",str(r["node_count"])]
            for j,v in enumerate(vals):self.alg_table.setItem(i,j,QTableWidgetItem(v))
        self.plot.set_values(self.convergence)
        d=self.nonlinear_diagnostics
        self.conv_note.setText(f"Итераций: {d.get('iterations',0)}  •  Frank–Wolfe gap: {d.get('frank_wolfe_gap',0):.6g}  •  {'сходимость достигнута' if d.get('converged') else 'достигнут лимит итераций'}")
        self._write_map_state(); self._refresh_report(); self._log(f"Расчёт завершён за {elapsed:.3f} с. Найдено альтернатив: {len(self.routes)}.")
        if getattr(self,"_compare_after",False):self._compare_after=False; self.tabs.setCurrentIndex(1)

    def _calculation_failed(self,error):
        self.calculating=False; self.calculate_btn.setEnabled(True); self._log("Ошибка расчёта: "+error); QMessageBox.critical(self,"Ошибка расчёта",error)

    def _refresh_report(self):
        if not hasattr(self,"report_table"):return
        rows=[("Файл карты",os.path.basename(self.map_file) if self.map_file else "не загружена"),
              ("Узлы дорожного графа",f"{self.net.g.number_of_nodes():,}" if self.net else "—"),
              ("Направленные связи",f"{self.net.g.number_of_edges():,}" if self.net else "—"),
              ("Число зон штрафа",str(len(self.zones))),("Найдено альтернатив",str(len(self.routes))),
              ("Коэффициент α",f"{self.alpha.value():.3f}"),("Событий журнала",str(len(self.events)))]
        if self.nonlinear_diagnostics:
            rows += [("Итерации Frank–Wolfe",str(self.nonlinear_diagnostics.get("iterations"))),
                     ("Frank–Wolfe gap",str(self.nonlinear_diagnostics.get("frank_wolfe_gap"))),
                     ("Критерий сходимости","выполнен" if self.nonlinear_diagnostics.get("converged") else "лимит итераций")]
        if self.routes:
            for i,r in enumerate(self.routes,1):rows.append((f"Маршрут {i}",f"{r['distance_m']/1000:.3f} км; цель {r['objective']:.2f}; узлов {r['node_count']}"))
        self.report_table.setRowCount(len(rows))
        for i,row in enumerate(rows):
            self.report_table.setItem(i,0,QTableWidgetItem(row[0])); self.report_table.setItem(i,1,QTableWidgetItem(row[1]))

    def _report_data(self):
        return {"created_at":datetime.now().isoformat(timespec="seconds"),"map_file":self.map_file,"settings":self._settings(),
                "routes":[{"route_number":i+1,"method":r.get("method"),"distance_m":r["distance_m"],"exposure":r.get("exposure"),
                           "objective":r["objective"],"node_count":r["node_count"],"coordinates":r["coords"]} for i,r in enumerate(self.routes)],
                "algorithm_comparison":self.comparison,"nonlinear_diagnostics":self.nonlinear_diagnostics,
                "convergence":self.convergence,"frank_wolfe_gaps":self.fw_gaps,"events":self.events}

    def _save_path(self,ext,default):
        p,_=QFileDialog.getSaveFileName(self,"Сохранить отчёт",default, f"{ext.upper()} (*.{ext})")
        return p
    def export_csv(self):
        p=self._save_path("csv","route_optimizer_report.csv")
        if not p:return
        with open(p,"w",newline="",encoding="utf-8-sig") as f:
            w=csv.writer(f,delimiter=";");w.writerow(["Маршрут","Алгоритм","Длина, м","Экспозиция","Целевая функция","Узлы"])
            for i,r in enumerate(self.routes,1):w.writerow([i,r.get("method"),r["distance_m"],r.get("exposure",0),r["objective"],r["node_count"]])
            w.writerow([]);w.writerow(["Алгоритм","Длина, м","Целевая функция","Время, с","Узлов"])
            for r in self.comparison:w.writerow([r["algorithm"],r["distance_m"],r["objective"],r["seconds"],r["node_count"]])
            w.writerow([]);w.writerow(["Время","Событие"])
            for e in self.events:w.writerow([e["time"],e["event"]])
        self._log("Отчёт CSV сохранён: "+p)
    def export_json(self):
        p=self._save_path("json","route_optimizer_report.json")
        if not p:return
        with open(p,"w",encoding="utf-8") as f:json.dump(self._report_data(),f,ensure_ascii=False,indent=2)
        self._log("Отчёт JSON сохранён: "+p)
    def export_log(self):
        p=self._save_path("csv","events.csv")
        if not p:return
        with open(p,"w",newline="",encoding="utf-8-sig") as f:
            w=csv.DictWriter(f,fieldnames=["time","event"],delimiter=";");w.writeheader();w.writerows(self.events)
        self._log("Журнал сохранён: "+p)
    def clear_log_view(self):
        self.log_view.clear(); self._log("Очищено только отображение журнала; история событий сохранена.")
    def export_excel(self):
        p=self._save_path("xlsx","route_optimizer_report.xlsx")
        if not p:return
        try:
            from openpyxl import Workbook
            wb=Workbook(); ws=wb.active; ws.title="Маршруты"; ws.append(["№","Алгоритм","Длина, м","Экспозиция","Целевая функция","Узлов"])
            for i,r in enumerate(self.routes,1):ws.append([i,r.get("method"),r["distance_m"],r.get("exposure",0),r["objective"],r["node_count"]])
            sh=wb.create_sheet("Сравнение");sh.append(["Алгоритм","Длина, м","Цель","Время, с","Узлов"])
            for r in self.comparison:sh.append([r["algorithm"],r["distance_m"],r["objective"],r["seconds"],r["node_count"]])
            sh=wb.create_sheet("Сходимость");sh.append(["Итерация","Целевая функция","Frank-Wolfe gap"])
            for i,v in enumerate(self.convergence):sh.append([i,v,self.fw_gaps[i-1] if i>0 and i-1<len(self.fw_gaps) else None])
            sh=wb.create_sheet("Журнал");sh.append(["Время","Событие"])
            for e in self.events:sh.append([e["time"],e["event"]])
            for sh in wb.worksheets:
                sh.freeze_panes="A2"
                for col in sh.columns:sh.column_dimensions[col[0].column_letter].width=min(55,max(14,max(len(str(c.value or "")) for c in col)+2))
            wb.save(p);self._log("Отчёт Excel сохранён: "+p)
        except Exception as e:QMessageBox.critical(self,"Ошибка экспорта",str(e))
    def export_pdf(self):
        p=self._save_path("pdf","route_optimizer_report.pdf")
        if not p:return
        try:
            from reportlab.lib.pagesizes import A4
            from reportlab.platypus import SimpleDocTemplate,Paragraph,Spacer,Table,TableStyle
            from reportlab.lib import colors
            from reportlab.lib.styles import getSampleStyleSheet
            from reportlab.pdfbase import pdfmetrics
            from reportlab.pdfbase.ttfonts import TTFont
            styles=getSampleStyleSheet(); font="Helvetica"
            fp=os.path.join(os.environ.get("WINDIR","C:\\Windows"),"Fonts","arial.ttf")
            if os.path.exists(fp):pdfmetrics.registerFont(TTFont("ArialLocal",fp));font="ArialLocal"
            styles["Title"].fontName=font;styles["Normal"].fontName=font
            data=[["№","Алгоритм","Длина, км","Цель","Узлов"]]
            for i,r in enumerate(self.routes,1):data.append([str(i),r.get("method",""),f"{r['distance_m']/1000:.3f}",f"{r['objective']:.2f}",str(r["node_count"])])
            if len(data)==1:data.append(["—","Нет маршрутов","—","—","—"])
            table=Table(data,repeatRows=1);table.setStyle(TableStyle([("BACKGROUND",(0,0),(-1,0),colors.HexColor("#dce7e0")),("GRID",(0,0),(-1,-1),.5,colors.grey),("FONTNAME",(0,0),(-1,-1),font)]))
            story=[Paragraph(APP_TITLE,styles["Title"]),Spacer(1,12),Paragraph("Дата: "+datetime.now().strftime("%d.%m.%Y %H:%M"),styles["Normal"]),Spacer(1,10),table]
            SimpleDocTemplate(p,pagesize=A4).build(story);self._log("Отчёт PDF сохранён: "+p)
        except Exception as e:QMessageBox.critical(self,"Ошибка экспорта",str(e))

def main():
    app=QApplication(sys.argv); app.setApplicationName("Route Optimizer")
    w=RouteOptimizerWindow(); w.show(); return app.exec()

if __name__=="__main__":
    raise SystemExit(main())
