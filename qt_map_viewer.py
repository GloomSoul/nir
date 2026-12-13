# -*- coding: utf-8 -*-
"""Cached Qt map view. The routing graph remains in the main application."""
import sys, os, json, pickle, math
from PySide6.QtCore import Qt, QRectF, QPointF, QTimer
from PySide6.QtGui import QPainter, QPen, QBrush, QColor, QPainterPath, QPolygonF, QFont
from PySide6.QtWidgets import QApplication, QMainWindow, QGraphicsView, QGraphicsScene, QGraphicsItem

R=6371008.8
PALETTE={
 "building":"#d8d2c8","sea":"#78c9e8","water":"#a9d8ec","riverbank":"#a9d8ec","lake":"#a9d8ec",
 "forest":"#c8dfbd","wood":"#c8dfbd","park":"#d7e9c8","garden":"#dcebcf",
 "grass":"#e0ebd2","meadow":"#e6edcf","farmland":"#eee6c9","residential":"#eee9df",
 "industrial":"#e8e1dc","wetland":"#d3e6df","scrub":"#d9e5c9","heath":"#e1e7ce",
 "cemetery":"#d9e5d2","playground":"#e8e9c7","recreation_ground":"#dce9cc",
 "nature_reserve":"#cfe2c5","golf_course":"#d6e8c8"
}
ROAD_COLORS={"motorway":"#e7a36d","motorway_link":"#e7a36d","trunk":"#e7a36d","trunk_link":"#e7a36d",
 "primary":"#f4c982","primary_link":"#f4c982","secondary":"#f4c982","secondary_link":"#f4c982"}

class MapCellItem(QGraphicsItem):
    def __init__(self, rect, edges, features, coords, project):
        super().__init__()
        self.rect=rect; self.setPos(rect.topLeft())
        self.setCacheMode(QGraphicsItem.DeviceCoordinateCache)
        self.setFlag(QGraphicsItem.ItemUsesExtendedStyleOption,True)
        self.paths={}
        self.feature_paths={}
        ox,oy=rect.x(),rect.y()
        for u,v,kind in edges:
            a=coords.get(u); b=coords.get(v)
            if not a or not b: continue
            x1,y1=project(*a); x2,y2=project(*b)
            color=ROAD_COLORS.get(kind,"#ffffff")
            path=self.paths.setdefault(color,QPainterPath())
            path.moveTo(x1-ox,y1-oy); path.lineTo(x2-ox,y2-oy)
        for kind,poly in features:
            if len(poly)<3: continue
            path=QPainterPath()
            pts=[project(*pt) for pt in poly]
            path.moveTo(pts[0][0]-ox,pts[0][1]-oy)
            for x,y in pts[1:]: path.lineTo(x-ox,y-oy)
            path.closeSubpath()
            self.feature_paths.setdefault(kind,[]).append(path)
        self.layers={"building":False,"green":True,"water":True}
    def boundingRect(self): return QRectF(0,0,self.rect.width(),self.rect.height())
    def paint(self,painter,option,widget=None):
        painter.save()
        painter.setClipRect(self.boundingRect())
        for kind,paths in self.feature_paths.items():
            if kind=="building" and not self.layers["building"]: continue
            if kind in {"sea","water","riverbank","lake"} and not self.layers["water"]: continue
            if kind not in {"building","sea","water","riverbank","lake"} and not self.layers["green"]: continue
            color=QColor(PALETTE.get(kind,"#e2e6dc"))
            painter.setPen(QPen(color,0.5)); painter.setBrush(QBrush(color))
            for path in paths: painter.drawPath(path)
        painter.setBrush(Qt.NoBrush)
        for color,path in self.paths.items():
            width=2.3 if color=="#e7a36d" else (1.6 if color=="#f4c982" else 1.0)
            painter.setPen(QPen(QColor(color),width,Qt.SolidLine,Qt.RoundCap,Qt.RoundJoin))
            painter.drawPath(path)
        painter.restore()
    def set_layers(self,layers):
        if self.layers!=layers:
            self.layers=dict(layers); self.update()

class OverlayItem(QGraphicsItem):
    def __init__(self, rect, project, streets=None):
        super().__init__(); self.rect=rect; self.project=project; self.state={}; self.streets=streets or []
        self.setPos(rect.topLeft()); self.setCacheMode(QGraphicsItem.NoCache)
    def boundingRect(self): return QRectF(0,0,self.rect.width(),self.rect.height())
    def set_state(self,state):
        self.state=state; self.update()
    def paint(self,painter,option,widget=None):
        painter.save(); painter.setClipRect(self.boundingRect())
        ox,oy=self.rect.x(),self.rect.y()
        def pt(pair):
            x,y=self.project(*pair); return QPointF(x-ox,y-oy)
        if self.state.get("street_names", False):
            scale=max(0.001,abs(painter.worldTransform().m11()))
            # Названия включаются уже на среднем масштабе; при отдалении
            # не засоряют обзор, а при приближении показывают больше подписей.
            if scale >= 0.018:
                from PySide6.QtGui import QFontMetricsF
                font=QFont("Segoe UI")
                font.setPointSizeF(max(7.0,min(42.0,8.5/scale)))
                painter.setFont(font)
                metrics=QFontMetricsF(font)
                occupied=set(); shown=0
                # Сначала берём подписи улиц, расположенные в видимой области.
                visible=option.exposedRect.adjusted(-80/scale,-40/scale,80/scale,40/scale)
                for name,points in self.streets:
                    if not points: continue
                    lat,lon=points[len(points)//2]
                    q=pt((lat,lon))
                    if not visible.contains(q): continue
                    sx=q.x()*scale; sy=q.y()*scale
                    cell=(int(sx//155),int(sy//34))
                    if cell in occupied: continue
                    label=str(name).strip()
                    if not label: continue
                    width=metrics.horizontalAdvance(label)+16
                    rect=QRectF(q.x()-width/2,q.y()-11/scale,width,22/scale)
                    painter.setPen(QPen(QColor(255,255,255,235),1.5/scale))
                    painter.setBrush(QColor(255,253,245,238))
                    painter.drawRoundedRect(rect,4/scale,4/scale)
                    painter.setPen(QColor("#263b30"))
                    painter.drawText(rect,Qt.AlignCenter,label)
                    shown+=1
                    if shown>=350: break
        for z in self.state.get("zones",[]):
            q=pt((z["lat"],z["lon"]))
            radius=max(8,float(z.get("radius",300))*0.55)
            painter.setPen(QPen(QColor("#d35400"),1.5,Qt.DashLine))
            painter.setBrush(QColor(231,126,34,45)); painter.drawEllipse(q,radius,radius)
        highlight=self.state.get("highlight",[])
        if len(highlight)>1:
            path=QPainterPath(pt(highlight[0]))
            for pair in highlight[1:]: path.lineTo(pt(pair))
            painter.setPen(QPen(QColor("#2563eb"),5,Qt.SolidLine,Qt.RoundCap,Qt.RoundJoin))
            painter.setBrush(Qt.NoBrush); painter.drawPath(path)
        routes=self.state.get("routes",[])
        selected=int(self.state.get("selected_route",0))
        for i,r in enumerate(routes):
            coords=r.get("coords",[])
            if len(coords)<2: continue
            path=QPainterPath(pt(coords[0]))
            for pair in coords[1:]: path.lineTo(pt(pair))
            # Контрастная белая обводка отделяет маршрут от любых цветов карты.
            # Cosmetic pens сохраняют толщину в экранных пикселях при любом зуме.
            selected_route=(i==selected)
            color=QColor("#075bd8" if selected_route else "#e36b16")
            halo=QPen(QColor(255,255,255,235),11 if selected_route else 8,
                      Qt.SolidLine,Qt.RoundCap,Qt.RoundJoin)
            halo.setCosmetic(True)
            painter.setPen(halo); painter.setBrush(Qt.NoBrush); painter.drawPath(path)
            line=QPen(color,7 if selected_route else 4.5,
                      Qt.SolidLine if selected_route else Qt.DashLine,
                      Qt.RoundCap,Qt.RoundJoin)
            line.setCosmetic(True)
            painter.setPen(line); painter.drawPath(path)
        # Большие контрастные маркеры А и Б с буквами внутри.
        # Радиус задаётся в экранных пикселях и не зависит от масштаба карты.
        scale=max(0.001,abs(painter.worldTransform().m11()))
        marker_radius=14.0/scale
        outer_radius=18.0/scale
        font=QFont("Segoe UI")
        font.setBold(True)
        font.setPointSizeF(9.0/scale)
        painter.setFont(font)
        for key,color,label in (("start","#168447","A"),("finish","#c0392b","Б")):
            pair=self.state.get(key)
            if pair:
                q=pt(pair)
                outer=QPen(QColor("#ffffff"),3)
                outer.setCosmetic(True)
                painter.setPen(outer); painter.setBrush(QColor("#ffffff"))
                painter.drawEllipse(q,outer_radius,outer_radius)
                inner=QPen(QColor("#ffffff"),2)
                inner.setCosmetic(True)
                painter.setPen(inner); painter.setBrush(QColor(color))
                painter.drawEllipse(q,marker_radius,marker_radius)
                painter.setPen(QPen(QColor("#ffffff")))
                label_rect=QRectF(q.x()-marker_radius,q.y()-marker_radius,
                                  marker_radius*2,marker_radius*2)
                painter.drawText(label_rect,Qt.AlignCenter,label)
        painter.restore()

class MapView(QGraphicsView):
    def __init__(self,data,state_path,result_path):
        self.scene_obj=QGraphicsScene()
        super().__init__(self.scene_obj)
        self.data=data; self.state_path=state_path; self.result_path=result_path
        self.bounds=data["bounds"]; self.coords=data["coords"]
        self.state={}; self.seq=0; self.state_mtime=0; self.last_focus_seq=0; self.last_view_seq=0
        self.lat0,self.lat1,self.lon0,self.lon1=self.bounds
        self.lat_mid=(self.lat0+self.lat1)/2
        self.coslat=max(.05,math.cos(math.radians(self.lat_mid)))
        self.map_w=max(1,(self.lon1-self.lon0)*math.pi/180*R*self.coslat)
        self.map_h=max(1,(self.lat1-self.lat0)*math.pi/180*R)
        self.scene_rect=QRectF(0,0,self.map_w,self.map_h)
        self.scene_obj.setSceneRect(self.scene_rect)
        self.setBackgroundBrush(QBrush(QColor("#f3f1e9")))
        self.setRenderHint(QPainter.Antialiasing,True)
        self.setViewportUpdateMode(QGraphicsView.MinimalViewportUpdate)
        self.setCacheMode(QGraphicsView.CacheBackground)
        self.setOptimizationFlag(QGraphicsView.DontSavePainterState,True)
        self.setDragMode(QGraphicsView.ScrollHandDrag)
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.setResizeAnchor(QGraphicsView.AnchorViewCenter)
        self.setFrameShape(QGraphicsView.NoFrame)
        self.cells=[]
        self._occupied_cells=list(set(data["grid"])|set(data.get("feature_grid",{})))
        self._cell_cursor=0
        self._build_cells_batch()
        self.overlay=OverlayItem(self.scene_rect,self.project,data.get("streets",[]))
        self.scene_obj.addItem(self.overlay)
        self.setFocusPolicy(Qt.StrongFocus)
        self.timer=QTimer(self); self.timer.timeout.connect(self.sync_state); self.timer.start(300)
        self.sync_state()
        QTimer.singleShot(100,self.fit_map)
    def project(self,lat,lon):
        x=(lon-self.lon0)*math.pi/180*R*self.coslat
        y=(self.lat1-lat)*math.pi/180*R
        return x,y
    def _build_cells_batch(self):
        # Создаём элементы сцены небольшими порциями: окно остаётся отзывчивым
        # даже при открытии больших офлайн-карт.
        stop=min(self._cell_cursor+12,len(self._occupied_cells))
        n=self.data["grid_size"]; fgrid=self.data.get("feature_grid",{})
        grid=self.data["grid"]; features=self.data["features"]
        coords=self.coords; edges=self.data["edges"]
        for pos in range(self._cell_cursor,stop):
            gx,gy=self._occupied_cells[pos]
            x0=self.map_w*gx/n; x1=self.map_w*(gx+1)/n
            y0=self.map_h*(n-gy-1)/n; y1=self.map_h*(n-gy)/n
            rect=QRectF(x0,y0,x1-x0,y1-y0)
            cell_edges=[edges[i] for i in grid.get((gx,gy),())]
            cell_features=[features[i] for i in fgrid.get((gx,gy),())]
            item=MapCellItem(rect,cell_edges,cell_features,coords,self.project)
            item.set_layers({"building":bool(self.state.get("buildings",False)),
                             "green":bool(self.state.get("green",True)),
                             "water":bool(self.state.get("water",True))})
            self.scene_obj.addItem(item); self.cells.append(item)
        self._cell_cursor=stop
        if self._cell_cursor<len(self._occupied_cells):
            QTimer.singleShot(1,self._build_cells_batch)
    def fit_map(self):
        self.resetTransform(); self.fitInView(self.scene_rect,Qt.KeepAspectRatio)
    def sync_state(self):
        try:
            mt=os.path.getmtime(self.state_path)
            if mt!=self.state_mtime:
                with open(self.state_path,"r",encoding="utf-8") as f: self.state=json.load(f)
                self.state_mtime=mt
                layers={"building":bool(self.state.get("buildings",False)),
                        "green":bool(self.state.get("green",True)),
                        "water":bool(self.state.get("water",True))}
                for item in self.cells: item.set_layers(layers)
                self.overlay.set_state(self.state)
                view_seq=int(self.state.get("view_seq",0))
                if view_seq>self.last_view_seq:
                    action=self.state.get("view_action")
                    if action=="fit": self.fit_map()
                    elif action=="zoom":
                        factor=max(0.1,min(10.0,float(self.state.get("view_factor",1.0))))
                        self.scale(factor,factor)
                    self.last_view_seq=view_seq
                focus_seq=int(self.state.get("focus_seq",0))
                focus=self.state.get("focus")
                if focus and focus_seq>self.last_focus_seq:
                    self.centerOn(*self.project(*focus))
                    self.scale(2.2,2.2)
                    self.last_focus_seq=focus_seq
        except (OSError,ValueError): pass
    def write_action(self,mode,point):
        self.seq+=1
        tmp=self.result_path+".tmp"
        with open(tmp,"w",encoding="utf-8") as f:
            json.dump({"seq":self.seq,"action":"pick","mode":mode,"point":point},f)
        os.replace(tmp,self.result_path)
    def wheelEvent(self,e):
        factor=1.22 if e.angleDelta().y()>0 else 1/1.22
        self.scale(factor,factor)
    def mousePressEvent(self,e):
        self._press_pos=e.position().toPoint()
        super().mousePressEvent(e)
    def mouseReleaseEvent(self,e):
        super().mouseReleaseEvent(e)
        if e.button()==Qt.LeftButton and hasattr(self,"_press_pos"):
            pos=e.position().toPoint()
            if (pos-self._press_pos).manhattanLength()<5:
                scene_pt=self.mapToScene(pos)
                x=scene_pt.x(); y=scene_pt.y()
                lat=self.lat1-y/(R*math.pi/180)
                lon=self.lon0+x/(R*math.pi/180*self.coslat)
                mode=self.state.get("pick_mode","start")
                self.write_action(mode,(lat,lon))
    def keyPressEvent(self,e):
        if e.key()==Qt.Key_Plus: self.scale(1.22,1.22)
        elif e.key()==Qt.Key_Minus: self.scale(1/1.22,1/1.22)
        elif e.key()==Qt.Key_0: self.fit_map()
        else: super().keyPressEvent(e)

class Window(QMainWindow):
    def __init__(self,data_path,state_path,result_path,parent_hwnd=None):
        super().__init__()
        with open(data_path,"rb") as f: data=pickle.load(f)
        self.setWindowTitle("Карта — моделирование оптимального маршрута")
        self.resize(1250,850)
        self.view=MapView(data,state_path,result_path); self.setCentralWidget(self.view)
        self.statusBar().showMessage("Перетаскивание — перемещение | Колесо — масштаб | 0 — вся карта")
        self.parent_hwnd=int(parent_hwnd) if parent_hwnd else None
        self._embed_timer=QTimer(self); self._embed_timer.timeout.connect(self._fit_host); self._embed_timer.start(250)
    def showEvent(self,event):
        super().showEvent(event)
        QTimer.singleShot(0,self._attach_to_host)
    def _attach_to_host(self):
        if not self.parent_hwnd or sys.platform!="win32": return
        try:
            import ctypes
            import ctypes.wintypes as wintypes

            user32=ctypes.WinDLL("user32", use_last_error=True)
            hwnd=wintypes.HWND(int(self.winId()))
            parent=wintypes.HWND(self.parent_hwnd)

            # Явно задаём WinAPI-типы, чтобы HWND не обрезался на 64-битной Windows.
            user32.SetParent.argtypes=[wintypes.HWND,wintypes.HWND]
            user32.SetParent.restype=wintypes.HWND
            if not user32.SetParent(hwnd,parent) and ctypes.get_last_error():
                raise ctypes.WinError(ctypes.get_last_error())

            LONG_PTR=ctypes.c_ssize_t
            get_long=getattr(user32,"GetWindowLongPtrW",user32.GetWindowLongW)
            set_long=getattr(user32,"SetWindowLongPtrW",user32.SetWindowLongW)
            get_long.argtypes=[wintypes.HWND,ctypes.c_int]
            get_long.restype=LONG_PTR
            set_long.argtypes=[wintypes.HWND,ctypes.c_int,LONG_PTR]
            set_long.restype=LONG_PTR

            GWL_STYLE=-16
            WS_POPUP=0x80000000
            WS_CAPTION=0x00C00000
            WS_THICKFRAME=0x00040000
            WS_SYSMENU=0x00080000
            WS_MINIMIZEBOX=0x00020000
            WS_MAXIMIZEBOX=0x00010000
            WS_BORDER=0x00800000
            WS_DLGFRAME=0x00400000
            WS_CHILD=0x40000000
            WS_VISIBLE=0x10000000

            style=int(get_long(hwnd,GWL_STYLE))
            style &= ~(WS_POPUP|WS_CAPTION|WS_THICKFRAME|WS_SYSMENU|
                       WS_MINIMIZEBOX|WS_MAXIMIZEBOX|WS_BORDER|WS_DLGFRAME)
            style |= WS_CHILD|WS_VISIBLE
            set_long(hwnd,GWL_STYLE,style)

            user32.SetWindowPos.argtypes=[wintypes.HWND,wintypes.HWND,
                ctypes.c_int,ctypes.c_int,ctypes.c_int,ctypes.c_int,wintypes.UINT]
            user32.SetWindowPos.restype=wintypes.BOOL
            SWP_NOZORDER=0x0004
            SWP_NOACTIVATE=0x0010
            SWP_FRAMECHANGED=0x0020
            SWP_SHOWWINDOW=0x0040
            user32.SetWindowPos(hwnd,None,0,0,1,1,
                SWP_NOZORDER|SWP_NOACTIVATE|SWP_FRAMECHANGED|SWP_SHOWWINDOW)
            self._fit_host()
        except Exception as exc:
            self.statusBar().showMessage("Не удалось встроить карту: "+str(exc))
    def _fit_host(self):
        if not self.parent_hwnd or sys.platform!="win32": return
        try:
            import ctypes
            import ctypes.wintypes
            if not ctypes.windll.user32.IsWindow(self.parent_hwnd):
                self.close()
                return
            rect=ctypes.wintypes.RECT()
            if ctypes.windll.user32.GetClientRect(self.parent_hwnd,ctypes.byref(rect)):
                width=max(1,rect.right-rect.left); height=max(1,rect.bottom-rect.top)
                ctypes.windll.user32.MoveWindow(int(self.winId()),0,0,width,height,True)
        except Exception: pass
def main():
    if len(sys.argv)<4: raise SystemExit("Usage: qt_map_viewer.py data.pkl state.json result.json [host_hwnd]")
    app=QApplication(sys.argv); w=Window(*sys.argv[1:4],parent_hwnd=(sys.argv[4] if len(sys.argv)>4 else None)); w.show(); sys.exit(app.exec())
if __name__=="__main__": main()
