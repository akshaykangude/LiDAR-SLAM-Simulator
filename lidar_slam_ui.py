"""
LiDAR SLAM Simulator — Full UI Edition
=======================================
Everything is controlled from on-screen toolbars and panels.
No keyboard shortcuts needed for features (movement still uses keys).

pip install pygame numpy
python lidar_slam_ui.py
"""

import pygame, numpy as np, sys, math, time, json, heapq, os
from copy import deepcopy

# ══════════════════════════════════════════════════════════════════════════════
#  LAYOUT
# ══════════════════════════════════════════════════════════════════════════════
WIN_W, WIN_H   = 1440, 860
TOOLBAR_H      = 48          # top toolbar
SCENE_W        = 860
SCENE_H        = WIN_H - TOOLBAR_H
RPANEL_X       = SCENE_W
RPANEL_W       = WIN_W - SCENE_W

WORLD_HALF     = 9.0         # metres each side
MAP_FILE       = "lidar_map.json"

# ══════════════════════════════════════════════════════════════════════════════
#  COLOURS
# ══════════════════════════════════════════════════════════════════════════════
C = dict(
    bg         = (14, 14, 12),
    bg2        = (20, 20, 18),
    bg3        = (28, 28, 25),
    panel      = (18, 18, 16),
    border     = (50, 50, 46),
    border2    = (80, 80, 74),
    text       = (194,192,182),
    text_dim   = (90, 90, 84),
    text_hi    = (240,238,228),
    grid       = (28, 28, 25),
    wall       = (180,175,160),
    room_wall  = (220,215,200),
    hit        = (29, 158,117),
    ray        = (55, 138,221),
    robot      = (239,159, 39),
    robot_b    = (160,100, 20),
    free       = (30,  42, 30),
    occ        = (16,  16, 14),
    path       = (239,159, 39),
    goal       = (226, 75, 74),
    match      = (29, 200, 90),
    calib      = (127,119,221),
    build      = (216, 90, 48),
    obstacle   = (216, 90, 48),
    ob_sel     = (255,160, 60),
    btn_on     = (29, 158,117),
    btn_off    = (40,  40, 36),
    btn_hover  = (55,  54, 50),
    btn_text   = (194,192,182),
    slider_bg  = (35,  35, 32),
    slider_fg  = (55, 138,221),
    accent     = (55, 138,221),
    danger     = (226, 75, 74),
    warn       = (239,159, 39),
)

OBJ_COLORS = [
    (55,138,221),(29,158,117),(216,90,48),(212,83,126),
    (127,119,221),(239,159,39),(226,75,74),(99,153,34),
    (0,180,200),(180,120,60),(140,80,200),(60,160,100),
]

# ══════════════════════════════════════════════════════════════════════════════
#  MATH
# ══════════════════════════════════════════════════════════════════════════════
def ray_seg(ox,oy,dx,dy,x1,y1,x2,y2):
    sx,sy=x2-x1,y2-y1
    d=dx*sy-dy*sx
    if abs(d)<1e-9: return None
    t=((x1-ox)*sy-(y1-oy)*sx)/d
    u=((x1-ox)*dy-(y1-oy)*dx)/d
    return t if t>1e-5 and 0<=u<=1 else None

def ray_circle(ox,oy,dx,dy,cx,cy,r):
    fx,fy=ox-cx,oy-cy
    a=dx*dx+dy*dy; b=2*(fx*dx+fy*dy); c=fx*fx+fy*fy-r*r
    disc=b*b-4*a*c
    if disc<0: return None
    t=(-b-math.sqrt(disc))/(2*a)
    return t if t>1e-5 else None

def ray_box(ox,oy,dx,dy,bx,by,bw,bh):
    segs=[(bx,by,bx+bw,by),(bx+bw,by,bx+bw,by+bh),
          (bx+bw,by+bh,bx,by+bh),(bx,by+bh,bx,by)]
    mt=None
    for s in segs:
        t=ray_seg(ox,oy,dx,dy,*s)
        if t and (mt is None or t<mt): mt=t
    return mt

def lerp_c(c1,c2,t):
    t=max(0,min(1,t))
    return tuple(int(c1[i]+t*(c2[i]-c1[i])) for i in range(3))

def dist_pt_seg(px,py,x1,y1,x2,y2):
    dx,dy=x2-x1,y2-y1
    if dx==dy==0: return math.hypot(px-x1,py-y1)
    t=max(0,min(1,((px-x1)*dx+(py-y1)*dy)/(dx*dx+dy*dy)))
    return math.hypot(px-(x1+t*dx),py-(y1+t*dy))

def bresenham(r0,c0,r1,c1):
    pts=[]
    dr,dc=abs(r1-r0),abs(c1-c0)
    sr=1 if r0<r1 else -1; sc=1 if c0<c1 else -1; err=dr-dc
    while True:
        pts.append((r0,c0))
        if r0==r1 and c0==c1: break
        e2=2*err
        if e2>-dc: err-=dc; r0+=sr
        if e2< dr: err+=dr; c0+=sc
    return pts

# ══════════════════════════════════════════════════════════════════════════════
#  OCCUPANCY GRID
# ══════════════════════════════════════════════════════════════════════════════
GRID_RES = 0.08   # metres per cell
GRID_N   = int(WORLD_HALF*2/GRID_RES)

class OccGrid:
    UNK=128; FREE=220; OCC=20
    def __init__(self):
        self.g=np.full((GRID_N,GRID_N),self.UNK,dtype=np.uint8)
    def w2c(self,wx,wy):
        c=int((wx+WORLD_HALF)/GRID_RES); r=int((wy+WORLD_HALF)/GRID_RES)
        if 0<=r<GRID_N and 0<=c<GRID_N: return r,c
        return None
    def c2w(self,r,c):
        return -WORLD_HALF+(c+0.5)*GRID_RES,-WORLD_HALF+(r+0.5)*GRID_RES
    def update(self,rx,ry,hits):
        rc=self.w2c(rx,ry)
        if not rc: return
        for hx,hy in hits:
            hc=self.w2c(hx,hy)
            if not hc: continue
            for r,c in bresenham(*rc,*hc):
                if self.g[r,c]!=self.OCC: self.g[r,c]=self.FREE
            self.g[hc[0],hc[1]]=self.OCC
    def to_dict(self): return {"g":self.g.tolist()}
    def from_dict(self,d): self.g=np.array(d["g"],dtype=np.uint8)
    def clone(self): o=OccGrid(); o.g=self.g.copy(); return o

# ══════════════════════════════════════════════════════════════════════════════
#  A* PATHFINDING  (robot-radius inflation)
# ══════════════════════════════════════════════════════════════════════════════
def _inflate_grid(grid, pad_cells):
    """Return a boolean blocked-mask with obstacles inflated by pad_cells."""
    occ_mask = (grid.g == OccGrid.OCC)
    if pad_cells == 0:
        return occ_mask
    # Morphological dilation using a square kernel
    blocked = np.zeros_like(occ_mask)
    p = pad_cells
    # Shift in every direction within pad radius
    for dr in range(-p, p+1):
        for dc in range(-p, p+1):
            if dr==0 and dc==0:
                blocked |= occ_mask
                continue
            if abs(dr)>p or abs(dc)>p: continue
            # circular pad (better than square)
            if math.hypot(dr,dc) > p+0.5: continue
            shifted = np.zeros_like(occ_mask)
            r0s = max(0, dr); r0d = max(0,-dr)
            c0s = max(0, dc); c0d = max(0,-dc)
            re = GRID_N - abs(dr); ce = GRID_N - abs(dc)
            shifted[r0s:r0s+re, c0s:c0s+ce] = occ_mask[r0d:r0d+re, c0d:c0d+ce]
            blocked |= shifted
    return blocked


def astar(grid, start_w, goal_w, robot_r):
    sc=grid.w2c(*start_w); gc=grid.w2c(*goal_w)
    if not sc or not gc: return []
    pad=max(0,int(math.ceil(robot_r/GRID_RES)))

    # Pre-inflate obstacles into a boolean mask — much more accurate than
    # checking a neighbourhood at query time
    blocked_mask = _inflate_grid(grid, pad)

    def blocked(r,c):
        if not(0<=r<GRID_N and 0<=c<GRID_N): return True
        return bool(blocked_mask[r,c])

    def h(a,b): return math.hypot(a[0]-b[0],a[1]-b[1])

    open_set=[(h(sc,gc),0.0,sc)]
    came={}; gs={sc:0.0}
    dirs=[(0,1),(0,-1),(1,0),(-1,0),(1,1),(1,-1),(-1,1),(-1,-1)]

    while open_set:
        _,cost,cur=heapq.heappop(open_set)
        if cur==gc:
            path=[]
            while cur in came: path.append(grid.c2w(*cur)); cur=came[cur]
            path.append(grid.c2w(*sc))
            return list(reversed(path))
        for dr,dc in dirs:
            nb=(cur[0]+dr,cur[1]+dc)
            if blocked(*nb): continue
            ng=cost+(1.414 if abs(dr)+abs(dc)==2 else 1.0)
            if ng<gs.get(nb,1e18):
                came[nb]=cur; gs[nb]=ng
                heapq.heappush(open_set,(ng+h(nb,gc),ng,nb))
    return []

# ══════════════════════════════════════════════════════════════════════════════
#  UI PRIMITIVES
# ══════════════════════════════════════════════════════════════════════════════
class Button:
    def __init__(self,rect,label,icon="",toggle=False,active=False,color=None,tip=""):
        self.rect=pygame.Rect(rect); self.label=label; self.icon=icon
        self.toggle=toggle; self.active=active
        self.color=color or C["accent"]; self.tip=tip
        self.hover=False
    def draw(self,surf,font):
        col=self.color if self.active else (C["btn_hover"] if self.hover else C["btn_off"])
        pygame.draw.rect(surf,col,self.rect,border_radius=5)
        pygame.draw.rect(surf,self.color if self.active else C["border"],self.rect,1,border_radius=5)
        txt=f"{self.icon} {self.label}".strip() if self.icon else self.label
        t=font.render(txt,True,C["text_hi"] if self.active else C["btn_text"])
        surf.blit(t,(self.rect.centerx-t.get_width()//2,self.rect.centery-t.get_height()//2))
    def handle(self,event):
        if event.type==pygame.MOUSEMOTION:
            self.hover=self.rect.collidepoint(event.pos)
        if event.type==pygame.MOUSEBUTTONDOWN and event.button==1:
            if self.rect.collidepoint(event.pos):
                if self.toggle: self.active=not self.active
                return True
        return False

class Slider:
    def __init__(self,rect,label,vmin,vmax,value,fmt="{:.1f}",color=None):
        self.rect=pygame.Rect(rect); self.label=label
        self.vmin=vmin; self.vmax=vmax; self.value=value
        self.fmt=fmt; self.color=color or C["slider_fg"]
        self.dragging=False
    def draw(self,surf,font):
        # label
        t=font.render(self.label,True,C["text_dim"])
        surf.blit(t,(self.rect.x,self.rect.y-14))
        # track
        pygame.draw.rect(surf,C["slider_bg"],self.rect,border_radius=3)
        # fill
        frac=(self.value-self.vmin)/(self.vmax-self.vmin)
        fw=max(6,int(frac*self.rect.width))
        filled=pygame.Rect(self.rect.x,self.rect.y,fw,self.rect.height)
        pygame.draw.rect(surf,self.color,filled,border_radius=3)
        # thumb
        tx=self.rect.x+int(frac*self.rect.width)
        pygame.draw.circle(surf,C["text"],(tx,self.rect.centery),7)
        # value
        vt=font.render(self.fmt.format(self.value),True,C["text"])
        surf.blit(vt,(self.rect.right+5,self.rect.y-1))
    def handle(self,event):
        if event.type==pygame.MOUSEBUTTONDOWN and event.button==1:
            hx=self.rect.x+int((self.value-self.vmin)/(self.vmax-self.vmin)*self.rect.width)
            if math.hypot(event.pos[0]-hx,event.pos[1]-self.rect.centery)<12:
                self.dragging=True
        if event.type==pygame.MOUSEBUTTONUP: self.dragging=False
        if event.type==pygame.MOUSEMOTION and self.dragging:
            frac=(event.pos[0]-self.rect.x)/self.rect.width
            self.value=max(self.vmin,min(self.vmax,self.vmin+frac*(self.vmax-self.vmin)))
            return True
        return False

# ══════════════════════════════════════════════════════════════════════════════
#  OBSTACLE OBJECTS
# ══════════════════════════════════════════════════════════════════════════════
class CircleOb:
    def __init__(self,oid,x,y,r,color,label):
        self.id=oid; self.x=x; self.y=y; self.r=r
        self.color=color; self.label=label; self.kind="circle"
    def hit(self,wx,wy): return math.hypot(wx-self.x,wy-self.y)<=self.r+0.3
    def cast(self,ox,oy,dx,dy): return ray_circle(ox,oy,dx,dy,self.x,self.y,self.r)
    def draw(self,surf,w2s,sel,scale):
        p=w2s(self.x,self.y); pr=max(4,int(self.r*scale))
        col=C["ob_sel"] if sel else self.color
        s=pygame.Surface((pr*2+4,pr*2+4),pygame.SRCALPHA)
        pygame.draw.circle(s,(*self.color,50),(pr+2,pr+2),pr)
        surf.blit(s,(p[0]-pr-2,p[1]-pr-2))
        pygame.draw.circle(surf,col,p,pr,2 if not sel else 3)
        if sel: pygame.draw.circle(surf,(255,255,255),p,pr+4,1)

class BoxOb:
    def __init__(self,oid,x,y,w,h,color,label):
        self.id=oid; self.x=x; self.y=y; self.w=w; self.h=h
        self.color=color; self.label=label; self.kind="box"
    def hit(self,wx,wy):
        return self.x-self.w/2-0.2<=wx<=self.x+self.w/2+0.2 and \
               self.y-self.h/2-0.2<=wy<=self.y+self.h/2+0.2
    def cast(self,ox,oy,dx,dy):
        return ray_box(ox,oy,dx,dy,self.x-self.w/2,self.y-self.h/2,self.w,self.h)
    def draw(self,surf,w2s,sel,scale):
        tl=w2s(self.x-self.w/2,self.y+self.h/2)
        pw,ph=max(4,int(self.w*scale)),max(4,int(self.h*scale))
        col=C["ob_sel"] if sel else self.color
        s=pygame.Surface((pw,ph),pygame.SRCALPHA)
        s.fill((*self.color,50))
        surf.blit(s,tl)
        pygame.draw.rect(surf,col,(*tl,pw,ph),2 if not sel else 3)
        if sel: pygame.draw.rect(surf,(255,255,255),(tl[0]-4,tl[1]-4,pw+8,ph+8),1)

# ══════════════════════════════════════════════════════════════════════════════
#  MAIN SIMULATOR
# ══════════════════════════════════════════════════════════════════════════════
class App:
    # ── TOOLS ──
    TOOL_NAVIGATE = "NAVIGATE"
    TOOL_ADD_CIRCLE = "ADD_CIRCLE"
    TOOL_ADD_BOX    = "ADD_BOX"
    TOOL_ADD_WALL   = "ADD_WALL"
    TOOL_MOVE_OBJ   = "MOVE_OBJ"
    TOOL_RESIZE_OBJ = "RESIZE_OBJ"
    TOOL_DEL_OBJ    = "DELETE_OBJ"
    TOOL_SET_GOAL   = "SET_GOAL"
    TOOL_RESIZE_ROOM= "RESIZE_ROOM"

    def __init__(self):
        pygame.init()
        self.screen=pygame.display.set_mode((WIN_W,WIN_H))
        pygame.display.set_caption("LiDAR SLAM — Interactive")
        self.clock=pygame.time.Clock()
        self.fn=pygame.font.SysFont("consolas",11)
        self.fm=pygame.font.SysFont("consolas",13)
        self.fl=pygame.font.SysFont("consolas",15,bold=True)
        self.fi=pygame.font.SysFont("consolas",11,bold=True)

        # world / scene
        self.room_w=7.0; self.room_h=5.5
        self.scale=SCENE_W/(WORLD_HALF*2)
        # scx/scy = centre in SURFACE coords; cx/cy = centre in SCREEN coords
        self.scx=SCENE_W//2; self.scy=SCENE_H//2
        self.cx =SCENE_W//2; self.cy =TOOLBAR_H+SCENE_H//2

        # robot
        self.rx=0.0; self.ry=0.0; self.rtheta=0.0
        self.robot_r=0.25    # metres

        # lidar
        self.num_rays=360
        self.max_range=8.0
        self.scan_hz=10
        self.distances=[None]*360
        self.scan_count=0
        self.last_scan_t=0.0

        # objects & walls
        self.objects=[]; self.next_id=0; self.color_idx=0
        self.custom_walls=[]
        self._make_default_scene()

        # grid & map
        self.occ=OccGrid()
        self.saved_map=None
        self.saved_scans=[]
        self.recording=False

        # path
        self.goal=None; self.path=[]; self.path_idx=0; self.following=False
        self.goal_unreachable=False

        # calib
        self.calib_mode=False; self.calib_scans=[]; self.match_result=None

        # tool state
        self.tool=self.TOOL_NAVIGATE
        self.selected=None        # selected object id
        self.drag_obj=None; self.drag_off=(0,0)
        self.wall_start=None; self.wall_preview=None
        self.resize_handle=None   # for room resize drag
        self.room_drag_start=None

        # map cache
        self._map_surf=None; self._map_dirty=True

        # status
        self.status="Ready"
        self.tooltip=""
        # proximity zones (distances in metres along FOV)
        self.prox_green  = 3.0   # safe
        self.prox_yellow = 1.5   # warning
        self.prox_red    = 0.6   # danger — stop
        self.prox_hits   = {}    # angle→dist for FOV sector
        self.closest_fwd = None  # closest object in forward FOV


        # ── BUILD UI ──
        self._build_ui()

    # ── UI layout ──────────────────────────────────────────────────────────────

    def _build_ui(self):
        # ── TOP TOOLBAR BUTTONS ──
        bh=34; by=(TOOLBAR_H-bh)//2; bx=8; gap=6
        def tb(label,icon,w,toggle=False,active=False,color=None,tip=""):
            nonlocal bx
            b=Button((bx,by,w,bh),label,icon,toggle=toggle,active=active,color=color or C["accent"],tip=tip)
            bx+=w+gap; return b

        self.btn_navigate= tb("Navigate","",72, toggle=True, active=True, color=C["btn_on"],  tip="Move robot with arrow keys")
        self.btn_add_circ= tb("Circle",  "",64, toggle=True, color=C["obstacle"],tip="Add circle obstacle")
        self.btn_add_box = tb("Box",     "",50, toggle=True, color=C["obstacle"],tip="Add box obstacle")
        self.btn_add_wall= tb("Wall",    "",50, toggle=True, color=C["build"],   tip="Draw a wall segment")
        self.btn_move    = tb("Move",    "",52, toggle=True, color=C["warn"],    tip="Move obstacle")
        self.btn_resize  = tb("Resize",  "",58, toggle=True, color=C["warn"],    tip="Resize obstacle")
        self.btn_delete  = tb("Delete",  "",58, toggle=True, color=C["danger"],  tip="Delete obstacle/wall")
        self.btn_goal    = tb("Go To",   "",55, toggle=True, color=C["path"],    tip="Click to set navigation goal")
        bx+=10
        self.btn_record  = tb("Record",  "",66, toggle=True, color=C["danger"],  tip="Record scan poses for SLAM")
        self.btn_save    = tb("Save Map","",78,              color=C["match"],   tip="Save map to file")
        self.btn_load    = tb("Load Map","",78,              color=C["accent"],  tip="Load map from file")
        self.btn_calib   = tb("Calibrate","",80,             color=C["calib"],   tip="Rotate & localize on saved map")
        self.btn_clear   = tb("Clear Map","",82,             color=C["danger"],  tip="Clear occupancy grid")
        self.btn_resize_room = tb("Room Size","",84, toggle=True, color=C["build"],tip="Drag room corners to resize")

        self._tool_buttons = [
            self.btn_navigate, self.btn_add_circ, self.btn_add_box,
            self.btn_add_wall, self.btn_move, self.btn_resize,
            self.btn_delete, self.btn_goal, self.btn_resize_room,
        ]
        self._tool_map = {
            id(self.btn_navigate):  self.TOOL_NAVIGATE,
            id(self.btn_add_circ):  self.TOOL_ADD_CIRCLE,
            id(self.btn_add_box):   self.TOOL_ADD_BOX,
            id(self.btn_add_wall):  self.TOOL_ADD_WALL,
            id(self.btn_move):      self.TOOL_MOVE_OBJ,
            id(self.btn_resize):    self.TOOL_RESIZE_OBJ,
            id(self.btn_delete):    self.TOOL_DEL_OBJ,
            id(self.btn_goal):      self.TOOL_SET_GOAL,
            id(self.btn_resize_room): self.TOOL_RESIZE_ROOM,
        }

        # ── RIGHT PANEL SLIDERS ──
        sx=RPANEL_X+12; sw=RPANEL_W-80
        def sl(label,vmin,vmax,val,fmt="{:.1f}",y_off=0,color=None):
            return Slider((sx,TOOLBAR_H+y_off+16,sw,8),label,vmin,vmax,val,fmt,color)

        self.sl_lidar_range = sl("LiDAR range (m)",2,15,8.0,"{:.1f}",  20, C["hit"])
        self.sl_lidar_rays  = sl("Rays / scan",   60,360,360,"{:.0f}", 60, C["ray"])
        self.sl_fov         = sl("FOV (degrees)",  10,360,360,"{:.0f}", 100,C["ray"])
        self.sl_scan_hz     = sl("Scan Hz",         1, 30, 10,"{:.0f}", 140,C["accent"])
        self.sl_robot_r     = sl("Robot radius (m)",0.1,1.0,0.25,"{:.2f}",180,C["robot"])
        self.sl_robot_speed = sl("Move speed (m/step)",0.02,0.3,0.08,"{:.2f}",220,C["warn"])
        self.sl_obj_r       = sl("New circle r (m)",0.1,2.0,0.5,"{:.2f}",  280,C["obstacle"])
        self.sl_obj_w       = sl("New box W (m)",  0.3,4.0,1.2,"{:.2f}",  320,C["obstacle"])
        self.sl_obj_h       = sl("New box H (m)",  0.3,4.0,0.8,"{:.2f}",  360,C["obstacle"])
        self.sl_prox_green  = sl("Zone: Green (m)", 0.5,8.0,3.0,"{:.1f}", 410,(80,200,80))
        self.sl_prox_yellow = sl("Zone: Yellow (m)",0.3,5.0,1.5,"{:.1f}", 450,(230,190,50))
        self.sl_prox_red    = sl("Zone: Red (m)",   0.1,3.0,0.6,"{:.1f}", 490,(220,60,60))

        self._sliders = [
            self.sl_lidar_range, self.sl_lidar_rays, self.sl_fov, self.sl_scan_hz,
            self.sl_robot_r, self.sl_robot_speed,
            self.sl_obj_r, self.sl_obj_w, self.sl_obj_h,
            self.sl_prox_green, self.sl_prox_yellow, self.sl_prox_red,
        ]

    # ── helpers ────────────────────────────────────────────────────────────────

    def _make_default_scene(self):
        self.objects=[]; self.next_id=0; self.color_idx=0
        self._add_circle(3,2,0.5); self._add_circle(-2,3,0.4)
        self._add_box(2,-2.5,1.2,0.8); self._add_circle(-3,-2,0.6)

    def _nc(self): c=OBJ_COLORS[self.color_idx%len(OBJ_COLORS)]; self.color_idx+=1; return c

    def _add_circle(self,x,y,r):
        self.objects.append(CircleOb(self.next_id,x,y,r,self._nc(),f"C{self.next_id}"))
        self.next_id+=1; self._map_dirty=True

    def _add_box(self,x,y,w,h):
        self.objects.append(BoxOb(self.next_id,x,y,w,h,self._nc(),f"B{self.next_id}"))
        self.next_id+=1; self._map_dirty=True

    def w2s(self,wx,wy): return (int(self.scx+wx*self.scale),int(self.scy-wy*self.scale))
    def s2w(self,sx,sy): return ((sx-self.cx)/self.scale,-(sy-self.cy)/self.scale)

    def _all_walls(self):
        rw,rh=self.room_w,self.room_h
        room=[(-rw,-rh,rw,-rh),(rw,-rh,rw,rh),(rw,rh,-rw,rh),(-rw,rh,-rw,-rh)]
        return room+self.custom_walls

    def _set_tool(self,new_tool):
        self.tool=new_tool
        for b in self._tool_buttons:
            b.active=(self._tool_map.get(id(b))==new_tool)
        self.goal_unreachable=False
        tool_hints={
            self.TOOL_NAVIGATE:   "Arrow keys / WASD to move. Q/E rotate.",
            self.TOOL_ADD_CIRCLE: "Click scene to place circle.",
            self.TOOL_ADD_BOX:    "Click scene to place box.",
            self.TOOL_ADD_WALL:   "Click+drag to draw wall. Right-click to delete.",
            self.TOOL_MOVE_OBJ:   "Click object then drag to move.",
            self.TOOL_RESIZE_OBJ: "Click object then drag to resize.",
            self.TOOL_DEL_OBJ:    "Click object/wall to delete.",
            self.TOOL_SET_GOAL:   "Click destination on map.",
            self.TOOL_RESIZE_ROOM:"Drag the orange corner handles to resize room.",
        }
        self.status=tool_hints.get(new_tool,"")

    # ── raycasting ─────────────────────────────────────────────────────────────

    def _cast(self,ox,oy,angle_deg):
        rad=math.radians(angle_deg); dx,dy=math.cos(rad),math.sin(rad)
        mt=self.max_range
        for x1,y1,x2,y2 in self._all_walls():
            t=ray_seg(ox,oy,dx,dy,x1,y1,x2,y2)
            if t and t<mt: mt=t
        for o in self.objects:
            t=o.cast(ox,oy,dx,dy)
            if t and t<mt: mt=t
        return mt if mt<self.max_range else None

    def _do_scan(self):
        nr=max(1,int(self.sl_lidar_rays.value))
        fov=min(360,max(1,int(self.sl_fov.value)))
        half=fov/2.0
        self.distances=[None]*360
        hits=[]
        # distribute rays evenly across the FOV arc
        for i in range(nr):
            # local angle within FOV: from -half to +half
            local_ang = -half + (i/(max(1,nr-1)))*fov if nr>1 else 0
            abs_ang=int((self.rtheta+local_ang)%360)
            d=self._cast(self.rx,self.ry,(self.rtheta+local_ang)%360)
            self.distances[abs_ang]=d
            if d is not None:
                rad=math.radians((self.rtheta+local_ang)%360)
                hits.append((self.rx+math.cos(rad)*d,self.ry+math.sin(rad)*d))
        self.occ.update(self.rx,self.ry,hits)
        self._map_dirty=True; self.scan_count+=1
        # Compute closest distance within forward FOV for proximity zones
        fov_h=min(360,max(1,int(self.sl_fov.value)))/2.0
        fwd_dists=[d for i,d in enumerate(self.distances)
                   if d is not None and
                   abs(((i-self.rtheta+540)%360)-180)<=fov_h]
        self.closest_fwd=min(fwd_dists) if fwd_dists else None
        if self.recording:
            self.saved_scans.append({
                "x":self.rx,"y":self.ry,"theta":self.rtheta,
                "dists":[d if d is not None else -1 for d in self.distances]
            })

    # ── map IO ─────────────────────────────────────────────────────────────────

    def _save_map(self):
        data={
            "walls":self._all_walls(),
            "custom_walls":self.custom_walls,
            "grid":self.occ.to_dict(),
            "scans":self.saved_scans,
            "room_w":self.room_w,"room_h":self.room_h,
        }
        with open(MAP_FILE,"w") as f: json.dump(data,f)
        self.status=f"Saved → {MAP_FILE}"

    def _load_map(self):
        if not os.path.exists(MAP_FILE):
            self.status=f"Not found: {MAP_FILE}"; return
        with open(MAP_FILE) as f: data=json.load(f)
        self.custom_walls=[tuple(w) for w in data.get("custom_walls",[])]
        self.occ.from_dict(data["grid"])
        self.saved_scans=data.get("scans",[])
        self.room_w=data.get("room_w",7.0); self.room_h=data.get("room_h",5.5)
        self.saved_map=self.occ.clone()
        self._map_dirty=True
        self.status=f"Loaded ← {MAP_FILE} ({len(self.saved_scans)} poses)"

    # ── calibration ────────────────────────────────────────────────────────────

    def _start_calib(self):
        if not self.saved_scans: self.status="Record + Save a map first!"; return
        self.calib_mode=True; self.calib_scans=[]; self.match_result=None
        self.status="Calibrating: rotating 360°…"

    def _calib_tick(self):
        self.rtheta=(self.rtheta+2)%360
        dists=[None]*360
        for i in range(360):
            dists[i]=self._cast(self.rx,self.ry,(self.rtheta+i)%360)
        self.calib_scans.append(dists)
        if len(self.calib_scans)>=180:
            self.calib_mode=False; self._run_localize()

    def _run_localize(self):
        walls=self._all_walls()
        best_s=0; best_p=None
        for dists in self.calib_scans:
            for pose in self.saved_scans:
                s=self._score(dists,pose["x"],pose["y"],pose["theta"],walls)
                if s>best_s: best_s=s; best_p=(pose["x"],pose["y"],pose["theta"])
        if best_p and best_s>=0.80:
            self.match_result=(*best_p,best_s)
            self.status=f"MATCH {best_s*100:.0f}% at x={best_p[0]:.2f} y={best_p[1]:.2f}"
        else:
            self.match_result=None
            self.status=f"No match (best={best_s*100:.0f}%). Drive around more."

    def _score(self,scan,px,py,ptheta,walls):
        tol=0.25; ok=0; total=0
        for i in range(0,360,4):
            d=scan[i];
            if d is None: continue
            total+=1
            rad=math.radians((ptheta+i)%360); dx,dy=math.cos(rad),math.sin(rad)
            mt=self.max_range
            for x1,y1,x2,y2 in walls:
                t=ray_seg(px,py,dx,dy,x1,y1,x2,y2)
                if t and t<mt: mt=t
            if mt<self.max_range and abs(d-mt)<tol: ok+=1
        return ok/total if total else 0

    # ── pathfinding ────────────────────────────────────────────────────────────

    def _set_goal(self,wx,wy):
        self.goal=(wx,wy)
        self.goal_unreachable=False
        rr=self.sl_robot_r.value
        # First attempt: full robot radius inflation
        self.path=astar(self.occ,(self.rx,self.ry),(wx,wy),rr)
        if self.path:
            self.path_idx=0; self.following=True
            self.status=f"Path found: {len(self.path)} waypoints — following…"
            return
        # Second attempt: half radius (squeeze through narrower gaps)
        self.status="Trying alternate route…"
        self.path=astar(self.occ,(self.rx,self.ry),(wx,wy),rr*0.5)
        if self.path:
            self.path_idx=0; self.following=True
            self.status=f"Narrow path found ({len(self.path)} pts) — following carefully…"
            return
        # Third attempt: ignore robot size entirely (pure geometric path)
        self.path=astar(self.occ,(self.rx,self.ry),(wx,wy),0.0)
        if self.path:
            self.path_idx=0; self.following=True
            self.status=f"Tight path found ({len(self.path)} pts) — caution: narrow gap!"
            return
        # All attempts failed — mark unreachable on scene
        self.following=False
        self.goal_unreachable=True
        self.status="UNREACHABLE — no route exists. Add less obstacles or enlarge room."

    def _follow_path(self):
        if not self.following or not self.path: return
        if self.path_idx>=len(self.path):
            self.following=False; self.status="Goal reached!"; return

        tx,ty=self.path[self.path_idx]
        d=math.hypot(tx-self.rx,ty-self.ry)
        if d<0.15: self.path_idx+=1; return

        ang=math.degrees(math.atan2(ty-self.ry,tx-self.rx))
        move_ang=ang%360

        # ── Real-time obstacle guard ──────────────────────────────────
        # Cast a forward ray in the direction of motion.
        # If anything is closer than safety_dist, stop and replan.
        safety_dist = self.sl_robot_r.value * 2.5   # 2.5× robot radius
        fwd_d = self._cast(self.rx, self.ry, move_ang)
        if fwd_d is not None and fwd_d < safety_dist:
            # Blocked — try replanning with tighter clearance
            self.path = astar(self.occ,(self.rx,self.ry),(self.goal[0],self.goal[1]),
                              self.sl_robot_r.value*0.4)
            if self.path:
                self.path_idx=0
                self.status="Replanning around obstacle…"
            else:
                self.following=False
                self.goal_unreachable=True
                self.status="Path blocked — obstacle too close. STOPPED."
            return

        self.rtheta=move_ang
        spd=min(d, self.sl_robot_speed.value*2)
        self.rx+=math.cos(math.radians(move_ang))*spd
        self.ry+=math.sin(math.radians(move_ang))*spd

    # ── drawing ────────────────────────────────────────────────────────────────

    def _draw_map(self):
        s=pygame.Surface((SCENE_W,SCENE_H))
        s.fill(C["bg"])
        cs=self.scale*GRID_RES
        g=self.occ.g
        for r in range(GRID_N):
            for c in range(GRID_N):
                v=g[r,c]
                if v==OccGrid.UNK: continue
                wx,wy=self.occ.c2w(r,c)
                sx,sy=self.scx+wx*self.scale, self.scy-wy*self.scale
                col=C["free"] if v==OccGrid.FREE else C["occ"]
                pygame.draw.rect(s,col,(int(sx-cs/2),int(sy-cs/2),max(1,int(cs)),max(1,int(cs))))
        self._map_surf=s; self._map_dirty=False

    def _draw_scene(self):
        if self._map_dirty or self._map_surf is None: self._draw_map()
        surf=self._map_surf.copy()

        # grid rings
        for r in range(2,int(self.max_range)+1,2):
            pygame.draw.circle(surf,C["grid"],(self.scx,self.scy),int(r*self.scale),1)

        # room resize handles
        if self.tool==self.TOOL_RESIZE_ROOM:
            for hx,hy in self._room_handles():
                sx,sy=self.w2s(hx,hy)
                pygame.draw.circle(surf,C["warn"],(sx,sy),8)
                pygame.draw.circle(surf,(255,255,255),(sx,sy),8,2)

        # walls
        for x1,y1,x2,y2 in self.custom_walls:
            col=C["danger"] if self.tool==self.TOOL_DEL_OBJ else C["wall"]
            pygame.draw.line(surf,col,self.w2s(x1,y1),self.w2s(x2,y2),2)
        rw,rh=self.room_w,self.room_h
        for x1,y1,x2,y2 in [(-rw,-rh,rw,-rh),(rw,-rh,rw,rh),(rw,rh,-rw,rh),(-rw,rh,-rw,-rh)]:
            pygame.draw.line(surf,C["room_wall"],self.w2s(x1,y1),self.w2s(x2,y2),3)

        # wall preview
        if self.tool==self.TOOL_ADD_WALL and self.wall_start and self.wall_preview:
            pygame.draw.line(surf,C["build"],self.w2s(*self.wall_start),self.w2s(*self.wall_preview),2)

        # path
        if self.path and len(self.path)>1:
            pts=[self.w2s(*p) for p in self.path]
            pygame.draw.lines(surf,C["path"],False,pts,2)
            for p in pts: pygame.draw.circle(surf,C["path"],p,3)

        # goal marker
        if self.goal:
            gx,gy=self.w2s(*self.goal)
            gcol=C["danger"] if self.goal_unreachable else C["goal"]
            pygame.draw.circle(surf,gcol,(gx,gy),10,2)
            pygame.draw.line(surf,gcol,(gx-10,gy),(gx+10,gy),2)
            pygame.draw.line(surf,gcol,(gx,gy-10),(gx,gy+10),2)
            if self.goal_unreachable:
                # Red pulsing UNREACHABLE badge at goal
                alpha=128+int(127*math.sin(time.time()*4))
                ub_surf=pygame.Surface((120,22),pygame.SRCALPHA)
                ub_surf.fill((*C["danger"],min(255,alpha//2)))
                surf.blit(ub_surf,(gx-60,gy+14))
                ut=self.fm.render("UNREACHABLE",True,C["danger"])
                surf.blit(ut,(gx-ut.get_width()//2,gy+16))

        # FOV cone + rays
        fov=min(360,max(1,int(self.sl_fov.value)))
        half=fov/2.0
        rx0,ry0=self.w2s(self.rx,self.ry)
        ray_surf=pygame.Surface((SCENE_W,SCENE_H),pygame.SRCALPHA)
        # FOV boundary lines
        if fov<360:
            for side in [-1,1]:
                edge_ang=(self.rtheta+side*half)%360
                erad=math.radians(edge_ang)
                ex2=self.rx+math.cos(erad)*self.max_range
                ey2=self.ry+math.sin(erad)*self.max_range
                pygame.draw.line(ray_surf,(*C["ray"],60),(rx0,ry0),self.w2s(ex2,ey2),1)
        # rays within FOV
        for i,d in enumerate(self.distances):
            if d is None: continue
            # check if this angle index is within FOV
            local=((i-self.rtheta+540)%360)-180  # -180..180 relative to heading
            if abs(local)>half+1: continue
            rad=math.radians(i)
            hx=self.rx+math.cos(rad)*d; hy=self.ry+math.sin(rad)*d
            pygame.draw.line(ray_surf,(*C["ray"],18),(rx0,ry0),self.w2s(hx,hy),1)
        surf.blit(ray_surf,(0,0))

        # hit points (only within FOV)
        for i,d in enumerate(self.distances):
            if d is None: continue
            local=((i-self.rtheta+540)%360)-180
            if abs(local)>half+1: continue
            rad=math.radians(i)
            hx=self.rx+math.cos(rad)*d; hy=self.ry+math.sin(rad)*d
            pygame.draw.circle(surf,C["hit"],self.w2s(hx,hy),2)

        # objects
        for o in self.objects:
            o.draw(surf,self.w2s,self.selected==o.id,self.scale)

        # match ghost
        if self.match_result:
            mx,my,mth,msc=self.match_result
            gx,gy=self.w2s(mx,my)
            pygame.draw.circle(surf,C["match"],(gx,gy),16,2)
            mr=pygame.Rect(gx-40,gy+18,80,20)
            pygame.draw.rect(surf,C["match"],mr,1,border_radius=3)
            t=self.fm.render(f"ACCEPT {msc*100:.0f}%",True,C["match"])
            surf.blit(t,(mr.x+mr.width//2-t.get_width()//2,mr.y+2))

        # ── Proximity zone rings ──────────────────────────────────────
        rx,ry=self.w2s(self.rx,self.ry)
        rr=max(6,int(self.sl_robot_r.value*self.scale))
        fov_h=min(360,max(1,int(self.sl_fov.value)))/2.0
        hr=math.radians(self.rtheta)

        # Determine current zone colour based on closest forward hit
        cf=self.closest_fwd
        if   cf is not None and cf<=self.prox_red:    zone_col=(220,60,60)
        elif cf is not None and cf<=self.prox_yellow: zone_col=(230,190,50)
        elif cf is not None and cf<=self.prox_green:  zone_col=(80,200,80)
        else:                                          zone_col=(60,160,60)

        # Draw three zone arcs (green→yellow→red) as filled FOV wedges
        def draw_zone_arc(surf, cx, cy, r_m, color, alpha, fov_half, heading_rad):
            """Draw a filled arc wedge for one proximity zone."""
            if r_m<=0: return
            r_px=int(r_m*self.scale)
            if r_px<2: return
            arc_surf=pygame.Surface((r_px*2+4,r_px*2+4),pygame.SRCALPHA)
            ax,ay=r_px+2,r_px+2
            start_ang=-(heading_rad+math.radians(fov_half))
            end_ang  =-(heading_rad-math.radians(fov_half))
            if fov_half>=180:
                pygame.draw.circle(arc_surf,(*color,alpha),(ax,ay),r_px)
            else:
                pts=[(ax,ay)]
                steps=max(8,int(fov_half*2))
                for s in range(steps+1):
                    a=start_ang+s*(end_ang-start_ang)/steps
                    pts.append((int(ax+math.cos(a)*r_px),int(ay+math.sin(a)*r_px)))
                pygame.draw.polygon(arc_surf,(*color,alpha),pts)
            surf.blit(arc_surf,(cx-r_px-2,cy-r_px-2))

        draw_zone_arc(surf,rx,ry,self.prox_green, (80,200,80), 18, fov_h, hr)
        draw_zone_arc(surf,rx,ry,self.prox_yellow,(230,190,50),28, fov_h, hr)
        draw_zone_arc(surf,rx,ry,self.prox_red,   (220,60,60), 45, fov_h, hr)

        # Zone boundary rings
        for r_m,col in [(self.prox_green,(80,200,80)),
                        (self.prox_yellow,(230,190,50)),
                        (self.prox_red,(220,60,60))]:
            r_px=int(r_m*self.scale)
            if r_px>0:
                pygame.draw.circle(surf,col,(rx,ry),r_px,1)

        # ── Distance bar to closest forward object ────────────────────
        if cf is not None:
            bar_w=120; bar_h=10
            bx=rx-bar_w//2; by=ry-rr-28
            # background
            pygame.draw.rect(surf,(20,20,18),(bx,by,bar_w,bar_h),border_radius=3)
            frac=max(0,min(1,cf/max(0.1,self.prox_green)))
            if   cf<=self.prox_red:    fill_col=(220,60,60)
            elif cf<=self.prox_yellow: fill_col=(230,190,50)
            else:                      fill_col=(80,200,80)
            pygame.draw.rect(surf,fill_col,(bx,by,int(frac*bar_w),bar_h),border_radius=3)
            pygame.draw.rect(surf,(100,100,90),(bx,by,bar_w,bar_h),1,border_radius=3)
            dt=self.fn.render(f"{cf:.2f}m",True,fill_col)
            surf.blit(dt,(rx-dt.get_width()//2,by-13))
            # zone label
            if   cf<=self.prox_red:    zlbl="● RED ZONE — STOP"
            elif cf<=self.prox_yellow: zlbl="● WARN ZONE"
            else:                      zlbl="● SAFE"
            zt=self.fn.render(zlbl,True,fill_col)
            surf.blit(zt,(rx-zt.get_width()//2,by+bar_h+2))

        # ── Robot body ────────────────────────────────────────────────
        pygame.draw.circle(surf,zone_col,(rx,ry),rr+3,2)  # zone ring on robot
        pygame.draw.circle(surf,C["robot"],(rx,ry),rr)
        pygame.draw.circle(surf,C["robot_b"],(rx,ry),rr,2)
        ex=int(rx+math.cos(hr)*(rr+10)); ey=int(ry-math.sin(hr)*(rr+10))
        pygame.draw.line(surf,(255,220,100),(rx,ry),(ex,ey),2)
        pygame.draw.circle(surf,(255,220,100),(ex,ey),3)

        # calib arc
        if self.calib_mode:
            prog=len(self.calib_scans)/180
            pygame.draw.arc(surf,C["calib"],(rx-20,ry-20,40,40),0,prog*math.pi*2,3)

        # recording dot
        if self.recording and int(time.time()*2)%2==0:
            pygame.draw.circle(surf,C["danger"],(SCENE_W-18,18),7)
            t=self.fn.render("REC",True,C["danger"])
            surf.blit(t,(SCENE_W-38,12))

        # cursor tool hint (my-TOOLBAR_H = coord on surface)
        mx,my=pygame.mouse.get_pos()
        if 0<=mx<SCENE_W and TOOLBAR_H<=my<TOOLBAR_H+SCENE_H:
            wx,wy=self.s2w(mx,my)
            sy_surf=my-TOOLBAR_H
            t=self.fn.render(f"({wx:.2f}, {wy:.2f})",True,C["text_dim"])
            surf.blit(t,(mx-t.get_width()//2,sy_surf-18))

        self.screen.blit(surf,(0,TOOLBAR_H))

    def _draw_matrix(self,y):
        bw=RPANEL_W-16; bh=32; x=RPANEL_X+8
        t=self.fm.render("360° distance array",True,C["text"])
        self.screen.blit(t,(x,y)); y+=16
        cell=bw/360
        for i,d in enumerate(self.distances):
            px=int(x+i*cell); pw=max(1,int(cell)+1)
            if d is None: col=C["bg3"]
            else: col=lerp_c(C["occ"],C["hit"],1-(d/self.max_range))
            pygame.draw.rect(self.screen,col,(px,y,pw,bh))
        pygame.draw.rect(self.screen,C["border"],(x,y,bw,bh),1)
        # degree ticks
        for deg,lbl in[(0,"0°"),(90,"90°"),(180,"180°"),(270,"270°"),(359,"360°")]:
            tx=int(x+deg*cell)
            t=self.fn.render(lbl,True,C["text_dim"])
            self.screen.blit(t,(tx-t.get_width()//2,y+bh+2))

        # hover value
        mx,my2=pygame.mouse.get_pos()
        if x<=mx<=x+bw and y<=my2<=y+bh:
            idx=min(359,int((mx-x)/bw*360))
            d=self.distances[idx]
            tip=f"{idx}°: {d:.3f}m" if d else f"{idx}°: —"
            tt=self.fm.render(tip,True,C["text_hi"])
            self.screen.blit(tt,(mx+8,y-2))
        return y+bh+18

    def _draw_panel(self):
        pygame.draw.rect(self.screen,C["panel"],(RPANEL_X,TOOLBAR_H,RPANEL_W,WIN_H-TOOLBAR_H))
        pygame.draw.line(self.screen,C["border"],(RPANEL_X,TOOLBAR_H),(RPANEL_X,WIN_H),1)
        y=TOOLBAR_H+8

        y=self._draw_matrix(y)

        # sliders
        for sl in self._sliders:
            sl.draw(self.screen,self.fn); y=sl.rect.bottom+20

        y+=8
        # live stats
        valid=[d for d in self.distances if d is not None]
        stats=[
            ("Scan #",   str(self.scan_count)),
            ("Hits",     str(len(valid))),
            ("FOV",      f'{int(self.sl_fov.value)}°'),
            ("Min",      f"{min(valid):.3f}m" if valid else "—"),
            ("Max",      f"{max(valid):.3f}m" if valid else "—"),
            ("Robot",    f"({self.rx:.2f},{self.ry:.2f}) {self.rtheta:.0f}°"),
            ("Room",     f"{self.room_w*2:.1f}×{self.room_h*2:.1f}m"),
            ("Obstacles",str(len(self.objects))),
            ("Poses",    str(len(self.saved_scans))),
            ("Path pts", str(len(self.path))),
            ("Fwd dist", f"{self.closest_fwd:.2f}m" if self.closest_fwd else "—"),
            ("Zone",     ("RED" if self.closest_fwd and self.closest_fwd<=self.prox_red
                          else "WARN" if self.closest_fwd and self.closest_fwd<=self.prox_yellow
                          else "SAFE") if self.closest_fwd else "—"),
        ]
        for lbl,val in stats:
            tl=self.fn.render(lbl,True,C["text_dim"])
            tv=self.fn.render(val,True,C["text"])
            self.screen.blit(tl,(RPANEL_X+8,y))
            self.screen.blit(tv,(RPANEL_X+RPANEL_W-tv.get_width()-8,y))
            y+=14

        # match result box
        if self.match_result:
            mx2,my2,mth,msc=self.match_result
            r=pygame.Rect(RPANEL_X+8,y+4,RPANEL_W-16,52)
            pygame.draw.rect(self.screen,C["match"],r,1,border_radius=5)
            for i,ln in enumerate([f"MATCH {msc*100:.0f}%",
                                    f"x={mx2:.2f} y={my2:.2f}",
                                    "ENTER = accept position"]):
                t=self.fn.render(ln,True,C["match"])
                self.screen.blit(t,(RPANEL_X+12,y+8+i*14))

    def _draw_toolbar(self):
        pygame.draw.rect(self.screen,C["bg2"],(0,0,WIN_W,TOOLBAR_H))
        pygame.draw.line(self.screen,C["border"],(0,TOOLBAR_H),(WIN_W,TOOLBAR_H),1)
        for b in self._tool_buttons+[self.btn_record,self.btn_save,
                                      self.btn_load,self.btn_calib,self.btn_clear]:
            b.draw(self.screen,self.fn)
        # status
        st=self.fn.render(f"  {self.status}",True,C["text_dim"])
        self.screen.blit(st,(8,TOOLBAR_H-16))

    # ── room handles ───────────────────────────────────────────────────────────

    def _room_handles(self):
        return [(self.room_w,0),(0,self.room_h),(-self.room_w,0),(0,-self.room_h)]

    def _room_handle_hit(self,wx,wy):
        for i,(hx,hy) in enumerate(self._room_handles()):
            if math.hypot(wx-hx,wy-hy)<0.5: return i
        return None

    # ── events ─────────────────────────────────────────────────────────────────

    def _handle_events(self):
        for ev in pygame.event.get():
            if ev.type==pygame.QUIT: return False
            if ev.type==pygame.KEYDOWN and ev.key==pygame.K_ESCAPE: return False

            # sliders first
            for sl in self._sliders: sl.handle(ev)
            self.max_range=self.sl_lidar_range.value
            self.scan_hz=max(1,int(self.sl_scan_hz.value))
            self.prox_green =self.sl_prox_green.value
            self.prox_yellow=self.sl_prox_yellow.value
            self.prox_red   =self.sl_prox_red.value

            # ENTER = accept match
            if ev.type==pygame.KEYDOWN and ev.key==pygame.K_RETURN:
                if self.match_result:
                    self.rx,self.ry,self.rtheta=self.match_result[:3]
                    self.match_result=None; self.status="Relocated."

            # toolbar buttons
            for b in self._tool_buttons:
                if b.handle(ev):
                    new_tool=self._tool_map[id(b)]
                    self._set_tool(new_tool); break

            if self.btn_record.handle(ev): self.recording=self.btn_record.active
            if self.btn_save.handle(ev):   self._save_map()
            if self.btn_load.handle(ev):   self._load_map()
            if self.btn_calib.handle(ev):  self._start_calib()
            if self.btn_clear.handle(ev):  self.occ=OccGrid(); self._map_dirty=True

            # scene interaction
            if ev.type in (pygame.MOUSEBUTTONDOWN, pygame.MOUSEMOTION, pygame.MOUSEBUTTONUP):
                mx,my=ev.pos
                in_scene=0<=mx<SCENE_W and TOOLBAR_H<=my<TOOLBAR_H+SCENE_H
                wx,wy=self.s2w(mx,my) if in_scene else (0,0)

                if in_scene:
                    self._handle_scene(ev,mx,my,wx,wy)

        return True

    def _handle_scene(self,ev,mx,my,wx,wy):
        t=self.tool
        if ev.type==pygame.MOUSEBUTTONDOWN and ev.button==1:
            if self.match_result:
                gx,gy=self.w2s(*self.match_result[:2])
                ar=pygame.Rect(gx-40,gy+18,80,20)
                if ar.collidepoint(mx,my):
                    self.rx,self.ry,self.rtheta=self.match_result[:3]
                    self.match_result=None; self.status="Relocated."; return

            if t==self.TOOL_ADD_CIRCLE:
                self._add_circle(wx,wy,self.sl_obj_r.value)
                self.status=f"Circle added at ({wx:.2f},{wy:.2f})"

            elif t==self.TOOL_ADD_BOX:
                self._add_box(wx,wy,self.sl_obj_w.value,self.sl_obj_h.value)
                self.status=f"Box added at ({wx:.2f},{wy:.2f})"

            elif t==self.TOOL_ADD_WALL:
                self.wall_start=(wx,wy)

            elif t==self.TOOL_SET_GOAL:
                self._set_goal(wx,wy)

            elif t==self.TOOL_RESIZE_ROOM:
                hi=self._room_handle_hit(wx,wy)
                if hi is not None:
                    self.resize_handle=hi
                    self.room_drag_start=(wx,wy)

            elif t in (self.TOOL_MOVE_OBJ, self.TOOL_RESIZE_OBJ):
                for o in reversed(self.objects):
                    if o.hit(wx,wy):
                        self.selected=o.id
                        self.drag_obj=o.id
                        self.drag_off=(wx-o.x,wy-o.y)
                        break

            elif t==self.TOOL_DEL_OBJ:
                # try objects
                deleted=False
                for i,o in enumerate(self.objects):
                    if o.hit(wx,wy):
                        self.objects.pop(i); deleted=True
                        self.selected=None; self._map_dirty=True
                        self.status="Object deleted."; break
                if not deleted:
                    # try custom walls
                    best=None; bd=0.4
                    for i,wall in enumerate(self.custom_walls):
                        d=dist_pt_seg(wx,wy,*wall)
                        if d<bd: bd=d; best=i
                    if best is not None:
                        self.custom_walls.pop(best)
                        self._map_dirty=True; self.status="Wall deleted."

        elif ev.type==pygame.MOUSEBUTTONDOWN and ev.button==3:
            if t==self.TOOL_ADD_WALL and self.wall_start:
                self.wall_start=None; self.wall_preview=None

        elif ev.type==pygame.MOUSEMOTION:
            if t==self.TOOL_ADD_WALL and self.wall_start:
                self.wall_preview=(wx,wy)

            elif t==self.TOOL_MOVE_OBJ and self.drag_obj is not None:
                for o in self.objects:
                    if o.id==self.drag_obj:
                        o.x=wx-self.drag_off[0]; o.y=wy-self.drag_off[1]
                        self._map_dirty=True; break

            elif t==self.TOOL_RESIZE_OBJ and self.drag_obj is not None:
                for o in self.objects:
                    if o.id==self.drag_obj:
                        d=math.hypot(wx-o.x,wy-o.y)
                        if o.kind=="circle": o.r=max(0.1,d)
                        else: o.w=max(0.2,abs(wx-o.x)*2); o.h=max(0.2,abs(wy-o.y)*2)
                        self._map_dirty=True; break

            elif t==self.TOOL_RESIZE_ROOM and self.resize_handle is not None:
                handles=[(1,0,0,0),(0,1,0,0),(-1,0,0,0),(0,-1,0,0)]
                dx_sign,dy_sign,_,__=[(1,0,0,0),(0,1,0,0),(-1,0,0,0),(0,-1,0,0)][self.resize_handle]
                if self.resize_handle==0: self.room_w=max(1.0,min(WORLD_HALF-0.3,abs(wx)))
                elif self.resize_handle==1: self.room_h=max(1.0,min(WORLD_HALF-0.3,abs(wy)))
                elif self.resize_handle==2: self.room_w=max(1.0,min(WORLD_HALF-0.3,abs(wx)))
                elif self.resize_handle==3: self.room_h=max(1.0,min(WORLD_HALF-0.3,abs(wy)))
                self._map_dirty=True

        elif ev.type==pygame.MOUSEBUTTONUP:
            if t==self.TOOL_ADD_WALL and self.wall_start:
                if math.hypot(wx-self.wall_start[0],wy-self.wall_start[1])>0.2:
                    self.custom_walls.append((*self.wall_start,wx,wy))
                    self._map_dirty=True; self.status="Wall added."
                self.wall_start=None; self.wall_preview=None

            self.drag_obj=None; self.resize_handle=None; self.room_drag_start=None

    # ── main loop ──────────────────────────────────────────────────────────────

    def run(self):
        running=True
        while running:
            running=self._handle_events()

            # continuous keyboard movement in NAVIGATE tool
            if self.tool==self.TOOL_NAVIGATE and not self.following:
                keys=pygame.key.get_pressed()
                spd=self.sl_robot_speed.value
                rot=3.0; moved=False
                if keys[pygame.K_UP]    or keys[pygame.K_w]:
                    # Block forward move if inside red zone
                    fwd_d=self._cast(self.rx,self.ry,self.rtheta)
                    if fwd_d is None or fwd_d>self.prox_red:
                        self.rx+=math.cos(math.radians(self.rtheta))*spd
                        self.ry+=math.sin(math.radians(self.rtheta))*spd
                    else:
                        self.status="RED ZONE — blocked forward movement!"
                    moved=True
                if keys[pygame.K_DOWN]  or keys[pygame.K_s]:
                    # Block backward move if rear is in red zone
                    rev_d=self._cast(self.rx,self.ry,(self.rtheta+180)%360)
                    if rev_d is None or rev_d>self.prox_red:
                        self.rx-=math.cos(math.radians(self.rtheta))*spd
                        self.ry-=math.sin(math.radians(self.rtheta))*spd
                    else:
                        self.status="RED ZONE — blocked backward movement!"
                    moved=True
                if keys[pygame.K_LEFT]  or keys[pygame.K_a]:
                    self.rtheta=(self.rtheta+rot)%360; moved=True
                if keys[pygame.K_RIGHT] or keys[pygame.K_d]:
                    self.rtheta=(self.rtheta-rot)%360; moved=True
                if keys[pygame.K_q]:    self.rtheta=(self.rtheta+rot)%360; moved=True
                if keys[pygame.K_e]:    self.rtheta=(self.rtheta-rot)%360; moved=True
                if moved:
                    rw,rh=self.room_w,self.room_h
                    br=self.sl_robot_r.value
                    self.rx=max(-rw+br,min(rw-br,self.rx))
                    self.ry=max(-rh+br,min(rh-br,self.ry))
                    self.following=False

            if self.calib_mode: self._calib_tick()
            if self.following:  self._follow_path()

            now=time.perf_counter()
            if now-self.last_scan_t>=1.0/self.scan_hz:
                self._do_scan(); self.last_scan_t=now

            self.screen.fill(C["bg"])
            self._draw_scene()
            self._draw_panel()
            self._draw_toolbar()
            pygame.display.flip()
            self.clock.tick(60)

        pygame.quit(); sys.exit()

if __name__=="__main__":
    print("LiDAR SLAM Simulator — All controls on screen")
    print("pip install pygame numpy")
    App().run()
