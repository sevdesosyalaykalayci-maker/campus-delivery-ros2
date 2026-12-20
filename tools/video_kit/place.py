# Move the 4 windows into a 2x2 grid inside the GNOME work area, without title bars.
import sys, time
from Xlib import display, X, protocol
d=display.Display(); r=d.screen().root
A=lambda n: d.intern_atom(n)
wa=r.get_full_property(A('_NET_WORKAREA'),X.AnyPropertyType).value[:4]
x0,y0,W,H=[int(v) for v in wa]; w,h=W//2,H//2
print('workarea',x0,y0,W,H)
def name(win):
    for p in ('_NET_WM_NAME','WM_NAME'):
        v=win.get_full_property(A(p),X.AnyPropertyType)
        if v: return v.value.decode('utf-8','ignore') if isinstance(v.value,bytes) else str(v.value)
    return ''
def pid(win):
    v=win.get_full_property(A('_NET_WM_PID'),X.AnyPropertyType); return v.value[0] if v else None
wins=[d.create_resource_object('window',i) for i in r.get_full_property(A('_NET_CLIENT_LIST'),X.AnyPropertyType).value]
rviz=[x for x in wins if 'RViz' in name(x) or name(x).startswith('map_view')]
gz=sorted([x for x in wins if name(x)=='Gazebo Sim'],key=pid)
print('rviz',[name(x) for x in rviz],'gz',len(gz))
g=gz[-3:]; order=rviz[-1:]+[g[0],g[2],g[1]]   # started overview, agile, heavy: TR overview, BL heavy, BR agile
slots=[(x0,y0),(x0+w,y0),(x0,y0+h),(x0+w,y0+h)]
for win,(x,y) in zip(order,slots):
    # no decorations
    win.change_property(A('_MOTIF_WM_HINTS'),A('_MOTIF_WM_HINTS'),32,[2,0,0,0,0])
    st=A('_NET_WM_STATE')
    for s in ('_NET_WM_STATE_MAXIMIZED_VERT','_NET_WM_STATE_MAXIMIZED_HORZ'):
        ev=protocol.event.ClientMessage(window=win,client_type=st,data=(32,[0,A(s),0,1,0]))
        r.send_event(ev,event_mask=X.SubstructureRedirectMask|X.SubstructureNotifyMask)
    d.flush(); time.sleep(0.2)
    win.configure(x=x,y=y,width=w,height=h); win.map()
    ev=protocol.event.ClientMessage(window=win,client_type=A('_NET_ACTIVE_WINDOW'),data=(32,[2,X.CurrentTime,0,0,0]))
    r.send_event(ev,event_mask=X.SubstructureRedirectMask|X.SubstructureNotifyMask)
    d.flush(); time.sleep(0.3)
    win.configure(x=x,y=y,width=w,height=h); d.flush()
print('placed',len(order), 'grab', f'{W}x{H}+{x0},{y0}')
