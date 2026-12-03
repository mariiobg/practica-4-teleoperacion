import importlib.util, time, math, sys, rclpy, pygame
from geometry_msgs.msg import PoseStamped
spec=importlib.util.spec_from_file_location('t', sys.argv[1]); t=importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
rclpy.init(); n=t.TeleopP4V2()
pygame.init(); pant=pygame.display.set_mode((1280,800))
fu=(pygame.font.SysFont('dejavusans',20,bold=True),pygame.font.SysFont('dejavusans',17),pygame.font.SysFont('dejavusans',14))
vistas=[t.Vista((585,92,680,340),(0,1),(-0.25,0.95),(-0.6,0.6),'VISTA SUPERIOR (X arriba, Y a la izquierda)'),
        t.Vista((585,440,680,352),(0,2),(-0.35,1.0),(-0.02,0.95),'VISTA LATERAL (X derecha, Z arriba)')]
omni=[0.0,0.0,0.0]; hab=False
def run(sec):
    end=time.time()+sec; nxt=0
    while time.time()<end:
        m=PoseStamped(); m.header.frame_id='omni'; m.pose.position.x,m.pose.position.y,m.pose.position.z=omni; n.recibir_omni(m)
        rclpy.spin_once(n,timeout_sec=0.005)
        if time.time()>=nxt: nxt=time.time()+0.05; n.paso(hab,False,False)
def mover(d,sec):
    global omni,hab
    omni=[0,0,0]; hab=True; run(0.2); omni=list(d); run(sec)
def soltar(sec=0.8):
    global hab,omni
    hab=False; omni=[0,0,0]; run(sec)
def shot(name): t.dibujar(pant,n,fu,vistas); pygame.image.save(pant,__import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)),'capturas',name))
def r(v): return [round(c,3) for c in v] if v else v
run(2)
while n.homing: run(1)
print('tele ee',r(n.tele['ee']),'yema',r(n.tele['yema']))
n.orientar=True
# ir sobre la esfera (0.54,-0.16): visual x = -omni x ; visual y = omni z ; visual z = omni y
mover([0,0.04,0],2); soltar()
for _ in range(20):
    ee=n.tele['yema']; err=[0.54-ee[0],-0.16-ee[1],0.30-ee[2]]
    if t.norma(err)<0.02: break
    s=[max(-0.05,min(0.05,e/2.0+math.copysign(0.005,e))) for e in err]
    mover([-s[0],s[2],s[1]],0.8); soltar(0.3)
print('sobre esfera: yema',r(n.tele['yema']),'zz',round(t.rotar_por_cuaternion([0,0,1],n.tele['quat'])[2],3))
soltar(1.5); n.tarar(); run(1.0); print('tarado',n.tele['tarado'],'res',r(n.tele['f_res']))
shot('v2_retardo0.png')
# --- retardo 300 ms por sentido
n.fijar_retardo(300); soltar(1.5)
print('RTT',n.rtt,'v_max_ef',round(n.v_max_efectiva,4))
errs=[]; omni=[0,0,0]; hab=True; run(0.2); omni=[0.0,-0.03,0.0]
t0=time.time(); hit=None
while time.time()-t0<25:
    run(0.25)
    tl=n.tele
    if n.yema_pred and tl['yema']:
        errs.append((round(time.time()-t0,1), round(n.dist_objeto[0],3), round(tl['yema'][2],3), round(n.yema_pred[2],3)))
    if tl['contacto'] and hit is None:
        hit=time.time()-t0; print(f'contacto medido a {hit:.1f}s; f_res',r(tl['f_res']),'dist modelo pred',round(n.dist_objeto[0],3),n.dist_objeto[2])
        shot('v2_retardo300_contacto.png')
    if hit and time.time()-t0>hit+3: break
print('muestras (t, dist_pred, yema_z_retard, yema_z_pred):',errs[::4])
print('tras 3 s empujando: bloqueo',n.tele['bloqueo'],'f_res',r(n.tele['f_res']),'v_real',r(n.tele['v_real']))
soltar(); n.detener()
