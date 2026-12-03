import importlib.util, time, math, sys, rclpy, pygame
from geometry_msgs.msg import PoseStamped
spec=importlib.util.spec_from_file_location('t', sys.argv[1]); t=importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
rclpy.init(args=['--ros-args','-p','enable_haptics:=true','-p','haptic_max_force:=0.4']); n=t.TeleopP4V2()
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
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped
spy=Node('spy'); rec=[]
spy.create_subscription(WrenchStamped,'/arm/servo_cf',lambda m:rec.append((m.wrench.force.x,m.wrench.force.y,m.wrench.force.z)),50)
_run=run
def run(sec):
    end=time.time()+sec
    while time.time()<end:
        _run(0.05); rclpy.spin_once(spy,timeout_sec=0.0)
run(2)
while n.homing: run(1)
n.orientar=True
def subir_a(z):
    for _ in range(15):
        e=z-n.tele['yema'][2]
        if abs(e)<0.01: break
        mover([0,max(-0.05,min(0.05,e/2+math.copysign(0.005,e))),0],0.8); soltar(0.3)
def prueba(retardo, nombre):
    n.fijar_retardo(retardo); soltar(1.5); subir_a(0.25); soltar(1.5)
    n.tarar(); run(1.5); n.alternar_haptica(); print(nombre,'armada',n.haptica_armada, n.ultimo_estado)
    global omni,hab
    omni=[0,0,0]; hab=True; run(0.2); omni=[0,-0.03,0]
    t0=time.time(); fmax=(0,0,0); hit=None
    while time.time()-t0<20:
        rec.clear(); run(0.25)
        if rec:
            f=max(rec,key=lambda v:t.norma(v))
            if t.norma(f)>t.norma(fmax): fmax=f
        if n.tele['contacto'] and hit is None: hit=time.time()-t0
        if hit and time.time()-t0>hit+2.5: break
    print(nombre,'contacto medido a',None if hit is None else round(hit,1),'s | fuerza max al Omni',[round(c,3) for c in fmax],'| fuente',n.fuente_haptica,'| modo',n.modo_efectivo())
    shot(nombre+'.png')
    soltar(1.0); rec.clear(); run(0.3); print(nombre,'tras soltar deadman: fuerza',[round(c,3) for c in (rec[-1] if rec else (9,9,9))])
    n.haptica_armada=False
prueba(0,'v2_haptica_sensor_0ms')
prueba(300,'v2_haptica_modelo_300ms')
n.detener()
