import importlib.util, time, math, sys, rclpy
from geometry_msgs.msg import PoseStamped
spec=importlib.util.spec_from_file_location('t', sys.argv[1]); t=importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
rclpy.init(); n=t.TeleopOmniKinova()
omni=[0.0,0.0,0.0]
def feed():
    m=PoseStamped(); m.header.frame_id='omni'; m.pose.position.x,m.pose.position.y,m.pose.position.z=omni; n.recibir_omni(m)
def run(sec, hab=True, w_raw=None, log=False):
    end=time.time()+sec; nxt=0
    while time.time()<end:
        feed(); rclpy.spin_once(n,timeout_sec=0.005)
        if time.time()>=nxt:
            nxt=time.time()+0.05
            if w_raw: n.enviar_velocidad([0,0,0],w_raw)
            else: n.paso(hab,False,False)
def zz():
    return t.rotar_por_cuaternion([0,0,1],n.ee_quat)[2] if n.ee_quat else None
def mover(d, sec):
    """Pulsar deadman con el stylus en 0 y desplazarlo d (coords Omni)."""
    global omni
    omni=[0.0,0.0,0.0]; run(0.2)
    omni=list(d); run(sec)
run(2,hab=False)
while n.ee_pos is None or n.homing: run(1,hab=False)
print('inicio ee',[round(c,3) for c in n.ee_pos],'zz',round(zz(),3))
mover([0,0.05,0],4); run(0.5,hab=False)          # Omni y+ -> Z visual + -> subir
print('subido ee',[round(c,3) for c in n.ee_pos])
run(3,w_raw=[0.3,0.0,0.0]); run(1,hab=False)
print('inclinado zz',round(zz(),3))
n.orientar=True; mover([0,0,0],12); run(0.5,hab=False)
print('tras O (12 s) zz',round(zz(),3))
run(2,hab=False); n.calibrar_cero_haptico(); print(n.ultimo_estado)
run(1,hab=False); print('residuo tras tarar',[round(c,2) for c in n.residuo_fuerza()])
omni=[0,0,0]; run(0.2)
omni=[0,-0.03,0]; t0=time.time(); hit=None
while time.time()-t0<30:
    run(0.25)
    if n.contacto_bloqueado and hit is None:
        hit=time.time()-t0; print(f'CONTACTO a {hit:.1f}s ee',[round(c,3) for c in n.ee_pos],'residuo',[round(c,1) for c in n.fuerza_filtrada],'v',[round(c,3) for c in n.velocidad_enviada])
    if hit and time.time()-t0>hit+3: break
print('3 s empujando: v',[round(c,3) for c in n.velocidad_enviada],'residuo',[round(c,1) for c in n.fuerza_filtrada],'ee z',round(n.ee_pos[2],3))
omni=[0.03,-0.03,0.0]; run(2)
print('abajo+lateral: v',[round(c,3) for c in n.velocidad_enviada],'bloq',n.contacto_bloqueado)
omni=[0.0,0.05,0.0]; run(3)
print('subir: v',[round(c,3) for c in n.velocidad_enviada],'bloq',n.contacto_bloqueado,'residuo',round(n.contacto_n,1))
n.detener()
