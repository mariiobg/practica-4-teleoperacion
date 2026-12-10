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
import csv
filas=[]
def empujar(y, sec, etiqueta):
    global omni
    omni=[0,y,0]; t0=time.time()
    while time.time()-t0<sec:
        run(0.1)
        F=math.sqrt(sum(c*c for c in n.fuerza_filtrada))
        filas.append((etiqueta,round(time.time()-t0,2),round(F,2),round(n.ctrl_fuerza.f_deseada,2),round(n.ee_pos[2],4)))
    ult=[f[2] for f in filas if f[0]==etiqueta][-30:]
    print(f'{etiqueta}: F deseada {n.ctrl_fuerza.f_deseada:.1f} N, F media ultimos 3 s {sum(ult)/len(ult):.1f} N, min {min(ult):.1f} max {max(ult):.1f}')
empujar(-0.03, 8, 'baja (hasta tocar)')
empujar(-0.02, 10, 'empuje suave')
empujar(-0.05, 10, 'empuje fuerte')
empujar(0.0, 6, 'quieto')
empujar(0.05, 4, 'subir')
print('tras subir F', round(n.contacto_n,1), 'activo', n.ctrl_fuerza.activo)
with open('pruebas_sim/resultados/fuerza_v1.csv','w') as f:
    w=csv.writer(f); w.writerow(['fase','t','F_N','F_deseada_N','z']); w.writerows(filas)
n.detener()
