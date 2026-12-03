import importlib.util, time, sys, rclpy
from geometry_msgs.msg import PoseStamped
spec=importlib.util.spec_from_file_location('t', sys.argv[1]); t=importlib.util.module_from_spec(spec); spec.loader.exec_module(t)
rclpy.init(); n=t.TeleopOmniKinova()
omni=[0.0,0.0,0.0]; hab=False
def run(sec):
    end=time.time()+sec; nxt=0
    while time.time()<end:
        m=PoseStamped(); m.header.frame_id='omni'; m.pose.position.x,m.pose.position.y,m.pose.position.z=omni; n.recibir_omni(m)
        rclpy.spin_once(n,timeout_sec=0.005)
        if time.time()>=nxt: nxt=time.time()+0.05; n.paso(hab,False,False)
def zz(): return round(t.rotar_por_cuaternion([0,0,1],n.ee_quat)[2],3)
run(1.0)
while n.ee_pos is None: run(0.5)
print('inicio ee',[round(c,3) for c in n.ee_pos],'zz',zz(),'homing',n.homing)
t0=time.time()
while n.homing and time.time()-t0<130:
    run(5); print(f'{time.time()-t0:5.0f}s', n.ultimo_estado, 'zz',zz())
print('fin: ee',[round(c,3) for c in n.ee_pos],'zz',zz(),'orientar',n.orientar,'|',n.ultimo_estado)
# teleop: bajar 10 cm y desplazar en y; la orientación debe mantenerse
hab=True; omni=[0,0,0]; run(0.2); omni=[0,-0.03,0.03]; run(4); hab=False; omni=[0,0,0]; run(1)
print('tras teleop: ee',[round(c,3) for c in n.ee_pos],'zz',zz())
n.detener()
