import time, rclpy, math, sys
from rclpy.node import Node
from geometry_msgs.msg import Wrench, Twist
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
rclpy.init(); n=Node('probe'); b=Buffer(); TransformListener(b,n)
d={}
n.create_subscription(Wrench,'/wrist_ft',lambda m:d.__setitem__('f',(round(m.force.x,2),round(m.force.y,2),round(m.force.z,2))),10)
n.create_subscription(JointState,'/joint_states',lambda m:d.__setitem__('js',dict(zip(m.name,[round(p,3) for p in m.position]))),10)
end=time.time()+3
while time.time()<end: rclpy.spin_once(n,timeout_sec=0.05)
for fr in ('end_effector_link','bracelet_link','left_inner_finger_pad'):
    try:
        t=b.lookup_transform('base_link',fr,rclpy.time.Time()); p=t.transform.translation; q=t.transform.rotation
        x,y,z,w=q.x,q.y,q.z,q.w
        zax=(2*(x*z+y*w),2*(y*z-x*w),1-2*(x*x+y*y))
        print(fr,'pos',round(p.x,3),round(p.y,3),round(p.z,3),'eje z',[round(c,2) for c in zax])
    except Exception as e: print(fr,'ERR',e)
print('ft',d.get('f')); print('js',d.get('js'))
