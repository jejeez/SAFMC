"""Fake FAST-LIO: publishes /Odometry + /cloud_registered like the real node."""
import numpy as np, rospy, math
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField

def make_cloud(pts, stamp):
    n=len(pts); raw=np.zeros((n,48),dtype=np.uint8)
    raw[:,0:12]=pts.astype(np.float32).copy().view(np.uint8).reshape(n,12)
    m=PointCloud2(); m.header.stamp=stamp; m.header.frame_id='map'
    m.height=1; m.width=n
    m.fields=[PointField('x',0,PointField.FLOAT32,1),PointField('y',4,PointField.FLOAT32,1),
              PointField('z',8,PointField.FLOAT32,1),PointField('intensity',32,PointField.FLOAT32,1)]
    m.is_bigendian=False; m.point_step=48; m.row_step=48*n; m.is_dense=True
    m.data=raw.tobytes(); return m

rospy.init_node('fake_lio')
po=rospy.Publisher('/Odometry',Odometry,queue_size=10)
pc=rospy.Publisher('/cloud_registered',PointCloud2,queue_size=10)
rng=np.random.default_rng(0); r=rospy.Rate(10); i=0
while not rospy.is_shutdown():
    t=rospy.Time.now(); a=i*0.05
    o=Odometry(); o.header.stamp=t; o.header.frame_id='map'
    o.pose.pose.position.x=3*math.cos(a); o.pose.pose.position.y=3*math.sin(a); o.pose.pose.position.z=1.0
    o.pose.pose.orientation.w=1.0; po.publish(o)
    # a scan of the "room" walls visible from the current pose
    p=np.empty((20000,3),np.float32)
    p[:,0]=rng.uniform(-5,5,20000); p[:,1]=rng.uniform(-5,5,20000); p[:,2]=rng.uniform(0,3,20000)
    pc.publish(make_cloud(p,t)); i+=1; r.sleep()
