import argparse,json,math,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import String,Bool
from sensor_msgs.msg import Imu,LaserScan
from yunle_msgs.msg import Ecu,VehicleStatus
from nav_msgs.msg import Odometry
p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--duration',type=float,default=4);a=p.parse_args()
rclpy.init();n=Node('steering_diagnostic_precheck');data={};counts={};last={};rows=[]
def cb(t,m):
 data[t]=m;counts[t]=counts.get(t,0)+1;last[t]=time.monotonic()
 if t in ('/vehicle_status','/ecu','/docking_feedback_odometry/state'):rows.append({'topic':t,'message':message_to_ordereddict(m)})
spec=[('/standalone_docking/state',String),('/charging_dock/state',String),('/docking_feedback_odometry/state',String),('/sensors_ready',Bool),('/vehicle_status',VehicleStatus),('/ecu',Ecu),('/imu',Imu),('/laser/scan_back',LaserScan),('/charging_dock/local_odom',Odometry)]
s=[n.create_subscription(k,t,lambda m,t=t:cb(t,m),qos_profile_sensor_data if k in (Imu,LaserScan) else 20) for t,k in spec]
end=time.monotonic()+a.duration
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
o={'counts':counts,'receive_ages':{t:time.monotonic()-v for t,v in last.items()},'ecu_publishers':n.count_publishers('/ecu'),'last':{t:message_to_ordereddict(m) for t,m in data.items()},'source_ages':{t:n.get_clock().now().nanoseconds/1e9-m.header.stamp.sec-m.header.stamp.nanosec/1e9 for t,m in data.items() if hasattr(m,'header')},'samples':rows}
Path(a.output).write_text(json.dumps(o,indent=2))
print(json.dumps({k:v for k,v in o.items() if k not in ('samples','last')}))
for t,m in data.items():
 if isinstance(m,(String,Bool)):print(t,m.data)
 elif isinstance(m,(VehicleStatus,Ecu)):print(t,str(m))
n.destroy_node();rclpy.shutdown()
