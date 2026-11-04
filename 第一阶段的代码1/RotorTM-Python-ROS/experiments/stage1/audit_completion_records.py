"""Cross-check the CSV against independent recorded ROS ground-truth messages."""
import sys,json,csv,hashlib
from pathlib import Path
import numpy as np,rosbag
folder=Path(sys.argv[1]);results=[]
for p in sorted(folder.iterdir()):
 if not p.is_dir() or not (p/'配置与运行状态.json').exists():continue
 bags=[b for b in p.glob('原始消息/**/*.bag') if not b.name.endswith('.orig.bag')]
 originals=[b for b in bags if b.name=='原始消息.bag']
 if originals:bags=originals
 if len(bags)!=1:results.append({'工况':p.name,'核查':'不满足恰好一个完整ROS包','完整包数':len(bags)});continue
 rows=list(csv.DictReader((p/'中文原始采样.csv').open(encoding='utf-8-sig')))
 lookup={float(x['消息时间_秒']):x for x in rows};matched=0;maxdiff=0.;counts={};truth_count=0
 with rosbag.Bag(str(bags[0])) as bag:
  topics=bag.get_type_and_topic_info().topics;counts={name:entry.message_count for name,entry in topics.items()}
  for _,m,_ in bag.read_messages(topics=['/payload/odom_ground_truth']):
   truth_count+=1;t=m.header.stamp.to_sec()
   if t not in lookup:continue
   row=lookup[t];p0=m.pose.pose.position;v=m.twist.twist.linear;q=m.pose.pose.orientation
   raw=np.array([p0.x,p0.y,p0.z,v.x,v.y,v.z,q.w,q.x,q.y,q.z])
   val=np.array([float(row['载荷真值'+k]) for k in ['X_米','Y_米','Z_米','VX_米每秒','VY_米每秒','VZ_米每秒','四元数W','四元数X','四元数Y','四元数Z']])
   matched+=1;maxdiff=max(maxdiff,float(np.max(np.abs(raw-val))))
 required=['/payload/odom_ground_truth','/payload/odom','/dragonfly1/odom_ground_truth','/dragonfly2/odom_ground_truth','/dragonfly3/odom_ground_truth','/system/true_cable_forces','/system/applied_thrust','/payload/ext_wrench']
 results.append({'工况':p.name,'CSV行数':len(rows),'包内载荷真值消息数':truth_count,'逐时间戳匹配行数':matched,'匹配行状态最大绝对差':maxdiff,'必需话题齐全':all(x in counts for x in required),'消息计数':counts,'核查通过':matched>max(10,len(rows)*.9) and maxdiff<1e-12 and all(x in counts for x in required),'CSV_SHA256':hashlib.sha256((p/'中文原始采样.csv').read_bytes()).hexdigest(),'ROS包_SHA256':hashlib.sha256(bags[0].read_bytes()).hexdigest()})
(folder/'原始包与采样表独立核对.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
print('audited',len(results),'passed',sum(x.get('核查通过',False) for x in results))
