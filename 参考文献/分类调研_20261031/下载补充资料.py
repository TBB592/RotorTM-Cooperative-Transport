from pathlib import Path
import urllib.request, concurrent.futures, json, hashlib
import fitz

ROOT=Path(__file__).resolve().parent
ITEMS=[
 ('08_高水平期刊与综述','TRO_2022_空中机器人操作器综述.pdf','https://hal.laas.fr/hal-03255846/document','IEEE Transactions on Robotics 38(1), 626–645, 2022','全领域综述；区分吊索连接和刚性连接，辅助选择构型；下载地址由作者主页提供'),
 ('08_高水平期刊与综述','TRO_2025_人机多无人机协同运输_2210.05894.pdf','https://arxiv.org/pdf/2210.05894','IEEE Transactions on Robotics，DOI 10.1109/TRO.2024.3502508；下载公开作者版','外力估计、导纳控制与受力分配；人机协作扩展参考，不作为课题必选功能'),
 ('08_高水平期刊与综述','IJRR_2011_多机协同运输规划控制.pdf','https://citeseerx.ist.psu.edu/document?doi=1eb5160deb2102af4f59c7884c168d4275fb63f3&repid=rep1&type=pdf','The International Journal of Robotics Research 30(3), 324–334, 2011；公开存档版本','三机实验；平衡唯一性、构型约束、稳定性与规划；出版社下载403后尝试学术存档'),
 ('09_四机与不同连接方式','四机弹性绳_几何控制_2111.00777v1.pdf','https://arxiv.org/pdf/2111.00777v1','公开预印本；未核实期刊发表','四机、刚体载荷、轴向弹性绳；理论与仿真，不当作四机实机证据'),
 ('09_四机与不同连接方式','RAL_三四机布局控制协同设计_2310.07649v4.pdf','https://arxiv.org/pdf/2310.07649v4','IEEE RA-L，相关 DOI 10.1109/LRA.2025.3547307；下载作者公开版本v4','三机与四机实机；刚性连接而非吊绳，作为连接方式对照'),
 ('09_四机与不同连接方式','非均匀载荷弹性柔性绳_2305.09175.pdf','https://arxiv.org/pdf/2305.09175','公开预印本；未核实期刊发表','任意机数模型候选；有质量弹簧阻尼离散绳，需进一步读全文核实适用条件'),
 ('10_经典顶会补充','RSS_2009_多机协同操作运输.pdf','https://www.roboticsproceedings.org/rss05/p1.pdf','Robotics: Science and Systems 2009，会议论文','任意机数平衡，三机分析实验；正拉力与稳定构型'),
 ('11_厂商官方技术文档','DJI_FC30_绞盘用户指南.pdf','https://dl.djicdn.com/downloads/DJI_FlyCart_30/20240110/DJI_FlyCart_30_Winch_System_User_Guide.pdf','DJI 官方用户指南 v1.0','吊装、绞盘、称重与作业流程；不是协同控制算法公开'),
 ('11_厂商官方技术文档','DJI_FC100_旗舰绞盘产品信息.pdf','https://dl.djicdn.com/downloads/DJI_FlyCart_100/20250910/DJI_FlyCart_100_Flagship_Winch_System_Product_Info.pdf','DJI 官方产品信息','实际绞盘配置、使用与参数'),
 ('11_厂商官方技术文档','DJI_FC100_维护手册.pdf','https://dl.djicdn.com/downloads/DJI_FlyCart_100/20251226/DJI_FlyCart_100_Maintenance_Manual_v1.0_en.pdf','DJI 官方维护手册','机体、吊索等维护检查，工程约束参考'),
 ('11_厂商官方技术文档','DJI_FC100_双电池吊运系统产品信息.pdf','https://dl.djicdn.com/downloads/DJI_FlyCart_100/20250910/DJI_Dual-Battery_Lifting_System_Product_Info.pdf','DJI 官方产品信息','实际吊装配置与使用要求'),
 ('11_厂商官方技术文档','DJI_FC100_官方规格.html','https://www.dji.com/flycart-100/specs','DJI 官方网页快照，2026-10-31','能力与试验条件；不能直接作为协同运输全套动力学参数'),
 ('11_厂商官方技术文档','DJI_PSDK_飞行控制.html','https://developer.dji.com/doc/payload-sdk-tutorial/en/function-set/basic-function/flight-control.html','DJI Payload SDK 官方网页','核实外部控制接口；不同平台支持情况需核查，不意味着FC100开放低层飞控'),
 ('11_厂商官方技术文档','DJI_FC100_官方文档下载目录.html','https://www.dji.com/downloads/products/flycart-100','DJI 官方网页快照','其他版本、维护与吊运资料入口'),
]

def one(item):
 cat,name,url,venue,use=item
 p=ROOT/cat/name;p.parent.mkdir(parents=True,exist_ok=True)
 r={'文件':str(p.relative_to(ROOT)),'来源':url,'发表或文档类型':venue,'与课题关系':use}
 try:
  if p.exists():raw=p.read_bytes()
  else:
   req=urllib.request.Request(url,headers={'User-Agent':'Mozilla/5.0'})
   with urllib.request.urlopen(req,timeout=45) as resp:raw=resp.read()
  if name.endswith('.pdf'):
   if not raw.startswith(b'%PDF'):raise ValueError('返回不是PDF，未保存为论文')
   doc=fitz.open(stream=raw,filetype='pdf')
   r['页数']=len(doc);r['首页核对文字']=doc[0].get_text()[:700];doc.close()
  else:
   if b'<html' not in raw[:10000].lower() and b'<!doctype' not in raw[:10000].lower():raise ValueError('返回不是HTML文档')
  p.write_bytes(raw)
  r.update(状态='已下载并核对文件格式',字节数=len(raw),SHA256=hashlib.sha256(raw).hexdigest())
 except Exception as e:r.update(状态='未下载',原因=str(e))
 print(name,r['状态'],r.get('原因',''),flush=True)
 return r

if __name__=='__main__':
 with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:results=list(pool.map(one,ITEMS))
 (ROOT/'本次补充下载记录.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
 lines=['# 本次补充资料索引','更新：2026-10-31。三机、四机均待选；不预设最终构型。','期刊论文、会议、预印本和厂商资料分开标注；下载公开作者版不等于出版社排版版。','']
 for r in results:
  lines.extend(['## '+Path(r['文件']).name,'- 类型：'+r['发表或文档类型'],'- 用途：'+r['与课题关系'],'- 状态：'+r['状态'],'- 来源：'+r['来源'],'- 本地：['+Path(r['文件']).name+']('+r['文件']+')' if r['状态'].startswith('已') else '- 原因：'+r['原因'],''])
 (ROOT/'本次补充资料索引.md').write_text('\n'.join(lines),encoding='utf-8')
