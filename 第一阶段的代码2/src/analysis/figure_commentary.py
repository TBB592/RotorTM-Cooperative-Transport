"""Evidence-based per-figure commentary; no automatic causal claims."""
from pathlib import Path
import json
import numpy as np

def write_commentary(folder,c,config,manifest):
    folder=Path(folder);t=c['任务时间_秒']
    p=np.column_stack([c['载荷实际'+a+'_米'] for a in 'XYZ']);r=np.column_stack([c['载荷参考'+a+'_米'] for a in 'XYZ']);e=p-r;d=np.linalg.norm(e,axis=1)
    maxindex=int(np.argmax(d));rmse=float(np.sqrt(np.mean(d*d)));records=[]
    for name in manifest['图片']:
        description='';evidence='';boundary=''
        if '位置误差' in name:
            description='看载荷在X、Y、Z三个方向偏离参考多少，三维范数表示总距离。XYZ同尺度，单位毫米。'
            evidence='全程采样RMSE %.4f mm；最大 %.4f mm，发生在 %.2f s；该时刻实际XYZ为(%.4f, %.4f, %.4f) m。各轴绝对峰值X/Y/Z为 %.4f / %.4f / %.4f mm。'%(1000*rmse,1000*d[maxindex],t[maxindex],*p[maxindex],*[1000*float(np.max(abs(e[:,i]))) for i in range(3)])
            boundary='峰值位置与误差是数据事实；不能仅凭峰值确定某个控制增益或扰动是唯一原因。末点误差与全程RMSE不同。'
        elif '稳定与速度' in name:
            description='上图看载荷倾角及可确认参考的完整姿态误差，下图看实际和参考速度。'
            v=np.column_stack([c['载荷实际速度'+a+'_米每秒'] for a in 'XYZ']);speed=np.linalg.norm(v,axis=1);k=int(np.argmax(speed))
            evidence='载荷倾角峰值 %.5f°；实际速度峰值 %.5f m/s，发生在 %.2f s；最后采样速度 %.7f m/s。'%(np.max(c['载荷倾角_度']),speed[k],t[k],speed[-1])
            boundary='倾角小不能排除偏航或平移摆动；速度短时峰值不等于持续巡航能力。图不替代最后3秒验收。'
        elif '单机' in name:
            i=int(name.split('_')[0].replace('单机',''));s=manifest['单机数据摘要'][str(i)]
            description='只展示%d号机。六个子图依次为位置、速度、姿态、总推力、角速度和力矩；线型与颜色区分本机三轴。'%i
            evidence='速度峰值 %.5f m/s（%.2f s）；滚转/俯仰绝对峰值 %.5f° / %.5f°；偏航绝对峰值 %.8f°。总推力范围 %.5f～%.5f N，峰值时刻 %.2f s；角速度模峰值 %.5f°/s；力矩模峰值 %.5f mN·m。'%(s['速度峰值_米每秒'],s['速度峰值时刻_秒'],s['滚转绝对峰值_度'],s['俯仰绝对峰值_度'],s['偏航绝对峰值_度'],s['总推力最小_牛'],s['总推力最大_牛'],s['总推力峰值时刻_秒'],s['角速度模峰值_度每秒'],s['力矩模峰值_毫牛米'])
            if s['总推力上限_牛'] is not None:evidence+='当次总推力上限 %.3f N，最小名义余量 %.2f%%。'%(s['总推力上限_牛'],100*s['最小名义推力余量比例'])
            boundary='位置曲线不是位置跟踪误差。飞机倾斜是建立水平力的正常机制，不可单凭非零倾角称失稳。总推力和力矩为模型输入指令，不是实测绳拉力；当前没有完整逐电机及力矩饱和模型。'
        elif name.startswith(('廊道','山地')):
            description='三维图显示研究地形/障碍与箱体实际/参考路线；扰动图显示已施加外力/力矩；张开角图对照实际、期望及方向误差。非零张开角不是失稳。'
            evidence='记录时间 %.2f至%.2f秒；实际高度范围 %.4f至%.4f m；终点位置误差 %.4f m。'%(t[0],t[-1],p[:,2].min(),p[:,2].max(),d[-1])
            boundary='空间扰动为实验设计值而非实测风场；曲线避开障碍不等于全部几何安全，需结合廊道扰动与几何检查.csv及终点验收。'
        elif '绳向' in name:
            description='每根绳的端点连线角和每对无人机中心距离分开，角度用度，距离用厘米。'
            ids=sorted(int(i) for i in manifest.get('单机数据摘要',{}))
            distances=[]
            for n,i in enumerate(ids):
                for j in ids[n+1:]:
                    pi=np.column_stack([c['无人机%d位置%s_米'%(i,a)] for a in 'XYZ']);pj=np.column_stack([c['无人机%d位置%s_米'%(j,a)] for a in 'XYZ']);distances.append('%d-%d号最小 %.4f cm'%(i,j,100*np.linalg.norm(pi-pj,axis=1).min()))
            evidence='；'.join(distances)+'。几何绳长残差最大 %.3e m。'%manifest.get('最大几何绳长残差_米',float('nan'))
            boundary='中心距离不是旋翼间隙，未验证完整碰撞；微小长度残差是数值约束一致性，不是材料弹性。松绳时端点连线不代表真实弯曲绳形。'
        else:
            description='整体轨迹看路线、方向、飞机与货物的相对位置；三维图补充竖向分离，单机图提供具体运动数据。'
            evidence='记录从 %.2f s到 %.2f s，共%d个采样；载荷最后位置误差 %.6f mm。载荷实际X范围[%.4f, %.4f] m，Y范围[%.4f, %.4f] m。'%(t[0],t[-1],len(t),1000*d[-1],p[:,0].min(),p[:,0].max(),p[:,1].min(),p[:,1].max())
            boundary='参考和实际近似重合时，误差图比路线图更敏感。两圈路径可能重叠，圈数需查任务记录；三维投影不是碰撞证明。'
        records.append({'图片':name,'看什么':description,'本次数据':evidence,'如何解释与边界':boundary})
    result_path=folder/'结果摘要.json';result=json.loads(result_path.read_text(encoding='utf-8')) if result_path.exists() else {}
    note='本次有异常或中途停止，以下只分析已记录片段，不能当作完整成功运输。' if result.get('异常') else '以下是记录窗口内的描述，是否完成及终点是否稳定，以结果摘要和运输验收为准。'
    lines=['# 本次图片逐图分析','',note,'','分析直接来自原始CSV和当次参数；不根据图形好看与否宣布成功，不推测唯一因果。']
    for row in records:
        lines+=['','## '+row['图片'],'',row['看什么'],'',row['本次数据'],'',row['如何解释与边界']]
    (folder/'逐图分析.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    (folder/'逐图分析.json').write_text(json.dumps({'图片分析':records,'原始CSV_SHA256':manifest['原始CSV_SHA256']},ensure_ascii=False,indent=2),encoding='utf-8')
    return records
