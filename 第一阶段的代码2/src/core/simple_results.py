"""Publish readable experiment copies without changing raw paths or dynamics."""
from pathlib import Path
import json,hashlib,os,re,shutil,time
from contextlib import contextmanager

PRIMARY={'挂点测力反馈.csv','受力反馈修正.csv','中文采样数据.csv','无人机1_完整状态与控制数据.csv','无人机2_完整状态与控制数据.csv',
         '无人机3_完整状态与控制数据.csv','三架无人机数据摘要.csv','无人机间距数据.csv','绳索几何状态.csv'}
MARKER='.简洁目录启用.json'

def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda:f.read(4*1024*1024),b''):h.update(chunk)
    return h.hexdigest()

def hidden(path):
    if os.name=='nt':
        import ctypes
        api=ctypes.windll.kernel32
        attrs=api.GetFileAttributesW(str(Path(path).resolve()))
        if attrs!=-1:api.SetFileAttributesW(str(Path(path).resolve()),attrs|2)
    else:
        # WSL writes replace the mapping file too; retain its Windows visibility.
        match=re.match(r'^/mnt/([a-z])/(.*)$',str(Path(path).resolve()))
        attrib=Path('/mnt/c/Windows/System32/attrib.exe')
        if match and attrib.is_file():
            import subprocess
            windows=match.group(1).upper()+':\\'+match.group(2).replace('/','\\')
            subprocess.run([str(attrib),'+H',windows],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=5)

def read_json(path):
    if not path.exists():return {}
    return json.loads(path.read_text(encoding='utf-8-sig'))

def atomic_json(path,obj):
    tmp=path.with_name(path.name+'.tmp')
    tmp.write_text(json.dumps(obj,ensure_ascii=False,indent=2),encoding='utf-8');os.replace(str(tmp),str(path))

@contextmanager
def locked(root):
    path=root/'.简洁目录.lock';deadline=time.monotonic()+10
    while True:
        try:fd=os.open(str(path),os.O_CREAT|os.O_EXCL|os.O_WRONLY);break
        except FileExistsError:
            if time.monotonic()>deadline:raise RuntimeError('简洁目录被其他导出占用，请稍后重试：'+str(path))
            time.sleep(.05)
    os.close(fd)
    try:yield
    finally:path.unlink()

def find_root(folder):
    for p in folder.parents:
        if (p/MARKER).is_file():return p
    return None

def status(result,acceptance):
    if result.get('异常'):return '失败或中途停止：'+str(result['异常'])
    if result.get('完成') is False:return '未完成（按原记录）'
    if acceptance.get('终点条件通过') is True:return '终点条件通过（不等于完整安全认证）'
    if acceptance.get('终点条件通过') is False:return '终点条件未通过'
    if not result:return '状态未记录，不能判定成功'
    return '已有运行记录，未记录终点验收结论'

def classify(folder,config,result):
    task=config.get('任务',{})
    kind=str(task.get('类型','')) if isinstance(task,dict) else str(task)
    if '山地' in kind:trajectory='山地圆柱运输实验'
    elif '廊道' in kind:trajectory='三维廊道运输实验'
    elif '八字' in kind:trajectory='八字运输实验'
    elif '圆' in kind or folder.parent.name=='圆周运输':trajectory='圆周运输实验'
    elif any(w in kind for w in ['A*','地图','路径','直线']):trajectory='路径运输实验'
    elif any(w in folder.parent.name for w in ['绳事件','静平衡']):trajectory='模型专项验证'
    else:trajectory='待确认轨迹'
    selection=config.get('控制实验设置',{})
    condition=config.get('非理想条件',selection.get('非理想条件',result.get('条件')))
    label={'ideal':'理想条件','mass_bias':'未知增重15%','local_imu_delay':'噪声与时延_本地姿态反馈','sensor_delay':'噪声与时延_全反馈'}.get(condition,'条件未记录' if condition is None else str(condition))
    if '山地' in kind:label='空间扰动_'+{'ideal':'理想反馈','mass_bias':'未知增重15%','local_imu_delay':'噪声与时延_本地姿态反馈','sensor_delay':'噪声与时延_全反馈'}.get(condition,str(condition))
    elif '廊道' in kind:label='廊道等效外力与力矩_反馈'+('理想' if condition=='ideal' else str(condition))
    label=re.sub(r'[\\/:*?"<>|]','_',label)
    return trajectory,label

def publish_run(folder,data_root=None):
    folder=Path(folder).resolve();root=Path(data_root).resolve() if data_root is not None else find_root(folder)
    if root is None:return None
    key=folder.relative_to(root).as_posix()
    if not folder.is_dir() or key.startswith('第'):
        raise ValueError('只能从后台原始实验目录发布')
    root.mkdir(parents=True,exist_ok=True)
    with locked(root):
        mapping_path=root/'.实验目录映射.json';mapping=read_json(mapping_path)
        if not mapping:mapping={'版本':1,'实验':{}}
        records=mapping['实验']
        config=read_json(folder/'初始参数与来源.json');result=read_json(folder/'结果摘要.json')
        trajectory,condition_group=classify(folder,config,result)
        bucket=trajectory+'/'+condition_group
        if key not in records:
            records[key]={'展示编号':max([r['展示编号'] for r in records.values()]+[0])+1,'原始目录':key}
        record=records[key]
        if record.get('分组')!=bucket:
            n=max([r.get('运行编号',0) for k,r in records.items() if k!=key and r.get('分组')==bucket]+[0])+1
            match=re.search(r'(\d{4}年\d{2}月\d{2}日_\d{2}时\d{2}分\d{2}秒)',folder.name)
            stamp=match.group(1) if match else '历史日期未标注'
            name=bucket+'/第%04d次_%s'%(n,stamp)
            target=root/name
            if target.exists():raise RuntimeError('目标目录已存在：'+name)
            old=root/record['展示目录'] if record.get('展示目录') else None
            if old is not None and old.exists():
                if root not in old.resolve().parents or root not in target.resolve().parents:raise ValueError('路径越界')
                target.parent.mkdir(parents=True,exist_ok=True);shutil.move(str(old),str(target))
            record.update(展示目录=name,分组=bucket,运行编号=n,轨迹实验=trajectory)
            atomic_json(mapping_path,mapping);hidden(mapping_path)
        out=root/record['展示目录']
        for name in ['数据表格','图片','详细记录']:(out/name).mkdir(parents=True,exist_ok=True)
        manifest_path=out/'详细记录/文件来源与校验.json'
        old=read_json(manifest_path).get('文件',{});new=dict(old)
        corefile=folder/'核心图表清单.json'
        core=set(read_json(corefile).get('图片',[])) if corefile.exists() else None
        if core is not None:
            # Resume an archive interrupted after a move but before manifest save.
            for relative,entry in list(new.items()):
                if relative.startswith('图片/') and relative[3:] not in core and not (out/relative).exists():
                    recovered=out/'详细记录/历史诊断图'/relative[3:]
                    if recovered.is_file() and digest(recovered)==entry['SHA256']:
                        new[recovered.relative_to(out).as_posix()]=entry
                        new.pop(relative,None)
            for image in sorted((out/'图片').rglob('*')):
                if not image.is_file():continue
                sub=image.relative_to(out/'图片')
                if sub.as_posix() in core:continue
                relative=image.relative_to(out).as_posix();h=digest(image)
                if relative not in old or h!=old[relative]['SHA256']:
                    raise RuntimeError('旧图有手动修改，保留不移动：'+str(image))
                dest=out/'详细记录/历史诊断图'/sub
                if out not in dest.resolve().parents:raise ValueError('归档路径越界')
                dest.parent.mkdir(parents=True,exist_ok=True)
                if dest.exists() and digest(dest)!=h:raise RuntimeError('归档重名：'+str(dest))
                os.replace(str(image),str(dest))
                new[dest.relative_to(out).as_posix()]=old[relative]
                new.pop(relative,None)
        for source in sorted(folder.rglob('*')):
            if not source.is_file() or source.is_symlink() or '__pycache__' in source.parts:continue
            sub=source.relative_to(folder)
            if source.suffix.lower() in ['.png','.jpg','.jpeg','.svg']:
                category='图片' if core is None or sub.as_posix() in core else '详细记录/历史诊断图'
            else:category='数据表格' if sub.name in PRIMARY and len(sub.parts)==1 else '详细记录'
            target=out/category/sub;relative=target.relative_to(out).as_posix()
            h=digest(source)
            if target.exists():
                current=digest(target)
                if current!=h and (relative not in old or current!=old[relative]['SHA256']):
                    raise RuntimeError('检测到手动修改，保留不覆盖：'+str(target))
                if current==h:
                    new[relative]={'原始相对文件':sub.as_posix(),'SHA256':h};continue
            target.parent.mkdir(parents=True,exist_ok=True)
            tmp=target.with_name(target.name+'.发布中')
            shutil.copy2(str(source),str(tmp))
            if digest(tmp)!=h:raise RuntimeError('复制校验失败：'+str(source))
            os.replace(str(tmp),str(target))
            new[relative]={'原始相对文件':sub.as_posix(),'SHA256':h}
        config=read_json(folder/'初始参数与来源.json');result=read_json(folder/'结果摘要.json');acceptance=read_json(folder/'运输验收.json')
        label=status(result,acceptance);record['状态']=label.split('：',1)[0]
        selection=config.get('控制实验设置',{})
        controller=config.get('控制器',selection.get('控制器',result.get('控制器','未记录')))
        condition=config.get('非理想条件',selection.get('非理想条件',result.get('条件','未记录')))
        condition={'ideal':'理想反馈','mass_bias':'未知增重15%','local_imu_delay':'噪声与40毫秒时延，本机姿态即时反馈','sensor_delay':'噪声与40毫秒全反馈时延'}.get(condition,condition)
        lines=['# '+trajectory+' 第%04d次运行'%record['运行编号'],'','- 实验组：'+folder.parent.name,'- 条件：'+str(condition),'- 控制器：'+str(controller),'- 状态：'+label,'- 原实验编号：'+folder.name,'- 原始目录：'+key,'',
            '## 看什么','','数据表格：载荷与各无人机采样、单机状态、绳索几何等常用表；图片：日常核心图（如果尚未精简则保留原图）；旧图见详细记录/历史诊断图；详细记录：参数、预测、诊断、失败现场、原说明和校验记录。',
            '','文件为原始数据的分类副本，数值不变，没有重新生成或伪造实验；原始分类目录保留旧路径。没有的表或图不补造。失败实验不能与完整成功实验直接比较RMSE。']
        for field in ['位置RMSE_米','最大位置误差_米','末段位置误差_米','载荷倾角峰值_度','样本数']:
            if field in result:lines.append('- '+field+'：'+str(result[field]))
        if (folder/'逐图分析.md').exists():lines+=['','[查看本次每张图的数值与分析](详细记录/逐图分析.md)']
        if config.get('任务'):lines+=['','## 当次任务','', '```json',json.dumps(config['任务'],ensure_ascii=False,indent=2),'```']
        if not any((out/'图片').iterdir()):lines+=['','本次原记录没有图片；没有据此补造结果。']
        (out/'实验说明.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
        atomic_json(manifest_path,{'原始目录':key,'文件':new})
        atomic_json(mapping_path,mapping);hidden(mapping_path)
        index=['# 按轨迹划分的实验索引','','一类轨迹归为一个实验，先分工况，再记录第几次运行；原实验组与原编号保留在说明中。','','|实验|原实验组|记录状态|','|---|---|---|']
        for r in sorted(records.values(),key=lambda z:z['展示编号']):
            group=Path(r['原始目录']).parent.name
            index.append('|[%s](%s/实验说明.md)|%s|%s|'%(r['展示目录'],r['展示目录'],group,str(r.get('状态','整理中')).replace('|','/')))
        (root/'实验索引.md').write_text('\n'.join(index)+'\n',encoding='utf-8')
    return out

def publish_safely(folder):
    try:return publish_run(folder)
    except Exception as exc:
        # A presentation error must never fabricate or discard a flight result.
        (Path(folder)/'简洁目录生成失败.txt').write_text(repr(exc),encoding='utf-8')
        return None
