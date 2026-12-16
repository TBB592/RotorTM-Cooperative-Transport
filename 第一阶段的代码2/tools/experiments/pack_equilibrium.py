"""Archive code, frozen inputs and the minimal older records used as references."""
from run_equilibrium import ROOT,OUT,verify,GROUPS,DATA
import csv
import hashlib
import zipfile


def build():
    verify()
    base=ROOT.parent
    older=OUT.parent/'五六周动力余量_20261214/全航程验收.csv'
    files=set([older,base/'LICENSE',base/'NOTICE.md'])
    for p in ROOT.rglob('*'):
        if not p.is_file() or '__pycache__' in p.parts:
            continue
        k=p.relative_to(ROOT).parts[0]
        if k in ('参数设置','测试配置','开源基线','src','tools','tests') or (p.parent==ROOT and p.suffix in ('.py','.sh','.txt','.md')):
            files.add(p)
    for g in GROUPS:
        files.add(OUT/(g+'.json'))
    files.update(OUT.glob('参数_*.json'))
    files.update(OUT.glob('*冻结.json'))
    files.update(OUT/x for x in ['原入口.py','分组约定.md','方法与复现.md'])
    for group in ['第二周测力_20261214/标量风廊','三四周抗扰_20261214/复验1']:
        files.add(next((DATA.parent/group).glob('第0001次*/初始参数与来源.json')))
    with older.open(encoding='utf-8-sig') as f:
        for r in csv.DictReader(f):
            if r['工况'].startswith(('开发','留出')):
                loc=base/r['原始记录']
                files.update(loc/x for x in ['中文采样数据.csv','原生物理状态.csv','执行器请求与实际.csv','未知扰动反馈.csv'])
    archive=OUT/'协同抗扰研究代码.zip'
    with zipfile.ZipFile(archive,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=2) as z:
        for path in sorted(files):
            z.write(path,path.relative_to(base).as_posix())
    with zipfile.ZipFile(archive) as z:
        if z.testzip() is not None or len(z.namelist())!=len(files):
            raise RuntimeError('压缩文件复核未通过')
    checksum=hashlib.sha256(archive.read_bytes()).hexdigest()
    (OUT/'代码包校验.txt').write_text(checksum+'  '+archive.name+'\n',encoding='utf8')
    print(len(files),archive.stat().st_size,checksum)


if __name__=='__main__':
    build()
