from pathlib import Path
import json
from pdf2image import convert_from_path
from PIL import Image,ImageOps,ImageDraw
from pypdf import PdfReader
O=Path('F:/空中合力/Git工作副本/报告/飞控实现与逐图分析_20261111/版面检查')
poppler='C:/Users/lenovo/.cache/codex-runtimes/codex-primary-runtime/dependencies/native/poppler/Library/bin'
pages=convert_from_path(str(O/'预览.pdf'),dpi=115,poppler_path=poppler)
for i,img in enumerate(pages,1):img.save(O/('page-%02d.png'%i))
for start in range(0,len(pages),4):
    canvas=Image.new('RGB',(1100,1490),'#dddddd');d=ImageDraw.Draw(canvas)
    for j,img in enumerate(pages[start:start+4]):
        thumb=ImageOps.contain(img,(535,705));x=(j%2)*550+(550-thumb.width)//2;y=(j//2)*745+22
        canvas.paste(thumb,(x,y));d.text((x,y-18),'Page '+str(start+j+1),fill='black')
    canvas.save(O/('contact-%02d.png'%(start//4+1)))
reader=PdfReader(O/'预览.pdf');text=[p.extract_text() for p in reader.pages]
(O/'逐页文字核验.json').write_text(json.dumps([{'页':i+1,'文字数':len(t),'开头':t[:110]} for i,t in enumerate(text)],ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps({'页数':len(pages),'每页文字数':[len(t) for t in text]},ensure_ascii=False))
