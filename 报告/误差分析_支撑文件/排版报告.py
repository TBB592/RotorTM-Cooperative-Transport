"""Reproducible report layout: math PNGs, then Chinese PDF with bundled ReportLab."""
from pathlib import Path
import sys,re,html

HERE=Path(__file__).resolve().parent
REPORT=HERE.parent/'协同吊运分层误差分析与控制改进报告_20261105.md'
PDF=REPORT.with_suffix('.pdf')
ASSETS=HERE/'公式图片'

def math_images():
    from matplotlib import mathtext
    from matplotlib.font_manager import FontProperties
    ASSETS.mkdir(exist_ok=True)
    for i,formula in enumerate(re.findall(r'\$\$(.*?)\$\$',REPORT.read_text(encoding='utf-8'),re.S)):
        formula=formula.strip().replace('\\mathsf T','\\mathsf{T}').replace('\\frac12','\\frac{1}{2}')
        formula=re.sub(r'\\sqrt\s+([a-zA-Z])',r'\\sqrt{\1}',formula)
        mathtext.math_to_image('$'+formula+'$',ASSETS/('%02d.png'%i),prop=FontProperties(size=14),dpi=220,format='png')
    print('FORMULAS',i+1)

def render():
    from reportlab.platypus import SimpleDocTemplate,Paragraph,Spacer,Table,TableStyle,Image,KeepTogether
    from reportlab.lib.styles import ParagraphStyle
    from reportlab.lib.colors import HexColor,white
    from reportlab.lib.enums import TA_CENTER
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.ttfonts import TTFont
    pdfmetrics.registerFont(TTFont('Song','C:/Windows/Fonts/simsun.ttc',subfontIndex=0))
    pdfmetrics.registerFontFamily('Song',normal='Song',bold='Song',italic='Song',boldItalic='Song')
    W,H=595.28,841.89;usable=W-92
    styles={
        'body':ParagraphStyle('body',fontName='Song',fontSize=10.2,leading=16.5,spaceAfter=7,wordWrap='CJK'),
        'title':ParagraphStyle('title',fontName='Song',fontSize=22,leading=30,spaceAfter=17,textColor=HexColor('#164c70'),wordWrap='CJK'),
        'h2':ParagraphStyle('h2',fontName='Song',fontSize=14,leading=20,spaceBefore=17,spaceAfter=8,keepWithNext=True,textColor=HexColor('#164c70'),wordWrap='CJK'),
        'h3':ParagraphStyle('h3',fontName='Song',fontSize=11.6,leading=18,spaceBefore=10,spaceAfter=6,keepWithNext=True,wordWrap='CJK'),
        'cell':ParagraphStyle('cell',fontName='Song',fontSize=8.8,leading=13,wordWrap='CJK'),
        'head':ParagraphStyle('head',fontName='Song',fontSize=8.8,leading=13,textColor=white,wordWrap='CJK'),
        'caption':ParagraphStyle('caption',fontName='Song',fontSize=9,leading=13,spaceAfter=10,alignment=TA_CENTER,wordWrap='CJK')}
    def inline(text):
        text=html.escape(text)
        text=re.sub(r'\*\*(.+?)\*\*',r'<b>\1</b>',text)
        text=re.sub(r'`([^`]+)`',r'\1',text)
        return text
    def image(path,maximum=usable,equation=False):
        obj=Image(str(path));ratio=min(maximum/obj.imageWidth,290/obj.imageHeight,72/220 if equation else 1)
        obj.drawWidth=obj.imageWidth*ratio;obj.drawHeight=obj.imageHeight*ratio
        return obj
    text=REPORT.read_text(encoding='utf-8');counter=[0]
    def repl(match):
        k=counter[0];counter[0]+=1;return '\n\nFORMULA:%02d\n\n'%k
    text=re.sub(r'\$\$(.*?)\$\$',repl,text,flags=re.S)
    lines=text.splitlines();story=[];i=0
    while i<len(lines):
        line=lines[i].strip();i+=1
        if not line:continue
        if line.startswith('FORMULA:'):
            path=ASSETS/(line.split(':')[1]+'.png');obj=image(path,usable-18,equation=True)
            obj.hAlign='CENTER';story.extend([Spacer(1,5),obj,Spacer(1,12)]);continue
        if line.startswith('!['):
            m=re.match(r'!\[(.*?)\]\((.*?)\)',line)
            if m:
                path=(REPORT.parent/m.group(2)).resolve();obj=image(path)
                story.append(KeepTogether([Spacer(1,8),obj,Paragraph(inline(m.group(1)),styles['caption'])]));continue
        if line.startswith('|'):
            rows=[line]
            while i<len(lines) and lines[i].strip().startswith('|'):rows.append(lines[i].strip());i+=1
            cells=[]
            for row in rows:
                parts=[p.strip() for p in row.strip('|').split('|')]
                if all(re.fullmatch(r'[:\- ]+',p) for p in parts):continue
                style=styles['head'] if not cells else styles['cell']
                cells.append([Paragraph(inline(p),style) for p in parts])
            n=len(cells[0]);widths=[usable/n]*n
            if n==3:widths=[usable*.23,usable*.385,usable*.385]
            table=Table(cells,colWidths=widths,repeatRows=1,hAlign='LEFT')
            table.setStyle(TableStyle([('BACKGROUND',(0,0),(-1,0),HexColor('#205774')),('VALIGN',(0,0),(-1,-1),'TOP'),('LEFTPADDING',(0,0),(-1,-1),7),('RIGHTPADDING',(0,0),(-1,-1),7),('TOPPADDING',(0,0),(-1,-1),7),('BOTTOMPADDING',(0,0),(-1,-1),7),('LINEBELOW',(0,0),(-1,0),.6,HexColor('#205774')),('ROWBACKGROUNDS',(0,1),(-1,-1),[HexColor('#f0f5f8'),white]),('LINEBELOW',(0,1),(-1,-1),.25,HexColor('#d0d9df'))]))
            story.extend([table,Spacer(1,11)]);continue
        if line.startswith('# '):story.append(Paragraph(inline(line[2:]),styles['title']));continue
        if line.startswith('## '):story.append(Paragraph(inline(line[3:]),styles['h2']));continue
        if line.startswith('### '):story.append(Paragraph(inline(line[4:]),styles['h3']));continue
        parts=[line]
        while i<len(lines) and lines[i].strip() and not lines[i].startswith(('#','|','![','FORMULA:')):
            parts.append(lines[i].strip());i+=1
        story.append(Paragraph(inline(' '.join(parts)),styles['body']))
    def decorate(canvas,doc):
        canvas.saveState();canvas.setFont('Song',8);canvas.setFillColor(HexColor('#667780'))
        canvas.drawString(46,H-28,'空中合力  /  分层误差分析与控制改进')
        canvas.drawRightString(W-46,27,'2026-11-05  ·  %d'%doc.page)
        canvas.setStrokeColor(HexColor('#cad6df'));canvas.line(46,H-34,W-46,H-34);canvas.restoreState()
    doc=SimpleDocTemplate(str(PDF),pagesize=(W,H),leftMargin=46,rightMargin=46,topMargin=49,bottomMargin=43,title='多无人机协同吊运分层误差分析与控制改进',author='空中合力项目研究记录')
    doc.build(story,onFirstPage=decorate,onLaterPages=decorate)
    print(PDF)

if __name__=='__main__':
    math_images() if '--math' in sys.argv else render()
