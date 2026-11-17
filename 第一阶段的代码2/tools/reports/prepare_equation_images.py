from pathlib import Path
import ast,re,json
import matplotlib;matplotlib.use('Agg')
from matplotlib.mathtext import math_to_image
from matplotlib.font_manager import FontProperties
O=Path('F:/空中合力/Git工作副本/报告/飞控实现与逐图分析_20261111/公式');O.mkdir(exist_ok=True)
tree=ast.parse(Path(__file__).with_name('build_flight_control_docx.py').read_text(encoding='utf-8'))
nodes=sorted([n for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Name) and n.func.id=='eq'],key=lambda n:n.lineno)
for i,n in enumerate(nodes,1):
    latex=ast.literal_eval(n.args[1]);latex=re.sub(r'\\phantom\{[^}]*\}','',latex)
    math_to_image('$'+latex+'$',O/('eq-%02d.png'%i),prop=FontProperties(size=12),dpi=330,format='png')
print('已渲染LaTeX数学公式',len(nodes))
