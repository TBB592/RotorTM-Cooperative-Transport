from pathlib import Path
from datetime import datetime,timezone,timedelta

def new_run_directory(base,kind):
    parent=Path(base)/kind
    parent.mkdir(parents=True,exist_ok=True)
    now=datetime.now(timezone(timedelta(hours=8))).strftime('%Y年%m月%d日_%H时%M分%S秒')
    number=1
    while True:
        candidate=parent/('第%04d次_%s'%(number,now))
        # Numbering remains stable even when several runs start within one second.
        if any(parent.glob('第%04d次_*'%number)):
            number+=1;continue
        try:
            candidate.mkdir();return candidate
        except FileExistsError:number+=1
