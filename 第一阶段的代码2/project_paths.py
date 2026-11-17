"""Stable root and explicit module/source lookup after classification."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parent
DIRECTORIES=['src/control', 'src/physics', 'src/planning', 'src/analysis', 'src/parameters', 'src/core', 'tools/experiments', 'tools/sources']
for folder in DIRECTORIES:
    path=str(ROOT/folder)
    if path not in sys.path:sys.path.insert(0,path)
def source_file(name):
    if Path(name).name!=name:raise ValueError('source name must be a basename')
    matches=[p for p in [ROOT/name,*[ROOT/d/name for d in DIRECTORIES]] if p.is_file()]
    if len(matches)!=1:raise FileNotFoundError('source ambiguous or missing: '+name)
    return matches[0]
