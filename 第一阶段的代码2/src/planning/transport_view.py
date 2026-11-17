"""RViz display-only settings; no state/control transformations."""

# Locate the project root for direct CLI execution and unittest discovery.
import sys as _layout_sys
from pathlib import Path as _LayoutPath
for _layout_root in _LayoutPath(__file__).resolve().parents:
    if (_layout_root/'project_paths.py').is_file():
        _layout_sys.path.insert(0,str(_layout_root));break
from project_paths import ROOT as PROJECT_ROOT,source_file
from data_paths import group_path
import copy

def follow_actual_payload(view):
    result=copy.deepcopy(view)
    current=result['Visualization Manager']['Views']['Current']
    current['Target Frame']='transport_camera'
    current['Focal Point']={'X':0.,'Y':0.,'Z':0.}
    current['Distance']=6.5
    manager=result['Visualization Manager']
    # Without the old 4K QMainWindow layout, all historical docks can consume
    # the complete window. Keep the renderer central; panels can be added via menu.
    result['Panels']=[]
    result.setdefault('Window Geometry',{}).update({'Hide Left Dock':True,'Hide Right Dock':True})
    manager['Global Options']['Background Color']='230; 234; 239'
    for display in manager.get('Displays',[]):
        if display.get('Class')=='rviz/Grid':
            display['Offset']={'X':0.,'Y':0.,'Z':-.2}
        if display.get('Class')=='rviz/MarkerArray' and display.get('Marker Topic')=='/system/marker':
            display['Marker Topic']='/transport/markers'
    return result


def highlight_payload(markers,payload_id):
    """Copy real markers, changing only colour/material for visibility."""
    result=copy.deepcopy(markers)
    for marker in result.markers:
        if marker.id==payload_id:
            marker.mesh_use_embedded_materials=False
            marker.color.r,marker.color.g,marker.color.b,marker.color.a=.95,.45,.08,1.
    return result
