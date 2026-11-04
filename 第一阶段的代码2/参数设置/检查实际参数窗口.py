import sys,time,subprocess,traceback
from pathlib import Path
base=Path(__file__).resolve().parents[1];sys.path.insert(0,str(base))
from parameter_settings_gui import create_root
from practical_parameter_gui import PracticalEditor
root=create_root();app=PracticalEditor(root);errors=[]
deadline=time.monotonic()+45

def inspect():
    if app.current is None:
        if time.monotonic()<deadline:root.after(200,inspect);return
        errors.append('actual configuration load timeout');root.destroy();return
    try:
        assert '静态推力余量' in app.box.get('1.0','end')
        assert len(app.variables)==13
        app.variables['speed_m_s'].set('100');app.preview()
        assert '无法满足' in app.box.get('1.0','end')
        app.populate(app.current['config']);root.update_idletasks()
        root.after(1000,capture)
    except Exception as e:errors.append(str(e));traceback.print_exc();root.destroy()

def capture():
    try:
        r=subprocess.run(['powershell','-ExecutionPolicy','Bypass','-File',r'C:\Users\lenovo\.codex\skills\screenshot\scripts\take_screenshot.ps1','-Mode','temp'],stdout=subprocess.PIPE,stderr=subprocess.PIPE)
        print(r.stdout.decode('utf-8',errors='replace'));assert r.returncode==0
    except Exception as e:errors.append(str(e))
    finally:root.destroy()
root.after(500,inspect);root.mainloop()
assert not errors,errors
print('GUI_REAL_CONFIG_LOAD_PREVIEW_INVALID_INPUT_AND_LAYOUT_CAPTURE_PASSED')
