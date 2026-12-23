"""Capture measured controller inputs at 100 Hz for timing replay on seed 7246.
Only the development D controller is used. No simulator state dump is substituted for sensors.
"""
from pathlib import Path
import argparse
import sys
import json
import hashlib
from unittest.mock import patch
import numpy as np

if __name__=='__main__' and sys.platform=='win32':
    from local_offline import install
    install()
from plan_allocation_trial import DATA,run_one

def capture(batch):
    import blind_transport as bt
    import synchronous_transport as st
    if not batch.isalnum():raise ValueError(batch)
    raw=[]
    outputs=[]
    observe=bt.Observer.observe
    control=st.ControlPolicy.command

    def record_sensor(self,clock,stamp,state,packet):
        assert state.shape==(52,) and self.cartesian is False
        if packet is None:
            fields=[np.nan]*5
        else:
            assert packet.valid.all() and packet.reasons==('正常',)*3
            fields=[packet.source_time,packet.received_time,*packet.tension]
        raw.append([clock,stamp,*state,*fields])
        return observe(self,clock,stamp,state,packet)

    def record_request(self,feedback,mission,t,step,force_packet=None):
        assert force_packet is None and step==len(raw)-1
        u,m=control(self,feedback,mission,t,step,force_packet)
        outputs.append([t,self.filter.delay,*u,*m.ravel(),*self.last_mu.ravel()])
        return u,m

    with patch.object(bt.Observer,'observe',record_sensor),patch.object(st.ControlPolicy,'command',record_request):
        run_one(7246,'D',False,batch)
    dest=DATA/batch/'7246_D_正常测力'
    assert len(raw)==len(outputs)==25301
    file=dest/'反馈与请求.npz'
    np.savez(file,sensor=np.array(raw),command=np.array(outputs))
    code=Path(__file__).read_bytes()
    (dest/'试验代码'/Path(__file__).name).write_bytes(code)
    meta={'输入列':'物理时钟、位姿源时刻、52维实际控制器测量、测力源与接收时刻、三绳读数',
          '输出列':'任务时间、滤波时延、三推力、九力矩、九目标绳力分量',
          '采样周期秒':.01,'行数':len(raw),'输入输出SHA256':hashlib.sha256(file.read_bytes()).hexdigest(),
          '采集脚本SHA256':hashlib.sha256(code).hexdigest()}
    (dest/'采集说明.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2),encoding='utf8')

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--batch',default='单进程计时输入')
    capture(parser.parse_args().batch)
