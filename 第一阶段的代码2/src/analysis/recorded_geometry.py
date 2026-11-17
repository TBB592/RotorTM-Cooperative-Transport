"""Resolve geometry from this run's effective values, never today's defaults."""
from copy import deepcopy

def recorded_mechanism(config):
 m=deepcopy(config.get('参数',{}).get('mechanism',config.get('真实配置文件快照',{}).get('mechanism.yaml',{})))
 effective=config.get('实际生效参数',{}).get('真实生效参数',{})
 if '吊点相对质心_米' in effective:m['rho']=[dict(zip('xyz',p)) for p in effective['吊点相对质心_米']]
 if '绳长_米' in effective:m['cable_length']=deepcopy(effective['绳长_米'])
 return m
