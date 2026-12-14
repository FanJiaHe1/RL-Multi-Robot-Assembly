import pathlib,json,os
PACKAGE=pathlib.Path(__file__).resolve().parents[1]
PROJECT=PACKAGE/'Project/integrated_repair'
def settings():
 p=PACKAGE/'Environment/local_settings.json'
 d=json.loads((p if p.exists() else PACKAGE/'Environment/local_settings.example.json').read_text(encoding='utf-8-sig'))
 assert d.get('api_host')=='127.0.0.1','Only localhost simulation is permitted'
 assert 1<=int(d['api_port'])<=65535
 return d
