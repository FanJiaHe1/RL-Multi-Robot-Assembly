import pathlib,json,hashlib,time
root=pathlib.Path(__file__).resolve().parents[1];backup=root.parent/'backup_before_integrated_repair';source=pathlib.Path(__import__('os').environ['SB_IAR_HISTORICAL_SOURCE'])
records=json.loads((backup/'Source_SHA256.json').read_text(encoding='utf8'));results=[]
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for chunk in iter(lambda:f.read(2**20),b''):h.update(chunk)
 return h.hexdigest()
for row in records:
 p=source/row['path'];actual=sha(p) if p.is_file() else None
 results.append({'path':str(p),'sha256_before':row['sha256'],'sha256_now':actual,'unchanged':actual==row['sha256']})
report={'time_local':time.strftime('%Y-%m-%d %H:%M:%S'),'source':str(source),'files_checked':len(results),'changed_or_missing':[x for x in results if not x['unchanged']],'rows':results}
(root/'data/Repair_Source_Integrity.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
provenance=[]
for p in (root/'data').glob('*.json'):
 old=backup/'Source_Project'/'data'/p.name
 inherited=old.is_file() and sha(old)==sha(p)
 provenance.append({'file':p.name,'classification':'INHERITED_REFERENCE_NOT_CURRENT_VALIDATION' if inherited else 'CURRENT_REPAIR_OR_CURRENT_EXPORT','sha256':sha(p)})
(root/'data/Evidence_Provenance.json').write_text(json.dumps(provenance,ensure_ascii=False,indent=2),encoding='utf8')
print('SOURCE_INTEGRITY',report['files_checked'],'changed_or_missing',len(report['changed_or_missing']))
