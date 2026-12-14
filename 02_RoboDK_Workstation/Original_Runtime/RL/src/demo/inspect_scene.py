from .common import *

def main():
    b=prepare()
    with b.ownership():
        for attempt in range(3):
            try:
                b.connect();s=b.reset();break
            except (ConnectionError,OSError):
                b.disconnect()
                if attempt==2:raise
        r=b.link;r.Render(False)
        records=[]
        for x in r.ItemList():
            if x.Type() not in [2,3,4,5]:continue
            row={'name':x.Name(),'type':x.Type(),'parent':x.Parent().Name(),'world':x.PoseAbs().rows}
            if x.Type()==2:
                row.update(joints=x.Joints().list(),tool=x.PoseTool().rows,limits=[q.list() if hasattr(q,'list') else q for q in x.JointLimits()])
            if x.Type() in [2,4,5]:row['bounds']=x.setParam('BoundingBox')
            records.append(row)
        save(DEMO/'data/scene_inventory.json',records)
        print(json.dumps({'objects':len(records),'robots':[{'name':x['name'],'joints':x['joints'],'base':np.array(x['world'])[:3,3].tolist()} for x in records if 'joints' in x and len(x['joints'])==6]},ensure_ascii=False))
        b.disconnect()

if __name__=='__main__':main()
