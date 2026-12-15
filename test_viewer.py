import trimesh as t,zipfile,threading,tempfile,urllib.request,json,time,io
from pathlib import Path
import workbench as w
def fixture():
    parts=[]
    for xyz,sz in [([0,0,85],[396,332,170]),([0,0,200],[350,300,60]),([0,-171,94],[250,10,70]),([0,-175,35],[180,18,10])]:
        parts.append(t.creation.box(sz).apply_translation(xyz))
    for x in [-150,150]:parts.append(t.creation.cylinder(radius=18,height=20).apply_translation([x,-100,240]))
    with zipfile.ZipFile('TryCAD.zip','w',compression=8) as z:z.writestr('Device.stl',t.util.concatenate(parts).export(file_type='stl'))
if __name__=='__main__':
    fixture()
    with tempfile.TemporaryDirectory() as d:
        w.DATA=Path(d)
        w.os.environ.pop('OPENAI_API_KEY',None)
        srv=w.ThreadingHTTPServer(('127.0.0.1',0),w.Web)
        threading.Thread(target=srv.serve_forever,daemon=True).start()
        base='http://127.0.0.1:'+str(srv.server_port)
        client=urllib.request.build_opener(urllib.request.ProxyHandler({}))
        def get(path):return client.open(base+path).read()
        assert b'USDCraft' in get('/')
        req=urllib.request.Request(base+'/api/generate',data=Path('TryCAD.zip').read_bytes(),headers={'X-Viewer':'local','X-Name':'TryCAD.zip'})
        key=json.load(client.open(req))['id']
        for step in range(200):
            row=json.loads(get('/api/list'))['items'][0]
            if row['status'] in ('完成','失败'):break
            time.sleep(.2)
        print(row)
        assert row['status']=='完成'
        model=t.load_scene(io.BytesIO(get('/api/file/'+key+'/model.glb')),file_type='glb')
        print(model.extents)
        with zipfile.ZipFile(io.BytesIO(get('/api/file/'+key+'/asset.zip'))) as z:assert 'lab.usda' in z.namelist() and not z.testzip()
        def edit(action):
            request=urllib.request.Request(base+'/api/'+action+'/'+key,data=b'',headers={'X-Viewer':'local'})
            assert json.load(client.open(request))['ok']
        edit('star')
        assert json.loads(get('/api/list'))['items'][0]['starred']
        edit('unstar')
        assert not json.loads(get('/api/list'))['items'][0]['starred']
        edit('delete')
        assert not json.loads(get('/api/list'))['items']
        assert (w.DATA/'.trash'/key/'asset.zip').is_file()
        srv.shutdown()
        print('PASS')

