// Real2Sim adaptation of NVIDIA USDCraft Viewer v2, Apache-2.0.
import {useState,useRef,useEffect} from 'react'
import {AppHeader} from './components/layout/AppHeader'
import {TooltipProvider} from './components/ui/tooltip'
import {Sidebar} from './components/layout/Sidebar'
import {Inspector} from './components/layout/Inspector'
import {ResizablePanelGroup,ResizablePanel,ResizableHandle} from './components/ui/resizable'
import {Button} from './components/ui/button'
import {Box,FolderOpen,UploadCloud,Download,RotateCcw,Search,Ruler,Layers,ScanLine,LoaderCircle,Star,Trash2} from 'lucide-react'
import * as T from 'three'
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js'
import {OrbitControls} from 'three/addons/controls/OrbitControls.js'
import './local.css'
const file=(id:string,n:string)=>'/api/file/'+id+'/'+n
function Viewer({record,wire}:{record:any,wire:boolean}){
 const [flat,unlight]=useState(false),[measure,measuring]=useState(false),[distance,show]=useState('')
 const tool=useRef(false),clear=useRef(()=>{})
 const rotorPose=useRef(()=>{}),macro=useRef(false)
 const host=useRef<HTMLDivElement>(null),reset=useRef(()=>{}),[message,set]=useState('加载模型…')
 useEffect(()=>{
 const div=host.current!;let alive=true;let r:T.WebGLRenderer
 try{r=new T.WebGLRenderer({alpha:true,antialias:true})}catch{set('浏览器未开启 WebGL 2');return}
 div.appendChild(r.domElement);r.setPixelRatio(Math.min(devicePixelRatio,2))
 const scene=new T.Scene(),camera=new T.PerspectiveCamera(36,1,.001,1000),orbit=new OrbitControls(camera,r.domElement)
 const render=()=>r.render(scene,camera)
 const resize=()=>{const w=div.clientWidth,h=div.clientHeight;if(!w||!h)return;camera.aspect=w/h;camera.updateProjectionMatrix();r.setSize(w,h);render()}
 const ro=new ResizeObserver(resize);ro.observe(div);resize();orbit.addEventListener('change',render)
 scene.add(new T.HemisphereLight(0xffffff,0xd4dcd1,2.0))
 const light=new T.DirectionalLight(0xfffaff,2.0);light.position.set(3,6,4);scene.add(light)
 new GLTFLoader().load(file(record.id,'model.glb'),g=>{
 if(!alive)return
 const obj=g.scene,box=new T.Box3().setFromObject(obj),d=box.getSize(new T.Vector3()).length()||1
 obj.position.sub(box.getCenter(new T.Vector3()))
 obj.traverse((m:any)=>{if(m.isMesh){
 const mat=m.material
 if(flat){m.material=new T.MeshBasicMaterial({map:mat.map,color:mat.color,vertexColors:mat.vertexColors});mat.dispose()}
 else if(!record.parts.includes("Rotor")){mat.metalness=0;mat.roughness=.85}
 if(mat.map){mat.map.anisotropy=Math.min(8,r.capabilities.getMaxAnisotropy())}
 m.material.side=T.DoubleSide;m.material.wireframe=wire
 }})
 const marks=new T.Group(),points:T.Vector3[]=[]
 scene.add(marks)
 clear.current=()=>{marks.children.forEach((m:any)=>{m.geometry.dispose();m.material.dispose()});marks.clear();points.length=0;show('');render()}
 let start=new T.Vector2()
 r.domElement.onpointerdown=e=>{start.set(e.clientX,e.clientY)}
 r.domElement.onclick=e=>{
 if(!tool.current||start.distanceTo(new T.Vector2(e.clientX,e.clientY))>4)return
 const ray=new T.Raycaster(),rect=r.domElement.getBoundingClientRect()
 ray.setFromCamera(new T.Vector2(2*(e.clientX-rect.left)/rect.width-1,1-2*(e.clientY-rect.top)/rect.height),camera)
 const hit=ray.intersectObject(obj,true)[0]
 if(!hit)return
 if(points.length===2)clear.current()
 points.push(hit.point)
 const mark=new T.Mesh(new T.SphereGeometry(d*.003),new T.MeshBasicMaterial({color:0xff6324,depthTest:false}))
 mark.position.copy(hit.point);mark.renderOrder=20;marks.add(mark)
 if(points.length===2){
 const line=new T.Line(new T.BufferGeometry().setFromPoints(points),new T.LineBasicMaterial({color:0xff6324,depthTest:false}))
 line.renderOrder=19;marks.add(line)
 const v=points[1].clone().sub(points[0]).multiplyScalar(1000)
 show('直线 '+v.length().toFixed(2)+' mm · 高差 '+Math.abs(v.y).toFixed(2)+' mm')
 }else show('请点第二个表面')
 render()
 }
 scene.add(obj);const floor=new T.GridHelper(d*5,50,0x98aa8e,0xbdcbb5);floor.position.y=-(box.max.y-box.min.y)/2-.001;floor.material.transparent=true;floor.material.opacity=.37;scene.add(floor)
 const rotor=obj.getObjectByName("Rotor")
 rotorPose.current=()=>{
 if(!rotor)return
 const bb=new T.Box3().setFromObject(rotor),p=bb.getCenter(new T.Vector3())
 p.y=bb.max.y-.009
 macro.current=true;orbit.target.copy(p)
 camera.position.copy(p).add(new T.Vector3(.003,.267,.079).multiplyScalar(Math.max(1,1/camera.aspect)))
 orbit.update();render()
 }
 reset.current=()=>{macro.current=false;orbit.target.set(0,0,0);camera.position.set(record.parts.includes("Rotor")?-.97:.88,.65,1.42).multiplyScalar(d*Math.max(1,1/camera.aspect));orbit.update();render()}
 if(macro.current&&rotor)rotorPose.current();else reset.current();set('')
 },undefined,()=>set('预览加载失败，请检查模型文件'))
 return ()=>{alive=false;ro.disconnect();orbit.dispose();scene.traverse((m:any)=>{m.geometry?.dispose();m.material?.map?.dispose();m.material?.dispose()});r.dispose();r.domElement.remove()}
 },[record.id,wire,flat])
 return <><div className="absolute inset-0" ref={host}/><div className="absolute right-3 top-16 flex flex-col items-end gap-2">
 {record.parts.includes("Rotor")&&<Button variant="outline" onClick={()=>rotorPose.current()}>转子特写</Button>}
 <Button variant={flat?'default':'outline'} onClick={()=>{clear.current();unlight(!flat)}}>无光照原色</Button>
 <Button variant={measure?'default':'outline'} onClick={()=>{clear.current();tool.current=!measure;measuring(!measure)}}><Ruler size={14}/> 两点测量</Button>
 {measure&&<div className="rounded-md bg-white p-2 text-xs">{distance||'点击模型表面选取两点'}<br/>仅测网格 · 非实测精度</div>}
 </div>{message&&<div className="centered">{message}</div>}<div className="absolute bottom-3 left-3 flex items-center gap-2 rounded-md border bg-white/90 px-3 py-2 font-mono text-[10px] shadow-md"><Ruler size={13}/>{record.size.join(' × ')} mm</div><Button variant="outline" onClick={()=>reset.current()} className="absolute bottom-3 right-3"><RotateCcw size={14}/>　复位</Button></>
}
export default function App(){
 const [data,update]=useState<any>({items:[]}),[id,choose]=useState(''),[tab,open]=useState('Model'),[query,search]=useState(''),[staged,pick]=useState<File|null>(null),[sending,send]=useState(false),[error,warn]=useState(''),[source,src]=useState('auto'),[unit,scale]=useState('mm'),[policy,pol]=useState('off'),[wire,toggle]=useState(false),[image,view]=useState(-1),[review,setReview]=useState<any>(null)
 const [stars,filterStars]=useState(false)
 async function edit(row:any,action:string){
 if(action==='delete'&&!window.confirm('将「'+row.name+'」移入本机回收目录 records/.trash？'))return
 warn('')
 try{
 const res=await fetch('/api/'+action+'/'+row.id,{method:'POST',headers:{'X-Viewer':'local'}})
 if(!res.ok)throw Error((await res.json()).error)
 if(rec)choose(action==='delete'&&rec.id===row.id?'':rec.id)
 await refresh()
 }catch(e:any){warn(e.message)}
 }
 const picker=useRef<HTMLInputElement>(null)
 const rec=data.items.find((r:any)=>r.id===id)||data.items[0],ready=rec?.status==='完成'
 const refresh=()=>fetch('/api/list').then(r=>r.json()).then(update).catch(()=>warn('无法连接本地服务'))
 useEffect(()=>{refresh();const t=setInterval(refresh,2000);return()=>clearInterval(t)},[])
 useEffect(()=>{view(-1);setReview(null);let active=true;if(ready)fetch(file(rec.id,'review.json')).then(r=>r.json()).then(r=>{if(active)setReview(r)}).catch(()=>{});return()=>{active=false}},[rec?.id,ready])
 function stage(f?:File){if(!f)return;if(!/\.zip$/i.test(f.name)){warn('请使用 ZIP 文件');return}pick(f);warn('');open('Inputs')}
 async function run(){
 if(!staged)return;send(true);warn('')
 try{const resp=await fetch('/api/generate',{method:'POST',headers:{'X-Viewer':'local','X-Source':source,'X-Review':policy,'X-Scale':unit,'X-Name':encodeURIComponent(staged.name)},body:staged});const result=await resp.json();if(!resp.ok)throw Error(result.error);await refresh();choose(result.id);pick(null);open('Model')}catch(e:any){warn(e.message)}finally{send(false)}
 }
 const active=staged||sending
 return <TooltipProvider><div className="flex h-screen flex-col" onDragOver={e=>e.preventDefault()} onDrop={e=>{e.preventDefault();stage(e.dataTransfer.files[0])}}>
 <AppHeader appMode={active?'generation':'reconstruction'} onAppModeChange={m=>{if(m==='generation')picker.current?.click();else{pick(null);open('Model')}}}/>
 <input type="file" accept=".zip" hidden ref={picker} onChange={e=>{stage(e.target.files?.[0]);e.target.value=''}}/>
 <div className="relative min-h-0 flex-1"><ResizablePanelGroup orientation="horizontal" className="h-full">
 <ResizablePanel defaultSize="22%" minSize="18%" maxSize="32%"><Sidebar>
 <div className="p-4 border-b"><div className="flex justify-between items-center mb-3"><b>Records</b><button aria-pressed={stars} onClick={()=>filterStars(!stars)} className="flex items-center gap-1 text-xs"><Star size={14} fill={stars?'#e7ad25':'none'}/>仅星标</button><small>{data.items.length} assets</small></div>
 <div className="relative"><Search size={13} className="absolute top-2.5 left-2 text-[var(--text-tertiary)]"/><input className="search" placeholder="Search records…" value={query} onChange={e=>search(e.target.value)}/></div>
 <button className="upload" onClick={()=>picker.current?.click()}><UploadCloud size={17}/> 导入 ZIP</button></div>
 <div className="overflow-auto p-2 custom-scrollbar">{data.items.filter((r:any)=>(!stars||r.starred)&&r.name.toLowerCase().includes(query.toLowerCase())).map((r:any)=><div key={r.id} className="flex items-center gap-1"><button style={{minWidth:0,flex:1}} className={'item '+(!active&&rec?.id===r.id?'selected':'')} key={r.id} onClick={()=>{pick(null);choose(r.id);open('Model');view(-1)}}>{r.images?<img src={file(r.id,'image0.jpg')}/>:<Box size={24}/>}<div className="min-w-0"><div className="truncate font-medium">{r.name}</div><small>{r.status} · {r.parts?.length||0} parts</small></div></button><div className="flex flex-col gap-1">
 <button className="p-1" title={r.starred?'取消星标':'打星'} onClick={()=>edit(r,r.starred?'unstar':'star')}><Star size={15} fill={r.starred?'#efb52c':'none'} color={r.starred?'#ba810c':'#78817b'}/></button>
 <button className="p-1 hover:text-red-600 disabled:opacity-25" disabled={!['完成','失败'].includes(r.status)} title="删除记录" onClick={()=>edit(r,'delete')}><Trash2 size={15}/></button></div></div>)}</div>
 <div className="mt-auto p-4 border-t"><small>GPT-6.3-Astra · {data.gpt?'已配置':'未配置'}<br/>Claude Opus 5.5 · {data.claude?'已配置':'未配置'}</small>{error&&<p className="text-red-700">{error}</p>}</div>
 </Sidebar></ResizablePanel><ResizableHandle withHandle/>
 <ResizablePanel defaultSize="50%" minSize="32%"><section className="stage-grid relative h-full bg-[var(--surface-2)] overflow-hidden">
 {active?<div className="centered"><UploadCloud size={38}/><b>{staged?.name}</b><small>{((staged?.size||0)/1048576).toFixed(1)} MB · ZIP</small><Button onClick={run} disabled={sending}>{sending?'上传中…':'生成模型'}</Button><Button variant="ghost" onClick={()=>pick(null)}>取消</Button></div>:ready?<>{rec.id==="sample"&&<div className="absolute left-3 top-16 z-10 rounded bg-white/90 px-2 py-1 text-xs pointer-events-none">合成样例 · 非实机扫描</div>}{image<0?<Viewer key={rec.id} record={rec} wire={wire}/>:<img className="w-full h-full object-contain" src={file(rec.id,'image'+image+'.jpg')}/>}<div className="absolute top-3 left-3 flex gap-1"><Button variant={image<0?'default':'outline'} onClick={()=>view(-1)}><Box size={13}/>　3D Model</Button>{rec.images>0&&<Button variant={image>=0?'default':'outline'} onClick={()=>{view(0);open('Inputs')}}><ScanLine size={13}/>　Input</Button>}</div></>:!rec?<button className="centered" onClick={()=>picker.current?.click()}><UploadCloud/>拖入或选择 ZIP</button>:<div className="centered">{rec?.status==='失败'?<FolderOpen/>:<LoaderCircle className="animate-spin"/>}<b>{rec?.status||'读取记录…'}</b>{rec?.error}</div>}
 </section></ResizablePanel><ResizableHandle withHandle/>
 <ResizablePanel defaultSize="28%" minSize="20%" maxSize="40%"><Inspector>
 <div className="flex border-b">{['Model','Inputs','Diagnostics'].map(t=><button className={'tab '+(tab===t?'on':'')} key={t} onClick={()=>open(t)}>{t}</button>)}</div>
 <div className="p-4 overflow-auto custom-scrollbar flex flex-col gap-4">
 {active?<><b>Generation inputs</b><label>模型来源<select value={source} onChange={e=>src(e.target.value)}><option value="auto">自动识别 ZIP 内容</option><option value="vendor">厂家模型</option><option value="open">开源模型</option></select></label><label>STL 单位<select value={unit} onChange={e=>scale(e.target.value)}><option>mm</option><option>m</option></select></label><label>Claude Opus 5.5 独立审查<select value={policy} onChange={e=>pol(e.target.value)}><option value="off">关闭</option><option value="auto">异常或临界时介入</option><option value="manual">本次复核</option></select></label>
 <small>支持照片与尺寸说明、单个 STEP / STL、Gemini RGB-D 采集包。照片路径生成估算草模，深度配准需要 cell.json。建议三圈共 24 个机位，每个机位至少两个定位码。说明书 PDF 不会自动建模，请另附关键尺寸。</small>
 <small>生成时按需将照片及 TXT / MD / CSV 摘要提交给 OpenAI。Claude 只接收数值，不接收影像。请仅使用可授权上传的资料。</small>{!data.gpt&&<p className="text-amber-800">未配置 OpenAI。独立 CAD 与含宽深规格的混合 RGB-D 包可本地生成。</p>}{error&&<p>{error}</p>}</>:!rec?null:tab==='Model'?<>
 <b className="break-all">{rec.name}</b><small>{rec.kind||rec.status}</small>{ready&&<><a className="download" href={file(rec.id,'asset.zip')}><Download size={15}/> 下载 USD 资产包</a><hr/><div className="flex gap-2 items-center"><Layers size={15}/> Parts · {rec.parts.length}</div>{rec.parts.map((n:string)=><div key={n} className="rowpart"><Box size={13}/>{n}</div>)}<hr/><label><input type="checkbox" checked={wire} onChange={()=>{toggle(!wire);view(-1)}}/>　Wireframe</label><small>拖动旋转 · 滚轮缩放 · 右键平移<br/>预览仅展示仪器网格，完整场景见下载包。</small></>}</>:tab==='Inputs'?<>
 <b>Reference images · {rec.images||0}</b><div className="grid grid-cols-2 gap-2">{Array.from({length:rec.images||0},(_,i)=><button key={i} onClick={()=>view(i)}><img className="rounded-md border" src={file(rec.id,'image'+i+'.jpg')}/></button>)}</div><Button variant="outline" onClick={()=>picker.current?.click()}>选择新的 ZIP</Button></>:<>
 <b>Geometry review</b>{rec.kind?.includes("混合 RGB-D")&&<small>指标只对应根目录检查版。当前预览为 display/lab.usda 展示版，含检查视角，不能用作精度验收。</small>}{review?<><div>{review.decision==='candidate'?'可交接复查':'需要复查'}</div>{review.evidence.metrics.map((x:any,i:number)=><div key={i}>P95　{x.p95_mm?.toFixed(2)??'—'} mm<br/>覆盖率　{(100*x.coverage).toFixed(1)}%</div>)}{['gpt','claude'].map(k=><div key={k}><b>{k.toUpperCase()} · {review[k]?.verdict||'未介入'}</b><p>{review[k]?.reason}</p><small>{review[k]?.next_check}</small></div>)}<small>设计工具 · 待接入<br/>Benchmark · {review.evidence.benchmark?.score??'未评分'}</small><a href={file(rec.id,'report.json')} target="_blank">查看几何报告 ↗</a></>:<p>{rec.error||rec.status}</p>}</>}
 </div></Inspector></ResizablePanel></ResizablePanelGroup></div></div></TooltipProvider>
}

