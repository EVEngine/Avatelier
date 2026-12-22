const fs=require('fs'),{createCanvas}=require('@napi-rs/canvas')
const root=process.argv[2]||'p4final';const dest=process.argv[3]||root;fs.mkdirSync(dest,{recursive:true})
const stats=fs.readFileSync(root+'/results.csv','utf8').trim().split(/\r?\n/).slice(1).map(x=>x.split(','))
const colors={pectoralis:[234,135,105],deltoid:[231,168,91],latissimus:[74,178,170],teres:[172,116,208],trapezius:[128,143,200],serratus:[202,186,96]}
function load(file){
 let v=[],t=[],name='',depth=0,mid=0,hits=[]
 for(let l of fs.readFileSync(file,'utf8').trim().split(/\r?\n/)){
 let a=l.split(' ')
 if(a[0]=='o')name=a[1].split('_')[0]
 if(a[0]=='#'){if(a[1]=='depth_mm')depth=+a[2];else mid=+a[2]}
 if(a[0]=='v'){v.push(a.slice(1,4).map(Number));if(depth>.1)hits.push([v.length-1,depth]);}
 if(a[0]=='f'){
 let ids=a.slice(1).map(x=>+x-1)
 t.push([...ids,colors[name]])
 if(mid){hits.push([ids,mid]);mid=0}
 }
 }
 return {v,t,hits}
}
function view(c,x,y,angle,size,cy,focus,data,bones){
 let w=480,h=422,s=2,img=c.createImageData(w*s,h*s),Z=new Float32Array(w*h*s*s).fill(-1e6)
 let {v,t,hits}=data
 const a=Math.cos(angle),d=Math.sin(angle)
 let p=v.map(([x,y,z])=>[(w/2+((x-focus)*a+z*d)*size)*s,(h/2-(y-cy)*size)*s,z*a-x*d])
 let normals=v.map(()=>[0,0,0])
 for(let [i1,i2,i3] of t){
 let A=p[i1],B=p[i2],C=p[i3]
 let [l,j,k]=B.map((q,i)=>q-A[i]),[u,o,r]=C.map((q,i)=>q-A[i])
 let n=[k*o-j*r,k*u-l*r,j*u-l*o]
 for(let id of [i1,i2,i3])for(let z=0;z<3;z++)normals[id][z]+=n[z]
 }
 let light=normals.map(([a,b,d])=>{a*=size*s;b*=size*s;let l=Math.hypot(a,b,d)||1;return .36+.64*Math.max(0,(-.42*a+.55*b+.7*d)/l)+.10*Math.max(0,d/l)})
 for(let [I,J,K,col] of t){
 if(col&&bones)continue
 let color=col||[164,183,201]
 let [a,b,d]=p[I],[e,f,g]=p[J],[i,j,k]=p[K], det=(f-j)*(a-i)+(i-e)*(b-j)
 if(!det)continue
 for(let Y=Math.max(0,Math.ceil(Math.min(b,f,j)));Y<=Math.min(h*s-1,Math.max(b,f,j));Y++)
 for(let X=Math.max(0,Math.ceil(Math.min(a,e,i)));X<=Math.min(w*s-1,Math.max(a,e,i));X++){
 let u=((f-j)*(X-i)+(i-e)*(Y-j))/det,v=((j-b)*(X-i)+(a-i)*(Y-j))/det,q=1-u-v
 if(Math.min(u,v,q)<-1e-6)continue
 let z=u*d+v*g+q*k,idx=Y*w*s+X
 if(z<Z[idx])continue
 Z[idx]=z
 let l=light[I]*u+light[J]*v+light[K]*q
 for(let ch=0;ch<3;ch++)img.data[idx*4+ch]=color[ch]*l
 img.data[idx*4+3]=255
 }
 }
 let tmp=createCanvas(w*s,h*s);tmp.getContext('2d').putImageData(img,0,0)
 c.save();c.beginPath();c.rect(x,y,w,h);c.clip();c.drawImage(tmp,x,y,w,h)
 if(bones)for(let [id,depth] of hits.sort((a,b)=>a[1]-b[1])){
 let pt=Array.isArray(id)?[0,1].map(k=>id.reduce((u,i)=>u+p[i][k],0)/3):p[id]
 c.fillStyle=depth>5?'#ff3b59':depth>2?'#ff8835':'#ffe572'
 c.beginPath();c.arc(x+pt[0]/s,y+pt[1]/s,depth>5?4:depth>2?3:2.3,0,2*Math.PI);c.fill()
 }
 c.restore()
}
for(let motion of ['lift','reach','twist']){
 let canvas=createCanvas(2010,2070),c=canvas.getContext('2d')
 c.fillStyle='#101c28';c.fillRect(0,0,2010,2070)
 function txt(t,x,y,color='#e2edf6',sz=25){c.font=sz+'px Arial';c.fillStyle=color;c.fillText(t,x,y)}
 txt('AVATELIER    /    '+({lift:'ARM LIFT    90°',reach:'FORWARD REACH    90°',twist:'EXTERNAL ROTATION    45°'})[motion],34,52,'#7ee0cd',31)
 txt('Bone depth',1240,50);txt('0.1–2 mm',1430,50,'#ffe572');txt('2–5 mm',1610,50,'#ff8835');txt('> 5 mm',1800,50,'#ff3b59')
 for(let [i,body] of ['Petite','Standard','Athletic','Full'].entries()){
 let h=[1.55,1.75,1.88,1.66][i],span=[.36,.42,.5,.44][i],x=20+495*i
 txt(body+'    /    '+Math.round(h*1000)+' mm',x+16,118)
 for(let [j,state] of ['driven','solved'].entries()){
 let file=root+'/'+body+'-'+motion+'-'+state+'.obj'
 if(!fs.existsSync(file))continue
 let data=load(file),angle=motion=='reach'?-.95:motion=='lift'?.36:-.41,cy=h*(motion=='lift'?.778:.746),focus=span*.41
 let start=142+j*941
 let row=stats.find(r=>r[0]==body&&r[1]==motion&&+r[2]==(motion=='twist'?45:90)&&r[3]==state)
 txt((j?'Solved':'Driven')+'   /   '+row[4]+' vertices    '+Number(row[7]).toFixed(2)+' mm',x+10,start+27,j?'#84e5d0':'#ffc69c',23)
 view(c,x,start+47,angle,1000,cy,focus,data,false)
 view(c,x,start+485,angle,1290,h*.769,span*.444,data,true)
 }
 }
 txt('Left shoulder    /    Dots include triangle centres and vertices, projected through bone.    /    Peak includes both sample types.',40,2040,'#a4bccb',23)
 fs.writeFileSync(dest+'/P4-'+motion+'.png',canvas.toBuffer('image/png'))
 let sm=createCanvas(704,725);sm.getContext('2d').drawImage(canvas,0,0,704,725);fs.writeFileSync(root+'/preview-'+motion+'.png',sm.toBuffer('image/png'))
}

