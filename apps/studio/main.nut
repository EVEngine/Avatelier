// Native model and persisted character recipe. Only commands commit changes.
// VM owns editable values, selection, navigation, pointer capture and derived bindings.
// Views read these bindings; studioView owns EVEngine graphics resources.
persist model={
 studio=null,
 committed=[]
}
persist studioView={
 roundRuns={},
 titleData=null,
 titleFont=null,
 figure=null,
 fibers=null,
 cam=null,
 probe=null,
 keyLight=null,
 fillLight=null,
 fonts=null,
 dataFont=null,
 faceFont=null,
 outfitParts=null,
 paintFigure=null,
}
persist theme={
 ink=[0.102,0.132,0.16],
 muted=[0.36,0.405,0.46],
 faint=[0.83,0.856,0.88],
 cloud=[0.941,0.949,0.956],
 paper=[1.0,1.0,1.0],
 accent=[0.913,0.24,0.136],
 hover=[0.985,0.92,0.89],
 skinChips=[[0.957,0.795,0.683],[0.845,0.626,0.478],[0.674,0.442,0.326],[0.414,0.254,0.21]],
 hairChips=[[0.122,0.104,0.098],[0.413,0.231,0.15],[0.795,0.596,0.322],[0.698,0.72,0.74],[0.6,0.216,0.14]],
 clothChips=[[0.087,0.514,0.508],[0.20,0.265,0.39],[0.766,0.255,0.20],[0.86,0.771,0.601],[0.167,0.175,0.213],[0.53,0.675,0.82]],
}
persist vm={
 renderQuality=2,
 qualityNames=["性能","均衡","高画质","极致画质"],
 skinMode=2,
 skinDebug=false,
 flexPreview=false,
 flexAngle=0.0,
 skinDt=0.016,
 contactCount=0,
 skinNames=["关","硬","中","软"],
 pointerX=-1,
 pointerY=-1,
 looks=[
 [["自然",1,1,22,0],["利落",2,0,34,0],["暖棕长发",3,1,53,76]],
 [["经典运动",2,1,5,34],["秋日暖色",3,2,3,65],["冷调",1,5,4,18]]],
 stance=0,
 opening=0.0,
 breathOn=true,
 breathPhase=0.0,
 page=0,
 turn=0.0,
 wasDown=false,
 dragId=-1,
 previousX=0,
 preview=false,
 frameNo=0,
 notice="",
 hairNames=["圆弧短发","外翘碎发","长直发","层次波浪卷"],
 hairBusy=false,
 hairPrevious=0,
 hairLast=0,
 hairStatus="",
 hairY=383,
 defaults=[0,175,0,0,0,0,0,0,0,75,1, 0,0,0,0,0,0,0,0,0,0,0, 2,1,40,48, 1,0,1,35,0],
 values=[],
 tabs=["基础体型","头部五官","头发设计","服装搭配","动作编辑"],
 pages=[[0,1,2,3,4,5,6,7,8,9,10],[11,12,13,14,15,16,17,18,19,20,21],[22,23,24,25],[26,27,28,29]],
 fabric=["松石","藏蓝","绯红","燕麦","墨黑","雾蓝"],
 fields=[
 ["性别",["男性","女性"]],["身高",150,205],["体型",-100,100],["肩宽",-100,100],["胸围",-100,100],
 ["腰围",-100,100],["髋宽",-100,100],["手臂长度",-100,100],["腿长",-100,100],["头身比",65,85],
 ["肤色",["浅杏","暖棕","蜜糖","深棕"]],
 ["眼睛",["原形","上挑","柔和","圆眼"]],["眉形",["原形","弧眉","平眉","剑眉"]],
 ["鼻子",["原形","直鼻","翘鼻","宽鼻"]],["嘴唇",["原形","唇弓","丰满","小口"]],
 ["耳朵",["原形","贴耳","小耳","长耳"]],["颧骨",-100,100],["下颌",-100,100],
 ["额头",-100,100],["鼻尖",-100,100],["下巴",-100,100],["微笑",0,100],
 ["发型",["无发","短发","侧分","长发"]],["发色",["黑","棕","金","银","红"]],["蓬松度",0,100],["长发长度",0,100],
 ["版型",["无袖","短袖","运动","长袖"]],["上衣",["松石","藏蓝","绯红","燕麦","墨黑","雾蓝"]],["下装",["松石","藏蓝","绯红","燕麦","墨黑","雾蓝"]],["宽松度",0,100],["结构",["表皮","骨骼","肌肉"]]],
 ikOn=false,
 ikRight=false,
 ikSelection=-1,
 ikLastX=0,
 ikLastY=0,
 ikNames=["骨盆","胸部","头部","左肩","左肘","左腕","左髋","左膝","左踝","右肩","右肘","右腕","右髋","右膝","右踝"],
 handSide=-1,
 previousTurn=0.0,
 jointId=-1,
 axisId=-1,
 axisStart=0,
 axisMoved=false,
 axisLabels=[["前倾","侧倾","转身"],["前弯","侧弯","扭转"],["俯仰","转头"],["抬臂","前伸","扭转"],["屈伸","旋前"],["屈伸"],["屈伸","外展","扭转"],["屈伸"],["屈伸","内翻"]],
 fingerNames=["拇指","食指","中指","无名指","小指"],
 levelNames=["根部","中节","末节"],
 painting=false,
 rigPending=false, fitTarget=-2, leavePaint=false, fitStarted=0, fitFrames=0, fitMax=0, fitLast=0, physicalMode=false, paintReady=false, paintMesh=null, partsMesh=null, wornBody=null,
 fabricId=0,
 motionId=0,
 motionTime=0.0,
 showBody=false,
 outfitId=0,
 patterns=["牛津衬衣","连衣裙","西装","连帽卫衣","双层套装"],
 outfitLabels=["基础上衣","水手百褶裙","双排扣风衣","连帽卫衣"],
 wornNames=["直立","抬手","弯腰","屈肘","连续动作"],
 motionNames=["直立","左侧弯","右侧弯","前屈","连续动作"],
 textileNames=["原画","毛衣针织","衬衣平纹","牛仔斜纹","灯芯绒"],
 roughnessVals=[0.88,0.96,0.64,0.84,0.91],
 brushVals=[42,85,100,100,15],
 brushNames=["大小","硬度","不透明度","流量","间距"],
 palette=[0xd73343,0xe98d35,0xf6cc62,0x198870,0x2464ae,0x734897,0x202634,0xffffff],
 swatch=0,
 paintDrag=-1,
 showGrid=true,
 tipId=0,
 dynamicPage=false,
 dynamicsVals=[0,0,0,0,0],
 dynamicNames=["速度缩径","渐隐","散布","大小抖动","角度抖动"],
 tipNames=["圆头","粉笔","干鬃","喷点","织纹","缝线","海绵","排刷","粗绘","水渍","飞溅"]
// Diameter, hardness, opacity, flow, spacing; speed, fade, scatter, size and angle jitter.,
 presets=[[42,100,100,100,15,0,0,0,0,0],
 [36,78,100,65,18,12,0,3,10,0],
 [44,82,100,82,8,20,0,0,0,0],
 [62,28,100,90,14,0,0,18,22,0],
 [52,90,100,90,24,0,0,0,0,0],
 [26,100,100,100,110,0,0,0,0,0],
 [44,55,100,78,30,0,0,14,20,0],
 [48,100,100,36,2,0,0,0,0,0],
 [60,100,100,48,18,0,0,2,12,6],
 [74,100,90,36,38,0,0,6,25,50],
 [80,100,100,85,45,0,0,8,22,100]],
 sampleAt=0,
 auditBuilds=0,
 auditCases=[], track={x=1066,width=173,right=1251},
 applying=false, releaseAt=0, lastTick=0, waitFrames=0, pending=false, origin=0, audit=false, pins=[], joints=[], rotation=[], images=[], hasTips=false
}

function syncValues(){
 for(local i=0;i<vm.fields.len();i++){
  local f=vm.fields[i],v=vm.values[i];
  local lo=f.len()==2?0:f[1],hi=f.len()==2?f[1].len()-1:f[2];
  if(i==22&&v>=4){
   if(!model.studio.hairReady(v)){vm.values[i]=0;vm.hairStatus="发型文件缺失";}

  }else if(v<lo||v>hi)vm.values[i]=vm.defaults[i];
  model.studio.setValue(i,vm.values[i]);
 }
}

function jointName(i){
 if(i<15)return vm.ikNames[i];
 return vm.fingerNames[(((i-15)%15)/3).tointeger()]+" "+vm.levelNames[(i-15)%3];
}
function directions(i){
 if(i<15)return vm.axisLabels[i>=9?i-6:i];
 if((i-15)%3==0)return ["弯曲","张合"];
 return ["弯曲"];
}
function chooseJoint(i){
 if(i!=vm.jointId){vm.jointId=i;vm.axisId=i>=15?0:-1;}
}
function focusHand(side){
 if(side>=0&&vm.applying)return;
 if(vm.handSide<0&&side>=0)vm.previousTurn=vm.turn;
 if(side>=0&&vm.values[30]!=0){vm.values[30]=0;rebuild();}
 vm.handSide=model.studio.handMode(side);
 vm.turn=vm.handSide<0?vm.previousTurn:0.0;
 chooseJoint(vm.handSide<0?-1:18+15*vm.handSide);
 vm.dragId=-1;vm.ikSelection=-1;
}
function updateBindings(){
 if(!vm.ikOn)return;
 foreach(key in [-2,-3,-8,-9,-10])vm.pins[key+10]=model.studio.ikState(key);
 local start=vm.handSide<0?0:15+15*vm.handSide;
 for(local i=start;i<start+15;i++){
  vm.pins[i+10]=model.studio.ikState(i);
  vm.joints[i*2]=model.studio.ikPixel(i,0,vm.turn.tofloat());
  vm.joints[i*2+1]=model.studio.ikPixel(i,1,vm.turn.tofloat());
 }
 if(vm.jointId>=0)foreach(i,label in directions(vm.jointId))
  for(local j=0;j<4;j++)vm.rotation[4*i+j]=model.studio.axisInfo(3*vm.jointId+i,j);
}
function anglePanel(){
 rect(968,72,392,748,theme.paper);
 textAt(jointName(vm.jointId),995,94,theme.ink,23);
 typeAt(vm.handSide<0?"JOINT":"HAND",1258,101,theme.muted,15);
 rounded(995,144,330,39,10,vm.axisId<0?theme.ink:theme.cloud);
 textAt(vm.handSide<0?"位置拖动":(cos(vm.turn)>0?"查看掌心":"查看手背"),1125,152,vm.axisId<0?theme.paper:theme.ink,16);
 textAt("旋转方向",997,207,theme.muted,15);
 rect(1078,218,247,1,theme.faint);
 foreach(i,label in directions(vm.jointId)){
  local id=vm.jointId*3+i,y=240+i*85;
  local lo=vm.rotation[4*i+0],hi=vm.rotation[4*i+1],v=vm.rotation[4*i+2];
  local active=vm.axisId==i,locked=vm.rotation[4*i+3]!=0;
  rounded(995,y,80,36,8,active?theme.ink:theme.cloud);
  textAt(label,1018,y+6,active?theme.paper:theme.ink,16);
  rect(1094,y+16,160,4,theme.faint);
  local pos=1094+160.0*(v-lo)/(hi-lo),zero=1094-160.0*lo/(hi-lo);
  rect(pos<zero?pos:zero,y+16,abs(pos-zero),4,active?theme.accent:theme.muted);
  dot(pos,y+18,7,active?theme.accent:theme.ink);
  typeAt(v+"",1274,y+7,theme.ink,16);textAt("度",1306,y+7,theme.muted,14);
  typeAt(lo.tostring(),1094,y+39,theme.muted,13);typeAt(hi.tostring(),1233,y+39,theme.muted,13);
  textAt(locked?"已锁定":"自动",1004,y+39,locked?theme.accent:theme.muted,13);
 }
 if(vm.handSide>=0){
  textAt("选择指节",995,418,theme.muted,15);rect(1074,429,251,1,theme.faint);
  foreach(f,name in vm.fingerNames){
   local y=456+f*46;
   textAt(name,996,y+7,theme.ink,16);
   foreach(j,title in vm.levelNames){
    local id=15+15*vm.handSide+f*3+j,x=1076+84*j;
    rounded(x,y,78,36,9,id==vm.jointId?theme.ink:inside(x,y,78,36)?theme.hover:theme.cloud);
    textAt(title,x+22,y+6,id==vm.jointId?theme.paper:vm.pins[10+(id)]?theme.accent:theme.ink,15);
   }
  }
 }else{
  rounded(995,488,330,38,9,theme.cloud);
  textAt(vm.pins[10+(vm.jointId)]?"解除固定":"固定位置",1127,495,theme.ink,16);
  textAt("选择方向后拖动关节或滑杆",996,535,theme.muted,16);
  textAt("右键滑杆可解除角度锁定",996,570,theme.muted,16);
  if(vm.jointId==5||vm.jointId==11){
   rounded(995,627,330,44,10,theme.ink);textAt("编辑手势",1127,637,theme.paper,16);
  }
 }
 rounded(995,737,155,46,10,theme.cloud);textAt("解除角度",1040,748,theme.ink,16);
 rounded(1163,737,162,46,10,theme.ink);textAt(vm.handSide>=0?"返回全身":"完成",vm.handSide>=0?1212:1227,748,theme.paper,16);
}
function changeAngle(x,y,finish){
 local id=3*vm.jointId+vm.axisId,v=vm.axisStart;
 if(vm.dragId==-5){
  local lo=model.studio.axisInfo(id,0),hi=model.studio.axisInfo(id,1);
  v=lo+((hi-lo)*(x-1094)/160.0+0.5).tointeger();
 }else{
  local dx=x-vm.ikLastX,dy=y-vm.ikLastY;
  if(!vm.axisMoved&&abs(dx)+abs(dy)<3)return;
  v+=((vm.axisId==1?dx:(abs(dx)>abs(dy)?dx:dy))*0.55).tointeger();
 }
 model.studio.setAxis(id,v,!vm.axisMoved?0:finish?2:1);
 if(!vm.axisMoved&&finish)model.studio.setAxis(id,v,2);
 vm.axisMoved=true;
}
function angleClick(x,y){
 if(y>=144&&y<184){if(vm.handSide>=0)vm.turn=cos(vm.turn)>0?3.1415926:0.0;else vm.axisId=-1;return;}
 if(y>=735&&y<=786){
  if(x<1155){
   if(vm.axisId>=0)model.studio.setAxis(3*vm.jointId+vm.axisId,0,3);
   else foreach(i,n in directions(vm.jointId))if(model.studio.axisInfo(vm.jointId*3+i,3))model.studio.setAxis(vm.jointId*3+i,0,3);
  }else if(vm.handSide>=0)focusHand(-1);else chooseJoint(-1);
  return;
 }
 foreach(i,label in directions(vm.jointId)){
  local dy=y-240-i*85;
  if(dy>=0&&dy<60){
   vm.axisId=i;
   if(x>=1080&&x<=1266){vm.dragId=-5;vm.axisMoved=false;}
   return;
  }
 }
 if(vm.handSide>=0&&x>=1076&&x<1328&&y>=456&&y<686){
  chooseJoint(15+15*vm.handSide+((y-456)/46).tointeger()*3+((x-1076)/84).tointeger());
 }
 if(vm.handSide<0&&y>=488&&y<=526){model.studio.ikAction(7,vm.jointId,0,0.0);return;}
 if(vm.handSide<0&&y>=627&&y<=671&&(vm.jointId==5||vm.jointId==11))focusHand(vm.jointId==5?0:1);
}
function handCamera(){
 local v=[];
 for(local i=0;i<9;i++)v.append(model.studio.handCamera(i,vm.turn.tofloat()));
 studioView.cam.setUp(v[6],v[7],v[8]);studioView.cam.setEye(v[0],v[1],v[2]);studioView.cam.setTarget(v[3],v[4],v[5]);
}
function fingerTest(){
 vm.frameNo++;
 if(vm.frameNo==3)toggleIK();
 if(vm.frameNo==8)focusHand(0);
 if(vm.frameNo==14||vm.frameNo==23||vm.frameNo==34||vm.frameNo==44||vm.frameNo==57||vm.frameNo==68)print("gesture capture "+vm.frameNo+" "+model.studio.capture(100+vm.frameNo)+"\n");
 if(vm.frameNo==16){
  local x=model.studio.ikPixel(18,0,vm.turn),y=model.studio.ikPixel(18,1,vm.turn);
  click(x,y);if(vm.jointId!=18||vm.dragId!=-4)throw "finger pick";
  changeAngle(x,y+98,true);vm.dragId=-1;
  if(model.studio.axisInfo(54,2)!=53)throw "finger drag";
  click(1150,32);
 }
 if(vm.frameNo==25){
  for(local i=18;i<30;i++)model.studio.setAxis(i*3,i%3==0?65:i%3==1?85:45,0);
  model.studio.setAxis(45,32,0);
  vm.turn=0.7;
 }
 if(vm.frameNo==36){
  click(1250,32);
  if(model.studio.axisInfo(54,2)!=53||model.studio.axisInfo(57,2)!=0)throw "finger reload";
  focusHand(1);
  model.studio.setAxis(33*3+1,-20,0);
  if(model.studio.axisInfo(54,2)!=53)throw "side coupling";
 }
 if(vm.frameNo==46){
  focusHand(-1);vm.turn=0.0;
  local x=model.studio.ikPixel(3,0,vm.turn),y=model.studio.ikPixel(3,1,vm.turn);
  click(x,y);model.studio.ikAction(3,x,y,vm.turn);vm.ikSelection=-1;vm.dragId=-1;
  if(vm.jointId!=3||model.studio.ikState(3))throw "select only";
  angleClick(1020,255);
  if(vm.axisId!=0)throw "shoulder axis";
  angleClick(1160,256);changeAngle(1160,256,true);vm.dragId=-1;
  if(model.studio.axisInfo(9,2)!=62)throw "manual rotation";
 }
 if(vm.frameNo==60){click(65,623);vm.values[0]=1;rebuild();focusHand(1);angleClick(1130,160);}
 if(vm.frameNo==70){
  focusHand(-1);click(161,626);focusHand(0);
  for(local i=24;i<30;i++)model.studio.setAxis(i*3,i%3==0?63:i%3==1?79:38,0);
  model.studio.setAxis(45,38,0);model.studio.setAxis(55,17,0);model.studio.setAxis(64,-8,0);
  vm.turn=0.25;
 }
 if(vm.frameNo==76)model.studio.capture(176);
 if(vm.frameNo==78){print("Studio fingers OK\n");eve.bootBench<-true;}
}

function toggleIK(background=false){
 if(vm.handSide>=0)focusHand(-1);
 chooseJoint(-1);
 vm.ikOn=model.studio.ikAction(0,0,0,vm.turn.tofloat())!=0;
 vm.dragId=-1;vm.ikSelection=-1;
 if(vm.ikOn){vm.page=0;vm.values[30]=0;}
 if(background&&vm.values[30]==model.committed[30]){
  syncValues();
  if(model.studio.queueBuild()){vm.rigPending=true;vm.pending=true;vm.applying=true;return;}
 }
 rebuild();
}
function ikTools(){
 if(vm.handSide<0&&vm.values[30]==0){
  rounded(32,248,232,42,12,theme.paper);
  textAt("皮肤",45,258,theme.ink,16);
  foreach(i,s in vm.skinNames)tag(s,92+i*43,251,43,vm.skinMode==i);
  rounded(32,295,170,36,10,vm.skinDebug?theme.ink:theme.paper);
  if(vm.values[0]!=0)tag("重力",207,295,57,model.studio.gravityEnabled());
  textAt("显示接触  "+vm.contactCount,46,302,vm.skinDebug?theme.paper:theme.ink,15);
  if(!vm.ikOn){
   rounded(32,339,170,36,10,vm.flexPreview?theme.ink:theme.paper);
   textAt(vm.flexPreview?"放下手臂":"屈肘预览",46,346,vm.flexPreview?theme.paper:theme.ink,15);
  }
 }
 local hot=inside(32,525,178,48);
 rounded(32,525,178,48,12,vm.ikOn?theme.ink:hot?theme.hover:theme.paper);
 dot(53,549,5,vm.ikOn?[0.24,0.86,0.64]:theme.accent);
 textAt(vm.ikOn?"退出自动摆姿":"自动摆姿",71,537,vm.ikOn?theme.paper:theme.ink,17);
 if(!vm.ikOn)return;
 if(vm.handSide<0&&vm.values[30]==0){
  rounded(146,339,106,36,10,inside(146,339,106,36)?theme.hover:theme.paper);
  textAt("按腹预览",166,346,theme.ink,15);
 }
 rounded(32,606,184,42,12,theme.paper);
 textAt("撤销",61,615,inside(32,606,92,42)?theme.accent:theme.ink,16);
 rect(124,616,1,22,theme.faint);
 textAt("复位",153,615,inside(124,606,92,42)?theme.accent:theme.ink,16);
 rounded(32,387,196,46,12,theme.paper);
 foreach(i,s in ["左手","右手"]){
  local x=36+i*95;
  rounded(x,391,93,38,9,vm.handSide==i?theme.ink:inside(x,391,93,38)?theme.cloud:theme.paper);
  textAt(s,x+30,398,vm.handSide==i?theme.paper:theme.ink,16);
 }
 textAt(vm.handSide>=0?"拖动指节弯曲":vm.axisId>=0?"拖动关节旋转":"拖动关节固定",34,664,theme.ink,16);
 textAt(vm.handSide>=0?"右键解除角度":"右键解除固定",34,689,theme.muted,16);
 typeAt(vm.pins[10+(-2)]?"VULKAN   /   SMPL-IK":"AUTOPOSE   /   IK",34,486,theme.ink,15);
 local error=vm.pins[10+(-3)];
 local worst=vm.pins[10+(-8)],correction=vm.pins[10+(-9)];
 if(error>=5&&worst>=0)textAt(vm.ikNames[worst]+" IK "+error+" mm",34,454,theme.accent,15);
 if(vm.pins[10+(-10)]&&vm.handSide<0)textAt(vm.pins[10+(-10)]==2?"接触约束 IK":"接触限制",34,345,theme.accent,15);
 else if(correction>0&&vm.handSide<0)textAt("接触 "+correction+" mm",34,345,theme.muted,15);
 local first=vm.handSide<0?0:15+15*vm.handSide;
 local nearId=-1,best=225;
 for(local i=first;i<first+15;i++){
  local x=vm.joints[2*i+0],y=vm.joints[2*i+1];
  local dx=x-vm.pointerX,dy=y-vm.pointerY,r=dx*dx+dy*dy;
  if(r<best){nearId=i;best=r;}
 }
 if(vm.ikSelection>=0)nearId=vm.ikSelection;
 for(local i=first;i<first+15;i++){
  local x=vm.joints[2*i+0],y=vm.joints[2*i+1];
  if(y<81||y>735||x>954||x<10)continue;
  local chosen=i==nearId||i==vm.jointId,pinned=vm.pins[10+(i)]!=0;
  local fill=pinned?[0.05,0.37,0.94]:[0.04,0.68,0.46];
  if(i==vm.jointId)fill=theme.accent;
  dot(x,y,chosen?11:8,theme.ink);dot(x,y,chosen?9:7,theme.paper);dot(x,y,chosen?7:5,fill);
 }
 if(nearId>=0){
  local x=vm.joints[2*nearId+0],y=vm.joints[2*nearId+1];
  rounded(x+16,y-16,vm.handSide<0?62:121,32,8,theme.ink);textAt(jointName(nearId),x+32,y-11,theme.paper,15);
 }
}
function ikTest(){
 vm.frameNo++;
 if(vm.frameNo==4)toggleIK();
 if(vm.frameNo==12||vm.frameNo==26||vm.frameNo==39||vm.frameNo==52||vm.frameNo==65||vm.frameNo==80)
  print("ik capture "+vm.frameNo+" "+model.studio.capture(vm.frameNo)+"\n");
 if(vm.frameNo==14||vm.frameNo==41){
  local k=vm.frameNo==14?5:14;
  local x=model.studio.ikPixel(k,0,vm.turn.tofloat()),y=model.studio.ikPixel(k,1,vm.turn.tofloat());
  click(x,y);
  if(vm.ikSelection!=k)throw "IK pick failed";
  vm.ikLastX=x;vm.ikLastY=y;
 }
 if(vm.frameNo>=15&&vm.frameNo<=22){
  model.studio.ikAction(vm.frameNo==22?3:2,vm.ikLastX+(vm.frameNo-14)*8,vm.ikLastY-(vm.frameNo-14)*23,vm.turn.tofloat());
  if(vm.frameNo==22){vm.ikSelection=-1;vm.dragId=-1;}
 }
 if(vm.frameNo==28){click(1150,32);vm.turn=1.12;}
 if(vm.frameNo==42){model.studio.ikAction(3,vm.ikLastX-67,vm.ikLastY-65,vm.turn.tofloat());vm.ikSelection=-1;vm.dragId=-1;}
 if(vm.frameNo==54){click(60,625);vm.turn=0;click(160,625);click(1250,30);if(!model.studio.ikState(5)||model.studio.ikState(14))throw "IK reload";}
 if(vm.frameNo==67){vm.values[0]=1;vm.values[1]=166;rebuild();}
 if(vm.frameNo==82){
  local x=model.studio.ikPixel(5,0,0.0),y=model.studio.ikPixel(5,1,0.0);
  model.studio.ikAction(4,x,y,0.0);
  if(model.studio.ikState(5))throw "unpin";
  click(60,625);if(!model.studio.ikState(5))throw "undo";
  click(160,625);if(model.studio.ikState(5))throw "reset";
  toggleIK();if(model.studio.ikState(-1))throw "mode";
 }
 if(vm.frameNo==83){print("Studio IK OK\n");eve.bootBench<-true;}
}

function animatePose(dt){
 if(vm.ikOn)return;
 local goal=vm.flexPreview?2.66:0.0,increment=dt*3.0;
 vm.flexAngle+=goal-vm.flexAngle>increment?increment:goal-vm.flexAngle< -increment?-increment:goal-vm.flexAngle;
 model.studio.flexElbows(vm.flexAngle.tofloat());
 // Move through the neutral arm span without snapping when reversing.
 local delta=vm.stance-vm.opening,step=dt*2.8;
 vm.opening+=delta>step?step:delta< -step?-step:delta;
 if(vm.breathOn)vm.breathPhase=(vm.breathPhase+dt*1.4959965);
 if(vm.breathPhase>6.2831853)vm.breathPhase-=6.2831853;
 local chest=0.5-0.5*cos(vm.breathPhase+0.15*sin(vm.breathPhase));
 local belly=0.5-0.5*cos(vm.breathPhase-0.34);
 model.studio.animate(vm.opening.tofloat(),chest.tofloat(),belly.tofloat());
}
function submitSlider(){
 local changed=vm.rigPending;
 foreach(i,v in vm.values)if(model.committed[i]!=v){changed=true;break;}
 if(!changed){
  syncValues();model.studio.cancelBuild();model.studio.previewValue(-1,0);
  vm.applying=false;vm.pending=false;return;
 }
 syncValues();
 model.studio.poseOptions(vm.stance,vm.breathOn?1:0);
 if(!model.studio.queueBuild()){rebuild();return;}
 vm.applying=true;vm.pending=true;
}
function requestFit(id,leave=false){
 syncValues();
 if(!model.studio.queueWear(id)){vm.notice="失败";return;}
 vm.rigPending=false;vm.fitTarget=id;vm.leavePaint=leave;
 vm.applying=true;vm.pending=true;vm.notice="更新中";
 vm.fitStarted=model.studio.micros();vm.fitLast=vm.fitStarted;vm.fitFrames=0;vm.fitMax=0;
}
function finishFit(state){
 local target=vm.fitTarget;
 vm.fitTarget=-2;vm.applying=false;vm.pending=false;
 if(state<0){vm.notice="失败";vm.leavePaint=false;return;}
 vm.notice="";vm.showBody=target>=0;
 vm.outfitId=target>=0?target:0;
 vm.paintMesh=model.studio.paintMesh();
 model.committed=clone vm.values;
 if(vm.leavePaint){
  vm.painting=false;vm.partsMesh=null;vm.leavePaint=false;
  vm.motionId=0;vm.turn=0.0;animatePose(0.0);
 }else changeFabric(vm.fabricId);
 if(vm.preview)print("FITREADY "+target+" "+(model.studio.micros()-vm.fitStarted)+" "+vm.fitFrames+" "+vm.fitMax+"\n");
}
function pollSlider(){
 if(vm.dragId>=0)return;
 // Reap superseded jobs even when returning to the already displayed value.
 local state=model.studio.pollBuild();
 if(!vm.applying)return;
 if(vm.fitTarget!=-2){
  local now=model.studio.micros(),elapsed=now-vm.fitLast;
  vm.fitLast=now;vm.fitFrames++;if(elapsed>vm.fitMax)vm.fitMax=elapsed;
  if(state!=0)finishFit(state);
  return;
 }
 if(state<0){rebuild();return;}
 if(state==0)return;
 vm.rigPending=false;vm.applying=false;vm.pending=false;
 model.committed=clone vm.values;
 animatePose(0.0);
}
function rebuild(){
 vm.rigPending=false;vm.applying=false;
 model.studio.previewValue(-1,0);
 vm.pending=false;

 model.studio.poseOptions(vm.stance,vm.breathOn?1:0);
 syncValues();
 model.studio.build();
 model.committed=clone vm.values;
 animatePose(0.0);
}
persist motionUI={
 frame=0,count=90,clock=0.0,playing=false,loop=true,speed=1,drag=0,selected=11,
 busy=false,source="挥手示例",status="拖动时间线预览动作",preset=0,length=1,quality=1,
 dirty=false,confirm=-1,oldIK=false,test=0,tick=0,typing=false,
 channels=["骨盆转向","骨盆前倾","骨盆侧倾","脊柱转向","脊柱前倾","脊柱侧倾","头部转向","头部俯仰",
 "左臂抬起","左臂前伸","左肘弯曲","左腿外展","左髋弯曲","左膝弯曲","左踝弯曲",
 "右臂抬起","右臂前伸","右肘弯曲","右腿外展","右髋弯曲","右膝弯曲","右踝弯曲"],
 presets=["行走","奔跑","挥手","跳跃"],speeds=["0.5x","1.0x","2.0x"]
}
function mc(op,a=0,b=0){return model.studio.motion(op,a,b);}
function motionSeek(frame){
 local m=motionUI;
 m.frame=frame<0?0:(frame>=m.count?m.count-1:frame);
 if(mc(1,m.frame)<0)m.status="预览失败";
}
function motionLoad(n,label){
 local m=motionUI;
 if(n<2){m.status="未找到可用的动作文件";return;}
 m.dirty=false;m.playing=false;m.clock=0.0;m.count=n;m.source=label;m.status="动作已载入";
 motionSeek(0);
}
function motionDrag(x){
 local m=motionUI;
 if(m.drag==1){
  local k=(x-54)/860.0;
  motionSeek((k*(m.count-1)+0.5).tointeger());
 }
 if(m.drag==2){
  local d=((x-1164)*90.0/146).tointeger();
  d=d< -90?-90:(d>90?90:d);
  mc(5,m.selected,m.frame*1000+180+d);m.dirty=true;
  motionSeek(m.frame);
 }
 if(m.drag==3){vm.turn-=(x-vm.previousX)*0.012;vm.previousX=x;}
}
function motionReplace(action){
 local m=motionUI;
 if(m.busy)return;
 if(m.dirty&&m.confirm!=action){m.confirm=action;m.status="再点一次替换未导出的编辑";return;}
 m.confirm=-1;m.playing=false;
 if(action==10){
  m.busy=mc(10,[30,90,150][m.length],m.quality==0?4:20)==1;
  m.status=m.busy?"正在生成动作":"生成失败";
 }else motionLoad(mc(action),action==9?"最近生成":"导入动作");
}
function motionClick(x,y){
 if(qualityClick(x,y))return;
 local m=motionUI;
 if(m.typing){m.typing=false;mc(20);}
 if(y<72){
  if(x>=334&&x<1084){selectTab(((x-334)/150).tointeger());return;}
  if(x>=1100&&x<1206){motionReplace(14);return;}
  if(x>=1214&&x<1326){
   local result=mc(8);
   if(result>0){m.status=result==1?"已导出并复制文件路径":"已导出";m.dirty=false;}else m.status="导出失败";
  }
  return;
 }
 if(x<968){
  if(y<627){
   if(y>=98&&y<138&&x>=748&&x<932){vm.turn=x<840?0.0:1.57;return;}
   m.drag=3;vm.previousX=x;return;
  }
  if(y>=696&&x>=34&&x<=935){m.playing=false;m.drag=1;motionDrag(x);return;}
  if(y<646||y>=686)return;
  if(x>=44&&x<88){m.playing=false;motionSeek(m.frame-1);}
  else if(x>=96&&x<183){m.playing=!m.playing;if(m.playing&&m.frame==m.count-1)motionSeek(0);}
  else if(x>=191&&x<235){m.playing=false;motionSeek(m.frame+1);}
  else if(x>=729&&x<813)m.speed=(m.speed+1)%3;
  else if(x>=822&&x<924)m.loop=!m.loop;
  return;
 }
 if(x<994||x>=1334)return;
 if(y>=148&&y<190){mc(12,((x-994)/85).tointeger());m.preset=((x-994)/85).tointeger();return;}
 if(y>=198&&y<244){
  if(x<1272){m.typing=true;mc(20,1);m.status="输入英文提示词  回车完成";return;}
  if(mc(13)==1){m.preset=-1;m.status="已粘贴提示词";}else m.status="请复制英文提示词";
  return;
 }
 if(y>=260&&y<296&&x>=1100){m.length=((x-1100)/78).tointeger();return;}
 if(y>=306&&y<342&&x>=1100){m.quality=x<1217?0:1;return;}
 if(y>=360&&y<407){motionReplace(10);return;}
 if(y>=416&&y<454){motionReplace(9);return;}
 if(y>=499&&y<541){
  m.selected=3+(m.selected-3+(x<1164?21:1))%22;return;
 }
 if(m.busy)return;
 if(y>=582&&y<627){m.confirm=-1;m.playing=false;mc(4);m.drag=2;motionDrag(x);m.status="当前帧已写入偏移";return;}
 if(y>=640&&y<680){
  m.confirm=-1;m.playing=false;
  if(x<1164){mc(4);mc(5,m.selected,m.frame*1000+180+mc(2,m.selected,m.frame));m.status="已添加关键帧";}
  else if(mc(3,m.selected,m.frame)){mc(6,m.selected,m.frame);m.status="已删除关键帧";}
  else return;
  m.dirty=true;motionSeek(m.frame);return;
 }
 if(y>=690&&y<730){
  if(x<1164){
   if(mc(7)){m.dirty=true;m.status="已撤销";motionSeek(m.frame);}else m.status="没有可撤销的编辑";
  }else{m.playing=false;motionSeek(0);}
 }
}
function motionTick(dt){
 local m=motionUI;
 local key=mc(21);
 if(key==1)motionClick(133,655);
 if(key==2)motionClick(59,655);
 if(key==3)motionClick(204,655);
 if(key==4){m.typing=false;m.status="提示词已更新";}
 if(key==5)motionClick(1300,220);
 if(key==6)m.preset=-1;
 if(m.busy){
  local n=mc(11);
  if(n!=0){m.busy=false;if(n<0)m.status="生成失败 请检查模型";else{motionLoad(n,"生成动作");m.playing=true;}}
 }
 if(m.playing){
  m.clock+=dt*30.0*[0.5,1.0,2.0][m.speed];
  local step=m.clock.tointeger();m.clock-=step;
  if(step>0){
   local f=m.frame+step;
   if(f>=m.count&&!m.loop){f=m.count-1;m.playing=false;}
   motionSeek(f%m.count);
  }
 }
}
function motionButton(label,x,y,w,active=false,accent=false){
 local hot=inside(x,y,w,36);
 rounded(x,y,w,36,8,accent?theme.accent:(active?theme.ink:(hot?theme.hover:theme.cloud)));
 textAt(label,x+(w-label.len()*5)/2,y+7,active||accent?theme.paper:theme.ink,15);
}
function motionPanel(){
 local m=motionUI;
 local ink=theme.ink,muted=theme.muted,accent=theme.accent,paper=theme.paper;
 rect(968,72,392,748,paper);
 textAt("动作生成",994,95,ink,23);typeAt("KIMODO",1261,103,muted,15);
 foreach(i,t in m.presets)motionButton(t,994+i*85,149,81,m.preset==i);
 rounded(994,198,336,46,8,m.typing?theme.hover:theme.cloud);
 if(m.typing)rect(1006,237,252,2,accent);
 typeAt(model.studio.motionTitle(),1006,211,ink,15);textAt("粘贴",1285,209,muted,14);
 textAt("时长",995,266,muted);textAt("采样",995,312,muted);
 foreach(i,t in ["一秒","三秒","五秒"])motionButton(t,1100+78*i,260,74,m.length==i);
 motionButton("快速",1100,306,113,m.quality==0);motionButton("精细",1217,306,113,m.quality==1);
 rounded(994,360,336,47,10,m.busy?muted:accent);
 textAt(m.busy?"正在生成动作":"生成新动作",1116,370,paper,18);
 motionButton("载入最近的 MCP 动作",994,416,336);
 rect(994,465,336,1,theme.faint);
 textAt("关节调整",994,476,ink,17);
 typeAt(mc(18,m.selected)+(mc(18,m.selected)==1?" KEY":" KEYS"),1254,477,muted,14);
 rounded(994,503,336,38,8,theme.cloud);
 typeAt("-",1012,508,ink,21);textAt(m.channels[m.selected-3],1128,510,ink,16);typeAt("+",1302,509,ink,20);
 local d=mc(2,m.selected,m.frame);
 textAt("偏移角度",995,556,muted,15);typeAt((d>0?"+":"")+d+" deg",1255,554,ink,18);
 rect(1018,602,292,4,theme.faint);rect(1163,596,2,16,muted);
 local knob=1164+d*146/90;
 rect(d<0?knob:1164,602,d<0?1164-knob:knob-1164,4,accent);
 dot(knob,604,9,accent);dot(knob,604,4,paper);
 motionButton("添加关键帧",994,642,165,true);motionButton("删除关键帧",1166,642,164);
 motionButton("撤销",994,691,165);motionButton("回到开头",1166,691,164);
 dot(1003,769,4,accent);textAt(m.status,1017,756,muted,15);
 rounded(34,99,194,65,11,paper);
 typeAt("MOTION  /  30 FPS",50,109,muted,13);textAt(m.source+(m.dirty?"  +":""),49,128,ink,18);
 motionButton("正面",748,99,85,vm.turn==0.0);motionButton("侧面",840,99,85,vm.turn==1.57);
 rounded(26,627,915,173,16,paper);
 rounded(44,646,44,36,8,theme.cloud);rect(59,657,2,14,ink);
 for(local j=0;j<9;j++)rect(62+j,663-j*0.75,1,2+j*1.5,ink);
 motionButton(m.playing?"暂停":"播放",96,646,87,true);
 rounded(191,646,44,36,8,theme.cloud);rect(218,657,2,14,ink);
 for(local j=0;j<9;j++)rect(216-j,663-j*0.75,1,2+j*1.5,ink);
 typeAt((m.frame+1)+" / "+m.count,258,651,ink,20);
 textAt(m.channels[m.selected-3],425,653,muted,15);
 typeAt(mc(16,m.selected,m.frame)+" deg",511,652,ink,17);
 rounded(729,646,84,36,8,theme.cloud);typeAt(m.speeds[m.speed],753,653,ink,16);
 motionButton("循环",822,646,102,m.loop);
 local track=m.selected;
 for(local i=0;i<=10;i++){
  local x=54+i*86;
  rect(x,701,1,i%2==0?79:9,theme.faint);
  if(i%2==0)typeAt(""+(1+((m.count-1)*i/10).tointeger()),x-4,684,muted,12);
 }
 local prev=0,lo=1000000,hi= -1000000,samples=[];
 for(local i=0;i<=215;i++){
  local f=((m.count-1)*i/215).tointeger(),v=mc(16,track,f);
  samples.append(v);if(v<lo)lo=v;if(v>hi)hi=v;
 }
 local span=hi-lo<12?12:hi-lo;
 foreach(i,v in samples){
  local y=741-(v-(hi+lo)*0.5)*49.0/span;
  if(i>0)rect(50+i*4,y<prev?y:prev,4,(y<prev?prev-y:y-prev)+2,ink);
  prev=y;
 }
 rect(54,776,860,1,theme.faint);
 local k=mc(19,track,0);
 while(k>=0){
  local x=54+k*860.0/(m.count-1);
  for(local j=0;j<6;j++)rect(x-j,771+j,1+j*2,11-j*2,accent);
  k=mc(19,track,k+1);
 }
 local cursor=54+m.frame*860.0/(m.count-1);
 rect(cursor-1,703,2,80,accent);rounded(cursor-5,700,10,9,3,accent);
}
function selectTab(i){
 if(vm.page==4){
  if(i==4)return;
  motionUI.playing=false;motionUI.typing=false;motionUI.drag=0;mc(15);
  if(!motionUI.oldIK)toggleIK();
 }
 if(vm.handSide>=0)focusHand(-1);chooseJoint(-1);
 if(i==4){
  motionUI.oldIK=vm.ikOn;
  if(!vm.ikOn)toggleIK();
  vm.page=4;vm.turn=0.0;vm.dragId=-1;
  motionUI.count=mc(0);motionSeek(motionUI.frame);return;
 }
 if(vm.ikOn&&(i==1||i==2))toggleIK();
 vm.page=i;vm.turn=0.0;vm.notice="";
 if(vm.values[30]!=0){vm.values[30]=0;rebuild();}
}
// Capture the studio lights once, without baking the current pose into reflections.
function studioEnvironment(){
 if(studioView.probe!=null)return true;
 local probe=gfx.newReflectionProbeCapture();
 if(probe==null)return false;
 probe.configure(0.0,1.0,0.0,64,0.1,30.0);
 local faces=[[0.52,0.61,0.78],[1.35,1.16,0.98],[1.18,1.23,1.32],
              [0.12,0.13,0.16],[0.68,0.72,0.78],[0.41,0.45,0.54]];
 foreach(i,c in faces)probe.setSkyFaceColor(i,c[0],c[1],c[2]);
 probe.setCaptureMask(0);
 probe.requestCapture();
 for(local i=0;i<24;i++)if(probe.update(6))break;
 if(!probe.isCaptureComplete()||!probe.stageCapturedFaces()||!probe.filterAndPublish(64))return false;
 local cube=probe.getActiveCubemap();
 if(cube==null)return false;
 studioView.cam.setEnvMap(cube);
 studioView.probe=probe;
 return true;
}

function setStudioQuality(level){
 local rc=gfx.getRenderControl(),lit=level>0,high=level>=2;
 // Hybrid lighting forces MSAA off and bypasses forward material shading.
 rc.setLightingMode("forwardPlus");
 // Disable the chain first: it also resets TAA, SSR and RTGI.
 rc.disable("reflectionChain");
 rc.disable("ssr");
 rc.disable("rtgi");
 rc.enable("aa");
 if(high)rc.enable("taa");else rc.disable("taa");
 if(level==1)rc.enable("msaa");else rc.disable("msaa");
 foreach(feature in ["shadow","ao","gi"]){
  if(lit)rc.enable(feature);else rc.disable(feature);
 }
 if(high)rc.enable("contactShadow");else rc.disable("contactShadow");
 rc.setPostProcessQuality(high?"high":(lit?"medium":"low"));
 if(level==3)rc.enable("reflectionChain");

 studioView.keyLight.setCastShadow(lit);
 if(lit){
  gfx.setShadowSchemeDirectionalMapSize(high?4096:2048);
  gfx.setShadowSchemeDirectionalMaxDistance(12.0);
  studioView.keyLight.setShadowMethod("csm");
  studioView.keyLight.setShadowStrength(0.78);
  studioView.keyLight.setShadowBias(high?0.00035:0.0008);
 }
 local ibl=false;
 if(high){
  try{ibl=studioEnvironment();}
  catch(error){print("Studio HDR environment unavailable: "+error+"\n");}
 }
 studioView.cam.setEnvIntensity(ibl?0.42:0.0);
 if(ibl)studioView.cam.setAmbient(0.23,0.25,0.28);
 else studioView.cam.setAmbient(0.32,0.34,0.38);
 model.studio.surfaceQuality(studioView.figure,high);
 vm.renderQuality=level;
}

function qualityClick(x,y){
 if(x<233||x>=331||y<16||y>=56)return false;
 setStudioQuality((vm.renderQuality+1)%4);
 return true;
}

eve_init=function(){
 vm.pins=array(55,0);vm.joints=array(90,0);vm.rotation=array(12,0);
 gfx.setBackgroundColor(0.753,0.799,0.823,1.0);
 model.studio=eve.AtelierStudio();vm.preview=model.studio.init()!=0;vm.audit=model.studio.auditUI();vm.hairLast=model.studio.hairLatest();
 vm.physicalMode=!vm.preview||model.studio.input(82)!=0||vm.audit==7;
 if(vm.audit){
  foreach(page,ids in vm.pages)foreach(id in ids)
   if(vm.fields[id].len()==3)vm.auditCases.append([page,id]);
 }
 vm.values=clone vm.defaults;
 studioView.cam=eve.Camera3D();studioView.cam.setUp(0.0,1.0,0.0);studioView.cam.setFov(28.0);
 studioView.cam.setAmbient(0.32,0.34,0.38);studioView.cam.setActive(true);
 studioView.keyLight=eve.Light3D();studioView.keyLight.setType("dir");studioView.keyLight.setDirection(-0.55,0.8,0.9);studioView.keyLight.setColor(1.7,1.58,1.44,1.0);
 studioView.fillLight=eve.Light3D();studioView.fillLight.setType("dir");studioView.fillLight.setDirection(0.7,0.5,-0.6);studioView.fillLight.setColor(0.8,0.95,1.2,1.0);
 studioView.fibers=eve.Renderable3D();studioView.fibers.setVisible(false);
 studioView.figure=eve.Renderable3D();studioView.figure.setMetallic(0.0);studioView.figure.setRoughness(0.68);studioView.figure.setTint(1.0,1.0,1.0,1.0);
 studioView.cam.setClipPlanes(0.02,24.0);
 setStudioQuality(vm.renderQuality);
 studioView.fonts=eve.Font();studioView.dataFont=studioView.fonts.newFontDataFromFile("studio.ttc",42);
 local letters=" ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789/.-:+[]()%!?=,_'人物工作台保存读取本页重置当前已配置失败拖动旋转正面背侧视图部位厘米身高比例长度造型联动仅用于预览切换内层独立编辑全局体头发衣服选择色彩可调节视角关闭返回自动";
 foreach(t in vm.tabs)letters+=t;
 foreach(t in vm.qualityNames)letters+=t;
 letters+="输入英文提示词回车完成已更新";
 letters+="挥手示例拖动时间线预览作骨盆转向前倾侧脊柱头部俯仰左臂抬起伸肘弯曲腿外展髋膝踝右行走奔跑跳跃失败未找到可用的文件已载入再点一次替换导出编辑正在生成最近并复制路径粘贴提词请英当帧写偏移添加关键删除撤销没有检查模型长采样秒三五快速精细新节调整角度回开面暂停播放循环";
 motionUI.test=mc(17);
 foreach(f in vm.fields){letters+=f[0];if(f.len()==2)foreach(s in f[1])letters+=s;}
 foreach(s in vm.ikNames)letters+=s;
 foreach(row in vm.axisLabels)foreach(name in row)letters+=name;
 foreach(name in vm.fingerNames)letters+=name;
 foreach(name in vm.levelNames)letters+=name;
 letters+="松开应用更新中";
 letters+="查看掌心手背左右手弯曲张合选择指节位置拖动旋转方向度已锁定自动返回全身后关或滑杆右键可解除角编辑势完成";
 letters+="退出自动摆姿撤销复位拖动关节固定右键解除姿势站立展开平举呼吸暂停继续";
 letters+="基础设定身体比例轮廓细节发型参数服装搭配快捷预设重置本页保存打开角色模板版型显示正侧背面长度可用当前自然利落夜色秋日运动经典冷调暖发灰浅米男女肤色色卡已读取拖动旋转上衣下装轮廓特征颜色";
 letters+="重力皮肤硬中软接触显示关放下手臂屈肘预览限制约束按腹";
 foreach(name in vm.hairNames)letters+=name;
 letters+="HairDeck生成新发型中最近缺少模型文件失败完成使用已保存尚未";
 letters+="牛津衬衣连衣裙西装双层套装拼缝背心原型基础上衣水手百褶裙双排扣风连帽卫衣单独角色试穿抬手弯腰屈肘直立左右侧弯前屈连续动作人物姿态查看衣服请重打包布料原画毛衣针织衬平纹牛仔斜灯芯绒导出材质排刷粗绘水渍飞溅动力学基础笔尖圆头粉笔干鬃喷点织纹缝线海绵速度缩径渐隐散布大小抖动角度显示隐藏网格服装绘制缺少裁片硬圆柔圆橡皮白色展开贴图撤销重做完成大小度不透明流量间距x";
 studioView.faceFont=gfx.newFont(studioView.dataFont,letters);
 studioView.titleData=studioView.fonts.newFontDataFromFile("title.ttf",38);
 studioView.titleFont=gfx.newFont(studioView.titleData," ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789/.-:+()%");
 if(!vm.preview&&(model.studio.ikState(-5)||model.studio.ikState(-6)))toggleIK();else rebuild();
};
function rowY(i){
 if(vm.page==0)return 160+i*48+(i>=2?41:0)+(i==10?4:0);
 if(vm.page==1)return 160+i*48+(i>=5?41:0);
 if(vm.page==2)return 155+i*55;
 return 176+i*82;
}
function optionWidth(f){return 256.0/f[1].len();}
function updateSlider(id,x){
 local field=vm.fields[id],t=(x-vm.track.x)/vm.track.width.tofloat();
 if(t<0)t=0;if(t>1)t=1;
 vm.values[id]=field[1]+(t*(field[2]-field[1])+0.5).tointeger();
}

function chooseTip(id){
 vm.tipId=id;
 for(local k=0;k<5;k++){
  vm.brushVals[k]=vm.presets[id][k];
  vm.dynamicsVals[k]=vm.presets[id][k+5];
 }
}

function fitStep(dt){
 local forward=0.0,lift=1.0,elbow=0.0;
 if(vm.motionId==1)lift=2.78;
 if(vm.motionId==2)forward=0.58;
 if(vm.motionId==3)elbow=1.22;
 if(vm.motionId==4){
  vm.motionTime+=dt;
  local a=vm.motionTime*1.3;
  lift+=1.78*pow(0.5+0.5*cos(a),6.0);
  forward=0.58*pow(0.5+0.5*cos(a-2.0944),6.0);
  elbow=1.22*pow(0.5+0.5*cos(a-4.1888),6.0);
 }
 model.studio.simulate(0.0,forward,lift,elbow,dt.tofloat());
}
function outfitTint(){
 local gain=vm.fabricId==0?1.0:0.42;
 if(vm.outfitId==1)studioView.paintFigure.setTint(0.84,0.84,0.78,1.0);
 else if(vm.outfitId==2)studioView.paintFigure.setTint(0.56,0.24,0.08,1.0);
 else if(vm.outfitId==3)studioView.paintFigure.setTint(0.024,0.23,0.19,1.0);
 else studioView.paintFigure.setTint(gain,gain,gain,1.0);
}
function physical(){return vm.physicalMode;}
function selectOutfit(id){
 if(physical()){
  if(vm.fitTarget!=id&&(!vm.showBody||id!=vm.outfitId||vm.applying))requestFit(id);
  return;
 }
 vm.outfitId=id;
 if(id==0){
  model.studio.clearOutfit();
  vm.partsMesh=null;
  return;
 }
 vm.partsMesh=model.studio.dressUp(id);
}
function bindOutfit(){
 studioView.figure.setVisible(!vm.painting||vm.showBody);
 if(studioView.outfitParts!=null)studioView.outfitParts.setVisible(vm.painting&&vm.partsMesh!=null);
 if(studioView.paintFigure!=null)studioView.paintFigure.setVisible(vm.painting);
 if(!vm.painting)return;
 if(vm.showBody)studioView.figure.setMesh(model.studio.displayMesh());
 if(studioView.paintFigure==null){
  studioView.paintFigure=eve.Renderable3D();
  studioView.paintFigure.setMetallic(0.0);
 }
 studioView.paintFigure.setMesh(vm.paintMesh);
 studioView.paintFigure.setTexture(model.studio.atlas(vm.fabricId==0?0:3));
 studioView.paintFigure.setNormalTexture(model.studio.atlas(4));
 outfitTint();
 studioView.paintFigure.setRoughness(vm.roughnessVals[vm.fabricId]);
 if(vm.partsMesh==null)return;
 if(studioView.outfitParts==null){
  studioView.outfitParts=eve.Renderable3D();studioView.outfitParts.setMetallic(0.0);studioView.outfitParts.setRoughness(0.8);
  studioView.outfitParts.setTint(0.68,0.68,0.68,1.0);
 }
 studioView.outfitParts.setMesh(vm.partsMesh);
 studioView.outfitParts.setTexture(model.studio.trimPalette());
}
function tryOn(on){
 if(physical()){
  vm.motionId=0;vm.motionTime=0.0;vm.turn=0.0;
  local sample=model.studio.input(82);
  requestFit(on?(sample>0&&sample<=5?sample-1:vm.outfitId):-1);
  return;
 }
 selectOutfit(0);
 vm.showBody=on;vm.motionId=0;vm.motionTime=0.0;vm.turn=0.0;
 vm.wornBody=model.studio.wear(on);
 if(on){vm.paintMesh=model.studio.wornMesh();fitStep(0.016);}
 else {vm.paintMesh=model.studio.garment();vm.outfitId=0;changeFabric(vm.fabricId);}
}
function openPaint(){
 if(vm.applying&&!physical())rebuild();
 if(!vm.paintReady){
  local mesh=model.studio.garment();
  if(mesh==null){vm.notice="缺少裁片";return;}
  vm.paintMesh=mesh;vm.paintReady=true;
 }
 vm.painting=true;vm.turn=0.0;vm.notice="";
 if(!vm.preview)tryOn(true);
}
function applyMotion(id){
 if(vm.showBody){vm.motionId=id;return;}
 local side=0.0,forward=0.0;
 if(id==1)side=0.36;
 if(id==2)side=-0.36;
 if(id==3)forward=0.52;
 if(id==4){side=0.36*sin(vm.motionTime);forward=0.42*(1.0-cos(2.0*vm.motionTime))*0.5;}
 if(model.studio.bend(side,forward))vm.motionId=id;
 else{vm.notice="请重打包";vm.motionId=0;}
}
function changeFabric(id){
 if(!model.studio.setFabric(id)){vm.notice="失败";return;}
 vm.fabricId=id;
 if(vm.motionId!=0)applyMotion(vm.motionId);
}
function brushMin(i){return vm.dynamicPage||i==1?0:1;}
function brushMax(i){return vm.dynamicPage?100:i==0?180:i==4?200:100;}
function paintUpdate(x,y,down){
 local start=down&&!vm.wasDown;
 if(!down)vm.paintDrag=-1;
 if(start){
  vm.notice="";
  if(y>=18&&y<56){
   if(x>=24&&x<144&&physical()){
    vm.wasDown=true;
    if(vm.showBody||vm.applying){requestFit(-1,true);return;}
    if(vm.motionId!=0)applyMotion(0);
    vm.painting=false;vm.partsMesh=null;vm.turn=0.0;animatePose(0.0);return;
   }
   if(x>=24&&x<144){if(vm.showBody)tryOn(false);if(vm.motionId!=0)applyMotion(0);vm.showBody=false;vm.painting=false;vm.partsMesh=null;vm.wasDown=true;return;}
   if(x>=158&&x<348){chooseTip(0);vm.brushVals[1]=x<252?100:0;}
   if(x>=364&&x<684)vm.swatch=((x-364)/40).tointeger();
   if(x>=1210&&x<1340)vm.swatch=7;
   if(x>=704&&x<880)model.studio.history(x>=792);
   if(x>=894&&x<1120)vm.notice=model.studio.paintFile(x<1006)?"完成":"失败";
  }else if(y>=64&&y<100&&x>=20&&x<1320)vm.paintDrag=((x-20)/260).tointeger();
  else if(vm.showBody&&y>=119&&y<155&&x>=712&&x<1320)selectOutfit(((x-712)/(physical()?122:152)).tointeger());
  else if(x>=14&&x<144&&y>=172&&y<392)changeFabric(((y-172)/44).tointeger());
  else if(x>=14&&x<144&&y>=402&&y<438)vm.notice=model.studio.exportFabric(vm.roughnessVals[vm.fabricId])?"完成":"失败";
  else if(x>=14&&x<144&&y>=482&&y<692){vm.motionTime=0.0;applyMotion(((y-482)/42).tointeger());}
  else if(x>=14&&x<144&&y>=696&&y<732){if(!vm.showBody&&vm.motionId!=0)applyMotion(0);tryOn(!vm.showBody);}
  else if(y>=105&&y<735&&x>=0&&x<1330)vm.paintDrag=x<700?5:6;
  else if(y>=752&&y<788&&x>=1170&&x<1330)vm.showGrid=!vm.showGrid;
  else if(y>=752&&y<788&&x>=210&&x<980){
   local id=((x-210)/70).tointeger();
   if(id<7||model.studio.hasTips())chooseTip(id);
  }
  else if(y>=752&&y<788&&x>=990&&x<1150)vm.dynamicPage=!vm.dynamicPage;
  else if(y>=750&&y<798&&x<204){vm.paintDrag=7;vm.previousX=x;}
 }
 if(down&&vm.paintDrag>=0){
  if(vm.paintDrag<5){
   local i=vm.paintDrag,v=(x-112-260*i)/150.0;
   if(v<0)v=0.0;if(v>1)v=1.0;
   local lo=brushMin(i),hi=brushMax(i);
   if(vm.dynamicPage)vm.dynamicsVals[i]=(v*100+0.5).tointeger();
   else vm.brushVals[i]=lo+((hi-lo)*v+0.5).tointeger();
  }else if(vm.paintDrag==7){vm.turn-=(x-vm.previousX)*0.012;vm.previousX=x;}
  else if(y>=105&&y<735&&x>=0&&x<1330&&((x<700)==(vm.paintDrag==5))){
   foreach(i,v in vm.brushVals)model.studio.brush(i,v);
   model.studio.brush(5,vm.palette[vm.swatch]);model.studio.brush(6,vm.tipId);
   foreach(i,v in vm.dynamicsVals)model.studio.brush(7+i,v);
   model.studio.stroke(studioView.cam,x,y,start);
  }else vm.paintDrag=-1;
 }
 vm.wasDown=down;model.studio.flush();
}
function applyHair(id){
 if(!model.studio.hairReady(id)){vm.hairStatus="发型文件缺失";return;}
 vm.hairStatus="";vm.values[22]=id;vm.values[30]=0;rebuild();
}
function click(x,y){
 if(qualityClick(x,y))return;
 // Modal editors capture their entire inspector before page-specific commands.
 if(vm.ikOn&&vm.jointId>=0&&x>=968&&y>=72){angleClick(x,y);return;}

 if(vm.page==2&&x>=995&&x<1331&&y>=vm.hairY&&y<vm.hairY+132){
  local row=((y-vm.hairY)/44).tointeger(),col=x<1163?0:1;
  if(row<2){applyHair(4+row*2+col);return;}
  if(col==1){if(vm.hairLast>=8)applyHair(vm.hairLast);else vm.hairStatus="尚未生成";return;}
  if(!vm.hairBusy){
   local result=model.studio.hairGenerate();
   vm.hairBusy=result==0;vm.hairPrevious=vm.values[22];
   vm.hairStatus=vm.hairBusy?"生成中...":(result==-2?"缺少模型":"生成失败");
  }
  return;
 }
 if(!vm.ikOn&&vm.handSide<0&&vm.values[30]==0&&x>=32&&x<202&&y>=339&&y<375){
  vm.flexPreview=!vm.flexPreview;if(vm.flexPreview)vm.stance=0;return;
 }
 if(vm.handSide<0&&vm.values[30]==0&&vm.values[0]!=0&&x>=207&&x<264&&y>=295&&y<331){model.studio.toggleGravity();return;}
 if(vm.handSide<0&&vm.values[30]==0&&((x>=92&&x<264&&y>=248&&y<290)||(x>=32&&x<202&&y>=295&&y<331))){
  if(y>=292)vm.skinDebug=!vm.skinDebug;
  else if(x>=92)vm.skinMode=((x-92)/43).tointeger();
  model.studio.skinOptions(vm.skinMode,vm.skinDebug);return;
 }
 vm.notice="";
 if(y>=12&&y<=64){
  if(x>=334&&x<1084){selectTab(((x-334)/150).tointeger());return;}
  if(x>=1100&&x<1206){syncValues();model.studio.poseOptions(vm.stance,vm.breathOn?1:0);vm.notice=model.studio.recipe(true)?"已保存":"保存失败";return;}
  if(x>=1210&&x<1335){
   if(model.studio.recipe(false)){vm.handSide=-1;vm.turn=0.0;chooseJoint(-1);vm.ikOn=model.studio.ikState(-1)!=0;if(vm.ikOn)vm.page=0;local state=model.studio.readPose();vm.stance=state%4;vm.opening=vm.stance.tofloat();vm.breathOn=state>=4;for(local i=0;i<vm.values.len();i++)vm.values[i]=model.studio.getValue(i);rebuild();vm.notice="已读取";}
   else vm.notice="读取失败";
   return;
  }
 }

 if(vm.page==3&&x>=995&&x<1332&&y>=478&&y<520){
  if(vm.ikOn)toggleIK(physical());
  if(vm.values[30]!=0){vm.values[30]=0;rebuild();}
  openPaint();return;
 }
 if(y>=738&&y<790){
  if(x>=995&&x<1332&&y>=750){foreach(id in vm.pages[vm.page])vm.values[id]=vm.defaults[id];rebuild();return;}
  if(x>=346&&x<616){vm.turn=((x-346)/90).tointeger()*1.5707963;return;}
 }
 if(x<968){
  if(vm.ikOn&&vm.handSide<0&&vm.values[30]==0&&x>=146&&x<252&&y>=339&&y<375){
   chooseJoint(-1);model.studio.ikAction(8,0,0,vm.turn.tofloat());return;
  }
  if(x>=32&&x<=210&&y>=525&&y<=573){toggleIK(true);return;}
  if(vm.ikOn&&x>=32&&x<216&&y>=606&&y<=648){model.studio.ikAction(x<124?5:6,0,0,vm.turn.tofloat());return;}
  if(vm.ikOn&&x>=32&&x<228&&y>=387&&y<=433){focusHand(x<130?0:1);return;}
  if(vm.handSide<0&&x>=32&&x<308&&y>=98&&y<140){
   local next=((x-32)/92).tointeger();
   if(vm.values[30]!=next){vm.values[30]=next;rebuild();}return;
  }
  if(vm.ikOn&&y>80&&y<737){
   local picked=model.studio.ikPick(x,y,vm.turn.tofloat());
   if(picked>=0){
    chooseJoint(picked);
    if(vm.axisId>=0){
     vm.dragId=-4;vm.ikLastX=x;vm.ikLastY=y;vm.axisMoved=false;
     vm.axisStart=model.studio.axisInfo(3*vm.jointId+vm.axisId,2);return;
    }
   }
   if(vm.handSide>=0){vm.dragId=-2;vm.previousX=x;return;}
   vm.ikSelection=model.studio.ikAction(1,x,y,vm.turn.tofloat());
   if(vm.ikSelection>=0){vm.dragId=-3;vm.ikLastX=x;vm.ikLastY=y;return;}
  }
  if(!vm.ikOn&&x>=32&&x<278&&y>=606&&y<648){vm.flexPreview=false;vm.stance=((x-32)/82).tointeger();return;}
  if(!vm.ikOn&&x>=32&&x<180&&y>=660&&y<702){vm.breathOn=!vm.breathOn;return;}

  vm.dragId=-2;vm.previousX=x;return;
 }
 if(vm.page>=2&&y>=576&&y<726&&x>=995&&x<1332){
  local k=((y-576)/50).tointeger();
  local look=vm.looks[vm.page-2][k];
  foreach(i,id in vm.pages[vm.page])vm.values[id]=look[i+1];
  rebuild();return;
 }
 foreach(i,id in vm.pages[vm.page]){
  local f=vm.fields[id],dy=y-rowY(i);
  if(dy<0||dy>=42||x<1060||x>=1316)continue;
  if(f.len()==2){
   local next=((x-1060)/optionWidth(f)).tointeger();
   if(next!=vm.values[id]){vm.values[id]=next;rebuild();}
  }
  else if(x<vm.track.right){
   vm.origin=vm.values[id];
   if(id==25&&vm.values[22]<3)vm.values[22]=3;
   if(id==24&&vm.values[22]==0)vm.values[22]=1;
   vm.dragId=id;

  }
  return;
 }
}

// Exercise the same commands as pointer input, including releases outside a track.
function auditControls(){
 vm.frameNo++;
 local k=vm.frameNo;
 if(k<=4){
  click(280,36);
  local level=(2+k)%4,rc=gfx.getRenderControl();
  if(vm.renderQuality!=level||studioView.keyLight.getCastShadow()!=(level>0)||
     rc.isEnabled("contactShadow")!=(level>=2)||rc.isEnabled("ao")!=(level>0)||
     rc.isEnabled("taa")!=(level>=2)||rc.isEnabled("msaa")!=(level==1)||
     rc.isEnabled("rtgi")!=(level==3)||rc.isEnabled("ssr")!=(level==3))
   throw "render quality transition";
  click(414+160*(k-1),40);
  foreach(i,id in vm.pages[vm.page]){
   local f=vm.fields[id];
   if(f.len()!=2)continue;
   local last=f[1].len()-1;
   click((1060+(last+0.5)*optionWidth(f)).tointeger(),rowY(i)+18);
   if(vm.values[id]!=last||model.committed[id]!=last)throw "option";
  }
  click(1100,768);
  foreach(id in vm.pages[vm.page])if(vm.values[id]!=vm.defaults[id])throw "reset";
 }
 if(k==5){
  selectTab(0);local count=model.studio.buildCount();
  dispatchPointer(1145,rowY(1)+20,true,false);
  dispatchPointer(4,700,true,false);
  if(vm.values[1]!=150)throw "capture outside";
  dispatchPointer(1145,500,false,false);
  if(model.studio.buildCount()!=count||vm.pending||vm.dragId!=-1)throw "unchanged";
  foreach(layer in [1,2,0]){
   click(74+92*layer,120);if(vm.values[30]!=layer)throw "layer";
  }
  foreach(i in [1,2,0]){
   click(390+i*90,764);if(abs(vm.turn-1.5707963*i)>0.001)throw "view";
  }
 }
 if(k==6){
  toggleIK();vm.page=2;chooseJoint(1);
  local hair=vm.values[22];click(1010,vm.hairY+10);
  if(vm.values[22]!=hair)throw "occluded preset";
  chooseJoint(-1);toggleIK();selectTab(3);click(1040,490);
  if(!vm.painting)throw "paint navigation";
 }
 if(k==7){
  foreach(dynamic in [false,true]){
   vm.dynamicPage=dynamic;
   local values=dynamic?vm.dynamicsVals:vm.brushVals;
   for(local i=0;i<5;i++){
    local x=112+260*i;
    dispatchPointer(x,80,true,false);
    if(values[i]!=(dynamic||i==1?0:1))throw "brush min";
    dispatchPointer(x+150,80,true,false);
    if(values[i]!=(dynamic?100:i==0?180:i==4?200:100))throw "brush max";
    dispatchPointer(x+150,80,false,false);
   }
  }
  dispatchPointer(84,34,true,false);dispatchPointer(84,34,false,false);
  if(vm.painting||vm.paintDrag!=-1)throw "return";
 }
 if(k==9){
  selectTab(0);
  vm.auditBuilds=model.studio.buildCount();
  foreach(x in [1130,1170,1210]){
   dispatchPointer(x,rowY(1)+20,true,false);
   dispatchPointer(x,rowY(1)+20,false,false);
  }
  if(!vm.applying||vm.values[1]!=196)throw "queued edits";
 }
 if(k>=10){
  if(vm.waitFrames>0){
   if(vm.applying||vm.pending||model.studio.getValue(1)!=196||model.studio.buildCount()!=vm.auditBuilds+1)throw "late result";
   vm.waitFrames--;
   if(vm.waitFrames==0){print("CONTROLS PASS\n");eve.bootBench<-true;}
   return;
  }
  if(k>300)throw "queue timeout";
  if(vm.applying)return;
  if(model.studio.buildCount()!=vm.auditBuilds+1||model.studio.getValue(1)!=196||model.committed[1]!=196)throw "stale swap";
  foreach(x in [1100,1210]){
   dispatchPointer(x,rowY(1)+20,true,false);
   dispatchPointer(x,rowY(1)+20,false,false);
  }
  if(vm.applying||vm.pending||model.studio.getValue(1)!=196||model.studio.buildCount()!=vm.auditBuilds+1)throw "cancel";
  vm.waitFrames=30;
 }
}
// Compare the same fixed pose after background and foreground builds.
function auditParity(){
 // Compare at the same simulation age: four 60 Hz contact steps per build.
 vm.skinDt=1.0/60.0;
 vm.frameNo++;
 local tick=(vm.frameNo-1)%15,page=((vm.frameNo-1)/15).tointeger();
 if(page==4){print("PARITY PASS\n");eve.bootBench<-true;return;}
 if(tick==0){
  selectTab(page);
  local y=rowY([2,6,3,3][page])+20;
  dispatchPointer(1180,y,true,false);dispatchPointer(1180,y,false,false);
  if(!vm.applying)throw "expected background build";
  vm.waitFrames=0;
 }
 if(tick==1){
  dispatchPointer(460,410,true,false);
  dispatchPointer(488,410,true,false);
  dispatchPointer(488,410,false,false);
  if(vm.turn< -0.337||vm.turn> -0.335)throw "rotation blocked";
 }
 if(tick==2&&vm.applying){
  vm.waitFrames++;if(vm.waitFrames>300)throw "parity timeout";
  vm.frameNo--;return;
 }
 if(tick==6)model.studio.capture(420+page);
 if(tick==7)rebuild();
 if(tick==11)model.studio.capture(430+page);
}
function auditFitSwitch(){
 // Let the first Vulkan present finish before injecting any interactions.
 vm.frameNo++;
 local k=vm.frameNo-5;
 if(k<=0)return;
 if(k==1){
  selectTab(3);openPaint();tryOn(true);
  if(!vm.applying)throw "expected queued pattern";
  return;
 }
 if(vm.applying){
  if(vm.fitFrames>600)throw "fit switch timeout";
  if(vm.fitFrames==3){
   local angle=vm.turn;
   dispatchPointer(40,765,true,false);dispatchPointer(80,765,true,false);dispatchPointer(80,765,false,false);
   local moved=angle-vm.turn;
   print("FITROTATE "+vm.fitTarget+" "+moved+"\n");
   if(moved<0.47||moved>0.49)throw "fit input blocked";
  }
  vm.frameNo--;return;
 }
 if(k<=31){
  local id=((k-2)/6).tointeger(),tick=(k-2)%6;
  if(!vm.showBody||vm.outfitId!=id||vm.fitFrames<4)throw "wrong pattern";
  fitStep(0.034);
  if(tick==4)model.studio.capture(530+id);
  if(tick==5){
   local x=id==4?740:740+(id+1)*122;
   dispatchPointer(x,132,true,false);dispatchPointer(x,132,false,false);
   if(!vm.applying)throw "pattern switch blocked";
   if(id==4){
    // Return while the earlier request for the first style is still running.
    dispatchPointer(70,32,true,false);dispatchPointer(70,32,false,false);
    if(!vm.leavePaint)throw "missing return request";
   }
  }
  return;
 }
 if(vm.painting||vm.showBody||vm.fitTarget!=-2)throw "stale pattern";
 if(k==38){print("SWITCH PASS\n");eve.bootBench<-true;}
}
function auditMode(){
 vm.frameNo++;
 local k=vm.frameNo,mode=vm.audit;
 local row=mode==6?2:3,id=mode==6?24:3;
 if(k==1){
  if(mode==4){
   click(90,540);
   if(!vm.ikOn||!vm.applying)throw "IK activation was synchronous";
  }else if(mode==5){
   click(66,355);animatePose(1.0);
   if(!vm.flexPreview||vm.flexAngle<2.5)throw "elbow setup";
  }else{
   selectTab(2);
   if(model.studio.fiberVisible())throw "expected flat hair";
  }
 }
 if(k==2&&vm.applying){
  vm.waitFrames++;if(vm.waitFrames>600)throw "mode entry timeout";
  vm.frameNo--;return;
 }
 if(k==3){vm.auditBuilds=model.studio.buildCount();model.studio.capture(500+mode);}
 local y=rowY(row)+20;
 if(k>=6&&k<=36){
  local now=model.studio.micros();
  if(k>6)print("MODEFRAME "+mode+" "+(now-vm.lastTick)+"\n");
  vm.lastTick=now;
  dispatchPointer(1080+4*(k-6),y,true,false);
  if(vm.dragId!=id||model.studio.buildCount()!=vm.auditBuilds)throw "mode live drag";
 }
 if(k==37){
  vm.releaseAt=model.studio.micros();
  dispatchPointer(1200,y,false,false);
  if(!vm.applying||model.studio.buildCount()!=vm.auditBuilds)throw "blocking release";
  print("RELEASE "+mode+" "+(model.studio.micros()-vm.releaseAt)+"\n");
  vm.waitFrames=0;
 }
 if(k==38){
  if(vm.applying){
   vm.waitFrames++;
   if(vm.waitFrames>600)throw "mode swap timeout";
   vm.frameNo--;return;
  }
  if(model.studio.buildCount()!=vm.auditBuilds+1||model.committed[id]!=vm.values[id]||vm.waitFrames<1)throw "mode swap";
  print("MODEREADY "+mode+" "+(model.studio.micros()-vm.releaseAt)+" "+vm.waitFrames+"\n");
 }
 if(k==42)model.studio.capture(510+mode);
 if(k==43&&mode==4){focusHand(0);if(vm.handSide!=0)throw "post-swap hand";}
 if(k==47&&mode==4)model.studio.capture(524);
 if(k==49){print("MODE PASS "+mode+"\n");eve.bootBench<-true;}
}
function auditStep(dt){
 vm.frameNo++;
 local tick=(vm.frameNo-1)%40,k=((vm.frameNo-1)/40).tointeger();
 if(k>=vm.auditCases.len()){print("UI PASS\n");eve.bootBench<-true;return;}
 local pair=vm.auditCases[k],id=pair[1];
 if(tick==38)print("PRESENT "+id+" "+(model.studio.micros()-vm.lastTick)+"\n");
 if(tick==39&&(k+1==vm.auditCases.len()||vm.auditCases[k+1][0]!=pair[0]))model.studio.capture(410+pair[0]);
 if(tick==37){
  local now=model.studio.micros();
  print("SWAPFRAME "+id+" "+(now-vm.lastTick)+"\n");vm.lastTick=now;
  if(vm.applying){
   vm.waitFrames++;if(vm.waitFrames>300)throw "async timeout";
   vm.frameNo--;return;
  }
  if(model.studio.buildCount()!=vm.auditBuilds+1||model.committed[id]!=vm.values[id])throw "swap";
  print("READY "+id+" "+(now-vm.releaseAt)+"\n");
 }
 if(tick==0){click(414+160*pair[0],40);
  if(vm.page!=pair[0])throw "tab navigation";
  vm.auditBuilds=model.studio.buildCount();}
 local y=0;
 foreach(i,n in vm.pages[vm.page])if(n==id)y=rowY(i)+20;
 if(tick==3&&(k==0||vm.auditCases[k-1][0]!=pair[0]))model.studio.capture(400+pair[0]);
 if(tick>=5&&tick<=35){
  local now=model.studio.micros();
  if(tick>5)print("FRAME "+id+" "+(now-vm.sampleAt)+"\n");
  vm.sampleAt=now;
  dispatchPointer(1066+((tick-5)*173/30).tointeger(),y,true,false);
  if(vm.dragId!=id||model.studio.buildCount()!=vm.auditBuilds)throw "drag rebuild or wrong target";
  if(tick==5&&vm.values[id]!=vm.fields[id][1])throw "minimum";
  print("COST "+id+" "+(model.studio.micros()-now)+"\n");
 }
 if(tick==36){
  local start=model.studio.micros();
  if(vm.values[id]!=vm.fields[id][2])throw "maximum";
  dispatchPointer(1165,y,false,false);
  vm.lastTick=start;vm.releaseAt=start;vm.waitFrames=0;
  if(vm.dragId!=-1||vm.values[id]==vm.origin||!vm.applying||model.studio.buildCount()!=vm.auditBuilds)throw "release";
  print("COMMIT "+id+" "+(model.studio.micros()-start)+"\n");
 }
}

function ikBenchmark(dt){
 vm.frameNo++;
 if(vm.frameNo==10){
  vm.ikLastX=model.studio.ikPixel(5,0,0.0);vm.ikLastY=model.studio.ikPixel(5,1,0.0);
  click(vm.ikLastX,vm.ikLastY);
  if(vm.ikSelection!=5)throw "wrist pick";
 }
 if(vm.frameNo>=11&&vm.frameNo<=130){
  local t=0.5-0.5*cos((vm.frameNo-10)*0.05235988);
  model.studio.ikAction(2,vm.ikLastX+(60*t).tointeger(),vm.ikLastY-(170*t).tointeger(),0.0);
 }
 if(vm.frameNo>=12&&vm.frameNo<=131)print("drag-frame "+dt+"\n");
 if(vm.frameNo==131){model.studio.ikAction(3,vm.ikLastX,vm.ikLastY,0.0);eve.bootBench<-true;}
}
eve_quit=function(){if(model.studio!=null)model.studio.stopBuilds();};
eve_update=function(dt){
 pollSlider();
 if(motionUI.test){
  local m=motionUI;m.tick++;
  if(m.tick==2){dispatchPointer(1012,35,true,false);dispatchPointer(1012,35,false,false);if(vm.page!=4)throw "motion navigation";}
  if(m.tick==5){motionClick(340,750);motionClick(1225,605);m.drag=0;}
  if(m.tick==9){model.studio.capture(601);motionClick(1270,32);}
  if(m.tick==12){
   if(mc(18,11)!=1)throw "motion key";
   motionClick(1040,701);
   if(mc(18,11)!=0)throw "motion undo";
   motionClick(1270,32);
   if(m.test==2){motionClick(1110,277);motionClick(1110,320);motionClick(1100,380);}
   else motionClick(1100,424);
  }
  if(m.tick>14&&!m.busy){
   if(m.source!=(m.test==2?"生成动作":"最近生成"))throw "motion import or generation failed "+m.status;
   if(m.tick==15){motionSeek(10);m.playing=true;}
   if(m.tick==19)model.studio.capture(602);
   if(m.tick>21){print("MOTION PASS "+m.status+" frames="+m.count+"\n");selectTab(0);eve.bootBench<-true;}
  }
  if(m.busy)m.tick=13;
  if(vm.page==4)motionTick(dt);
  return;
 }
 if(!vm.pending&&!vm.painting&&vm.handSide<0&&model.studio.pollGravity()){
  if(vm.values[0]==0||vm.values[30]!=0){vm.values[0]=1;vm.values[30]=0;rebuild();if(vm.page==4)motionSeek(motionUI.frame);}
 }
 vm.skinDt=dt.tofloat();
 if(vm.page==4){
  if(model.studio.input(3)){eve.bootBench<-true;return;}
  motionTick(dt);
  local mx=(model.studio.input(0)*1360/win.getWidth()).tointeger(),my=(model.studio.input(1)*820/win.getHeight()).tointeger();
  dispatchPointer(mx,my,model.studio.input(2)!=0,false);
  return;
 }
 if(vm.preview&&model.studio.input(82)){
  if(vm.applying){if(vm.fitFrames>600)throw "fit timeout";return;}
  if(!vm.painting&&vm.frameNo>=94){
   if(vm.showBody||vm.painting)throw "return from try-on";
   print("FIT PASS\n");eve.bootBench<-true;return;
  }
  vm.frameNo++;
  if(vm.frameNo<4)return;
  local batch=model.studio.input(82)==6;
  local sample=(vm.frameNo-4)%91;
  if(vm.frameNo==4){openPaint();vm.fabricId=2;tryOn(true);if(!vm.applying)throw "blocking fit";return;}
  if(sample==0){selectOutfit(vm.outfitId+1);return;}
  if(!vm.showBody)throw "physical fit not ready";
  if(sample%91==1)for(local i=0;i<8;i++)fitStep(0.03334);
  local stage=(sample/13).tointeger();
  vm.motionId=stage<=3?0:stage-3;
  if(sample%13!=12){
   for(local i=0;i<8;i++)fitStep(0.03334);
  }else{
   local num=100+vm.outfitId*10+stage;
   print("XPBD "+model.studio.solverFrame()+" "+model.studio.capture(num)+"\n");
   if(stage>=3)model.studio.snapshot(num);
   if(stage==3&&vm.outfitId==0){
    paintUpdate(374,399,true);paintUpdate(374,399,false);
    paintUpdate(1015,450,true);paintUpdate(1015,450,false);
    if(!model.studio.paintFile(true)||!model.studio.paintFile(false))throw "pattern PNG";
   }
   if(stage==6&&(!batch||vm.outfitId==4)){
    requestFit(-1,true);if(!vm.applying)throw "blocking return";

   }
  }
  return;
 }
 if(vm.audit==7){auditFitSwitch();return;}
 if(vm.audit>=4){auditMode();return;}
 if(vm.audit==3){auditParity();return;}
 if(vm.audit==2){auditControls();return;}
 if(vm.audit){auditStep(dt);return;}
 if(vm.preview&&model.studio.input(81)){
  vm.frameNo++;
  local first=model.studio.input(4)?60:40;
  if(vm.frameNo==1){
   if(first==60){vm.values[0]=1;rebuild();}
   selectTab(3);click(1050,494);tryOn(true);changeFabric(2);
  }
  local idx=((vm.frameNo-1)/9).tointeger(),k=(vm.frameNo-1)%9;
  local mode=idx%5,design=(idx/5).tointeger()+1;
  if(k==0&&mode==0){
   paintUpdate(730+152*design,130,true);paintUpdate(730+152*design,130,false);
   if(vm.outfitId!=design)throw "outfit selection";
  }
  vm.motionId=mode==4?0:mode;
  vm.turn=mode==4?3.14159:(mode==2?0.84:(mode==3?0.53:0.0));
  fitStep(0.033);
  if(k==8){
   if(mode<4)model.studio.snapshot(first+idx);
   print("outfit "+idx+" "+model.studio.capture(first+idx)+"\n");
   if(idx==14){selectOutfit(0);eve.bootBench<-true;}
  }
  return;
 }
 if(vm.hairBusy){
  local id=model.studio.hairPoll();
  if(id!=0){
   vm.hairBusy=false;
   if(id<0)vm.hairStatus="生成失败";
   else{
    vm.hairLast=id;vm.hairStatus="生成完成";
    if(vm.page==2&&vm.values[22]==vm.hairPrevious&&vm.values[30]==0)applyHair(id);
   }
  }
 }
 if(vm.preview&&model.studio.input(7)){
  vm.frameNo++;
  if(vm.frameNo==1)selectTab(2);
  if(vm.frameNo<=20&&vm.frameNo%5==1){
   local i=((vm.frameNo-1)/5).tointeger();
   click(1010+(i%2)*168,vm.hairY+10+(i/2).tointeger()*44);
   if(vm.values[22]!=4+i)throw "preset";
  }
  if(vm.frameNo<=20&&vm.frameNo%5==0)model.studio.capture(300+(vm.frameNo/5).tointeger());
  if(vm.frameNo==21)click(1010,vm.hairY+100);
  if(vm.frameNo>21&&!vm.hairBusy){
   if(vm.values[22]<8)throw "generation";
   if(vm.frameNo%5==0){model.studio.capture(305);syncValues();local id=vm.values[22];
    if(!model.studio.recipe(true))throw "save hair";
    applyHair(4);if(!model.studio.recipe(false)||model.studio.getValue(22)!=id)throw "read hair";
    print("HAIR PASS "+id+"\n");eve.bootBench<-true;}
  }
  return;
 }
 vm.skinDt=dt.tofloat();
 if(!vm.preview&&model.studio.ikState(-6)){ikBenchmark(dt);return;}
 if(model.studio.input(3)){eve.bootBench<-true;return;}
 if(vm.preview&&model.studio.input(4)){
  vm.frameNo++;
  if(vm.frameNo==1)openPaint();
  if(!vm.painting)throw "missing garment";
  if(vm.frameNo==5)paintUpdate(350,410,true);
  if(vm.frameNo==6)paintUpdate(350,410,false);
  if(vm.frameNo==7){vm.swatch=4;vm.brushVals[1]=0;vm.brushVals[3]=30;paintUpdate(860,410,true);}
  if(vm.frameNo==8)paintUpdate(920,450,true);
  if(vm.frameNo==9)paintUpdate(920,450,false);
  if(vm.frameNo==10){
   if(!model.studio.paintFile(true))throw "PNG save";
   model.studio.history(false);model.studio.history(true);
   if(!model.studio.paintFile(false))throw "PNG load";
   model.studio.flush();
  }
  if(vm.frameNo==14)paintUpdate(1200,760,true);
  if(vm.frameNo==15)paintUpdate(1200,760,false);
  if(vm.frameNo==17){model.studio.capture(8);paintUpdate(1200,760,true);vm.turn=3.14159265;}
  if(vm.frameNo==18)paintUpdate(1200,760,false);
  if(vm.frameNo==13)model.studio.capture(7);
  if(vm.frameNo==21){
   print("paint capture "+model.studio.capture(6)+"\n");
   model.studio.history(false);model.studio.history(false);model.studio.history(false);
   vm.showGrid=false;
   for(local i=0;i<7;i++){
    local y=335+i*35;
    vm.swatch=i;chooseTip(i);
    paintUpdate(770,y,true);
    for(local j=1;j<=30;j++)paintUpdate(770+j*6,y+(6*sin(j*0.2)).tointeger(),true);
    paintUpdate(950,y,false);
   }
   paintUpdate(1020,766,true);paintUpdate(1020,766,false);
   if(!vm.dynamicPage)throw "brush dynamics tab";
   // Compare the same tips with a second set of dynamics on the front panel.
   foreach(i,setting in [30,60,65,50,85,75,45]){
    local y=335+i*35;
    vm.swatch=i;chooseTip(i);
    local control=[1,2,4,3,0,4,1][i];
    local sx=112+260*control+(setting*1.5).tointeger();
    paintUpdate(sx,78,true);paintUpdate(sx,78,false);
    if(vm.dynamicsVals[control]!=setting)throw "brush dynamics slider";
    paintUpdate(1080,y,true);
    for(local j=1;j<=30;j++)paintUpdate(1080+j*6,y+(6*sin(j*0.2)).tointeger(),true);
    paintUpdate(1260,y,false);
   }
  }
  if(vm.frameNo==25){
   print("brush capture "+model.studio.capture(9)+"\n");
   if(!model.studio.hasTips())throw "missing bitmap tips";
   for(local i=0;i<14;i++)model.studio.history(false);
   for(local i=0;i<4;i++){
    local bx=220+(7+i)*70,y=346+58*i;
    paintUpdate(bx,766,true);paintUpdate(bx,766,false);
    if(vm.tipId!=i+7)throw "bitmap selection";
    vm.swatch=[4,0,3,6][i];
    paintUpdate(860,y,true);paintUpdate(860,y,false);
    paintUpdate(1090,y,true);
    for(local j=1;j<=28;j++)paintUpdate(1090+j*6,y+(8*sin(j*0.22)).tointeger(),true);
    paintUpdate(1258,y,false);
   }
   vm.turn=0.0;
  }
  if(vm.frameNo==29)print("bitmap capture "+model.studio.capture(10)+"\n");
  if(vm.frameNo>=30&&vm.frameNo<50){
   local id=((vm.frameNo-30)/5).tointeger()+1;
   if(vm.frameNo%5==0){paintUpdate(55,180+44*id,true);if(vm.fabricId!=id)throw "fabric switch";}
   if(vm.frameNo%5==1)paintUpdate(55,180+44*id,false);
   if(vm.frameNo%5==4)print("fabric "+id+" "+model.studio.capture(10+id)+"\n");
  }
  if(vm.frameNo==50){
   if(!model.studio.exportFabric(vm.roughnessVals[vm.fabricId])||!model.studio.paintFile(true)||!model.studio.paintFile(false))throw "fabric export";
   model.studio.flush();
   changeFabric(1);
  }
  if(vm.frameNo>=51&&vm.frameNo<71){
   local m=((vm.frameNo-51)/5).tointeger();
   if(vm.frameNo%5==1){paintUpdate(50,490+42*m,true);if(vm.motionId!=m)throw "motion select";}
   if(vm.frameNo%5==2)paintUpdate(50,490+42*m,false);
   if(vm.frameNo%5==0)print("fold "+m+" "+model.studio.capture(15+m)+"\n");
  }
  if(vm.frameNo==71)applyMotion(1);
  if(vm.frameNo==72)paintUpdate(50,708,false);
  if(vm.frameNo==75)model.studio.capture(19);
  if(vm.frameNo>=76&&vm.frameNo<86){vm.motionTime+=0.21;applyMotion(4);}
  if(vm.frameNo==86)applyMotion(0);
  if(vm.frameNo==90){
   print("neutral "+model.studio.capture(20)+"\n");
   changeFabric(2);applyMotion(2);
  }
  if(vm.frameNo==94){
   print("shirt "+model.studio.capture(21)+"\n");applyMotion(0);tryOn(true);
  }
  if(vm.frameNo>=95&&vm.frameNo<155){
   local n=((vm.frameNo-95)/15).tointeger(),k=(vm.frameNo-95)%15;
   vm.motionId=n;vm.turn=n==2?1.02:(n==3?0.75:0.0);
   fitStep(0.033);
   if(k==14){model.studio.snapshot(n);print("wear "+n+" "+model.studio.capture(22+n)+"\n");}
  }
  if(vm.frameNo>=155&&vm.frameNo<195){
   local j=vm.frameNo-155;
   vm.motionId=4;vm.motionTime=j*0.12;fitStep(0.033);
   if(j%5==0)model.studio.snapshot(4+(j/5).tointeger());
  }
  if(vm.frameNo==195){
   tryOn(false);print("PAINT PASS\n");eve.bootBench<-true;
  }
  return;
 }
 if(vm.painting){
  local x=(model.studio.input(0)*1360/win.getWidth()).tointeger(),y=(model.studio.input(1)*820/win.getHeight()).tointeger();
  vm.pointerX=x;vm.pointerY=y;local down=model.studio.input(2)!=0;
  if(vm.showBody&&!down&&!vm.applying)fitStep(dt);
  else if(vm.motionId==4&&!down&&!vm.applying){vm.motionTime+=dt*1.5;applyMotion(4);}
  dispatchPointer(x,y,down,false);
  return;
 }
 if(!vm.preview&&!vm.pending)animatePose(dt);
 if(vm.preview&&model.studio.skinTest(-1)>=0){
  vm.frameNo++;
  if(vm.frameNo==1){click(60,306);click(60,352);if(!vm.flexPreview)throw "elbow preview";}
  if(vm.frameNo==31)click(100,266);
  if(vm.frameNo==35)click(244,266);
  if(vm.frameNo==40)toggleIK();
  if(vm.frameNo==56)click(178,352);
  if(vm.frameNo==63){vm.turn=0.55;click(60,306);model.studio.capture(263);}
  if(vm.frameNo==64){model.studio.capture(264);click(60,625);if(!model.studio.ikState(7)||model.studio.ikState(5))throw "press undo";}
  if(vm.frameNo==65)toggleIK();
  if(vm.frameNo==68){toggleIK();click(160,625);click(196,266);vm.turn=0.35;}
  if(vm.frameNo==70)click(178,352);
  if(vm.frameNo==77){model.studio.capture(277);vm.turn=1.05;}
  if(vm.frameNo==78)model.studio.capture(278);
  local peak=model.studio.skinTest(vm.frameNo);
  print("skin "+vm.frameNo+" pairs "+vm.contactCount+" peak "+peak+"\n");
  if(vm.frameNo==29||vm.frameNo==33||vm.frameNo==39||vm.frameNo==43||vm.frameNo==45||vm.frameNo==47||vm.frameNo==49||vm.frameNo==51||vm.frameNo==53||vm.frameNo==61)model.studio.capture(200+vm.frameNo);
  if(vm.frameNo==79)eve.bootBench<-true;
  return;
 }
 if(vm.preview&&model.studio.ikState(-7)){fingerTest();return;}
 if(vm.preview&&model.studio.ikState(-4)){ikTest();return;}
 if(vm.preview){
  if(model.studio.input(5)){
   vm.frameNo++;
   if(vm.frameNo%5==0){
    local n=(vm.frameNo/5).tointeger()-1;
    print("pose "+n+" "+model.studio.capture(10+n)+"\n");
    if(n==0)animatePose(2.1);
    if(n==1){click(94,675);local phase=vm.breathPhase;animatePose(1.0);if(phase!=vm.breathPhase)throw "pause";vm.turn=1.57;}
    if(n==2){vm.turn=0;click(154,628);animatePose(0.5);}
    if(n==3){click(230,628);animatePose(0.5);}
    if(n==4){
      click(1160,41);click(55,628);click(94,675);click(1270,41);
      if(vm.stance!=2||vm.breathOn)throw "pose reload";
      click(55,628);click(94,675);animatePose(1.0);
      vm.values[0]=1;vm.values[26]=3;vm.values[1]=168;rebuild();
    }
    if(n==5){vm.values[30]=1;rebuild();}
    if(n==6){vm.values[30]=2;rebuild();}
    if(n==7){print("pose OK\n");eve.bootBench<-true;}
   }
   return;
  }
  vm.frameNo++;
  if(vm.frameNo%6==0){
   local n=(vm.frameNo/6).tointeger()-1;
   print("capture "+n+" "+model.studio.capture(n)+"\n");
   if(n==5){
    selectTab(0);click(1160,41);print("saved\n");click(1092,181);print("changed\n");click(1270,41);print("loaded\n");
    if(vm.values[0]!=1||vm.values[1]!=168||vm.values[11]!=3||vm.values[22]!=3||vm.values[27]!=2)throw "recipe roundtrip";
    click(500,42);if(vm.page!=1)throw "navigation";
    click(1092,181);if(vm.values[11]!=0)throw "selection";
    click(740,40);click(1130,700);if(vm.values[22]!=3||vm.values[25]!=76)throw "hair look";
    click(890,40);click(1100,592);if(vm.values[26]!=2||vm.values[28]!=5)throw "outfit look";
    click(1075,269);if(vm.values[27]!=0)throw "swatch";
    click(380,40);updateSlider(1,1239);if(vm.values[1]!=205)throw "slider";
    print("studio roundtrip OK\n");eve.bootBench<-true;return;
   }
   if(n==0){vm.values[0]=1;vm.values[1]=168;vm.values[11]=3;vm.values[12]=1;vm.values[16]=50;vm.values[19]=30;vm.values[21]=40;}
   if(n==1){vm.values[22]=3;vm.turn=0.7;}
   if(n==2){vm.values[26]=3;vm.values[27]=2;}
   if(n>=3)vm.values[30]=n-2;
   vm.page=n<3?n+1:0;rebuild();
  }
  return;
 }
 local x=(model.studio.input(0)*1360/win.getWidth()).tointeger(),y=(model.studio.input(1)*820/win.getHeight()).tointeger();
 dispatchPointer(x,y,model.studio.input(2)!=0,model.studio.input(6)!=0);
};
function dispatchPointer(x,y,down,right){
 vm.pointerX=x;vm.pointerY=y;
 if(vm.page==4){
  if(down&&!vm.wasDown)motionClick(x,y);
  else if(down&&motionUI.drag)motionDrag(x);
  if(!down)motionUI.drag=0;
  vm.wasDown=down;return;
 }
 if(vm.painting){paintUpdate(x,y,down);if(!vm.painting&&!physical())rebuild();return;}
 if(right&&!vm.ikRight&&!down&&vm.ikOn){
  if(vm.jointId>=0&&x>=968){
   foreach(i,label in directions(vm.jointId))if(y>=240+85*i&&y<300+85*i)model.studio.setAxis(vm.jointId*3+i,0,3);
  }else if(vm.handSide>=0){
   local k=model.studio.ikPick(x,y,vm.turn.tofloat());
   if(k>=0)model.studio.setAxis(k*3+(k==vm.jointId&&vm.axisId>0?vm.axisId:0),0,3);
  }else model.studio.ikAction(4,x,y,vm.turn.tofloat());
 }
 vm.ikRight=right;
 if(down&&!vm.wasDown)click(x,y);
 if((vm.dragId==-4||vm.dragId==-5)&&vm.ikOn&&(down||vm.wasDown))changeAngle(x,y,!down);
 if(vm.dragId==-3&&vm.ikOn){
  if(down&&(x!=vm.ikLastX||y!=vm.ikLastY)){
   model.studio.ikAction(2,x,y,vm.turn.tofloat());vm.ikLastX=x;vm.ikLastY=y;
  }
  if(!down&&vm.wasDown){model.studio.ikAction(3,x,y,vm.turn.tofloat());vm.ikSelection=-1;}
 }
 if(down&&vm.dragId==-2){vm.turn-=(x-vm.previousX)*0.012;vm.previousX=x;}
 if(vm.dragId>=0&&(down||vm.wasDown)){
  local id=vm.dragId,old=vm.values[id];
  updateSlider(id,x);
  if(down){
   if(!vm.wasDown||old!=vm.values[id]){
    vm.pending=true;
    model.studio.previewValue(id,vm.values[id]);
   }
  }else{
   if(old!=vm.values[id])model.studio.previewValue(id,vm.values[id]);
   submitSlider();
  }
 }
 if(!down&&vm.wasDown)vm.dragId=-1;
 vm.wasDown=down;
}

function rect(x,y,w,h,c){
 if(w>0&&h>0)gfx.drawSolidRect(x.tofloat(),y.tofloat(),w.tofloat(),h.tofloat(),c[0],c[1],c[2],1.0);
}
function rounded(x,y,w,h,r,c){
 // Cached scanline runs avoid per-widget square roots and duplicate draws.
 if(!(r in studioView.roundRuns)){
  local runs=[];
  for(local i=0;i<r;i++){
   local a=r-i-0.5,k=(r-sqrt(r*r-a*a)+0.5).tointeger();
   if(runs.len()&&runs.top()[0]==k)runs.top()[2]++;
   else runs.append([k,i,1]);
  }
  studioView.roundRuns[r]<-runs;
 }
 rect(x,y+r,w,h-2*r,c);
 foreach(run in studioView.roundRuns[r]){
  local cut=run[0],i=run[1],lines=run[2];
  rect(x+cut,y+i,w-cut*2,lines,c);rect(x+cut,y+h-i-lines,w-cut*2,lines,c);
 }
}
function dot(x,y,r,c){rounded(x-r,y-r,2*r,2*r,r,c);}
function inside(x,y,w,h){return vm.pointerX>=x&&vm.pointerX<x+w&&vm.pointerY>=y&&vm.pointerY<y+h;}
function textAt(s,x,y,c,size=16){
 gfx.drawText(studioView.faceFont,s,x.tofloat(),y.tofloat(),c[0],c[1],c[2],1.0,size/42.0);
}
function typeAt(s,x,y,c,size=16){
 gfx.drawText(studioView.titleFont,s,x.tofloat(),y.tofloat(),c[0],c[1],c[2],1.0,size/38.0);
}
function tag(s,x,y,w,chosen){
 local hot=inside(x,y,w,36);
 if(chosen||hot)rounded(x,y,w,36,9,chosen?theme.ink:theme.cloud);
 textAt(s,x+(w-32)/2,y+6,chosen?theme.paper:theme.ink,16);
}
function heading(s,y){
 textAt(s,996,y,theme.muted,14);rect(1074,y+11,252,1,theme.faint);
}
function options(id,x,y){
 local f=vm.fields[id],v=vm.values[id],w=optionWidth(f);
 local colors=id==10?theme.skinChips:id==23?theme.hairChips:id==27||id==28?theme.clothChips:null;
 if(!colors)rounded(x,y,256,38,9,theme.cloud);
 foreach(j,label in f[1]){
  local left=x+j*w,on=v==j,hot=inside(left,y,w,38);
  if(colors){
   local mid=(left+w/2).tointeger();
   if(on||hot){dot(mid,y+19,18,on?theme.ink:theme.muted);dot(mid,y+19,16,theme.paper);}
   dot(mid,y+19,13,colors[j]);
   if(hot)textAt(label,996,y+28,theme.muted,12);
  }else{
   if(on||hot)rounded(left+3,y+3,w-6,32,7,on?theme.paper:theme.hover);
   local len=label.len()/3;
   textAt(label,left+(w-len*15)/2,y+8,on?theme.ink:theme.muted,15);
  }
 }
}
function slider(id,y){
 local f=vm.fields[id],v=vm.values[id],lo=f[1],hi=f[2];
 local t=(v-lo).tofloat()/(hi-lo),x=vm.track.x+(vm.track.width*t).tointeger(),hot=vm.dragId==id||inside(1060,y,191,40);
 local zero=vm.track.x+(lo<0?vm.track.width/2:0);
 if(vm.dragId==id)rounded(1059,y-2,273,44,9,theme.hover);
 else if(hot)rounded(1059,y-2,273,44,9,theme.cloud);
 rect(vm.track.x,y+19,vm.track.width,3,theme.faint);
 rect(x<zero?x:zero,y+19,abs(x-zero),3,hot?theme.accent:theme.ink);
 if(lo<0)rect(zero,y+15,1,11,theme.muted);
 dot(x,y+20,hot?9:7,hot?theme.accent:theme.ink);dot(x,y+20,4,theme.paper);
 rounded(1255,y+4,65,32,7,hot?theme.hover:theme.cloud);
 local val=id==9?(v*0.1).tostring():v.tostring()+(id==1?" cm":"");
 typeAt(val,1287-val.len()*4,y+10,hot?theme.accent:theme.ink,16);
}
function panel(){
 rect(968,72,392,748,theme.paper);
 textAt(vm.tabs[vm.page],995,94,theme.ink,24);
 typeAt(["BODY","FACE","HAIR","OUTFIT"][vm.page],1251,103,theme.muted,15);
 if(vm.pending)textAt(vm.applying&&vm.dragId<0?"更新中":"预览",1170,101,theme.accent,15);
 else {
  local changed=0;foreach(id in vm.pages[vm.page])if(vm.values[id]!=vm.defaults[id])changed++;
  if(changed)typeAt(changed+" / "+vm.pages[vm.page].len(),1172,103,theme.muted,15);
 }
 if(vm.page==0)heading("身体比例",259);
 if(vm.page==1)heading("轮廓细节",405);
 foreach(i,id in vm.pages[vm.page]){
  local f=vm.fields[id],y=rowY(i);
  if(vm.values[id]!=vm.defaults[id])rect(979,y+15,3,10,theme.accent);
  textAt(f[0],996,y+8,vm.dragId==id?theme.accent:theme.ink,15);
  if(f.len()==2)options(id,1060,y);
  else slider(id,y);
 }
 if(vm.page==2){
  foreach(i,name in vm.hairNames){
   local x=995+(i%2)*168,y=vm.hairY+(i/2).tointeger()*44,on=vm.values[22]==4+i;
   rounded(x,y,162,38,8,on?theme.ink:(inside(x,y,162,38)?theme.hover:theme.cloud));
   textAt(name,x+16,y+8,on?theme.paper:theme.ink,15);
  }
  local y=vm.hairY+88;
  rounded(995,y,162,38,8,vm.hairBusy?theme.muted:theme.accent);
  textAt(vm.hairBusy?"生成中...":"HairDeck 生成",1011,y+8,theme.paper,15);
  rounded(1163,y,162,38,8,vm.values[22]>=8?theme.ink:theme.cloud);
  textAt(vm.hairStatus!=""&&!vm.hairBusy?vm.hairStatus:"最近生成",1179,y+8,vm.values[22]>=8?theme.paper:(vm.hairLast>=8?theme.ink:theme.muted),15);
 }
 if(vm.page==3){
  rounded(995,478,337,42,9,inside(995,478,337,42)?theme.accent:theme.ink);
  textAt("服装绘制",1131,487,theme.paper,16);
 }
 if(vm.page>=2){
  heading("快捷预设",534);
  foreach(i,look in vm.looks[vm.page-2]){
   local y=576+i*50;
   local active=true;
   foreach(j,id in vm.pages[vm.page])if(vm.values[id]!=look[j+1])active=false;
   local hot=inside(995,y,337,46);
   rounded(995,y,337,44,9,active||hot?theme.hover:theme.cloud);
   textAt(look[0],1012,y+10,active?theme.accent:theme.ink,16);
   if(vm.page==2)dot(1305,y+22,10,theme.hairChips[look[2]]);
   else{dot(1283,y+22,10,theme.clothChips[look[2]]);dot(1305,y+22,10,theme.clothChips[look[3]]);}
  }
 }
 rect(994,735,338,1,theme.faint);
 rounded(995,750,337,41,9,inside(995,750,337,41)?theme.hover:theme.cloud);
 textAt("本页重置",1131,759,theme.ink,16);
}
function header(){
 rect(0,0,1360,72,theme.paper);
 // Folded A mark, cut from two slanted strokes.
 for(local i=0;i<29;i++){
  local d=(i*0.43).tointeger();
  rect(45-d,21+i,8,1,theme.ink);rect(48+d,21+i,8,1,theme.accent);
 }
 typeAt("AVATELIER",83,18,theme.ink,30);
 rounded(233,16,98,40,10,inside(233,16,98,40)?theme.hover:theme.cloud);
 textAt(vm.qualityNames[vm.renderQuality],246,24,theme.ink,16);
 foreach(i,t in vm.tabs){
  local x=334+i*150;
  local hot=inside(x,12,148,51);
  if(hot&&vm.page!=i)rounded(x+9,14,139,44,9,theme.cloud);
  textAt(t,x+44,22,vm.page==i||hot?theme.ink:theme.muted,18);
  if(i==vm.page)rect(x+45,68,70,4,theme.accent);
 }
 rounded(1100,16,104,40,10,inside(1100,16,104,40)?theme.accent:theme.ink);
 textAt(vm.page==4?"导入路径":"保存配置",1121,24,theme.paper,16);
 rounded(1214,16,112,40,10,inside(1214,16,112,40)?theme.hover:theme.cloud);
 textAt(vm.page==4?"导出动作":"读取配置",1238,24,theme.ink,16);
}
function viewTools(head,h,dist,focus){
 if(!vm.ikOn){
 rounded(32,606,246,42,12,theme.paper);
 foreach(i,s in ["站立","展开","平举"])tag(s,35+i*80,609,80,vm.stance==i);
 rounded(32,660,148,42,12,inside(32,660,148,42)?theme.hover:theme.paper);
 dot(51,681,vm.breathOn?(4+2*(1-cos(vm.breathPhase))).tointeger():5,vm.breathOn?theme.accent:theme.muted);
 textAt(vm.breathOn?"暂停呼吸":"继续呼吸",72,670,theme.ink,16);
 }
 if(vm.handSide>=0){rounded(32,98,172,43,10,theme.paper);textAt(vm.handSide==0?"左手 / 手势":"右手 / 手势",66,108,theme.ink,16);return;}
 rounded(32,98,276,42,12,theme.paper);
 foreach(i,t in vm.fields[30][1])tag(t,35+i*90,101,90,vm.values[30]==i);
 if(!head){
  local px=1644.6/dist,foot=(410+focus*px).tointeger(),top=(410+(focus-h)*px).tointeger();
  if(!vm.ikOn){
  // The ruler shares the model's orthographic scale at the camera target.
  local rx=850;
  rect(rx,top,1,foot-top,theme.muted);
  for(local i=0;i<vm.values[1];i+=2){
   local y=(foot-px*i/100.0).tointeger();
   local longTick=i%20==0;
   rect(rx,y,longTick?20:i%10==0?12:5,1,theme.muted);
   if(longTick&&y>top+23)typeAt(i.tostring(),rx+28,y-9,theme.muted,14);
  }
  rect(rx-42,top,65,2,theme.accent);dot(rx,top+1,4,theme.accent);
  typeAt(vm.values[1]+" cm",rx+26,top-12,theme.ink,19);
  rect(rx-42,foot,64,1,theme.muted);
  }
  typeAt("1 : "+(vm.values[9]*0.1),34,182,theme.ink,26);textAt("头身比",35,158,theme.muted,14);
 }
 rounded(346,747,270,44,13,theme.paper);
 foreach(i,t in ["正面","侧面","背面"])tag(t,349+i*88,751,88,cos(vm.turn-i*1.5707963)>0.998);
 if(vm.pending){
  rounded(700,748,218,40,10,theme.ink);textAt(vm.applying&&vm.dragId<0?"更新中...":"松开应用",772,756,theme.paper,15);
 }else if(vm.notice!=""){
  rounded(754,746,160,42,12,theme.ink);textAt(vm.notice,795,755,theme.paper,16);
 }else{
  rounded(32,748,119,40,10,theme.paper);textAt("拖动旋转",58,756,theme.muted,15);
 }
}
function button(s,x,y,w,active){
 rounded(x,y,w,36,8,active?theme.ink:(inside(x,y,w,36)?theme.hover:theme.paper));
 textAt(s,x+9,y+7,active?theme.paper:theme.ink,15);
}
function renderPaint(){
 // Reserve the toolbar and brush strip for all character heights.
 local scale=vm.values[1]/175.0;
 local d=vm.showBody?5.22*scale:3.32,focus=vm.showBody?0.94*scale:0.0;
 local offset=d*0.166,ax=cos(vm.turn),az=sin(vm.turn);
 studioView.cam.setEye(ax*offset+az*d,focus,-az*offset+ax*d);studioView.cam.setTarget(ax*offset,focus,-az*offset);
 gfx.clear();gfx.render3D();
 rect(0,0,1360,104,theme.paper);
 button("返回工作台",24,18,120,false);
 button("硬圆",158,18,88,vm.tipId==0&&vm.brushVals[1]==100);button("柔圆",252,18,88,vm.tipId==0&&vm.brushVals[1]==0);
 foreach(i,c in vm.palette){
  local x=364+i*40;
  if(i==vm.swatch)rect(x-3,17,37,37,theme.ink);
  rect(x,20,31,31,[((c>>16)&255)/255.0,((c>>8)&255)/255.0,(c&255)/255.0]);
 }
 button("撤销",704,18,82,false);button("重做",792,18,82,false);
 button("保存贴图",894,18,106,false);button("读取贴图",1006,18,106,false);
 textAt(vm.notice,1130,24,theme.ink);button("白色橡皮",1210,18,126,vm.swatch==7);
 local controls=vm.dynamicPage?vm.dynamicsVals:vm.brushVals;
 foreach(i,v in controls){
  local x=20+i*260,lo=brushMin(i),hi=brushMax(i),t=(v-lo).tofloat()/(hi-lo);
  textAt(vm.dynamicPage?vm.dynamicNames[i]:vm.brushNames[i],x,68,theme.ink,14);textAt(v.tostring(),x+60,68,theme.muted,14);
  rect(x+92,79,150,4,theme.faint);rect(x+92,79,150*t,4,theme.accent);
  dot(x+92+150*t,81,6,theme.ink);
 }
 foreach(image in vm.images)gfx.drawTexturedRect(image,700.0,105.0,630.0,630.0,1.0,1.0,1.0,1.0);
 if(vm.showBody){
  local w=physical()?122:152;
  foreach(i,label in (physical()?vm.patterns:vm.outfitLabels))button(label,712+i*w,119,w-7,vm.outfitId==i);
  if(physical()&&!vm.applying&&model.studio.solverFrame()<270)textAt("拼缝 "+model.studio.solverFrame()+"/270",165,120,theme.ink,16);
 }
 textAt("布料",18,132,theme.ink);
 foreach(i,title in vm.textileNames)button(title,14,172+i*44,130,vm.fabricId==i);
 button("导出材质",14,402,130,false);
 textAt("动作",18,450,theme.ink);
 foreach(i,title in (vm.showBody?vm.wornNames:vm.motionNames))button(title,14,482+i*42,130,vm.motionId==i);
 button(vm.showBody?"背心原型":"角色试穿",14,696,130,vm.showBody);
 button("3D   /   拖动旋转",24,752,176,true);
 foreach(i,label in vm.tipNames)if(i<7||vm.hasTips)button(label,210+i*70,752,66,vm.tipId==i);
 button(vm.dynamicPage?"基础笔尖":"动力学",990,752,160,vm.dynamicPage);
 button(vm.showGrid?"隐藏网格":"显示网格",1170,752,160,vm.showGrid);

}

eve_render=function(){
 bindOutfit();
 if(!vm.pending&&!vm.painting)vm.contactCount=model.studio.contactFrame(vm.skinDt);
 if(!vm.painting){studioView.figure.setMesh(model.studio.displayMesh());model.studio.gravityReply();}
 studioView.figure.setTexture(model.studio.poseTexture());
 local drawHair=model.studio.fiberVisible()&&(!vm.painting||vm.showBody);
 studioView.fibers.setVisible(drawHair);
 if(drawHair){studioView.fibers.setMesh(model.studio.hairMesh());studioView.fibers.setShader(model.studio.hairShader());}
 if(vm.painting){vm.hasTips=model.studio.hasTips();vm.images=[model.studio.atlas(0),model.studio.atlas(vm.showGrid?2:1)];renderPaint();return;}
 local h=vm.values[1]*0.01,head=vm.page==1||vm.page==2;
 local focus=head?h-h*5.0/vm.values[9]:h*0.532,dist=head?(vm.page==1?0.84:1.11)*h/1.75*75/vm.values[9]:4.97*(0.42+0.58*h/1.75);
 if(vm.page==4){dist=5.95*h/1.75;focus=h*0.397;}
 local z=head?0.054:0.0,offset=dist*0.12;
 local ax=cos(vm.turn),az=sin(vm.turn);
 local tx=ax*offset,tz=z-az*offset;
 if(vm.handSide>=0)handCamera();else{studioView.cam.setUp(0.0,1.0,0.0);studioView.cam.setEye(tx+az*dist,focus,tz+ax*dist);studioView.cam.setTarget(tx,focus,tz);}
 if(vm.preview&&(vm.frameNo==63||(vm.frameNo>=76&&vm.frameNo<=77))&&model.studio.skinTest(-1)>=0){
  studioView.cam.setEye(az*1.22,1.105,ax*1.22);studioView.cam.setTarget(0.0,1.105,0.0);
  gfx.clear();gfx.render3D();return;
 }
 gfx.clear();gfx.render3D();
 if(vm.page==4){motionPanel();header();return;}
 updateBindings();
 if(vm.ikOn&&vm.jointId>=0)anglePanel();else panel();header();viewTools(head,h,dist,focus);ikTools();
};
