// 분석 계산. 화면과 분리되어 있어 기준값만 바꾸기 쉽다.
window.Analyze=(()=>{
const LIM={fitBad:.5,fitWarn:.75,near:.1,move:.3,gap:.5,dWarn:.3,vWarn:.5};
const med=a=>{if(!a.length)return NaN;const b=[...a].sort((x,y)=>x-y);return b[b.length>>1]},mean=a=>a.reduce((x,y)=>x+y,0)/a.length,wrap=a=>Math.atan2(Math.sin(a),Math.cos(a));
const at=(A,t)=>{let l=0,h=A.length-1;while(l<h){const m=(l+h)>>1;A[m].t<t?l=m+1:h=m}return l&&Math.abs(A[l-1].t-t)<Math.abs(A[l].t-t)?l-1:l};
const PREF={plan:['/global_waypoints'],pose:['/pf/pose/odom','/tracked_pose','/amcl_pose','/pf/viz/inferred_pose'],odom:['/odom','/vesc/odom','/ego_racecar/odom'],cmd:['/drive','/ackermann_cmd','/drive_autonomous'],scan:['/scan'],map:['/map'],mode:['/drive_mode']};
const TY={plan:['f110_msgs/msg/WpntArray'],pose:['nav_msgs/msg/Odometry','geometry_msgs/msg/PoseStamped','geometry_msgs/msg/PoseWithCovarianceStamped'],odom:['nav_msgs/msg/Odometry'],cmd:['ackermann_msgs/msg/AckermannDriveStamped'],scan:['sensor_msgs/msg/LaserScan'],map:['nav_msgs/msg/OccupancyGrid'],mode:['std_msgs/msg/String']};
// 파일 → 토픽별 시계열
async function load(files,prog){const T=new Map,total=files.reduce((a,f)=>a+f.size,0);let base=0,t0=Infinity,last=0;
 for(const f of files){const b=await Bag.open(f);for(const q of b.topics.values())if(!T.has(q.name))T.set(q.name,{name:q.name,type:q.type,n:0,t:[],m:[],bytes:0,keep:0,err:0});
 await b.each((q,ts,get,len,seen)=>{if(!q)return;const c=T.get(q.name);c.n++;c.bytes+=len;c.t.push(ts/1e9);if(ts/1e9<t0)t0=ts/1e9;
  const now=performance.now();let w=null;if(now-last>80){last=now;prog((base+Math.min(seen,f.size))/total);w=new Promise(r=>setTimeout(r))}
  const ty=q.type,scan=ty=='sensor_msgs/msg/LaserScan';if(!Bag.types[ty]||q.name=='/tf'||scan&&ts/1e9-c.keep<.25&&c.m.length||c.skip)return w;
  if((ty=='nav_msgs/msg/OccupancyGrid'||ty=='f110_msgs/msg/WpntArray')&&c.m.length>=(q.name=='/local_waypoints'?0:1))return w;c.keep=ts/1e9;
  return(async()=>{if(w)await w;try{const v=Bag.decode(ty,await get());if(ty=='std_msgs/msg/String'&&v.length>200&&c.m.length>3){c.skip=1;return}c.m.push({t:ts/1e9,v})}catch(e){if(/끊겼|손상/.test(e.message))throw e;c.err++}})()});base+=f.size}
 let end=0;for(const c of T.values()){for(let i=0;i<c.t.length;i++)c.t[i]-=t0;for(const m of c.m)m.t-=t0;c.t.sort((a,b)=>a-b);c.m.sort((a,b)=>a.t-b.t);if(c.n)end=Math.max(end,c.t[c.t.length-1]);let g=0,gt=0;for(let i=1;i<c.t.length;i++)if(c.t[i]-c.t[i-1]>g){g=c.t[i]-c.t[i-1];gt=c.t[i-1]}c.gap=g;c.gapAt=gt;const d=c.t.slice(1).map((x,i)=>x-c.t[i]);c.hz=d.length?1/med(d):0;c.odd=d.length&&med(d)<mean(d)/10;c.first=c.t[0];c.last=c.t[c.t.length-1]}
 if(!isFinite(t0))throw Error('bag 안에 메시지가 없습니다. .db3 옆에 -wal 파일이 남아 있다면 녹화가 비정상 종료된 것입니다. ros2 bag reindex 로 복구해 보세요.');
 return{T,t0,dur:end}}
function options(B,role){return[...B.T.values()].filter(c=>c.m.length&&TY[role].includes(c.type)&&(role!='pose'||!/odom|frenet/.test(c.m[0].v.f||'')&&c.m[0].v.f)&&(role!='odom'||!/frenet/.test(c.m[0].v.f))).map(c=>c.name)}
function roles(B){const r={};for(const k in TY){const o=options(B,k);r[k]=PREF[k].find(n=>o.includes(n))||(k=='mode'||k=='plan'&&0?'':o[0]||'')}if(r.odom==r.pose&&options(B,'odom').length>1)r.odom=options(B,'odom').find(n=>n!=r.pose);return r}
// 벽까지 거리 지도
function field(m){const{w,h,res,d}=m,F=new Float32Array(w*h),I=1e6;for(let i=0;i<w*h;i++)F[i]=d[i]>=50?0:I;const line=(n,g,s)=>{const f=new Float64Array(n),v=new Int32Array(n),z=new Float64Array(n+1);for(let q=0;q<n;q++)f[q]=g(q);let k=0;v[0]=0;z[0]=-1e20;z[1]=1e20;for(let q=1;q<n;q++){let x;do{const p=v[k];x=((f[q]+q*q)-(f[p]+p*p))/(2*q-2*p)}while(x<=z[k]&&--k>-1);k++;v[k]=q;z[k]=x;z[k+1]=1e20}k=0;for(let q=0;q<n;q++){while(z[k+1]<q)k++;s(q,(q-v[k])**2+f[v[k]])}};
 for(let x=0;x<w;x++)line(h,y=>F[y*w+x],(y,v)=>F[y*w+x]=v);for(let y=0;y<h;y++){const o=F.slice(y*w,y*w+w);line(w,x=>o[x],(x,v)=>F[y*w+x]=v)}for(let i=0;i<w*h;i++)F[i]=Math.sqrt(F[i])*res;
 return(x,y)=>{const u=Math.floor((x-m.ox)/res),v=Math.floor((y-m.oy)/res);return u<0||v<0||u>=w||v>=h?9:F[v*w+u]}}
const pts=(s,off)=>{const o=[];for(let i=0;i<s.r.length;i++){const r=s.r[i];if(!(r>Math.max(.05,s.lo)&&r<Math.min(s.hi*.99,60)))continue;const a=s.a0+i*s.da+off.yaw;o.push([off.x+r*Math.cos(a),off.y+r*Math.sin(a)])}return o};
const fit=(W,p,Q,near)=>{const c=Math.cos(p.yaw),s=Math.sin(p.yaw);let k=0;for(const q of Q)if(W(p.x+c*q[0]-s*q[1],p.y+s*q[0]+c*q[1])<near)k++;return Q.length?k/Q.length:0};
async function search(W,m,Q){const q=Q.filter((_,i)=>i%Math.max(1,Math.round(Q.length/80))==0);let x0=1e9,x1=-1e9,y0=1e9,y1=-1e9;for(let i=0;i<m.d.length;i++)if(m.d[i]>=50){const x=i%m.w,y=i/m.w|0;x0=Math.min(x0,x);x1=Math.max(x1,x);y0=Math.min(y0,y);y1=Math.max(y1,y)}
 const X0=m.ox+x0*m.res,X1=m.ox+x1*m.res,Y0=m.oy+y0*m.res,Y1=m.oy+y1*m.res,st=Math.max(.2,Math.sqrt((X1-X0)*(Y1-Y0)/6000)),R=[];
 for(let x=X0;x<X1;x+=st){for(let y=Y0;y<Y1;y+=st){if(W(x,y)<.1)continue;for(let a=-Math.PI;a<Math.PI;a+=.09)R.push([fit(W,{x,y,yaw:a},q,st*.8),x,y,a])}await new Promise(r=>setTimeout(r))}
 R.sort((a,b)=>b[0]-a[0]);
 // 겹친 비율은 10 cm 안에서 차이가 없으므로, 벽까지 평균 거리를 줄이는 쪽으로 다듬는다
 const cost=(z,S)=>{const c=Math.cos(z.yaw),s=Math.sin(z.yaw);let e=0;for(const q of S)e+=Math.min(.4,W(z.x+c*q[0]-s*q[1],z.y+s*q[0]+c*q[1]));return e/S.length};
 const refine=(c,S)=>{let p={x:c[1],y:c[2],yaw:c[3]},b=cost(p,S);for(let d=.12,e=.05;d>.004;){let n=null;for(const[i,j,k]of[[1,0,0],[-1,0,0],[0,1,0],[0,-1,0],[0,0,1],[0,0,-1],[1,1,0],[1,-1,0],[-1,1,0],[-1,-1,0]]){const z={x:p.x+i*d,y:p.y+j*d,yaw:p.yaw+k*e},f=cost(z,S);if(f<b){b=f;n=z}}if(n)p=n;else{d/=2;e/=2}}return{...p,e:b,f:fit(W,p,Q,LIM.near)}};
 const C=R.slice(0,60).map(c=>refine(c,q)).sort((a,b)=>a.e-b.e),best=refine([0,C[0].x,C[0].y,C[0].yaw],Q),far=R.find(r=>Math.hypot(r[1]-best.x,r[2]-best.y)>1);best.next=far?refine(far,Q).f:0;return best}
// 속도 프로파일
const dsOf=G=>G.x.map((x,i)=>{const j=(i+1)%G.x.length;return Math.hypot(G.x[j]-x,G.y[j]-G.y[i])});
function profile(k,ds,p){const n=k.length,v=k.map(q=>Math.min(p.vmax,Math.max(p.vmin,Math.sqrt(p.ay/Math.max(Math.abs(q),1e-6)))));for(let r=0;r<2;r++){for(let i=0;i<n;i++){const j=(i+1)%n;v[j]=Math.min(v[j],Math.sqrt(v[i]**2+2*p.ax*ds[i]))}for(let i=n-1;i>=0;i--){const j=(i+1)%n;v[i]=Math.min(v[i],Math.sqrt(v[j]**2+2*p.br*ds[i]))}}return v}
const lapT=(v,ds)=>v.reduce((a,x,i)=>a+ds[i]/Math.max(x,.05),0);
function plan(G,W){const n=G.x.length,ds=dsOf(G),L=ds.reduce((a,b)=>a+b,0),closed=ds[n-1]<5*med(ds),fd=G.v.map((v,i)=>(G.v[(i+1)%n]**2-v*v)/(2*Math.max(ds[i],1e-3)));if(!closed)fd.pop();const p={vmax:Math.max(...G.v),vmin:Math.min(...G.v),ax:Math.max(.1,...fd),br:Math.max(.1,-Math.min(...fd))};let b=[9e9];
 for(let ay=1;ay<=25;ay+=.1){const v=profile(G.k,ds,{...p,ay}),e=Math.sqrt(mean(v.map((x,i)=>(x-G.v[i])**2)));if(e<b[0])b=[e,ay]}p.ay=b[1];p.rmse=b[0];p.ok=closed&&b[0]<.08;
 const al=G.v.map((v,i)=>v*v*Math.abs(G.k[i])),im=al.indexOf(Math.max(...al)),r={n,ds,L,closed,p,al,im,lap:lapT(G.v,ds),kmax:Math.max(...G.k.map(Math.abs)),over:p.ok?al.filter(a=>a>p.ay+.05).length:0,clear:W?Math.min(...G.x.map((x,i)=>W(x,G.y[i]))):NaN};
 if(p.ok){const h=L/n,sg=.3/h,R=Math.ceil(3*sg),w=[];for(let i=-R;i<=R;i++)w.push(Math.exp(-i*i/2/sg/sg));const S=w.reduce((a,b)=>a+b),sm=A=>A.map((_,i)=>w.reduce((a,q,j)=>a+q*A[((i+j-R)%n+n)%n],0)/S),x=sm(G.x),y=sm(G.y),g={x,y},d=dsOf(g),k=x.map((_,i)=>{const a=(i+n-1)%n,b=(i+1)%n,dx=(x[b]-x[a])/2,dy=(y[b]-y[a])/2,ex=x[b]-2*x[i]+x[a],ey=y[b]-2*y[i]+y[a];return(dx*ey-dy*ex)/Math.hypot(dx,dy)**3});r.smLap=lapT(profile(k,d,p),d);r.smShift=Math.max(...x.map((q,i)=>Math.hypot(q-G.x[i],y[i]-G.y[i])))}return r}
function project(G,P){let b=0,m=1e9;for(let i=0;i<G.x.length;i++){let q=(G.x[i]-P.x)**2+(G.y[i]-P.y)**2;if(Math.cos(G.psi[i]-P.yaw)<0)q+=1;if(q<m){m=q;b=i}}const c=Math.cos(G.psi[b]),s=Math.sin(G.psi[b]),dx=P.x-G.x[b],dy=P.y-G.y[b];return{i:b,s:G.s[b]+dx*c+dy*s,d:-dx*s+dy*c}}
async function run(B,R,sample){const g=k=>R[k]?B.T.get(R[k]):undefined,A={R,F:[],dur:B.dur,sample},say=(lv,h,t,go)=>A.F.push({lv,h,t,go}),f=(x,n=2)=>(Math.abs(x)<.5*10**-n?0:x).toFixed(n);
 const od=g('odom'),ps=g('pose'),sc=g('scan'),mp=g('map'),cm=g('cmd'),pl=g('plan'),md=g('mode');
 A.map=mp?.m[0]?.v;const W=A.W=A.map&&field(A.map);A.G=pl?.m.find(m=>m.v.n>10)?.v;if(A.G)A.P=plan(A.G,W);
 // 속도, 이동거리
 A.v=od?od.m.map(m=>({t:m.t,v:m.v.v})):[];let dist=0,mv=0;for(let i=1;i<A.v.length;i++){const d=Math.min(.5,A.v[i].t-A.v[i-1].t);dist+=Math.abs(A.v[i].v)*d;if(Math.abs(A.v[i].v)>LIM.move)mv+=d}Object.assign(A,{dist,mv,vmax:A.v.reduce((a,b)=>Math.max(a,b.v),0)});
 A.cmd=cm?cm.m.map(m=>({t:m.t,...m.v})):[];A.pose=ps?ps.m.map(m=>({t:m.t,...m.v})):[];
 A.moved=dist>1;const autoIv=[];if(md){let s=null;for(const m of md.m){const on=/^auto/i.test(m.v);if(on&&s==null)s=m.t;if(!on&&s!=null){autoIv.push([s,m.t]);s=null}}if(s!=null)autoIv.push([s,B.dur])}A.auto=autoIv.reduce((a,b)=>a+b[1]-b[0],0);
 let autoStop=0;if(A.v.length)for(const[a,b]of autoIv)for(let i=at(A.v,a);i<A.v.length-1&&A.v[i].t<b;i++)if(Math.abs(A.v[i].v)<LIM.move)autoStop+=Math.min(1,A.v[i+1].t-A.v[i].t);A.autoStop=autoStop;
 if(od){if(!A.moved)say('bad','차가 거의 움직이지 않았습니다',`이동 거리 ${f(dist,1)} m, 최고 속도 ${f(A.vmax)} m/s입니다. 계획은 볼 수 있지만 실제 주행과는 비교할 수 없습니다.`,'speed')}else say('warn','속도 토픽이 없습니다','nav_msgs/Odometry 토픽을 녹화에 추가하면 이동 거리와 실제 속도를 볼 수 있습니다.','topics');
 if(A.auto>2&&autoStop>.5*A.auto)say('bad','자율 모드였지만 서 있었습니다',`자율 모드 ${f(A.auto,0)}초 중 ${f(Math.min(autoStop,A.auto),0)}초 동안 정지해 있었습니다. 위치추정이 끊겼는지, 명령 속도가 0인지부터 확인하세요.`,'time');
 // 위치추정
 const gaps=[];A.jumps=[];for(let i=1;i<A.pose.length;i++){const a=A.pose[i-1],b=A.pose[i],d=b.t-a.t;if(d>LIM.gap)gaps.push([a.t,b.t]);else{const v=A.v.length?Math.abs(A.v[at(A.v,b.t)].v):8;if(Math.hypot(b.x-a.x,b.y-a.y)>v*d*1.5+.4)A.jumps.push(b.t)}}
 if(A.pose.length){const l=B.dur-A.pose[A.pose.length-1].t;if(A.pose[0].t>LIM.gap)gaps.unshift([0,A.pose[0].t]);if(l>LIM.gap)gaps.push([B.dur-l,B.dur])}A.gaps=gaps;A.poseCov=A.pose.length?1-gaps.reduce((a,b)=>a+b[1]-b[0],0)/B.dur:0;
 if(!sample||A.poseCov<.5){if(!A.pose.length)say('warn','지도 기준 위치 토픽이 없습니다','랩, 경로 오차, 라이다 일치율을 계산하려면 map 좌표계의 위치 토픽이 필요합니다.','topics');else if(A.poseCov<.9)say(A.poseCov<.5?'bad':'warn','위치추정이 끊겼습니다',`${R.pose}: 전체 시간의 ${f(A.poseCov*100,A.poseCov<.01?1:0)}%에만 나왔습니다. 가장 긴 공백은 ${f(Math.max(...gaps.map(g=>g[1]-g[0])),1)}초입니다.`,'loc')}
 if(A.jumps.length)say('warn','위치가 순간이동했습니다',`속도로 설명되지 않는 위치 변화가 ${A.jumps.length}번 있었습니다. 첫 번째는 ${f(A.jumps[0],1)}초입니다. 초기 위치를 다시 준 경우에도 나타납니다.`,'loc');
 // 라이다 일치율: 위치 토픽이 비면 다른 지도 기준 위치로 보충
 A.scans=sc?sc.m:[];const tf=B.T.get('/tf_static')?.m.flatMap(m=>m.v)||[],fr=A.scans[0]?.v.f,o=tf.find(t=>t.c==fr);A.off=o||{x:0,y:0,yaw:0};A.offKnown=!!o;
 const alt=options(B,'pose').filter(n=>n!=R.pose).map(n=>B.T.get(n).m).sort((a,b)=>b.length-a.length)[0]||[];A.poseAt=t=>{for(const S of[A.pose,alt.map?.call?alt:[]]){if(!S.length)continue;const i=at(S,t),p=S[i];if(Math.abs(p.t-t)<(S===A.pose?.3:1.5)){const q=p.v&&typeof p.v=='object'?p.v:p,z=S[i+(p.t<t?1:-1)];if(!z||Math.abs(z.t-p.t)>.5)return{x:q.x,y:q.y,yaw:q.yaw};const u=(t-p.t)/(z.t-p.t)||0,w=z.v&&typeof z.v=='object'?z.v:z;if(Math.hypot(w.x-q.x,w.y-q.y)>1)return{x:q.x,y:q.y,yaw:q.yaw};return{x:q.x+(w.x-q.x)*u,y:q.y+(w.y-q.y)*u,yaw:q.yaw+wrap(w.yaw-q.yaw)*u}}}return null};
 A.fit=[];if(W&&A.scans.length){const st=Math.max(1,Math.floor(A.scans.length/150));for(let i=0;i<A.scans.length;i+=st){const s=A.scans[i],p=A.poseAt(s.t);if(!p)continue;const Q=pts(s.v,A.off);A.fit.push({t:s.t,f:fit(W,p,Q,LIM.near),i})}
  if(A.fit.length){const m=A.fitMed=med(A.fit.map(q=>q.f));if(m<LIM.fitBad){const w=A.fit[A.fit.length>>1];A.best=await search(W,A.map,pts(A.scans[w.i].v,A.off));A.best.t=w.t;A.best.from=A.poseAt(w.t);A.best.i=w.i;const b=A.best,ok=b.f>.85&&b.f-b.next>.1;b.ok=ok;say('bad','라이다와 지도가 맞지 않습니다',`보고된 위치에서 라이다 점의 ${f(m*100,0)}%만 벽에 겹칩니다(중앙값). `+(ok?`(${f(b.x)}, ${f(b.y)}), 방향 ${f(b.yaw*180/Math.PI,0)}°로 옮기면 ${f(b.f*100,0)}%가 겹칩니다. 초기 위치가 틀린 것으로 보입니다.`:'지도 전체를 찾아봐도 확실히 맞는 자리가 없습니다. 지도가 지금 트랙과 다른지 확인하세요.'),'loc')}
  else if(m<LIM.fitWarn)say('warn','라이다와 지도가 덜 맞습니다',`라이다 점의 ${f(m*100,0)}%가 벽에서 10 cm 안에 있습니다(중앙값). 상대차나 장애물, 위치 오차, 바뀐 트랙이 원인일 수 있습니다.`,'loc');else say('good','위치추정이 지도와 맞습니다',`라이다 점의 ${f(m*100,0)}%가 벽에서 10 cm 안에 있습니다(중앙값).`,'loc')}}
 // 경로 추종, 랩
 A.tr=[];A.laps=[];if(A.G&&A.pose.length){const L=A.P.L;let pr=null,un=0,lt=0;for(const p of A.pose){if(A.tr.length&&p.t-lt<.02)continue;const q=project(A.G,p);if(pr!=null){let d=q.s-pr;if(d>L/2)d-=L;if(d<-L/2)d+=L;un+=d}else un=q.s;pr=q.s;const v=A.v.length?A.v[at(A.v,p.t)].v:NaN;A.tr.push({t:p.t,x:p.x,y:p.y,yaw:p.yaw,...q,u:un,v});lt=p.t}
  if(A.moved){let k=Math.floor(A.tr[0].u/L)+1,cr=[];for(let i=1;i<A.tr.length;i++)while(A.tr[i].u>=k*L){const a=A.tr[i-1],b=A.tr[i];cr.push(a.t+(b.t-a.t)*(k*L-a.u)/Math.max(b.u-a.u,1e-9));k++}
  for(let i=1;i<cr.length;i++){const z=A.tr.filter(q=>q.t>=cr[i-1]&&q.t<cr[i]);if(!z.length)continue;A.laps.push({n:i,a:cr[i-1],b:cr[i],T:cr[i]-cr[i-1],d:mean(z.map(q=>Math.abs(q.d))),dm:Math.max(...z.map(q=>Math.abs(q.d))),v:Math.max(...z.map(q=>q.v)),vm:mean(z.map(q=>q.v)),bad:gaps.some(g=>g[0]<cr[i]&&g[1]>cr[i-1])})}
  A.mvtr=A.tr.filter(q=>Math.abs(q.v)>LIM.move);const w=A.mvtr;if(w.length>20){A.dMean=mean(w.map(q=>Math.abs(q.d)));A.dMax=w.reduce((a,b)=>Math.abs(b.d)>Math.abs(a.d)?b:a);A.dv=mean(w.map(q=>q.v-A.G.v[q.i]));
   say(A.dMean>LIM.dWarn?'warn':'good',A.dMean>LIM.dWarn?'계획한 선에서 많이 벗어났습니다':'계획한 선을 잘 따라갔습니다',`평균 ${f(A.dMean)} m, 최대 ${f(Math.abs(A.dMax.d))} m 벗어났습니다. 최대 지점은 s = ${f(A.dMax.s,1)} m, ${f(A.dMax.t,1)}초입니다.`,'track');
   if(Math.abs(A.dv)>LIM.vWarn)say('warn',A.dv<0?'계획보다 느리게 달렸습니다':'계획보다 빠르게 달렸습니다',`움직이는 동안 계획 속도와의 차이는 평균 ${f(A.dv)} m/s입니다. 가속 구간, 속도 상한, 추월이나 장애물 구간도 포함된 값입니다.`,'track')}
  const ok=A.laps.filter(l=>!l.bad);if(ok.length){A.bestLap=ok.reduce((a,b)=>b.T<a.T?b:a);say('good',`${A.laps.length}랩을 완주했습니다`,`가장 빠른 랩은 ${f(A.bestLap.T)}초로, 계획한 ${f(A.P.lap)}초보다 ${f(Math.abs(A.bestLap.T-A.P.lap))}초 ${A.bestLap.T>A.P.lap?'느립니다':'빠릅니다'}.`,'track')}}}
 // 명령 추종
 if(A.cmd.length&&A.v.length){const e=[];for(let i=0;i<A.cmd.length;i+=5){const c=A.cmd[i];if(c.v>LIM.move)e.push(A.v[at(A.v,c.t)].v-c.v)}A.cmdE=e.length>10?mean(e.map(Math.abs)):NaN;A.cmdMax=A.cmd.reduce((a,b)=>Math.max(a,b.v),0);if(A.cmdE>1)say('warn','명령 속도를 못 따라갔습니다',`${R.cmd}와 실제 속도의 차이가 평균 ${f(A.cmdE)} m/s입니다.`,'speed');if(A.auto>2&&A.cmdMax<.05)say('bad','제어기가 정지 명령만 보냈습니다',`${R.cmd}의 속도가 자율 모드에서도 계속 0입니다. 제어기의 안전 정지 조건을 확인하세요.`,'speed')}
 // 계획 품질
 if(A.G){const P=A.P;if(P.p.ok&&P.over)say('warn','계획이 횡가속도 한계를 넘습니다',`${P.n}개 점 중 ${P.over}개에서 v²|κ|가 추정 한계 ${f(P.p.ay,1)} m/s²를 넘습니다. 최대는 s = ${f(A.G.s[P.im],1)} m의 ${f(P.al[P.im],1)} m/s²입니다. 최저 속도 ${f(P.p.vmin,1)} m/s가 코너 한계보다 우선한 결과로 보입니다.`,'plan');
  if(P.smLap&&P.lap-P.smLap>.03*P.lap)say('warn','레이싱 라인의 곡률이 거칩니다',`선을 최대 ${f(P.smShift*100,1)} cm만 다듬어도 같은 한계에서 계획 랩이 ${f(P.lap)}초에서 ${f(P.smLap)}초로 줄어듭니다.`,'plan');if(P.clear<.3)say('warn','계획한 선이 벽에 가깝습니다',`차 중심 기준 가장 가까운 벽까지 ${f(P.clear)} m입니다. 차 폭의 절반과 추종 오차를 빼고 판단하세요.`,'plan');
  const cs=B.T.get('/cruise_speed_limit');if(cs?.m.length){const c=med(cs.m.map(m=>m.v));if(c<P.p.vmax-.05)say('warn','속도 상한이 계획보다 낮습니다',`/cruise_speed_limit의 중앙값은 ${f(c,1)} m/s이고 계획 최고 속도는 ${f(P.p.vmax,1)} m/s입니다. 제어기가 이 상한을 쓰면 계획 속도가 나오지 않습니다.`,'plan')}}else say('warn','레이싱 라인이 없습니다','f110_msgs/WpntArray 토픽(/global_waypoints)이 있어야 계획과 비교할 수 있습니다.','topics');
 // 상태 타임라인, 로그
 A.lanes=[];for(const c of B.T.values()){if(!c.m.length||!['std_msgs/msg/String','std_msgs/msg/Bool','f110_msgs/msg/StateMachine'].includes(c.type)||c.skip)continue;const S=new Set(c.m.map(m=>String(m.v)));if(S.size>8||[...S].some(s=>s.length>24)||S.size<2&&!/mode|state|quality/.test(c.name))continue;const sg=[];for(const m of c.m){const v=c.type.includes('StateM')?({0:'GLOBAL',1:'AVOID'}[m.v]||'상태 '+m.v):String(m.v),l=sg[sg.length-1];if(l&&l[2]==v&&m.t-l[1]<Math.max(3,20/(c.hz||1)))l[1]=m.t;else{if(l&&m.t-l[1]<3)l[1]=m.t;sg.push([m.t,m.t,v])}}A.lanes.push({name:c.name,sg})}
 const lg=new Map;for(const m of B.T.get('/rosout')?.m||[]){if(m.v.l<30)continue;const k=m.v.n+'|'+m.v.m.replace(/[-\d.]+/g,'#').slice(0,90),e=lg.get(k);e?(e.c++,e.b=m.t):lg.set(k,{l:m.v.l,n:m.v.n,m:m.v.m,c:1,a:m.t,b:m.t})}A.logs=[...lg.values()].sort((a,b)=>b.l-a.l||b.c-a.c);const er=A.logs.filter(l=>l.l>=40);if(er.length)say('warn','오류 로그가 있습니다',`ERROR 이상이 ${er.reduce((a,b)=>a+b.c,0)}번 나왔습니다. 가장 많은 것은 ${er[0].n}의 메시지입니다.`,'logs');
 const o2={bad:0,warn:1,good:2};A.F.sort((a,b)=>o2[a.lv]-o2[b.lv]);return A}
return{load,run,roles,options,TY,at,pts,LIM}})();
