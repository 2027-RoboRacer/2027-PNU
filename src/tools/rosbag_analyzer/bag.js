// ROS 2 bag(.db3) 리더: 파일을 조각으로 읽으므로 큰 bag도 메모리에 다 올리지 않는다.
window.Bag=(()=>{
const TD=new TextDecoder();
class Src{constructor(f){this.f=f;this.B=1<<22;this.c=new Map}
 async block(i){let b=this.c.get(i);if(b){this.c.delete(i);this.c.set(i,b);return b}b=new Uint8Array(await this.f.slice(i*this.B,(i+1)*this.B).arrayBuffer());this.c.set(i,b);if(this.c.size>12)this.c.delete(this.c.keys().next().value);return b}
 async page(n,sz){const o=(n-1)*sz,i=Math.floor(o/this.B),b=this.c.get(i)||await this.block(i),p=b.subarray(o-i*this.B,o-i*this.B+sz);if(p.length<sz)throw Error('파일이 중간에 끊겼습니다. 녹화가 정상 종료되지 않았거나 복사가 덜 된 파일입니다.');return p}}
const vi=(b,p)=>{let v=0;for(let i=0;i<8;i++){const x=b[p++];v=v*128+(x&127);if(x<128)return[v,p]}return[v*256+b[p++],p]};
const int=(b,p,n)=>{let v=b[p]>127?b[p]-256:b[p];for(let i=1;i<n;i++)v=v*256+b[p+i];return v};
const LEN=[0,1,2,3,4,6,8,8,0,0];
async function open(file){const h=new Uint8Array(await file.slice(0,100).arrayBuffer()),m=TD.decode(h.subarray(0,15));
 if(h[0]==0x89&&TD.decode(h.subarray(1,5))=='MCAP')throw Error('MCAP 형식 bag입니다. 이 도구는 SQLite(.db3)만 읽습니다. 먼저 변환해 주세요: ros2 bag convert -i <bag> -o out.yaml (storage_id: sqlite3)');
 if(h[0]==0x28&&h[1]==0xb5)throw Error('zstd로 압축된 bag입니다. 터미널에서 unzstd 파일이름.db3.zstd 로 푼 뒤 .db3을 넣어 주세요.');
 if(m!='SQLite format 3')throw Error('rosbag .db3 파일이 아닙니다: '+file.name);
 let sz=h[16]*256+h[17];if(sz==1)sz=65536;const src=new Src(file),us=sz-h[20];
 // 테이블 b-tree를 순서대로 방문. cb(셀 읽기 도우미)
 async function walk(root,cb){const st=[root];while(st.length){const n=st.pop(),p=await src.page(n,sz),o=n==1?100:0,t=p[o],c=p[o+3]*256+p[o+4];
  if(t==5){const ch=[];for(let i=0;i<c;i++){const q=p[o+12+2*i]*256+p[o+13+2*i];ch.push(((p[q]<<24|p[q+1]<<16|p[q+2]<<8|p[q+3])>>>0))}ch.push((p[o+8]<<24|p[o+9]<<16|p[o+10]<<8|p[o+11])>>>0);for(let i=ch.length;i--;)st.push(ch[i])}
  else if(t==13)for(let i=0;i<c;i++){let q=p[o+8+2*i]*256+p[o+9+2*i],len,id;[len,q]=vi(p,q);[id,q]=vi(p,q);const X=us-35,M=Math.floor((us-12)*32/255)-23,K=M+(len-M)%(us-4),loc=len<=X?len:K<=X?K:M;const r=cb(id,p.subarray(q,q+loc),len,async()=>{if(loc==len)return p.slice(q,q+loc);const out=new Uint8Array(len);out.set(p.subarray(q,q+loc));let w=loc,nx=(p[q+loc]<<24|p[q+loc+1]<<16|p[q+loc+2]<<8|p[q+loc+3])>>>0;while(w<len&&nx){const z=await src.page(nx,sz),k=Math.min(us-4,len-w);out.set(z.subarray(4,4+k),w);w+=k;nx=(z[0]<<24|z[1]<<16|z[2]<<8|z[3])>>>0}return out});if(r)await r}
  else throw Error('파일 구조가 손상된 것 같습니다 (페이지 '+n+').')}}
 const cols=b=>{let[hl,p]=vi(b,0),d=hl;const r=[];while(p<hl){let t;[t,p]=vi(b,p);const n=t<12?LEN[t]:(t-12)>>1;r.push([t,d,n]);d+=n}return r};
 const val=(b,[t,d,n])=>t==8?0:t==9?1:t==0?null:t<7?int(b,d,n):t==7?new DataView(b.buffer,b.byteOffset+d).getFloat64(0):t%2?TD.decode(b.subarray(d,d+n)):b.subarray(d,d+n);
 const tab={};await walk(1,async(id,b,l,full)=>{const f=await full(),c=cols(f);tab[val(f,c[1])]={root:val(f,c[3]),sql:val(f,c[4])}});
 if(!tab.topics||!tab.messages)throw Error('rosbag 테이블(topics, messages)이 없습니다: '+file.name);
 const names=s=>s.slice(s.indexOf('(')+1).split(',').map(x=>x.trim().split(/\s+/)[0]),ti=names(tab.topics.sql),mi=names(tab.messages.sql);
 const topics=new Map;await walk(tab.topics.root,async(id,b,l,full)=>{const f=await full(),c=cols(f);topics.set(id,{name:val(f,c[ti.indexOf('name')]),type:val(f,c[ti.indexOf('type')])})});
 const iT=mi.indexOf('topic_id'),iS=mi.indexOf('timestamp'),iD=mi.indexOf('data');
 return{topics,size:file.size,async each(cb){let seen=0;await walk(tab.messages.root,(id,b,len,full)=>{const c=cols(b),tp=val(b,c[iT]),ts=val(b,c[iS]);seen+=len+20;const r=cb(topics.get(tp),ts,async()=>{const f=await full();return f.subarray(c[iD][1],c[iD][1]+c[iD][2])},c[iD][2],seen);return r})}}}
// CDR 해석
class R{constructor(b){this.d=new DataView(b.buffer,b.byteOffset+4,b.length-4);this.b=b.subarray(4);this.l=(b[1]&1)==1;this.p=0}
 a(n){this.p=Math.ceil(this.p/n)*n;const q=this.p;this.p+=n;return q}
 u8(){return this.d.getUint8(this.p++)}i32(){return this.d.getInt32(this.a(4),this.l)}u32(){return this.d.getUint32(this.a(4),this.l)}f32(){return this.d.getFloat32(this.a(4),this.l)}f64(){return this.d.getFloat64(this.a(8),this.l)}
 str(){const n=this.u32(),s=TD.decode(this.b.subarray(this.p,this.p+Math.max(0,n-1)));this.p+=n;return s}
 hdr(){const s=this.i32(),n=this.u32();return{t:s+n/1e9,f:this.str()}}
 pose(){const x=this.f64(),y=this.f64();this.f64();return{x,y,yaw:this.q()}}q(){const x=this.f64(),y=this.f64(),z=this.f64(),w=this.f64();return Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))}}
const D={
'nav_msgs/msg/Odometry':r=>{const h=r.hdr();r.str();const p=r.pose();for(let i=0;i<36;i++)r.f64();return{f:h.f,...p,v:r.f64()}},
'geometry_msgs/msg/PoseStamped':r=>{const h=r.hdr();return{f:h.f,...r.pose()}},
'geometry_msgs/msg/PoseWithCovarianceStamped':r=>{const h=r.hdr();return{f:h.f,...r.pose()}},
'ackermann_msgs/msg/AckermannDriveStamped':r=>{r.hdr();const s=r.f32();r.f32();return{steer:s,v:r.f32()}},
'std_msgs/msg/String':r=>r.str(),'std_msgs/msg/Bool':r=>r.u8()!=0,'std_msgs/msg/Float64':r=>r.f64(),'std_msgs/msg/Float32':r=>r.f32(),
'f110_msgs/msg/StateMachine':r=>{r.hdr();return r.u8()},
'rcl_interfaces/msg/Log':r=>{r.i32();r.u32();const l=r.u8();return{l,n:r.str(),m:r.str()}},
'nav_msgs/msg/OccupancyGrid':r=>{const h=r.hdr();r.i32();r.u32();const res=r.f32(),w=r.u32(),hh=r.u32(),o=r.pose(),n=r.u32();return{f:h.f,res,w,h:hh,ox:o.x,oy:o.y,oyaw:o.yaw,d:new Int8Array(r.b.slice(r.p,r.p+n).buffer)}},
'sensor_msgs/msg/LaserScan':r=>{const h=r.hdr(),a0=r.f32();r.f32();const da=r.f32();r.f32();r.f32();const lo=r.f32(),hi=r.f32(),n=r.u32(),v=new Float32Array(n);for(let i=0;i<n;i++)v[i]=r.f32();return{f:h.f,a0,da,lo,hi,r:v}},
'tf2_msgs/msg/TFMessage':r=>{const n=r.u32(),o=[];for(let i=0;i<n;i++){const h=r.hdr(),c=r.str(),p=r.pose();o.push({f:h.f,c,...p})}return o},
'f110_msgs/msg/WpntArray':r=>{const h=r.hdr(),n=r.u32(),o={f:h.f,n,s:[],x:[],y:[],dr:[],dl:[],psi:[],k:[],v:[],a:[]};for(let i=0;i<n;i++){r.i32();o.s.push(r.f64());r.f64();for(const k of['x','y','dr','dl','psi','k','v','a'])o[k].push(r.f64())}return o}};
return{open,types:D,decode:(t,b)=>D[t](new R(b))}})();
