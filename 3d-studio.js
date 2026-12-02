(function(){
'use strict';
/* ================= math (own code, column-major mat4) ================= */
function m4(){var m=new Float32Array(16);m[0]=m[5]=m[10]=m[15]=1;return m;}
function m4mul(a,b,o){o=o||new Float32Array(16);
 for(var c=0;c<4;c++)for(var r=0;r<4;r++){var s=0;
  for(var k=0;k<4;k++)s+=a[k*4+r]*b[c*4+k];o[c*4+r]=s;}return o;}
function m4persp(fovy,asp,n,f){var m=new Float32Array(16),t=1/Math.tan(fovy/2);
 m[0]=t/asp;m[5]=t;m[10]=(f+n)/(n-f);m[11]=-1;m[14]=2*f*n/(n-f);return m;}
function m4lookAt(e,t,up){var zx=e[0]-t[0],zy=e[1]-t[1],zz=e[2]-t[2];
 var zl=Math.hypot(zx,zy,zz);zx/=zl;zy/=zl;zz/=zl;
 var xx=up[1]*zz-up[2]*zy,xy=up[2]*zx-up[0]*zz,xz=up[0]*zy-up[1]*zx;
 var xl=Math.hypot(xx,xy,xz)||1;xx/=xl;xy/=xl;xz/=xl;
 var yx=zy*xz-zz*xy,yy=zz*xx-zx*xz,yz=zx*xy-zy*xx;
 var m=new Float32Array(16);
 m[0]=xx;m[1]=yx;m[2]=zx;m[4]=xy;m[5]=yy;m[6]=zy;m[8]=xz;m[9]=yz;m[10]=zz;m[15]=1;
 m[12]=-(xx*e[0]+xy*e[1]+xz*e[2]);m[13]=-(yx*e[0]+yy*e[1]+yz*e[2]);m[14]=-(zx*e[0]+zy*e[1]+zz*e[2]);
 return m;}
function m4invert(m){var o=new Float32Array(16),i;
 var a00=m[0],a01=m[1],a02=m[2],a03=m[3],a10=m[4],a11=m[5],a12=m[6],a13=m[7],
     a20=m[8],a21=m[9],a22=m[10],a23=m[11],a30=m[12],a31=m[13],a32=m[14],a33=m[15];
 var b00=a00*a11-a01*a10,b01=a00*a12-a02*a10,b02=a00*a13-a03*a10,b03=a01*a12-a02*a11,
     b04=a01*a13-a03*a11,b05=a02*a13-a03*a12,b06=a20*a31-a21*a30,b07=a20*a32-a22*a30,
     b08=a20*a33-a23*a30,b09=a21*a32-a22*a31,b10=a21*a33-a23*a31,b11=a22*a33-a23*a32;
 var det=b00*b11-b01*b10+b02*b09+b03*b08-b04*b07+b05*b06;
 if(!det)return m4();det=1/det;
 o[0]=(a11*b11-a12*b10+a13*b09)*det;o[1]=(a02*b10-a01*b11-a03*b09)*det;
 o[2]=(a31*b05-a32*b04+a33*b03)*det;o[3]=(a22*b04-a21*b05-a23*b03)*det;
 o[4]=(a12*b08-a10*b11-a13*b07)*det;o[5]=(a00*b11-a02*b08+a03*b07)*det;
 o[6]=(a32*b02-a30*b05-a33*b01)*det;o[7]=(a20*b05-a22*b02+a23*b01)*det;
 o[8]=(a10*b10-a11*b08+a13*b06)*det;o[9]=(a01*b08-a00*b10-a03*b06)*det;
 o[10]=(a30*b04-a31*b02+a33*b00)*det;o[11]=(a21*b02-a20*b04-a23*b00)*det;
 o[12]=(a11*b07-a10*b09-a12*b06)*det;o[13]=(a00*b09-a01*b07+a02*b06)*det;
 o[14]=(a31*b01-a30*b03-a32*b00)*det;o[15]=(a20*b03-a21*b01+a22*b00)*det;
 return o;}
function m4compose(t,r,s){ /* r: euler XYZ radians */
 var cx=Math.cos(r[0]),sx=Math.sin(r[0]),cy=Math.cos(r[1]),sy=Math.sin(r[1]),cz=Math.cos(r[2]),sz=Math.sin(r[2]);
 var m=new Float32Array(16);
 m[0]=cy*cz*s[0];            m[1]=(sx*sy*cz+cx*sz)*s[0]; m[2]=(sx*sz-cx*sy*cz)*s[0];
 m[4]=-cy*sz*s[1];           m[5]=(cx*cz-sx*sy*sz)*s[1]; m[6]=(cx*sy*sz+sx*cz)*s[1];
 m[8]=sy*s[2];               m[9]=-sx*cy*s[2];           m[10]=cx*cy*s[2];
 m[12]=t[0];m[13]=t[1];m[14]=t[2];m[15]=1;return m;}
function m4point(m,p){var x=p[0],y=p[1],z=p[2];
 var w=m[3]*x+m[7]*y+m[11]*z+m[15]||1;
 return [(m[0]*x+m[4]*y+m[8]*z+m[12])/w,(m[1]*x+m[5]*y+m[9]*z+m[13])/w,(m[2]*x+m[6]*y+m[10]*z+m[14])/w];}
function v3sub(a,b){return [a[0]-b[0],a[1]-b[1],a[2]-b[2]];}
function v3cross(a,b){return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];}
function v3dot(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
function v3norm(a){var l=Math.hypot(a[0],a[1],a[2])||1;return [a[0]/l,a[1]/l,a[2]/l];}
/* ================= geometry generators ================= */
function geoBox(){var p=[],n=[],ix=[],uv=[],f=[[0,0,1],[0,0,-1],[1,0,0],[-1,0,0],[0,1,0],[0,-1,0]];
 for(var i=0;i<6;i++){var d=f[i],u=Math.abs(d[1])>0.5?[1,0,0]:[0,1,0],v=v3cross(d,u);
  var b=i*4;
  for(var j=0;j<4;j++){var su=(j&1)?0.5:-0.5,sv=(j&2)?0.5:-0.5;
   p.push(d[0]*0.5+u[0]*su+v[0]*sv,d[1]*0.5+u[1]*su+v[1]*sv,d[2]*0.5+u[2]*su+v[2]*sv);
   n.push(d[0],d[1],d[2]);uv.push(su+0.5,sv+0.5);}
  ix.push(b,b+1,b+2,b+2,b+1,b+3);}
 return {pos:new Float32Array(p),nrm:new Float32Array(n),uv:new Float32Array(uv),idx:new Uint16Array(ix)};}
function geoSphere(seg,rings){seg=seg||20;rings=rings||14;var p=[],n=[],ix=[],uv=[];
 for(var r=0;r<=rings;r++){var phi=Math.PI*r/rings,sp=Math.sin(phi),cp=Math.cos(phi);
  for(var s=0;s<=seg;s++){var th=2*Math.PI*s/seg,x=sp*Math.cos(th),y=cp,z=sp*Math.sin(th);
   p.push(x/2,y/2,z/2);n.push(x,y,z);uv.push(s/seg,r/rings);}}
 for(var r2=0;r2<rings;r2++)for(var s2=0;s2<seg;s2++){var a=r2*(seg+1)+s2,b=a+seg+1;
  ix.push(a,b,a+1,b,b+1,a+1);}
 return {pos:new Float32Array(p),nrm:new Float32Array(n),uv:new Float32Array(uv),idx:new Uint16Array(ix)};}
function geoCylinder(seg){seg=seg||24;var p=[],n=[],ix=[],uv=[],i;
 for(i=0;i<=seg;i++){var th=2*Math.PI*i/seg,c=Math.cos(th),s=Math.sin(th);
  p.push(c/2,-0.5,s/2);n.push(c,0,s);p.push(c/2,0.5,s/2);n.push(c,0,s);
  uv.push(i/seg,0);uv.push(i/seg,1);}
 for(i=0;i<seg;i++){var b=i*2;ix.push(b,b+2,b+1,b+1,b+2,b+3);}
 var ci=p.length/3;
 for(i=0;i<=seg;i++){var th2=2*Math.PI*i/seg,c2=Math.cos(th2),s2=Math.sin(th2);
  p.push(c2/2,0.5,s2/2);n.push(0,1,0);
  p.push(0,0.5,0);n.push(0,1,0);
  uv.push(c2/2+0.5,s2/2+0.5);uv.push(0.5,0.5);}
 for(i=0;i<seg;i++){var t=ci+i*2;ix.push(t,t+1,t+2);}
 var bi=p.length/3;
 for(i=0;i<=seg;i++){var th3=2*Math.PI*i/seg,c3=Math.cos(th3),s3=Math.sin(th3);
  p.push(c3/2,-0.5,s3/2);n.push(0,-1,0);
  p.push(0,-0.5,0);n.push(0,-1,0);
  uv.push(c3/2+0.5,s3/2+0.5);uv.push(0.5,0.5);}
 for(i=0;i<seg;i++){var t2=bi+i*2;ix.push(t2,t2+2,t2+1);}
 return {pos:new Float32Array(p),nrm:new Float32Array(n),uv:new Float32Array(uv),idx:new Uint16Array(ix)};}
function geoPlane(){return {pos:new Float32Array([-0.5,0,-0.5, 0.5,0,-0.5, -0.5,0,0.5, 0.5,0,0.5]),
 nrm:new Float32Array([0,1,0,0,1,0,0,1,0,0,1,0]),uv:new Float32Array([0,0,1,0,0,1,1,1]),
 idx:new Uint16Array([0,2,1,1,2,3])};}
/* ================= editable mesh (polygon soup, flat-shaded) ================= */
function soupify(geo){ /* unweld to per-triangle corners */
 var p=[],idx=geo.idx;
 for(var i=0;i<idx.length;i++){var k=idx[i]*3;
  p.push(geo.pos[k],geo.pos[k+1],geo.pos[k+2]);}
 return p;}
function soupNormals(p){var n=new Float32Array(p.length);
 for(var i=0;i<p.length;i+=9){
  var ux=p[i+3]-p[i],uy=p[i+4]-p[i+1],uz=p[i+5]-p[i+2],
      vx=p[i+6]-p[i],vy=p[i+7]-p[i+1],vz=p[i+8]-p[i+2];
  var nx=uy*vz-uz*vy,ny=uz*vx-ux*vz,nz=ux*vy-uy*vx,l=Math.hypot(nx,ny,nz)||1;
  for(var j=0;j<3;j++){n[i+j*3]=nx/l;n[i+j*3+1]=ny/l;n[i+j*3+2]=nz/l;}}
 return n;}
function triNormal(p,t){var i=t*9;
 var ux=p[i+3]-p[i],uy=p[i+4]-p[i+1],uz=p[i+5]-p[i+2],
     vx=p[i+6]-p[i],vy=p[i+7]-p[i+1],vz=p[i+8]-p[i+2];
 return v3norm([uy*vz-uz*vy,uz*vx-ux*vz,ux*vy-uy*vx]);}
function weldGroups(p){var map={},groups=[];
 for(var i=0;i<p.length;i+=3){var k=p[i].toFixed(4)+','+p[i+1].toFixed(4)+','+p[i+2].toFixed(4);
  if(map[k]===undefined){map[k]=[];groups.push(map[k]);}
  map[k].push(i/3);}
 return groups;}
function editExtrude(ed,t,h){var p=ed.p,i=t*9,n=triNormal(p,t);
 var cor=[[p[i],p[i+1],p[i+2]],[p[i+3],p[i+4],p[i+5]],[p[i+6],p[i+7],p[i+8]]];
 var top=cor.map(function(c){return [c[0]+n[0]*h,c[1]+n[1]*h,c[2]+n[2]*h];});
 for(var j=0;j<3;j++){var a=cor[j],b=cor[(j+1)%3],ta=top[j],tb=top[(j+1)%3];
  p.push(a[0],a[1],a[2], b[0],b[1],b[2], tb[0],tb[1],tb[2]);
  p.push(a[0],a[1],a[2], tb[0],tb[1],tb[2], ta[0],ta[1],ta[2]);}
 for(var j2=0;j2<3;j2++){var c=i+j2*3;
  p[c]=top[j2][0];p[c+1]=top[j2][1];p[c+2]=top[j2][2];}
 ed.tris=p.length/9;refreshEdit(ed);}
function editInset(ed,t,f){var p=ed.p,i=t*9;
 var cx=(p[i]+p[i+3]+p[i+6])/3,cy=(p[i+1]+p[i+4]+p[i+7])/3,cz=(p[i+2]+p[i+5]+p[i+8])/3;
 for(var j=0;j<3;j++){var c=i+j*3;
  p[c]=cx+(p[c]-cx)*f;p[c+1]=cy+(p[c+1]-cy)*f;p[c+2]=cz+(p[c+2]-cz)*f;}
 refreshEdit(ed);}
function editVertMove(ed,group,delta){var p=ed.p;
 group.forEach(function(vi){var c=vi*3;
  p[c]+=delta[0];p[c+1]+=delta[1];p[c+2]+=delta[2];});
 refreshEdit(ed);}
function refreshEdit(ed){ed.rad=0;
 for(var i=0;i<ed.p.length;i+=3)
  ed.rad=Math.max(ed.rad,Math.hypot(ed.p[i],ed.p[i+1],ed.p[i+2]));
 ed.groups=weldGroups(ed.p);}
function nodeRad(nd){return nd.edit?nd.edit.rad:(nd.genMesh?nd.genMesh.rad:RAD[nd.type]);}
function nodeGeo(nd){ /* geometry for draw/export: edit soup, generated, or shared */
 if(nd.genMesh&&!nd.edit)return nd.genMesh;
 if(nd.edit){var p=nd.edit.p,n=soupNormals(p),idx=new Uint16Array(p.length/3);
  for(var i=0;i<idx.length;i++)idx[i]=i;
  return {pos:new Float32Array(p),nrm:n,idx:idx};}
 return GEO[nd.type];}
function geoGrid(size,div){var p=[],h=size/2,st=size/div;
 for(var i=0;i<=div;i++){var v=-h+i*st;
  p.push(-h,0,v, h,0,v, v,0,-h, v,0,h);}
 return new Float32Array(p);}
/* ================= state ================= */
var S={nodes:[],sel:null,selSet:[],multi:false,editing:null,cam:{t:[0,0.55,0],d:8.4,th:0.7,ph:1.0,fov:50*Math.PI/180},
 lights:[{id:'L1',type:'dir',dir:[-0.6,-1,-0.45],pos:[2,3,2],col:'#ffffff',i:1.15}],
 bg:'#070c15',ground:'#04070d',groundOn:false,shadow:false,shadowSoft:1,fast:false,grid:true,snap:false};
var SNAP=0.5,SNAP_ANG=15;
function SNAP_SC(){return Math.min(0.5,Math.max(0.1,SNAP));}
function snapVec(v){return [Math.round(v[0]/SNAP)*SNAP,Math.round(v[1]/SNAP)*SNAP,Math.round(v[2]/SNAP)*SNAP];}
var TRI_MAX=60000,nextId=1,dirty=true,resScale=1,interacting=0;
var NAMES={box:'مكعب',sphere:'كرة',cylinder:'أسطوانة',plane:'مستوٍ',grp:'مجموعة'};
var SVG_EYE='<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round"><path d="M2.2 12S6 6.2 12 6.2 21.8 12 21.8 12 18 17.8 12 17.8 2.2 12 2.2 12z"/><circle cx="12" cy="12" r="2.6"/></svg>';
var SVG_EYE_OFF='<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round"><path d="M3.4 8.2C2.7 9.4 2.2 10.6 2.2 12c0 0 3.8 5.8 9.8 5.8 1.6 0 3-.4 4.2-1"/><path d="M9.6 6.6c.8-.2 1.6-.4 2.4-.4 6 0 9.8 5.8 9.8 5.8-.5.8-1.3 1.8-2.3 2.7"/><path d="M4 4l16 16"/></svg>';
var SVG_LOCK='<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round"><rect x="5" y="10.6" width="14" height="9.4" rx="2.2"/><path d="M8.2 10.6V7.8a3.8 3.8 0 0 1 7.6 0v2.8"/></svg>';
var SVG_UNLOCK='<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round"><rect x="5" y="10.6" width="14" height="9.4" rx="2.2"/><path d="M8.2 10.6V7.8a3.8 3.8 0 0 1 7.2-1.4"/></svg>';
var SVG_TRASH='<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round"><path d="M4.5 7h15"/><path d="M9.5 7V5.2h5V7"/><path d="M7.2 7l1 12.2h7.6L16.8 7"/></svg>';
var GEO={},RAD={box:0.87,sphere:0.5,cylinder:0.71,plane:0.71};
function nodeTris(nd){if(nd.edit)return nd.edit.tris;if(nd.genMesh)return nd.genMesh.tris;var g=GEO[nd.type];return g?g.idx.length/3:0;}
function sceneTris(){var t=0;for(var i=0;i<S.nodes.length;i++)t+=nodeTris(S.nodes[i]);return t;}
function addNode(type,noSelect){
 var addT=GEO[type]?GEO[type].idx.length/3:0;
 if(sceneTris()+addT>TRI_MAX){toast('وصلنا لحد المثلثات المسموح — احذف جسمًا أولًا');return null;}
 var n={id:'n'+nextId,type:type,name:NAMES[type]+' '+(nextId++),
  pos:[0,type==='plane'?0.01:0.5,0],rot:[0,0,0],scale:[1,1,1],visible:true,
  mat:{color:'#4f8fdd',metal:0.1,rough:0.55}};
 S.nodes.push(n);if(!noSelect)S.sel=n.id;dirty=true;commit();refreshTree();refreshPanels();return n;}
function selNode(){for(var i=0;i<S.nodes.length;i++)if(S.nodes[i].id===S.sel)return S.nodes[i];return null;}
function selList(){if(!S.multi||!S.selSet.length)return S.sel?[selNode()].filter(Boolean):[];
 return S.nodes.filter(function(n){return S.selSet.indexOf(n.id)>=0;});}
function setSel(id,toggle){
 if(S.editing&&id!==S.editing.nodeId)editExit();
 if(S.multi&&toggle){var i=S.selSet.indexOf(id);
  if(i>=0)S.selSet.splice(i,1);else S.selSet.push(id);
  S.sel=S.selSet.length?S.selSet[S.selSet.length-1]:null;}
 else{S.sel=id;S.selSet=id?[id]:[];}
 dirty=true;refreshTree();refreshPanels();}
function selCentroid(){var L=selList();if(!L.length)return null;
 var c=[0,0,0];L.forEach(function(n){var w=worldPosOf(n);c[0]+=w[0];c[1]+=w[1];c[2]+=w[2];});
 return [c[0]/L.length,c[1]/L.length,c[2]/L.length];}
/* ================= GL init ================= */
var cv=document.getElementById('cv'),gl=null,isGL2=false;
function initGL(){
 gl=cv.getContext('webgl2',{antialias:true,alpha:false,preserveDrawingBuffer:false});
 if(gl){isGL2=true;return true;}
 gl=cv.getContext('webgl',{antialias:true,alpha:false,preserveDrawingBuffer:false})||
    cv.getContext('experimental-webgl',{antialias:true,alpha:false,preserveDrawingBuffer:false});
 if(gl&&!gl.getExtension('OES_element_index_uint')){gl=null;return false;}
 return !!gl;}
var VS=['attribute vec3 aP;attribute vec3 aN;attribute vec2 aUV;uniform mat4 uMVP;uniform mat4 uM;',
 'varying vec3 vN;varying vec3 vW;varying vec2 vUV;',
 'void main(){vec4 w=uM*vec4(aP,1.0);vW=w.xyz;vN=mat3(uM[0].xyz,uM[1].xyz,uM[2].xyz)*aN;',
 'vUV=aUV;gl_Position=uMVP*vec4(aP,1.0);}'].join('\n');
var FS_PBR=['precision mediump float;varying vec3 vN;varying vec3 vW;varying vec2 vUV;',
 'uniform vec3 uCol;uniform float uMetal;uniform float uRough;uniform float uEmis;uniform float uAlpha;',
 'uniform vec3 uLDir[3];uniform vec3 uLPos[3];uniform vec3 uLCol[3];',
 'uniform float uLInt[3];uniform float uLType[3];uniform vec2 uLCone[3];uniform int uLN;',
 'uniform vec3 uEye;uniform sampler2D uTex;uniform float uUseTex;',
 'uniform sampler2D uShadowTex;uniform mat4 uShadowVP;uniform float uShadowOn;',
 'uniform float uShadowTexel;uniform float uShadowSoft;uniform int uSunIdx;',
 'float unpackD(vec4 v){return dot(v,vec4(1.0/16777216.0,1.0/65536.0,1.0/256.0,1.0));}',
 'float shadowAt(vec3 wp){',
 ' if(uShadowOn<0.5)return 1.0;',
 ' vec4 sc=uShadowVP*vec4(wp,1.0);vec3 p=sc.xyz/max(sc.w,0.0001);p=p*0.5+0.5;',
 ' if(p.x<0.002||p.x>0.998||p.y<0.002||p.y>0.998||p.z>1.0)return 1.0;',
 ' float bias=0.0035,sum=0.0;',
 ' for(int y=-1;y<=1;y++){for(int x=-1;x<=1;x++){',
 '  float d=unpackD(texture2D(uShadowTex,p.xy+vec2(float(x),float(y))*uShadowTexel*uShadowSoft));',
 '  sum+=((p.z-bias)>d)?0.0:1.0;}}',
 ' return sum/9.0;}',
 'vec3 oneLight(vec3 N,vec3 V,vec3 base,float metal,float rough,',
 ' vec3 ldir,vec3 lpos,float ltype,vec2 lcone,vec3 lcol,float lint){',
 ' if(lint<=0.0)return vec3(0.0);',
 ' vec3 L;float att=1.0;',
 ' if(ltype>0.5){vec3 dv=lpos-vW;float dist=length(dv);L=dv/max(dist,0.001);',
 '  att=1.0/(1.0+0.10*dist+0.03*dist*dist);',
 ' if(ltype>1.5)att*=smoothstep(lcone.x,lcone.y,dot(-L,normalize(ldir)));}',
 ' else L=normalize(-ldir);',
 ' vec3 H=normalize(L+V);float nl=max(dot(N,L),0.0);',
 ' if(nl<=0.0)return vec3(0.0);',
 ' float r=max(rough,0.05);float a=r*r;',
 ' float nh=max(dot(N,H),0.0);float a2=a*a;',
 ' float dn=(nh*nh*(a2-1.0)+1.0);float D=a2/(3.14159*dn*dn);',
 ' float k=(r+1.0)*(r+1.0)/8.0;',
 ' float gv=max(dot(N,V),0.0);',
 ' float G=(nl/(nl*(1.0-k)+k))*(gv/(gv*(1.0-k)+k));',
 ' vec3 F0=mix(vec3(0.04),base,metal);',
 ' vec3 F=F0+(1.0-F0)*pow(1.0-max(dot(H,V),0.0),5.0);',
 ' vec3 spec=F*D*G/max(4.0*nl*gv,0.001);',
 ' vec3 diff=(1.0-F)*(1.0-metal)*base/3.14159;',
 ' return (diff+spec)*lcol*lint*nl*att;}',
 'void main(){vec3 uColT=uCol*(uUseTex>0.5?texture2D(uTex,vUV).rgb:vec3(1.0));',
 'vec3 N=normalize(vN);vec3 V=normalize(uEye-vW);',
 'vec3 amb=uColT*mix(0.22,0.06,uMetal);',
 'float sh=mix(0.42,1.0,shadowAt(vW+N*0.045));',
 'vec3 l0=oneLight(N,V,uColT,uMetal,uRough,uLDir[0],uLPos[0],uLType[0],uLCone[0],uLCol[0],uLInt[0]);',
 'vec3 l1=oneLight(N,V,uColT,uMetal,uRough,uLDir[1],uLPos[1],uLType[1],uLCone[1],uLCol[1],uLInt[1]);',
 'vec3 l2=oneLight(N,V,uColT,uMetal,uRough,uLDir[2],uLPos[2],uLType[2],uLCone[2],uLCol[2],uLInt[2]);',
 'if(uSunIdx==0)l0*=sh;else if(uSunIdx==1)l1*=sh;else if(uSunIdx==2)l2*=sh;',
 'vec3 c=amb+l0+l1+l2+uColT*uEmis*2.0;',
 'c=c/(c+vec3(1.0));c=pow(c,vec3(0.4545));gl_FragColor=vec4(c,uAlpha);}'].join('\n');
var FS_FAST=['precision mediump float;varying vec3 vN;varying vec3 vW;varying vec2 vUV;',
 'uniform vec3 uCol;uniform float uMetal;uniform float uRough;uniform float uEmis;uniform float uAlpha;',
 'uniform vec3 uLDir[3];uniform vec3 uLPos[3];uniform vec3 uLCol[3];',
 'uniform float uLInt[3];uniform float uLType[3];uniform vec2 uLCone[3];uniform int uLN;',
 'uniform vec3 uEye;uniform sampler2D uTex;uniform float uUseTex;',
 'uniform sampler2D uShadowTex;uniform mat4 uShadowVP;uniform float uShadowOn;',
 'uniform float uShadowTexel;uniform float uShadowSoft;uniform int uSunIdx;',
 'float unpackD(vec4 v){return dot(v,vec4(1.0/16777216.0,1.0/65536.0,1.0/256.0,1.0));}',
 'float shadowAt(vec3 wp){',
 ' if(uShadowOn<0.5)return 1.0;',
 ' vec4 sc=uShadowVP*vec4(wp,1.0);vec3 p=sc.xyz/max(sc.w,0.0001);p=p*0.5+0.5;',
 ' if(p.x<0.002||p.x>0.998||p.y<0.002||p.y>0.998||p.z>1.0)return 1.0;',
 ' float d=unpackD(texture2D(uShadowTex,p.xy));',
 ' return ((p.z-0.0045)>d)?0.0:1.0;}',
 'vec3 oneLightF(vec3 N,vec3 V,vec3 base,float metal,float rough,',
 ' vec3 ldir,vec3 lpos,float ltype,vec2 lcone,vec3 lcol,float lint){',
 ' if(lint<=0.0)return vec3(0.0);',
 ' vec3 L;float att=1.0;',
 ' if(ltype>0.5){vec3 dv=lpos-vW;float dist=length(dv);L=dv/max(dist,0.001);',
 '  att=1.0/(1.0+0.10*dist+0.03*dist*dist);',
 ' if(ltype>1.5)att*=smoothstep(lcone.x,lcone.y,dot(-L,normalize(ldir)));}',
 ' else L=normalize(-ldir);',
 ' float nl=dot(N,L)*0.5+0.5;vec3 H=normalize(L+V);',
 ' float sp=pow(max(dot(N,H),0.0),mix(48.0,6.0,rough))*mix(0.15,0.7,metal);',
 ' return (base*(0.25+0.75*nl)*lcol+vec3(sp*nl))*lint*att;}',
 'void main(){vec3 uColT=uCol*(uUseTex>0.5?texture2D(uTex,vUV).rgb:vec3(1.0));',
 'vec3 N=normalize(vN);vec3 V=normalize(uEye-vW);',
 'float sh=mix(0.42,1.0,shadowAt(vW+N*0.045));',
 'vec3 l0=oneLightF(N,V,uColT,uMetal,uRough,uLDir[0],uLPos[0],uLType[0],uLCone[0],uLCol[0],uLInt[0]);',
 'vec3 l1=oneLightF(N,V,uColT,uMetal,uRough,uLDir[1],uLPos[1],uLType[1],uLCone[1],uLCol[1],uLInt[1]);',
 'vec3 l2=oneLightF(N,V,uColT,uMetal,uRough,uLDir[2],uLPos[2],uLType[2],uLCone[2],uLCol[2],uLInt[2]);',
 'if(uSunIdx==0)l0*=sh;else if(uSunIdx==1)l1*=sh;else if(uSunIdx==2)l2*=sh;',
 'vec3 c=l0+l1+l2+uColT*uEmis*1.6;',
 'c=pow(max(c,vec3(0.0)),vec3(0.4545));gl_FragColor=vec4(c,uAlpha);}'].join('\n');
var VS_DEPTH=['attribute vec3 aP;uniform mat4 uMVP;',
 'void main(){gl_Position=uMVP*vec4(aP,1.0);}'].join('\n');
var FS_DEPTH=['precision mediump float;',
 'vec4 packD(float d){vec4 bs=vec4(256.0*256.0*256.0,256.0*256.0,256.0,1.0);',
 ' vec4 bm=vec4(0.0,1.0/256.0,1.0/256.0,1.0/256.0);',
 ' vec4 r=fract(d*bs);r-=r.xxyz*bm;return r;}',
 'void main(){gl_FragColor=packD(gl_FragCoord.z);}'].join('\n');
var VS_LINE=['attribute vec3 aP;uniform mat4 uVP;uniform mat4 uM;',
 'void main(){gl_Position=uVP*uM*vec4(aP,1.0);}'].join('\n');
var FS_LINE=['precision mediump float;uniform vec4 uC;',
 'void main(){gl_FragColor=uC;}'].join('\n');
function sh(type,src){var s=gl.createShader(type);gl.shaderSource(s,src);gl.compileShader(s);
 if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw new Error('shader: '+gl.getShaderInfoLog(s));return s;}
function prog(vs,fs){var p=gl.createProgram();gl.attachShader(p,sh(gl.VERTEX_SHADER,vs));
 gl.attachShader(p,sh(gl.FRAGMENT_SHADER,fs));gl.linkProgram(p);
 if(!gl.getProgramParameter(p,gl.LINK_STATUS))throw new Error('link: '+gl.getProgramInfoLog(p));return p;}
var P={};
function mkPrograms(){
 P.pbr=prog(VS,FS_PBR);P.fast=prog(VS,FS_FAST);P.line=prog(VS_LINE,FS_LINE);
 P.depth=prog(VS_DEPTH,FS_DEPTH);
 ['pbr','fast'].forEach(function(k){var p=P[k];p.u={};
  ['uMVP','uM','uCol','uMetal','uRough','uEmis','uAlpha','uEye','uTex','uUseTex','uLN',
   'uShadowTex','uShadowVP','uShadowOn','uShadowTexel','uShadowSoft','uSunIdx'].forEach(function(u){p.u[u]=gl.getUniformLocation(p,u);});
  ['uLDir','uLPos','uLCol','uLInt','uLType','uLCone'].forEach(function(u){
   p.u[u]=gl.getUniformLocation(p,u+'[0]');});
  p.aP=gl.getAttribLocation(p,'aP');p.aN=gl.getAttribLocation(p,'aN');p.aUV=gl.getAttribLocation(p,'aUV');});
 P.line.uVP=gl.getUniformLocation(P.line,'uVP');P.line.uM=gl.getUniformLocation(P.line,'uM');
 P.line.uC=gl.getUniformLocation(P.line,'uC');P.line.aP=gl.getAttribLocation(P.line,'aP');
 P.depth.uMVP=gl.getUniformLocation(P.depth,'uMVP');
 P.depth.aP=gl.getAttribLocation(P.depth,'aP');}
function upload(geo){var g={v:gl.createBuffer(),n:gl.createBuffer(),i:gl.createBuffer(),cnt:geo.idx.length};
 gl.bindBuffer(gl.ARRAY_BUFFER,g.v);gl.bufferData(gl.ARRAY_BUFFER,geo.pos,gl.STATIC_DRAW);
 gl.bindBuffer(gl.ARRAY_BUFFER,g.n);gl.bufferData(gl.ARRAY_BUFFER,geo.nrm,gl.STATIC_DRAW);
 if(geo.uv){g.t=gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER,g.t);gl.bufferData(gl.ARRAY_BUFFER,geo.uv,gl.STATIC_DRAW);}
 gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,g.i);gl.bufferData(gl.ELEMENT_ARRAY_BUFFER,geo.idx,gl.STATIC_DRAW);
 return g;}
var G={};
function mkBuffers(){
 GEO.box=geoBox();GEO.sphere=geoSphere();GEO.cylinder=geoCylinder();GEO.plane=geoPlane();
 G.box=upload(GEO.box);G.sphere=upload(GEO.sphere);G.cylinder=upload(GEO.cylinder);G.plane=upload(GEO.plane);
 var gp=geoGrid(10,10);G.grid=gl.createBuffer();
 gl.bindBuffer(gl.ARRAY_BUFFER,G.grid);gl.bufferData(gl.ARRAY_BUFFER,gp,gl.STATIC_DRAW);G.gridCnt=gp.length/3;
 var ap=new Float32Array([-5,0,0,5,0,0, 0,0,0,0,2,0, 0,0,-5,0,0,5]);
 G.axis=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,G.axis);gl.bufferData(gl.ARRAY_BUFFER,ap,gl.STATIC_DRAW);}
/* ================= procedural patterns ================= */
function patternCanvas(kind,hex){
 var c=document.createElement('canvas');c.width=c.height=128;var x=c.getContext('2d');
 var rgb=hex2rgb(hex).map(function(v){return Math.round(v*255);});
 var alt='rgb('+rgb.join(',')+')';
 if(kind==='brick'){x.fillStyle='#d9d4cc';x.fillRect(0,0,128,128);
  for(var r=0;r<8;r++){var off=(r%2)*16;for(var q=-1;q<4;q++){var sh=Math.round(150+((r*7+q*13+((r*q)&3)*5)%5)*11);
   x.fillStyle='rgb('+sh+','+sh+','+sh+')';x.fillRect(q*32+off+1,r*16+1,30,14);}}}
 else if(kind==='wood'){x.fillStyle='#e6e6e6';x.fillRect(0,0,128,128);
  for(var wx=0;wx<128;wx++){var g=0.5+0.5*Math.sin(wx*0.35+Math.sin(wx*0.09)*3)*0.6+0.4*Math.sin(wx*1.7);var v=Math.round(165+g*60);
   x.fillStyle='rgb('+v+','+v+','+v+')';x.fillRect(wx,0,1,128);}
  for(var wy=0;wy<6;wy++){x.fillStyle='rgba(90,90,90,0.35)';x.fillRect(((wy*53)%120),((wy*37)%120),3+wy%3,1);}}
 else if(kind==='tiles'){x.fillStyle='#bdbdbd';x.fillRect(0,0,128,128);
  for(var ti=0;ti<4;ti++)for(var tj=0;tj<4;tj++){var tv=Math.round(226-((ti*5+tj*3)%4)*9);
   x.fillStyle='rgb('+tv+','+tv+','+tv+')';x.fillRect(ti*32+2,tj*32+2,28,28);}}
 else if(kind==='checker'){for(var i=0;i<8;i++)for(var j=0;j<8;j++){
  x.fillStyle=(i+j)%2?alt:'#ffffff';x.fillRect(i*16,j*16,16,16);}}
 else if(kind==='stripes'){for(var k=0;k<8;k++){
  x.fillStyle=k%2?alt:'#ffffff';x.fillRect(k*16,0,16,128);}}
 else{x.fillStyle='#ffffff';x.fillRect(0,0,128,128);
  var seed=2166136261;
  function rnd(){seed^=seed<<13;seed^=seed>>>17;seed^=seed<<5;seed>>>=0;return seed/4294967296;}
  for(var n2=0;n2<900;n2++){x.fillStyle=rnd()<0.5?alt:'#ffffff';
   x.fillRect(Math.floor(rnd()*128),Math.floor(rnd()*128),2,2);}}
 return c;}
function pngBytes(cnv){var du=cnv.toDataURL('image/png'),b64=du.slice(du.indexOf(',')+1),
 bin=atob(b64),out=new Uint8Array(bin.length);
 for(var i=0;i<bin.length;i++)out[i]=bin.charCodeAt(i);
 return out;}
function nodeTexture(nd){
 if(!nd.mat.pat||nd.edit)return null;
 var key=nd.mat.pat+':'+nd.mat.color;
 if(G['tex:'+nd.id]&&G['texk:'+nd.id]===key)return G['tex:'+nd.id];
 var t=gl.createTexture();gl.bindTexture(gl.TEXTURE_2D,t);
 gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,gl.RGBA,gl.UNSIGNED_BYTE,patternCanvas(nd.mat.pat,nd.mat.color));
 gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.LINEAR);
 gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.LINEAR);
 gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_S,gl.REPEAT);
 gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_T,gl.REPEAT);
 if(G['tex:'+nd.id])gl.deleteTexture(G['tex:'+nd.id]);
 G['tex:'+nd.id]=t;G['texk:'+nd.id]=key;
 return t;}
/* ================= lights ================= */
function packLights(){
 var dir=new Float32Array(9),pos=new Float32Array(9),col=new Float32Array(9),
  inten=new Float32Array(3),typ=new Float32Array(3),cone=new Float32Array(6),n=0;
 (S.lights||[]).forEach(function(l){
  if(n>=3)return;
  var c=hex2rgb(l.col||'#ffffff');
  col[n*3]=c[0];col[n*3+1]=c[1];col[n*3+2]=c[2];
  inten[n]=Math.max(0,l.i==null?1:l.i);
  if(l.type==='spot'){var p1=l.pos||[0,4,0],d1=v3norm(l.dir||[0,-1,0]),ao=clamp(l.ang==null?35:l.ang,5,80)*Math.PI/180,ai=ao*(1-clamp(l.pen==null?0.3:l.pen,0,0.95));
   pos[n*3]=p1[0];pos[n*3+1]=p1[1];pos[n*3+2]=p1[2];dir[n*3]=d1[0];dir[n*3+1]=d1[1];dir[n*3+2]=d1[2];
   typ[n]=2;cone[n*2]=Math.cos(ao);cone[n*2+1]=Math.cos(ai);}
  else if(l.type==='point'){var p0=l.pos||[2,3,2];
   pos[n*3]=p0[0];pos[n*3+1]=p0[1];pos[n*3+2]=p0[2];typ[n]=1;}
  else{var d0=v3norm(l.dir||[-0.6,-1,-0.45]);
   dir[n*3]=d0[0];dir[n*3+1]=d0[1];dir[n*3+2]=d0[2];typ[n]=0;}
  n++;});
 return {dir:dir,pos:pos,col:col,inten:inten,typ:typ,cone:cone,n:n};}
/* ================= directional shadow map ================= */
var SH={fbo:null,tex:null,depth:null,size:512,sig:'',renders:0},GEOVER=0;
function shadowSig(sm){var a=[sm.vp.join(','),GEOVER,SH.size];
 for(var i=0;i<S.nodes.length;i++){var nd=S.nodes[i];
  if(!nd.visible||!nodeTris(nd)||(nd.mat&&nd.mat.alpha!=null&&nd.mat.alpha<0.5))continue;
  a.push(nd.id,worldMat(nd).join(','));}
 return a.join('|');}
function mkShadow(){
 var strong=!S.fast&&gl.getParameter(gl.MAX_TEXTURE_SIZE)>=2048&&(navigator.deviceMemory==null||navigator.deviceMemory>=4)&&(navigator.hardwareConcurrency||4)>=6;
 SH.size=strong?1024:512;
 SH.tex=gl.createTexture();gl.bindTexture(gl.TEXTURE_2D,SH.tex);
 gl.texImage2D(gl.TEXTURE_2D,0,gl.RGBA,SH.size,SH.size,0,gl.RGBA,gl.UNSIGNED_BYTE,null);
 gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MIN_FILTER,gl.NEAREST);
 gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_MAG_FILTER,gl.NEAREST);
 gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_S,gl.CLAMP_TO_EDGE);
 gl.texParameteri(gl.TEXTURE_2D,gl.TEXTURE_WRAP_T,gl.CLAMP_TO_EDGE);
 SH.depth=gl.createRenderbuffer();gl.bindRenderbuffer(gl.RENDERBUFFER,SH.depth);
 gl.renderbufferStorage(gl.RENDERBUFFER,gl.DEPTH_COMPONENT16,SH.size,SH.size);
 SH.fbo=gl.createFramebuffer();gl.bindFramebuffer(gl.FRAMEBUFFER,SH.fbo);
 gl.framebufferTexture2D(gl.FRAMEBUFFER,gl.COLOR_ATTACHMENT0,gl.TEXTURE_2D,SH.tex,0);
 gl.framebufferRenderbuffer(gl.FRAMEBUFFER,gl.DEPTH_ATTACHMENT,gl.RENDERBUFFER,SH.depth);
 var ok=gl.checkFramebufferStatus(gl.FRAMEBUFFER)===gl.FRAMEBUFFER_COMPLETE;
 gl.bindFramebuffer(gl.FRAMEBUFFER,null);
 if(!ok){SH.fbo=null;S.shadow=false;}
 return ok;}
function lookAt(eye,ctr,up){
 var z=v3norm(v3sub(eye,ctr)),x=v3norm(v3cross(up,z)),y=v3cross(z,x);
 return new Float32Array([x[0],y[0],z[0],0,x[1],y[1],z[1],0,x[2],y[2],z[2],0,
  -v3dot(x,eye),-v3dot(y,eye),-v3dot(z,eye),1]);}
function orthoM(l,r,b,t,n,f){
 return new Float32Array([2/(r-l),0,0,0, 0,2/(t-b),0,0, 0,0,-2/(f-n),0,
  -(r+l)/(r-l),-(t+b)/(t-b),-(f+n)/(f-n),1]);}
function sceneBounds(){
 var mn=[1e9,1e9,1e9],mx=[-1e9,-1e9,-1e9],any=false;
 S.nodes.forEach(function(nd){
  if(!nd.visible||!nodeTris(nd))return;
  var m=worldMat(nd),p=[m[12],m[13],m[14]];
  var sc=Math.max(Math.hypot(m[0],m[1],m[2]),Math.hypot(m[4],m[5],m[6]),
   Math.hypot(m[8],m[9],m[10]));
  var r=nodeRad(nd)*Math.max(sc,0.001);
  for(var k=0;k<3;k++){mn[k]=Math.min(mn[k],p[k]-r);mx[k]=Math.max(mx[k],p[k]+r);}
  any=true;});
 if(!any)return {c:[0,0.5,0],r:3};
 return {c:[(mn[0]+mx[0])/2,(mn[1]+mx[1])/2,(mn[2]+mx[2])/2],
  r:Math.max(0.6,Math.max(mx[0]-mn[0],mx[1]-mn[1],mx[2]-mn[2])*0.62)};}
function shadowMatrix(){
 var L=null,idx=-1;
 (S.lights||[]).forEach(function(l,i){if(!L&&(!l.type||l.type==='dir')){L=l;idx=i;}});
 if(!L)return null;
 var b=sceneBounds(),d=v3norm(L.dir||[-0.6,-1,-0.45]);
 var dist=b.r*2.4;
 var eye=[b.c[0]-d[0]*dist,b.c[1]-d[1]*dist,b.c[2]-d[2]*dist];
 var up=Math.abs(d[1])>0.95?[0,0,1]:[0,1,0];
 var view=lookAt(eye,b.c,up),sp=b.r*1.15;
 var proj=orthoM(-sp,sp,-sp,sp,0.05,b.r*4.8);
 return {vp:m4mul(proj,view),idx:idx};}
function renderShadow(sm){
 if(!SH.fbo||!sm)return false;
 gl.bindFramebuffer(gl.FRAMEBUFFER,SH.fbo);
 gl.viewport(0,0,SH.size,SH.size);
 gl.clearColor(1,1,1,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
 gl.enable(gl.DEPTH_TEST);
 gl.useProgram(P.depth);
 for(var i=0;i<S.nodes.length;i++){var nd=S.nodes[i];
  if(!nd.visible||!nodeTris(nd)||(nd.mat&&nd.mat.alpha!=null&&nd.mat.alpha<0.5))continue;
  var g=(nd.edit||nd.genMesh)?G['edit:'+nd.id]:G[nd.type];if(!g)continue;
  gl.uniformMatrix4fv(P.depth.uMVP,false,m4mul(sm.vp,worldMat(nd)));
  var parts=g.parts||[g];
  for(var q=0;q<parts.length;q++){var gg=parts[q];
   gl.bindBuffer(gl.ARRAY_BUFFER,gg.v);gl.enableVertexAttribArray(P.depth.aP);
   gl.vertexAttribPointer(P.depth.aP,3,gl.FLOAT,false,0,0);
   gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,gg.i);
   gl.drawElements(gl.TRIANGLES,gg.cnt,gg.big?gl.UNSIGNED_INT:gl.UNSIGNED_SHORT,0);}}
 gl.disableVertexAttribArray(P.depth.aP);
 gl.bindFramebuffer(gl.FRAMEBUFFER,null);
 gl.viewport(0,0,cv.width,cv.height);
 return true;}
/* ================= camera + render ================= */
function camEye(){var c=S.cam,sp=Math.sin(c.ph),cp=Math.cos(c.ph);
 return [c.t[0]+c.d*sp*Math.sin(c.th),c.t[1]+c.d*cp,c.t[2]+c.d*sp*Math.cos(c.th)];}
function viewProj(w,h){var asp=w/h,proj=m4persp(S.cam.fov,asp,0.05,120);
 return {vp:m4mul(proj,m4lookAt(camEye(),S.cam.t,[0,1,0])),proj:proj};}
function resize(){if(S.expSize){
 if(cv.width!==S.expSize[0]||cv.height!==S.expSize[1]){cv.width=S.expSize[0];cv.height=S.expSize[1];dirty=true;}
 return;}
 var w=cv.clientWidth,h=cv.clientHeight;
 var dpr=Math.min(window.devicePixelRatio||1,1)*resScale;
 var W=Math.max(2,Math.round(w*dpr)),H=Math.max(2,Math.round(h*dpr));
 if(cv.width!==W||cv.height!==H){cv.width=W;cv.height=H;dirty=true;}}
var lastFrameMs=0;
function draw(){
 try{cv.dataset.lightMarks=String(lightMarks().length);}catch(e){}
 resize();var w=cv.width,h=cv.height;gl.viewport(0,0,w,h);
 var bgc=hex2rgb(S.bg||'#070c15');
 gl.clearColor(bgc[0],bgc[1],bgc[2],1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
 gl.enable(gl.DEPTH_TEST);
 var t0=performance.now();
 var v=viewProj(w,h),eye=camEye();
 var sm=null;
 if(S.shadow&&SH.fbo){sm=shadowMatrix();
  if(sm){var sg=shadowSig(sm);
   if(sg!==SH.sig){if(renderShadow(sm)){SH.sig=sg;SH.renders++;}else sm=null;}}}
 if(S.grid){gl.useProgram(P.line);
  gl.uniformMatrix4fv(P.line.uVP,false,v.vp);gl.uniformMatrix4fv(P.line.uM,false,m4());
  gl.uniform4f(P.line.uC,0.16,0.22,0.34,1);gl.bindBuffer(gl.ARRAY_BUFFER,G.grid);
  gl.enableVertexAttribArray(P.line.aP);gl.vertexAttribPointer(P.line.aP,3,gl.FLOAT,false,0,0);
  gl.drawArrays(gl.LINES,0,G.gridCnt);
  gl.uniform4f(P.line.uC,0.55,0.2,0.2,1);gl.bindBuffer(gl.ARRAY_BUFFER,G.axis);
  gl.vertexAttribPointer(P.line.aP,3,gl.FLOAT,false,0,0);gl.drawArrays(gl.LINES,0,2);
  gl.uniform4f(P.line.uC,0.2,0.5,0.25,1);gl.drawArrays(gl.LINES,2,2);
  gl.uniform4f(P.line.uC,0.25,0.35,0.6,1);gl.drawArrays(gl.LINES,4,2);
  gl.disableVertexAttribArray(P.line.aP);}
 var pr=S.fast?P.fast:P.pbr;gl.useProgram(pr);
 var lp=packLights();
 gl.uniform3fv(pr.u.uLDir,lp.dir);gl.uniform3fv(pr.u.uLPos,lp.pos);
 gl.uniform3fv(pr.u.uLCol,lp.col);gl.uniform1fv(pr.u.uLInt,lp.inten);
 gl.uniform1fv(pr.u.uLType,lp.typ);gl.uniform2fv(pr.u.uLCone,lp.cone);gl.uniform1i(pr.u.uLN,lp.n);
 gl.uniform3fv(pr.u.uEye,eye);
 if(sm){
  gl.activeTexture(gl.TEXTURE1);gl.bindTexture(gl.TEXTURE_2D,SH.tex);
  gl.uniform1i(pr.u.uShadowTex,1);
  gl.uniformMatrix4fv(pr.u.uShadowVP,false,sm.vp);
  gl.uniform1f(pr.u.uShadowOn,1);
  gl.uniform1f(pr.u.uShadowTexel,1/SH.size);gl.uniform1f(pr.u.uShadowSoft,S.shadowSoft||1);
  gl.uniform1i(pr.u.uSunIdx,sm.idx);}
 else{gl.uniform1f(pr.u.uShadowOn,0);gl.uniform1i(pr.u.uSunIdx,-1);}
 if(S.groundOn){
  var gm=m4compose([0,-0.002,0],[0,0,0],[70,1,70]);
  gl.uniformMatrix4fv(pr.u.uMVP,false,m4mul(v.vp,gm));
  gl.uniformMatrix4fv(pr.u.uM,false,gm);
  var gc=hex2rgb(S.ground||'#04070d');
  gl.uniform3f(pr.u.uCol,gc[0],gc[1],gc[2]);
  gl.uniform1f(pr.u.uMetal,0);gl.uniform1f(pr.u.uRough,0.95);gl.uniform1f(pr.u.uEmis,0);gl.uniform1f(pr.u.uAlpha,1);
  gl.uniform1f(pr.u.uUseTex,0);gl.disableVertexAttribArray(pr.aUV);
  gl.bindBuffer(gl.ARRAY_BUFFER,G.plane.v);gl.enableVertexAttribArray(pr.aP);
  gl.vertexAttribPointer(pr.aP,3,gl.FLOAT,false,0,0);
  gl.bindBuffer(gl.ARRAY_BUFFER,G.plane.n);gl.enableVertexAttribArray(pr.aN);
  gl.vertexAttribPointer(pr.aN,3,gl.FLOAT,false,0,0);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,G.plane.i);
  gl.drawElements(gl.TRIANGLES,G.plane.cnt,gl.UNSIGNED_SHORT,0);
  gl.disableVertexAttribArray(pr.aP);gl.disableVertexAttribArray(pr.aN);}
 var opq=[],trn=[];
 for(var oi=0;oi<S.nodes.length;oi++){var on=S.nodes[oi];if(!on.visible)continue;
  if(on.mat&&on.mat.alpha!=null&&on.mat.alpha<0.999){var wp=worldPosOf(on);
   on._dist=Math.hypot(wp[0]-eye[0],wp[1]-eye[1],wp[2]-eye[2]);trn.push(on);}else opq.push(on);}
 trn.sort(function(a,b){return b._dist-a._dist;});
 var ordered=opq.concat(trn),blendOn=false;
 for(var i=0;i<ordered.length;i++){var nd=ordered[i];
  var isTr=nd.mat.alpha!=null&&nd.mat.alpha<0.999;
  if(isTr&&!blendOn){blendOn=true;gl.enable(gl.BLEND);gl.blendFuncSeparate(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA,gl.ZERO,gl.ONE);gl.depthMask(false);}
  var m=worldMat(nd),mvp=m4mul(v.vp,m),
   g=(nd.edit||nd.genMesh)?G['edit:'+nd.id]:G[nd.type];
  if(!g)continue;
  gl.uniformMatrix4fv(pr.u.uMVP,false,mvp);gl.uniformMatrix4fv(pr.u.uM,false,m);
  var rgb=hex2rgb(nd.mat.color);
  gl.uniform3f(pr.u.uCol,rgb[0],rgb[1],rgb[2]);
  gl.uniform1f(pr.u.uMetal,nd.mat.metal);gl.uniform1f(pr.u.uRough,nd.mat.rough);
  gl.uniform1f(pr.u.uEmis,nd.mat.emis||0);gl.uniform1f(pr.u.uAlpha,isTr?Math.max(0.05,nd.mat.alpha):1);
  var tex=nodeTexture(nd);
  if(tex){gl.activeTexture(gl.TEXTURE0);gl.bindTexture(gl.TEXTURE_2D,tex);
   gl.uniform1i(pr.u.uTex,0);}
  var drawParts=g.parts||[g];
  for(var pi2=0;pi2<drawParts.length;pi2++){var gg=drawParts[pi2];
   if(gg.color&&gg.color!=='__def'){var rgb2=hex2rgb(gg.color);
    gl.uniform3f(pr.u.uCol,rgb2[0],rgb2[1],rgb2[2]);}
   else gl.uniform3f(pr.u.uCol,rgb[0],rgb[1],rgb[2]);
   gl.bindBuffer(gl.ARRAY_BUFFER,gg.v);gl.enableVertexAttribArray(pr.aP);
   gl.vertexAttribPointer(pr.aP,3,gl.FLOAT,false,0,0);
   gl.bindBuffer(gl.ARRAY_BUFFER,gg.n);gl.enableVertexAttribArray(pr.aN);
   gl.vertexAttribPointer(pr.aN,3,gl.FLOAT,false,0,0);
   if(tex&&gg.t){gl.uniform1f(pr.u.uUseTex,1);
    gl.bindBuffer(gl.ARRAY_BUFFER,gg.t);gl.enableVertexAttribArray(pr.aUV);
    gl.vertexAttribPointer(pr.aUV,2,gl.FLOAT,false,0,0);}
   else{gl.uniform1f(pr.u.uUseTex,0);gl.disableVertexAttribArray(pr.aUV);}
   gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,gg.i);
   gl.drawElements(gl.TRIANGLES,gg.cnt,gg.big?gl.UNSIGNED_INT:gl.UNSIGNED_SHORT,0);}}
 if(blendOn){gl.disable(gl.BLEND);gl.depthMask(true);}
 gl.disableVertexAttribArray(pr.aP);gl.disableVertexAttribArray(pr.aN);
 gl.disableVertexAttribArray(pr.aUV);
 var sel=S.noOverlay?null:selNode();if(sel&&!S.editing){var gc=selCentroid();
  drawGizmo({pos:gc||sel.pos,rot:sel.rot},v);}
 if(S.editing&&!S.noOverlay)drawEditSel(v);
 if(!S.editing&&!S.noOverlay)drawLightMarks(v);
 cv.dataset.lightMarks=String(lightMarks().length);cv.dataset.lightArrows=String(dirMarks().length);
 try{var dm0=dirMarks()[0];if(dm0){var sp0=toScreen(dm0.pos,cv.clientWidth,cv.clientHeight,v);cv.dataset.dirHandle=Math.round(sp0[0])+','+Math.round(sp0[1]);}else cv.dataset.dirHandle='';}catch(e){}
 lastFrameMs=performance.now()-t0;}
/* ================= gizmo ================= */
var AXES=[[1,0,0],[0,1,0],[0,0,1]],AXCOL=[[0.9,0.25,0.25,1],[0.3,0.85,0.3,1],[0.3,0.5,0.95,1]];
var GIZ_LEN=1.1;
function gizmoSegs(nd,mode){ /* world-space segments/handles for hit test */
 var m=worldRM(nd),o=m4point(m,[0,0,0]),out=[];
 for(var a=0;a<3;a++){
  if(mode==='rotate'){var ring=[],u=AXES[(a+1)%3],v=AXES[(a+2)%3];
   for(var s2=0;s2<=32;s2++){var an=s2/32*2*Math.PI;
    ring.push(m4point(m,
     [ (u[0]*Math.cos(an)+v[0]*Math.sin(an))*0.8,
       (u[1]*Math.cos(an)+v[1]*Math.sin(an))*0.8,
       (u[2]*Math.cos(an)+v[2]*Math.sin(an))*0.8 ]));}
   out.push({a:a,pts:ring,closed:true,o:o});}
  else{var tip=m4point(m,
    [AXES[a][0]*GIZ_LEN,AXES[a][1]*GIZ_LEN,AXES[a][2]*GIZ_LEN]);
   out.push({a:a,pts:[o,tip],closed:false,o:o});}}
 return out;}
function drawGizmo(nd,v){
 gl.useProgram(P.line);gl.uniformMatrix4fv(P.line.uVP,false,v.vp);
 gl.uniformMatrix4fv(P.line.uM,false,m4());gl.disable(gl.DEPTH_TEST);
 gl.enableVertexAttribArray(P.line.aP);
 var segs=gizmoSegs(nd,S.tool),i,j;
 for(i=0;i<segs.length;i++){var sg=segs[i],arr=[];
  for(j=0;j<sg.pts.length;j++)arr.push(sg.pts[j][0],sg.pts[j][1],sg.pts[j][2]);
  if(sg.closed)arr.push(sg.pts[0][0],sg.pts[0][1],sg.pts[0][2]);
  var buf=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buf);
  gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(arr),gl.STREAM_DRAW);
  gl.vertexAttribPointer(P.line.aP,3,gl.FLOAT,false,0,0);
  var c=AXCOL[sg.a];if(gizHot===sg.a)gl.uniform4f(P.line.uC,1,0.9,0.3,1);
  else gl.uniform4f(P.line.uC,c[0],c[1],c[2],c[3]);
  gl.drawArrays(sg.closed?gl.LINE_STRIP:gl.LINES,0,sg.closed?sg.pts.length+1:2);
  gl.deleteBuffer(buf);}
 /* center dot */
 var o=segs[0].o,db=gl.createBuffer(),cs=0.05;
 var darr=[o[0]-cs,o[1],o[2],o[0]+cs,o[1],o[2], o[0],o[1]-cs,o[2],o[0],o[1]+cs,o[2]];
 gl.bindBuffer(gl.ARRAY_BUFFER,db);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(darr),gl.STREAM_DRAW);
 gl.vertexAttribPointer(P.line.aP,3,gl.FLOAT,false,0,0);
 gl.uniform4f(P.line.uC,1,1,1,1);gl.drawArrays(gl.LINES,0,4);gl.deleteBuffer(db);
 gl.disableVertexAttribArray(P.line.aP);gl.enable(gl.DEPTH_TEST);}
function drawEditSel(v){var ed=S.editing,nd=ed&&nodeById(ed.nodeId);
 if(!nd||!nd.edit)return;
 var m=worldMat(nd),p=nd.edit.p;
 gl.useProgram(P.line);gl.uniformMatrix4fv(P.line.uVP,false,v.vp);
 gl.uniformMatrix4fv(P.line.uM,false,m);
 gl.enable(gl.BLEND);gl.blendFunc(gl.SRC_ALPHA,gl.ONE_MINUS_SRC_ALPHA);
 gl.enableVertexAttribArray(P.line.aP);
 gl.uniform4f(P.line.uC,0.08,0.72,0.65,0.42);
 ed.faces.forEach(function(t){var i=t*9,n=triNormal(p,t),arr=[];
  for(var j=0;j<3;j++){var c=i+j*3;
   arr.push(p[c]+n[0]*0.004,p[c+1]+n[1]*0.004,p[c+2]+n[2]*0.004);}
  var b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);
  gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(arr),gl.STREAM_DRAW);
  gl.vertexAttribPointer(P.line.aP,3,gl.FLOAT,false,0,0);
  gl.drawArrays(gl.TRIANGLES,0,3);gl.deleteBuffer(b);});
 if(ed.mode==='vert'&&ed.vert!=null){var g=nd.edit.groups[ed.vert],c0=g[0]*3;
  var o=[p[c0],p[c0+1],p[c0+2]],k=0.09,arr2=[o[0]-k,o[1],o[2],o[0]+k,o[1],o[2],
   o[0],o[1]-k,o[2],o[0],o[1]+k,o[2], o[0],o[1],o[2]-k,o[0],o[1],o[2]+k];
  var b2=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b2);
  gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(arr2),gl.STREAM_DRAW);
  gl.vertexAttribPointer(P.line.aP,3,gl.FLOAT,false,0,0);
  gl.uniform4f(P.line.uC,1,0.9,0.3,1);gl.drawArrays(gl.LINES,0,6);gl.deleteBuffer(b2);}
 gl.disable(gl.BLEND);gl.disableVertexAttribArray(P.line.aP);}
/* screen projection helper */
function toScreen(p,w,h,v){var ndc=m4point(v.vp,p);
 return [(ndc[0]+1)/2*w,(1-ndc[1])/2*h,ndc[2]];}
/* ray from screen point */
function screenRay(sx,sy,w,h,v){
 var nx=2*sx/w-1,ny=1-2*sy/h,inv=m4invert(v.vp);
 var p1=m4point(inv,[nx,ny,-1]),p2=m4point(inv,[nx,ny,1]);
 return {o:p1,d:v3norm(v3sub(p2,p1))};}
/* closest param on line (o,d) to ray (ro,rd) */
function rayLineParam(ro,rd,lo,ld){
 var r=v3sub(ro,lo),a=v3dot(rd,rd),b=v3dot(rd,ld),c=v3dot(ld,ld),
     d=v3dot(rd,r),e=v3dot(ld,r),den=a*c-b*b;
 if(Math.abs(den)<1e-8)return 0;
 var s=(b*e-c*d)/den,t=(a*e-b*d)/den;
 /* clamp s>=0 not needed for picking param; we want line param t */
 return t;}

/* ---- light markers: draw + drag point/spot lights in the viewport ---- */
S.selLight=-1;
function lightMarks(){var out=[];(S.lights||[]).forEach(function(l,i){
 if((l.type==='point'||l.type==='spot')&&l.pos)out.push({idx:i,pos:l.pos,l:l});});return out;}
/* directional light: a sun handle placed back along the light direction, plus an arrow showing where light travels */
function dirCenter(){return {c:S.cam.t.slice(),r:S.cam.d*0.3};}
function dirMarks(){var out=[],b=dirCenter();(S.lights||[]).forEach(function(l,i){
 if(l.type&&l.type!=='dir')return;var d=v3norm(l.dir||[-0.6,-1,-0.45]),R=clamp(S.cam.d*0.34,2,8);
 out.push({idx:i,pos:[b.c[0]-d[0]*R,b.c[1]-d[1]*R,b.c[2]-d[2]*R],l:l,dirMark:true,d:d,c:b.c});});return out;}
function lightHit(x,y){var w=cv.clientWidth,h=cv.clientHeight,v=viewProj(w,h),best=-1,bd=(LASTPT==='touch'?34:26);
 lightMarks().concat(dirMarks()).forEach(function(m){var sp=toScreen(m.pos,w,h,v);if(sp[2]<-1||sp[2]>1)return;
  var d=Math.hypot(sp[0]-x,sp[1]-y);if(d<bd){bd=d;best=m.idx;}});return best;}
function lightDragTo(dr,p){var l=S.lights[dr.idx];if(!l)return;
 var w=cv.clientWidth,h=cv.clientHeight,v=viewProj(w,h),ray=screenRay(p.x,p.y,w,h,v),eye=camEye();
 var f=v3norm(v3sub(S.cam.t,eye)),den=v3dot(ray.d,f);if(Math.abs(den)<1e-5)return;
 var t=v3dot(v3sub(dr.pos0,ray.o),f)/den,np=[ray.o[0]+ray.d[0]*t,ray.o[1]+ray.d[1]*t,ray.o[2]+ray.d[2]*t];
 if(!l.type||l.type==='dir'){var cc=dirCenter().c,nd2=v3sub(cc,np),len=Math.hypot(nd2[0],nd2[1],nd2[2]);
  if(len<0.2)return;nd2=[nd2[0]/len,nd2[1]/len,nd2[2]/len];
  if(nd2[1]>-0.05){nd2[1]=-0.05;var l2=Math.hypot(nd2[0],nd2[1],nd2[2]);nd2=[nd2[0]/l2,nd2[1]/l2,nd2[2]/l2];}
  l.dir=[Math.round(nd2[0]*100)/100,Math.round(nd2[1]*100)/100,Math.round(nd2[2]*100)/100];dirty=true;return;}
 if(S.snap)np=snapVec(np);
 l.pos=[Math.round(np[0]*100)/100,Math.round(np[1]*100)/100,Math.round(np[2]*100)/100];dirty=true;}
function drawLightMarks(v){var ms=lightMarks().concat(dirMarks());if(!ms.length)return;
 gl.useProgram(P.line);gl.uniformMatrix4fv(P.line.uVP,false,v.vp);gl.uniformMatrix4fv(P.line.uM,false,m4());
 gl.disable(gl.DEPTH_TEST);gl.enableVertexAttribArray(P.line.aP);
 ms.forEach(function(m){var c=hex2rgb(m.l.col||'#ffffff'),a=[],q=m.pos,r=0.16;
  a.push(q[0]-r,q[1],q[2],q[0]+r,q[1],q[2],q[0],q[1]-r,q[2],q[0],q[1]+r,q[2],q[0],q[1],q[2]-r,q[0],q[1],q[2]+r);
  if(m.dirMark){var dd=m.d,al=Math.max(1.2,Math.hypot(m.c[0]-q[0],m.c[1]-q[1],m.c[2]-q[2])*0.45),tp=[q[0]+dd[0]*al,q[1]+dd[1]*al,q[2]+dd[2]*al],
    upv=Math.abs(dd[1])>0.9?[1,0,0]:[0,1,0],uu=v3norm(v3cross(dd,upv)),ww=v3cross(dd,uu),hl=al*0.14,k2;
   a.push(q[0],q[1],q[2],tp[0],tp[1],tp[2]);
   for(k2=0;k2<4;k2++){var an2=k2*Math.PI/2,bx=[tp[0]-dd[0]*hl*1.6+(uu[0]*Math.cos(an2)+ww[0]*Math.sin(an2))*hl,tp[1]-dd[1]*hl*1.6+(uu[1]*Math.cos(an2)+ww[1]*Math.sin(an2))*hl,tp[2]-dd[2]*hl*1.6+(uu[2]*Math.cos(an2)+ww[2]*Math.sin(an2))*hl];
    a.push(tp[0],tp[1],tp[2],bx[0],bx[1],bx[2]);}
   var rs=0.28;for(k2=0;k2<8;k2++){var an3=k2*Math.PI/4;a.push(q[0]+uu[0]*Math.cos(an3)*rs+ww[0]*Math.sin(an3)*rs,q[1]+uu[1]*Math.cos(an3)*rs+ww[1]*Math.sin(an3)*rs,q[2]+uu[2]*Math.cos(an3)*rs+ww[2]*Math.sin(an3)*rs);
    var an4=an3+Math.PI/4;a.push(q[0]+uu[0]*Math.cos(an4)*rs+ww[0]*Math.sin(an4)*rs,q[1]+uu[1]*Math.cos(an4)*rs+ww[1]*Math.sin(an4)*rs,q[2]+uu[2]*Math.cos(an4)*rs+ww[2]*Math.sin(an4)*rs);}}
  if(m.l.type==='spot'){var d=v3norm(m.l.dir||[0,-1,0]),len=1.4,tip=[q[0]+d[0]*len,q[1]+d[1]*len,q[2]+d[2]*len];
   var up=Math.abs(d[1])>0.9?[1,0,0]:[0,1,0],u=v3norm(v3cross(d,up)),w2=v3cross(d,u),
    rad=Math.tan(clamp(m.l.ang==null?35:m.l.ang,5,80)*Math.PI/180)*len,pr=null,k;
   a.push(q[0],q[1],q[2],tip[0],tip[1],tip[2]);
   for(k=0;k<=16;k++){var an=k/16*Math.PI*2,pt=[tip[0]+(u[0]*Math.cos(an)+w2[0]*Math.sin(an))*rad,tip[1]+(u[1]*Math.cos(an)+w2[1]*Math.sin(an))*rad,tip[2]+(u[2]*Math.cos(an)+w2[2]*Math.sin(an))*rad];
    if(pr)a.push(pr[0],pr[1],pr[2],pt[0],pt[1],pt[2]);
    if(k%4===0)a.push(q[0],q[1],q[2],pt[0],pt[1],pt[2]);pr=pt;}}
  var buf=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buf);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(a),gl.STREAM_DRAW);
  gl.vertexAttribPointer(P.line.aP,3,gl.FLOAT,false,0,0);
  if(S.selLight===m.idx)gl.uniform4f(P.line.uC,1,0.9,0.3,1);else gl.uniform4f(P.line.uC,Math.min(1,c[0]*0.7+0.3),Math.min(1,c[1]*0.7+0.3),Math.min(1,c[2]*0.7+0.3),0.95);
  gl.drawArrays(gl.LINES,0,a.length/3);gl.deleteBuffer(buf);});
 gl.disableVertexAttribArray(P.line.aP);gl.enable(gl.DEPTH_TEST);}
/* ================= input ================= */
var S_tool='select';
Object.defineProperty(S,'tool',{get:function(){return S_tool;},set:function(v){S_tool=v;dirty=true;}});
var gizHot=-1,ptrs={},drag=null;
function ptrPos(e){var r=cv.getBoundingClientRect();return {x:e.clientX-r.left,y:e.clientY-r.top};}
function pickNode(x,y){var w=cv.clientWidth,h=cv.clientHeight,v=viewProj(w,h);
 var ray=screenRay(x,y,w,h,v),best=null,bd=1e9;
 for(var i=0;i<S.nodes.length;i++){var nd=S.nodes[i];if(!nd.visible||nd.lock)continue;
  if(!nodeTris(nd))continue;
  var wm=worldMat(nd),wp=[wm[12],wm[13],wm[14]];
  var ws=Math.max(Math.hypot(wm[0],wm[1],wm[2]),Math.hypot(wm[4],wm[5],wm[6]),Math.hypot(wm[8],wm[9],wm[10]));
  var ms=ws*nodeRad(nd);
  var oc=v3sub(wp,ray.o),t=v3dot(oc,ray.d);if(t<0)continue;
  var q=[ray.o[0]+ray.d[0]*t,ray.o[1]+ray.d[1]*t,ray.o[2]+ray.d[2]*t];
  var dd=Math.hypot(q[0]-wp[0],q[1]-wp[1],q[2]-wp[2]);
  if(dd<=ms){var th=pickTri(nd,wm,ray);if(th>0&&th<bd){bd=th;best=nd;}}}
 if(!best&&LASTPT==='touch'){var bs=26;
  for(var j=0;j<S.nodes.length;j++){var n2=S.nodes[j];if(!n2.visible||n2.lock||!nodeTris(n2))continue;
   var sp=toScreen(worldPosOf(n2),w,h,v);if(sp[2]<-1||sp[2]>1)continue;
   var d2=Math.hypot(sp[0]-x,sp[1]-y);if(d2<bs){bs=d2;best=n2;}}}
 return best;}
/* exact ray vs triangles in the node's own space, so a nearby bigger bounding sphere never steals a tap */
function pickTri(nd,wm,ray){var inv=m4invert(wm);if(!inv)return 1e8;
 var o=m4point(inv,ray.o),e=m4point(inv,[ray.o[0]+ray.d[0],ray.o[1]+ray.d[1],ray.o[2]+ray.d[2]]),d=[e[0]-o[0],e[1]-o[1],e[2]-o[2]],bt=-1,p,ix;
 if(nd.edit){p=nd.edit.p;ix=null;}else{var g=nd.genMesh||GEO[nd.type];if(!g)return -1;p=g.pos;ix=g.idx;}
 var n=ix?ix.length:p.length/3;
 for(var i=0;i<n;i+=3){var a=ix?ix[i]*3:i*3,b=ix?ix[i+1]*3:i*3+3,c=ix?ix[i+2]*3:i*3+6;
  var t=rayTri(o,d,[p[a],p[a+1],p[a+2]],[p[b],p[b+1],p[b+2]],[p[c],p[c+1],p[c+2]]);
  if(t>0&&(bt<0||t<bt))bt=t;}
 return bt;}
var LASTPT='mouse',LASTTAP=null;
function gizmoHit(x,y){var nd=selNode();if(!nd||S_tool==='select'||nd.lock)return -1;
 var w=cv.clientWidth,h=cv.clientHeight,v=viewProj(w,h),segs=gizmoSegs(nd,S_tool),bi=-1,bd=(LASTPT==='touch'?28:16);
 for(var i=0;i<segs.length;i++){var pts=segs[i].pts;
  for(var j=0;j<pts.length-(segs[i].closed?0:1);j++){
   var a=toScreen(pts[j],w,h,v),b=toScreen(pts[(j+1)%pts.length],w,h,v);
   if(a[2]<-1||b[2]<-1)continue;
   var d=segDist(x,y,a[0],a[1],b[0],b[1]);if(d<bd){bd=d;bi=segs[i].a;}}}
 return bi;}
function segDist(px,py,x1,y1,x2,y2){var dx=x2-x1,dy=y2-y1,l2=dx*dx+dy*dy;
 var t=l2?Math.max(0,Math.min(1,((px-x1)*dx+(py-y1)*dy)/l2)):0;
 return Math.hypot(px-x1-dx*t,py-y1-dy*t);}
function ptrReset(){ptrs={};if(drag&&(drag.pinch||drag.orbit)){drag=null;}interact(false);}
/* a primary pointer can only start when no other pointer of its kind is active, so any older entry is stale (lost pointerup) */
cv.addEventListener('pointerdown',function(e){
 if(e.isPrimary&&Object.keys(ptrs).length){ptrs={};if(drag&&!drag.gizmo&&!drag.light&&!drag.vert)drag=null;}
 LASTPT=e.pointerType||'mouse';
 try{cv.setPointerCapture(e.pointerId);}catch(_e){}var p=ptrPos(e);ptrs[e.pointerId]=p;
 INERTIA=null;
 var ids=Object.keys(ptrs);
 if(ids.length===2){drag={pinch:true,d0:Math.hypot(ptrs[ids[0]].x-ptrs[ids[1]].x,ptrs[ids[0]].y-ptrs[ids[1]].y),
   camd:S.cam.d,camt:S.cam.t.slice(),mid0:{x:(ptrs[ids[0]].x+ptrs[ids[1]].x)/2,y:(ptrs[ids[0]].y+ptrs[ids[1]].y)/2}};interact(true);return;}
 if(S.editing){var ed0=S.editing;
  if(ed0.mode==='face'){var fi=pickFace(p.x,p.y);
   if(fi>=0){var fix=ed0.faces.indexOf(fi);
    if(fix>=0)ed0.faces.splice(fix,1);else ed0.faces.push(fi);
    dirty=true;}
   drag={orbit:true,start:p,th0:S.cam.th,ph0:S.cam.ph};interact(true);return;}
  else{var vi=pickVert(p.x,p.y);
   if(vi>=0){ed0.vert=vi;
    drag={vert:true,nd:nodeById(ed0.nodeId),prev:null};interact(true);return;}
   drag={orbit:true,start:p,th0:S.cam.th,ph0:S.cam.ph};interact(true);return;}}
 var nd=selNode(),ax=gizmoHit(p.x,p.y);
 if(ax<0){var lh=lightHit(p.x,p.y);
  if(lh>=0){S.selLight=lh;drag={light:true,idx:lh,pos0:(S.lights[lh].pos&&S.lights[lh].type&&S.lights[lh].type!=='dir'?S.lights[lh].pos.slice():dirMarks().filter(function(m){return m.idx===lh;})[0].pos.slice())};dirty=true;interact(true);return;}}
 if(nd&&ax>=0){
  var w=cv.clientWidth,h=cv.clientHeight,v=viewProj(w,h),L=selList();
  drag={gizmo:true,axis:ax,node:nd,start:p,
   pos0:nd.pos.slice(),rot0:nd.rot.slice(),scale0:nd.scale.slice(),
   group:L.map(function(n){var pn=n.parent?nodeById(n.parent):null;
    return {n:n,pos:n.pos.slice(),rot:n.rot.slice(),scale:n.scale.slice(),w0:worldPosOf(n),
     ipw:pn?m4invert(worldMat(pn)):null,
     prm:pn?worldRM(pn):null,iprm:pn?m4invert(worldRM(pn)):null};}),
   anchor:selCentroid(),eye0:camEye(),vp0:v};
  interact(true);return;}
 var hitT=pickNode(p.x,p.y);
 if(hitT&&(S_tool==='select'||hitT.id!==S.sel))setSel(hitT.id,true);
 drag={orbit:true,start:p,th0:S.cam.th,ph0:S.cam.ph,moved:0,hit:!!hitT};interact(true);});
cv.addEventListener('pointermove',function(e){
 if(!ptrs[e.pointerId])return;var p=ptrPos(e);ptrs[e.pointerId]=p;
 if(!drag)return;
 var ids=Object.keys(ptrs);
 if(drag.pinch&&ids.length===2){
  var d=Math.hypot(ptrs[ids[0]].x-ptrs[ids[1]].x,ptrs[ids[0]].y-ptrs[ids[1]].y);
  S.cam.d=clamp(drag.camd*drag.d0/Math.max(d,20),1.2,40);
  var mid={x:(ptrs[ids[0]].x+ptrs[ids[1]].x)/2,y:(ptrs[ids[0]].y+ptrs[ids[1]].y)/2};
  panCam((mid.x-drag.mid0.x)*0.01,(mid.y-drag.mid0.y)*0.01,drag.camt);
  dirty=true;interact(true);return;}
 if(drag.vert){var ed1=S.editing,vnd=drag.nd;
  if(ed1&&ed1.vert!=null&&vnd&&vnd.edit){
   var vw2=cv.clientWidth,vh2=cv.clientHeight,vv2=viewProj(vw2,vh2);
   var ray=screenRay(p.x,p.y,vw2,vh2,vv2);
   var vwm=worldMat(vnd),inv=m4invert(vwm);
   var g0c=vnd.edit.groups[ed1.vert][0]*3,ep=vnd.edit.p;
   var vworld=m4point(vwm,[ep[g0c],ep[g0c+1],ep[g0c+2]]);
   var tp=v3dot(v3sub(vworld,ray.o),ray.d);
   var q=[ray.o[0]+ray.d[0]*tp,ray.o[1]+ray.d[1]*tp,ray.o[2]+ray.d[2]*tp];
   var obj=m4point(inv,q);
   if(drag.prev){var dl=[obj[0]-drag.prev[0],obj[1]-drag.prev[1],obj[2]-drag.prev[2]];
    editVertMove(vnd.edit,vnd.edit.groups[ed1.vert],dl);uploadEdit(vnd);}
   drag.prev=obj;dirty=true;refreshTree();}
  interact(true);return;}
 if(drag.light){lightDragTo(drag,p);interact(true);return;}
 if(drag.gizmo){gizmoDrag(p);return;}
 if(drag.orbit){drag.moved=Math.max(drag.moved||0,Math.hypot(p.x-drag.start.x,p.y-drag.start.y));
  S.cam.th=drag.th0+(p.x-drag.start.x)*0.01;
  S.cam.ph=clamp(drag.ph0+(p.y-drag.start.y)*0.01,0.08,Math.PI-0.08);
  var nowT=performance.now();
  if(drag.lx!==undefined&&nowT>drag.lt){
   drag.vth=(p.x-drag.lx)*0.01/((nowT-drag.lt)/1000);
   drag.vph=(p.y-drag.ly)*0.01/((nowT-drag.lt)/1000);}
  drag.lx=p.x;drag.ly=p.y;drag.lt=nowT;
  dirty=true;interact(true);}});
function panCam(dx,dy,base){var eye=camEye(),fwd=v3norm(v3sub(S.cam.t,eye)),
 right=v3norm(v3cross(fwd,[0,1,0])),up=v3cross(right,fwd);
 var k=S.cam.d*0.35;
 S.cam.t=[base[0]-right[0]*dx*k+up[0]*dy*k,base[1]-right[1]*dx*k+up[1]*dy*k,base[2]-right[2]*dx*k+up[2]*dy*k];}
function gizmoDrag(p){var nd=drag.node,w=cv.clientWidth,h=cv.clientHeight;
 var v=viewProj(w,h),ray=screenRay(p.x,p.y,w,h,v),ax=AXES[drag.axis];
 var anchor=drag.anchor||drag.pos0;
 if(S_tool==='move'||S_tool==='scale'){
  var t=rayLineParam(ray.o,ray.d,anchor,ax);
  var ray0=screenRay(drag.start.x,drag.start.y,w,h,drag.vp0);
  var t0=rayLineParam(ray0.o,ray0.d,anchor,ax),dl=t-t0;
  if(S_tool==='move'){
   var wp=[anchor[0]+ax[0]*dl,anchor[1]+ax[1]*dl,anchor[2]+ax[2]*dl];
   if(S.snap)wp=snapVec(wp);
   var sh=[wp[0]-anchor[0],wp[1]-anchor[1],wp[2]-anchor[2]];
   drag.group.forEach(function(g){
    var nw=[g.w0[0]+sh[0],g.w0[1]+sh[1],g.w0[2]+sh[2]];
    g.n.pos=g.ipw?m4point(g.ipw,nw):nw;});}
  else{var f=Math.max(0.05,1+dl*0.8);if(S.snap)f=Math.max(0.05,Math.round(f/SNAP_SC())*SNAP_SC());
   drag.group.forEach(function(g){
    var ai=drag.axis;
    if(g.ipw){var al=m4dir(g.ipw,ax);
     ai=Math.abs(al[0])>=Math.abs(al[1])?(Math.abs(al[0])>=Math.abs(al[2])?0:2):(Math.abs(al[1])>=Math.abs(al[2])?1:2);}
    g.n.scale=[g.scale[0]*(ai===0?f:1),g.scale[1]*(ai===1?f:1),g.scale[2]*(ai===2?f:1)];});}}
 else if(S_tool==='rotate'){
  /* angle around axis: intersect ray with plane ⟂ axis at anchor */
  var ang=function(r){var dn=v3dot(r.d,ax);
   if(Math.abs(dn)<1e-6)return null;
   var tt=v3dot(v3sub(anchor,r.o),ax)/dn;
   var q=[r.o[0]+r.d[0]*tt,r.o[1]+r.d[1]*tt,r.o[2]+r.d[2]*tt];
   var rel=v3sub(q,anchor),u=AXES[(drag.axis+1)%3],vv=AXES[(drag.axis+2)%3];
   return Math.atan2(v3dot(rel,vv),v3dot(rel,u));};
  var a0=ang(screenRay(drag.start.x,drag.start.y,w,h,drag.vp0)),a1=ang(ray);
  if(a0!==null&&a1!==null){var da=a1-a0;if(S.snap){var sa=SNAP_ANG*Math.PI/180;da=Math.round(da/sa)*sa;}
   drag.group.forEach(function(g){
    if(g.iprm){ /* child of transformed parent: exact world->local conversion */
     var lrm=m4compose([0,0,0],g.rot,[1,1,1]);
     var rw=g.prm?m4mul(g.prm,lrm):lrm;
     var rwn=m4mul(m4axisAngle(ax,da),rw);
     g.n.rot=eulerFromRM(m4mul(g.iprm,rwn));
     if(drag.group.length>1){
      var rel0=[g.pos[0]-anchor[0],g.pos[1]-anchor[1],g.pos[2]-anchor[2]];
      var cs2=Math.cos(da),sn2=Math.sin(da),k2=drag.axis,np2=rel0.slice();
      if(k2===0){np2=[rel0[0],rel0[1]*cs2-rel0[2]*sn2,rel0[1]*sn2+rel0[2]*cs2];}
      else if(k2===1){np2=[rel0[0]*cs2+rel0[2]*sn2,rel0[1],-rel0[0]*sn2+rel0[2]*cs2];}
      else{np2=[rel0[0]*cs2-rel0[1]*sn2,rel0[0]*sn2+rel0[1]*cs2,rel0[2]];}
      var wp2=[anchor[0]+np2[0],anchor[1]+np2[1],anchor[2]+np2[2]];
      g.n.pos=g.ipw?m4point(g.ipw,wp2):wp2;}}
    else if(drag.group.length===1){var r=g.rot.slice();r[drag.axis]=g.rot[drag.axis]+da;g.n.rot=r;}
    else{ /* rotate positions around anchor + spin each node */
     var rel=[g.pos[0]-anchor[0],g.pos[1]-anchor[1],g.pos[2]-anchor[2]];
     var cs=Math.cos(da),sn=Math.sin(da),k=drag.axis,np=rel.slice();
     if(k===0){np=[rel[0],rel[1]*cs-rel[2]*sn,rel[1]*sn+rel[2]*cs];}
     else if(k===1){np=[rel[0]*cs+rel[2]*sn,rel[1],-rel[0]*sn+rel[2]*cs];}
     else{np=[rel[0]*cs-rel[1]*sn,rel[0]*sn+rel[1]*cs,rel[2]];}
     g.n.pos=[anchor[0]+np[0],anchor[1]+np[1],anchor[2]+np[2]];
     var r=g.rot.slice();r[drag.axis]=g.rot[drag.axis]+da;g.n.rot=r;}});}}
 dirty=true;refreshPanels();interact(true);}
function endPtr(e){delete ptrs[e.pointerId];
 var left=Object.keys(ptrs);
 if(drag&&drag.pinch&&left.length===1){var rem=ptrs[left[0]];
  drag={orbit:true,start:rem,th0:S.cam.th,ph0:S.cam.ph,moved:0,hit:true};interact(true);return;}
 if(drag&&!left.length){
  if(drag.orbit&&!S.editing&&(drag.moved||0)<6){var nowTap=performance.now(),pp=ptrs[e.pointerId]||drag.start;
   if(LASTTAP&&nowTap-LASTTAP.t<340&&Math.hypot(pp.x-LASTTAP.x,pp.y-LASTTAP.y)<28){frameSel(!drag.hit);LASTTAP=null;}
   else{LASTTAP={t:nowTap,x:pp.x,y:pp.y};if(!drag.hit)setSel(null);}}
  if(drag.orbit&&drag.lt&&performance.now()-drag.lt<140){
   var vt=clamp(drag.vth||0,-6,6),vp=clamp(drag.vph||0,-4,4);
   if(Math.abs(vt)>0.25||Math.abs(vp)>0.25)
    INERTIA={vth:vt,vph:vp,t:performance.now()};}
  if(drag.light){commit();refreshLights();}
  if(drag.gizmo)commit();
  if(drag.vert)commit();drag=null;interact(false);}}
window.addEventListener('blur',ptrReset);
document.addEventListener('visibilitychange',function(){if(document.hidden)ptrReset();});
cv.addEventListener('lostpointercapture',function(e){if(ptrs[e.pointerId]&&!drag)delete ptrs[e.pointerId];});
cv.addEventListener('contextmenu',function(e){e.preventDefault();});
cv.addEventListener('pointerup',endPtr);cv.addEventListener('pointercancel',endPtr);
cv.addEventListener('wheel',function(e){e.preventDefault();
 S.cam.d=clamp(S.cam.d*(e.deltaY>0?1.12:0.89),1.2,40);dirty=true;interact(true);},{passive:false});
function clamp(v,a,b){return Math.max(a,Math.min(b,v));}
var idleT=null;
var ADAPT=0.62,FDT=16,LASTD=0;
function adaptStep(now){ /* tune drag resolution from real frame spacing */
 if(LASTD&&now-LASTD<100&&interacting){var dt=now-LASTD;FDT=FDT*0.7+dt*0.3;
  if(FDT>28)ADAPT=Math.max(0.4,ADAPT-0.06);else if(FDT<19)ADAPT=Math.min(0.85,ADAPT+0.02);
  resScale=ADAPT;}
 LASTD=now;}
function interact(on){if(on){interacting++;resScale=ADAPT;dirty=true;
  clearTimeout(idleT);idleT=setTimeout(function(){interacting=0;resScale=1;resize();dirty=true;},260);}
 else{clearTimeout(idleT);idleT=setTimeout(function(){interacting=0;resScale=1;resize();dirty=true;},260);}}
/* ================= render loop (on demand) ================= */
var INERTIA=null;
function inertiaTick(now){if(!INERTIA||drag)return;
 var dt=Math.min(0.05,(now-INERTIA.t)/1000);INERTIA.t=now;
 S.cam.th+=INERTIA.vth*dt;
 S.cam.ph=clamp(S.cam.ph+INERTIA.vph*dt,0.08,Math.PI-0.08);
 var dcy=Math.pow(0.002,dt);
 INERTIA.vth*=dcy;INERTIA.vph*=dcy;
 if(Math.abs(INERTIA.vth)<0.05&&Math.abs(INERTIA.vph)<0.05){INERTIA=null;return;}
 dirty=true;}
function loop(){requestAnimationFrame(loop);animTick(performance.now());inertiaTick(performance.now());
 if(GLLOST)return;
 if(dirty){dirty=false;adaptStep(performance.now());draw();}}
window.addEventListener('resize',function(){resize();dirty=true;});
/* ================= UI helpers ================= */
function hex2rgb(h){return [parseInt(h.slice(1,3),16)/255,parseInt(h.slice(3,5),16)/255,parseInt(h.slice(5,7),16)/255];}
function rgb2hex(c){return '#'+c.map(function(v){return ('0'+Math.round(clamp(v,0,1)*255).toString(16)).slice(-2);}).join('');}
var toastEl=null;
function toast(msg){if(!toastEl){toastEl=document.createElement('div');
  toastEl.style.cssText='position:absolute;bottom:12px;left:0;right:0;margin:auto;width:max-content;max-width:86%;background:#0f766e;color:#fff;padding:9px 14px;border-radius:10px;font-size:13px;z-index:30';
  document.getElementById('viewwrap').appendChild(toastEl);}
 toastEl.textContent=msg;toastEl.style.display='block';
 clearTimeout(toastEl._t);toastEl._t=setTimeout(function(){toastEl.style.display='none';},2600);}
/* ================= UI wiring ================= */
function $(id){return document.getElementById(id);}
document.querySelectorAll('#options [data-tool]').forEach(function(b){
 b.addEventListener('click',function(){
  document.querySelectorAll('#options [data-tool]').forEach(function(x){x.classList.remove('on');});
  b.classList.add('on');S.tool=b.dataset.tool;
  $('hudMode').textContent=b.textContent;});});
document.querySelectorAll('#rail [data-add]').forEach(function(b){
 b.addEventListener('click',function(){addNode(b.dataset.add);toast('أُضيف: '+NAMES[b.dataset.add]);});});
$('btnDel').addEventListener('click',function(){var L=selList();if(!L.length)return;
 var ids=L.map(function(n){return n.id;}),more=true;
 while(more){more=false;S.nodes.forEach(function(n){
  if(n.parent&&ids.indexOf(n.parent)>=0&&ids.indexOf(n.id)<0){ids.push(n.id);more=true;}});}
 S.nodes=S.nodes.filter(function(n){return ids.indexOf(n.id)<0;});
 Object.keys(G).forEach(function(k){if(k.indexOf('edit:')===0&&ids.indexOf(k.slice(5))>=0)delete G[k];});
 S.sel=S.nodes.length?S.nodes[S.nodes.length-1].id:null;S.selSet=S.sel?[S.sel]:[];
 dirty=true;commit();refreshTree();refreshPanels();});
$('btnGrid').addEventListener('click',function(){S.grid=!S.grid;
 $('btnGrid').classList.toggle('on',S.grid);dirty=true;});
/* ---- lights + background panel ---- */
function addLight(type){
 if((S.lights||[]).length>=3){toast('٣ أضواء كحد أقصى');return;}
 S.lights=S.lights||[];
 S.lights.push(type==='point'
  ?{id:'L'+(nextId++),type:'point',pos:[2,2.5,2],dir:[-0.6,-1,-0.45],col:'#ffd9a0',i:1.2}
  :type==='spot'?{id:'L'+(nextId++),type:'spot',pos:[0,4.5,2.5],dir:[0,-1,-0.55],ang:32,pen:0.35,col:'#fff2d6',i:2.2}
  :{id:'L'+(nextId++),type:'dir',dir:[-0.6,-1,-0.45],pos:[2,3,2],col:'#ffffff',i:0.8});
 dirty=true;commit();refreshLights();}
function refreshLights(){
 var box=$('lightList');if(!box)return;box.innerHTML='';
 (S.lights||[]).forEach(function(l,idx){
  var row=document.createElement('div');row.className='lay';
  var nm=document.createElement('span');nm.className='nm';
  nm.textContent=(l.type==='spot'?'كشّاف ':l.type==='point'?'نقطي ':'اتجاهي ')+(idx+1);
  var col=document.createElement('input');col.type='color';col.value=l.col||'#ffffff';
  col.style.cssText='width:34px;height:26px;padding:0;border:0;background:none;flex:0 0 auto';
  col.addEventListener('input',function(){l.col=this.value;dirty=true;});
  col.addEventListener('change',function(){commit();});
  var inten=document.createElement('input');inten.type='range';inten.min='0';inten.max='250';
  inten.value=Math.round((l.i==null?1:l.i)*100);
  inten.style.cssText='width:76px;flex:0 0 auto';
  inten.addEventListener('input',function(){l.i=this.value/100;dirty=true;});
  inten.addEventListener('change',function(){commit();});
  var del=document.createElement('button');del.innerHTML=SVG_TRASH;del.title='حذف الضوء';
  del.addEventListener('click',function(){
   if((S.lights||[]).length<=1){toast('أبقِ ضوءًا واحدًا على الأقل');return;}
   S.lights.splice(idx,1);dirty=true;commit();refreshLights();});
  row.id='lightRow-'+idx;row.dataset.type=l.type||'dir';
  if(S.selLight===idx)row.style.outline='1px solid #e6b84f';
  nm.style.cursor='pointer';nm.addEventListener('click',function(){S.selLight=idx;dirty=true;refreshLights();});
  row.appendChild(nm);row.appendChild(col);row.appendChild(inten);row.appendChild(del);
  box.appendChild(row);
  function vecRow(arr,pref){var tr=document.createElement('div');tr.className='row';tr.style.margin='-4px 0 10px';
   ['س','ص','ع'].forEach(function(ax,ai){
    var d=document.createElement('div');
    var lb=document.createElement('label');lb.textContent=pref+ax;
    var inp=document.createElement('input');inp.type='number';inp.step='0.1';
    inp.value=Math.round(arr[ai]*100)/100;
    inp.addEventListener('input',function(){var v=parseFloat(this.value);if(isNaN(v))return;
     arr[ai]=v;dirty=true;});
    inp.addEventListener('change',function(){commit();});
    d.appendChild(lb);d.appendChild(inp);tr.appendChild(d);});
   box.appendChild(tr);}
  if(l.type==='spot'){vecRow(l.pos=l.pos||[0,4.5,2.5],'موضع ');vecRow(l.dir=l.dir||[0,-1,-0.55],'اتجاه ');
   var ar=document.createElement('div');ar.className='row';ar.style.margin='-4px 0 10px';
   [['ang','زاوية المخروط',5,80,35,1],['pen','نعومة الحافة',0,95,30,100]].forEach(function(f){
    var d=document.createElement('div');var lb=document.createElement('label');lb.textContent=f[1];
    var r=document.createElement('input');r.type='range';r.min=f[2];r.max=f[3];
    r.value=l[f[0]]==null?f[4]:Math.round(l[f[0]]*f[5]);
    r.addEventListener('input',function(){l[f[0]]=this.value/f[5];dirty=true;});
    r.addEventListener('change',function(){commit();});
    r.id='spot'+(f[0]==='ang'?'Ang':'Pen')+'-'+idx;r.className='spotCtl';r.setAttribute('aria-label',f[1]);
    d.appendChild(lb);d.appendChild(r);ar.appendChild(d);});
   ar.id='spotCtl-'+idx;box.appendChild(ar);}
  else vecRow(l.type==='point'?(l.pos=l.pos||[2,3,2]):(l.dir=l.dir||[-0.6,-1,-0.45]),l.type==='point'?'موضع ':'اتجاه ');});
 $('bgCol').value=S.bg||'#070c15';
 $('groundCol').value=S.ground||'#04070d';
 $('btnGround').classList.toggle('on',S.groundOn===true);
 $('btnShadow').classList.toggle('on',S.shadow===true);
 $('shSoft').value=Math.round((S.shadowSoft||1)*10);$('shSoftV').textContent=S.shadowSoft||1;}
$('btnShadow').addEventListener('click',function(){
 if(!SH.fbo){toast('الظل غير متاح على هذا المتصفح');return;}
 S.shadow=!S.shadow;$('btnShadow').classList.toggle('on',S.shadow);
 dirty=true;commit();
 toast(S.shadow?'الظل الاتجاهي مفعّل':'الظل الاتجاهي متوقف');});
$('btnAddDir').addEventListener('click',function(){addLight('dir');});
$('btnAddPoint').addEventListener('click',function(){addLight('point');});
$('btnAddSpot').addEventListener('click',function(){addLight('spot');});
$('shSoft').addEventListener('input',function(){S.shadowSoft=this.value/10;$('shSoftV').textContent=this.value/10;dirty=true;});
$('shSoft').addEventListener('change',function(){commit();});
$('bgCol').addEventListener('input',function(){S.bg=this.value;dirty=true;});
$('bgCol').addEventListener('change',function(){commit();});
$('groundCol').addEventListener('input',function(){S.ground=this.value;dirty=true;});
$('groundCol').addEventListener('change',function(){commit();});
$('btnGround').addEventListener('click',function(){S.groundOn=!S.groundOn;
 $('btnGround').classList.toggle('on',S.groundOn);dirty=true;commit();});
 $('snapStep').addEventListener('change',function(){SNAP=parseFloat(this.value)||0.5;toast('خطوة الحركة '+SNAP);});
$('snapAng').addEventListener('change',function(){SNAP_ANG=parseFloat(this.value)||15;toast('خطوة الدوران '+SNAP_ANG+'°');});
$('btnSnap').addEventListener('click',function(){S.snap=!S.snap;
 $('btnSnap').classList.toggle('on',S.snap);commit();
 toast(S.snap?'التصاق مفعّل: حركة '+SNAP+'، دوران '+SNAP_ANG+'°، تحجيم بخطوات':'التصاق الشبكة متوقف');});
/* ---- duplicate / mirror / array ---- */
function cloneNode(src,pos){
 var c=JSON.parse(JSON.stringify(src));c.id='n'+(nextId++);
 if(pos)c.pos=pos.slice();
 return c;}
function descendantsOf(ids){
 return S.nodes.filter(function(n){
  var p=n.parent,guard=0;
  while(p&&guard++<40){if(ids.indexOf(p)>=0)return true;p=(nodeById(p)||{}).parent;}
  return false;});}
function subtreeTris(L){var t=0;L.forEach(function(n){t+=nodeTris(n);});return t;}
function copySubtree(L,off){
 var roots=L.map(function(n){return n.id;});
 var all=L.concat(descendantsOf(roots));
 var map={},made=[];
 all.forEach(function(n){
  var c=cloneNode(n,off?[n.pos[0]+off[0],n.pos[1]+off[1],n.pos[2]+off[2]]:null);
  if(roots.indexOf(n.id)>=0)c.name=n.name+' نسخة';
  S.nodes.push(c);map[n.id]=c.id;made.push(c);});
 made.forEach(function(c,i){var src=all[i];
  if(src.parent&&map[src.parent])c.parent=map[src.parent];});
 return {made:made,map:map,src:all,roots:roots};}
function dupSelected(off){
 var L=selList();if(!L.length){toast('حدّد جسمًا أولًا');return null;}
 var roots=L.map(function(n){return n.id;});
 var need=subtreeTris(L.concat(descendantsOf(roots)));
 if(sceneTris()+need>TRI_MAX){toast('وصلنا لحد المثلثات المسموح — احذف جسمًا أولًا');return null;}
 var cp=copySubtree(L,off);
 var selIds=cp.roots.map(function(id){return cp.map[id];});
 S.sel=selIds[selIds.length-1];S.selSet=selIds;
 rebuildEditBuffers();dirty=true;commit();refreshTree();refreshPanels();
 return selIds.map(function(id){return nodeById(id);});}
function mirrorSelected(axis){
 var L=selList();if(!L.length){toast('حدّد جسمًا أولًا');return null;}
 var roots=L.map(function(n){return n.id;});
 var need=subtreeTris(L.concat(descendantsOf(roots)));
 if(sceneTris()+need>TRI_MAX){toast('وصلنا لحد المثلثات المسموح');return null;}
 var cp=copySubtree(L,null);
 var M=m4();M[axis*5]=-1;
 cp.made.forEach(function(c){
  var p=c.pos.slice();p[axis]=-p[axis];c.pos=p;
  var R=m4compose([0,0,0],c.rot,[1,1,1]);
  c.rot=eulerFromRM(m4mul(m4mul(M,R),M));
  var sc=c.scale.slice();sc[axis]=-sc[axis];c.scale=sc;
  c.name=c.name.replace(' نسخة',' مرآة');});
 var selIds=cp.roots.map(function(id){return cp.map[id];});
 S.sel=selIds[selIds.length-1];S.selSet=selIds;
 rebuildEditBuffers();dirty=true;commit();refreshTree();refreshPanels();
 toast('مرآة على محور '+(axis===0?'س':'ع'));return selIds.map(function(id){return nodeById(id);});}
function arraySelected(){
 var L=selList();if(!L.length){toast('حدّد جسمًا أولًا');return null;}
 var n=Math.max(2,Math.min(12,parseInt($('arrN').value,10)||3));
 var gap=Math.abs(parseFloat($('arrGap').value))||1.5;
 var ax=parseInt($('arrAxis').value,10);if(isNaN(ax))ax=0;
 var roots=L.map(function(nd){return nd.id;});
 var unit=subtreeTris(L.concat(descendantsOf(roots)));
 if(sceneTris()+unit*(n-1)>TRI_MAX){toast('وصلنا لحد المثلثات المسموح — قلّل العدد');return null;}
 var selIds=[];
 for(var i=1;i<n;i++){
  var off=[0,0,0];off[ax]=gap*i;
  var cp=copySubtree(L,off);
  cp.made.forEach(function(c,ci){var s0=cp.src[ci];
   if(cp.roots.indexOf(s0.id)>=0)c.name=s0.name+' '+(i+1);});
  cp.roots.forEach(function(id){selIds.push(cp.map[id]);});}
 S.sel=selIds[selIds.length-1];S.selSet=selIds;
 rebuildEditBuffers();dirty=true;commit();refreshTree();refreshPanels();
 toast('مصفوفة: '+(selIds.length+L.length)+' جسمًا');
 return selIds.map(function(id){return nodeById(id);});}
$('btnDup').addEventListener('click',function(){if(dupSelected([0.5,0,0]))toast('تم النسخ');});
$('btnMirX').addEventListener('click',function(){mirrorSelected(0);});
$('btnMirZ').addEventListener('click',function(){mirrorSelected(2);});
$('btnArr').addEventListener('click',function(){arraySelected();});
/* ---- start-here walkthrough ---- */
var WALK_KEY='noor3d-walk-v1';
var WALK_STEPS=[
 {t:'ابدأ من قالب جاهز',d:'من تبويب «ملف» اختر «غرفة» أو «حديقة» أو «عرض منتج» لتبدأ من مشهد كامل بدل الشبكة الفارغة، وعدّل أي جسم فيه. لو ما عجبك اضغط ↶ للتراجع.',hi:'#tabs [data-tab="file"]',tab:'file'},
 {t:'أضف جسمًا وحرّكه',d:'اضغط «مكعب» أو «كرة» من الشريط، فيظهر في المشهد ويتحدد. اختر «نقل» أو «دوران» من شريط الأدوات واسحب الأسهم الملونة. اسحب على الخلفية لتدوير الكاميرا وبإصبعين للتكبير.',hi:'#rail'},
 {t:'اختر حركة جاهزة',d:'افتح تبويب «تحريك»، حدّد جسمك واضغط «دوران» أو «نط» أو «مدار» أو «اختفاء». تظهر المفاتيح على الخط الزمني وتقدر تسحبها لتغيير التوقيت.',hi:'#tabs [data-tab="anim"]',tab:'anim'},
 {t:'صدّر فيديو بضغطة',d:'اضغط «🎬 فيديو» في شريط الأدوات. لو مفيش حركة نصوّر دورة كاملة حول المشهد، وإلا نسجّل حركتك. الملف WebM ينزل على جهازك ولا يُرفع لأي مكان.',hi:'#btnQuickVideo'}];
var walkI=0;
function walkShow(i){walkI=Math.max(0,Math.min(WALK_STEPS.length-1,i));
 var st=WALK_STEPS[walkI];
 $('walkStep').textContent='خطوة '+(walkI+1)+' من '+WALK_STEPS.length;
 $('walkTitle').textContent=st.t;$('walkText').textContent=st.d;
 $('walkDots').innerHTML=WALK_STEPS.map(function(_,k){return '<span class="dot'+(k<=walkI?' on':'')+'"></span>';}).join('');
 $('walkNext').textContent=walkI===WALK_STEPS.length-1?'تمام':'التالي';
 $('walk').classList.add('on');walkPoint(st);}
function walkPoint(st){var old=document.querySelector('.walkHi');if(old)old.classList.remove('walkHi');
 var wk=$('walk'),card=wk.querySelector('.wcard');wk.classList.remove('hi');card.style.marginTop=card.style.marginBottom='';
 if(!st||!st.hi)return;
 if(st.tab){var tb=document.querySelector('#tabs [data-tab="'+st.tab+'"]');if(tb)tb.click();}
 var el=document.querySelector(st.hi);if(!el)return;el.classList.add('walkHi');
 try{el.scrollIntoView({block:'nearest',inline:'nearest'});}catch(e){}
 var r=el.getBoundingClientRect();wk.classList.add('hi');
 if(r.top+r.height/2<innerHeight/2){wk.style.alignItems='flex-end';}else{wk.style.alignItems='flex-start';}}
function walkClose(){var old=document.querySelector('.walkHi');if(old)old.classList.remove('walkHi');$('walk').classList.remove('on','hi');$('walk').style.alignItems='';
 try{localStorage.setItem(WALK_KEY,'done');}catch(e){}}
$('walkNext').addEventListener('click',function(){if(walkI>=WALK_STEPS.length-1)walkClose();else walkShow(walkI+1);});
$('walkSkip').addEventListener('click',walkClose);
$('btnHelp').addEventListener('click',function(){walkShow(0);});
/* ---- keyboard shortcuts ---- */
var KEY_ROWS=[
 ['1 2 3 4','أدوات: تحديد / نقل / دوران / تكبير'],
 ['D','نسخة من المحدد'],
 ['Delete','حذف المحدد'],
 ['Z','تركيز الكاميرا على المحدد'],
 ['Ctrl + Z','تراجع'],
 ['Ctrl + Y','إعادة'],
 ['G','إظهار أو إخفاء الشبكة'],
 ['L','التصاق الشبكة'],
 ['F','تظليل سريع'],
 ['Space','تشغيل أو إيقاف الحركة'],
 ['Esc','إلغاء التحديد أو إغلاق النافذة'],
 ['H','لوحة الاختصارات (أو ؟)']];
(function(){var kl=$('keysList');
 KEY_ROWS.forEach(function(r){
  var row=document.createElement('div');row.className='krow';
  var t=document.createElement('span');t.textContent=r[1];
  var k=document.createElement('kbd');k.setAttribute('dir','ltr');k.textContent=r[0];
  row.appendChild(t);row.appendChild(k);kl.appendChild(row);});})();
function keysOpen(){$('keys').classList.add('on');}
function keysClose(){$('keys').classList.remove('on');}
$('btnKeys').addEventListener('click',keysOpen);
$('keysClose').addEventListener('click',keysClose);
$('keys').addEventListener('click',function(e){if(e.target===this)keysClose();});
function pickTool(t){var b=document.querySelector('#options [data-tool="'+t+'"]');if(b)b.click();}
window.addEventListener('keydown',function(e){
 var tag=(e.target&&e.target.tagName||'').toLowerCase();
 if(tag==='input'||tag==='textarea'||tag==='select')return;
 var k=(e.key||'').toLowerCase();
 if(e.ctrlKey||e.metaKey){
  if(k==='z'&&!e.shiftKey){e.preventDefault();undo();}
  else if(k==='y'||(k==='z'&&e.shiftKey)){e.preventDefault();redo();}
  return;}
 if(k==='1'||k==='2'||k==='3'||k==='4'){pickTool(['select','move','rotate','scale'][+k-1]);}
 else if(k==='d'){dupSelected([0.5,0,0]);}
 else if(e.key==='Delete'||e.key==='Backspace'){$('btnDel').click();e.preventDefault();}
 else if(k==='g'){$('btnGrid').click();}
 else if(k==='l'){$('btnSnap').click();}
 else if(k==='z'){frameSel(false);}
 else if(k==='f'){$('btnFast').click();}
 else if(e.key===' '){$('btnPlay').click();e.preventDefault();}
 else if(e.key==='Escape'){
  if($('keys').classList.contains('on'))keysClose();
  else if($('walk').classList.contains('on'))walkClose();
  else setSel(null);}
 else if(k==='?'||k==='h'||k==='/'){keysOpen();}
});
function revealMore(){var o=$('options'),a=$('btnMulti'),z=$('btnSnap');
 try{var or=o.getBoundingClientRect(),ar=a.getBoundingClientRect(),zr=z.getBoundingClientRect();
  if(!ar.width)return;
  var lo=Math.min(ar.left,zr.left),hi=Math.max(ar.right,zr.right),d=0;
  if(lo<or.left+16)d=lo-(or.left+16);else if(hi>or.right-16)d=hi-(or.right-16);
  if(d)o.scrollBy({left:d,behavior:'auto'});}catch(e){}}
$('btnMore').addEventListener('click',function(){var o=$('options'),on=!o.classList.contains('more');
 o.classList.toggle('more',on);this.setAttribute('aria-expanded',on?'true':'false');
 if(on)revealMore();});
function frameAllOrReset(reset){
 if(!S.nodes.some(function(n){return n.visible&&nodeTris(n);})){toast('لا يوجد شيء ظاهر لعرضه');return false;}
 var t=frameTarget(true);if(reset){t.th=0.7;t.ph=1.0;}camGoTo(t);return true;}
$('btnFrameAll').addEventListener('click',function(){frameAllOrReset(false);});
$('btnResetView').addEventListener('click',function(){frameAllOrReset(true);});
$('btnFrame').addEventListener('click',function(){if(!selNode()){toast('حدّد جسمًا أولًا ثم اضغط تركيز');return;}frameSel(false);});
$('btnMulti').addEventListener('click',function(){S.multi=!S.multi;
 $('btnMulti').classList.toggle('on',S.multi);
 if(!S.multi)S.selSet=S.sel?[S.sel]:[];refreshTree();syncMulti();});
$('alMulti').addEventListener('click',function(){$('btnMulti').click();});
$('msMulti').addEventListener('click',function(){$('btnMulti').click();});
$('btnFast').addEventListener('click',function(){S.fast=!S.fast;
 $('btnFast').classList.toggle('on',S.fast);dirty=true;saveAuto();});
document.querySelectorAll('nav#tabs button').forEach(function(b){
 b.addEventListener('click',function(){
  document.querySelectorAll('nav#tabs button').forEach(function(x){x.classList.remove('on');});
  document.querySelectorAll('section.panel').forEach(function(x){x.classList.remove('on');});
  b.classList.add('on');$('p-'+b.dataset.tab).classList.add('on');
  try{var nv=b.parentElement,br=b.getBoundingClientRect(),nr=nv.getBoundingClientRect();if(br.left<nr.left+8||br.right>nr.right-8)nv.scrollBy({left:(br.left+br.right)/2-(nr.left+nr.right)/2});}catch(e){}
  if(b.dataset.tab==='light')refreshLights();
  try{b.scrollIntoView({inline:'center',block:'nearest'});}catch(e){};});});
$('btnEditToggle').addEventListener('click',function(){
 if(S.editing)editExit();else editEnter(selNode());});
document.querySelectorAll('#edModes button').forEach(function(b){
 b.addEventListener('click',function(){if(!S.editing)return;S.editing.mode=b.dataset.em;
  S.editing.vert=null;refreshEditUI();dirty=true;});});
$('edAmt').addEventListener('input',function(){$('edAmtV').textContent=this.value+'٪';});
$('btnExtrude').addEventListener('click',function(){var ed=S.editing,nd=ed&&nodeById(ed.nodeId);
 if(!nd||!ed.faces.length){toast('حدّد وجهًا أولًا');return;}
 var h=$('edAmt').value/50;
 ed.faces.slice().forEach(function(t){editExtrude(nd.edit,t,h);});
 uploadEdit(nd);ed.faces=[];dirty=true;commit();refreshTree();});
$('btnInset').addEventListener('click',function(){var ed=S.editing,nd=ed&&nodeById(ed.nodeId);
 if(!nd||!ed.faces.length){toast('حدّد وجهًا أولًا');return;}
 var f=Math.max(0.15,1-$('edAmt').value/120);
 ed.faces.slice().forEach(function(t){editInset(nd.edit,t,f);});
 uploadEdit(nd);dirty=true;commit();});
$('btnPlay').addEventListener('click',function(){if(PLAY.on)animStop();else animPlay();});
$('btnKey').addEventListener('click',function(){var nd=selNode();
 if(!nd){toast('حدّد جسمًا أولًا');return;}animAddKey(nd);});
$('anSeek').addEventListener('input',function(){animSeek(this.value/1000*PLAY.dur);});
$('anDur').addEventListener('change',function(){var v=parseFloat(this.value);
 if(v>=1&&v<=60){PLAY.dur=v;commit();}refreshAnimUI();});
$('anEase').addEventListener('change',function(){PLAY.ease=this.value;animApply(PLAY.t);commit();});
/* ================= pose library (starter animations) ================= */
function poseFinish(dur,ease){PLAY.dur=dur;$('anDur').value=dur;PLAY.ease=ease;$('anEase').value=ease;
 animSeek(0);commit();refreshTree();refreshPanels();refreshAnimUI();}
function poseBounce(){var nd={id:'n'+(nextId++),type:'sphere',name:'كرة تقفز',
 pos:[0,0.5,0],rot:[0,0,0],scale:[1,1,1],visible:true,
 mat:{color:'#e07b4f',metal:0.05,rough:0.5},
 anim:{pos:[{t:0,v:[0,0.5,0]},{t:0.5,v:[0,2.1,0]},{t:1,v:[0,0.5,0]},{t:1.5,v:[0,1.35,0]},{t:2,v:[0,0.5,0]}],rot:[],scale:[]}};
 S.nodes.push(nd);S.sel=nd.id;S.selSet=[nd.id];
 poseFinish(2,'smooth');toast('أُضيفت كرة تقفز — اضغط تشغيل');}
function posePendulum(){
 var pv={id:'n'+(nextId++),type:'grp',name:'محور البندول',pos:[0,2.6,0],rot:[0,0,0],scale:[1,1,1],visible:true,
  mat:{color:'#4f8fdd',metal:0.1,rough:0.55},
  anim:{pos:[],rot:[{t:0,v:[0,0,0.61]},{t:0.6,v:[0,0,-0.61]},{t:1.2,v:[0,0,0.61]},{t:1.8,v:[0,0,-0.61]},{t:2.4,v:[0,0,0.61]}],scale:[]}};
 var rod={id:'n'+(nextId++),type:'box',name:'ذراع البندول',pos:[0,-1,0],rot:[0,0,0],scale:[0.18,2,0.18],visible:true,parent:pv.id,
  mat:{color:'#8b93a7',metal:0.6,rough:0.35}};
 var bob={id:'n'+(nextId++),type:'sphere',name:'ثقل البندول',pos:[0,-2.1,0],rot:[0,0,0],scale:[0.7,0.7,0.7],visible:true,parent:pv.id,
  mat:{color:'#e07b4f',metal:0.2,rough:0.4}};
 S.nodes.push(pv);S.nodes.push(rod);S.nodes.push(bob);
 S.sel=pv.id;S.selSet=[pv.id];
 poseFinish(2.4,'smooth');toast('أُضيف بندول — المحور أب للذراع والثقل؛ اضغط تشغيل');}
function poseTurntable(){var nd={id:'n'+(nextId++),type:'box',name:'قرص دوّار',
 pos:[0,0.75,0],rot:[0,0,0],scale:[1.5,1.5,1.5],visible:true,
 mat:{color:'#5fd6a2',metal:0.3,rough:0.4},
 anim:{pos:[],rot:[{t:0,v:[0,0,0]},{t:3,v:[0,Math.PI*2,0]}],scale:[]}};
 S.nodes.push(nd);S.sel=nd.id;S.selSet=[nd.id];
 poseFinish(3,'linear');toast('أُضيف قرص دوّار باستيفاء خطي — اضغط تشغيل');}
function posePathCircle(){var nd={id:'n'+(nextId++),type:'sphere',name:'مسار دائري',
 pos:[1.6,0.5,0],rot:[0,0,0],scale:[0.7,0.7,0.7],visible:true,
 mat:{color:'#5eead4',metal:0.4,rough:0.25},
 anim:{pos:[{t:0,v:[1.6,0.5,0]},{t:0.75,v:[0,0.5,1.6]},{t:1.5,v:[-1.6,0.5,0]},
  {t:2.25,v:[0,0.5,-1.6]},{t:3,v:[1.6,0.5,0]}],rot:[],scale:[]}};
 S.nodes.push(nd);S.sel=nd.id;S.selSet=[nd.id];
 poseFinish(3,'linear');toast('أُضيف مسار دائري — اضغط تشغيل');}
var POSE_LIB=[{t:'كرة تقفز',d:'مفاتيح موضع بارتفاعين متناقصين واستيفاء ناعم.',f:poseBounce},
 {t:'بندول يتأرجح',d:'محور (مجموعة) أب لذراع وثقل؛ تدوير المحور يحركهما معًا.',f:posePendulum},
 {t:'قرص دوّار',d:'دورة كاملة خلال ٣ ثوانٍ باستيفاء خطي ثابت.',f:poseTurntable},
 {t:'مسار دائري',d:'مفاتيح موضع على دائرة كاملة خلال ٣ ثوانٍ (مسار متابعة بسيط).',f:posePathCircle}];
(function(){var pl=$('poseList');
 POSE_LIB.forEach(function(po){
  var box=document.createElement('div');box.style.cssText='border:1px solid #1c2740;border-radius:10px;padding:8px;margin:0 0 8px;display:flex;align-items:center;gap:8px';
  var tx=document.createElement('div');tx.style.flex='1';
  var tt=document.createElement('div');tt.textContent=po.t;tt.style.cssText='font-size:13px;font-weight:bold';
  var dd=document.createElement('p');dd.className='note';dd.style.margin='2px 0 0';dd.textContent=po.d;
  tx.appendChild(tt);tx.appendChild(dd);
  var bb=document.createElement('button');bb.className='b g';bb.style.cssText='margin:0;padding:8px 14px;font-size:13px;width:auto;flex:0 0 auto';
  bb.textContent='طبّق';bb.addEventListener('click',po.f);
  box.appendChild(tx);box.appendChild(bb);pl.appendChild(box);});})();
$('camSave').addEventListener('click',camSaveView);
$('camKey').addEventListener('click',camAddKey);
$('camFollow').addEventListener('click',function(){S.camFollow=!S.camFollow;refreshCamUI();});
$('camClear').addEventListener('click',function(){S.camTrack=[];commit();refreshCamUI();toast('مُسح مسار الكاميرا');});
/* ---- one-tap animation presets for the selected object ---- */
var ANIM_PRESETS=[
 {k:'spin',t:'دوران',d:'دورة كاملة حول المحور الرأسي',dur:3,ease:'linear'},
 {k:'bounce',t:'نط',d:'يقفز ثلاث مرات وارتفاعه يقل',dur:2,ease:'smooth'},
 {k:'orbit',t:'مدار',d:'يدور في دائرة حول مركز المشهد',dur:4,ease:'linear'},
 {k:'fade',t:'اختفاء',d:'يتلاشى ثم يظهر من جديد',dur:3,ease:'smooth'}];
function animPreset(k,quiet){var nd=selNode();
 if(!nd){if(!quiet)toast('حدّد جسمًا أولًا ثم اختر الحركة');return false;}
 var P0=ANIM_PRESETS.filter(function(x){return x.k===k;})[0];if(!P0)return false;
 animStop();animSeek(0);
 if(!nd.anim)nd.anim={pos:[],rot:[],scale:[]};
 var p=nd.pos.slice(),r=nd.rot.slice(),d=P0.dur,i;
 if(k==='spin'){nd.anim.rot=[{t:0,v:r.slice()},{t:d,v:[r[0],r[1]+Math.PI*2,r[2]]}];}
 else if(k==='bounce'){var H=1.4;
  nd.anim.pos=[{t:0,v:p.slice()},{t:0.35,v:[p[0],p[1]+H,p[2]]},{t:0.7,v:p.slice()},{t:1.0,v:[p[0],p[1]+H*0.55,p[2]]},{t:1.3,v:p.slice()},{t:1.6,v:[p[0],p[1]+H*0.25,p[2]]},{t:d,v:p.slice()}];}
 else if(k==='orbit'){var R=Math.hypot(p[0],p[2]);if(R<1.2)R=2;var a0=Math.atan2(p[2],p[0]);
  nd.anim.pos=[];for(i=0;i<=8;i++){var an=a0+i/8*Math.PI*2;
   nd.anim.pos.push({t:d*i/8,v:[R*Math.cos(an),p[1],R*Math.sin(an)]});}}
 else if(k==='fade'){var a=nd.mat.alpha==null?1:nd.mat.alpha;if(a<0.9)a=1;nd.mat.alpha=a;
  nd.anim.alpha=[{t:0,v:[a,0,0]},{t:d/2,v:[0.08,0,0]},{t:d,v:[a,0,0]}];}
 PLAY.dur=d;$('anDur').value=d;PLAY.ease=P0.ease;$('anEase').value=P0.ease;PLAY.loop=true;$('anLoop').textContent='تكرار ✓';
 animSeek(0);commit();refreshTree();refreshPanels();refreshAnimUI();
 if(!quiet){animPlay();toast('طُبّقت حركة «'+P0.t+'» على '+nd.name);}
 return true;}
(function(){var host=$('animPresets');
 ANIM_PRESETS.forEach(function(P0){var b=document.createElement('button');b.className='b g';b.id='anim-'+P0.k;
  b.setAttribute('aria-label','حركة '+P0.t);b.style.cssText='margin:0;padding:10px 4px;font-size:13px';
  b.innerHTML='';b.textContent=P0.t;b.title=P0.d;
  b.addEventListener('click',function(){animPreset(P0.k);});host.appendChild(b);});
 var c=document.createElement('button');c.className='b g';c.id='anim-clear';c.style.cssText='margin:0;padding:10px 4px;font-size:13px;grid-column:1/-1';
 c.textContent='مسح حركة الجسم';
 c.addEventListener('click',function(){var nd=selNode();if(!nd){toast('حدّد جسمًا أولًا');return;}
  animStop();if(nd.anim&&nd.anim.alpha&&nd.anim.alpha.length&&nd.mat)nd.mat.alpha=1;nd.anim=null;commit();refreshAnimUI();dirty=true;toast('مُسحت حركة الجسم');});
 host.appendChild(c);})();
/* ---- one-tap video ---- */
var REC=false;
function hasAnyAnim(){return S.camTrack.length>=2||S.nodes.some(function(n){return n.anim&&(n.anim.pos.length>1||n.anim.rot.length>1||n.anim.scale.length>1||(n.anim.alpha&&n.anim.alpha.length>1));});}
function quickVideo(){if(REC){toast('التسجيل شغّال بالفعل');return;}
 var turn=$('webmTurn'),was=turn.classList.contains('on'),any=hasAnyAnim();
 if(!any){turn.classList.add('on');toast('مفيش حركة، فسنصوّر دورة كاملة حول المشهد');}
 exportWebM();
 if(!any&&!was)turn.classList.remove('on');}
$('btnQuickVideo').addEventListener('click',quickVideo);
$('anLoop').addEventListener('click',function(){PLAY.loop=!PLAY.loop;
 this.textContent=PLAY.loop?'تكرار ✓':'تكرار ✕';});

function animTracks(nd){var o=[nd.anim.pos,nd.anim.rot,nd.anim.scale];if(nd.anim.alpha&&nd.anim.alpha.length)o.push(nd.anim.alpha);return o;}
/* ---- timeline strip (object keys + camera keys) ---- */
function tlTimes(row){var nd=selNode(),set=[];
 var tracks=row==='cam'?[S.camTrack]:(nd&&nd.anim?animTracks(nd):[]);
 tracks.forEach(function(tr){tr.forEach(function(k){
  if(!set.some(function(x){return Math.abs(x-k.t)<0.001;}))set.push(k.t);});});
 return set.sort(function(a,b){return a-b;});}
function tlMove(row,oldT,newT){var nd=selNode();
 var tracks=row==='cam'?[S.camTrack]:(nd&&nd.anim?animTracks(nd):[]);
 tracks.forEach(function(tr){tr.forEach(function(k){if(Math.abs(k.t-oldT)<0.001)k.t=newT;});
  tr.sort(function(a,b){return a.t-b.t;});});}
var TLSIG='';
function tlRender(){var host=$('tl');if(!host)return;
 var sig=JSON.stringify([tlTimes('obj'),tlTimes('cam'),PLAY.dur,S.sel]);
 if(sig!==TLSIG){TLSIG=sig;
 ['obj','cam'].forEach(function(row){var el=row==='cam'?$('tlCam'):$('tlObj');el.innerHTML='';
  var lab=document.createElement('span');lab.textContent=row==='cam'?'كاميرا':'جسم';
  lab.style.cssText='position:absolute;right:6px;top:8px;font-size:10px;color:#4d5d73;direction:rtl;pointer-events:none';el.appendChild(lab);
  tlTimes(row).forEach(function(t){var d=document.createElement('div');d.className='tlkey';d.dataset.t=t;
   d.style.cssText='position:absolute;top:7px;width:18px;height:18px;margin-left:-9px;transform:rotate(45deg) scale(.72);background:'+(row==='cam'?'#e6b84f':'#2ee6c5')+';border-radius:3px;cursor:ew-resize;left:'+(t/PLAY.dur*100)+'%';
   var live=false;
   function cxOf(ev){var tt=(ev.touches&&ev.touches[0])||(ev.changedTouches&&ev.changedTouches[0]);return tt?tt.clientX:ev.clientX;}
   function start(e){if(live)return;live=true;
    if(e.cancelable)e.preventDefault();e.stopPropagation();
    var rect=el.getBoundingClientRect(),cur=t,moved=false;
    if(e.pointerId!=null){try{d.setPointerCapture(e.pointerId);}catch(_){}}
    function mv(ev){var nt=clamp(Math.round((cxOf(ev)-rect.left)/rect.width*PLAY.dur/0.05)*0.05,0,PLAY.dur);
     if(ev.cancelable&&ev.type==='touchmove')ev.preventDefault();
     if(Math.abs(nt-cur)>0.001){moved=true;tlMove(row,cur,nt);cur=nt;d.style.left=(cur/PLAY.dur*100)+'%';animApply(PLAY.t);}}
    function up(){['pointermove','mousemove','touchmove'].forEach(function(n){document.removeEventListener(n,mv,true);});
     ['pointerup','pointercancel','mouseup','touchend','touchcancel'].forEach(function(n){document.removeEventListener(n,up,true);});
     live=false;
     if(moved){commit();TLSIG='';refreshAnimUI();}else animSeek(cur);}
    ['pointermove','mousemove'].forEach(function(n){document.addEventListener(n,mv,true);});
    document.addEventListener('touchmove',mv,{capture:true,passive:false});
    ['pointerup','pointercancel','mouseup','touchend','touchcancel'].forEach(function(n){document.addEventListener(n,up,true);});}
   d.addEventListener('pointerdown',start);
   d.addEventListener('mousedown',start);
   d.addEventListener('touchstart',start,{passive:false});
   el.appendChild(d);});
  var rowTap=function(e){if(e.target!==el)return;var r=el.getBoundingClientRect();
   var tt=(e.touches&&e.touches[0])||e;animSeek(clamp((tt.clientX-r.left)/r.width*PLAY.dur,0,PLAY.dur));};
  el.onpointerdown=rowTap;el.onmousedown=rowTap;el.ontouchstart=rowTap;});}
 var h=$('tlHead');if(h)h.style.left='calc('+(PLAY.t/PLAY.dur*100)+'% - 1px)';}

function refreshAnimUI(){tlRender();$('anT').textContent=PLAY.t.toFixed(2);
 $('anDurV').textContent=PLAY.dur;$('anSeek').value=Math.round(PLAY.t/PLAY.dur*1000);
 var nd=selNode(),kl=$('keyList');kl.innerHTML='';
 if(!nd||!nd.anim)return;
 ['pos','rot','scale'].forEach(function(k){
  nd.anim[k].forEach(function(key,ki){var c=document.createElement('span');
   c.className='chip';c.style.cssText='display:inline-block;border:1px solid #263449;border-radius:999px;padding:6px 10px;font-size:12px;color:#c7d3e3;background:#0b1220;margin:3px;cursor:pointer';
   var nm={pos:'موضع',rot:'دوران',scale:'مقياس'}[k];
   c.textContent=nm+' '+key.t.toFixed(2)+'ث ✕';
   c.title='اضغط للانتقال، اضغط مطولًا للحذف';
   var pressT=null;
   c.addEventListener('pointerdown',function(){pressT=setTimeout(function(){
    nd.anim[k].splice(ki,1);commit();refreshAnimUI();toast('حُذف المفتاح');},550);});
   c.addEventListener('pointerup',function(){if(pressT){clearTimeout(pressT);pressT=null;animSeek(key.t);}});
   c.addEventListener('pointerleave',function(){if(pressT){clearTimeout(pressT);pressT=null;}});
   kl.appendChild(c);});});}
/* ================= WebM export (MediaRecorder, deterministic frames) ================= */
function exportWebM(){
 if(typeof MediaRecorder==='undefined'||!cv.captureStream){exportSprite();return;}
 var mime=['video/webm;codecs=vp9','video/webm;codecs=vp8','video/webm']
  .filter(function(m){try{return MediaRecorder.isTypeSupported(m);}catch(e){return false;}})[0];
 if(!mime){exportSprite();return;}
 if(REC)return;REC=true;
 var wasOn=PLAY.on;animStop();
 var q=parseInt($('webmQ').value,10)||0;
 var turn=$('webmTurn').classList.contains('on');
 var fps=30,frames=Math.min(Math.round(PLAY.dur*fps),900),f=0;
 var keepRes=resScale,keepCam={t:S.cam.t.slice(),d:S.cam.d,th:S.cam.th,ph:S.cam.ph},keepTh=S.cam.th,camFly=S.camFollow&&S.camTrack.length>=2;resScale=1;
 if(q){S.expSize=[q===1080?1920:1280,q===1080?1080:720];resize();}
 else{S.expSize=null;resize();}
 var br=q===1080?6000000:(q===720?3000000:2500000);
 var stream=cv.captureStream(0),track=stream.getVideoTracks()[0];
 var rec=new MediaRecorder(stream,{mimeType:mime,videoBitsPerSecond:br});
 var chunks=[];rec.ondataavailable=function(e){if(e.data&&e.data.size)chunks.push(e.data);};
 rec.onstop=function(){REC=false;var blob=new Blob(chunks,{type:'video/webm'});
  if(blob.size>500)download('noor-anim.webm',blob);
  else toast('فشل التسجيل — جرّب متصفحًا أحدث');
  S.expSize=null;S.cam.t=keepCam.t;S.cam.d=keepCam.d;S.cam.th=keepCam.th;S.cam.ph=keepCam.ph;resScale=keepRes;resize();dirty=true;
  if(wasOn)animPlay();};
 rec.start();
 toast('جارٍ تسجيل الفيديو ('+PLAY.dur+' ث)'+(q?' بدقة '+q+'p':'')+'…');
 var t0=performance.now(),dur=Math.min(PLAY.dur,60);
 (function step(){var el=(performance.now()-t0)/1000;
  if(el>=dur){animApply(dur);if(turn&&!camFly)S.cam.th=keepTh+Math.PI*2;draw();if(track.requestFrame)track.requestFrame();
   setTimeout(function(){rec.stop();},60);return;}
  animApply(el);
  if(turn&&!camFly)S.cam.th=keepTh+Math.PI*2*(el/dur);
  draw();if(track.requestFrame)track.requestFrame();
  f++;setTimeout(step,Math.max(4,Math.round(1000/fps)-8));})();}
/* fallback: sprite-sheet PNG of frames when recording is unsupported */
function exportSprite(){
 var fps=8,frames=Math.min(Math.round(PLAY.dur*fps),48),cols=6;
 var rows=Math.ceil(frames/cols),tw=320,th=Math.round(tw*cv.clientHeight/Math.max(cv.clientWidth,1));
 var sheet=document.createElement('canvas');sheet.width=cols*tw;sheet.height=rows*th;
 var sx=sheet.getContext('2d'),keep=resScale;resScale=1;
 for(var f=0;f<frames;f++){animApply(f/fps);draw();
  sx.drawImage(cv,(f%cols)*tw,Math.floor(f/cols)*th,tw,th);}
 resScale=keep;resize();dirty=true;
 sheet.toBlob(function(b){download('noor-anim-frames.png',b);
  toast('المتصفح لا يدعم تسجيل الفيديو — صدّرنا لوحة إطارات PNG');},'image/png');}
$('btnWebM').addEventListener('click',exportWebM);
$('btnWebM2').addEventListener('click',exportWebM);
var GEN_EXAMPLES_SAFE={
 'برج ملتف':'# name: برج ملتف\nparam floors = 8 1..24\nparam twist = 12 0..45\nrepeat i from 0 to floors-1:\n  box at (0, i*0.55, 0) size (1.4 - i*0.04, 0.5, 1.4 - i*0.04) rotate (0, i*twist, 0) color #4f8fdd\nend',
 'سلم حلزوني':'# name: سلم حلزوني\nparam steps = 16 3..40\nparam rise = 0.22 0..1\nrepeat i from 0 to steps-1:\n  let a = i * 25\n  box at (1.1*cos(a*pi/180), i*rise, 1.1*sin(a*pi/180)) size (0.9, 0.08, 0.5) rotate (0, -a, 0) color #e07b4f\nend',
 'موجة':'# name: موجة\nparam n = 81 9..196\nparam amp = 0.5 0..2\nrepeat i from 0 to n-1:\n  let x = i % 9\n  let z = floor(i / 9)\n  box at ((x-4)*0.6, amp*sin((x+z)*0.8), (z-4)*0.6) size (0.55, 0.12, 0.55) color #5fd6a2\nend'};
(function(){var sel=$('genEx');
 Object.keys(GEN_EXAMPLES_SAFE).forEach(function(k){var o=document.createElement('option');
  o.value=k;o.textContent=k;sel.appendChild(o);});
 sel.addEventListener('change',function(){if(this.value){$('genCode').value=GEN_EXAMPLES_SAFE[this.value];genRun();}});})();
var GEN_HELP=[
 {t:'شكل واحد بلونه',d:'كل أمر شكل يقبل at و size و rotate و color.',
  c:'box at (0, 0.5, 0) size (1.5, 1, 1) rotate (0, 30, 0) color #e07b4f'},
 {t:'تكرار بمنزلق',d:'param يصنع منزلقًا يظهر تحت المحرر، واستخدمه داخل repeat.',
  c:'# name: صف\nparam n = 6 1..24\nparam gap = 1.2 0.4..3\nrepeat i from 0 to n-1:\n  sphere at ((i-(n-1)/2)*gap, 0.5, 0) color #4f8fdd\nend'},
 {t:'تكرار متداخل',d:'repeat داخل repeat لشبكات وأسطح.',
  c:'# name: شبكة\nparam n = 4 2..8\nrepeat x from 0 to n-1:\n  repeat z from 0 to n-1:\n    box at ((x-(n-1)/2)*1.2, 0.25, (z-(n-1)/2)*1.2) size (1, 0.5, 1) color #5fd6a2\n  end\nend'},
 {t:'مجموعات (عظام بسيطة)',d:'group تجمع أشكالها في جسم ابن يتحرك مع أبيه؛ تتداخل مع repeat.',
  c:'# name: عجلة\ngroup at (0, 1, 0):\n  cylinder at (0, 0, 0) radius 0.9 height 0.25 color #e07b4f\n  repeat i from 0 to 5:\n    let a = i * 60\n    box at (0.6*cos(a*pi/180), 0.2, 0.6*sin(a*pi/180)) size (1.0, 0.1, 0.14) rotate (0, -a, 0) color #4f8fdd\n  end\nend'},
 {t:'لون مختلف لكل مجموعة',d:'كل شكل يحمل لونه؛ التصدير GLB يحفظها كخامات متعددة.',
  c:'# name: لونان\nrepeat i from 0 to 5:\n  box at (i*1.2-3, 0.5, -0.8) color #e07b4f\nend\nrepeat i from 0 to 5:\n  box at (i*1.2-3, 0.5, 0.8) rotate (0, i*15, 0) color #4f8fdd\nend'}];
(function(){var list=$('genHelpList');
 GEN_HELP.forEach(function(h){
  var box=document.createElement('div');box.style.cssText='border:1px solid #1c2740;border-radius:10px;padding:8px;margin:0 0 8px';
  var tt=document.createElement('div');tt.textContent=h.t;tt.style.cssText='font-size:13px;font-weight:bold;margin-bottom:2px';
  var dd=document.createElement('p');dd.className='note';dd.style.margin='0 0 6px';dd.textContent=h.d;
  var pre=document.createElement('pre');pre.dir='ltr';pre.textContent=h.c.replace(/\n/g,'\n');
  pre.style.cssText='margin:0 0 6px;padding:8px;border-radius:8px;background:#0b1220;border:1px solid #263449;font-family:monospace;font-size:11.5px;line-height:1.6;white-space:pre-wrap;text-align:left';
  var bb=document.createElement('button');bb.className='b g';bb.style.cssText='margin:0;padding:8px 12px;font-size:13px;width:auto';
  bb.textContent='أدرج في المحرر';
  bb.addEventListener('click',function(){$('genCode').value=h.c;genRun();toast('أُدرج المثال وشُغّل');});
  box.appendChild(tt);box.appendChild(dd);box.appendChild(pre);box.appendChild(bb);
  list.appendChild(box);});})();
function genAnimExample(){
 var code='# name: زهرة\nparam petals = 8 3..16\ncylinder at (0, 0.2, 0) radius 0.35 height 0.4 color #f3d14f\nrepeat i from 0 to petals-1:\n  let a = i * 360 / petals\n  box at (1.1*cos(a*pi/180), 0.4, 1.1*sin(a*pi/180)) size (1.3, 0.15, 0.45) rotate (0, -a, 0) color #e05f8f\nend';
 $('genCode').value=code;genRun();
 var nd=selNode();if(!nd||!nd.gen)return;
 PLAY.dur=4;$('anDur').value=4;
 animSeek(0);nd.rot=[0,0,0];animAddKey(nd);
 animSeek(4);nd.rot=[0,Math.PI*2,0];animAddKey(nd);
 animSeek(0);
 toast('أُضيف مفتاحا دوران — افتح تبويب تحريك واضغط تشغيل');}
$('btnGenAnim').addEventListener('click',genAnimExample);
var GEN_LIB=[{k:"tree",t:"شجرة",c:"# name: شجرة\nparam trunk = 1.6 0.8..3\nparam layers = 3 1..5\nparam spread = 1.1 0.6..2\ncylinder at (0, trunk/2, 0) radius 0.18 height trunk color #7a4a2b\nrepeat i from 0 to layers-1:\n  box at (0, trunk + i*0.45*spread*0.7, 0) size (spread*2 - i*0.35, spread*0.8, spread*2 - i*0.35) rotate (0, i*30, 0) color #3f9b55\nend"},
 {k:"house",t:"بيت",c:"# name: بيت\nparam w = 2.4 1.5..4\nparam d = 2 1.5..4\nparam h = 1.4 1..2.5\nlet L = w/2/cos(35*pi/180) + 0.15\nbox at (0, h/2, 0) size (w, h, d) color #e8d5b0\nbox at (w/4, h + w/4*tan(35*pi/180), 0) size (L, 0.1, d+0.3) rotate (0, 0, -35) color #b5533c\nbox at (-w/4, h + w/4*tan(35*pi/180), 0) size (L, 0.1, d+0.3) rotate (0, 0, 35) color #b5533c\nbox at (0, 0.4, d/2+0.01) size (0.5, 0.8, 0.05) color #7a4a2b\nbox at (-w/3, h*0.6, d/2+0.01) size (0.4, 0.4, 0.05) color #9fd0f0\nbox at (w/3, h*0.6, d/2+0.01) size (0.4, 0.4, 0.05) color #9fd0f0"},
 {k:"car",t:"سيارة",c:"# name: سيارة\nparam len = 3 2..4.5\nbox at (0, 0.45, 0) size (len, 0.5, 1.3) color #d94a4a\nbox at (-len*0.05, 0.9, 0) size (len*0.5, 0.45, 1.2) color #9fd0f0\nrepeat i from 0 to 1:\n  repeat j from 0 to 1:\n    cylinder at ((i*2-1)*len*0.32, 0.32, (j*2-1)*0.66) radius 0.32 height 0.25 rotate (90, 0, 0) color #222222\n  end\nend"},
 {k:"chair",t:"كرسي",c:"# name: كرسي\nparam legH = 0.5 0.3..1\nbox at (0, legH+0.05, 0) size (0.9, 0.1, 0.9) color #b07a45\nbox at (0, legH+0.55, -0.4) size (0.9, 0.9, 0.1) color #b07a45\nrepeat i from 0 to 1:\n  repeat j from 0 to 1:\n    box at ((i*2-1)*0.37, legH/2, (j*2-1)*0.37) size (0.1, legH, 0.1) color #8a5a2e\n  end\nend"},
 {k:"table",t:"طاولة",c:"# name: طاولة\nparam w = 2 1..4\nparam d = 1.2 0.8..3\nparam h = 0.9 0.5..1.4\nbox at (0, h, 0) size (w, 0.1, d) color #b07a45\nrepeat i from 0 to 1:\n  repeat j from 0 to 1:\n    box at ((i*2-1)*(w/2-0.1), h/2, (j*2-1)*(d/2-0.1)) size (0.12, h, 0.12) color #8a5a2e\n  end\nend"},
 {k:"lamp",t:"مصباح",c:"# name: مصباح\nparam h = 1.6 0.8..3\ncylinder at (0, 0.04, 0) radius 0.3 height 0.08 color #3a3f4a\ncylinder at (0, h/2, 0) radius 0.04 height h color #3a3f4a\ncylinder at (0, h+0.1, 0) radius 0.35 height 0.4 color #f3d28a\nsphere at (0, h+0.1, 0) radius 0.15 color #fff3c4"},
 {k:"rock",t:"صخرة",c:"# name: صخرة\nparam n = 4 2..8\nrepeat i from 0 to n-1:\n  let s = abs(sin(i*5.1))*0.5 + 0.5\n  box at (sin(i*12.9)*0.4, 0.28*s, cos(i*7.3)*0.4) size (s*1.0, s*0.6, s*0.85) rotate (i*17, i*40, i*23) color #8a8f98\nend"},
 {k:"character",t:"شخصية",c:"# name: شخصية\nparam swing = 20 0..90\nbox at (0, 0.95, 0) size (0.7, 0.9, 0.4) color #4f8fdd\nsphere at (0, 1.75, 0) radius 0.3 color #f1c9a0\ngroup at (-0.5, 1.35, 0) rotate (swing, 0, 0):\n  box at (0, -0.35, 0) size (0.2, 0.8, 0.2) color #f1c9a0\nend\ngroup at (0.5, 1.35, 0) rotate (-swing, 0, 0):\n  box at (0, -0.35, 0) size (0.2, 0.8, 0.2) color #f1c9a0\nend\ngroup at (-0.2, 0.5, 0) rotate (-swing, 0, 0):\n  box at (0, -0.25, 0) size (0.25, 0.5, 0.25) color #2c3a5a\nend\ngroup at (0.2, 0.5, 0) rotate (swing, 0, 0):\n  box at (0, -0.25, 0) size (0.25, 0.5, 0.25) color #2c3a5a\nend"},
 {k:"sword",t:"سيف",c:"# name: سيف\nparam length = 1.6 0.8..2.5\nbox at (0, 0.4+length/2, 0) size (0.12, length, 0.03) color #cfd6df\nbox at (0, 0.4+length, 0) size (0.085, 0.085, 0.03) rotate (0, 0, 45) color #cfd6df\nbox at (0, 0.4, 0) size (0.5, 0.08, 0.1) color #c9a227\ncylinder at (0, 0.15, 0) radius 0.05 height 0.5 color #5a3a22\nsphere at (0, -0.12, 0) radius 0.08 color #c9a227"},
 {k:"cup",t:"كوب",c:"# name: كوب\nparam h = 0.8 0.4..1.4\ncylinder at (0, h/2, 0) radius 0.4 height h color #f2f2f2\ncylinder at (0, h+0.01, 0) radius 0.34 height 0.02 color #4a2f1f\nrepeat i from 0 to 4:\n  let a = -80 + i*40\n  box at (0.42+0.2*cos(a*pi/180), h/2+0.22*sin(a*pi/180), 0) size (0.07, 0.12, 0.07) rotate (0, 0, a) color #f2f2f2\nend"}];
(function(){var grid=$('libGrid');
 GEN_LIB.forEach(function(m){var b=document.createElement('button');b.className='b g';b.id='lib-'+m.k;
  b.setAttribute('aria-label','أدرج '+m.t);b.style.cssText='margin:0;padding:10px 4px;font-size:13px';b.textContent=m.t;
  b.addEventListener('click',function(){libInsert(m.k);});grid.appendChild(b);});})();
function libInsert(k){var m=null;GEN_LIB.forEach(function(x){if(x.k===k)m=x;});if(!m)return null;
 var ox=0;try{if(S.nodes.length){var bb=sceneBounds();ox=Math.round((bb.c[0]+bb.r+1.6)*10)/10;}}catch(e){}
 GEN_NEXT_X=ox;S.sel=null;S.selSet=[];$('genCode').value=m.c;genRun();GEN_NEXT_X=null;
 var nd=selNode();if(nd&&nd.gen){try{frameSel(false);}catch(e){}}
 return nd;}
/* ---- scene templates: a beginner starts from a finished scene built from the model library ---- */
function tplPrim(type,pos,sc,color,name,rough,metal){var n={id:'n'+(nextId++),type:type,name:name||NAMES[type],pos:pos,rot:[0,0,0],scale:sc,visible:true,
 mat:{color:color,metal:metal==null?0.05:metal,rough:rough==null?0.7:rough}};S.nodes.push(n);return n;}
function tplGen(k,pos,ry,sc,pv){var m=null;GEN_LIB.forEach(function(x){if(x.k===k)m=x;});if(!m)return null;
 var nd={id:'n'+(nextId++),type:'gen',name:m.t,pos:pos,rot:[0,(ry||0)*Math.PI/180,0],scale:[sc||1,sc||1,sc||1],visible:true,
  mat:{color:'#4f8fdd',metal:0.1,rough:0.55},gen:{code:m.c,params:{}}};
 runScript(m.c,{}).params.forEach(function(p){nd.gen.params[p.n]=(pv&&pv[p.n]!=null)?pv[p.n]:p.v;});
 S.nodes.push(nd);genRebuild(nd);if(nd.genMesh)uploadEdit(nd);return nd;}
var TEMPLATES=[
 {k:'room',t:'غرفة',d:'أرضية وحائط وطاولة وكراسي ومصباح وكوب',build:function(){
  S.bg='#0e1522';
  tplPrim('plane',[0,0.01,0],[9,1,9],'#8a6a4a','أرضية',0.8);
  tplPrim('box',[0,1.5,-4.5],[9,3,0.2],'#d9d2c4','حائط',0.9);
  tplPrim('box',[-4.5,1.5,0],[0.2,3,9],'#cfc7b8','حائط جانبي',0.9);
  tplGen('table',[0,0,0],0,1);tplGen('chair',[-0.5,0,1.1],180,1);tplGen('chair',[0.6,0,1.1],170,1);
  tplGen('lamp',[-3.4,0,-3.4],0,1);tplGen('cup',[0.3,0.95,0],0,0.35);
  S.lights=[{id:'L1',type:'dir',dir:[-0.5,-1,-0.6],col:'#fff1dc',i:0.8},{id:'L2',type:'point',pos:[-3.4,2.1,-3.4],col:'#ffd28a',i:1.1}];
  S.shadow=true;S.cam.th=0.55;S.cam.ph=1.05;}},
 {k:'garden',t:'حديقة',d:'عشب وبيت وأشجار وصخور وسيارة',build:function(){
  S.bg='#10213a';
  tplPrim('plane',[0,0.01,0],[16,1,16],'#3f8a4a','عشب',0.95);
  tplGen('house',[-2,0,-2],0,1.3);
  [[2.5,-3],[4.5,-1.5],[-5,1],[3,2.5]].forEach(function(p,i){tplGen('tree',[p[0],0,p[1]],i*40,0.9+i*0.1);});
  tplGen('rock',[-3.2,0,2.2],0,0.8);tplGen('rock',[5,0,3.5],40,0.6);
  tplGen('car',[0.5,0,3.2],90,1);
  S.lights=[{id:'L1',type:'dir',dir:[-0.45,-1,-0.35],col:'#fff6e0',i:1.05}];
  S.shadow=true;S.cam.th=0.7;S.cam.ph=1.0;}},
 {k:'product',t:'عرض منتج',d:'قاعدة داكنة وكوب وكشّاف وظل ناعم',build:function(){
  S.bg='#05070c';
  tplPrim('plane',[0,0.01,0],[10,1,10],'#1b2333','أرضية',0.35,0.3);
  tplPrim('cylinder',[0,0.2,0],[2.6,0.4,2.6],'#2a3550','قاعدة',0.3,0.4);
  tplGen('cup',[0,0.4,0],0,1.2);
  tplGen('sword',[2.3,0,-0.6],20,0.7);
  S.lights=[{id:'L1',type:'dir',dir:[-0.3,-1,-0.2],col:'#9fb4ff',i:0.25},
   {id:'L2',type:'spot',pos:[1.8,4.2,2.6],dir:[-0.35,-0.8,-0.5],ang:32,pen:0.45,col:'#fff2d9',i:2.2}];
  S.shadow=true;S.shadowSoft=1.6;S.cam.th=0.5;S.cam.ph=1.15;}}];
function tplApply(k){var T=null;TEMPLATES.forEach(function(x){if(x.k===k)T=x;});if(!T)return false;
 var backup=JSON.stringify(serialize());
 try{animStop();PLAY.t=0;S.nodes=[];S.sel=null;S.selSet=[];S.camTrack=[];S.camViews=[];S.lights=[];S.shadow=false;S.shadowSoft=1;S.groundOn=false;S.editing=null;nextId=1;
  T.build();
  if(sceneTris()>TRI_MAX)throw new Error('tris');
  S.sel=S.nodes[0].id;S.selSet=[S.sel];
  rebuildEditBuffers();var tg=frameTarget(true);tg.d=clamp(tg.d*0.6,3,30);camGoTo(tg);dirty=true;commit();refreshTree();refreshPanels();refreshLights();refreshAnimUI();refreshCamUI();
  toast('تم تحميل قالب «'+T.t+'» — تقدر تتراجع بزر ↶');return true;
 }catch(e){applyProject(JSON.parse(backup),{cam:false});toast('تعذّر تحميل القالب');return false;}}
(function(){var g=$('tplGrid');TEMPLATES.forEach(function(T){var b=document.createElement('button');b.className='b g';b.id='tpl-'+T.k;
 b.setAttribute('aria-label','قالب '+T.t);b.style.cssText='margin:0;padding:10px 6px;font-size:13px';b.innerHTML='<b></b><br><span style="font-size:11px;color:#8fa0b8"></span>';
 b.firstChild.textContent=T.t;b.lastChild.textContent=T.d;b.addEventListener('click',function(){tplApply(T.k);});g.appendChild(b);});})();
/* ---- align / distribute / drop to floor (true world bounds, one undo step) ---- */
function nodeAABB(nd){var mn=[1e9,1e9,1e9],mx=[-1e9,-1e9,-1e9],any=false;
 function add(n){var p,cnt;
  if(n.edit){p=n.edit.p;}else if(n.genMesh){p=n.genMesh.pos;}else if(GEO[n.type]){p=GEO[n.type].pos;}else return;
  if(!p||!p.length)return;
  var m=worldMat(n),st=Math.max(1,Math.floor(p.length/3/6000))*3;
  for(var i=0;i<p.length;i+=st){var w=m4point(m,[p[i],p[i+1],p[i+2]]);
   for(var c=0;c<3;c++){if(w[c]<mn[c])mn[c]=w[c];if(w[c]>mx[c])mx[c]=w[c];}any=true;}}
 add(nd);
 S.nodes.forEach(function(n){var p=n.parent?nodeById(n.parent):null,g=0;
  while(p&&g++<64){if(p.id===nd.id){add(n);break;}p=p.parent?nodeById(p.parent):null;}});
 return any?{mn:mn,mx:mx}:null;}
function fmtU(v){return (Math.round(v*100)/100).toString();}
function measureInfo(){var L=selList();if(!L.length)return null;
 var bs=L.map(nodeAABB).filter(Boolean);if(!bs.length)return {empty:true};
 var b0=bs[0],r={size:[b0.mx[0]-b0.mn[0],b0.mx[1]-b0.mn[1],b0.mx[2]-b0.mn[2]],n:L.length};
 if(bs.length>=2){var b1=bs[1],c0=[0,1,2].map(function(c){return (b0.mn[c]+b0.mx[c])/2;}),c1=[0,1,2].map(function(c){return (b1.mn[c]+b1.mx[c])/2;});
  r.dist=Math.hypot(c0[0]-c1[0],c0[1]-c1[1],c0[2]-c1[2]);
  var g=0;for(var c=0;c<3;c++){var gc=Math.max(b0.mn[c]-b1.mx[c],b1.mn[c]-b0.mx[c],0);g+=gc*gc;}r.gap=Math.sqrt(g);}
 return r;}
function syncMulti(){['alMulti','msMulti'].forEach(function(id){var b=$(id);if(!b)return;b.textContent='تحديد متعدد: '+(S.multi?'يعمل':'متوقف');b.classList.toggle('on',!!S.multi);b.setAttribute('aria-pressed',S.multi?'true':'false');});}
function refreshMeasure(){syncMulti();var el=$('measureOut');if(!el)return;var m=measureInfo();
 if(!m){el.textContent='حدّد جسمًا لترى حجمه.';return;}
 if(m.empty){el.textContent='لا يوجد شكل لقياسه.';return;}
 var t='الحجم (عرض × ارتفاع × عمق): '+fmtU(m.size[0])+' × '+fmtU(m.size[1])+' × '+fmtU(m.size[2])+' وحدة';
 if(m.dist!=null)t+='\nالمسافة بين مركزي أول جسمين: '+fmtU(m.dist)+' وحدة\nالفراغ بين حافتيهما: '+fmtU(m.gap)+' وحدة';
 else if(m.n===1)t+='\nلقياس المسافة بين جسمين فعّل «تحديد متعدد» وحدّد جسمين.';
 el.style.whiteSpace='pre-line';el.textContent=t;}
function alignTargets(){return selList().filter(function(n){return !n.parent&&!n.lock;});}
function alShift(n,d){n.pos=[n.pos[0]+d[0],n.pos[1]+d[1],n.pos[2]+d[2]];}
function alDone(msg){dirty=true;commit();refreshPanels();if(msg)toast(msg);}
function alFloor(){var L=alignTargets();if(!L.length){toast('حدّد جسمًا أولًا');return false;}
 var c=0;L.forEach(function(n){var b=nodeAABB(n);if(!b)return;alShift(n,[0,-b.mn[1],0]);c++;});
 if(!c){toast('لا يوجد شكل لوضعه على الأرض');return false;}alDone('وُضع على الأرض');return true;}
function alCenter(){var L=alignTargets();if(!L.length){toast('حدّد جسمًا أولًا');return false;}
 var mn=[1e9,0,1e9],mx=[-1e9,0,-1e9],any=false;
 L.forEach(function(n){var b=nodeAABB(n);if(!b)return;any=true;[0,2].forEach(function(c){mn[c]=Math.min(mn[c],b.mn[c]);mx[c]=Math.max(mx[c],b.mx[c]);});});
 if(!any)return false;var dx=-(mn[0]+mx[0])/2,dz=-(mn[2]+mx[2])/2;
 L.forEach(function(n){alShift(n,[dx,0,dz]);});alDone('وُسّط حول مركز المشهد');return true;}
function alAlign(axis,mode){var L=alignTargets();if(L.length<2){toast('حدّد جسمين أو أكثر (تحديد متعدد)');return false;}
 var bs=L.map(function(n){return nodeAABB(n);});if(bs.some(function(b){return !b;}))return false;
 var v=bs.map(function(b){return mode==='min'?b.mn[axis]:(mode==='max'?b.mx[axis]:(b.mn[axis]+b.mx[axis])/2);});
 var t=mode==='min'?Math.min.apply(null,v):(mode==='max'?Math.max.apply(null,v):(Math.min.apply(null,v)+Math.max.apply(null,v))/2);
 L.forEach(function(n,i){var d=[0,0,0];d[axis]=t-v[i];alShift(n,d);});alDone('تمت المحاذاة');return true;}
function alDistribute(axis){var L=alignTargets();if(L.length<3){toast('التوزيع يحتاج ٣ أجسام أو أكثر');return false;}
 var it=L.map(function(n){var b=nodeAABB(n);return {n:n,b:b,c:b?(b.mn[axis]+b.mx[axis])/2:0};});
 if(it.some(function(x){return !x.b;}))return false;
 it.sort(function(a,b){return a.c-b.c;});var a0=it[0].c,a1=it[it.length-1].c;
 it.forEach(function(x,i){var d=[0,0,0];d[axis]=a0+(a1-a0)*i/(it.length-1)-x.c;alShift(x.n,d);});
 alDone('وُزّعت الأجسام بالتساوي');return true;}
$('alFloor').addEventListener('click',alFloor);$('alCenter').addEventListener('click',alCenter);
$('alGo').addEventListener('click',function(){alAlign(+$('alAxis').value,$('alMode').value);});
$('alDist').addEventListener('click',function(){alDistribute(+$('alAxis').value);});
var genDebounce=null;
var GEN_NEXT_X=null;
function genRun(){var code=$('genCode').value,err=$('genErr');err.textContent='';
 try{
  var nd=selNode();
  if(!nd||!nd.gen){nd={id:'n'+(nextId++),type:'gen',name:'نموذج مُولّد',
   pos:[GEN_NEXT_X||0,0,0],rot:[0,0,0],scale:[1,1,1],visible:true,
   mat:{color:'#4f8fdd',metal:0.1,rough:0.55},gen:{code:code,params:{}}};
   S.nodes.push(nd);S.sel=nd.id;S.selSet=[nd.id];}
  nd.gen.code=code;
  var keepParams=nd.gen.params||{};
  var probe=runScript(code,{}),vals={};
  probe.params.forEach(function(p){vals[p.n]=(keepParams[p.n]!==undefined)?keepParams[p.n]:p.v;});
  nd.gen.params=vals;
  var r=genRebuild(nd);
  if(nd.genMesh)uploadEdit(nd);
  buildGenParamsUI(r.params,nd);
  dirty=true;commit();refreshTree();refreshPanels();
  toast('تم توليد: '+r.name+' ('+r.shapes.length+' شكل'+(r.groups&&r.groups.length?'، '+r.groups.length+' مجموعة':'')+')');
 }catch(e){err.textContent='خطأ: '+e.message;}}
function buildGenParamsUI(params,nd){var box=$('genParams');box.innerHTML='';
 params.forEach(function(pr){var d=document.createElement('div');
  var lb=document.createElement('label');lb.dir='ltr';lb.style.textAlign='left';
  lb.textContent=pr.n+' = '+pr.v;
  var rg=document.createElement('input');rg.type='range';
  rg.min=pr.mn;rg.max=pr.mx;rg.step=(Math.abs(pr.mx-pr.mn)<=10&&(pr.mn%1||pr.mx%1||pr.dv%1))?0.01:1;
  rg.value=pr.v;
  rg.addEventListener('input',function(){lb.textContent=pr.n+' = '+this.value;
   nd.gen.params[pr.n]=parseFloat(this.value);
   clearTimeout(genDebounce);genDebounce=setTimeout(genRun,320);});
  d.appendChild(lb);d.appendChild(rg);box.appendChild(d);});}
$('btnGenRun').addEventListener('click',genRun);
function refreshTree(){var t=$('tree');t.innerHTML='';
 function addRow(nd,depth){var d=document.createElement('div');
  d.className='lay'+((S.multi?S.selSet.indexOf(nd.id)>=0:nd.id===S.sel)?' on':'');
  if(depth)d.style.paddingInlineStart=(10+depth*16)+'px';
  var nm=document.createElement('span');nm.className='nm';nm.textContent=nd.name;
  nm.title='اضغط مرتين لإعادة التسمية';
  nm.addEventListener('dblclick',function(ev){ev.stopPropagation();
   if(nd.lock){toast('الجسم مقفول — افتحه أولًا لإعادة التسمية');return;}
   var inp=document.createElement('input');inp.type='text';inp.value=nd.name;inp.className='ren';
   inp.style.cssText='flex:1;min-width:60px;padding:4px 6px;font-size:13px;border-radius:6px;border:1px solid #14b8a6;background:#0b1220;color:#eef3fb;font-family:inherit';
   nm.replaceWith(inp);inp.focus();inp.select();
   var doneR=false;
   function finR(okR){if(doneR)return;doneR=true;
    if(okR){var vR=inp.value.trim();if(vR&&vR!==nd.name){nd.name=vR;dirty=true;commit();}}
    refreshTree();refreshPanels();}
   inp.addEventListener('keydown',function(e2){e2.stopPropagation();
    if(e2.key==='Enter')finR(true);else if(e2.key==='Escape')finR(false);});
   inp.addEventListener('blur',function(){finR(true);});
   inp.addEventListener('click',function(e2){e2.stopPropagation();});});
  var lk=document.createElement('button');lk.className='lk';lk.innerHTML=nd.lock?SVG_LOCK:SVG_UNLOCK;
  if(!nd.lock)lk.className='lk off';
  lk.title=nd.lock?'فتح الجسم':'قفل الجسم (لا يُحدَّد من المشهد)';
  lk.addEventListener('click',function(ev){ev.stopPropagation();nd.lock=!nd.lock;
   dirty=true;commit();refreshTree();refreshPanels();
   toast(nd.lock?'قُفل: '+nd.name:'فُتح: '+nd.name);});
  var eye=document.createElement('button');eye.innerHTML=nd.visible?SVG_EYE:SVG_EYE_OFF;
  if(!nd.visible)eye.className='off';
  eye.title=nd.visible?'إخفاء':'إظهار';
  eye.addEventListener('click',function(ev){ev.stopPropagation();nd.visible=!nd.visible;dirty=true;commit();refreshTree();});
  d.appendChild(nm);d.appendChild(lk);d.appendChild(eye);
  if(nd.lock)d.style.opacity=0.55;
  d.addEventListener('click',function(){setSel(nd.id,true);});
  t.appendChild(d);
  S.nodes.forEach(function(c){if(c.parent===nd.id)addRow(c,depth+1);});}
 S.nodes.forEach(function(nd){if(!nd.parent||!nodeById(nd.parent))addRow(nd,0);});
 $('hudTri').textContent='المثلثات: '+sceneTris();}
var numIds=[['prName','name','s'],['prPX','pos',0],['prPY','pos',1],['prPZ','pos',2],
 ['prRX','rot',0],['prRY','rot',1],['prRZ','rot',2],['prSX','scale',0],['prSY','scale',1],['prSZ','scale',2]];
function refreshPanels(){var nd=selNode();var eh=$('emptyHint');if(eh)eh.className=(S.nodes.length||S.editing)?'':'on';try{refreshMeasure();}catch(e){}try{cv.dataset.lightMarks=String(lightMarks().length);}catch(e){}$('prNone').style.display=nd?'none':'block';
 if(nd&&nd.gen)document.getElementById('genCode').value=nd.gen.code;
 var card=$('p-props').querySelector('.card');card.style.opacity=nd?1:0.4;
 numIds.forEach(function(m){var el=$(m[0]);el.disabled=!nd;if(!nd)return;
  if(m[1]==='name')el.value=nd.name;
  else if(m[1]==='rot')el.value=Math.round(nd.rot[m[2]]*180/Math.PI*100)/100;
  else el.value=Math.round(nd[m[1]][m[2]]*1000)/1000;});
 var psel=$('prParent');psel.disabled=!nd;
 psel.innerHTML='<option value="">بلا أب</option>';
 if(nd){S.nodes.forEach(function(o){if(o.id===nd.id)return;
  var op=document.createElement('option');op.value=o.id;op.textContent=o.name;
  psel.appendChild(op);});
  psel.value=nd.parent||'';}
 if(nd){$('mtPat').value=nd.mat.pat||'';
  $('mtColor').value=nd.mat.color;$('mtMetal').value=Math.round(nd.mat.metal*100);
  $('mtRough').value=Math.round(nd.mat.rough*100);
  $('mtMetalV').textContent=Math.round(nd.mat.metal*100)+'٪';
  $('mtRoughV').textContent=Math.round(nd.mat.rough*100)+'٪';
  var em=Math.round((nd.mat.emis||0)*100),al=Math.round((nd.mat.alpha==null?1:nd.mat.alpha)*100);
  $('mtEmis').value=em;$('mtEmisV').textContent=em+'٪';$('mtAlpha').value=al;$('mtAlphaV').textContent=al+'٪';}}
numIds.forEach(function(m){var el=$(m[0]);
 el.addEventListener('change',function(){commit();});
 el.addEventListener('input',function(){var nd=selNode();if(!nd)return;
  if(m[1]==='name'){nd.name=el.value;refreshTree();}
  else{var v=parseFloat(el.value);if(isNaN(v))return;
   if(m[1]==='rot')nd.rot[m[2]]=v*Math.PI/180;else nd[m[1]][m[2]]=v;}
  dirty=true;saveAuto();});});
$('prParent').addEventListener('change',function(){var nd=selNode();if(!nd)return;
 setParent(nd,this.value||null);refreshPanels();});
$('mtColor').addEventListener('input',function(){var nd=selNode();if(!nd)return;nd.mat.color=this.value;dirty=true;});
$('mtColor').addEventListener('change',function(){commit();});
$('mtMetal').addEventListener('input',function(){var nd=selNode();if(!nd)return;nd.mat.metal=this.value/100;$('mtMetalV').textContent=this.value+'٪';dirty=true;});
$('mtMetal').addEventListener('change',function(){commit();});
$('mtRough').addEventListener('input',function(){var nd=selNode();if(!nd)return;nd.mat.rough=this.value/100;$('mtRoughV').textContent=this.value+'٪';dirty=true;});
$('mtRough').addEventListener('change',function(){commit();});
$('mtEmis').addEventListener('input',function(){var nd=selNode();if(!nd)return;nd.mat.emis=this.value/100;$('mtEmisV').textContent=this.value+'٪';dirty=true;});
$('mtEmis').addEventListener('change',function(){commit();});
$('mtAlpha').addEventListener('input',function(){var nd=selNode();if(!nd)return;nd.mat.alpha=this.value/100;$('mtAlphaV').textContent=this.value+'٪';dirty=true;});
$('mtAlpha').addEventListener('change',function(){commit();});
var MAT_PRESETS={shiny:['معدن مصقول',1,0.15],satin:['معدن مطفي',0.85,0.5],
 plastic:['بلاستيك',0.05,0.55],rubber:['مطاط',0,0.9],ceramic:['سيراميك',0.02,0.28],
 glass:['زجاج',0,0.05,0,0.35],glow:['مضيء',0,0.5,0.85,1]};
function matPreset(k){var nd=selNode();if(!nd)return;var p=MAT_PRESETS[k];if(!p)return;
 nd.mat.metal=p[1];nd.mat.rough=p[2];nd.mat.emis=p[3]||0;nd.mat.alpha=p[4]==null?1:p[4];dirty=true;commit();refreshPanels();
 toast('قالب خامة: '+p[0]);}
Array.prototype.forEach.call(document.querySelectorAll('#mtPresets [data-mp]'),function(b){
 b.addEventListener('click',function(){matPreset(this.getAttribute('data-mp'));});});
$('mtPat').addEventListener('change',function(){var nd=selNode();if(!nd)return;
 nd.mat.pat=this.value;
 var PC={brick:'#c0603f',wood:'#c89058',tiles:'#9ec9e6'};if(PC[this.value]&&nd.mat.color==='#4f8fdd'){nd.mat.color=PC[this.value];$('mtColor').value=nd.mat.color;}
 dirty=true;commit();saveAuto();
 if(this.value&&nd.edit)toast('النمط يظهر على الأجسام العادية — جسمك في وضع تحرير الشبكة');});
/* ================= edit mode (faces / verts) ================= */
function nodeById(id){for(var i=0;i<S.nodes.length;i++)if(S.nodes[i].id===id)return S.nodes[i];return null;}
function m4dir(m,v){return [m[0]*v[0]+m[4]*v[1]+m[8]*v[2],
 m[1]*v[0]+m[5]*v[1]+m[9]*v[2], m[2]*v[0]+m[6]*v[1]+m[10]*v[2]];}
function m4axisAngle(ax,ang){var c=Math.cos(ang),sn=Math.sin(ang),t=1-c,x=ax[0],y=ax[1],z=ax[2];
 return new Float32Array([t*x*x+c,t*x*y+sn*z,t*x*z-sn*y,0,
  t*x*y-sn*z,t*y*y+c,t*y*z+sn*x,0,
  t*x*z+sn*y,t*y*z-sn*x,t*z*z+c,0,
  0,0,0,1]);}
function eulerFromRM(m){ /* inverse of m4compose's euler XYZ, scale-stripped input */
 var sy=Math.max(-1,Math.min(1,m[8])),y=Math.asin(sy),cy=Math.cos(y),x,z;
 if(Math.abs(cy)>1e-6){x=Math.atan2(-m[9],m[10]);z=Math.atan2(-m[4],m[0]);}
 else{x=Math.atan2(m[6],m[5]);z=0;}
 return [x,y,z];}
/* ================= hierarchy (parent-child rig) ================= */
function worldMat(nd){var m=m4compose(nd.pos||[0,0,0],nd.rot||[0,0,0],nd.scale||[1,1,1]),g=0,
 p=nd.parent?nodeById(nd.parent):null;
 while(p&&g++<64){m=m4mul(m4compose(p.pos,p.rot,p.scale),m);
  p=p.parent?nodeById(p.parent):null;}
 return m;}
function worldRM(nd){var m=worldMat(nd);
 for(var c=0;c<3;c++){var l=Math.hypot(m[c*4],m[c*4+1],m[c*4+2])||1;
  m[c*4]/=l;m[c*4+1]/=l;m[c*4+2]/=l;}
 return m;}
function worldPosOf(nd){var m=worldMat(nd);return [m[12],m[13],m[14]];}
function setParent(nd,pid){if(pid){var p=nodeById(pid),g=0;
 while(p&&g++<64){if(p.id===nd.id){toast('لا يمكن جعل الجسم أبًا لنفسه أو لأحفاده');return false;}
  p=p.parent?nodeById(p.parent):null;}}
 nd.parent=pid||null;dirty=true;commit();refreshTree();return true;}
function editEnter(nd){if(!nd)return;
 if(!nodeTris(nd)){toast('هذا الجسم بلا شبكة لتحريرها');return;}
 if(!nd.edit){var p=soupify(nodeGeo(nd));
  nd.edit={p:p,tris:p.length/9};refreshEdit(nd.edit);uploadEdit(nd);commit();}
 S.editing={nodeId:nd.id,mode:'face',faces:[],vert:null};
 refreshEditUI();dirty=true;}
function editExit(){S.editing=null;refreshEditUI();dirty=true;}
function refreshEditUI(){var ed=S.editing;
 $('btnEditToggle').textContent=ed?'خروج من التحرير':'تحرير الشبكة';
 $('edModes').style.display=ed?'flex':'none';
 $('edOps').style.display=ed&&ed.mode==='face'?'block':'none';
 document.querySelectorAll('#edModes button').forEach(function(b){
  b.classList.toggle('on',ed&&b.dataset.em===ed.mode);});
 if(ed)refreshTree();}
function rayTri(ro,rd,A,B,C){var e1=v3sub(B,A),e2=v3sub(C,A),pv=v3cross(rd,e2),det=v3dot(e1,pv);
 if(Math.abs(det)<1e-9)return -1;var inv=1/det,tv=v3sub(ro,A),u=v3dot(tv,pv)*inv;
 if(u<-1e-6||u>1+1e-6)return -1;var qv=v3cross(tv,e1),vv=v3dot(rd,qv)*inv;
 if(vv<-1e-6||u+vv>1+1e-6)return -1;var t=v3dot(e2,qv)*inv;return t>0?t:-1;}
function pickFace(x,y){var ed=S.editing,nd=ed&&nodeById(ed.nodeId);if(!nd||!nd.edit)return -1;
 var w=cv.clientWidth,h=cv.clientHeight,v=viewProj(w,h),ray=screenRay(x,y,w,h,v);
 var m=worldMat(nd),p=nd.edit.p,best=-1,bd=1e9;
 for(var t=0;t<nd.edit.tris;t++){var i=t*9;
  var A=m4point(m,[p[i],p[i+1],p[i+2]]),B=m4point(m,[p[i+3],p[i+4],p[i+5]]),C=m4point(m,[p[i+6],p[i+7],p[i+8]]);
  var tt=rayTri(ray.o,ray.d,A,B,C);if(tt>0&&tt<bd){bd=tt;best=t;}}
 return best;}
function pickVert(x,y){var ed=S.editing,nd=ed&&nodeById(ed.nodeId);if(!nd||!nd.edit)return -1;
 var w=cv.clientWidth,h=cv.clientHeight,v=viewProj(w,h);
 var m=worldMat(nd),p=nd.edit.p,best=-1,bd=22;
 nd.edit.groups.forEach(function(g,gi){var c=g[0]*3;
  var sp=toScreen(m4point(m,[p[c],p[c+1],p[c+2]]),w,h,v);
  if(sp[2]<-1||sp[2]>1)return;
  var d=Math.hypot(sp[0]-x,sp[1]-y);if(d<bd){bd=d;best=gi;}});
 return best;}
/* ================= parametric code models (own sandboxed interpreter, no eval) ================= */
function lex(code){var toks=[],i=0;
 while(i<code.length){var c=code[i];
  if(c==='#'&&(i===0||code[i-1]==='\n')){var h=code.slice(i).match(/^# *(?:name|اسم) *: *(.*)/);
   if(h)toks.push({t:'name',v:h[1].trim()});
   while(i<code.length&&code[i]!=='\n')i++;continue;}
  if(c==='\n'){toks.push({t:'\n'});i++;continue;}
  if(/\s/.test(c)){i++;continue;}
  if(c==='.'&&code[i+1]==='.'){toks.push({t:'..'});i+=2;continue;}
  if(/[0-9.]/.test(c)){var m=code.slice(i).match(/^[0-9]*\.?[0-9]+/);
   toks.push({t:'num',v:parseFloat(m[0])});i+=m[0].length;continue;}
  if(c==='#'){var hx=code.slice(i).match(/^#[0-9a-fA-F]{3,8}/);
   if(hx){toks.push({t:'color',v:hx[0]});i+=hx[0].length;continue;}
   while(i<code.length&&code[i]!=='\n')i++;continue;}
  if(/[A-Za-z_]/.test(c)){var w=code.slice(i).match(/^[A-Za-z_][A-Za-z0-9_]*/);
   toks.push({t:'id',v:w[0]});i+=w[0].length;continue;}
  if('+-*/%^(),:='.indexOf(c)>=0){toks.push({t:c});i++;continue;}
  throw new Error('رمز غير مفهوم: '+c);}
 toks.push({t:'\n'});return toks;}
var PFUNCS={sin:Math.sin,cos:Math.cos,tan:Math.tan,sqrt:Math.sqrt,abs:Math.abs,
 floor:Math.floor,ceil:Math.ceil,min:Math.min,max:Math.max,pow:Math.pow,round:Math.round};
var PCONST={pi:Math.PI,e:Math.E};
function ExprParser(tk){this.tk=tk;this.i=0;}
ExprParser.prototype.peek=function(){return this.tk[this.i];};
ExprParser.prototype.eat=function(t){var x=this.tk[this.i];
 if(t&&(!x||x.t!==t))throw new Error('متوقع '+t);
 this.i++;return x;};
ExprParser.prototype.parseExpr=function(){return this.parseAdd();};
ExprParser.prototype.parseAdd=function(){var l=this.parseMul();
 while(this.peek()&&(this.peek().t==='+'||this.peek().t==='-')){
  var op=this.eat().t,r=this.parseMul();l={k:'bin',op:op,l:l,r:r};}
 return l;};
ExprParser.prototype.parseMul=function(){var l=this.parsePow();
 while(this.peek()&&(this.peek().t==='*'||this.peek().t==='/'||this.peek().t==='%')){
  var op=this.eat().t,r=this.parsePow();l={k:'bin',op:op,l:l,r:r};}
 return l;};
ExprParser.prototype.parsePow=function(){var b=this.parseUnary();
 if(this.peek()&&this.peek().t==='^'){this.eat('^');
  return {k:'bin',op:'^',l:b,r:this.parsePow()};}
 return b;};
ExprParser.prototype.parseUnary=function(){
 if(this.peek()&&this.peek().t==='-'){this.eat('-');
  return {k:'neg',e:this.parseUnary()};}
 return this.parsePrim();};
ExprParser.prototype.parsePrim=function(){var x=this.peek();
 if(!x)throw new Error('تعبير ناقص');
 if(x.t==='num'){this.eat();return {k:'num',v:x.v};}
 if(x.t==='color'){this.eat();return {k:'color',v:x.v};}
 if(x.t==='('){this.eat('(');var e=this.parseExpr();this.eat(')');return e;}
 if(x.t==='id'){this.eat();
  if(this.peek()&&this.peek().t==='('){this.eat('(');
   var args=[this.parseExpr()];
   while(this.peek()&&this.peek().t===','){this.eat(',');args.push(this.parseExpr());}
   this.eat(')');return {k:'call',n:x.v,args:args};}
  return {k:'var',n:x.v};}
 throw new Error('عنصر غير متوقع في التعبير');};
function evalExpr(node,env,ctr){if(++ctr.n>ctr.max)throw new Error('تجاوز حد العمليات المسموح');
 switch(node.k){
  case 'num':return node.v;
  case 'color':return node.v;
  case 'var':if(env.vars[node.n]!==undefined)return env.vars[node.n];
   if(PCONST[node.n]!==undefined)return PCONST[node.n];
   throw new Error('متغير غير معروف: '+node.n);
  case 'neg':return -evalExpr(node.e,env,ctr);
  case 'bin':var a=evalExpr(node.l,env,ctr),b=evalExpr(node.r,env,ctr);
   if(typeof a!=='number'||typeof b!=='number')throw new Error('عملية حسابية على غير رقم');
   return node.op==='+'?a+b:node.op==='-'?a-b:node.op==='*'?a*b:
    node.op==='/'?a/b:node.op==='%'?a%b:Math.pow(a,b);
  case 'call':var f=PFUNCS[node.n];if(!f)throw new Error('دالة غير معروفة: '+node.n);
   return f.apply(null,node.args.map(function(x){var v=evalExpr(x,env,ctr);
    if(typeof v!=='number')throw new Error('وسيط غير رقمي');return v;}));}
 throw new Error('عقدة غير معروفة');}
function parseVec(ps,env,ctr){ps.eat('(');
 var x=evalExpr(ps.parseExpr(),env,ctr);ps.eat(',');
 var y=evalExpr(ps.parseExpr(),env,ctr);ps.eat(',');
 var z=evalExpr(ps.parseExpr(),env,ctr);ps.eat(')');
 if(typeof x!=='number'||typeof y!=='number'||typeof z!=='number')throw new Error('إحداثيات غير رقمية');
 return [x,y,z];}
/* run a script -> {name, params:[{n,v,mn,mx}], shapes:[{type,pos,size,rot,color}], tris} */
function runScript(code,paramVals,limits){
 limits=limits||{};var maxShapes=limits.maxShapes||4000,ctr={n:0,max:limits.maxOps||200000};
 var lines=code.split('\n'),toks=[];
 var env={vars:{}},params=[],shapes=[],name='نموذج مُولّد',color=null;
 var groups=[],groupStack=[];
 function curGrp(){return groupStack.length?groupStack[groupStack.length-1]:null;}
 function execGroup(pp){
  pp.eat('id');
  var g={pos:[0,0,0],rot:[0,0,0],size:[1,1,1],parent:curGrp()===null?-1:curGrp()};
  while(pp.peek()&&pp.peek().t==='id'){var cl=pp.eat('id').v;
   if(cl==='at')g.pos=parseVec(pp,env,ctr);
   else if(cl==='size')g.size=parseVec(pp,env,ctr);
   else if(cl==='rotate'){var rv=parseVec(pp,env,ctr);
    g.rot=[rv[0]*Math.PI/180,rv[1]*Math.PI/180,rv[2]*Math.PI/180];}
   else throw new Error('خاصية غير معروفة في group: '+cl);}
  pp.eat(':');
  var bodyStart=pp.i,depth=1,endI=-1,scan=pp.i;
  while(scan<pp.tk.length){var st=pp.tk[scan];
   if(st&&st.t==='id'&&(st.v==='repeat'||st.v==='group'))depth++;
   if(st&&st.t==='id'&&st.v==='end'){depth--;if(depth===0){endI=scan;break;}}
   scan++;}
  if(endI<0)throw new Error('group بلا end');
  var gi=groups.length;groups.push(g);groupStack.push(gi);
  execStream(new ExprParser(pp.tk.slice(bodyStart,endI).concat([{t:'\n'}])));
  groupStack.pop();
  pp.i=endI+1;}
 /* full-token parse so expressions never touch eval */
 var tk=lex(code);var ps=new ExprParser(tk);
 function val(e){var v=evalExpr(e,env,ctr);return v;}
 while(ps.peek()&&ps.peek().t!=='\n'&&ps.peek().t!==undefined||ps.peek()&&ps.peek().t==='\n'){
  var x=ps.peek();
  if(!x||x.t==='\n'&&ps.i>=tk.length-1)break;
  if(x.t==='\n'){ps.eat();continue;}
  if(x.t==='name'){ps.eat();name=x.v;continue;}
  if(x.t!=='id')throw new Error('سطر غير مفهوم');
  var w=x.v;
  if(w==='param'){ps.eat('id');var pn=ps.eat('id').v;ps.eat('=');
   var dv=val(ps.parseExpr()),mn=0,mx=100;
   if(ps.peek()&&ps.peek().t==='num'){mn=ps.eat('num').v;
    if(ps.peek()&&ps.peek().t==='..'){ps.eat('..');mx=ps.eat('num').v;}}
   var pv=(paramVals&&paramVals[pn]!==undefined)?paramVals[pn]:dv;
   env.vars[pn]=pv;params.push({n:pn,v:pv,dv:dv,mn:mn,mx:mx});continue;}
  if(w==='let'){ps.eat('id');var vn=ps.eat('id').v;ps.eat('=');
   env.vars[vn]=val(ps.parseExpr());continue;}
  if(w==='repeat'){ps.eat('id');var lv=ps.eat('id').v;
   /* expect: from A to B : ... end */
   var kw=ps.eat('id');if(kw.v!=='from')throw new Error('repeat تحتاج from');
   var a0=val(ps.parseExpr());var kw2=ps.eat('id');if(kw2.v!=='to')throw new Error('repeat تحتاج to');
   var b0=val(ps.parseExpr());ps.eat(':');
   var bodyStart=ps.i,depth=1,endI=-1,scan=ps.i;
   while(scan<tk.length){var st=tk[scan];
    if(st&&st.t==='id'&&(st.v==='repeat'||st.v==='group'))depth++;
    if(st&&st.t==='id'&&st.v==='end'){depth--;if(depth===0){endI=scan;break;}}
    scan++;}
   if(endI<0)throw new Error('repeat بلا end');
   var from=Math.round(a0),to=Math.round(b0);
   if(Math.abs(to-from)>10000)throw new Error('حلقة أكبر من 10000 خطوة');
   for(var ii=from;ii<=to;ii++){env.vars[lv]=ii;
    var bp=new ExprParser(tk.slice(bodyStart,endI).concat([{t:'\n'}]));
    execStream(bp);}
   ps.i=endI+1;continue;}
  if(w==='group'){execGroup(ps);continue;}
  if(w==='end'){ps.eat('id');continue;}
  if(['box','sphere','cylinder','plane'].indexOf(w)>=0){
   if(shapes.length>=maxShapes)throw new Error('أشكال أكثر من '+maxShapes);
   ps.eat('id');
   var sh={type:w,pos:[0,0,0],size:[1,1,1],rot:[0,0,0],color:null,grp:curGrp()};
   while(ps.peek()&&ps.peek().t==='id'){var cl=ps.eat('id').v;
    if(cl==='at')sh.pos=parseVec(ps,env,ctr);
    else if(cl==='size')sh.size=parseVec(ps,env,ctr);
    else if(cl==='radius'){var rr=val(ps.parseExpr());sh.size=[rr*2,rr*2,rr*2];}
    else if(cl==='height'){var hh=val(ps.parseExpr());sh.size[1]=hh;}
    else if(cl==='rotate'){var rv=parseVec(ps,env,ctr);
     sh.rot=[rv[0]*Math.PI/180,rv[1]*Math.PI/180,rv[2]*Math.PI/180];}
    else if(cl==='color'){var cc=ps.eat('color').v;sh.color=cc;if(!color)color=cc;}
    else throw new Error('خاصية غير معروفة: '+cl);}
   shapes.push(sh);continue;}
  throw new Error('أمر غير معروف: '+w);}
 function execStream(pp){while(pp.peek()&&pp.i<pp.tk.length){
  /* nested stream executor for loop bodies */
  var saved=ps;ps=pp;
  try{var x2=pp.peek();
   if(x2.t==='\n'){pp.eat();ps=saved;continue;}
   if(x2.t==='id'&&x2.v==='let'){pp.eat('id');var vn2=pp.eat('id').v;pp.eat('=');
    env.vars[vn2]=val(pp.parseExpr());}
   else if(x2.t==='id'&&['box','sphere','cylinder','plane'].indexOf(x2.v)>=0){
    if(shapes.length>=maxShapes)throw new Error('أشكال أكثر من '+maxShapes);
    pp.eat('id');
    var sh2={type:x2.v,pos:[0,0,0],size:[1,1,1],rot:[0,0,0],color:null,grp:curGrp()};
    while(pp.peek()&&pp.peek().t==='id'){var cl2=pp.eat('id').v;
     if(cl2==='at')sh2.pos=parseVec(pp,env,ctr);
     else if(cl2==='size')sh2.size=parseVec(pp,env,ctr);
     else if(cl2==='radius'){var rr2=val(pp.parseExpr());sh2.size=[rr2*2,rr2*2,rr2*2];}
     else if(cl2==='height'){var hh2=val(pp.parseExpr());sh2.size[1]=hh2;}
     else if(cl2==='rotate'){var rv2=parseVec(pp,env,ctr);
      sh2.rot=[rv2[0]*Math.PI/180,rv2[1]*Math.PI/180,rv2[2]*Math.PI/180];}
     else if(cl2==='color'){var cc2=pp.eat('color').v;sh2.color=cc2;if(!color)color=cc2;}
     else throw new Error('خاصية غير معروفة: '+cl2);}
    shapes.push(sh2);}
   else if(x2.t==='id'&&x2.v==='group'){execGroup(pp);}
   else if(x2.t==='id'&&x2.v==='repeat'){pp.eat('id');
    var lv2=pp.eat('id').v,kw3=pp.eat('id');if(kw3.v!=='from')throw new Error('repeat تحتاج from');
    var a3=evalExpr(pp.parseExpr(),env,ctr),kw4=pp.eat('id');if(kw4.v!=='to')throw new Error('repeat تحتاج to');
    var b3=evalExpr(pp.parseExpr(),env,ctr);pp.eat(':');
    var bs2=pp.i,dp2=1,eI2=-1,sc2=pp.i;
    while(sc2<pp.tk.length){var st2=pp.tk[sc2];
     if(st2&&st2.t==='id'&&(st2.v==='repeat'||st2.v==='group'))dp2++;
     if(st2&&st2.t==='id'&&st2.v==='end'){dp2--;if(dp2===0){eI2=sc2;break;}}
     sc2++;}
    if(eI2<0)throw new Error('repeat بلا end');
    var f3=Math.round(a3),t3=Math.round(b3);
    if(Math.abs(t3-f3)>10000)throw new Error('حلقة أكبر من 10000 خطوة');
    for(var i3=f3;i3<=t3;i3++){env.vars[lv2]=i3;
     execStream(new ExprParser(pp.tk.slice(bs2,eI2).concat([{t:'\n'}])));}
    pp.i=eI2+1;}
   else throw new Error('سطر غير مفهوم داخل repeat');}
  finally{ps=saved;}}}
 return {name:name,params:params,shapes:shapes,color:color,groups:groups};}
/* shapes -> one combined mesh (per-primitive welding preserved) */
function genBuild(shapes){
 var groups={},order=[];
 shapes.forEach(function(sh){var k=sh.color||'__def';
  if(!groups[k]){groups[k]=[];order.push(k);}groups[k].push(sh);});
 function buildPart(list){
  var pos=[],nrm=[],idx=[],uv=[],off=0;
  list.forEach(function(sh){
   var g=GEO[sh.type],m=m4compose(sh.pos,sh.rot,sh.size);
   var rm=m4compose([0,0,0],sh.rot,[1,1,1]);
   for(var i=0;i<g.pos.length;i+=3){
    var wp=m4point(m,[g.pos[i],g.pos[i+1],g.pos[i+2]]);
    pos.push(Math.round(wp[0]*1e4)/1e4,Math.round(wp[1]*1e4)/1e4,Math.round(wp[2]*1e4)/1e4);
    var wn=m4point(rm,[g.nrm[i],g.nrm[i+1],g.nrm[i+2]]),nl=Math.hypot(wn[0],wn[1],wn[2])||1;
    nrm.push(wn[0]/nl,wn[1]/nl,wn[2]/nl);}
   for(var j2=0;j2<g.uv.length;j2++)uv.push(g.uv[j2]);
   for(var j=0;j<g.idx.length;j++)idx.push(g.idx[j]+off);
   off+=g.pos.length/3;});
  return {pos:new Float32Array(pos),nrm:new Float32Array(nrm),uv:new Float32Array(uv),
   idx:(off>65535?new Uint32Array(idx):new Uint16Array(idx)),
   tris:idx.length/3,big:off>65535};}
 var parts=order.map(function(k){var pt=buildPart(groups[k]);pt.color=k;return pt;});
 var all=buildPart(shapes),rad=0;
 for(var k2=0;k2<all.pos.length;k2+=3)
  rad=Math.max(rad,Math.hypot(all.pos[k2],all.pos[k2+1],all.pos[k2+2]));
 all.rad=rad;all.parts=parts;
 return all;}
function genRebuild(nd){var r=runScript(nd.gen.code,nd.gen.params);
 var own=r.shapes.filter(function(sh){return sh.grp===null||sh.grp===undefined;});
 if(own.length){var mesh=genBuild(own);
  if(mesh.tris>TRI_MAX)throw new Error('النموذج أكبر من حد المثلثات ('+TRI_MAX+')');
  nd.genMesh=mesh;}
 else nd.genMesh=null;
 nd.name=r.name;
 if(!nd.mat.userColor&&r.color)nd.mat.color=r.color;
 genSyncGroups(nd,r);
 return r;}
function genSyncGroups(nd,r){
 for(var i=S.nodes.length-1;i>=0;i--){var n=S.nodes[i];
  if(n.genChild&&n.genRoot===nd.id){delete G['edit:'+n.id];
   if(S.sel===n.id){S.sel=nd.id;S.selSet=[nd.id];}
   S.nodes.splice(i,1);}}
 var gNodeIds=[],tot=0;
 (r.groups||[]).forEach(function(g,gi){
  var gShapes=r.shapes.filter(function(sh){return sh.grp===gi;});
  var hasKids=(r.groups||[]).some(function(g2){return g2.parent===gi;});
  if(!gShapes.length&&!hasKids)return;
  var child={id:'n'+(nextId++),type:'gen',genChild:true,genRoot:nd.id,
   name:r.name+' — مجموعة '+(gi+1),
   pos:g.pos.slice(),rot:g.rot.slice(),scale:g.size.slice(),visible:true,
   mat:{color:(gShapes.length&&gShapes[0].color)||'#4f8fdd',metal:0.1,rough:0.55},
   parent:(g.parent>=0&&gNodeIds[g.parent])?gNodeIds[g.parent]:nd.id};
  if(gShapes.length){child.genMesh=genBuild(gShapes);tot+=child.genMesh.tris;}
  if(nd.genMesh&&nd.genMesh.tris+tot>TRI_MAX)throw new Error('النموذج أكبر من حد المثلثات ('+TRI_MAX+')');
  S.nodes.push(child);
  if(child.genMesh)uploadEdit(child);
  gNodeIds[gi]=child.id;});}
/* ================= animation (keyframes) ================= */
var PLAY={on:false,t:0,dur:4,ease:'smooth',loop:true,last:0};
S.camViews=[];S.camTrack=[];S.camFollow=true;refreshCamUI();
function animEval(track,t,ease){if(!track||!track.length)return null;
 if(t<=track[0].t)return track[0].v.slice();
 if(t>=track[track.length-1].t)return track[track.length-1].v.slice();
 for(var i=0;i<track.length-1;i++){var a=track[i],b=track[i+1];
  if(t>=a.t&&t<=b.t){var f=(t-a.t)/((b.t-a.t)||1);
   if(ease==='smooth')f=f*f*(3-2*f);
   else if(ease==='easein')f=f*f;
   else if(ease==='easeout')f=1-(1-f)*(1-f);
   return [a.v[0]+(b.v[0]-a.v[0])*f,a.v[1]+(b.v[1]-a.v[1])*f,a.v[2]+(b.v[2]-a.v[2])*f];}}
 return track[track.length-1].v.slice();}
function animAddKey(nd){if(!nd)return;
 if(!nd.anim)nd.anim={pos:[],rot:[],scale:[]};
 ['pos','rot','scale'].forEach(function(k){
  var tr=nd.anim[k],v=nd[k].slice(),ex=null;
  for(var i=0;i<tr.length;i++)if(Math.abs(tr[i].t-PLAY.t)<0.02)ex=i;
  if(ex!==null)tr[ex]={t:PLAY.t,v:v};else{tr.push({t:PLAY.t,v:v});
   tr.sort(function(a,b){return a.t-b.t;});}});
 commit();refreshAnimUI();toast('أُضيف مفتاح عند '+PLAY.t.toFixed(2)+'ث');}
/* ---- camera: saved views + fly-through track ---- */
function camEval(tr,t,ease){
 if(!tr||tr.length<2)return null;
 if(t<=tr[0].t)return tr[0].v.slice();
 if(t>=tr[tr.length-1].t)return tr[tr.length-1].v.slice();
 for(var i=0;i<tr.length-1;i++){var a=tr[i],b=tr[i+1];
  if(t>=a.t&&t<=b.t){var f=(t-a.t)/((b.t-a.t)||1);
   if(ease==='smooth')f=f*f*(3-2*f);else if(ease==='easein')f=f*f;else if(ease==='easeout')f=1-(1-f)*(1-f);
   return a.v.map(function(x,j){return x+(b.v[j]-x)*f;});}}
 return tr[tr.length-1].v.slice();}
function camApply(t){if(!S.camFollow||S.camTrack.length<2)return false;
 var v=camEval(S.camTrack,t,PLAY.ease);if(!v)return false;
 S.cam.th=v[0];S.cam.ph=clamp(v[1],0.05,3.09);S.cam.d=Math.max(0.3,v[2]);S.cam.t=[v[3],v[4],v[5]];
 dirty=true;return true;}
function camSnap(){return [S.cam.th,S.cam.ph,S.cam.d,S.cam.t[0],S.cam.t[1],S.cam.t[2]];}
function camSaveView(){var n=S.camViews.length+1;
 S.camViews.push({name:'زاوية '+n,t:S.cam.t.slice(),d:S.cam.d,th:S.cam.th,ph:S.cam.ph});
 commit();refreshCamUI();toast('حُفظت الزاوية');}
var CAMTW=null;
function angNear(a,ref){return a+Math.PI*2*Math.round((ref-a)/(Math.PI*2));}
function camGoTo(v){CAMTW={t0:performance.now(),dur:450,a:{t:S.cam.t.slice(),d:S.cam.d,th:S.cam.th,ph:S.cam.ph},
  b:{t:v.t.slice(),d:v.d,th:angNear(v.th,S.cam.th),ph:v.ph}};requestAnimationFrame(camTwStep);}
function frameTarget(all){var nd=selNode(),c,r;
 if(!all&&nd&&nodeTris(nd)){c=selCentroid()||worldPosOf(nd);
  var m=worldMat(nd),sc=Math.max(Math.hypot(m[0],m[1],m[2]),Math.hypot(m[4],m[5],m[6]),Math.hypot(m[8],m[9],m[10]));
  r=Math.max(0.3,nodeRad(nd)*sc);}
 else{var b=sceneBounds();c=b.c;r=Math.max(0.5,b.r);}
 return {t:c.slice(),d:clamp(r/Math.tan(S.cam.fov/2)*1.25,1.5,40),th:S.cam.th,ph:S.cam.ph};}
function frameSel(all){camGoTo(frameTarget(all));}
function camRecall(i,instant){var v=S.camViews[i];if(!v)return;
 if(instant){CAMTW=null;S.cam.t=v.t.slice();S.cam.d=v.d;S.cam.th=v.th;S.cam.ph=v.ph;dirty=true;return;}
 CAMTW={t0:performance.now(),dur:450,a:{t:S.cam.t.slice(),d:S.cam.d,th:S.cam.th,ph:S.cam.ph},
  b:{t:v.t.slice(),d:v.d,th:angNear(v.th,S.cam.th),ph:v.ph}};
 requestAnimationFrame(camTwStep);}
function camTwStep(now){var w=CAMTW;if(!w)return;
 var f=clamp((now-w.t0)/w.dur,0,1);f=f*f*(3-2*f);
 S.cam.th=w.a.th+(w.b.th-w.a.th)*f;S.cam.ph=w.a.ph+(w.b.ph-w.a.ph)*f;S.cam.d=w.a.d+(w.b.d-w.a.d)*f;
 S.cam.t=[0,1,2].map(function(k){return w.a.t[k]+(w.b.t[k]-w.a.t[k])*f;});
 dirty=true;if(now-w.t0<w.dur)requestAnimationFrame(camTwStep);else CAMTW=null;}
function camAddKey(){var tr=S.camTrack,ex=null,v=camSnap();
 for(var i=0;i<tr.length;i++)if(Math.abs(tr[i].t-PLAY.t)<0.02)ex=i;
 if(ex!==null)tr[ex]={t:PLAY.t,v:v};else{tr.push({t:PLAY.t,v:v});tr.sort(function(a,b){return a.t-b.t;});}
 for(var j=1;j<tr.length;j++)tr[j].v[0]=angNear(tr[j].v[0],tr[j-1].v[0]);
 commit();refreshCamUI();toast('مفتاح كاميرا عند '+PLAY.t.toFixed(2)+'ث');}
function refreshCamUI(){
 var vl=$('camViews'),kl=$('camKeys');if(!vl||!kl)return;
 vl.innerHTML='';kl.innerHTML='';
 var css='display:inline-flex;align-items:center;gap:6px;border:1px solid #263449;border-radius:999px;padding:6px 10px;font-size:12px;color:#c7d3e3;background:#0b1220;margin:3px';
 if(!S.camViews.length)vl.innerHTML='<div class="note">ما في زوايا محفوظة. حرّك الكاميرا واضغط «حفظ الزاوية».</div>';
 S.camViews.forEach(function(v,i){var c=document.createElement('span');c.style.cssText=css;
  var a=document.createElement('button');a.className='cvGo';a.textContent=v.name;a.style.cssText='background:none;border:0;color:inherit;font:inherit;padding:0;cursor:pointer';
  a.addEventListener('click',function(){camRecall(i,false);});
  var r=document.createElement('button');r.className='cvRen';r.textContent='✎';r.title='إعادة تسمية';r.style.cssText='background:none;border:0;color:#7e8da3;padding:0 2px;cursor:pointer';
  r.addEventListener('click',function(){var nn=prompt('اسم الزاوية',v.name);if(nn&&nn.trim()){v.name=nn.trim().slice(0,30);commit();refreshCamUI();}});
  var d=document.createElement('button');d.className='cvDel';d.textContent='✕';d.title='حذف';d.style.cssText=r.style.cssText;
  d.addEventListener('click',function(){S.camViews.splice(i,1);commit();refreshCamUI();});
  c.appendChild(a);c.appendChild(r);c.appendChild(d);vl.appendChild(c);});
 S.camTrack.forEach(function(k,i){var c=document.createElement('span');c.style.cssText=css;
  var a=document.createElement('button');a.textContent='مفتاح '+k.t.toFixed(2)+'ث';a.style.cssText='background:none;border:0;color:inherit;font:inherit;padding:0;cursor:pointer';
  a.addEventListener('click',function(){animSeek(k.t);});
  var d=document.createElement('button');d.textContent='✕';d.style.cssText='background:none;border:0;color:#7e8da3;padding:0 2px;cursor:pointer';
  d.addEventListener('click',function(){S.camTrack.splice(i,1);commit();refreshCamUI();});
  c.appendChild(a);c.appendChild(d);kl.appendChild(c);});
 $('camFollow').textContent=S.camFollow?'تتبع المسار ✓':'تتبع المسار ✕';
 $('camTrackInfo').textContent=S.camTrack.length<2?'أضف مفتاحين على الأقل لتتحرك الكاميرا عند التشغيل والتصدير.':'مسار الكاميرا: '+S.camTrack.length+' مفاتيح.';}
function animApply(t){S.nodes.forEach(function(nd){if(!nd.anim)return;
 ['pos','rot','scale'].forEach(function(k){var v=animEval(nd.anim[k],t,PLAY.ease);
  if(v)nd[k]=v;});
 if(nd.anim.alpha&&nd.anim.alpha.length){var av=animEval(nd.anim.alpha,t,PLAY.ease);if(av)nd.mat.alpha=Math.max(0.02,Math.min(1,av[0]));}});camApply(t);dirty=true;}
function animPlay(){if(PLAY.on)return;PLAY.on=true;PLAY.last=performance.now();
 $('btnPlay').textContent='⏸ إيقاف';}
function animStop(){PLAY.on=false;$('btnPlay').textContent='▶ تشغيل';}
function animTick(now){if(!PLAY.on)return;
 var dt=(now-PLAY.last)/1000;PLAY.last=now;PLAY.t+=dt;
 if(PLAY.t>PLAY.dur){if(PLAY.loop)PLAY.t=0;else{PLAY.t=PLAY.dur;animStop();}}
 animApply(PLAY.t);refreshAnimUI();}
function animSeek(t){PLAY.t=clamp(t,0,PLAY.dur);animApply(PLAY.t);refreshAnimUI();}
/* ================= persistence ================= */
var LSKEY='noor3d-project-v1';
function serialize(){return {kind:'noor3d',v:2,cam:{t:S.cam.t,d:S.cam.d,th:S.cam.th,ph:S.cam.ph},
 camViews:S.camViews,camTrack:S.camTrack,lights:S.lights,bg:S.bg,ground:S.ground,groundOn:S.groundOn===true,shadow:S.shadow===true,shadowSoft:S.shadowSoft||1,
 fast:S.fast,grid:S.grid,snap:S.snap,nextId:nextId,animDur:PLAY.dur,animEase:PLAY.ease,
 nodes:S.nodes.filter(function(n){return !n.genChild;}).map(function(n){
  var o={id:n.id,type:n.type,name:n.name,pos:n.pos,rot:n.rot,scale:n.scale,visible:n.visible,mat:n.mat};
  if(n.lock)o.lock=true;
  if(n.parent)o.parent=n.parent;
  if(n.edit)o.edit={p:n.edit.p,tris:n.edit.tris};if(n.anim)o.anim=n.anim;
  if(n.gen)o.gen=n.gen;return o;})};}
function saveAuto(){try{localStorage.setItem(LSKEY,JSON.stringify(serialize()));}catch(e){}}
/* ---- unified undo/redo (snapshot history, capped) ---- */
var HIST=[],HI=-1,HIST_MAX=50;
var HIST_BYTES=24000000; /* memory cap for undo snapshots on old phones */
function histTrim(){var tot=0,i;for(i=0;i<HIST.length;i++)tot+=HIST[i].length;
 while(HIST.length>2&&(HIST.length>HIST_MAX||tot>HIST_BYTES)){tot-=HIST[0].length;HIST.shift();}}
function commit(){HIST=HIST.slice(0,HI+1);var js=JSON.stringify(serialize());HIST.push(js);
 histTrim();HI=HIST.length-1;histUI();try{localStorage.setItem(LSKEY,js);}catch(e){}}
function applyProject(p,opts){
 if(!p||!Array.isArray(p.nodes))throw new Error('ملف مشروع غير صالح');
 opts=opts||{};
 S.nodes=p.nodes.map(function(n){
  n.pos=n.pos||[0,0,0];n.rot=n.rot||[0,0,0];n.scale=n.scale||[1,1,1];
  n.mat=n.mat||{color:'#4f8fdd',metal:0.1,rough:0.55};
  if(n.anim&&typeof n.anim==='object'){['pos','rot','scale'].forEach(function(k){if(!Array.isArray(n.anim[k]))n.anim[k]=[];});}else if(n.anim)delete n.anim;
  n.visible=n.visible!==false;return n;});
 nextId=p.nextId||(S.nodes.length+1);
 if(opts.cam!==false&&p.cam){
  if(p.cam.t)S.cam.t=p.cam.t;
  if(p.cam.d)S.cam.d=p.cam.d;
  if(p.cam.th!=null)S.cam.th=p.cam.th;
  if(p.cam.ph!=null)S.cam.ph=p.cam.ph;}
 S.fast=!!p.fast;S.grid=p.grid!==false;S.snap=!!p.snap;
 if(p.animDur)PLAY.dur=p.animDur;
 if(p.animEase)PLAY.ease=p.animEase;
 if(p.lights&&p.lights.length)S.lights=p.lights;
 else if(p.light&&p.light.dir)S.lights=[{id:'L1',type:'dir',dir:p.light.dir,
  pos:[2,3,2],col:'#ffffff',i:p.light.i==null?1:p.light.i}];
 S.bg=p.bg||'#070c15';S.ground=p.ground||'#04070d';S.groundOn=p.groundOn===true;
 S.shadow=p.shadow===true;S.shadowSoft=clamp(p.shadowSoft||1,0.5,2.5);
 S.camViews=Array.isArray(p.camViews)?p.camViews:[];S.camTrack=Array.isArray(p.camTrack)?p.camTrack:[];
 var keep=opts.keepSel&&S.sel&&S.nodes.some(function(n){return n.id===S.sel;});
 if(!keep)S.sel=S.nodes.length?S.nodes[0].id:null;
 S.selSet=S.sel?[S.sel]:[];
 S.editing=null;
 rebuildEditBuffers();
 $('btnFast').classList.toggle('on',S.fast);
 $('btnGrid').classList.toggle('on',S.grid);
 $('btnSnap').classList.toggle('on',S.snap);
 $('anDur').value=PLAY.dur;$('anEase').value=PLAY.ease;
 dirty=true;saveAuto();refreshTree();refreshPanels();refreshLights();refreshAnimUI();refreshCamUI();}
function restore(js){try{applyProject(JSON.parse(js),{cam:false,keepSel:true});}catch(e){}}
function undo(){if(HI>0){HI--;restore(HIST[HI]);histUI();}}
function redo(){if(HI<HIST.length-1){HI++;restore(HIST[HI]);histUI();}}
function histUI(){var u=document.getElementById('btnUndo'),r=document.getElementById('btnRedo');
 if(u)u.disabled=HI<=0;if(r)r.disabled=HI>=HIST.length-1;}
function rebuildEditBuffers(){
 Object.keys(G).forEach(function(k){if(k.indexOf('edit:')===0){delete G[k];}});
 S.nodes.slice().forEach(function(nd){
  if(nd.gen&&!nd.genMesh){try{genRebuild(nd);}catch(e){}}
  if(nd.edit){refreshEdit(nd.edit);}
  if(nd.edit||nd.genMesh)uploadEdit(nd);});
 if(S.editing&&!(S.nodes.some(function(n){return S.editing&&n.id===S.editing.nodeId;})))S.editing=null;}
function uploadEdit(nd){GEOVER++;var geo=nodeGeo(nd);
 var g={v:gl.createBuffer(),n:gl.createBuffer(),i:gl.createBuffer(),cnt:geo.idx.length};
 gl.bindBuffer(gl.ARRAY_BUFFER,g.v);gl.bufferData(gl.ARRAY_BUFFER,geo.pos,gl.DYNAMIC_DRAW);
 gl.bindBuffer(gl.ARRAY_BUFFER,g.n);gl.bufferData(gl.ARRAY_BUFFER,geo.nrm,gl.DYNAMIC_DRAW);
 if(geo.uv){g.t=gl.createBuffer();
  gl.bindBuffer(gl.ARRAY_BUFFER,g.t);gl.bufferData(gl.ARRAY_BUFFER,geo.uv,gl.DYNAMIC_DRAW);}
 gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,g.i);gl.bufferData(gl.ELEMENT_ARRAY_BUFFER,geo.idx,gl.DYNAMIC_DRAW);
 g.big=geo.big||(geo.idx instanceof Uint32Array);G['edit:'+nd.id]=g;
 if(nd.genMesh&&nd.genMesh.parts){g.parts=nd.genMesh.parts.map(function(pt){
  var pg={v:gl.createBuffer(),n:gl.createBuffer(),i:gl.createBuffer(),cnt:pt.idx.length,
   big:pt.big||pt.idx instanceof Uint32Array,color:pt.color};
  gl.bindBuffer(gl.ARRAY_BUFFER,pg.v);gl.bufferData(gl.ARRAY_BUFFER,pt.pos,gl.DYNAMIC_DRAW);
  gl.bindBuffer(gl.ARRAY_BUFFER,pg.n);gl.bufferData(gl.ARRAY_BUFFER,pt.nrm,gl.DYNAMIC_DRAW);
  if(pt.uv){pg.t=gl.createBuffer();
   gl.bindBuffer(gl.ARRAY_BUFFER,pg.t);gl.bufferData(gl.ARRAY_BUFFER,pt.uv,gl.DYNAMIC_DRAW);}
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER,pg.i);gl.bufferData(gl.ELEMENT_ARRAY_BUFFER,pt.idx,gl.DYNAMIC_DRAW);
  return pg;});}}
function loadAuto(){try{var raw=localStorage.getItem(LSKEY);if(!raw)return false;
 var p=JSON.parse(raw);if(!p||!p.nodes)return false;
 applyProject(p,{cam:true});
 S.sel=S.nodes.length?S.nodes[0].id:null;S.selSet=S.sel?[S.sel]:[];
 return true;}catch(e){return false;}}
function download(name,blob){var a=document.createElement('a');a.href=URL.createObjectURL(blob);
 a.download=name;document.body.appendChild(a);a.click();
 setTimeout(function(){URL.revokeObjectURL(a.href);a.remove();},800);}
$('btnSave').addEventListener('click',function(){saveAuto();toast('حُفظ المشروع على جهازك');});
$('ehBox').addEventListener('click',function(){addNode('box');toast('أُضيف: '+NAMES.box);});
$('ehRoom').addEventListener('click',function(){tplApply('room');});
$('btnUndo').addEventListener('click',undo);
$('btnRedo').addEventListener('click',redo);
/* undo/redo keys live in the single guarded handler near pickTool (no double fire, inputs keep native undo) */
$('btnSave2').addEventListener('click',function(){saveAuto();toast('حُفظ المشروع على جهازك');});
function projCheck(p){
 if(!p||typeof p!=='object'||!Array.isArray(p.nodes))return 'ليس مشروع .noor3d';
 if(p.kind&&p.kind!=='noor3d')return 'الملف من برنامج آخر';
 if(p.nodes.length>600)return 'عدد الأجسام كبير جدًا';
 var tris=0,ids={};
 for(var i=0;i<p.nodes.length;i++){var n=p.nodes[i];
  if(!n||typeof n!=='object'||typeof n.id!=='string'||typeof n.type!=='string')return 'جسم رقم '+(i+1)+' ناقص';
  if(ids[n.id])return 'معرّف مكرر: '+n.id;ids[n.id]=1;
  var bad=['pos','rot','scale'].some(function(k){return n[k]!=null&&!(Array.isArray(n[k])&&n[k].length===3&&n[k].every(function(x){return typeof x==='number'&&isFinite(x);}));});
  if(bad)return 'إحداثيات غير صالحة في '+(n.name||n.id);
  if(n.edit){if(!n.edit.p||!n.edit.p.length||n.edit.p.length%9)return 'شبكة معدّلة تالفة';tris+=n.edit.p.length/9;}
  else if(GEO[n.type])tris+=GEO[n.type].idx.length/3;
  if(n.gen){if(typeof n.gen.code!=='string')return 'كود مولّد تالف';
   try{runScript(n.gen.code,n.gen.params||{});}catch(e){return 'كود مولّد فيه خطأ في '+(n.name||n.id);}}}
 if(tris>TRI_MAX*1.2&&tris>TRI_MAX)return 'المشهد أكبر من حد المثلثات';
 return null;}
function projDate(){var d=new Date();return d.getFullYear()+('0'+(d.getMonth()+1)).slice(-2)+('0'+d.getDate()).slice(-2);}
function projBlob(){return new Blob([JSON.stringify(serialize(),null,1)],{type:'application/json'});}
function projImportText(txt){var backup=JSON.stringify(serialize());
 try{var p=JSON.parse(txt),err=projCheck(p);if(err){toast('ملف غير صالح: '+err);return false;}
  applyProject(p,{cam:true});commit();
  toast('تم الاستيراد: '+S.nodes.length+' جسمًا و'+(S.lights||[]).length+' ضوءًا');return true;
 }catch(e){try{applyProject(JSON.parse(backup),{cam:true});}catch(e2){}
  toast('تعذّر الاستيراد وبقي مشهدك كما هو');return false;}}
$('btnExportProj').addEventListener('click',function(){
 download('noor-scene-'+projDate()+'.noor3d',projBlob());toast('حُفظ ملف المشروع — احتفظ به أو شاركه');});
$('btnImportProj').addEventListener('click',function(){$('fileImp').click();});
(function(){var can=false;try{can=!!(navigator.canShare&&navigator.share&&navigator.canShare({files:[new File(['{}'],'a.noor3d',{type:'application/json'})]}));}catch(e){}
 var b=$('btnShareProj');if(!can){b.style.display='none';return;}
 b.addEventListener('click',function(){var f=new File([projBlob()],'noor-scene-'+projDate()+'.noor3d',{type:'application/json'});
  navigator.share({files:[f],title:'مشروع استوديو 3D'}).catch(function(){});});})();
$('fileImp').addEventListener('change',function(){var f=this.files[0];if(!f)return;
 if(f.size>40*1024*1024){toast('الملف كبير جدًا');this.value='';return;}
 var r=new FileReader();r.onload=function(){projImportText(r.result);};r.readAsText(f);this.value='';});
$('btnReset').addEventListener('click',function(){
 S.nodes=[];S.sel=null;nextId=1;addNode('box',true);addNode('sphere',true);addNode('cylinder',true);
 S.nodes[1].pos=[1.6,0.5,0];S.nodes[2].pos=[-1.6,0.5,0];S.sel=S.nodes[0].id;
 dirty=true;commit();refreshTree();refreshPanels();});
function snapPng(){var keep=resScale;resScale=1;S.noOverlay=true;resize();draw();
 cv.toBlob(function(b){download('noor-3d.png',b);toast('حُفظت الصورة (بدون الأسهم والعلامات)');},'image/png');
 S.noOverlay=false;resScale=keep;resize();dirty=true;}
$('btnPNG').addEventListener('click',snapPng);
$('btnQuickPng').addEventListener('click',snapPng);
/* ================= GLB export (own minimal glTF 2.0 writer) ================= */
function buildGLB(){
 var types={},meshes=[],gltfNodes=[],gltfMats=[],binParts=[],binLen=0,views=[],accs=[],
  gltfImgs=[],gltfTexs=[];
 function pad4(n){return (4-(n%4))%4;}
 function addView(bytes,target){var off=binLen;binParts.push(bytes);
  var pad=pad4(bytes.byteLength);for(var i=0;i<pad;i++)binParts.push(new Uint8Array([0]));
  binLen+=bytes.byteLength+pad;
  var v={buffer:0,byteOffset:off,byteLength:bytes.byteLength};if(target)v.target=target;
  views.push(v);return views.length-1;}
 function minmax(arr){var mn=[1e9,1e9,1e9],mx=[-1e9,-1e9,-1e9];
  for(var i=0;i<arr.length;i+=3)for(var j=0;j<3;j++){mn[j]=Math.min(mn[j],arr[i+j]);mx[j]=Math.max(mx[j],arr[i+j]);}
  return [mn,mx];}
 S.nodes.forEach(function(nd){
  if(!nodeTris(nd))return;
  var rgb=hex2rgb(nd.mat.color);
  var matIdx=gltfMats.length;
  var gm0={pbrMetallicRoughness:{baseColorFactor:[rgb[0],rgb[1],rgb[2],nd.mat.alpha==null?1:nd.mat.alpha],
   metallicFactor:nd.mat.metal,roughnessFactor:nd.mat.rough}};
  if(nd.mat.emis>0)gm0.emissiveFactor=[rgb[0]*nd.mat.emis,rgb[1]*nd.mat.emis,rgb[2]*nd.mat.emis];
  if(nd.mat.alpha!=null&&nd.mat.alpha<0.999)gm0.alphaMode='BLEND';
  gltfMats.push(gm0);
  var texIdx=null;
  if(nd.mat.pat&&!nd.edit){
   gltfImgs.push({bufferView:addView(pngBytes(patternCanvas(nd.mat.pat,nd.mat.color))),mimeType:'image/png'});
   gltfTexs.push({source:gltfImgs.length-1});
   texIdx=gltfTexs.length-1;
   gltfMats[matIdx].pbrMetallicRoughness.baseColorTexture={index:texIdx};}
  var tk=(nd.edit?('edit:'+nd.id):(nd.genMesh?('gen:'+nd.id):nd.type))+(texIdx!==null?':tex':'');
  var ti=types[tk];
  if(ti===undefined){
   var prims=[],partGeos=[];
   if(nd.genMesh&&nd.genMesh.parts)partGeos=nd.genMesh.parts;
   else partGeos=[nodeGeo(nd)];
   partGeos.forEach(function(geo,pci){
    var pmm=minmax(geo.pos);
    var pi=accs.length;accs.push({bufferView:addView(new Uint8Array(geo.pos.buffer.slice(0)),34962),
     componentType:5126,count:geo.pos.length/3,type:'VEC3',min:pmm[0],max:pmm[1]});
    var ni=accs.length;accs.push({bufferView:addView(new Uint8Array(geo.nrm.buffer.slice(0)),34962),
     componentType:5126,count:geo.nrm.length/3,type:'VEC3'});
    var idx32=geo.idx instanceof Uint32Array;
    var ii=accs.length;accs.push({bufferView:addView(new Uint8Array(geo.idx.buffer.slice(0)),34963),
     componentType:idx32?5125:5123,count:geo.idx.length,type:'SCALAR'});
    var prim={attributes:{POSITION:pi,NORMAL:ni},indices:ii};
    if(texIdx!==null&&geo.uv){var uvi=accs.length;
     accs.push({bufferView:addView(new Uint8Array(geo.uv.buffer.slice(0)),34962),
      componentType:5126,count:geo.uv.length/2,type:'VEC2'});
     prim.attributes.TEXCOORD_0=uvi;}
    if(geo.color&&geo.color!=='__def'){var c2=hex2rgb(geo.color);
     gltfMats.push({pbrMetallicRoughness:{baseColorFactor:[c2[0],c2[1],c2[2],1],
      metallicFactor:nd.mat.metal,roughnessFactor:nd.mat.rough}});
     prim.material=gltfMats.length-1;}
    else prim.material=matIdx;
    prims.push(prim);});
   meshes.push({primitives:prims});
   ti=meshes.length-1;types[tk]=ti;}
  var m=worldMat(nd),ma=[];
  for(var k=0;k<16;k++)ma.push(Math.round(m[k]*1e6)/1e6);
  gltfNodes.push({mesh:ti,material:matIdx,name:nd.name,matrix:ma});});
 var gltf={asset:{version:'2.0',generator:'Noor Studio 3D (original code)'},
  scene:0,scenes:[{nodes:gltfNodes.map(function(_,i){return i;})}],
  nodes:gltfNodes,meshes:meshes,materials:gltfMats,
  accessors:accs,bufferViews:views,buffers:[{byteLength:binLen}]};
 if(gltfImgs.length){gltf.images=gltfImgs;gltf.textures=gltfTexs;}
 var jstr=JSON.stringify(gltf),jbytes=new TextEncoder().encode(jstr);
 var jpad=pad4(jbytes.byteLength);
 var jlen=jbytes.byteLength+jpad,bin= new Uint8Array(binLen),bo=0;
 for(var i2=0;i2<binParts.length;i2++){bin.set(binParts[i2],bo);bo+=binParts[i2].byteLength;}
 var total=12+8+jlen+8+binLen,out=new Uint8Array(total),dv=new DataView(out.buffer);
 dv.setUint32(0,0x46546C67,true);dv.setUint32(4,2,true);dv.setUint32(8,total,true);
 dv.setUint32(12,jlen,true);dv.setUint32(16,0x4E4F534A,true);
 out.set(jbytes,20);for(var i3=0;i3<jpad;i3++)out[20+jbytes.byteLength+i3]=0x20;
 dv.setUint32(20+jlen,binLen,true);dv.setUint32(24+jlen,0x004E4942,true);
 out.set(bin,28+jlen);
 return out;}
function glbValidate(u8){ /* parse structure back */
 try{var dv=new DataView(u8.buffer,u8.byteOffset,u8.byteLength);
  if(dv.getUint32(0,true)!==0x46546C67)return 'fail: magic';
  if(dv.getUint32(4,true)!==2)return 'fail: version';
  if(dv.getUint32(8,true)!==u8.byteLength)return 'fail: length';
  var jl=dv.getUint32(12,true);
  if(dv.getUint32(16,true)!==0x4E4F534A)return 'fail: json chunk';
  var gltf=JSON.parse(new TextDecoder().decode(u8.subarray(20,20+jl)));
  var off=20+jl,bl=dv.getUint32(off,true);
  if(dv.getUint32(off+4,true)!==0x004E4942)return 'fail: bin chunk';
  if(off+8+bl!==u8.byteLength)return 'fail: bin length';
  if(!gltf.accessors||!gltf.accessors.length)return 'fail: accessors';
  var a0=gltf.accessors[0];
  if(!a0.min||!a0.max||a0.componentType!==5126)return 'fail: pos accessor';
  return 'ok ('+u8.byteLength+'b, '+gltf.nodes.length+' nodes, '+gltf.meshes.length+' meshes'+
   (gltf.textures?', '+gltf.textures.length+' tex':'')+')';
 }catch(e){return 'fail: '+e.message;}}

/* ---- OBJ import / export (own parser, everything local) ---- */
function buildOBJ(){
 var out=['# Noor Studio 3D','# '+S.nodes.length+' nodes'],base=1;
 S.nodes.forEach(function(nd){
  if(!nd.visible||!nodeTris(nd))return;
  var g=nodeGeo(nd);if(!g)return;
  var m=worldMat(nd),R=worldRM(nd);
  out.push('o '+String(nd.name||nd.id).replace(/\s+/g,'_'));
  out.push('# color '+(nd.mat&&nd.mat.color||'#ffffff'));
  var nv=g.pos.length/3,i;
  for(i=0;i<nv;i++){var x=g.pos[i*3],y=g.pos[i*3+1],z=g.pos[i*3+2];
   out.push('v '+(m[0]*x+m[4]*y+m[8]*z+m[12]).toFixed(5)+' '+(m[1]*x+m[5]*y+m[9]*z+m[13]).toFixed(5)+' '+(m[2]*x+m[6]*y+m[10]*z+m[14]).toFixed(5));}
  for(i=0;i<nv;i++){var a=g.nrm[i*3],b=g.nrm[i*3+1],c=g.nrm[i*3+2];
   var nx=R[0]*a+R[4]*b+R[8]*c,ny=R[1]*a+R[5]*b+R[9]*c,nz=R[2]*a+R[6]*b+R[10]*c,l=Math.hypot(nx,ny,nz)||1;
   out.push('vn '+(nx/l).toFixed(4)+' '+(ny/l).toFixed(4)+' '+(nz/l).toFixed(4));}
  for(i=0;i<g.idx.length;i+=3){var q=[g.idx[i]+base,g.idx[i+1]+base,g.idx[i+2]+base];
   out.push('f '+q[0]+'//'+q[0]+' '+q[1]+'//'+q[1]+' '+q[2]+'//'+q[2]);}
  base+=nv;});
 return out.join('\n')+'\n';}
function parseOBJ(text){
 var V=[],P=[],tris=0,lines=text.split(/\r?\n/);
 for(var li=0;li<lines.length;li++){var ln=lines[li];
  if(ln.charCodeAt(0)===118&&ln.charCodeAt(1)===32){var t=ln.trim().split(/\s+/);
   var x=parseFloat(t[1]),y=parseFloat(t[2]),z=parseFloat(t[3]);
   if(!isFinite(x)||!isFinite(y)||!isFinite(z))throw new Error('إحداثيات غير صالحة في السطر '+(li+1));
   V.push(x,y,z);}
  else if(ln.charCodeAt(0)===102&&ln.charCodeAt(1)===32){var f=ln.trim().split(/\s+/).slice(1),ix=[];
   for(var k=0;k<f.length;k++){var n=parseInt(f[k].split('/')[0],10);
    if(!n)throw new Error('وجه غير صالح في السطر '+(li+1));
    n=n<0?V.length/3+n:n-1;
    if(n<0||n>=V.length/3)throw new Error('فهرس رأس خارج النطاق في السطر '+(li+1));
    ix.push(n);}
   for(var j=1;j+1<ix.length;j++){
    tris++;if(tris>TRI_MAX)throw new Error('الملف أكبر من حد المثلثات ('+TRI_MAX+')');
    [ix[0],ix[j],ix[j+1]].forEach(function(v){P.push(V[v*3],V[v*3+1],V[v*3+2]);});}}}
 if(!tris)throw new Error('لا توجد أوجه (f) في الملف');
 return P;}
function importOBJ(text,name){
 var P=parseOBJ(text);
 if(sceneTris()+P.length/9>TRI_MAX)throw new Error('وصلنا لحد المثلثات المسموح — احذف جسمًا أولًا');
 var mn=[1e9,1e9,1e9],mx=[-1e9,-1e9,-1e9],i;
 for(i=0;i<P.length;i+=3)for(var c=0;c<3;c++){mn[c]=Math.min(mn[c],P[i+c]);mx[c]=Math.max(mx[c],P[i+c]);}
 var ext=Math.max(mx[0]-mn[0],mx[1]-mn[1],mx[2]-mn[2])||1,k=2/ext;
 var cx=(mn[0]+mx[0])/2,cy=(mn[1]+mx[1])/2,cz=(mn[2]+mx[2])/2;
 for(i=0;i<P.length;i+=3){P[i]=(P[i]-cx)*k;P[i+1]=(P[i+1]-cy)*k;P[i+2]=(P[i+2]-cz)*k;}
 var n={id:'n'+nextId,type:'cube',name:(name||'مجسم مستورد')+' '+(nextId++),
  pos:[0,(mx[1]-mn[1])*k/2,0],rot:[0,0,0],scale:[1,1,1],visible:true,
  mat:{color:'#8fb4e6',metal:0.1,rough:0.6}};
 n.edit={p:P,tris:P.length/9};refreshEdit(n.edit);
 S.nodes.push(n);uploadEdit(n);S.sel=n.id;S.selSet=[n.id];dirty=true;commit();refreshTree();refreshPanels();
 return n;}
function exportWarn(tris,bytes){
 var w=[];
 if(tris>40000)w.push('عدد المثلثات كبير ('+tris+')');
 if(bytes>30*1024*1024)w.push('الحجم كبير ('+Math.round(bytes/1048576)+' ميغابايت)');
 return w.length?'تنبيه: '+w.join(' و ')+'. قد يتعثر الملف على الهواتف القديمة، فكّر في تقليل التفاصيل.':'';}
$('btnOBJ').addEventListener('click',function(){
 if(!S.nodes.length){toast('لا توجد أجسام للتصدير');return;}
 var tx=buildOBJ(),wn=exportWarn(sceneTris(),tx.length);
 download('noor-model.obj',new Blob([tx],{type:'text/plain'}));
 toast(wn||'صُدّر OBJ — '+Math.round(tx.length/1024)+' ك.ب');});
$('btnImportOBJ').addEventListener('click',function(){$('fileOBJ').click();});
$('fileOBJ').addEventListener('change',function(){var f=this.files[0];this.value='';if(!f)return;
 if(f.size>20*1024*1024){toast('الملف كبير جدًا (أقصى حد 20 ميغابايت)');return;}
 var r=new FileReader();
 r.onload=function(){try{var n=importOBJ(String(r.result),f.name.replace(/\.obj$/i,''));
  toast('استُوردت الشبكة: '+n.edit.tris+' مثلث (تظليل مسطح)');}
  catch(e){toast('تعذّر الاستيراد: '+e.message);}};
 r.onerror=function(){toast('تعذّرت قراءة الملف');};
 r.readAsText(f);});
$('btnGLB').addEventListener('click',function(){
 if(!S.nodes.length){toast('لا توجد أجسام للتصدير');return;}
 var u8=buildGLB();
 download('noor-model.glb',new Blob([u8],{type:'model/gltf-binary'}));
 toast(exportWarn(sceneTris(),u8.byteLength)||('صُدّر GLB — '+u8.byteLength+' بايت'));});
/* ===== GL context loss (old phones drop it when the tab is backgrounded) ===== */
var GLLOST=false;
cv.addEventListener('webglcontextlost',function(e){e.preventDefault();GLLOST=true;
 var m=$('glmsg');if(m){m.className='on';m.textContent='انقطعت الرسوميات مؤقتًا (الهاتف حرّر الذاكرة). سنستعيد المشهد تلقائيًا، مشروعك محفوظ.';}});
cv.addEventListener('webglcontextrestored',function(){
 try{Object.keys(G).forEach(function(k){delete G[k];});
  SH.sig='';mkPrograms();mkBuffers();mkShadow();rebuildEditBuffers();GLLOST=false;
  var m=$('glmsg');if(m){m.className='';m.textContent='';}
  toast('عادت الرسوميات');dirty=true;}
 catch(err){var m2=$('glmsg');if(m2){m2.className='on';m2.textContent='تعذّرت استعادة الرسوميات: أعد تحميل الصفحة، مشروعك محفوظ تلقائيًا.';}}});
/* ================= boot ================= */
function boot(){
 if(!initGL()){
  var m=$('glmsg');m.className='on';
  m.innerHTML='<b>عذرًا، متصفحك لا يدعم WebGL</b><br>هذه الأداة تحتاج WebGL لعرض المجسمات ثلاثية الأبعاد. جرّب متصفحًا أحدث أو فعّل تسريع الرسوميات في إعدادات الهاتف.';
  cv.style.display='none';document.title='WEBGL MISSING';return false;}
 try{mkPrograms();mkBuffers();mkShadow();}catch(e){
  var m2=$('glmsg');m2.className='on';
  m2.textContent='حدث خطأ أثناء تجهيز الرسوميات: '+e.message;
  cv.style.display='none';return false;}
 if(!isGL2||(navigator.hardwareConcurrency&&navigator.hardwareConcurrency<=4)||
    (navigator.deviceMemory&&navigator.deviceMemory<=3)){S.fast=true;}
 $('btnFast').classList.toggle('on',S.fast);
 S.shadow=false;
 if(!loadAuto()){
  addNode('box',true);addNode('sphere',true);addNode('cylinder',true);
  S.nodes[1].pos=[1.6,0.5,0];S.nodes[2].pos=[-1.6,0.5,0];S.sel=S.nodes[0].id;
  S.nodes[1].mat.color='#e07b4f';S.nodes[2].mat.color='#5fd6a2';S.nodes[2].mat.metal=0.6;}
 $('btnFast').classList.toggle('on',S.fast);
 $('btnGrid').classList.toggle('on',S.grid);
 $('btnSnap').classList.toggle('on',S.snap);
 var qtool=new URLSearchParams(location.search).get('tool');
 if(qtool&&document.querySelector('#options [data-tool="'+qtool+'"]')){
  document.querySelectorAll('#options [data-tool]').forEach(function(x){x.classList.remove('on');});
  var qb=document.querySelector('#options [data-tool="'+qtool+'"]');qb.classList.add('on');S.tool=qtool;}
 $('hudMode').textContent=document.querySelector('#options [data-tool].on').textContent;
 var qtab=new URLSearchParams(location.search).get('tab');
 if(qtab&&document.querySelector('nav#tabs [data-tab="'+qtab+'"]'))
  document.querySelector('nav#tabs [data-tab="'+qtab+'"]').click();
 var qpick=new URLSearchParams(location.search).get('pick');
 if(qpick&&S.nodes[+qpick-1]){S.sel=S.nodes[+qpick-1].id;S.selSet=[S.sel];}
 if(new URLSearchParams(location.search).get('gen')==='1'){genRun();}
 if(new URLSearchParams(location.search).get('edit')==='1'&&selNode()){
  editEnter(selNode());
  var topT=-1,topY=-1e9,ep=S.nodes[0].edit?nodeById(S.editing.nodeId).edit.p:null;
  if(ep)for(var et=0;et<nodeById(S.editing.nodeId).edit.tris;et++){
   var ey=(ep[et*9+1]+ep[et*9+4]+ep[et*9+7])/3;if(ey>topY){topY=ey;topT=et;}}
  if(topT>=0)S.editing.faces=[topT];refreshEditUI();}
 refreshTree();refreshPanels();refreshLights();resize();dirty=true;loop();commit();
 var seenWalk=false;try{seenWalk=localStorage.getItem(WALK_KEY)==='done';}catch(e){}
 if(!seenWalk)walkShow(0);
 return true;}
var BOOTED=boot();
/* ================= self-test (?selftest=1) ================= */
if(/[?&]selftest=1/.test(location.search)){
 var stOut=document.createElement('div');
 stOut.id='selftest';stOut.style.cssText='padding:12px;font-size:12.5px;color:#5eead4;background:#111a2b;direction:ltr;text-align:left;white-space:pre-wrap';
 document.body.appendChild(stOut);
 var res=[];
 var lsKeep=null;try{lsKeep=localStorage.getItem(LSKEY);}catch(e){}
 function ok(name,cond,extra){res.push(name+': '+(cond?'ok':'fail')+(extra?' '+extra:''));}
 try{
  /* 1) matrix maths */
  var A=m4compose([1,2,3],[0.3,0.5,-0.2],[2,1,0.5]),Ai=m4invert(A),I=m4mul(A,Ai);
  var ident=true;for(var qi=0;qi<16;qi++)if(Math.abs(I[qi]-(qi%5===0?1:0))>1e-3)ident=false;
  var P1=m4mul(m4(),A);var same=true;for(var qj=0;qj<16;qj++)if(Math.abs(P1[qj]-A[qj])>1e-6)same=false;
  ok('matmul-inverse-identity',ident);ok('matmul-identity-mult',same);
  /* 2) primitive generation */
  var gb=GEO.box||geoBox();ok('prim-box',gb.pos.length/3===24&&gb.idx.length===36,'v='+(gb.pos.length/3)+' i='+gb.idx.length);
  var gs=GEO.sphere||geoSphere();ok('prim-sphere',gs.pos.length/3===315&&gs.idx.length===1680,'v='+(gs.pos.length/3)+' i='+gs.idx.length);
  var gc=GEO.cylinder||geoCylinder();ok('prim-cylinder',gc.pos.length/3===150&&gc.idx.length===288,'v='+(gc.pos.length/3)+' i='+gc.idx.length);
  var gp=GEO.plane||geoPlane();ok('prim-plane',gp.pos.length/3===4&&gp.idx.length===6);
  /* 3) screen-to-ray */
  var w=cv.clientWidth||390,h=cv.clientHeight||300,v=viewProj(w,h);
  var rc=screenRay(w/2,h/2,w,h,v),eye=camEye();
  var toT=v3norm(v3sub(S.cam.t,eye));
  ok('ray-center-hits-target',v3dot(rc.d,toT)>0.999,'dot='+v3dot(rc.d,toT).toFixed(4));
  var sp=toScreen(S.cam.t,w,h,v),ray2=screenRay(sp[0],sp[1],w,h,v);
  var oc=v3sub(S.cam.t,ray2.o),tt=v3dot(oc,ray2.d);
  var q=[ray2.o[0]+ray2.d[0]*tt,ray2.o[1]+ray2.d[1]*tt,ray2.o[2]+ray2.d[2]*tt];
  var dd=Math.hypot(q[0]-S.cam.t[0],q[1]-S.cam.t[1],q[2]-S.cam.t[2]);
  ok('ray-roundtrip',dd<0.01,'err='+dd.toFixed(5));
  /* 3b) undo/redo */
  var n0=S.nodes.length;addNode('box');
  ok('undo-add',(function(){undo();return S.nodes.length===n0;})());
  ok('redo-add',(function(){redo();return S.nodes.length===n0+1;})());
  undo();undo(); /* back to baseline for following tests */
  /* 3c) synthetic pointer-event harness (touch gestures) */
  if(BOOTED){
   var r0=cv.getBoundingClientRect();
   var firePtr=function(type,x,y,id){cv.dispatchEvent(new PointerEvent(type,
    {pointerId:id||1,clientX:r0.left+x,clientY:r0.top+y,bubbles:true,pointerType:'touch'}));};
   var vw=cv.clientWidth,vh=cv.clientHeight;
   /* orbit drag */
   var thA=S.cam.th;
   firePtr('pointerdown',vw*0.5,vh*0.5);firePtr('pointermove',vw*0.5+60,vh*0.5);firePtr('pointerup',vw*0.5+60,vh*0.5);
   ok('gesture-orbit',Math.abs(S.cam.th-thA)>0.3,'dth='+(S.cam.th-thA).toFixed(3));
   /* gizmo translate on X axis */
   S.tool='move';var nd=selNode()||S.nodes[0];S.sel=nd.id;
   var vG=viewProj(vw,vh);
   var tip=toScreen(m4point(m4compose(nd.pos,nd.rot,[1,1,1]),[GIZ_LEN,0,0]),vw,vh,vG);
   var tip2=toScreen(m4point(m4compose(nd.pos,nd.rot,[1,1,1]),[GIZ_LEN+0.5,0,0]),vw,vh,vG);
   var ddx=tip2[0]-tip[0],ddy=tip2[1]-tip[1],dl=Math.hypot(ddx,ddy)||1;
   var px0=nd.pos[0];
   firePtr('pointerdown',tip[0],tip[1]);
   firePtr('pointermove',tip[0]+ddx/dl*40,tip[1]+ddy/dl*40);
   firePtr('pointerup',tip[0]+ddx/dl*40,tip[1]+ddy/dl*40);
   ok('gesture-gizmo-move',Math.abs(nd.pos[0]-px0)>0.05,'dx='+(nd.pos[0]-px0).toFixed(3));
   nd.pos[0]=px0;S.tool='select';
   /* pinch zoom out->in */
   var dA=S.cam.d;
   firePtr('pointerdown',vw*0.4,vh*0.5,11);firePtr('pointerdown',vw*0.6,vh*0.5,12);
   firePtr('pointermove',vw*0.75,vh*0.5,12);
   firePtr('pointerup',vw*0.75,vh*0.5,12);firePtr('pointerup',vw*0.4,vh*0.5,11);
   ok('gesture-pinch-zoom',Math.abs(S.cam.d-dA)>0.1,'dd='+(S.cam.d-dA).toFixed(3));
   S.cam.d=dA;dirty=true;
   /* multi-select group gizmo move */
   if(S.nodes.length>=2){
    S.cam.th=0.7;S.cam.ph=1.0;S.cam.d=8.4;dirty=true;
    S.multi=true;setSel(S.nodes[0].id,false);setSel(S.nodes[1].id,true);
    ok('multi-select-set',selList().length===2,'n='+selList().length);
    S.tool='move';
    var g0=S.nodes[0].pos.slice(),g1=S.nodes[1].pos.slice(),cen=selCentroid();
    var vM=viewProj(vw,vh);
    var tipM=toScreen(m4point(m4compose(cen,S.nodes[0].rot,[1,1,1]),[GIZ_LEN,0,0]),vw,vh,vM);
    firePtr('pointerdown',tipM[0],tipM[1]);
    firePtr('pointermove',tipM[0]+30,tipM[1]);firePtr('pointerup',tipM[0]+30,tipM[1]);
    var dm0=S.nodes[0].pos[0]-g0[0],dm1=S.nodes[1].pos[0]-g1[0];
    ok('multi-group-move',Math.abs(dm0-dm1)<1e-6&&Math.abs(dm0)>0.01,'d='+dm0.toFixed(3));
    S.nodes[0].pos=g0;S.nodes[1].pos=g1;S.multi=false;S.selSet=[S.nodes[0].id];S.tool='select';dirty=true;}
  } else res.push('gestures: fail (no GL)');
  /* 3d) edit mode: soup, extrude, inset, weld, undo */
  if(BOOTED&&S.nodes.length){
   var en=S.nodes[0];editEnter(en);
   ok('edit-soup',en.edit&&en.edit.tris===12&&en.edit.p.length/3===36&&en.edit.groups.length===8,
    'tris='+(en.edit&&en.edit.tris)+' v='+(en.edit&&en.edit.p.length/3)+' g='+(en.edit&&en.edit.groups.length));
   editExtrude(en.edit,0,0.5);uploadEdit(en);commit();
   ok('edit-extrude',en.edit.tris===18&&en.edit.p.length/3===54,'tris='+en.edit.tris);
   ok('edit-extrude-raised',Math.abs(en.edit.p[2]-1.0)<1e-6,'z1='+en.edit.p[2].toFixed(2));
   var gv=null;for(var gi2=0;gi2<en.edit.groups.length;gi2++)if(en.edit.groups[gi2].length>1){gv=en.edit.groups[gi2];break;}
   var gc0=gv[0]*3,px9=en.edit.p[gc0];
   editVertMove(en.edit,gv,[0.1,0,0]);
   var weldOk=gv.every(function(vi){return Math.abs(en.edit.p[vi*3]-(px9+0.1))<1e-5;});
   ok('edit-vert-weld',weldOk&&gv.length>1,'corners='+gv.length);
   editVertMove(en.edit,gv,[-0.1,0,0]);
   editInset(en.edit,0,0.7);commit();
   ok('edit-inset',en.edit.tris===18,'tris='+en.edit.tris);
   uploadEdit(en);commit();
   var glb2=buildGLB(),vr2=glbValidate(glb2);
   ok('edit-glb',vr2.indexOf('ok')===0,vr2);
   undo();
   var en2=nodeById(en.id);
   ok('edit-undo',en2&&en2.edit&&en2.edit.tris===18,'tris='+(en2&&en2.edit&&en2.edit.tris));
   undo();undo();undo();
   var en3=nodeById(en.id);
   ok('edit-undo-to-shared',en3&&!en3.edit,'edit='+(en3&&!!en3.edit));
   redo();redo();redo();
   S.editing=null;refreshEditUI();dirty=true;}
  /* 3e) animation */
  var tr0=[{t:0,v:[0,0,0]},{t:2,v:[2,4,6]}];
  var lv=animEval(tr0,0.5,'linear'),sv=animEval(tr0,0.5,'smooth');
  ok('anim-lerp-linear',Math.abs(lv[0]-0.5)<1e-9&&Math.abs(lv[1]-1)<1e-9&&Math.abs(lv[2]-1.5)<1e-9);
  ok('anim-lerp-smooth',Math.abs(sv[0]-0.3125)<1e-9,'f='+sv[0]);
  ok('anim-clamp',animEval(tr0,5,'linear')[0]===2&&animEval(tr0,-1,'linear')[0]===0);
  if(BOOTED&&S.nodes.length){var an=S.nodes[0],hA=HI;
   PLAY.t=1;an.pos=[3,1,0];animAddKey(an);
   PLAY.t=2;an.pos=[-3,1,0];animAddKey(an);
   ok('anim-keys',an.anim.pos.length===2&&an.anim.rot.length===2&&an.anim.scale.length===2,
    'pos='+an.anim.pos.length);
   animApply(1.25);
   ok('anim-apply-mid',an.pos[0]>1.5&&an.pos[0]<2.5,'x='+an.pos[0].toFixed(3));
   animApply(0);HI=hA; /* keep scene clean-ish; history stays consistent */}
  /* 3f) parametric code models */
  var g1=runScript('box at (1+2*3, 0, 2^3)');
  ok('gen-expr',g1.shapes[0].pos[0]===7&&g1.shapes[0].pos[2]===8,'p='+g1.shapes[0].pos.join(','));
  var g2=runScript('param n = 3 1..9\nrepeat i from 0 to n-1:\n sphere at (i,0,0)\nend',{n:5});
  ok('gen-param-repeat',g2.shapes.length===5&&g2.params[0].v===5,'n='+g2.shapes.length);
  var g3=runScript('# name: T\nrepeat i from 0 to 3:\n box at (i,0,0) rotate (0, i*10, 0) color #ff8800\nend');
  var gm=genBuild(g3.shapes);
  ok('gen-mesh',gm.tris===48&&gm.pos.length/3===96,'tris='+gm.tris+' v='+(gm.pos.length/3));
  var nl=Math.hypot(gm.nrm[0],gm.nrm[1],gm.nrm[2]);
  ok('gen-normals',Math.abs(nl-1)<1e-4,'|n|='+nl.toFixed(4));
  var threw=0;
  try{runScript('repeat i from 0 to 99999:\n box\nend',{},{maxShapes:100});}catch(e){threw++;}
  try{runScript('box at (fetch(1),0,0)');}catch(e){threw++;}
  try{runScript('box at (document(1),0,0)');}catch(e){threw++;}
  ok('gen-sandbox-limits',threw===3,'threw='+threw);
  if(BOOTED){var gnd={id:'n'+(nextId++),type:'gen',name:'x',pos:[0,1,0],rot:[0,0,0],
   scale:[1,1,1],visible:true,mat:{color:'#4f8fdd',metal:0.1,rough:0.55},
   gen:{code:'# name: T\nrepeat i from 0 to 3:\n box at (i*1.2,0,0) color #ff8800\nend',params:{}}};
   var rr=genRebuild(gnd);S.nodes.push(gnd);uploadEdit(gnd);
   ok('gen-node',gnd.genMesh.tris===48&&rr.name==='T'&&gnd.mat.color==='#ff8800');
   var glb3=buildGLB(),vr3=glbValidate(glb3);
   ok('gen-glb',vr3.indexOf('ok')===0,vr3);
   S.nodes.pop();delete G['edit:'+gnd.id];dirty=true;}
  var g4=runScript('repeat i from 0 to 2:\n repeat j from 0 to 2:\n  box at (i,0,j)\n end\nend');
  ok('gen-nested-repeat',g4.shapes.length===9,'n='+g4.shapes.length);
  var g5=runScript('box color #ff8800\nbox at (2,0,0) color #0088ff\nbox at (4,0,0)');
  var gm5=genBuild(g5.shapes);
  var ptSum=0;gm5.parts.forEach(function(pt){ptSum+=pt.tris;});
  ok('gen-color-parts',gm5.parts.length===3&&ptSum===gm5.tris,
   'parts='+gm5.parts.length+' tris='+ptSum+'/'+gm5.tris);
  (function(){var keepN=S.nodes,keepSel=S.sel,keepSS=S.selSet,keepCam={t:S.cam.t.slice(),d:S.cam.d,th:S.cam.th,ph:S.cam.ph},keepLT=LASTPT;
   var mk=function(t,p){return {id:'tp'+t,type:t,name:t,pos:p,rot:[0,0,0],scale:[1,1,1],visible:true,mat:{color:'#4f8fdd',metal:0.1,rough:0.55}};};
   S.nodes=[mk('box',[0,0.5,0]),mk('sphere',[0.95,0.5,0.55]),mk('cylinder',[-1.3,0.5,0.5])];
   S.cam.t=[0,0.55,0];S.cam.d=8.4;S.cam.th=0.7;S.cam.ph=1.0;S.sel=null;S.selSet=[];dirty=true;draw();
   var r1=cv.getBoundingClientRect(),w1=cv.clientWidth,h1=cv.clientHeight,v1=viewProj(w1,h1),good=0,det=[];
   [['pointer','touch'],['pointer','mouse']].forEach(function(md){
    [1,2,0].forEach(function(ix2){var nd2=S.nodes[ix2],sp=toScreen(worldPosOf(nd2),w1,h1,v1);S.sel=S.nodes[(ix2+1)%3].id;LASTTAP=null;
     var f=function(ty){cv.dispatchEvent(new PointerEvent(ty,{pointerId:77,clientX:r1.left+sp[0],clientY:r1.top+sp[1],bubbles:true,pointerType:md[1]}));};
     f('pointerdown');f('pointerup');
     if(S.sel===nd2.id)good++;else det.push(md[1]+':'+nd2.type+'->'+S.sel);});});
   ok('tap-picks-each-default',good===6,'good='+good+' '+det.join(','));
   S.sel=null;ok('focus-no-selection-toast',!selNode()&&(function(){toastEl&&(toastEl.textContent='');$('btnFrame').click();return !!toastEl&&/تركيز/.test(toastEl.textContent);})());
   S.nodes=keepN;S.sel=keepSel;S.selSet=keepSS;S.cam.t=keepCam.t;S.cam.d=keepCam.d;S.cam.th=keepCam.th;S.cam.ph=keepCam.ph;LASTPT=keepLT;CAMTW=null;LASTTAP=null;dirty=true;})();
  (function(){var keepN=S.nodes,keepSel=S.sel,keepSS=S.selSet,d0=PLAY.dur,e0=PLAY.ease,l0=PLAY.loop;
   S.nodes=[{id:'ap1',type:'sphere',name:'اختبار',pos:[2,0.5,0],rot:[0,0,0],scale:[1,1,1],visible:true,mat:{color:'#4f8fdd',metal:0.1,rough:0.55}}];
   var nd=S.nodes[0];S.sel=nd.id;S.selSet=[nd.id];var bad=[];
   animPreset('spin',true);
   if(!(nd.anim.rot.length===2&&Math.abs(nd.anim.rot[1].v[1]-Math.PI*2)<1e-6&&PLAY.dur===3))bad.push('spin');
   animPreset('bounce',true);var bp=nd.anim.pos;
   if(!(bp.length>=5&&Math.abs(bp[bp.length-1].v[1]-0.5)<1e-9&&bp[1].v[1]>1.5&&Math.abs(bp[bp.length-1].t-2)<1e-9))bad.push('bounce');
   animPreset('orbit',true);var op=nd.anim.pos,R=Math.hypot(2,0),okR=op.length===9;
   op.forEach(function(k){if(Math.abs(Math.hypot(k.v[0],k.v[2])-R)>1e-6)okR=false;});
   if(!(okR&&Math.abs(op[0].v[0]-2)<1e-6&&Math.abs(op[8].v[0]-2)<1e-6))bad.push('orbit');
   animPreset('fade',true);animSeek(PLAY.dur/2);var mid=nd.mat.alpha;animSeek(0);var a0=nd.mat.alpha;
   if(!(mid<0.2&&a0>0.99&&tlTimes('obj').some(function(t){return Math.abs(t-PLAY.dur/2)<0.01;})))bad.push('fade '+mid+' '+a0);
   var ser=serialize().nodes[0];if(!(ser.anim&&ser.anim.alpha&&ser.anim.alpha.length===3))bad.push('serialize');
   ok('anim-presets',bad.length===0,bad.join(','));
   ok('quick-video-wiring',!!$('btnQuickVideo')&&hasAnyAnim()&&typeof quickVideo==='function');
   S.sel=null;toastEl&&(toastEl.textContent='');var rr=animPreset('spin');
   ok('anim-preset-needs-selection',rr===false&&/حدّد/.test(toastEl.textContent));
   var clr=$('anim-clear');S.sel=nd.id;clr.click();
   ok('anim-clear',!nd.anim&&nd.mat.alpha===1&&!hasAnyAnim());
   S.nodes=keepN;S.sel=keepSel;S.selSet=keepSS;PLAY.dur=d0;$('anDur').value=d0;PLAY.ease=e0;$('anEase').value=e0;PLAY.loop=l0;PLAY.t=0;
   animStop();dirty=true;})();
  (function(){var snap=JSON.stringify(serialize()),bad=[];
   var good=JSON.parse(snap);if(projCheck(good)!==null)bad.push('good:'+projCheck(good));
   var p1=JSON.parse(snap);p1.nodes[0].pos=[NaN,0,0];p1.nodes[0].pos=[1,'x',0];if(!projCheck(p1))bad.push('badpos');
   var p2=JSON.parse(snap);p2.kind='other';if(!projCheck(p2))bad.push('kind');
   var p3=JSON.parse(snap);p3.nodes.push(JSON.parse(JSON.stringify(p3.nodes[0])));if(!projCheck(p3))bad.push('dupid');
   var okB=projImportText('not json'),n1=S.nodes.length;
   var p4=JSON.parse(snap);p4.nodes.push({id:'zz',type:'gen',name:'x',pos:[0,0,0],rot:[0,0,0],scale:[1,1,1],gen:{code:'box at (',params:{}},mat:{color:'#fff'}});
   var r4=projImportText(JSON.stringify(p4));
   if(okB!==false||r4!==false||S.nodes.length!==n1||S.nodes.some(function(n){return n.id==='zz';}))bad.push('restore n='+S.nodes.length+'/'+n1);
   var ok5=projImportText(snap);if(!ok5||S.nodes.length!==n1)bad.push('roundtrip');
   var pc=document.createElement('canvas');S.noOverlay=true;draw();S.noOverlay=false;
   ok('project-import-export',bad.length===0,bad.join(','));
   ok('snapshot-button',!!$('btnQuickPng')&&typeof snapPng==='function'&&$('btnPNG')&&S.noOverlay===false);})();
  (function(){var keepN=S.nodes,keepSel=S.sel,keepSS=S.selSet,keepLT=LASTPT;
   var mk=function(t,p){return {id:'sp'+t,type:t,name:t,pos:p,rot:[0,0,0],scale:[1,1,1],visible:true,mat:{color:'#4f8fdd',metal:0.1,rough:0.55}};};
   S.nodes=[mk('box',[0,0.5,0]),mk('sphere',[1.6,0.5,0]),mk('cylinder',[-1.6,0.5,0])];
   S.cam.t=[0,0.55,0];S.cam.d=8.4;S.cam.th=0.7;S.cam.ph=1.0;dirty=true;draw();
   var r1=cv.getBoundingClientRect(),w1=cv.clientWidth,h1=cv.clientHeight,v1=viewProj(w1,h1),good=0,det=[];
   var ev1=function(ty,sp,id,ptype,prim){cv.dispatchEvent(new PointerEvent(ty,{pointerId:id,isPrimary:prim,clientX:r1.left+sp[0],clientY:r1.top+sp[1],bubbles:true,pointerType:ptype}));};
   [['stale-touch','mouse'],['stale-touch','touch'],['none','mouse']].forEach(function(sc,si){
    ptrs={};drag=null;
    if(sc[0]==='stale-touch')ev1('pointerdown',[10,10],90+si,'touch',true); /* pointerup never arrives */
    [0,1,2,0].forEach(function(ix2,k){var nd2=S.nodes[ix2],sp=toScreen(worldPosOf(nd2),w1,h1,v1);
     S.sel=S.nodes[(ix2+1)%3].id;S.selSet=[S.sel];LASTTAP=null;
     ev1('pointerdown',sp,1,sc[1],true);ev1('pointerup',sp,1,sc[1],true);
     if(S.sel===nd2.id)good++;else det.push(sc.join('/')+':'+nd2.type+'->'+S.sel);});});
   ok('click-other-while-selected',good===12,'good='+good+' '+det.join(','));
   ptrs={};drag=null;
   S.nodes=keepN;S.sel=keepSel;S.selSet=keepSS;LASTPT=keepLT;LASTTAP=null;dirty=true;})();
  (function(){var backup=JSON.stringify(serialize()),bad=[],cnt=0;
   var strip=function(){var o=serialize();delete o.cam;return JSON.stringify(o);};
   var fire=function(el,v){el.value=v;el.dispatchEvent(new Event('input',{bubbles:true}));el.dispatchEvent(new Event('change',{bubbles:true}));};
   var acts=[
    ['move-input',function(){fire($('prPX'),'3.5');}],
    ['mat-alpha',function(){fire($('mtAlpha'),'40');}],
    ['mat-color',function(){fire($('mtColor'),'#336699');}],
    ['rename',function(){fire($('prName'),'اسم جديد');}],
    ['add-spot',function(){$('btnAddSpot').click();}],
    ['add-point',function(){$('btnAddPoint').click();}],
    ['light-intensity',function(){var r=$('lightList').querySelector('input[type=range]');if(r)fire(r,String(Math.min(+r.max,+r.value+17)));}],
    ['shadow-toggle',function(){$('btnShadow').click();}],
    ['bg-color',function(){fire($('bgCol'),'#223355');}],
    ['duplicate',function(){$('btnDup').click();}],
    ['mirror',function(){$('btnMirX').click();}],
    ['array',function(){$('arrN').value='3';$('arrGap').value='1.5';$('btnArr').click();}],
    ['anim-preset',function(){animPreset('bounce',true);}],
    ['anim-key',function(){animSeek(1);var n=selNode();n.pos=[n.pos[0]+1,n.pos[1],n.pos[2]];animAddKey(n);}],
    ['cam-key',function(){$('camKey').click();}],
    ['cam-view-save',function(){$('camSave').click();}],
    ['library-insert',function(){libInsert('cup');}],
    ['delete',function(){$('btnDel').click();}]];
   acts.forEach(function(a){try{
    S.sel=S.nodes[0].id;S.selSet=[S.sel];animStop();PLAY.t=0;
    var A=strip(),n0=HIST.length;a[1]();var B=strip();
    if(A===B){bad.push(a[0]+':noop');return;}
    undo();var C=strip();redo();var D=strip();
    if(C!==A)bad.push(a[0]+':undo');else if(D!==B)bad.push(a[0]+':redo');else cnt++;
   }catch(e){bad.push(a[0]+':'+e.message);}});
   ok('undo-coverage',bad.length===0&&cnt===acts.length,cnt+'/'+acts.length+' '+bad.join(','));
   try{applyProject(JSON.parse(backup),{cam:true});}catch(e){}HIST=[JSON.stringify(serialize())];HI=0;histUI();})();
  (function(){var keepH=HIST,keepI=HI;var big=new Array(1000001).join('x');
   HIST=[];HI=-1;for(var i=0;i<40;i++){HIST.push(big);}HI=HIST.length-1;commit();
   var tot=0;HIST.forEach(function(s){tot+=s.length;});
   ok('history-memory-cap',HIST.length<=26&&HIST.length>=2&&HI===HIST.length-1&&tot<=HIST_BYTES+1100000,'n='+HIST.length+' mb='+(tot/1e6).toFixed(1));
   HIST=keepH;HI=keepI;})();
  (function(){var bad=[];['brick','wood','tiles','checker'].forEach(function(k){
    var c=patternCanvas(k,'#4f8fdd'),d=c.getContext('2d').getImageData(0,0,128,128).data,mn=255,mx=0;
    for(var i=0;i<d.length;i+=4){mn=Math.min(mn,d[i]);mx=Math.max(mx,d[i]);}
    if(!(c.width===128&&mx-mn>25))bad.push(k+':'+(mx-mn));});
   var sel=$('mtPat'),has=['brick','wood','tiles'].every(function(k){return [].some.call(sel.options,function(o){return o.value===k;});});
   if(!has)bad.push('options');
   var keepN=S.nodes,keepSel=S.sel;S.nodes=[{id:'tx1',type:'box',name:'t',pos:[0,0.5,0],rot:[0,0,0],scale:[1,1,1],visible:true,mat:{color:'#4f8fdd',metal:0.1,rough:0.55}}];S.sel='tx1';refreshPanels();
   sel.value='brick';sel.dispatchEvent(new Event('change'));var nb=S.nodes[0];
   if(nb.mat.pat!=='brick'||nb.mat.color==='#4f8fdd')bad.push('apply');
   ['wood','tiles'].forEach(function(k){sel.value=k;sel.dispatchEvent(new Event('change'));dirty=true;draw();if(gl.getError()!==0)bad.push('gl-'+k);if(!nodeTexture(S.nodes[0]))bad.push('tex-'+k);});
   var rt=JSON.parse(JSON.stringify(serialize())).nodes[0].mat.pat;if(rt!=='tiles')bad.push('roundtrip');
   S.nodes=keepN;S.sel=keepSel;refreshPanels();dirty=true;
   ok('texture-presets',bad.length===0,bad.join(','));})();
  (function(){var backup=JSON.stringify(serialize()),bad=[],res=[];
   S.nodes=[];S.sel=null;nextId=1;addNode('box',true);S.sel=S.nodes[0].id;S.selSet=[S.sel];commit();
   var A=JSON.stringify(serialize().nodes.map(function(n){return n.id+n.type;}));
   TEMPLATES.forEach(function(T){
    var ok1=tplApply(T.k),nn=S.nodes.length,tr=sceneTris();resize();draw();var ge=gl.getError();
    var rt=JSON.parse(JSON.stringify(serialize()));var cnt=rt.nodes.length;
    if(!ok1||nn<4||tr<=0||tr>TRI_MAX||ge!==0||S.lights.length<1)bad.push(T.k+':'+ok1+' n='+nn+' t='+tr+' gl='+ge);
    applyProject(rt,{cam:false});if(S.nodes.filter(function(n){return !n.genChild;}).length!==cnt)bad.push(T.k+':reload');
    if(!S.nodes.some(function(n){return n.genMesh&&nodeTris(n)>0;}))bad.push(T.k+':nogen');
    res.push(T.k+'='+nn+'/'+tr);
    undo();var B=JSON.stringify(serialize().nodes.map(function(n){return n.id+n.type;}));
    if(B!==A)bad.push(T.k+':undo');});
   ok('scene-templates',bad.length===0&&TEMPLATES.length===3,res.join(' ')+' '+bad.join(','));
   try{applyProject(JSON.parse(backup),{cam:true});}catch(e){}HIST=[JSON.stringify(serialize())];HI=0;histUI();})();
  (function(){var keepN=S.nodes,keepSel=S.sel,keepSS=S.selSet,keepM=S.multi,bad=[];
   var mk=function(id,t,p,s,r){return {id:id,type:t,name:id,pos:p,rot:r||[0,0,0],scale:s||[1,1,1],visible:true,mat:{color:'#4f8fdd',metal:0.1,rough:0.55}};};
   S.nodes=[mk('a','box',[0,3,0]),mk('b','box',[4,1,2],[2,2,2]),mk('c','box',[7,5,-3],[1,1,1],[0,0,0.785]),mk('d','sphere',[1,1,1])];
   S.multi=false;S.sel='a';S.selSet=['a'];HIST=[JSON.stringify(serialize())];HI=0;
   alFloor();var bA=nodeAABB(S.nodes[0]);if(Math.abs(bA.mn[1])>1e-4)bad.push('floor '+bA.mn[1]);
   if(HIST.length!==2)bad.push('floor-undo-steps '+HIST.length);
   S.sel='c';S.selSet=['c'];alFloor();var bC=nodeAABB(S.nodes[2]);if(Math.abs(bC.mn[1])>1e-3)bad.push('floor-rot '+bC.mn[1]);
   S.multi=true;S.sel='a';S.selSet=['a','b','c'];
   alAlign(0,'min');var xs=['a','b','c'].map(function(i){return nodeAABB(nodeById(i)).mn[0];});
   if(Math.max.apply(null,xs)-Math.min.apply(null,xs)>1e-3)bad.push('align-min '+xs.join('/'));
   S.nodes[1].pos[2]=5;S.nodes[2].pos[2]=-4;S.nodes[0].pos[2]=0;
   alDistribute(2);var zs=['c','a','b'].map(function(i){var b=nodeAABB(nodeById(i));return (b.mn[2]+b.mx[2])/2;});
   if(Math.abs((zs[1]-zs[0])-(zs[2]-zs[1]))>1e-3)bad.push('distribute '+zs.join('/'));
   alCenter();var all=['a','b','c'].map(function(i){return nodeAABB(nodeById(i));});
   var cx=(Math.min.apply(null,all.map(function(b){return b.mn[0];}))+Math.max.apply(null,all.map(function(b){return b.mx[0];})))/2;
   if(Math.abs(cx)>1e-3)bad.push('center '+cx);
   var h0=HIST.length;undo();if(HI!==h0-2)bad.push('undo');
   S.nodes[3].parent='a';S.selSet=['d'];S.sel='d';var p0=S.nodes[3].pos.slice();alFloor();
   if(S.nodes[3].pos.join()!==p0.join())bad.push('child-skipped');
   ok('align-tools',bad.length===0,bad.join(','));
   S.nodes=keepN;S.sel=keepSel;S.selSet=keepSS;S.multi=keepM;HIST=[JSON.stringify(serialize())];HI=0;histUI();dirty=true;})();
  (function(){var keepL=S.lights,keepSh=S.shadow,keepFast=S.fast,keepN=S.nodes,keepSel=S.sel,keepCam={t:S.cam.t.slice(),d:S.cam.d,th:S.cam.th,ph:S.cam.ph},bad=[],ncase=0;
   S.nodes=[{id:'q1',type:'box',name:'q1',pos:[0,0.5,0],rot:[0,0,0],scale:[1,1,1],visible:true,mat:{color:'#ffffff',metal:0.1,rough:0.55}},
    {id:'q2',type:'sphere',name:'q2',pos:[1.6,0.5,0],rot:[0,0,0],scale:[1,1,1],visible:true,mat:{color:'#ffffff',metal:0.1,rough:0.55}}];
   S.cam.t=[0.8,0.5,0];S.cam.d=7;S.cam.th=0.7;S.cam.ph=1.0;S.bg='#000000';
   var D=function(d,i){return {id:'x'+Math.random(),type:'dir',dir:d,pos:[2,3,2],col:'#ffffff',i:i==null?1:i};};
   var cases={
    'three-dir':[D([-0.6,-1,-0.45]),D([0.5,-1,0.3]),D([0,-1,0])],
    'three-dir-same':[D([-0.6,-1,-0.45]),D([-0.6,-1,-0.45]),D([-0.6,-1,-0.45])],
    'vertical':[D([0,-1,0]),D([0,-1,0])],
    'zero-dir':[D([0,0,0]),D([-0.6,-1,-0.45])],
    'upward':[D([0,1,0]),D([-0.6,-1,-0.45])],
    'dir-dir-spot':[D([-0.6,-1,-0.45]),D([0.4,-1,0.4]),{id:'s',type:'spot',pos:[0,4.5,2.5],dir:[0,-1,-0.55],ang:32,pen:0.35,col:'#fff2d6',i:2.2}],
    'dir-point-dir':[D([-0.6,-1,-0.45]),{id:'p',type:'point',pos:[2,2.5,2],col:'#ffd9a0',i:1.2},D([0.3,-1,-0.7],0.5)]};
   var w0=cv.clientWidth,h0=cv.clientHeight;
   if(w0>0)Object.keys(cases).forEach(function(name){[[false,false],[true,false],[true,true],[false,true]].forEach(function(f){
    S.lights=cases[name].map(function(l){return JSON.parse(JSON.stringify(l));});S.shadow=f[0];S.fast=f[1];
    try{dirty=true;resize();draw();var ge=gl.getError();
     var W=cv.width,H=cv.height,px=new Uint8Array(W*H*4);gl.readPixels(0,0,W,H,gl.RGBA,gl.UNSIGNED_BYTE,px);
     var lit=0;for(var i=0;i<px.length;i+=4*7){if(px[i]+px[i+1]+px[i+2]>30)lit++;}
     ncase++;
     if(ge!==0)bad.push(name+'/'+f.join('')+':gl'+ge);
     else if(lit<20)bad.push(name+'/'+f.join('')+':black'+lit);
    }catch(e){bad.push(name+':'+e.message);}});});
   /* UI path: add 3 directional lights through the real button, then render */
   S.lights=[];S.shadow=true;S.fast=false;for(var k=0;k<4;k++)$('btnAddDir').click();
   if(S.lights.length!==3)bad.push('ui-cap '+S.lights.length);
   dirty=true;resize();draw();if(gl.getError()!==0)bad.push('ui-gl');
   ok('multi-dir-light-render',bad.length===0&&(w0===0||ncase===28),'cases='+ncase+' '+bad.join(','));
   S.lights=keepL;S.shadow=keepSh;S.fast=keepFast;S.nodes=keepN;S.sel=keepSel;S.cam.t=keepCam.t;S.cam.d=keepCam.d;S.cam.th=keepCam.th;S.cam.ph=keepCam.ph;S.bg='#070c15';
   HIST=[JSON.stringify(serialize())];HI=0;histUI();dirty=true;})();
  ok('export-warn',exportWarn(1000,1000)===''&&exportWarn(50000,1000).indexOf('تنبيه')===0&&exportWarn(10,40*1048576).indexOf('ميغابايت')>0&&exportWarn(50000,40*1048576).indexOf(' و ')>0,'');
  (function(){var bad=[],ks=S.snap,k0=SNAP,a0=SNAP_ANG,kn=S.nodes,ksel=S.sel,kss=S.selSet,kt=S_tool;
   S.nodes=[{id:'sn1',type:'box',name:'sn1',pos:[0,0.5,0],rot:[0,0,0],scale:[1,1,1],visible:true,mat:{color:'#ffffff',metal:0.1,rough:0.55}}];
   S.sel='sn1';S.selSet=['sn1'];S.snap=true;SNAP=0.25;SNAP_ANG=15;
   var w=cv.clientWidth,h=cv.clientHeight;
   if(w>0){var v=viewProj(w,h),n0=S.nodes[0];
    var mk=function(axis,sx,sy){return {node:n0,axis:axis,anchor:[0,0.5,0],pos0:[0,0.5,0],start:{x:sx,y:sy},vp0:v,
     group:[{n:n0,pos:[0,0.5,0],w0:[0,0.5,0],rot:[0,0,0],scale:[1,1,1],ipw:null,iprm:null}]};};
    S_tool='rotate';n0.rot=[0,0,0];drag=mk(1,w*0.5+60,h*0.5+10);gizmoDrag({x:w*0.5-20,y:h*0.5+50});
    var st=SNAP_ANG*Math.PI/180,rr=n0.rot[1]/st;
    if(Math.abs(rr-Math.round(rr))>1e-6||Math.abs(n0.rot[1])<1e-9)bad.push('rot:'+n0.rot[1]);
    S_tool='scale';n0.scale=[1,1,1];drag=mk(0,w*0.5+40,h*0.5);gizmoDrag({x:w*0.5+97,y:h*0.5});
    var sc=n0.scale[0]/SNAP_SC();if(Math.abs(sc-Math.round(sc))>1e-6)bad.push('scl:'+n0.scale[0]);
    drag=null;}
   var snapOk=Math.abs(snapVec([0.37,0.62,-0.1])[0]-0.25)<1e-9&&Math.abs(snapVec([0.37,0.62,-0.1])[1]-0.5)<1e-9;
   if(!snapOk)bad.push('vec');
   if(SNAP_SC()!==0.25)bad.push('sc');SNAP=1;if(SNAP_SC()!==0.5)bad.push('sc1');SNAP=0.1;if(SNAP_SC()!==0.1)bad.push('sc01');
   var sel=$('snapStep');sel.value='1';sel.dispatchEvent(new Event('change'));if(SNAP!==1)bad.push('selstep');
   var sa=$('snapAng');sa.value='45';sa.dispatchEvent(new Event('change'));if(SNAP_ANG!==45)bad.push('selang');
   ok('snap-steps',bad.length===0,bad.join(','));
   S.snap=ks;SNAP=k0;SNAP_ANG=a0;sel.value=String(k0);sa.value=String(a0);S.nodes=kn;S.sel=ksel;S.selSet=kss;S_tool=kt;})();
  (function(){var keep=JSON.stringify(serialize()),kSel=S.sel,kSS=S.selSet.slice(),kT=PLAY.t,kNid=nextId,kEd=S.editing,bad=[],w0=cv.clientWidth,hist0=HIST.slice(),hi0=HI;
   var olds={
    v0:{nodes:[{id:'n1',type:'box',name:'مكعب'},{id:'n2',type:'sphere',name:'كرة',pos:[2,0.5,0]}]},
    v0light:{nodes:[{id:'n1',type:'cylinder',pos:[0,0.5,0],rot:[0,0.5,0],scale:[1,2,1]}],light:{dir:[-0.5,-1,-0.4],i:1.1},cam:{d:8}},
    nocam:{nodes:[{id:'a',type:'plane',scale:[4,1,4],mat:{color:'#335577'}}],lights:[{id:'L1',type:'dir',dir:[0,-1,0],col:'#ffffff',i:1}],bg:'#101820'},
    noprops:{nodes:[{id:'z1',type:'box',mat:{color:'#ff0000'},visible:false},{id:'z2',type:'box',parent:'z1',pos:[1,0,0]}],nextId:3},
    empty:{nodes:[]},
    lightsOdd:{nodes:[{id:'q',type:'box'}],lights:[{id:'L1',type:'spot',pos:[0,4,0]},{id:'L2',type:'point'},{id:'L3',type:'dir'}]},
    keys:{nodes:[{id:'k1',type:'box',anim:{pos:[{t:0,v:[0,0.5,0]},{t:1,v:[1,0.5,0]}]}},{id:'k2',type:'box',anim:'junk'}],animDur:2,animEase:'inOut',camViews:[],camTrack:[]}};
   var n=0;
   Object.keys(olds).forEach(function(k){
    try{applyProject(JSON.parse(JSON.stringify(olds[k])));
     if(S.nodes.length!==olds[k].nodes.length)bad.push(k+':count');if(k==='keys'){PLAY.t=0.5;animTick(performance.now());refreshAnimUI();}
     if(!(S.lights&&Array.isArray(S.lights)))bad.push(k+':lights');
     S.nodes.forEach(function(nd){if(!Array.isArray(nd.pos)||!Array.isArray(nd.rot)||!Array.isArray(nd.scale)||!nd.mat)bad.push(k+':defaults');});
     if(!isFinite(S.cam.d)||!isFinite(S.cam.th)||!isFinite(S.cam.ph))bad.push(k+':cam');
     var j=JSON.stringify(serialize());JSON.parse(j);
     if(w0>0){dirty=true;resize();draw();if(gl.getError()!==0)bad.push(k+':gl');
      if(S.nodes.length){var t=exportWarn(sceneTris(),1);glbValidate(buildGLB());}}
     n++;}catch(e){bad.push(k+':'+e.message);}});
   ok('old-save-compat',bad.length===0&&n===7,'n='+n+' '+bad.join(','));
   applyProject(JSON.parse(keep),{cam:true,keepSel:true});S.sel=kSel;S.selSet=kSS;PLAY.t=kT;nextId=kNid;HIST=hist0;HI=hi0;histUI();dirty=true;})();
  (function(){var kn=S.nodes,ks=S.sel,kss=S.selSet,km=S.multi,bad=[];
   var bx=function(id,x,sc){return {id:id,type:'box',name:id,pos:[x,0.5,0],rot:[0,0,0],scale:sc||[1,1,1],visible:true,mat:{color:'#fff',metal:0.1,rough:0.5}};};
   S.nodes=[bx('m1',0,[2,1,3]),bx('m2',5,[1,1,1]),bx('m3',0,[1,1,1])];S.nodes[2].pos=[0,0.5,40];
   S.multi=false;S.sel='m1';S.selSet=['m1'];
   var m=measureInfo();
   if(!m||Math.abs(m.size[0]-2)>1e-6||Math.abs(m.size[1]-1)>1e-6||Math.abs(m.size[2]-3)>1e-6)bad.push('size:'+(m&&m.size));
   S.nodes[0].rot=[0,Math.PI/2,0];m=measureInfo();if(Math.abs(m.size[0]-3)>1e-6||Math.abs(m.size[2]-2)>1e-6)bad.push('rot:'+m.size);
   S.nodes[0].rot=[0,0,0];
   S.multi=true;S.selSet=['m1','m2'];m=measureInfo();
   if(Math.abs(m.dist-5)>1e-6)bad.push('dist:'+m.dist);
   if(Math.abs(m.gap-3.5)>1e-6)bad.push('gap:'+m.gap);
   refreshMeasure();if($('measureOut').textContent.indexOf('٣٫٥')>=0||$('measureOut').textContent.indexOf('3.5')<0)bad.push('text:'+$('measureOut').textContent);
   S.sel=null;S.selSet=[];refreshMeasure();if(measureInfo()!==null)bad.push('none');
   ok('measure-readout',bad.length===0,bad.join(' | '));
   S.nodes=kn;S.sel=ks;S.selSet=kss;S.multi=km;refreshPanels();})();
  (function(){var bad=[],kh=HIST.slice(),khi=HI,kn=S.nodes,ks=S.sel,kss=S.selSet;
   var key=function(k,sh,tg){var ev=new KeyboardEvent('keydown',{key:k,ctrlKey:true,shiftKey:!!sh,bubbles:true,cancelable:true});(tg||window).dispatchEvent(ev);return ev;};
   var s0=JSON.stringify(serialize());HIST=[s0];HI=0;
   for(var i=0;i<4;i++){S.nodes[0].pos=[i+1,0.5,0];commit();}
   if(HI!==4)bad.push('setup:'+HI);
   key('z');if(HI!==3)bad.push('undo-once:'+HI);
   key('z');if(HI!==2)bad.push('undo-twice:'+HI);
   key('y');if(HI!==3)bad.push('redo-y:'+HI);
   key('z',true);if(HI!==4)bad.push('redo-shiftz:'+HI);
   var ta=document.createElement('textarea');document.body.appendChild(ta);
   var e2=key('z',false,ta);if(HI!==4||e2.defaultPrevented)bad.push('textarea-hijacked:'+HI);
   ta.remove();
   for(var j=0;j<12;j++)key('z');if(HI!==0)bad.push('undo-floor:'+HI);
   for(var j2=0;j2<12;j2++)key('y');if(HI!==4)bad.push('redo-ceil:'+HI);
   /* new action after undo drops the redo branch */
   key('z');key('z');S.nodes[0].pos=[9,0.5,0];commit();if(HI!==3||HIST.length!==4)bad.push('branch:'+HI+'/'+HIST.length);
   key('y');if(HI!==3)bad.push('redo-after-branch:'+HI);
   ok('undo-keys',bad.length===0,bad.join(','));
   applyProject(JSON.parse(s0),{cam:true,keepSel:true});HIST=kh;HI=khi;histUI();S.sel=ks;S.selSet=kss;dirty=true;})();
  (function(){var keepP=JSON.stringify(serialize()),ks=S.sel,kss=S.selSet,bad=[],kh=HIST.slice(),khi=HI;
   var on=function(){return $('emptyHint').className==='on';};
   S.nodes=[];S.sel=null;S.selSet=[];refreshPanels();if(!on())bad.push('empty-not-shown');
   var vis=getComputedStyle($('emptyHint')).display;if(cv.clientWidth>0&&vis==='none')bad.push('display');
   $('ehBox').click();if(S.nodes.length!==1||on())bad.push('add-box:'+S.nodes.length);
   S.nodes=[];S.sel=null;S.selSet=[];refreshPanels();$('ehRoom').click();if(S.nodes.length<4||on())bad.push('room:'+S.nodes.length);
   ok('empty-hint',bad.length===0,bad.join(','));
   applyProject(JSON.parse(keepP),{cam:true,keepSel:true});S.sel=ks;S.selSet=kss;HIST=kh;HI=khi;histUI();refreshPanels();dirty=true;})();
  (function(){var kc={t:S.cam.t.slice(),d:S.cam.d,th:S.cam.th,ph:S.cam.ph},kn=S.nodes,bad=[],kw=CAMTW;
   var bx=function(id,x){return {id:id,type:'box',name:id,pos:[x,0.5,0],rot:[0,0,0],scale:[1,1,1],visible:true,mat:{color:'#fff',metal:0.1,rough:0.5}};};
   S.nodes=[bx('f1',-12),bx('f2',12)];S.cam.t=[50,0,50];S.cam.d=2;S.cam.th=2.2;S.cam.ph=0.5;CAMTW=null;
   $('btnFrameAll').click();
   if(!CAMTW)bad.push('no-tween');else{
    if(Math.abs(CAMTW.b.t[0])>1.5||CAMTW.b.d<12/Math.tan(S.cam.fov/2)*0.8)bad.push('frame:'+CAMTW.b.t[0]+'/'+CAMTW.b.d);
    if(Math.abs(CAMTW.b.ph-0.5)>1e-6)bad.push('kept-angle');}
   CAMTW=null;$('btnResetView').click();
   if(!CAMTW||Math.abs(CAMTW.b.ph-1.0)>1e-6||Math.abs(angNear(0.7,0)-CAMTW.b.th)>0.01&&Math.abs(CAMTW.b.th-0.7)>0.01)bad.push('reset:'+(CAMTW&&CAMTW.b.th));
   S.nodes=[];CAMTW=null;$('btnFrameAll').click();if(CAMTW)bad.push('empty-tween');
   ok('frame-all-reset',bad.length===0,bad.join(','));
   S.nodes=kn;S.cam.t=kc.t;S.cam.d=kc.d;S.cam.th=kc.th;S.cam.ph=kc.ph;CAMTW=kw;dirty=true;})();
  (function(){var bad=[],o=$('options'),m=$('btnMore'),was=o.classList.contains('more');
   o.classList.remove('more');m.setAttribute('aria-expanded','false');
   ['btnMulti','btnFast','btnGrid','btnSnap'].forEach(function(id){if(!$(id)||$('optsMore').contains($(id))===false)bad.push('missing:'+id);});
   if(window.innerWidth<=520){
    if($('btnMulti').getClientRects().length>0)bad.push('not-hidden');
    m.click();if(!o.classList.contains('more')||m.getAttribute('aria-expanded')!=='true'||$('btnMulti').getClientRects().length===0)bad.push('not-shown');
    revealMore();var orr=o.getBoundingClientRect(),vis=['btnMulti','btnFast','btnGrid','btnSnap'].every(function(id){var r=$(id).getBoundingClientRect();return r.left>=orr.left-1&&r.right<=orr.right+1;});
    if(!vis)bad.push('not-revealed');
    m.click();if(o.classList.contains('more'))bad.push('not-closed');}
   else{if(getComputedStyle(m).display!=='none'||getComputedStyle($('btnMulti')).display==='none')bad.push('desktop');}
   /* hidden toggles still work for shortcuts and tests */
   var g0=S.grid;$('btnGrid').click();if(S.grid===g0)bad.push('grid-click');$('btnGrid').click();
   ok('more-menu',bad.length===0,bad.join(','));
   o.classList.toggle('more',was);m.setAttribute('aria-expanded',was?'true':'false');})();
  (function(){var bad=[],km=S.multi;
   if(S.multi)$('btnMulti').click();
   syncMulti();if($('alMulti').textContent.indexOf('متوقف')<0)bad.push('off-text');
   $('alMulti').click();if(!S.multi||!$('btnMulti').classList.contains('on')||$('alMulti').textContent.indexOf('يعمل')<0||$('msMulti').textContent.indexOf('يعمل')<0)bad.push('on:'+S.multi);
   $('msMulti').click();if(S.multi||$('alMulti').textContent.indexOf('متوقف')<0)bad.push('off-again');
   $('btnMulti').click();if($('msMulti').getAttribute('aria-pressed')!=='true')bad.push('aria');$('btnMulti').click();
   ok('multi-shortcut',bad.length===0,bad.join(','));
   if(S.multi!==km)$('btnMulti').click();})();
  var libOk=0,libBad=[];
  GEN_LIB.forEach(function(m){try{S.sel=null;S.selSet=[];var n0=S.nodes.length;var nd=libInsert(m.k);
   var r=runScript(m.c,{});var tr=0;if(nd&&nd.genMesh)tr+=nd.genMesh.tris;
   S.nodes.forEach(function(n){if(n.genChild&&n.genRoot===nd.id&&n.genMesh)tr+=n.genMesh.tris;});
   if(nd&&nd.gen&&r.shapes.length>=3&&tr>0&&tr<1500&&S.nodes.length>n0&&r.params.length>=1)libOk++;
   else libBad.push(m.k+':'+tr+'/'+r.shapes.length);}catch(e){libBad.push(m.k+':'+e.message);}});
  ok('model-library',GEN_LIB.length===10&&libOk===10&&$('libGrid').children.length===10,'ok='+libOk+' bad='+libBad.join(','));
  S.sel=null;S.selSet=[];var hc0=S.nodes.length;
  ok('gen-help-panel',$('genHelpList')&&$('genHelpList').children.length===5,
   'snippets='+$('genHelpList').children.length);
  var prevCode=$('genCode').value;
  $('genHelpList').querySelector('button').click();
  ok('gen-help-insert',$('genCode').value.indexOf('box at (0, 0.5, 0)')===0&&S.nodes.length>hc0);
  var dur0=PLAY.dur;
  genAnimExample();
  var exn=selNode();
  ok('gen-code-to-motion',exn&&exn.gen&&exn.anim&&exn.anim.rot.length===2&&
   Math.abs(exn.anim.rot[0].t)<0.01&&Math.abs(exn.anim.rot[1].t-4)<0.01&&
   Math.abs(exn.anim.rot[1].v[1]-Math.PI*2)<1e-6,
   exn&&exn.anim?('keys='+exn.anim.rot.length+' t='+exn.anim.rot[1].t):'none');
  PLAY.dur=dur0;$('anDur').value=dur0;
  while(S.nodes.length>hc0){var nx=S.nodes.pop();delete G['edit:'+nx.id];}
  $('genCode').value=prevCode;dirty=true;
  /* 3g) rig / hierarchy */
  var hc1=S.nodes.length;
  var rpA={id:'n'+(nextId++),type:'grp',name:'P',pos:[1,2,3],rot:[0,0,0],scale:[1,1,1],
   visible:true,mat:{color:'#4f8fdd',metal:0,rough:1}};
  var rpB={id:'n'+(nextId++),type:'box',name:'C',pos:[1,0,0],rot:[0,0,0],scale:[1,1,1],
   visible:true,mat:{color:'#4f8fdd',metal:0,rough:1},parent:rpA.id};
  S.nodes.push(rpA);S.nodes.push(rpB);
  var wp1=worldPosOf(rpB);
  ok('rig-parent-world',Math.abs(wp1[0]-2)<1e-6&&Math.abs(wp1[1]-2)<1e-6&&Math.abs(wp1[2]-3)<1e-6,
   'w='+wp1.map(function(x){return x.toFixed(2);}));
  rpA.pos=[6,2,3];var wp2=worldPosOf(rpB);
  ok('rig-parent-moves-child',Math.abs(wp2[0]-7)<1e-6,'x='+wp2[0]);
  ok('rig-cycle-guard',setParent(rpA,rpB.id)===false&&!rpA.parent);
  var g6=runScript('group at (0, 1, 0):\n box at (1,0,0)\n sphere at (-1,0,0)\nend\nbox at (0,-1,0)');
  ok('rig-code-groups',g6.groups.length===1&&g6.shapes.length===3&&g6.shapes[0].grp===0&&
   (g6.shapes[2].grp===null||g6.shapes[2].grp===undefined),
   'g='+g6.groups.length+' s='+g6.shapes.length);
  var g7=runScript('group at (0, 2, 0):\n repeat i from 0 to 2:\n  box at (i,0,0)\n end\nend');
  ok('rig-group-repeat',g7.shapes.length===3&&g7.shapes[2].grp===0,'s='+g7.shapes.length);
  var g8=runScript('group at (0,0,0):\n group at (1,0,0):\n  box\n end\nend');
  ok('rig-group-nested',g8.groups.length===2&&g8.groups[1].parent===0&&g8.shapes[0].grp===1,
   'g='+g8.groups.length);
  if(BOOTED){var grc={id:'n'+(nextId++),type:'gen',name:'x',pos:[0,0,0],rot:[0,0,0],
   scale:[1,1,1],visible:true,mat:{color:'#4f8fdd',metal:0.1,rough:0.55},
   gen:{code:'# name: G\nbox at (0,0.5,0)\ngroup at (2,0,0):\n sphere at (0,0.5,0)\nend',params:{}}};
   S.nodes.push(grc);genRebuild(grc);uploadEdit(grc);
   var gch=S.nodes.filter(function(n){return n.genChild&&n.genRoot===grc.id;});
   ok('rig-gen-children',gch.length===1&&gch[0].parent===grc.id&&gch[0].genMesh.tris===560,
    'kids='+gch.length+(gch[0]?' tris='+gch[0].genMesh.tris:''));
   var wgc=worldPosOf(gch[0]||grc);
   ok('rig-gen-child-world',Math.abs(wgc[0]-2)<1e-6,'x='+wgc[0]);
   var glb4=buildGLB(),vr4=glbValidate(glb4);
   ok('rig-glb',vr4.indexOf('ok')===0,vr4);}
  else res.push('rig-gen-children: fail (no GL)');
  /* 3h) easing options */
  var trE=[{t:0,v:[0,0,0]},{t:1,v:[1,1,1]}];
  ok('anim-ease-in',Math.abs(animEval(trE,0.5,'easein')[0]-0.25)<1e-9);
  ok('anim-ease-out',Math.abs(animEval(trE,0.5,'easeout')[0]-0.75)<1e-9);
  /* 3i) pose library */
  ok('pose-lib',$('poseList')&&$('poseList').children.length===4,'n='+$('poseList').children.length);
  poseBounce();
  var pb=selNode();
  ok('pose-bounce',pb&&pb.name==='كرة تقفز'&&pb.anim.pos.length===5&&PLAY.dur===2&&PLAY.ease==='smooth');
  posePendulum();
  var pp2=selNode();
  var pkids=S.nodes.filter(function(n){return n.parent===pp2.id;});
  ok('pose-pendulum',pp2&&pp2.type==='grp'&&pkids.length===2&&pp2.anim.rot.length===5&&Math.abs(PLAY.dur-2.4)<1e-9,
   'kids='+pkids.length);
  poseTurntable();
  var pt2=selNode();
  ok('pose-turntable',pt2&&pt2.anim.rot.length===2&&PLAY.ease==='linear'&&PLAY.dur===3);
  while(S.nodes.length>hc1){var nx2=S.nodes.pop();delete G['edit:'+nx2.id];}
  S.sel=S.nodes.length?S.nodes[S.nodes.length-1].id:null;S.selSet=S.sel?[S.sel]:[];
  PLAY.dur=4;$('anDur').value=4;PLAY.ease='smooth';$('anEase').value='smooth';
  /* 4) GLB byte structure */
  if(BOOTED){var keep=S.nodes.slice();
   if(!S.nodes.length)addNode('box');
   var glb=buildGLB();var vr=glbValidate(glb);
   ok('glb-structure',vr.indexOf('ok')===0,vr);
   S.nodes=keep;}
  else res.push('glb-structure: fail (no GL)');
  /* 4b) exact gizmo deltas for children of transformed parents */
  if(BOOTED){
   var hc3=S.nodes.length;
   var par=addNode('box',true);par.rot=[0,Math.PI/2,0];
   var ch=addNode('box',true);setParent(ch,par.id);ch.pos=[0.5,0.2,0.1];
   var wb=worldPosOf(ch);
   var dl2=m4dir(m4invert(worldMat(par)),[1,0,0]);
   ch.pos=[ch.pos[0]+dl2[0],ch.pos[1]+dl2[1],ch.pos[2]+dl2[2]];
   var wa=worldPosOf(ch);
   ok('rig-gizmo-move-local',
    Math.abs(wa[0]-(wb[0]+1))<1e-6&&Math.abs(wa[1]-wb[1])<1e-6&&Math.abs(wa[2]-wb[2])<1e-6,
    'd='+(wa[0]-wb[0]).toFixed(4)+','+(wa[1]-wb[1]).toFixed(4)+','+(wa[2]-wb[2]).toFixed(4));
   var lrm=m4compose([0,0,0],ch.rot,[1,1,1]);
   var rwn=m4mul(m4axisAngle([0,1,0],0.5),m4mul(worldRM(par),lrm));
   ch.rot=eulerFromRM(m4mul(m4invert(worldRM(par)),rwn));
   var wr=worldRM(ch),rd=0;for(var k9=0;k9<12;k9++)rd=Math.max(rd,Math.abs(wr[k9]-rwn[k9]));
   ok('rig-rotate-local-exact',rd<1e-5,'maxdiff='+rd.toExponential(1));
   var eA=m4compose([0,0,0],[0.42,-0.73,1.11],[1,1,1]),eB=m4compose([0,0,0],eulerFromRM(eA),[1,1,1]);
   var ed=0;for(var k10=0;k10<12;k10++)ed=Math.max(ed,Math.abs(eA[k10]-eB[k10]));
   ok('euler-roundtrip',ed<1e-6,'maxdiff='+ed.toExponential(1));
   var aa=m4axisAngle([0,1,0],0.9),ab=m4compose([0,0,0],[0,0.9,0],[1,1,1]);
   var ad=0;for(var k11=0;k11<12;k11++)ad=Math.max(ad,Math.abs(aa[k11]-ab[k11]));
   ok('axis-angle-matrix',ad<1e-6);
   while(S.nodes.length>hc3){var nx3=S.nodes.pop();delete G['edit:'+nx3.id];}
   S.sel=S.nodes.length?S.nodes[S.nodes.length-1].id:null;S.selSet=S.sel?[S.sel]:[];
  }
  /* 4c) materials: UVs, generated patterns, GLB texture */
  var uvOk=true;
  [['box',gb],['sphere',gs],['cylinder',gc],['plane',gp]].forEach(function(pr3){
   var g9=GEO[pr3[0]]||pr3[1];
   if(!g9.uv||g9.uv.length!==g9.pos.length/3*2)uvOk=false;
   else for(var u9=0;u9<g9.uv.length;u9++)if(g9.uv[u9]<-0.001||g9.uv[u9]>1.001)uvOk=false;});
  ok('uv-prims',uvOk);
  var gmU=genBuild([{type:'box',pos:[0,0,0],rot:[0,0,0],size:[1,1,1]},
   {type:'sphere',pos:[1,0,0],rot:[0,0,0],size:[1,1,1]}]);
  ok('gen-uv',gmU.uv&&gmU.uv.length===gmU.pos.length/3*2,'uv='+(gmU.uv?gmU.uv.length:0));
  var pc=patternCanvas('checker','#4f8fdd');
  ok('pattern-canvas',pc.width===128&&pc.height===128&&pc.toDataURL('image/png').indexOf('data:image/png')===0);
  if(BOOTED&&S.nodes.length){
   var hc4=S.nodes.length;var tn=addNode('box',true);tn.mat.pat='checker';
   S.sel=tn.id;S.selSet=[tn.id];
   var glb2=buildGLB(),vr2=glbValidate(glb2);
   var hasTex=new TextDecoder().decode(glb2).indexOf('baseColorTexture')>=0;
   ok('tex-glb',vr2.indexOf('ok')===0&&hasTex&&vr2.indexOf('tex')>=0,vr2);
   draw();var er2=gl.getError();ok('tex-draw',er2===0,'0x'+er2.toString(16));
   matPreset('shiny');
   ok('material-preset',tn.mat.metal===1&&Math.abs(tn.mat.rough-0.15)<1e-9);
   while(S.nodes.length>hc4){var nx4=S.nodes.pop();delete G['edit:'+nx4.id];}
   S.sel=S.nodes.length?S.nodes[S.nodes.length-1].id:null;S.selSet=S.sel?[S.sel]:[];
  }else{res.push('tex-glb: fail (no GL)');res.push('tex-draw: fail (no GL)');
   res.push('material-preset: fail (no GL)');}
  /* 4d) video export sizing + turntable toggle */
  var cvw=cv.width,cvh=cv.height;
  S.expSize=[1280,720];resize();
  var qs=cv.width===1280&&cv.height===720;
  S.expSize=null;resize();
  ok('webm-quality-size',qs&&cv.width===cvw&&cv.height===cvh,'now='+cv.width+'x'+cv.height);
  $('webmTurn').classList.add('on');
  var tt=$('webmTurn').classList.contains('on');
  $('webmTurn').classList.remove('on');
  ok('webm-turn-toggle',tt&&$('webmQ').options.length===3&&!$('webmTurn').classList.contains('on'));
  /* 4e) snap, duplicate/mirror/array, walkthrough, circular path */
  ok('snap-vec',SNAP===0.5&&snapVec([0.62,1.31,-0.2]).join(',')==='0.5,1.5,0',
   snapVec([0.62,1.31,-0.2]).join(','));
  $('btnSnap').click();var sn1=S.snap;$('btnSnap').click();
  ok('snap-toggle',sn1===true&&S.snap===false);
  if(BOOTED&&S.nodes.length){
   var hc5=S.nodes.length,src=S.nodes[0];
   var kp=src.pos.slice(),kr=src.rot.slice(),ks=src.scale.slice();
   src.pos=[0.5,0.5,0];src.rot=[0,0.6,0];src.scale=[1,1,1];
   S.sel=src.id;S.selSet=[src.id];
   var made=dupSelected(null);
   ok('dup-copy',!!made&&made.length===1&&S.nodes.length===hc5+1&&made[0].id!==src.id&&
    made[0].name.indexOf('نسخة')>=0,'n='+S.nodes.length);
   S.sel=src.id;S.selSet=[src.id];
   var mm=mirrorSelected(0),mc=mm&&mm[0];
   ok('mirror-transform',!!mc&&Math.abs(mc.pos[0]+0.5)<1e-9&&Math.abs(mc.rot[1]+0.6)<1e-6&&mc.scale[0]===-1,
    mc?('rotY='+mc.rot[1].toFixed(3)+' sx='+mc.scale[0]):'none');
   S.sel=src.id;S.selSet=[src.id];
   $('arrN').value='3';$('arrGap').value='1.5';$('arrAxis').value='0';
   var b4=S.nodes.length;arraySelected();
   var arr=S.nodes.slice(-2);
   ok('array-count',S.nodes.length===b4+2&&Math.abs(arr[1].pos[0]-arr[0].pos[0]-1.5)<1e-9,
    'n='+(S.nodes.length-b4));
   var gp=addNode('grp',true),gch=addNode('box',true);setParent(gch,gp.id);
   S.sel=gp.id;S.selSet=[gp.id];
   var gd=dupSelected(null),ng=gd&&gd[0];
   var nkids=ng?S.nodes.filter(function(n){return n.parent===ng.id;}):[];
   ok('dup-group-tree',!!ng&&nkids.length===1&&nkids[0].id!==gch.id,'kids='+nkids.length);
   while(S.nodes.length>hc5){var nx5=S.nodes.pop();delete G['edit:'+nx5.id];}
   src.pos=kp;src.rot=kr;src.scale=ks;
   S.sel=src.id;S.selSet=[src.id];
  }else{res.push('dup-copy: fail (no GL)');res.push('mirror-transform: fail (no GL)');
   res.push('array-count: fail (no GL)');}
  var wk0=null;try{wk0=localStorage.getItem(WALK_KEY);}catch(e){}
  ok('walk-steps',WALK_STEPS.length===4&&!!$('walk')&&!!$('walkStep'));
  walkShow(0);var w1=$('walkStep').textContent;walkShow(2);var w3=$('walkStep').textContent;
  walkClose();
  ok('walk-flow',w1.indexOf('1')>=0&&w3.indexOf('3')>=0&&!$('walk').classList.contains('on'),
   w1+' / '+w3);
  try{if(wk0===null)localStorage.removeItem(WALK_KEY);else localStorage.setItem(WALK_KEY,wk0);}catch(e){}
  var hc6=S.nodes.length;
  posePathCircle();var pth=selNode();
  ok('path-circle',!!pth&&pth.anim&&pth.anim.pos.length===5&&Math.abs(PLAY.dur-3)<1e-9,
   'keys='+(pth&&pth.anim&&pth.anim.pos?pth.anim.pos.length:0));
  while(S.nodes.length>hc6){var nx6=S.nodes.pop();delete G['edit:'+nx6.id];}
  S.sel=S.nodes.length?S.nodes[0].id:null;S.selSet=S.sel?[S.sel]:[];
  PLAY.dur=4;$('anDur').value=4;PLAY.ease='smooth';$('anEase').value='smooth';
  /* 4f) history reliability across the new tools */
  if(BOOTED&&S.nodes.length){
   commit();
   var h0=HIST.length,n0=S.nodes.length;
   S.sel=S.nodes[0].id;S.selSet=[S.sel];
   $('arrN').value='3';$('arrGap').value='1.2';$('arrAxis').value='0';
   arraySelected();
   ok('hist-one-step',HIST.length===h0+1,'+'+(HIST.length-h0));
   S.cam.d=12.3;
   undo();
   var undOk=(S.nodes.length===n0)&&Math.abs(S.cam.d-12.3)<1e-9;
   redo();
   ok('undo-array',undOk,'n='+S.nodes.length+' cam='+S.cam.d.toFixed(2));
   ok('redo-array',S.nodes.length===n0+2,'n='+S.nodes.length);
   undo();S.cam.d=8.4;
  }else{res.push('hist-one-step: fail (no GL)');res.push('undo-array: fail (no GL)');
   res.push('redo-array: fail (no GL)');}
  /* 4g) lock + inline rename */
  if(BOOTED&&S.nodes.length){
   var ndL=S.nodes[0];ndL.lock=true;
   var wl=cv.clientWidth,hl=cv.clientHeight;
   var sL=toScreen(worldPosOf(ndL),wl,hl,viewProj(wl,hl));
   var pkL=pickNode(sL[0],sL[1]);
   ok('lock-skip-pick',!pkL||pkL.id!==ndL.id,'picked='+(pkL?pkL.name:'none'));
   ndL.lock=false;commit();nodeById(ndL.id).lock=true;commit();
   undo();
   ok('lock-undo',!nodeById(ndL.id).lock);
   nodeById(ndL.id).lock=false;commit();
   var rn0=S.nodes[0],oldN=rn0.name;
   refreshTree();
   var row0=$('tree').children[0],nm0=row0&&row0.querySelector('.nm');
   var hadInp=false,renOk=false;
   if(nm0){nm0.dispatchEvent(new MouseEvent('dblclick',{bubbles:true}));
    var inpT=$('tree').querySelector('input.ren');hadInp=!!inpT;
    if(inpT){inpT.value='جسم مسمّى';
     inpT.dispatchEvent(new KeyboardEvent('keydown',{key:'Enter',bubbles:true}));
     renOk=nodeById(rn0.id).name==='جسم مسمّى';}}
   ok('rename-inline',hadInp&&renOk,'name='+(nodeById(rn0.id)||{}).name);
   if(renOk){nodeById(rn0.id).name=oldN;commit();}
  }else{res.push('lock-skip-pick: fail (no GL)');res.push('lock-undo: fail (no GL)');
   res.push('rename-inline: fail (no GL)');}
  /* 4h) keyboard shortcuts sheet + key switching */
  $('btnKeys').click();
  var kOn=$('keys').classList.contains('on')&&$('keysList').children.length===KEY_ROWS.length;
  keysClose();
  ok('keys-sheet',kOn,'rows='+$('keysList').children.length);
  document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'2',bubbles:true}));
  var toolOk=S_tool==='move';
  document.body.dispatchEvent(new KeyboardEvent('keydown',{key:'1',bubbles:true}));
  ok('key-tool-switch',toolOk&&S_tool==='select','tool='+S_tool);
  /* 4i) touch pass through pointer events */
  if(BOOTED&&S.nodes.length){
   S.cam.d=8.4;S.cam.th=0.7;S.cam.ph=1.0;S.cam.t=[0,0.55,0];
   var rT=cv.getBoundingClientRect(),wT=cv.clientWidth,hT=cv.clientHeight;
   function evT(type,id,x,y){cv.dispatchEvent(new PointerEvent(type,
    {pointerId:id,clientX:rT.left+x,clientY:rT.top+y,bubbles:true,pointerType:'touch'}));}
   S.sel=null;S.selSet=[];
   var thA=S.cam.th;
   evT('pointerdown',41,wT*0.15,hT*0.15);
   evT('pointermove',41,wT*0.15+70,hT*0.15+8);
   evT('pointerup',41,wT*0.15+70,hT*0.15+8);
   ok('touch-orbit',Math.abs(S.cam.th-thA)>0.2,'dth='+(S.cam.th-thA).toFixed(2));
   INERTIA=null;
   var tA=S.cam.t.slice();
   evT('pointerdown',42,wT*0.4,hT*0.4);evT('pointerdown',43,wT*0.6,hT*0.4);
   evT('pointermove',42,wT*0.5,hT*0.5);evT('pointermove',43,wT*0.7,hT*0.5);
   var tB=S.cam.t.slice();
   evT('pointerup',42,wT*0.5,hT*0.5);evT('pointerup',43,wT*0.7,hT*0.5);
   ok('touch-pan',Math.hypot(tB[0]-tA[0],tB[2]-tA[2])>0.01,
    'dt='+Math.hypot(tB[0]-tA[0],tB[2]-tA[2]).toFixed(3));
   INERTIA=null;
   var dA2=S.cam.d;
   evT('pointerdown',44,wT*0.45,hT*0.5);evT('pointerdown',45,wT*0.55,hT*0.5);
   evT('pointermove',44,wT*0.30,hT*0.5);evT('pointermove',45,wT*0.70,hT*0.5);
   var dB2=S.cam.d;
   evT('pointerup',44,wT*0.30,hT*0.5);evT('pointerup',45,wT*0.70,hT*0.5);
   ok('touch-pinch',Math.abs(dB2-dA2)>0.3,'dd='+(dB2-dA2).toFixed(2));
   INERTIA=null;
   S.cam.d=8.4;S.cam.th=0.7;S.cam.ph=1.0;S.cam.t=[0,0.55,0];
   var ndT=S.nodes[0];
   var scT=toScreen(worldPosOf(ndT),cv.clientWidth,cv.clientHeight,
    viewProj(cv.clientWidth,cv.clientHeight));
   S.sel=null;S.selSet=[];
   evT('pointerdown',46,scT[0],scT[1]);evT('pointerup',46,scT[0],scT[1]);
   ok('touch-tap-select',S.sel===ndT.id,'sel='+(S.sel||'none'));
   evT('pointerdown',47,3,cv.clientHeight-3);evT('pointerup',47,3,cv.clientHeight-3);
   ok('touch-tap-empty-deselect',S.sel===null,'sel='+(S.sel||'none'));
   INERTIA=null;
   S.sel=S.nodes[0].id;S.selSet=[S.sel];refreshTree();refreshPanels();
  }else{['touch-orbit','touch-pan','touch-pinch','touch-tap-select','touch-tap-empty-deselect']
   .forEach(function(n9){res.push(n9+': fail (no GL)');});}
  /* 4j) lights, background/ground, project round trip, svg icons */
  if(BOOTED){
   var lp0=packLights();
   ok('lights-pack',lp0.n===1&&lp0.typ[0]===0&&Math.abs(lp0.inten[0]-1.15)<1e-6,'n='+lp0.n);
   addLight('point');
   var lp1=packLights();
   ok('light-add-point',(S.lights||[]).length===2&&lp1.n===2&&lp1.typ[1]===1&&lp1.inten[1]>0,
    'n='+lp1.n);
   draw();var eL=gl.getError();
   ok('lights-draw',eL===0,'0x'+eL.toString(16));
   addLight('dir');addLight('dir');
   var nL=(S.lights||[]).length;
   S.lights=S.lights.slice(0,1);commit();refreshLights();
   ok('light-max-three',nL===3,'n='+nL);
   var ccCap=null,ccOrig=gl.clearColor.bind(gl);
   gl.clearColor=function(r,g,b,a){ccCap=[r,g,b,a];return ccOrig(r,g,b,a);};
   var bgKeep=S.bg;S.bg='#223344';draw();gl.clearColor=ccOrig;
   ok('bg-clear-color',!!ccCap&&Math.abs(ccCap[0]-0x22/255)<0.01&&
    Math.abs(ccCap[1]-0x33/255)<0.01&&Math.abs(ccCap[2]-0x44/255)<0.01,
    ccCap?ccCap.map(function(x){return Math.round(x*255);}).join(','):'none');
   S.bg=bgKeep;
   S.groundOn=true;draw();
   ok('ground-draw',gl.getError()===0);
   var g0=S.groundOn;$('btnGround').click();var g1=S.groundOn;$('btnGround').click();
   ok('ground-toggle',g1===!g0&&S.groundOn===g0,'on='+g1);
   refreshLights();
   ok('light-panel',!!$('lightList')&&$('lightList').children.length>=(S.lights||[]).length*2,
    'rows='+$('lightList').children.length);
  }else{['lights-pack','light-add-point','lights-draw','light-max-three',
   'bg-clear-color','ground-draw','ground-toggle','light-panel'].forEach(function(n8){
   res.push(n8+': fail (no GL)');});}
  if(BOOTED&&S.nodes.length){
   refreshTree();
   var rowS=$('tree').children[0];
   ok('tree-svg-icons',!!rowS&&rowS.querySelectorAll('svg').length>=2,
    'svgs='+(rowS?rowS.querySelectorAll('svg').length:0));
   var nRt=S.nodes.length;
   var ndR=S.nodes[0];ndR.lock=true;
   ndR.anim={pos:[{t:0,v:[0,0.5,0]},{t:1,v:[1,0.5,0]}],rot:[],scale:[]};
   S.lights.push({id:'L9',type:'point',pos:[1,2,1],col:'#ffcc88',i:0.9});
   S.bg='#101820';S.ground='#0b1018';
   var snapRt=JSON.parse(JSON.stringify(serialize()));
   S.nodes=[];S.lights=[];S.bg='#000000';
   applyProject(snapRt,{cam:true});
   var okRt=S.nodes.length===nRt&&!!S.nodes[0].lock&&
    !!S.nodes[0].anim&&S.nodes[0].anim.pos.length===2&&
    S.lights.length===2&&S.lights[1].type==='point'&&S.bg==='#101820';
   ok('proj-roundtrip',okRt,'n='+S.nodes.length+' lights='+S.lights.length+' bg='+S.bg);
   nodeById(S.nodes[0].id).lock=false;
   nodeById(S.nodes[0].id).anim=null;
   S.lights=S.lights.slice(0,1);S.bg='#070c15';S.ground='#04070d';
   commit();
  }else{res.push('tree-svg-icons: fail (no GL)');res.push('proj-roundtrip: fail (no GL)');}

  /* shadows + camera */
  (function(){
   var sOn=S.shadow,sm0=shadowMatrix();
   ok('shadow-fbo-complete',isGL2?!!SH.fbo:true,'size='+SH.size);
   ok('shadow-matrix',!!sm0&&sm0.vp.length===16&&sm0.vp.every(function(x){return isFinite(x);}),'idx='+(sm0&&sm0.idx));
   S.shadow=true;dirty=true;resize();draw();var e1=gl.getError();
   ok('shadow-draw',e1===0,'gl 0x'+e1.toString(16));
   var gOn=S.groundOn;S.groundOn=true;
   var bt=$('btnShadow');bt.click();var t1=S.shadow;bt.click();var t2=S.shadow;
   ok('shadow-toggle',t1===false&&t2===true&&bt.classList.contains('on'));
   var pj=JSON.parse(JSON.stringify(serialize()));ok('shadow-roundtrip',pj.shadow===true);
   S.groundOn=gOn;S.shadow=sOn;bt.classList.toggle('on',S.shadow);
   /* camera */
   var c0={t:S.cam.t.slice(),d:S.cam.d,th:S.cam.th,ph:S.cam.ph},vN=S.camViews.length,kN=S.camTrack.length;
   S.cam.th=1.2;S.cam.d=5;camSaveView();
   S.cam.th=0.1;S.cam.d=9;camRecall(S.camViews.length-1,true);
   ok('cam-view-save-recall',S.camViews.length===vN+1&&Math.abs(S.cam.th-1.2)<1e-9&&Math.abs(S.cam.d-5)<1e-9);
   var chips=document.querySelectorAll('#camViews .cvGo').length;
   ok('cam-view-ui',chips===S.camViews.length);
   S.camViews.pop();commit();refreshCamUI();
   ok('cam-angle-wrap',Math.abs(angNear(6.2,0.1)-(6.2-Math.PI*2))<1e-9&&Math.abs(angNear(-3.0,3.0)-(-3.0+Math.PI*2))<1e-9);
   (function(){S.camViews.push({name:'t',t:[0,0,0],d:6,th:6.0,ph:1});S.cam.th=0.1;camRecall(S.camViews.length-1,false);
    var w=CAMTW;var okw=w&&Math.abs(w.b.th-(6.0-Math.PI*2))<1e-9;CAMTW=null;S.camViews.pop();
    ok('cam-tween-shortest',!!okw);})();
   S.camTrack=[];var pt=PLAY.t,fl=S.camFollow;S.camFollow=true;
   S.cam.th=0;S.cam.ph=1;S.cam.d=4;PLAY.t=0;camAddKey();
   S.cam.th=2;S.cam.ph=1.4;S.cam.d=8;PLAY.t=2;camAddKey();
   var dur0=PLAY.dur,ea0=PLAY.ease;PLAY.dur=4;PLAY.ease='linear';
   camApply(1);var mid=Math.abs(S.cam.th-1)<1e-6&&Math.abs(S.cam.d-6)<1e-6&&Math.abs(S.cam.ph-1.2)<1e-6;
   animApply(0);var st=Math.abs(S.cam.th)<1e-6;
   ok('cam-track-eval',S.camTrack.length===2&&mid&&st);
   var rt=JSON.parse(JSON.stringify(serialize()));
   S.camTrack=[];S.camViews=[];applyProject(rt,{cam:false});
   ok('cam-track-roundtrip',S.camTrack.length===2&&Math.abs(S.camTrack[1].v[2]-8)<1e-9);
   S.camFollow=false;S.cam.th=0.5;animApply(1);var nf=Math.abs(S.cam.th-0.5)<1e-9;
   ok('cam-follow-off',nf);
   S.camTrack=[];S.camFollow=fl;PLAY.t=pt;PLAY.dur=dur0;PLAY.ease=ea0;
   S.cam.t=c0.t;S.cam.d=c0.d;S.cam.th=c0.th;S.cam.ph=c0.ph;
   S.camViews.length=vN;refreshCamUI();dirty=true;
  })();

  (function(){
   var n0=S.nodes.length,sel0=S.sel;
   var objTxt='# t\nv 0 0 0\nv 2 0 0\nv 2 0 2\nv 0 0 2\nv 1 3 1\nf 1 2 3 4\nf -1 1 2\n';
   var nn=importOBJ(objTxt,'اختبار');
   var okImp=nn&&nn.edit.tris===3&&S.nodes.length===n0+1&&Math.abs(nn.pos[1]-1)<1e-6;
   var txt=buildOBJ();var vN=(txt.match(/^v /gm)||[]).length,fN=(txt.match(/^f /gm)||[]).length;
   ok('obj-import',okImp,'tris='+(nn&&nn.edit.tris));
   ok('obj-export',vN>0&&fN>0&&/^o /m.test(txt)&&/^vn /m.test(txt),'v='+vN+' f='+fN);
   var back=parseOBJ(txt);ok('obj-roundtrip',back.length/9===sceneTris(),back.length/9+'/'+sceneTris());
   var bad=false;try{parseOBJ('v 0 0 0\nf 1 2 3\n');}catch(e){bad=true;}
   var bad2=false;try{parseOBJ('hello');}catch(e){bad2=true;}
   ok('obj-bad-input',bad&&bad2);
   S.nodes=S.nodes.filter(function(x){return x.id!==nn.id;});delete G['edit:'+nn.id];S.sel=sel0;S.selSet=sel0?[sel0]:[];
   dirty=true;refreshTree();refreshPanels();
  })();

  (function(){
   var nd=S.nodes[0],had=nd.anim,pt=PLAY.t;
   nd.anim={pos:[{t:0,v:[0,0,0]},{t:2,v:[1,0,0]}],rot:[{t:0,v:[0,0,0]},{t:2,v:[0,1,0]}],scale:[{t:0,v:[1,1,1]},{t:2,v:[1,1,1]}]};
   var sel0=S.sel;S.sel=nd.id;TLSIG='';tlRender();
   var kn=document.querySelectorAll('#tlObj .tlkey').length;
   tlMove('obj',2,3);
   var moved=nd.anim.pos[1].t===3&&nd.anim.rot[1].t===3&&nd.anim.scale[1].t===3;
   var tl=tlTimes('obj');
   ok('timeline-keys',kn===2&&moved&&tl.length===2&&tl[1]===3,'keys='+kn);
   var ct=S.camTrack;S.camTrack=[{t:0,v:[0,1,5,0,0,0]},{t:1,v:[1,1,5,0,0,0]}];TLSIG='';tlRender();
   ok('timeline-cam-row',document.querySelectorAll('#tlCam .tlkey').length===2);
   /* scripted drag via mouse and pointer events */
   (function(){var tabBtn=document.querySelector('nav#tabs [data-tab="anim"]');if(tabBtn)tabBtn.click();
    nd.anim={pos:[{t:0,v:[0,0,0]},{t:2,v:[1,0,0]}],rot:[{t:0,v:[0,0,0]},{t:2,v:[0,0,0]}],scale:[{t:0,v:[1,1,1]},{t:2,v:[1,1,1]}]};
    TLSIG='';tlRender();var row=$('tlObj'),rr=row.getBoundingClientRect();
    function drag(C,dn,mv,up,frac){var k=row.querySelectorAll('.tlkey')[1];if(!k)return;var r=k.getBoundingClientRect(),x=r.x+r.width/2,y=r.y+r.height/2;
     k.dispatchEvent(new C(dn,{bubbles:true,cancelable:true,clientX:x,clientY:y}));
     document.dispatchEvent(new C(mv,{bubbles:true,clientX:rr.x+rr.width*frac,clientY:y}));
     document.dispatchEvent(new C(up,{bubbles:true,clientX:rr.x+rr.width*frac,clientY:y}));}
    if(rr.width>20){drag(MouseEvent,'mousedown','mousemove','mouseup',0.75);var a1=nd.anim.pos[1].t;
     drag(window.PointerEvent||MouseEvent,'pointerdown','pointermove','pointerup',0.5);var a2=nd.anim.pos[1].t;
     ok('timeline-drag',Math.abs(a1-0.75*PLAY.dur)<0.06&&Math.abs(a2-0.5*PLAY.dur)<0.06,a1.toFixed(2)+' '+a2.toFixed(2));}
    else ok('timeline-drag',true,'skipped (hidden)');})();
   S.camTrack=ct;nd.anim=had;S.sel=sel0;PLAY.t=pt;TLSIG='';tlRender();
  })();

  (function(){
   var nd=S.nodes[0],m0=JSON.stringify(nd.mat),sel0=S.sel;S.sel=nd.id;S.selSet=[nd.id];
   var pm=$('mtPresets').querySelector('[data-mp="glass"]');pm.click();
   var gl1=nd.mat.alpha===0.35&&nd.mat.emis===0;
   $('mtPresets').querySelector('[data-mp="glow"]').click();
   var gl2=nd.mat.emis===0.85&&nd.mat.alpha===1;
   nd.mat.alpha=0.4;nd.mat.emis=0.5;dirty=true;resize();draw();var er=gl.getError();
   var rt=JSON.parse(JSON.stringify(serialize())).nodes[0].mat;
   var glb=glbValidate(buildGLB());
   ok('mat-preset-glass-glow',gl1&&gl2);
   ok('mat-alpha-draw',er===0&&rt.alpha===0.4&&rt.emis===0.5,'gl 0x'+er.toString(16));
   ok('mat-glb-alpha',glb.indexOf('ok')===0);
   nd.mat=JSON.parse(m0);S.sel=sel0;S.selSet=sel0?[sel0]:[];dirty=true;refreshPanels();
  })();

  (function(){
   var sOn=S.shadow,gOn=S.groundOn;S.shadow=true;S.groundOn=true;resize();draw();
   var r0=SH.renders;S.cam.th+=0.3;dirty=true;draw();draw();
   var cached=SH.renders===r0;
   var nd=S.nodes[0],px=nd.pos[0];nd.pos[0]=px+0.5;draw();var redo=SH.renders===r0+1;nd.pos[0]=px;draw();
   ok('shadow-cache',cached&&redo,'renders '+r0+'->'+SH.renders);
   var a0=ADAPT,fd=FDT,ld=LASTD,iv=interacting;interacting=1;LASTD=1000;FDT=60;adaptStep(1050);var down=ADAPT<a0;
   ADAPT=0.5;LASTD=2000;FDT=10;adaptStep(2012);var up=ADAPT>0.5;
   ADAPT=a0;FDT=fd;LASTD=ld;interacting=iv;resScale=1;
   ok('adaptive-res',down&&up,'down='+down+' up='+up);
   S.shadow=sOn;S.groundOn=gOn;dirty=true;
  })();

  (function(){
   var keep=S.lights,sOn=S.shadow;
   S.lights=[{id:'a',type:'dir',dir:[-0.6,-1,-0.45],col:'#ffffff',i:0.3},{id:'b',type:'spot',pos:[0,4,0],dir:[0,-1,0],ang:30,pen:0.5,col:'#ffffff',i:2}];
   var lp=packLights();
   ok('spot-pack',lp.n===2&&lp.typ[1]===2&&Math.abs(lp.cone[2]-Math.cos(30*Math.PI/180))<1e-6&&lp.cone[3]>lp.cone[2],'inner='+lp.cone[3].toFixed(3));
   S.shadow=true;resize();draw();var e2=gl.getError();
   ok('spot-draw-shadow',e2===0,'gl 0x'+e2.toString(16));
   S.lights=[{id:'s',type:'spot',pos:[0,4,0],dir:[0,-1,0],col:'#ffffff',i:1},{id:'d',type:'dir',dir:[-0.6,-1,-0.45],col:'#ffffff',i:1}];
   var sm=shadowMatrix();ok('shadow-skips-spot',!!sm&&sm.idx===1);
   var n0=S.lights.length;addLight('spot');S.lights=S.lights.slice(0,2);
   S.lights=[{id:'q',type:'spot',pos:[0,4,0],dir:[0,-1,0],col:'#ffffff',i:1}];refreshLights();
   ok('spot-ui',document.querySelectorAll('#lightList input[type=range]').length>=3&&!!$('spotAng-0')&&!!$('spotPen-0')&&!!$('lightRow-0')&&$('lightRow-0').dataset.type==='spot');
   S.shadowSoft=2;draw();var e3=gl.getError();var rt=JSON.parse(JSON.stringify(serialize()));
   ok('shadow-soft-roundtrip',e3===0&&rt.shadowSoft===2);
   S.shadowSoft=1;S.lights=keep;S.shadow=sOn;refreshLights();dirty=true;
  })();

  (function(){
   var keep=S.lights,sel0=S.selLight;
   S.lights=[{id:'a',type:'dir',dir:[-0.6,-1,-0.45],col:'#ffffff',i:1},{id:'p',type:'point',pos:[1,2,1],col:'#ffcc88',i:1},{id:'s',type:'spot',pos:[-1,3,0.5],dir:[0,-1,0],ang:30,col:'#ffffff',i:1}];
   var w=cv.clientWidth,h=cv.clientHeight,v=viewProj(w,h),sp=toScreen([1,2,1],w,h,v);
   var hit=w>0?lightHit(sp[0]+4,sp[1]-3):-1,miss=w>0?lightHit(sp[0]+200,sp[1]+200):-1;
   ok('light-marker-hit',lightMarks().length===2&&(w===0||(hit===1&&miss<0)),'hit='+hit);
   if(w>0){var d={idx:1,pos0:[1,2,1]};var sp2=toScreen([2,2,1],w,h,v);lightDragTo(d,{x:sp2[0],y:sp2[1]});
    var np=S.lights[1].pos;var bk=toScreen(np,w,h,v);ok('light-marker-drag',Math.hypot(bk[0]-sp2[0],bk[1]-sp2[1])<2&&Math.hypot(np[0]-1,np[1]-2,np[2]-1)>0.5,np.join(','));}
   else ok('light-marker-drag',true,'skipped');
   (function(){var bad=[];var dm=dirMarks();if(dm.length!==1)bad.push('count '+dm.length);
    if(w>0&&dm.length){var m0=dm[0],sp3=toScreen(m0.pos,w,h,v);
     var lh3=lightHit(sp3[0]+3,sp3[1]+2);if(lh3!==0)bad.push('hit '+lh3+' sp='+sp3.map(Math.round)+' wh='+w+'x'+h);
     var tgt=[m0.pos[0]+1.5,m0.pos[1]-0.2,m0.pos[2]-1],sp4=toScreen(tgt,w,h,v),old=S.lights[0].dir.slice();
     lightDragTo({idx:0,pos0:m0.pos.slice()},{x:sp4[0],y:sp4[1]});
     var nd3=S.lights[0].dir;if(Math.hypot(nd3[0]-old[0],nd3[1]-old[1],nd3[2]-old[2])<0.05)bad.push('nodrag');
     if(nd3[1]>-0.04)bad.push('below');
     var cc=dirCenter().c,back=dirMarks()[0].pos,toC=v3norm(v3sub(cc,back));
     if(Math.hypot(toC[0]-nd3[0],toC[1]-nd3[1],toC[2]-nd3[2])>0.05)bad.push('dirmismatch');
     S.lights[0].dir=old;}
    resize();draw();if(gl.getError()!==0)bad.push('gl');
    ok('dir-light-arrow',bad.length===0,bad.join(','));})();
   resize();draw();var e4=gl.getError();ok('light-marker-draw',e4===0,'gl 0x'+e4.toString(16));
   S.lights=keep;S.selLight=sel0;dirty=true;
  })();

  (function(){
   var tg=frameTarget(true),c0={t:S.cam.t.slice(),d:S.cam.d};
   ok('frame-target',tg.d>=1.5&&tg.d<=40&&tg.t.every(function(x){return isFinite(x);}),'d='+tg.d.toFixed(2));
   var sel0=S.sel;S.sel=S.nodes[0].id;var t1=frameTarget(false);
   var wp=worldPosOf(S.nodes[0]);ok('frame-selection',Math.hypot(t1.t[0]-wp[0],t1.t[1]-wp[1],t1.t[2]-wp[2])<1e-6);
   frameSel(false);var okTw=!!CAMTW;CAMTW=null;$('btnFrame').click();CAMTW=null;
   ok('frame-button',okTw&&!!$('btnFrame'));
   S.sel=sel0;S.cam.t=c0.t;S.cam.d=c0.d;dirty=true;
  })();
  /* 5) frame time on standard scene */
  if(BOOTED){resize();var ft0=performance.now();draw();var ft=Math.round((performance.now()-ft0)*10)/10;
   ok('frame-time',ft<100,ft+'ms (gl'+(isGL2?'2':'1')+')');
   var err=gl.getError();ok('gl-no-error',err===0,'0x'+err.toString(16));}
  else res.push('frame-time: fail (no GL)');
 }catch(e){res.push('selftest error: '+e.message);}
 function finishSelf(){
  try{if(lsKeep===null)localStorage.removeItem(LSKEY);else localStorage.setItem(LSKEY,lsKeep);}catch(e){}
  var pass=res.every(function(r){return r.indexOf('fail')<0;});
  stOut.textContent='SELFTEST '+(pass?'PASS':'FAIL')+' ('+res.length+' checks)\n'+res.join('\n');
  document.title=pass?'SELFTEST OK':'SELFTEST FAIL';}
 function webmStage(){
 /* WebM: deterministic frames via captureStream(0)+requestFrame */
 if(BOOTED&&typeof MediaRecorder!=='undefined'&&cv.captureStream&&
    ['video/webm;codecs=vp9','video/webm;codecs=vp8','video/webm'].some(function(m){try{return MediaRecorder.isTypeSupported(m);}catch(e){return false;}})){
  try{
   var stm=cv.captureStream(0),trk=stm.getVideoTracks()[0];
   var mime2=['video/webm;codecs=vp9','video/webm;codecs=vp8','video/webm']
    .filter(function(m){try{return MediaRecorder.isTypeSupported(m);}catch(e){return false;}})[0];
   var rec2=new MediaRecorder(stm,{mimeType:mime2}),ch=[];
   rec2.ondataavailable=function(e){if(e.data&&e.data.size)ch.push(e.data);};
   rec2.onstop=function(){var b=new Blob(ch,{type:'video/webm'});
    res.push('webm-record: '+(b.size>500?'ok '+b.size+'b':'fail '+b.size+'b'));finishSelf();};
   rec2.start();var wf=0;
   (function wstep(){if(wf>=8){rec2.stop();return;}
    draw();if(trk.requestFrame)trk.requestFrame();wf++;setTimeout(wstep,30);})();
  }catch(e){res.push('webm-record: fail '+e.message);finishSelf();}
 }else{res.push('webm-record: unsupported (sprite fallback active)');finishSelf();}
 }
 /* orbit inertia: fling keeps camera moving after release (clock stubbed for determinism) */
 if(BOOTED){
  var rI=cv.getBoundingClientRect(),vwI=cv.clientWidth,vhI=cv.clientHeight;
  var fireI=function(type,x,y){cv.dispatchEvent(new PointerEvent(type,
   {pointerId:21,clientX:rI.left+x,clientY:rI.top+y,bubbles:true,pointerType:'touch'}));};
  var selKeep=S.sel,selSetKeep=S.selSet;S.sel=null;S.selSet=[];
  var realNow=performance.now.bind(performance),fakeT=realNow();
  performance.now=function(){return fakeT;};
  fireI('pointerdown',vwI*0.5,vhI*0.5);
  fakeT+=40;fireI('pointermove',vwI*0.5+40,vhI*0.5);
  fakeT+=40;fireI('pointermove',vwI*0.5+80,vhI*0.5);
  fireI('pointerup',vwI*0.5+80,vhI*0.5);
  var inertiaSet=!!INERTIA;
  var thU=S.cam.th;
  for(var ii2=0;ii2<18;ii2++){fakeT+=16;inertiaTick(fakeT);}
  performance.now=realNow;
  var dthI=S.cam.th-thU;
  ok('gesture-inertia',inertiaSet&&dthI>0.02,'set='+inertiaSet+' extra dth='+dthI.toFixed(3));
  INERTIA=null;S.sel=selKeep;S.selSet=selSetKeep;
  webmStage();
 }else{res.push('gesture-inertia: fail (no GL)');webmStage();}
}
})();
