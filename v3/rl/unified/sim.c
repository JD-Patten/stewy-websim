// Fast Stewy V3 rollouts: a stream of servo goals in, a log of what the robot did out.
// Same STS3215 model as v3/js/servo.js (1 kHz position loop, encoder steps, torque-speed line).
#include <mujoco/mujoco.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <pthread.h>
#define NL 32
#define NC 10
static mjModel*M0;static int qa[6],va[6],bid,hid,rid[6],aid[6];static int(*PR)[2];static int NP;static double ha[6][3],hh[6][3];
static void mtv(const double*R,const double*v,double*o){for(int i=0;i<3;i++)o[i]=R[i]*v[0]+R[3+i]*v[1]+R[6+i]*v[2];}
static double KP=1/(20*2*M_PI/4096),KD=.08;void setpd(double a,double b){KP=a;KD=b;}
void setdt(double h){M0->opt.timestep=h;}
int init(const char*xml,const int*pairs,int np){char e[600];M0=mj_loadXML(xml,0,e,600);if(!M0){printf("%s\n",e);return 1;}
 for(int i=0;i<6;i++){char n[24];sprintf(n,"servo%d_joint",i);int j=mj_name2id(M0,mjOBJ_JOINT,n);qa[i]=M0->jnt_qposadr[j];va[i]=M0->jnt_dofadr[j];
  sprintf(n,"rod%d",i);rid[i]=mj_name2id(M0,mjOBJ_BODY,n);sprintf(n,"arm%d",i);aid[i]=mj_name2id(M0,mjOBJ_BODY,n);}
 bid=mj_name2id(M0,mjOBJ_BODY,"base");hid=mj_name2id(M0,mjOBJ_BODY,"head");NP=np;PR=malloc(8*np);memcpy(PR,pairs,8*np);
 mjData*d=mj_makeData(M0);mj_forward(M0,d);for(int i=0;i<6;i++){double z[3]={d->xmat[9*rid[i]+2],d->xmat[9*rid[i]+5],d->xmat[9*rid[i]+8]};mtv(d->xmat+9*aid[i],z,ha[i]);mtv(d->xmat+9*hid,z,hh[i]);}
 mj_deleteData(d);return 0;}
// cond: 0 friction scale, 1 extra base kg, 2 extra head kg, 3 stall torque Nm, 4 no-load rad/s, 5 armature, 6 gear friction Nm, 7 clearance-check stride (steps, 0=off), 8 stall current A, 9 goal delay (steps)
// log row: 0-2 base xyz m, 3 yaw, 4 base tilt deg, 5-7 head xyz m, 8 head tilt deg, 9 electrical J, 10 copper-loss J, 11 friction work J,
//  12 max |torque|/stall, 13 mean-square torque ratio, 14 min clearance m, 15 max rod tilt deg, 16 rms base linear acc (m/s2) , 17 rms head lin acc, 18-23 boot loads N, 24 feet load N, 25-30 actual servo rad, 31 head yaw rel
static void roll(const double*goal,int n,double dtg,const double*c,double*L){
 mjModel*m=mj_copyModel(0,M0);mjData*d=mj_makeData(m);
 for(int g=0;g<m->ngeom;g++)if(m->geom_contype[g])m->geom_friction[3*g]*=c[0];
 double s;s=(m->body_mass[bid]+c[1])/m->body_mass[bid];m->body_mass[bid]*=s;for(int k=0;k<3;k++)m->body_inertia[3*bid+k]*=s;
 s=(m->body_mass[hid]+c[2])/m->body_mass[hid];m->body_mass[hid]*=s;for(int k=0;k<3;k++)m->body_inertia[3*hid+k]*=s;
 for(int i=0;i<6;i++){m->dof_armature[va[i]]=c[5];m->dof_frictionloss[va[i]]=c[6];}
 mj_setConst(m,d);mj_resetData(m,d);mj_forward(m,d);
 const double ST=2*M_PI/4096,kp=KP,ts=c[3],w0=c[4],dt=m->opt.timestep,IV=c[8]*7.4;int sub=(int)(dtg/dt+.5),chk=(int)c[7],dl=(int)c[9];double lt[12]={0};
 memset(L,0,sizeof(double)*NL*n);
 for(int k=0;k<n;k++){double*o=L+NL*k,g[6];int kk=k-dl<0?0:k-dl;for(int i=0;i<6;i++)g[i]=round(goal[6*kk+i]/ST)*ST;double sa=0,sh=0;
  for(int q=0;q<sub;q++){for(int i=0;i<6;i++){double w=d->qvel[va[i]],e=g[i]-round(d->qpos[qa[i]]/ST)*ST;double du=fabs(e)<=ST*1.0001?0:kp*e-KD*w;du=du>1?1:du<-1?-1:du;
    double t=ts*(du-w/w0);t=t>ts?ts:t<-ts?-ts:t;d->ctrl[i]=t;double r=t/ts,p=du*r*IV;o[9]+=(p>0?p:0)*dt;o[10]+=r*r*IV*dt;o[13]+=r*r/(6*sub);if(fabs(r)>o[12])o[12]=fabs(r);}
   mj_step(m,d);const double*a=d->qacc,*h=d->qacc+va[0]; // base free joint is the first dof
   sa+=a[0]*a[0]+a[1]*a[1]+a[2]*a[2];int hd=m->body_dofadr[hid];h=d->qacc+hd;sh+=h[0]*h[0]+h[1]*h[1]+h[2]*h[2];
   for(int j=0;j<d->ncon;j++){double f[6];mj_contactForce(m,d,j,f);int ge=d->contact[j].geom[1],b=m->geom_bodyid[ge];if(m->geom_type[ge]==mjGEOM_PLANE){ge=d->contact[j].geom[0];b=m->geom_bodyid[ge];}
     double v6[6],*x=d->contact[j].pos;double lv[3];const double*cv=d->cvel+6*b,*cm=d->subtree_com+3*m->body_rootid[b];double r[3]={x[0]-cm[0],x[1]-cm[1],x[2]-cm[2]};
     lv[0]=cv[3]+cv[1]*r[2]-cv[2]*r[1];lv[1]=cv[4]+cv[2]*r[0]-cv[0]*r[2];(void)v6;double vt=hypot(lv[0],lv[1]);o[11]+=hypot(f[1],f[2])*vt*dt;
     int hit=0;for(int i=0;i<6;i++)if(b==aid[i]){o[18+i]+=f[0]/sub;hit=1;}if(!hit)o[24]+=f[0]/sub;}}
  const double*p=d->xpos+3*bid,*R=d->xmat+9*bid,*H=d->xmat+9*hid,*hp=d->xpos+3*hid;
  o[0]=p[0];o[1]=p[1];o[2]=p[2];o[3]=atan2(R[3],R[0]);o[4]=acos(fmin(1,R[8]))*57.29578;o[5]=hp[0];o[6]=hp[1];o[7]=hp[2];o[8]=acos(fmin(1,H[8]))*57.29578;o[16]=sqrt(sa/sub);o[17]=sqrt(sh/sub);
  for(int i=0;i<6;i++)o[25+i]=d->qpos[qa[i]];double yh=atan2(H[3],H[0])-o[3];o[31]=yh-2*M_PI*round(yh/(2*M_PI));
  double mr=0;for(int i=0;i<6;i++){double z[3]={d->xmat[9*rid[i]+2],d->xmat[9*rid[i]+5],d->xmat[9*rid[i]+8]},a[3],b[3];mtv(d->xmat+9*aid[i],z,a);mtv(H,z,b);double x=a[0]*ha[i][0]+a[1]*ha[i][1]+a[2]*ha[i][2],y=b[0]*hh[i][0]+b[1]*hh[i][1]+b[2]*hh[i][2];x=x<y?x:y;x=acos(fmax(-1,fmin(1,x)))*57.29578;if(x>mr)mr=x;}
  o[15]=mr;o[14]=.02;
  if(chk&&k%chk==0){double mn=.02;for(int j=0;j<NP;j++){int a=PR[j][0],b=PR[j][1];double*pa=d->geom_xpos+3*a,*pb=d->geom_xpos+3*b;double dx=pa[0]-pb[0],dy=pa[1]-pb[1],dz=pa[2]-pb[2];double lim=m->geom_rbound[a]+m->geom_rbound[b]+.004;if(dx*dx+dy*dy+dz*dz>lim*lim)continue;double q=mj_geomDistance(m,d,a,b,.004,0);if(q<mn)mn=q;}o[14]=mn;}
  if(!(p[2]>-1&&p[2]<3)||!(R[8]>.5)){for(int j=k;j<n;j++){L[NL*j+4]=180;L[NL*j]=1e3;}break;}
 }
 mj_deleteData(d);mj_deleteModel(m);}
typedef struct{const double*g;const int*off,*n;int N;double dt;const double*c;double*L;int*nx;pthread_mutex_t*mu;}J;
static void*work(void*v){J*j=v;for(;;){pthread_mutex_lock(j->mu);int i=(*j->nx)++;pthread_mutex_unlock(j->mu);if(i>=j->N)return 0;roll(j->g+6*j->off[i],j->n[i],j->dt,j->c+NC*i,j->L+NL*j->off[i]);}}
void batch(const double*g,const int*off,const int*n,int N,double dt,const double*c,double*L,int nt){pthread_mutex_t mu;pthread_mutex_init(&mu,0);int nx=0;J j={g,off,n,N,dt,c,L,&nx,&mu};pthread_t t[16];for(int i=0;i<nt;i++)pthread_create(t+i,0,work,&j);for(int i=0;i<nt;i++)pthread_join(t[i],0);}
