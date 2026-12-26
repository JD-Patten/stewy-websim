// Fast rollout of a periodic head motion on Stewy V3 (stewy_v3.xml), same servo model as the page.
#include <mujoco/mujoco.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <pthread.h>
#define D2R (M_PI/180)
static mjModel* M0; static int qa[6],va[6],base,head; static double sp[6][3],tp[6][3],Rk[6][9],zh;
static double rh_arm[6][3], rh_head[6][3];
static void rotm(double r,double p,double y,double*R){ double cr=cos(r),sr=sin(r),cp=cos(p),sp_=sin(p),cy=cos(y),sy=sin(y);
 R[0]=cy*cp;R[1]=cy*sp_*sr-sy*cr;R[2]=cy*sp_*cr+sy*sr;R[3]=sy*cp;R[4]=sy*sp_*sr+cy*cr;R[5]=sy*sp_*cr-cy*sr;R[6]=-sp_;R[7]=cp*sr;R[8]=cp*cr;}
static void mv(const double*R,const double*v,double*o){for(int i=0;i<3;i++)o[i]=R[3*i]*v[0]+R[3*i+1]*v[1]+R[3*i+2]*v[2];}
static void mtv(const double*R,const double*v,double*o){for(int i=0;i<3;i++)o[i]=R[i]*v[0]+R[3+i]*v[1]+R[6+i]*v[2];}
// pose mm (z absolute), deg -> angles rad; returns penalty for reach/limit/joints. set: store home rod directions
static double ik(const double*q,double*ang,int set){
 double R[9],pen=0;rotm(q[3]*D2R,q[4]*D2R,q[5]*D2R,R);
 for(int i=0;i<6;i++){double e[3],d[3],p[3];mv(R,tp[i],e);for(int k=0;k<3;k++){e[k]+=q[k];d[k]=e[k]-sp[i][k];}
  mv(Rk[i],d,p);double h=sqrt(p[1]*p[1]+p[2]*p[2]);double c=(125*125-p[0]*p[0]-h*h-3600)/(-120*h);
  if(c>1){pen+=20*(c-1)+.2;c=1;} if(c<-1){pen+=20*(-1-c)+.2;c=-1;}
  double a=atan2(p[2],p[1])+(p[2]<0?acos(c):-acos(c));
  double lim=78*D2R; if(fabs(a)>lim){pen+=(fabs(a)-lim)*3;}
  double hl=80*D2R; a=a>hl?hl:a<-hl?-hl:a; ang[i]=a;
  double loc[3]={0,60*cos(a),60*sin(a)},ae[3];mtv(Rk[i],loc,ae);for(int k=0;k<3;k++)d[k]=e[k]-ae[k]-sp[i][k];
  double n=sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]);for(int k=0;k<3;k++)d[k]/=n;
  double t[3],u[3],w[3];mv(Rk[i],d,t);double ca=cos(a),sa=sin(a);u[0]=t[0];u[1]=ca*t[1]+sa*t[2];u[2]=-sa*t[1]+ca*t[2];mtv(R,d,w);
  if(set){memcpy(rh_arm[i],u,24);memcpy(rh_head[i],w,24);}
  else{double x=u[0]*rh_arm[i][0]+u[1]*rh_arm[i][1]+u[2]*rh_arm[i][2],y=w[0]*rh_head[i][0]+w[1]*rh_head[i][1]+w[2]*rh_head[i][2];
   double m=x<y?x:y, lj=cos(86*D2R); if(m<lj)pen+=(lj-m)*3;}
 }return pen;}
int init(const char*xml,const double*s,const double*t,const double*r,double z){char err[500];M0=mj_loadXML(xml,0,err,500);if(!M0){printf("%s\n",err);return 1;}
 memcpy(sp,s,sizeof sp);memcpy(tp,t,sizeof tp);memcpy(Rk,r,sizeof Rk);zh=z;
 for(int i=0;i<6;i++){char n[20];sprintf(n,"servo%d_joint",i);int j=mj_name2id(M0,mjOBJ_JOINT,n);qa[i]=M0->jnt_qposadr[j];va[i]=M0->jnt_dofadr[j];}
 base=mj_name2id(M0,mjOBJ_BODY,"base");head=mj_name2id(M0,mjOBJ_BODY,"head");double q[6]={0,0,z,0,0,0},a[6];ik(q,a,1);return 0;}
// gait: table of n poses [x,y,dz,roll,pitch,yaw] at 50 Hz. cond: friction scale, extra base mass, extra head mass, stall scale
// out: vx,vy (mm/s in the window's starting frame), yaw rate, head tilt rms, bob rms, unevenness, torque rms, penalty, max tilt, vy abs drift, minz
#define NO 12
static void roll(const double*tab,int n,double secs,const double*cond,double*out,double*trace){
 mjModel*m=mj_copyModel(NULL,M0);mjData*d=mj_makeData(m);
 for(int g=0;g<m->ngeom;g++)if(m->geom_contype[g])m->geom_friction[3*g]*=cond[0];
 m->body_mass[base]+=cond[1];m->body_mass[head]+=cond[2];mj_setConst(m,d);mj_resetData(m,d);mj_forward(m,d);
 double goal[6]={0},pen=0;const double ST=2*M_PI/4096,kp=1/(20*ST),ts=1.91*cond[3];
 for(int k=0;k<n;k++){double q[6],a[6];for(int j=0;j<6;j++)q[j]=tab[6*k+j];q[2]+=zh;pen+=ik(q,a,0)/n;}
 int warm=(int)(1.0*50)+n, steps=warm+(int)(secs*50/n+.5)*n, cyc=0;double x0=0,y0=0,yaw0=0,lx=0,ly=0,yawp=0,yawacc=0;double st=0,sz=0,sz2=0,tq=0,mt=0;int c=0;double sv=0,sv2=0;int bad=0;
 double lastx=0,lasty=0; int half=n/4>0?n/4:1;
 for(int k=0;k<steps;k++){
  double q[6],b=k<50?k/50.0:1;b=b*b*(3-2*b);for(int j=0;j<6;j++)q[j]=b*tab[6*(k%n)+j];q[2]+=zh;ik(q,goal,0);
  for(int i=0;i<6;i++)goal[i]=round(goal[i]/ST)*ST;
  for(int s=0;s<20;s++){for(int i=0;i<6;i++){double e=goal[i]-round(d->qpos[qa[i]]/ST)*ST,w=d->qvel[va[i]];double du=fabs(e)<=ST?0:kp*e-.08*w;du=du>1?1:du<-1?-1:du;
    double t=ts*(du-w/4.72);t=t>ts?ts:t<-ts?-ts:t;d->ctrl[i]=t;tq+=k>=warm?t*t:0;}mj_step(m,d);}
  const double*p=d->xpos+3*base,*u=d->xquat+4*base,*hm=d->xmat+9*head;double yaw=atan2(2*(u[0]*u[3]+u[1]*u[2]),1-2*(u[2]*u[2]+u[3]*u[3]));
  if(!(p[2]>0&&p[2]<.3)||d->xmat[9*base+8]<.6){bad=1;break;}
  if(trace){trace[4*k]=p[0]*1000;trace[4*k+1]=p[1]*1000;trace[4*k+2]=yaw/D2R;trace[4*k+3]=p[2]*1000;}
  if(k==warm){x0=p[0];y0=p[1];yaw0=yaw;yawp=yaw;lastx=x0;lasty=y0;}
  if(k>=warm){double dy=yaw-yawp;while(dy>M_PI)dy-=2*M_PI;while(dy<-M_PI)dy+=2*M_PI;yawacc+=dy;yawp=yaw;double tl=acos(hm[8]>1?1:hm[8])/D2R;st+=tl*tl;if(tl>mt)mt=tl;double z=d->xpos[3*head+2]*1000;sz+=z;sz2+=z*z;c++;
   if(c%half==0){double v=hypot(p[0]-lastx,p[1]-lasty)*1000/(half*.02);lastx=p[0];lasty=p[1];sv+=v;sv2+=v*v;cyc++;}
   lx=p[0];ly=p[1];}
 }
 double T=c*.02;for(int i=0;i<NO;i++)out[i]=0;
 if(bad||c<10){out[7]=50;}else{double dx=(lx-x0)*1000/T,dy=(ly-y0)*1000/T;out[0]=cos(yaw0)*dx+sin(yaw0)*dy;out[1]=-sin(yaw0)*dx+cos(yaw0)*dy;out[2]=yawacc/D2R/T;
  out[3]=sqrt(st/c);out[4]=sqrt(fmax(0,sz2/c-sz/c*sz/c));out[5]=cyc?sqrt(fmax(0,sv2/cyc-sv/cyc*sv/cyc)):0;out[6]=sqrt(tq/(c*20*6));out[7]=pen;out[8]=mt;}
 mj_deleteData(d);mj_deleteModel(m);}
typedef struct{const double*tab;const int*off,*n;int N,C;double secs;const double*cond;double*out;int*next;pthread_mutex_t*mu;}J;
static void*work(void*v){J*j=v;for(;;){pthread_mutex_lock(j->mu);int i=(*j->next)++;pthread_mutex_unlock(j->mu);if(i>=j->N*j->C)return 0;int a=i/j->C,c=i%j->C;roll(j->tab+6*j->off[a],j->n[a],j->secs,j->cond+4*c,j->out+NO*i,0);}}
void batch(const double*tab,const int*off,const int*n,int N,const double*cond,int C,double secs,double*out){pthread_mutex_t mu;pthread_mutex_init(&mu,0);int nx=0;J j={tab,off,n,N,C,secs,cond,out,&nx,&mu};pthread_t t[2];for(int i=0;i<2;i++)pthread_create(t+i,0,work,&j);for(int i=0;i<2;i++)pthread_join(t[i],0);}
void one(const double*tab,int n,double secs,const double*cond,double*out,double*trace){roll(tab,n,secs,cond,out,trace);}
