#include "world.hpp"
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
namespace py=pybind11;
using namespace filament;
using Data=py::array_t<double,py::array::forcecast|py::array::c_style>;
struct Input{
    Data a;
    int n,m;
    const double *p;
    Input(Data a,int m=0):a(a){
        if(a.ndim()!=2||(m>0&&a.shape(1)!=m))throw std::invalid_argument("wrong matrix shape");
        this->m=int(a.shape(1));n=int(a.shape(0));p=a.data();
    }
    const double* operator[](int i)const{return p+i*m;}
};
inline V vec(const double *p){return V(p[0],p[1],p[2]);}
inline M mat(const double *p){M m;for(int i=0;i<3;++i)m.row(i)=vec(p+3*i).transpose();return m;}
inline void write(double *p,V x){for(int i=0;i<3;++i)p[i]=x[i];}
inline void writeM(double *p,M x){for(int i=0;i<3;i++)write(p+3*i,x.row(i).transpose());}
inline void require(bool ok,const char* why){if(!ok)throw std::invalid_argument(why);}
static void check(const M& m){require((m*m.transpose()-identity()).norm()<2.e-5&&m.determinant()>0,"non-rotation");}
struct Sim : World{
    bool ready=false;
#ifdef FILAMENT_MOVING_SURFACES
    // Optional observations only. Do not touch accepted state, reject logic,
    // multipliers or the restart format. One row per loaded sample at the
    // same nominal step boundaries as measure(), after any refinement.
    bool traceJaws=false;
    using JawRow=std::array<double,16>;
    vector<JawRow> jawLog;
    void recordJaws(int nominal){
        for(const auto& t:touches){
            const double fn=(t.paired?t.preload:t.l)/h2;
            if(fn<=0)continue;
            const double a=t.paired?(t.preload+t.l)*.5/h2:(t.side>0?0.:fn);
            const double c=t.paired?(t.preload-t.l)*.5/h2:(t.side>0?fn:0.);
            JawRow row={double(nominal),double(t.j),double(tag(t.pt)),
                double(t.pt>=n()?t.pt-n():t.pt),a,c,
                t.paired?std::min(a,c):0.,t.tangent.norm()/h2,
                double(t.paired),double(t.slip)};
            write(row.data()+10,(t.l*t.n+t.tangent)/h2);
            write(row.data()+13,position(t.pt));
            jawLog.push_back(row);
        }
    }
    Data jawSamples()const{
        Data out({int(jawLog.size()),16});auto p=out.mutable_data();
        for(const auto& row:jawLog){std::copy(row.begin(),row.end(),p);p+=16;}
        return out;
    }
    // A snapshot stores opposed-mode flags and bristle coordinates only.
    // No force or one-sided impulse is recoverable from these flags.
    Data opposedHistory()const{
        require(ready,"not initialized");
        int count=0;
        for(const auto& m:history)if(m.active)++count;
        Data out({count,3});auto p=out.mutable_data();
        for(int j=0;j<int(jaws.size());++j)for(int i=0;i<total();++i){
            if(!history[j*total()+i].active)continue;
            *p++=j;*p++=tag(i);*p++=i>=n()?i-n():i;
        }
        return out;
    }
#endif
    int divisions=0,nominalSteps=0,substeps=0;
    double limit=.048, strainLimit=.058,peak=0;
    struct Saved{
        vector<Point> pts;
        vector<Jaw> jaws;
        vector<History> history;
        vector<Torque> spin;
        vector<TangentState> friction;
        Rigid obj;
        long long ticks;
        Saved(const World &s):pts(s.b),jaws(s.jaws),history(s.history),spin(s.spin),friction(s.frictionState),obj(s.obj),ticks(s.ticks){}
        void restore(World &s){
            s.b.swap(pts);s.jaws.swap(jaws);s.history.swap(history);s.spin.swap(spin);s.frictionState.swap(friction);s.obj=std::move(obj);s.ticks=ticks;
        }
    };
    // Use one midpoint rule for adaptive rejection and for intervals
    // prescribed at a finer resolution. The optional floor can only increase
    // the minimum number of solves. It never accepts a coarser step.
#ifdef FILAMENT_MOVING_SURFACES
    int minDivisions=0;
#endif
    void bisect(int level){
        vector<Frame> finish;
        for(auto &j:jaws){
            finish.push_back(j.cur);
            j.cur.x=.5*(j.old.x+j.cur.x);j.cur.gap=.5*(j.old.gap+j.cur.gap);
            j.cur.R=rot(.5*logRot(j.cur.R*j.old.R.transpose()))*j.old.R;
        }
        dt*=.5;
        interval(level+1);
        for(int i=0;i<int(jaws.size());i++)jaws[i].cur=finish[i];
        interval(level+1);
        dt*=2;
    }
    // Adaptive refinement re-solves a rejected interval in physical time.
    // A candidate is *never* clamped to a sampled position or rescaled.
    void interval(int level){
        if(!divisions){
            step();substeps++;
#ifdef FILAMENT_MOVING_SURFACES
            if(!guides.empty())logGuides();
#endif
            return;
        }
#ifdef FILAMENT_MOVING_SURFACES
        if(level<minDivisions){
            bisect(level);
            return;
        }
#endif
        Saved snap(*this);
        step();
        double mv=0,stretch=0;
        for(const auto& q:b)mv=std::max(mv,(q.x-q.p).squaredNorm());
        for(int i=n();i<total();++i)mv=std::max(mv,(position(i)-prior(i)).squaredNorm());
        for(int i=0;i+1<rod.count;i++)stretch=std::max(stretch,std::abs((b[i].x-b[i+1].x).norm()/rod.len-1.));
        bool adjust=(mv>limit*limit||stretch>strainLimit);
#ifdef FILAMENT_MOVING_SURFACES
        if(!guides.empty()&&guideViolation())adjust=true;
#endif
        if(level<divisions&&adjust){
            snap.restore(*this);
            bisect(level);
        }else{
#ifdef FILAMENT_MOVING_SURFACES
            if(!guides.empty())logGuides();
#endif
            peak=std::max(peak,sqrt(mv));
            substeps++;
        }
    }
    void points(Data d){
        require(!ready&&softSet.empty(),"define all points before registering patches");Input a(d,5);
        for(int i=0;i<a.n;i++){
            auto t=a[i];Point q;q.x=q.p=vec(t);
            require(q.x.allFinite()&&t[3]>=0&&t[4]>=0,"bad point");
            q.w=t[3]?1./t[3]:0;q.r=t[4];
            b.push_back(q);
        }
    }
    void cable(int count,double length,double ks,double kb,double mu,double normal){
        require(!ready&&count>=2&&count<=n()&&length>0&&ks>0&&kb>0&&mu>=0&&normal>0,"bad cable");
        rod.reset(count);rod.len=length;rod.ks=ks;rod.kb=kb;rod.mu=mu;rod.normal=normal;
        for(int i=0;i<count;i++){
            require(b[i].r==b[0].r&&b[i].r>0,"nonuniform cable");
        }
    }
    void solid(Data samples,double mass,Data pose){
        require(!ready&&mass>0&&pose.size()==12,"bad solid");Input a(samples,4);
        require(a.n>=1,"empty solid");
        obj=Rigid{};M I=M::Zero();double w=0;
        obj.x=obj.old=vec(pose.data());obj.R=obj.Rold=mat(pose.data()+3);check(obj.R);
        obj.w=1/mass;
        for(int i=0;i<a.n;i++){
            auto t=a[i];V r=vec(t);double rad=t[3];
            require(rad>0&&r.allFinite(),"bad solid sample");
            obj.bead.push_back(r);obj.radius.push_back(rad);
            double area=rad*rad;w+=area;
            I+=area*((.4*rad*rad+r.squaredNorm())*identity()-r*r.transpose());
        }
        obj.I=(I*(mass/w)).inverse();
        obj.Iw=obj.R*obj.I*obj.R.transpose();
    }
    void jointAt(int strand,int bead,double k){
        require(!ready&&strand>=0&&strand<rod.count&&bead>=0&&bead<nr()&&k>0,"bad swage");
        strandEye=strand;beadEye=bead;eyeK=k;
    }
    int index(double i)const{
        require(i>=rod.count&&i<n()&&i==int(i),"index outside lattice");return int(i);
    }
    void lattice(Data links,Data tets,Data faces,Data adjacent){
        require(!ready,"already started");Input a(links,3),f(tets,5),s(faces,3),p(adjacent,2);
        for(int i=0;i<a.n;i++){
            auto t=a[i];int u=index(t[0]),v=index(t[1]);double L=(b[u].x-b[v].x).norm();
            require(t[2]>0&&L>eps,"bad link");edge.push_back({u,v,L,t[2],0.});
        }
        for(int i=0;i<f.n;i++){
            auto t=f[i];int u=index(t[0]),v=index(t[1]),z=index(t[2]),y=index(t[3]);
            double v0=volume(u,v,z,y);require(std::abs(v0)>eps&&t[4]>0,"bad element");
            tet.push_back({{u,v,z,y},v0,t[4],0.});
        }
        for(int i=0;i<s.n;i++){
            auto t=s[i];skin.push_back({index(t[0]),index(t[1]),index(t[2])});
        }
        for(int i=0;i<p.n;i++){
            auto t=p[i];pairs.emplace_back(index(t[0]),index(t[1]));
        }
    }
    void separateSurfaces(Data d,double thickness,double k,double mu){
        require(!ready&&thickness>0.&&k>0.&&mu>=0&&softSet.empty(),"bad interface");
        Input a(d,2);require(a.n>0,"empty patch list");
        vector<int> groups(n(),0),verts;
        for(int j=0;j<a.n;j++){
            int id=index(a[j][0]);
            require(!groups[id]&&a[j][1]>0&&a[j][1]<1.e6&&std::floor(a[j][1])==a[j][1],"bad patch group");
            groups[id]=int(a[j][1]);
            if(b[id].r>0.)verts.push_back(id);
        }
        softSet.swap(groups);softVertices.swap(verts);
        softPadding=thickness;softNormal=k;softMu=mu;
    }
    void foundation(Data d){
        require(!ready,"already started");Input a(d,4);
        for(int j=0;j<a.n;j++){
            auto t=a[j];int i=index(t[0]);
            require(b[i].w>0&&std::isfinite(t[1])&&t[2]>0&&t[3]>=0,"invalid foundation");
            bearing.push_back({i,t[1],t[2],t[3]});
        }
    }
    void bed(Data heights,double ox,double oy,double ds,double base,double mu,double k){
        require(!ready&&ds>0&&mu>=0&&k>0,"bad bed");Input a(heights);
        ground.ox=ox;ground.oy=oy;ground.ds=ds;ground.base=base;ground.mu=mu;ground.k=k;
        ground.nx=a.m;ground.ny=a.n;
        if(a.n)ground.surf.assign(a.p,a.p+a.n*a.m);
    }
    static Frame decode(const double* t){
        Frame f;f.x=vec(t);f.R=mat(t+3);check(f.R);f.gap=t[12];
        require(f.x.allFinite()&&f.gap>=0,"bad jaw placement");return f;
    }
    void material(Data props){
        Input h(props,8);require(h.n==int(jaws.size()),"different number of jaws");
        for(int i=0;i<h.n;++i){
            auto &p=jaws[i];auto s=h[i];
            p.half=vec(s);p.bevel=s[3];p.mu=s[4];p.k=s[5];p.kt=s[6];p.spin=s[7];
            require(p.bevel>=0&&p.half.minCoeff()>p.bevel&&p.mu>=0&&p.k>0&&p.kt>0&&p.spin>=0,"bad jaw material");
        }
    }
    void start(Data poses,Data props){
        require(!ready,"already started");
        Input a(poses,13);jaws.resize(a.n);material(props);
        for(int i=0;i<a.n;++i)jaws[i].cur=jaws[i].old=decode(a[i]);
        clear();ready=true;
    }
    // Per-tick measurements, preserving brief losses of opposition within a film frame.
    static constexpr int ncol=14,diag=16;
    void measure(double *p){
        for(auto& w:wrenches){
            double s=w.normals[0]+w.normals[1];
            p[0]=w.normals[0];p[1]=w.normals[1];p[2]=w.paired;p[3]=w.shear;p[4]=w.slide;p[5]=w.depth;
            write(p+6,w.resultant);write(p+9,w.loc/(s+1.e-18));
            p[12]=w.number?w.minID:-1;p[13]=w.maxID;p+=ncol;
        }
        double vmax=0,emin=1,emax=1,mn=1,mx=1,tensile=0;
        for(int i=0;i<rod.count-1;i++){
            double l=(b[i].x-b[i+1].x).norm()/rod.len;
            emin=std::min(emin,l);emax=std::max(emax,l);
            tensile=std::max(tensile,-rod.lam[i]/h2);
        }
        for(auto &q:b)vmax=std::max(vmax,q.v.squaredNorm());
        double reactions[5]={};
        for(auto &c:contacts)reactions[c.kind]+=c.lambda/h2;
        for(auto &q:tet){auto t=q.i;double v=volume(t[0],t[1],t[2],t[3])/q.v0;
            mn=std::min(mn,v);mx=std::max(mx,v);}
        p[0]=emin;p[1]=emax;p[2]=mn;p[3]=mx;p[4]=tensile;p[5]=eyeLoad;
        p[6]=sqrt(vmax);p[7]=obj.v.norm();p[8]=obj.omega.norm();p[9]=obj.x.z();
        for(int i=0;i<5;i++)p[10+i]=reactions[i];
        p[15]=beadEye>=0?(position(n()+beadEye)-b[strandEye].x).norm():0;
    }
    Data advance(Data d,int steps){
        return integrate(d,steps,nullptr,nullptr,nullptr);
    }
#ifdef FILAMENT_MOVING_SURFACES
    // The caller owns the snapshots. No new flags or history in a saved world.
    py::tuple sampleAdvance(Data d,int steps){
        require(ready&&steps>0&&nit>0&&dt>0,"invalid time step");Input a(d,13);
        require(a.n==int(jaws.size()),"jaw count changed");
        Data q({steps,total(),3}),p({steps,a.n,13}),t({steps,std::max(0,rod.count-1)});
        auto result=integrate(d,steps,q.mutable_data(),p.mutable_data(),t.mutable_data());
        return py::make_tuple(result,q,p,t);
    }
#endif
    Data integrate(Data d,int steps,double* xyz,double* drive,double* axial){
        require(ready&&steps>0&&nit>0&&dt>0,"invalid time step");Input a(d,13);
        require(a.n==int(jaws.size()),"jaw count changed");
        vector<Frame> start(a.n),dest(a.n);vector<V> logs(a.n);
        for(int i=0;i<a.n;i++){
            start[i]=jaws[i].cur;dest[i]=decode(a[i]);
            logs[i]=logRot(dest[i].R*start[i].R.transpose());
        }
        int stride=a.n*3*ncol+diag;Data out({steps,stride});double *p=out.mutable_data();
#ifdef FILAMENT_MOVING_SURFACES
        require(minDivisions>=0 && minDivisions<=divisions,"refine_floor must be in [0, refine]");
        guideLog.assign(guides.size(),{});
        jawLog.clear();
#endif
        py::gil_scoped_release release;
        for(int s=1;s<=steps;++s){
            double a=double(s)/steps;
            for(int i=0;i<int(jaws.size());i++){
                Frame &f=jaws[i].cur;
                f.x=(1-a)*start[i].x+a*dest[i].x;
                f.R=rot(a*logs[i])*start[i].R;
                f.gap=(1-a)*start[i].gap+a*dest[i].gap;
            }
            interval(0);measure(p);p+=stride;
#ifdef FILAMENT_MOVING_SURFACES
            if(traceJaws)recordJaws(s-1);
            if(xyz){
                for(int i=0;i<total();++i){write(xyz,position(i));xyz+=3;}
                for(const auto& j:jaws){
                    write(drive,j.cur.x);writeM(drive+3,j.cur.R);
                    drive[12]=j.cur.gap;drive+=13;
                }
                for(int i=0;i+1<rod.count;++i)*axial++=-rod.lam[i]/h2;
            }
#else
            (void)xyz;(void)drive;(void)axial;
#endif
            if(!obj.x.allFinite()||(!b.empty()&&!b[0].x.allFinite()))throw std::runtime_error("physical solve diverged");
        }
        return out;
    }
    Data positions() const{
        Data out({total(),3});auto p=out.mutable_data();
        for(int i=0;i<total();i++)write(p+3*i,position(i));
        return out;
    }
    Data rigid()const{
        Data out({18});auto p=out.mutable_data();
        write(p,obj.x);writeM(p+3,obj.R);write(p+12,obj.v);write(p+15,obj.omega);return out;
    }
    Data tension()const{
        int length=std::max(0,rod.count-1);
        Data out({length});auto p=out.mutable_data();
        for(int i=0;i<length;++i)p[i]=-rod.lam[i]/h2;
        return out;
    }
    // Restart only at a completed time step. Topology, mass and pose inputs
    // are supplied by the case. No contact multipliers survive across steps
    // except the Coulomb bristle and rolling-friction state.
    int dofs()const{return 3+6*n()+18+23*int(jaws.size())+4*int(history.size());}
    Data save()const{
        require(ready,"not initialized");
        // The last accepted time increment may be a refined microstep.
        // Retain its axial observation for queries *before* the next step.
        int observation=rod.count>0?rod.count+1:0;
        Data out({dofs()+observation+int(frictionState.size())*11});auto p=out.mutable_data();
        *p++=n();*p++=nr();*p++=ticks;
        for(auto &a:b){write(p,a.x);write(p+3,a.v);p+=6;}
        write(p,obj.x);writeM(p+3,obj.R);write(p+12,obj.v);write(p+15,obj.omega);p+=18;
        for(auto &a:jaws){
            write(p,a.cur.x);writeM(p+3,a.cur.R);p[12]=a.cur.gap;p+=13;
        }
        for(auto &a:spin){p[0]=a.engaged;writeM(p+1,a.ref);p+=10;}
        for(auto &a:history){p[0]=a.active;write(p+1,a.uv);p+=4;}
        if(rod.count>0){
            *p++=-1.;*p++=h2;
            for(int i=0;i<rod.count-1;i++)*p++=rod.lam[i];
        }
        for(auto &m:frictionState){
            p[0]=m.kind;for(int j=0;j<4;j++)p[1+j]=m.i[j];
            write(p+5,m.normal);write(p+8,m.stretch);p+=11;
        }
        return out;
    }
    void restart(Data in){
        require(ready&&ticks==0&&in.size()>=dofs(),"restart needs a fresh compatible system");
        bool observed=in.size()>dofs()&&in.data()[dofs()]==-1.;
        int extra=observed?rod.count+1:0;
        require((!observed||rod.count>=2)&&in.size()>=dofs()+extra&&(in.size()-dofs()-extra)%11==0,"bad restart size");
        auto p=in.data();require(p[0]==n()&&p[1]==nr()&&p[2]>=1,"incompatible state");
        for(int i=0;i<in.size();i++)require(std::isfinite(p[i]),"non-finite state");
        // Recreate the spatial subdivision in its original deterministic order.
        step();ticks=static_cast<long long>(p[2]);p+=3;
        for(auto &a:b){a.x=a.p=vec(p);a.v=vec(p+3);p+=6;}
        obj.x=obj.old=vec(p);obj.R=obj.Rold=mat(p+3);
        obj.v=vec(p+12);obj.omega=vec(p+15);p+=18;
        for(auto &a:jaws){a.cur=a.old=decode(p);p+=13;}
        for(auto &a:spin){a.engaged=p[0];a.ref=mat(p+1);p+=10;}
        for(auto &a:history){a.active=p[0];a.uv=vec(p+1);p+=4;}
        // A legacy snapshot has no saved reading. It must never report
        // the artificial tension of the one-off hierarchy setup step.
        if(observed){
            p++;h2=*p++;require(h2>0.,"invalid tension time increment");
        }
        for(int i=0;i<rod.count-1;i++)rod.lam[i]=observed?*p++:0.;
        frictionState.clear();
        for(int i=0;i<(in.size()-dofs()-extra)/11;i++){
            TangentState m;require(p[0]==1||p[0]==2,"invalid contact kind");m.kind=int(p[0]);
            for(int j=0;j<4;j++){
                double id=p[j+1];require(id>=0&&id<n()&&std::floor(id)==id,"invalid contact vertex");
                m.i[j]=int(id);
            }
            m.normal=vec(p+5);m.stretch=vec(p+8);
            require(std::abs(m.normal.squaredNorm()-1.)<1.e-7,"invalid contact normal");
            frictionState.push_back(m);p+=11;
        }
    }
#ifdef FILAMENT_MOVING_SURFACES
    int surface(int j,int side,Data vertices,Data faces,Data params){
        require(ready&&rod.count>1&&j>=0&&j<int(jaws.size())&&std::abs(side)==1,"bad guide owner");
        Input x(vertices,3),y(faces,3),p(params,8);
        require(x.n>=3&&y.n>0&&p.n==1,"empty guide or wrong input");
        Guide g;
        g.owner=j;g.side=side;g.arm=p[0][0];g.neutral=p[0][1];g.origin=vec(p[0]+2);
        g.k=p[0][5];g.mu=p[0][6];g.skin=p[0][7];
        for(int l=0;l<8;l++)require(std::isfinite(p[0][l]),"nonfinite guide");
        require(g.arm>0.&&g.k>0.&&g.mu>=0.&&g.skin>=0.,"bad guide parameters");
        for(int i=0;i<x.n;++i){
            const V z=vec(x[i]);require(z.allFinite(),"bad guide vertex");
            g.v.push_back(z);
        }
        for(int i=0;i<y.n;++i){
            for(int r=0;r<3;r++)
                require(y[i][r]>=0&&y[i][r]<x.n&&floor(y[i][r])==y[i][r],"bad guide index");
            Face f{int(y[i][0]),int(y[i][1]),int(y[i][2])};
            if((g.v[f.i]-g.v[f.j]).cross(g.v[f.i]-g.v[f.k]).squaredNorm()<1e-24)continue;
            g.f.push_back(f);
        }
        require(!g.f.empty(),"zero area guide");
        g.init();guides.push_back(std::move(g));
        return int(guides.size())-1;
    }
    Data reactions()const{
        Data out({int(guideLog.size()),8});auto p=out.mutable_data();
        for(const auto& row:guideLog){std::copy(row.begin(),row.end(),p);p+=8;}
        return out;
    }
#endif
    void setg(double x,double y,double z){gravity=V(x,y,z);}
};
PYBIND11_MODULE(filament_contact,m){
    py::class_<Sim>(m,"World").def(py::init<>())
#ifdef FILAMENT_MOVING_SURFACES
     .def("sample_advance",&Sim::sampleAdvance)
     .def_readwrite("refine_floor",&Sim::minDivisions)
     .def_readwrite("trace_jaws",&Sim::traceJaws)
     .def("jaw_samples",&Sim::jawSamples).def("opposed_history",&Sim::opposedHistory)
     .def_readwrite("surface_tolerance",&Sim::guideTolerance)
     .def_readwrite("surface_coupling",&Sim::coupleGuides)
     .def("moving_surface",&Sim::surface).def("surface_reactions",&Sim::reactions)
#endif
     .def("points",&Sim::points).def("cable",&Sim::cable)
     .def("lattice",&Sim::lattice).def("solid",&Sim::solid).def("swage",&Sim::jointAt)
     .def("patches",&Sim::separateSurfaces)
     .def("foundation",&Sim::foundation)
     .def("bed",&Sim::bed).def("start",&Sim::start).def("material",&Sim::material)
     .def("advance",&Sim::advance).def("positions",&Sim::positions).def("rigid",&Sim::rigid)
     .def("save",&Sim::save).def("restart",&Sim::restart)
     .def("tension",&Sim::tension).def("setg",&Sim::setg)
     .def("clone",[](const Sim& s){return new Sim(s);},py::return_value_policy::take_ownership)
     .def_readwrite("dt",&Sim::dt).def_readwrite("iterations",&Sim::nit)
     .def_readwrite("refine",&Sim::divisions).def_readwrite("limit",&Sim::limit)
     .def_readwrite("inertial_damping",&Sim::inertialDamping)
     .def_readwrite("coupling_every",&Sim::couplingEvery).def_readwrite("coupling_tol",&Sim::couplingTolerance)
     .def_readwrite("coupling_sweeps",&Sim::couplingSweeps).def_readonly("blocks",&Sim::blocks)
     .def_readwrite("history_normals",&Sim::historyNormals).def_readonly("max_motion",&Sim::peak)
     .def_readwrite("strain_limit",&Sim::strainLimit).def_readonly("substeps",&Sim::substeps)
     .def_readwrite("string_drag",&Sim::stringDrag).def_readwrite("soft_drag",&Sim::softDrag)
     .def_readwrite("rigid_drag",&Sim::rigidDrag).def_readwrite("margin",&Sim::margin)
     .def_readwrite("web_shear",&Sim::webShear).def_readwrite("cord_shear",&Sim::cordShear)
     .def_property_readonly("stick_contacts",[](const Sim& s){return s.frictionState.size();})
     .def_readwrite("pad_mu",&Sim::padMu).def_readwrite("pad_k",&Sim::padK)
     .def_readwrite("object_mu",&Sim::objectMu).def_readonly("ticks",&Sim::ticks);
}
