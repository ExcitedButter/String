#pragma once
#include "discrete.hpp"
#include <Eigen/Cholesky>
namespace filament {
struct World{
    vector<Point>b;
    vector<Tetra> tet;
    struct Foundation {int i;double plane,k,friction;};
    vector<Foundation> bearing;
    vector<int> softSet,softVertices,softEdges;
    double softPadding=0,softNormal=0,softMu=0;
    vector<Link> edge;
    vector<Face> skin;
    vector<Jaw> jaws;
    vector<Torque> spin;
    vector<Wrench> wrenches;
    vector<History> history;
    vector<Touch> touches;
    vector<Contact> contacts;
    // Optional elastic tangential transport for persistent span/span and
    // span/surface contacts. A zero stiffness selects velocity friction.
    double webShear=0,cordShear=0;
    vector<TangentState> frictionState;
    void initializeShear(){
        for(auto &c:contacts){
            double k=c.kind==2?cordShear:((c.kind==1&&c.i[0]<rod.count)?webShear:0.);
            if(k<=0.||c.mu<=0)continue;
            c.tangentAlpha=1./(k*h2);
            for(auto &m:frictionState){
                if(c.kind!=m.kind||!std::equal(c.i,c.i+4,m.i))continue;
                const double d=c.n.dot(m.normal);
                if(d<.25)continue;
                // Parallel transport within the contact tangent plane.
                V axis=m.normal.cross(c.n);
                V u=axis.cross(m.stretch);
                V v=m.stretch+u+axis.cross(u)/(1.+d);
                c.stretch=v-c.n.dot(v)*c.n;
                break;
            }
        }
    }
    void commitShear(){
        frictionState.clear();
        for(auto &c:contacts){
            if(c.lambda<=0.||c.tangentAlpha<=0.)continue;
            TangentState m;
            m.kind=c.kind;std::copy(c.i,c.i+4,m.i);
            m.normal=c.n;m.stretch=-c.tangentAlpha*c.tangent;
            frictionState.push_back(m);
        }
    }
    Rod rod;
    Rigid obj;
    Ground ground;
    Tree faces,segments,rims;
    vector<std::pair<int,int>> seam;
    double dt=1./720.,h2=dt*dt;
    double padMu=.27,padK=120,objectMu=.18;
    double softDrag=36,stringDrag=16,rigidDrag=4;
    int nit=12,strandEye=-1,beadEye=-1,iterations=0;
    double eyeK=5000,eyeLoad=0;
    double margin=.08;
    bool historyNormals=true;
    bool inertialDamping=true;
    V gravity=V(0,0,-9810),jointImpulse=zero();
    long long ticks=0;
    int n()const{return int(b.size());}
    int nr()const{return int(obj.bead.size());}
    int total()const{return n()+nr();}
    V position(int i)const{return i<n()?b[i].x:V(obj.x+obj.R*obj.bead[i-n()]);}
    V prior(int i)const{return i<n()?b[i].p:V(obj.old+obj.Rold*obj.bead[i-n()]);}
    V lever(int i)const{return obj.R*obj.bead[i-n()];}
    double radius(int i)const{return i<n()?b[i].r:obj.radius[i-n()];}
    double weight(int i,V dir)const{
        if(i<n())return b[i].w;
        V u=lever(i).cross(dir);
        return obj.w+u.dot(obj.Iw*u);
    }
    int tag(int i)const{return i>=n()?2:(i<rod.count?0:1);}
    M W(int i)const{
        if(i<n())return identity()*b[i].w;
        M r=skew(lever(i));return identity()*obj.w-r*obj.Iw*r;
    }
    inline void project(int id,V v){
        if(id<n())b[id].x+=b[id].w*v;
        else obj.project(lever(id),v);
    }
    double volume(int a,int c,int d,int e)const{
        V p=b[a].x;
        return (b[c].x-p).cross(b[d].x-p).dot(b[e].x-p)/6.;
    }
    void shape(bool reverse){
        for(int index=0;index<(int)edge.size();++index){
            auto &r=edge[reverse?edge.size()-index-1:index];
            auto &A=b[r.a],&B=b[r.b];V d=B.x-A.x;
            double l=d.norm(),a=1./(h2*r.k);
            double dl=(r.L-l-a*r.lambda)/(A.w+B.w+a);
            r.lambda+=dl;V w=d*(dl/std::max(l,eps));A.x-=A.w*w;B.x+=B.w*w;
        }
        for(int index=0;index<(int)tet.size();index++){
            auto &r=tet[reverse?tet.size()-1-index:index];auto t=r.i;
            auto &A=b[t[0]],&B=b[t[1]],&C=b[t[2]],&D=b[t[3]];
            V u=B.x-A.x,v=C.x-A.x,w=D.x-A.x;
            V g1=v.cross(w)/6.,g2=w.cross(u)/6.,g3=u.cross(v)/6.,g0=-g1-g2-g3;
            double vol=u.dot(g1);
            // Energy K/2 * V0 * (J - 1)^2. Stiffening limits inverted elements.
            double c=std::abs(r.v0)/(r.k*h2);
            if(vol/r.v0<.3)c*=.025;
            double dl=(r.v0-vol-c*r.lambda)/(A.w*g0.squaredNorm()+B.w*g1.squaredNorm()+
                          C.w*g2.squaredNorm()+D.w*g3.squaredNorm()+c);
            A.x+=A.w*dl*g0;B.x+=B.w*dl*g1;C.x+=C.w*dl*g2;D.x+=D.w*dl*g3;
            r.lambda+=dl;
        }
    }
    void joint(){
        if(strandEye<0||beadEye<0)return;
        int id=n()+beadEye;
        V v=position(id)-position(strandEye);
        double a=1./(eyeK*h2);
        V impulse=(W(id)+(b[strandEye].w+a)*identity()).inverse()*(v-a*jointImpulse);
        project(strandEye,impulse);project(id,-impulse);
        jointImpulse+=impulse;
    }
    void addFriction(int k,int l,int m,int n,V normal,double a,double c,double d,double e,double off,
                     double mu,double stiffness,int kind){
        contacts.push_back({{k,l,m,n},normal,{a,c,d,e},off,mu,1./(stiffness*h2),0,zero(),kind});
    }
    void detect(){
        contacts.clear();
        auto get=[&](int i){Box a;auto r=skin[i];a.extend(b[r.i].x);a.extend(b[r.j].x);a.extend(b[r.k].x);return a;};
        faces.refit(skin.size(),get);
        for(int i=0;i<total();i++){
            double r=radius(i);
            if(r<=0||(i<n()&&!b[i].w))continue;
            V p=position(i),ns;double z;
            // The floor represents the whole supported shell, including the
            // region occupied by the bonded solid. Only external bodies
            // interact with this envelope. Lattice reactions are at its rim.
            if((i<rod.count||i>=n())&&ground.sample(p,r+margin,ns,z))addFriction(i,0,0,0,ns,1,0,0,0,z+r,ground.mu,ground.k,0);
            if(i>=rod.count&&i<n())continue;
            // One closest feature per direction to avoid counting triangle edges twice.
            int group=contacts.size();
            faces.query(p,r+margin,[&](int id){
                auto tri=skin[id];int l=tri.i,m=tri.j,k=tri.k;
                V u=b[l].x,v=b[m].x,w=b[k].x;
                V a=nearestTri(p,u,v,w);
                V gap=p-(a[0]*u+a[1]*v+a[2]*w);
                double dn=gap.norm();if(dn>=r+margin||dn<eps)return;
                V normal=gap/dn;
                for(int q=group;q<(int)contacts.size();q++){
                    auto &c=contacts[q];
                    if(c.n.dot(normal)<.80)continue;
                    V other=p;
                    for(int j=1;j<4;++j)other+=b[c.i[j]].x*c.a[j];
                    if(other.squaredNorm()<=dn*dn)return;
                    c.n=normal;c.i[1]=l;c.i[2]=m;c.i[3]=k;
                    c.a[1]=-a.x();c.a[2]=-a.y();c.a[3]=-a.z();return;
                }
                addFriction(i,l,m,k,normal,1,-a[0],-a[1],-a[2],r,padMu,padK,1);
            });
        }
        if(rod.count>=2){
            // The interior of a cable span can hit a rim without either end
            // touching a face. Test the whole capsule against every mesh edge,
            // including the edges of pre-existing holes.
            auto rimbox=[&](int i){
                Box bb;bb.extend(b[seam[i].first].x);bb.extend(b[seam[i].second].x);return bb;
            };
            rims.refit(seam.size(),rimbox);
            for(int j=0;j+1<rod.count;j++){
                V a=b[j].x,d=b[j+1].x-a;
                double rad=b[j].r;
                rims.query(a+.5*d,.5*d.norm()+rad+margin,[&](int k){
                    int u=seam[k].first,v=seam[k].second;
                    V c=b[u].x,e=b[v].x;
                    double s,t;closestSegments(a,a+d,c,e,s,t);
                    if(s<.0001||s>.9999)return;
                    V z=a+s*d-c-t*(e-c);
                    double L=z.norm();
                    if(L<eps||L>=rad+margin)return;
                    addFriction(j,j+1,u,v,z/L,1-s,s,t-1,-t,rad,padMu,padK,1);
                });
            }
            auto boxes=[&](int i){Box bb;bb.extend(b[i].x);bb.extend(b[i+1].x);return bb;};
            segments.refit(rod.count-1,boxes);
            double buffer=b[0].r+margin;
            for(int j=0;j+1<rod.count;j++){
                V p=b[j].x,q=b[j+1].x;
                segments.query(.5*(p+q),.5*(p-q).norm()+buffer+b[j].r,[&](int i){
                    if(i<=j+1)return;
                    double s,t;closestSegments(p,q,b[i].x,b[i+1].x,s,t);
                    V delta=p+s*(q-p)-b[i].x-t*(b[i+1].x-b[i].x);
                    double L=delta.norm(),r=b[j].r+b[i].r;
                    if(L>r+margin||L<eps)return;
                    addFriction(j,j+1,i,i+1,delta/L,1-s,s,t-1,-t,r,rod.mu,rod.normal,2);
                });
            }
            for(int i=0;i<nr();i++){
                V p=position(n()+i);double r=obj.radius[i];
                segments.query(p,r+buffer,[&](int k){
                    // Omit only the bonded ferrule and one adjoining cable interval.
                    if(strandEye>=0&&std::abs(k-strandEye)<2&&std::abs(i-beadEye)<3)return;
                    V d=b[k+1].x-b[k].x;
                    double s=sat((p-b[k].x).dot(d)/(d.squaredNorm()+eps));
                    V v=p-b[k].x-s*d;double L=v.norm();
                    if(L<r+b[k].r+margin&&L>eps)
                        addFriction(n()+i,k,k+1,0,v/L,1,s-1,-s,0,r+b[k].r,objectMu,rod.normal,3);
                });
            }
        }
        // Unilateral Winkler support at underside quadrature nodes. The
        // foundation carries compression only. Node heights are rest data,
        // fixed for the full run. No tensile bond to the support is possible.
        for(auto &a:bearing){
            if(b[a.i].x.z()<a.plane+margin)
                addFriction(a.i,0,0,0,V(0,0,1),1,0,0,0,a.plane,a.friction,a.k,4);
        }
        // Optional opposing patches. Keep triangle interiors and edge
        // interiors active even if no two particle centres approach.
        if(softPadding>0.){
            const double search=softPadding+margin;
            for(int i:softVertices){
                V x=b[i].x;int k=softSet[i];
                double limit=search*search;
                int hit=-1;V dir=zero(),weight=zero();
                faces.query(x,search,[&](int id){
                    const auto &tri=skin[id];
                    if(!softSet[tri.i]||softSet[tri.i]==k||softSet[tri.j]!=softSet[tri.i]||softSet[tri.k]!=softSet[tri.i])return;
                    if(!(b[i].w||b[tri.i].w||b[tri.j].w||b[tri.k].w))return;
                    V p=b[tri.i].x,q=b[tri.j].x,r=b[tri.k].x;
                    V f=nearestTri(x,p,q,r);
                    V a=x-p*f[0]-q*f[1]-r*f[2];
                    double d=a.squaredNorm();
                    if(d>=limit||d<eps)return;
                    hit=id;weight=f;limit=d;dir=a;
                });
                if(hit>=0){
                    auto tri=skin[hit];
                    addFriction(i,tri.i,tri.j,tri.k,dir/sqrt(limit),1.,-weight[0],-weight[1],-weight[2],
                                softPadding,softMu,softNormal,4);
                }
            }
            if(!rod.count){
                rims.refit(seam.size(),[&](int i){
                    Box bb;bb.extend(b[seam[i].first].x);bb.extend(b[seam[i].second].x);return bb;});
            }
            for(int id:softEdges){
                int i=seam[id].first,j=seam[id].second;
                V x=b[i].x,y=b[j].x;
                rims.query(.5*(x+y),.5*(x-y).norm()+search,[&](int ix){
                    int u=seam[ix].first,v=seam[ix].second;
                    // The outer loop omits immobile edges. Only discard a
                    // reversed pair if the other edge is visited there too.
                    if(ix<=id&&(b[u].w||b[v].w))return;
                    if(!softSet[u]||softSet[u]==softSet[i]||softSet[u]!=softSet[v])return;
                    V a=b[u].x,c=b[v].x;double s,t;
                    closestSegments(x,y,a,c,s,t);
                    if(s<.001||s>.999||t<.001||t>.999)return;
                    V gap=x+s*(y-x)-a-t*(c-a);double d=gap.squaredNorm();
                    if(d<eps||d>=search*search)return;
                    addFriction(i,j,u,v,gap/sqrt(d),1-s,s,t-1,-t,softPadding,softMu,softNormal,4);
                });
            }
        }
        // Opposing deformable boundaries use the same nodal radii as the fingers.
        for(auto& a:pairs){
            int i=std::get<0>(a),j=std::get<1>(a);
            V v=b[i].x-b[j].x;
            double r=b[i].r+b[j].r;
            if(v.squaredNorm()<(r+margin)*(r+margin)&&v.squaredNorm()>eps)
                addFriction(i,j,0,0,v.normalized(),1,-1,0,0,r,padMu,padK,4);
        }
    }
    vector<std::pair<int,int>> pairs;
    void solveContact(Contact& c){
        V q=zero();
        double w=0,s=0;
        for(int k=0;k<4;k++)if(c.a[k]){
            int j=c.i[k];
            q+=c.a[k]*position(j);
            s=c.a[k]*c.a[k];w+=s*weight(j,c.n);
        }
        double d=q.dot(c.n)-c.offset;
        if(d>=0&&c.lambda==0)return;
        double dl=std::max(-c.lambda,(-d-c.lambda*c.alpha)/(w+c.alpha));
        c.lambda+=dl;
        V vec=dl*c.n;
        if(c.mu>0){
            V u=q;
            for(int k=0;k<4;k++)if(c.a[k])u-=c.a[k]*prior(c.i[k]);
            V t=u-u.dot(c.n)*c.n;
            double wn=w;
            if(c.i[0]>=n()&&t.squaredNorm()>eps)
                wn+=weight(c.i[0],t.normalized())-weight(c.i[0],c.n);
            V z;
            if(c.tangentAlpha>0.){
                V corr=(t+c.stretch+c.tangentAlpha*c.tangent)/(wn+c.tangentAlpha);
                z=clip(c.tangent-corr,c.mu*c.lambda);
            }else z=clip(c.tangent-t/std::max(wn,eps),c.mu*c.lambda);
            vec+=z-c.tangent;c.tangent=z;
        }
        for(int k=0;k<4;k++)if(c.a[k])project(c.i[k],c.a[k]*vec);
    }
    // Signed distance to a rounded rectangular pad. +Y and -Y are opposed.
    double boxLocal(const V& u,const Jaw& p,int side,V &normal)const{
        V size=p.half;double r=p.bevel;
        V x=u-V(0,(p.cur.gap*.5+size[1])*side,0);
        V q=x.cwiseAbs()-size+V::Constant(r);
        V n=q.cwiseMax(0.);
        double len=n.norm(),d=len-r;
        if(len>eps)normal=n.cwiseProduct(x.cwiseSign())/len;
        else {
            int k;d=q.maxCoeff(&k)-r;
            normal=V::Unit(k)*(x[k]<0?-1:1);
        }
        return d;
    }
    void gather(){
        touches.clear();
        for(int j=0;j<int(jaws.size());j++){
            auto &p=jaws[j];auto &tor=spin[j];
            tor.lambda=zero();tor.limit=0;
            bool any=false;
            double range=(p.half.norm()+p.cur.gap*.5+p.half[1]+margin+1.5);
            for(int i=0;i<total();i++){
                auto &mem=history[j*total()+i];
                double r=radius(i);
                if(r<=0||(i<n()&&!b[i].w)){mem.active=false;continue;}
                V x=position(i);
                if((x-p.cur.x).squaredNorm()>range*range){mem.active=false;continue;}
                V q=p.cur.local(x);
                const double comp=r-p.cur.gap*.5;
                // Two independent normal springs compressed in series. Using the
                // common mode removes the bad conditioning of two opposed rows.
                const bool opposed=comp>0 && (std::abs(q.y())<comp || ((mem.active||std::abs(p.old.local(prior(i)).y())<comp) &&
                     std::abs(q.y())<comp+margin)) &&
                    std::abs(q.x())<=p.half.x()-p.bevel && std::abs(q.z())<=p.half.z()-p.bevel;
                if(opposed){
                    if(!mem.active){mem.active=true;mem.uv=p.old.local(prior(i));}
                    Touch tc{};tc.pt=i;tc.j=j;tc.side=0;tc.paired=true;tc.ref=mem.uv;
                    tc.preload=2*p.k*comp*h2;
                    tc.n=p.cur.R.col(1);
                    touches.push_back(tc);
                    if(i>=n()){
                        any=true;tor.limit+=tc.preload*p.mu*p.spin;
                    }
                }else{
                    mem.active=false;
                    for(int s:{-1,1}){
                        V normal;double d=boxLocal(q,p,s,normal)-r;
                        if(d>margin)continue;
                        Touch t{};t.pt=i;t.j=j;t.side=s;
                        t.ref=p.old.local(prior(i))+.5*(p.cur.gap-p.old.gap)*s*V::UnitY();
                        touches.push_back(t);
                    }
                }
            }
            if(any&&!tor.engaged)tor.ref=p.old.R.transpose()*obj.Rold;
            tor.engaged=any;
        }
    }
    void solveTouch(Touch& t){
        int j=t.j,i=t.pt;auto& p=jaws[j];
        V x=position(i),u=p.cur.local(x);
        double d,ca;
        if(!t.paired){
            V normal;d=boxLocal(u,p,t.side,normal)-radius(i);
            if(d>=0&&!t.l){t.depth=0;return;}
            t.n=p.cur.R*normal;
            ca=1/(p.k*h2);
        }else{
            d=u[1];ca=.5/(p.k*h2);
        }
        V nn=t.n;
        double w=weight(i,nn);
        double l=t.l-(d+ca*t.l)/(w+ca);
        if(t.paired)l=std::clamp(l,-t.preload,t.preload);
        else l=std::max(0.,l);
        V correction=nn*(l-t.l);
        t.depth=t.paired?radius(i)-p.cur.gap*.5+std::abs(u[1]):-d;
        t.l=l;
        V relative=p.cur.R*(u-t.ref);
        V delta=relative-nn*nn.dot(relative);
        double wt=w;
        if(i>=n() && delta.squaredNorm()>eps)wt=weight(i,delta.normalized());
        double bound=p.mu*(t.paired?t.preload:t.l);
        // Return map for a tangential bristle with a Coulomb limit.
        double at=t.paired?1./(p.kt*h2):0.;
        V old=t.tangent;
        V trial=t.tangent-(delta+t.tangent*at)/(wt+at);
        trial-=nn*nn.dot(trial);
        t.slip=trial.squaredNorm()>bound*bound;
        t.tangent=clip(trial,bound);
        correction+=t.tangent-old;
        if(i<rod.count&&t.paired&&(t.slip||std::abs(l)>=t.preload*(1-1e-12)))
            rod.bc[i]=-1;
        project(i,correction);
    }
    #include "rigid.inc"
#ifdef FILAMENT_MOVING_SURFACES
    #include "guides.inc"
#endif
    void report(){
        std::fill(wrenches.begin(),wrenches.end(),Wrench{});
        for(auto &t:touches){
            auto &p=jaws[t.j];
            auto &w=wrenches[3*t.j+tag(t.pt)];
            int id=t.pt>=n()?t.pt-n():t.pt;
            double fn=(t.paired?t.preload:t.l)/h2;
            if(fn<=0)continue;
            if(t.paired){
                auto &m=history[t.j*total()+t.pt];
                if(t.slip){
                    V was=m.uv;
                    m.uv=p.cur.local(position(t.pt))+p.cur.R.transpose()*t.tangent/(p.kt*h2);
                    w.slide=std::max(w.slide,std::hypot(was.x()-m.uv.x(),was.z()-m.uv.z()));
                }
                double a=(t.preload+t.l)*.5/h2,c=(t.preload-t.l)*.5/h2;
                w.add(id,0,a);w.add(id,1,c);w.paired+=std::min(a,c);
            }else w.add(id,int(t.side>0),fn);
            w.shear+=t.tangent.norm()/h2;
            w.resultant+=(t.l*t.n+t.tangent)/h2;
            w.loc+=fn*position(t.pt);w.number++;
            w.depth=std::max(w.depth,t.depth);
        }
        for(int j=0;j<int(jaws.size());j++){
            auto &p=jaws[j];auto &t=spin[j];
            if(!t.engaged||t.limit<=0.)continue;
            if(t.lambda.norm()>=t.limit-1e-13)
                t.ref=p.cur.R.transpose()*rot(t.lambda/(p.kt*p.spin*p.spin*h2))*obj.R;
        }
        eyeLoad=jointImpulse.norm()/h2;
    }
    // Eliminate local supports from the tridiagonal axial solve. Both contact
    // compliance and inverse masses remain in the reduced system. Return the
    // reaction to the same pressure/friction multipliers, with a Coulomb
    // projection at every iteration. No kinematic strand nodes are introduced.
    void reduce(){
        if(strandEye>=0){
            int i=strandEye,id=n()+beadEye;
            double w=b[i].w;
            rod.bc[i]=-2;
            rod.absorb[i]=w*(W(id)+(w+1./(eyeK*h2))*identity()).inverse();
        }
        for(int k=0;k<int(touches.size());k++){
            auto &t=touches[k];int i=t.pt;
            if(i>=rod.count||!t.paired||rod.bc[i]!=-1||t.slip)continue;
            auto &p=jaws[t.j];double w=b[i].w;
            double a=w/(w+.5/(p.k*h2)),c=p.mu>0?w/(w+1./(p.kt*h2)):0.;
            rod.bc[i]=k;
            rod.absorb[i]=c*identity()+(a-c)*t.n*t.n.transpose();
        }
    }
    void react(int, int k, V force){
        if(k==-2){
            jointImpulse-=force;project(n()+beadEye,force);
        }else{
            auto &t=touches[k];double a=t.n.dot(force);
            t.l-=a;t.tangent-=force-a*t.n;
        }
    }
    #include "coupled.inc"
    void step(){
        h2=dt*dt;
        // Construct the separating planes at the last accepted configuration.
        // A fast predictor on the far side must not reverse a contact normal.
        if(historyNormals)detect();
        for(int i=0;i<n();i++){
            Point &q=b[i];q.p=q.x;
            if(q.w>0){
                double attenuation=exp(-dt*(i<rod.count?stringDrag:softDrag));
                if(inertialDamping){
                    // Damp the incoming velocity only. Gravity remains an
                    // applied force even at static equilibrium.
                    q.v=attenuation*q.v+gravity*dt;
                    q.x+=dt*q.v;
                }else{
                    q.v+=gravity*dt;
                    q.x+=dt*attenuation*q.v;
                }
            }
        }
        obj.predict(dt,gravity,rigidDrag,inertialDamping);
        for(auto &e:edge)e.lambda=0;
        for(auto &v:tet)v.lambda=0;
        rod.reset(rod.count);jointImpulse=zero();
        if(!historyNormals)detect();
        if(webShear>0||cordShear>0)initializeShear();
        gather();
#ifdef FILAMENT_MOVING_SURFACES
        if(!guides.empty())detectGuides();
#endif
        priorWrench.setZero();rigidContact=false;
        for(auto &t:touches)if(t.pt>=n()){rigidContact=true;break;}
        for(int pass=0;pass<nit;pass++){
            if(pass==1)reduce();
            shape(pass%2==1);
            rod.solve(b,h2,[&](int i,int k,V f){react(i,k,f);});
            joint();
            for(auto &c:contacts)solveContact(c);
#ifdef FILAMENT_MOVING_SURFACES
            for(auto &c:guideRows)solveGuide(c);
#endif
            if(pass%2==0){for(auto &t:touches)if(t.pt<n())solveTouch(t);}
            else for(auto iter=touches.rbegin();iter!=touches.rend();++iter)if(iter->pt<n())solveTouch(*iter);
            if(couplingEvery&&pass>0&&(pass+1)%couplingEvery==0)coupledStep();
            solveRigid(false);
        }
        for(auto &a:b)if(a.w)a.v=(a.x-a.p)/dt;
        obj.finish(dt);solveRigid(true);report();
        if(webShear>0||cordShear>0)commitShear();
        for(auto &j:jaws)j.old=j.cur;
        ticks++;
    }
    void clear(){
        seam.clear();
        for(auto &s:skin){
            seam.push_back(std::minmax(s.i,s.j));
            seam.push_back(std::minmax(s.i,s.k));
            seam.push_back(std::minmax(s.j,s.k));
        }
        std::sort(seam.begin(),seam.end());
        seam.erase(std::unique(seam.begin(),seam.end()),seam.end());
        softEdges.clear();
        if(softPadding>0.)for(int i=0;i<int(seam.size());i++){
            int u=seam[i].first,v=seam[i].second;
            if(softSet[u]&&softSet[u]==softSet[v]&&(b[u].w||b[v].w))softEdges.push_back(i);
        }
        history.assign(total()*jaws.size(),History{});
        spin.assign(jaws.size(),Torque{});
        wrenches.assign(3*jaws.size(),Wrench{});
    }
};
} // namespace filament
