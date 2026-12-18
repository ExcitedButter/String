    // Optional collision surfaces rigidly carried by a pivoted gripper link.
    // They may guide or deflect the cable, but never contribute to the
    // opposed-pad signal. The initial configuration must be intersection-free.
    struct Guide {
        vector<V> v;
        vector<Face> f;
        Tree tree;
        V origin;
        int owner,side;
        double arm,neutral,k,mu,skin;
        Frame locate(const Jaw& jaw,const Frame& drive) const {
            Frame out;
            out.x=drive.world(V(arm,0.,0.)+origin);
            const double turn=-side*std::atan2(.5*drive.gap+jaw.half[1]-neutral,arm);
            out.R=drive.R*rot(V(0.,0.,turn));
            return out;
        }
        void init(){
            tree.refit(int(f.size()),[&](int i){
                Box box;const auto &t=f[i];
                box.extend(v[t.i]);box.extend(v[t.j]);box.extend(v[t.k]);
                return box;
            });
        }
    };
    struct GuideRow {
        int g,i;
        double s,r,alpha,mu,lambda=0.;
        V normal,point,previous,tangent=zero();
    };
    vector<Guide> guides;
    vector<GuideRow> guideRows;
    vector<std::array<double,8>> guideLog;
    void detectGuides(){
        guideRows.clear();
        for(int k=0;k<int(guides.size());k++){
            const auto &g=guides[k];
            const auto &jaw=jaws[g.owner];
            const Frame first=g.locate(jaw,jaw.old),next=g.locate(jaw,jaw.cur);
            const double shift=(next.x-first.x).norm()+(next.R-first.R).norm()*(g.arm+1.);
            auto emit=[&](int i,double t,V point,V gap,double r){
                const double norm=gap.norm();
                if(norm<eps)return;
                GuideRow row;
                row.g=k;row.i=i;row.s=t;row.r=r;row.mu=g.mu;
                row.normal=next.R*(gap/norm);
                row.point=next.world(point);
                row.previous=next.R*gap;
                row.alpha=1./(h2*g.k);
                guideRows.push_back(row);
            };
            // Nodal reactions also support both ends of a span lying flat
            // on one face. Keep the nearest surface feature at each node.
            for(int i=0;i<rod.count;++i){
                const V p=first.local(b[i].p);
                const double r=b[i].r+g.skin;
                const double range=r+margin+shift;
                double best=range*range;
                V point=zero();
                bool found=false;
                g.tree.query(p,range,[&](int id){
                    const auto &f=g.f[id];
                    const V &a=g.v[f.i],&q=g.v[f.j],&d=g.v[f.k];
                    const V w=nearestTri(p,a,q,d);
                    const V x=w[0]*a+w[1]*q+w[2]*d;
                    const double z=(p-x).squaredNorm();
                    if(z<best){best=z;point=x;found=true;}
                });
                if(found){
                    const bool end=i==rod.count-1;
                    emit(i-int(end),end?1.:0.,point,p-point,r);
                }
            }
            V u=first.local(b[0].p);
            for(int i=0;i<rod.count-1;i++){
                const V v=first.local(b[i+1].p);
                const double r=std::max(b[i].r,b[i+1].r)+g.skin;
                const V mid=.5*(u+v);
                const double range=r+margin+shift;
                const double bound=range+.5*(u-v).norm();
                double best=range*range,t=-1.;
                V point=zero(),gap=zero();
                double endpointBest=best;
                auto test=[&](double s,V x){
                    const V d=u+(v-u)*s-x;
                    const double z=d.squaredNorm();
                    if(s<.001||s>.999)endpointBest=std::min(endpointBest,z);
                    else if(z<best){gap=d;best=z;point=x;t=s;}
                };
                // Segment vs triangle. A non-intersecting closest pair has
                // either a segment endpoint on the triangle's Voronoi
                // region or an edge on the segment's Voronoi region.
                g.tree.query(mid,bound,[&](int id){
                    const auto &f=g.f[id];
                    const V &a=g.v[f.i],&q=g.v[f.j],&d=g.v[f.k];
                    auto endpoint=[&](double x,V p){
                        V w=nearestTri(p,a,q,d);
                        test(x,w[0]*a+w[1]*q+w[2]*d);
                    };
                    endpoint(0.,u);endpoint(1.,v);
                    auto edgeTest=[&](V a,V c){
                        double s,h;
                        closestSegments(u,v,a,c,s,h);
                        if(s>0.&&s<1.)test(s,a+(c-a)*h);
                    };
                    edgeTest(a,q);edgeTest(q,d);edgeTest(d,a);
                });
                u=v;
                if(t<0.||best+1.e-12>=endpointBest)continue;
                // A plane transported by the old-to-new rigid link motion,
                // evaluated at the cable segment's original material fraction.
                emit(i,t,point,gap,r);
            }
        }
    }
    void solveGuide(GuideRow& c){
        const int i=c.i;
        const double d=c.s,a=1.-d;
        const V p=a*b[i].x+d*b[i+1].x-c.point;
        const double gap=c.normal.dot(p)-c.r;
        if(gap>=0.&&c.lambda==0.)return;
        const double w=a*a*b[i].w+d*d*b[i+1].w;
        double dl=std::max(-c.lambda,-(gap+c.alpha*c.lambda)/(w+c.alpha));
        c.lambda+=dl;
        V correction=dl*c.normal;
        if(c.mu>0.&&w>0.){
            const V rel=p-c.previous;
            const V slip=rel-c.normal*rel.dot(c.normal);
            const V z=clip(c.tangent-slip/w,c.mu*c.lambda);
            correction+=z-c.tangent;c.tangent=z;
        }
        project(i,a*correction);project(i+1,d*correction);
    }
    // Residual of the unilateral spring constraint, excluding its intended
    // compliance. An unresolved load can make a converged axial solve look
    // acceptable despite a surface violation. Ask for a shorter interval.
    double guideTolerance=.003;
    // Optional block solve, including the axial response of both ends of
    // each active moving contact. Keep these rows outside contacts: a
    // driving triangle has an externally prescribed world trajectory.
    bool coupleGuides=false;
    struct GuideBlock {
        vector<GuideRow*> links;
        vector<Contact> rows;
    };
    void addGuideBlock(GuideBlock &active,vector<Contact*> &use){
        if(!coupleGuides||guideRows.empty())return;
        for(auto &c:guideRows)if(c.lambda>0.)active.links.push_back(&c);
        active.rows.resize(active.links.size());
        for(size_t k=0;k<active.links.size();++k){
            const auto &c=*active.links[k];auto &r=active.rows[k];
            const int i=c.i;
            const double a=1.-c.s;
            r.i[0]=i;r.i[1]=i+1;r.i[2]=r.i[3]=0;
            r.a[0]=a;r.a[1]=c.s;r.a[2]=r.a[3]=0.;
            r.n=c.normal;r.offset=c.r+c.normal.dot(c.point);
            r.alpha=c.alpha;r.mu=c.mu;r.lambda=c.lambda;
            r.tangent=c.tangent;r.tangentAlpha=0.;
            // In the tangent RHS, q - t + stretch becomes the slip
            // relative to the same point carried by the driving link.
            r.stretch=a*b[i].p+c.s*b[i+1].p-c.point-c.previous;
            use.push_back(&r);
        }
    }
    void receiveGuides(GuideBlock &active){
        for(size_t k=0;k<active.links.size();++k){
            auto &c=*active.links[k];auto &r=active.rows[k];
            c.lambda=r.lambda;c.tangent=r.tangent;
        }
    }
    bool guideViolation()const{
        if(guideTolerance<=0.)return false;
        for(const auto& c:guideRows){
            V d=(1.-c.s)*b[c.i].x+c.s*b[c.i+1].x-c.point;
            const double gap=c.r-c.normal.dot(d)-c.lambda*c.alpha;
            if(gap>guideTolerance||(c.lambda>eps&&gap<-guideTolerance))return true;
        }
        return false;
    }
    void logGuides(){
        // Only accepted adaptive steps reach this point. One row per
        // guide per advance(), impulse totals use physical substep time.
        for(const auto& c:guideRows){
            if(c.lambda<=0.)continue;
            auto& z=guideLog[c.g];
            const double f=c.lambda/h2,fr=c.tangent.norm()/h2;
            if(f>z[0]){z[0]=f;z[1]=double(c.i)+c.s;}
            z[2]+=f*dt;z[3]+=fr*dt;
            z[4]=std::max(z[4],fr);z[5]+=1.;
            const V y=(1.-c.s)*b[c.i].x+c.s*b[c.i+1].x-c.point;
            z[6]=std::max(z[6],c.r-c.normal.dot(y));
            z[7]=std::max(z[7],fr-f*c.mu);
        }
    }
