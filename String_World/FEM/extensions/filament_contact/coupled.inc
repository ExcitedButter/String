    // Optional contact-space correction. Eliminate all axial rows using a
    // tridiagonal factor, then solve the remaining unilateral contacts in the
    // resulting mobility. This handles bending a taut filament around an edge
    // without alternately stretching it and reverting the normal correction.
    int couplingEvery=0;
    double couplingTolerance=.002;
    int couplingSweeps=7;
    long long blocks=0;
    void coupledStep(){
        const int edges=rod.count-1;
#ifdef FILAMENT_MOVING_SURFACES
        if(edges<1||(contacts.empty()&&(!coupleGuides||guideRows.empty())))return;
#else
        if(edges<1||contacts.empty())return;
#endif
        const double alpha=1./(rod.ks*h2);
        double norm=0;
        for(int i=0;i<edges;++i){
            V u=b[i+1].x-b[i].x;
            const double d=std::max(eps,u.norm());
            rod.dir[i]=u/d;
            rod.rhs[i]=rod.len-d-alpha*rod.lam[i];
            norm=std::max(norm,std::abs(rod.rhs[i]));
        }
#ifdef FILAMENT_MOVING_SURFACES
        if(norm<couplingTolerance*rod.len&&(!coupleGuides||!guideViolation()))return;
#else
        if(norm<couplingTolerance*rod.len)return;
#endif
        vector<Contact*> use;
        for(auto &c:contacts){
            if(c.i[0]>=rod.count||c.kind>2||c.lambda<=0.)continue;
            use.push_back(&c);
        }
#ifdef FILAMENT_MOVING_SURFACES
        GuideBlock guidesInBlock;
        addGuideBlock(guidesInBlock,use);
#endif
        if(use.empty())return;
        ++blocks;
        const int nc=int(use.size()),r=3*nc;
        using Dense=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
        using Vec=Eigen::VectorXd;
        Dense G=Dense::Zero(edges,r),H=Dense::Zero(r,r);
        Vec f(edges),g(r),z(r);
        vector<M> basis(nc);
        auto mob=[&](int i)->M{
            M m=identity();
            if(i<rod.count&&rod.bc[i]!=-1)m-=rod.absorb[i];
            return b[i].w*m;
        };
        for(int i=0;i<edges;++i){
            const V &di=rod.dir[i];
            V a=rod.effective(i,di,b[i].w),d=rod.effective(i+1,di,b[i+1].w);
            double diag=alpha+di.dot(a+d);
            if(i){
                double off=-rod.dir[i-1].dot(a);
                rod.upper[i-1]=off*rod.diag[i-1];
                diag-=rod.upper[i-1]*off;
            }
            rod.diag[i]=1./std::max(diag,eps);
            f[i]=rod.rhs[i];
        }
        for(int i=0;i<nc;i++){
            auto &c=*use[i];
            M &B=basis[i];B.col(0)=c.n;
            B.col(1)=c.n.unitOrthogonal();
            B.col(2)=B.col(0).cross(B.col(1));
            V q=zero(),t=zero();
            for(int j=0;j<4;j++)if(c.a[j]){
                const int id=c.i[j];
                q+=b[id].x*c.a[j];t+=b[id].p*c.a[j];
                if(id<rod.count){
                    M m=c.a[j]*mob(id)*B;
                    if(id>0)G.block<1,3>(id-1,3*i)+=rod.dir[id-1].transpose()*m;
                    if(id<edges)G.block<1,3>(id,3*i)-=rod.dir[id].transpose()*m;
                }
            }
            V rhs=-B.transpose()*(q-t+c.stretch+c.tangentAlpha*c.tangent);
            rhs[0]=c.offset-c.n.dot(q)-c.alpha*c.lambda;
            g.segment<3>(3*i)=rhs;
            z.segment<3>(3*i)=B.transpose()*c.tangent;
            z[3*i]=c.lambda;
            for(int k=0;k<=i;k++){
                auto &d=*use[k];
                M entry=M::Zero();bool linked=false;
                for(int j=0;j<4;j++)if(c.a[j])for(int l=0;l<4;l++){
                    if(!d.a[l]||c.i[j]!=d.i[l])continue;
                    entry+=c.a[j]*d.a[l]*mob(c.i[j]);linked=true;
                }
                if(!linked)continue;
                M u=B.transpose()*entry*basis[k];
                H.block<3,3>(3*i,3*k)=u;
                if(i!=k)H.block<3,3>(3*k,3*i)=u.transpose();
            }
            H(3*i,3*i)+=c.alpha;
            for(int k=1;k<3;k++)H(3*i+k,3*i+k)+=std::max(1.e-8,c.tangentAlpha);
        }
        Dense Z=G;
        for(int i=1;i<edges;i++){
            Z.row(i)-=rod.upper[i-1]*Z.row(i-1);
            f[i]-=rod.upper[i-1]*f[i-1];
        }
        for(int i=edges-1;i>=0;i--){
            Z.row(i)*=rod.diag[i];f[i]*=rod.diag[i];
            if(i<edges-1){
                Z.row(i)-=rod.upper[i]*Z.row(i+1);
                f[i]-=rod.upper[i]*f[i+1];
            }
        }
        // G is sparse: each incident point touches at most two axial rows.
        for(int i=0;i<edges;i++)for(int j=0;j<r;j++)if(G(i,j)){
            H.row(j)-=G(i,j)*Z.row(i);g[j]-=G(i,j)*f[i];
        }
        Vec dz=Vec::Zero(r);
        for(int pass=0;pass<couplingSweeps;pass++){
            for(int ci=0;ci<nc;ci++){
                int k=pass%2?nc-1-ci:ci;
                int i=k*3;auto &c=*use[k];
                double inc=(g[i]-H.row(i).dot(dz))/std::max(H(i,i),eps);
                dz[i]=std::max(-z[i],dz[i]+inc);
                double R=c.mu*(z[i]+dz[i]);
                if(R<=eps){dz.segment<2>(i+1)=-z.segment<2>(i+1);continue;}
                // Minimum energy tangent correction in a Coulomb disk.
                auto A=H.block<2,2>(i+1,i+1);
                Eigen::Vector2d t=z.segment<2>(i+1)+dz.segment<2>(i+1);
                Eigen::Vector2d u=A*t+g.segment<2>(i+1)-H.middleRows(i+1,2)*dz;
                double a=A(0,0),b12=.5*(A(1,0)+A(0,1)),d=A(1,1);
                auto tangent=[&](double shift){
                    double h=std::max(eps,(a+shift)*(d+shift)-b12*b12);
                    return Eigen::Vector2d(((d+shift)*u[0]-b12*u[1])/h,((a+shift)*u[1]-b12*u[0])/h);
                };
                Eigen::Vector2d v=tangent(0.);
                if(v.squaredNorm()>R*R){
                    double lo=0,hi=u.norm()/R;
                    for(int rep=0;rep<14;rep++){
                        double m=(lo+hi)*.5;
                        if(tangent(m).squaredNorm()>R*R)lo=m;else hi=m;
                    }
                    v=tangent(hi);
                }
                dz.segment<2>(i+1)=v-z.segment<2>(i+1);
            }
        }
        f.noalias()-=Z*dz;
        for(int i=0;i<=edges;i++)rod.work[i].setZero();
        for(int i=0;i<edges;i++){
            V t=rod.dir[i]*f[i];rod.work[i]-=t;rod.work[i+1]+=t;
        }
        for(int k=0;k<nc;k++){
            auto &c=*use[k];V t=basis[k]*dz.segment<3>(3*k);
            for(int j=0;j<4;j++)if(c.a[j]&&c.i[j]<rod.count)rod.work[c.i[j]]+=c.a[j]*t;
        }
        // Bound the Newton increment to the scale of its linearization.
        // The same step fraction scales every multiplier and reaction.
        double mov=0.;
        for(int i=0;i<=edges;i++)mov=std::max(mov,rod.effective(i,rod.work[i],b[i].w).squaredNorm());
        double scale=std::min(.9,.067*rod.len/std::sqrt(mov+eps));
        for(int i=0;i<edges;i++)rod.lam[i]+=scale*f[i];
        for(int k=0;k<nc;k++){
            auto &c=*use[k];
            V t=basis[k]*(scale*dz.segment<3>(3*k));
            c.lambda+=scale*dz[3*k];c.tangent+=t-c.n*(scale*dz[3*k]);
            for(int j=0;j<4;j++)if(c.a[j]&&c.i[j]>=rod.count)project(c.i[j],t*c.a[j]);
        }
#ifdef FILAMENT_MOVING_SURFACES
        receiveGuides(guidesInBlock);
#endif
        for(int i=0;i<=edges;i++){
            V t=scale*rod.work[i];
            if(rod.bc[i]!=-1)react(i,rod.bc[i],rod.absorb[i]*t);
            b[i].x+=rod.effective(i,t,b[i].w);
        }
    }
