    using Vec6=Eigen::Matrix<double,6,1>;
    using Mat6=Eigen::Matrix<double,6,6>;
    using Jac=Eigen::Matrix<double,3,6>;
    Vec6 priorWrench=Vec6::Zero();
    bool rigidContact=false;
    // A single implicit Newton solve for all the contact points on the rigid
    // body. Independent sequential corrections at the two lips of a pinched
    // curved solid can otherwise leave an unbalanced moment even at rest.
    void solveRigid(bool onlyReport){
        if(!rigidContact)return;
        Mat6 inertia=Mat6::Zero();
        inertia.topLeftCorner<3,3>()=identity()/(obj.w*h2);
        inertia.bottomRightCorner<3,3>()=obj.Iw.inverse()/h2;
        Mat6 A=inertia;
        Vec6 rhs=-priorWrench;
        for(auto &s:spin)s.limit=0;
        for(auto &t:touches){
            int i=t.pt,j=t.j;
            if(i<n())continue;
            auto &p=jaws[j];
            V r=lever(i),u=p.cur.local(obj.x+r);
            double load=0,normalK=0,net=0;
            if(t.paired){
                double c=radius(i)-p.cur.gap*.5;
                double a=p.k*std::max(0.,c-u.y()),b=p.k*std::max(0.,c+u.y());
                net=a-b;load=a+b;normalK=p.k*((a>0)+(b>0));
                t.preload=load*h2;t.depth=c+std::abs(u[1]);
                spin[j].limit+=2*std::min(a,b)*p.mu*p.spin*h2;
            }else{
                V normal;
                double d=boxLocal(u,p,t.side,normal)-radius(i);
                t.n=p.cur.R*normal;
                load=net=std::max(0.,-d*p.k);
                normalK=d<0?p.k:0;t.depth=std::max(0.,-d);
            }
            t.l=net*h2;
            M N=t.n*t.n.transpose(),T=identity()-N;
            // Regularized sliding on a single contact. Once physically opposed
            // each surface may keep its own tangential displacement history.
            double kt=t.paired?p.kt:std::min(p.kt,p.k*1.5);
            V v=T*(p.cur.R*(u-t.ref));
            V trial=-kt*v;
            double bound=p.mu*load;
            t.slip=trial.squaredNorm()>bound*bound;
            V ft=clip(trial,bound);t.tangent=h2*ft;
            if(onlyReport||load<=0.)continue;
            double tangentK=t.slip?bound/std::max(eps,v.norm()):kt;
            M K=normalK*N+tangentK*T;
            Jac J;J.leftCols<3>()=identity();J.rightCols<3>()=-skew(r);
            rhs+=J.transpose()*(net*t.n+ft);
            A+=J.transpose()*K*J;
        }
        for(int j=0;j<int(spin.size());j++){
            auto &s=spin[j];auto &p=jaws[j];
            s.lambda=zero();
            if(!s.engaged||s.limit<=0)continue;
            V dr=logRot(obj.R*s.ref.transpose()*p.cur.R.transpose());
            double kt=p.kt*p.spin*p.spin;
            double k=std::min(kt,s.limit/(h2*std::max(eps,dr.norm())));
            s.lambda=-dr*(k*h2);
            A.bottomRightCorner<3,3>()+=k*identity();
            rhs.tail<3>()-=dr*k;
        }
        if(onlyReport)return;
        Vec6 dx=A.ldlt().solve(rhs);
        double length=dx.head<3>().norm()+5*dx.tail<3>().norm();
        if(length>.075)dx*=.075/length;
        priorWrench+=inertia*dx;
        obj.x+=dx.head<3>();
        obj.R=rot(dx.tail<3>())*obj.R;
    }
